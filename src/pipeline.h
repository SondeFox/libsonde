// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// DSP pipeline: DC-block -> translate -> decimate -> FM/GFSK demod -> clock
// recovery -> header detect -> frame sync -> FEC/CRC -> telemetry.
//
// Owns the demod/clock-recovery scaffolding and dispatches frame bytes to
// the registered decoders.

#ifndef SONDE_PIPELINE_H
#define SONDE_PIPELINE_H

#include "types.h"

#include <atomic>
#include <complex>
#include <functional>
#include <memory>
#include <vector>

namespace sonde {

using Complex = std::complex<float>;

// A decoder consumes de-whitened/corrected frame bytes and may emit telemetry.
// Implementations: RS41, and later DFM/M10/M20/...
class FrameDecoder {
public:
    virtual ~FrameDecoder() = default;
    virtual Type type() const = 0;
    // Feed one candidate frame (already de-whitened, FEC-corrected by the
    // concrete decoder if it owns that step). Returns true on a CRC-valid
    // telemetry-bearing frame, writing into `out`.
    virtual bool decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) = 0;
};

class Pipeline {
public:
    Pipeline();
    ~Pipeline();

    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    // Complex IQ input at the configured input rate (Airspy path).
    void pushIQFloat(const Complex* samples, size_t count, double sr, double cf);
    void pushIQInt16(const int16_t* iq, size_t count, double sr, double cf);

    // Real FM audio input (replay path). Bypasses the channelizer/demod.
    void pushFMAudio(const float* samples, size_t count, double sr);

    // Packet-radio frame (sonde_push_radio_symbols; additive). Bypasses the
    // channelizer and every demod lane; same listen-frequency rule as the
    // FM audio path (telemetry stamped with the target frequency).
    void pushRadioSymbols(const RadioSymbols& in);

    using TelemetryCb = std::function<void(const Telemetry&)>;
    using StatsCb     = std::function<void(const struct DecoderStats&)>;
    // VESTIGIAL: no code ever invokes on_signal_ — the pipeline has no SNR
    // estimator (Telemetry.snr_db / DecoderStats.snr_db are likewise never
    // written; see types.h). Wire this or delete it before relying on it.
    using SignalCb    = std::function<void(double freq_offset_hz, double snr_db)>;

    void setTelemetryCallback(TelemetryCb cb) { on_telemetry_ = std::move(cb); }
    void setStatsCallback(StatsCb cb)         { on_stats_     = std::move(cb); }
    void setSignalCallback(SignalCb cb)       { on_signal_    = std::move(cb); }

    // Target listen frequency. Written from the app thread while the worker
    // reads it per block, hence the atomic. When it differs from the pushed
    // passband center, the pipeline digitally translates the target to DC.
    // NOTE this call itself only stores the atomic — the push paths detect
    // the listen-frequency change on the NEXT block and treat a change of
    // >= 1 Hz as a NEW signal: demod state AND the decoders' cross-frame
    // state (DFM serial accumulator, RS41 calibration store) are reset so
    // nothing learned from the previous sonde can be stamped onto the new
    // one. A same-frequency (no-op) retune resets nothing.
    void setCenterFrequency(double hz) { center_hz_.store(hz, std::memory_order_relaxed); }
    double centerFrequency() const { return center_hz_.load(std::memory_order_relaxed); }

    // Channel-select filter TOTAL bandwidth (Hz). Narrower = tighter noise
    // bandwidth (higher SNR) but only covers narrower sonde types; the default
    // (48 kHz) covers every supported type. The channel filter runs before the
    // FM discriminator + type detection, so it must be >= the widest ENABLED
    // sonde's occupied bandwidth or that type stops decoding. Written from the
    // app thread, read per block on the worker (rebuilds the FIR in place).
    void setChannelBandwidthHz(double hz) { channel_bw_hz_.store(hz, std::memory_order_relaxed); }
    double channelBandwidthHz() const { return channel_bw_hz_.load(std::memory_order_relaxed); }

    // Enable/disable decoder families. rs41Enabled gates the RS41 path;
    // otherDecodersEnabled gates every non-RS41 type (DFM/M10/M20/...).
    // Call before streaming starts (not synchronized against pushes).
    // afskEnabled gates the AFSK lanes (iMet-1/iMet-4, SRS-C50), which are
    // off unless a host asks for them (sonde_set_decoders).
    void setDecodersEnabled(bool rs41Enabled, bool otherDecodersEnabled,
                            bool afskEnabled = false);
    // Thread-safe variant for a running stream: recorded atomically and
    // applied by the push thread at the start of its next block.
    void requestDecoders(bool rs41Enabled, bool otherDecodersEnabled,
                         bool afskEnabled = false, bool horusEnabled = false,
                         bool rttyEnabled = false) {
        decoders_req_.store((rs41Enabled ? 1 : 0) | (otherDecodersEnabled ? 2 : 0) |
                                (afskEnabled ? 4 : 0) | (horusEnabled ? 8 : 0) |
                                (rttyEnabled ? 16 : 0),
                            std::memory_order_relaxed);
    }
    // Amateur lanes (Horus Binary 4FSK, openSTRATOkit RTTY), each off unless
    // a host asks for it (sonde_set_decoders). Same threading rule as
    // setDecodersEnabled; requestDecoders is the running-stream variant.
    void setAmateurEnabled(bool horusEnabled, bool rttyEnabled);
    // Horus V1 / V2 payload-ID assignments (the table is thread-safe; set
    // the pointer before streaming starts).
    void setHorusPayloadIds(std::shared_ptr<const class HorusPayloadIdTable> table);
    // The Amateur lanes of this chain (counters), or nullptr while both are
    // disabled. Diagnostics; push thread only.
    const class AmateurLanes* amateurLanes() const;
    // Wall clock (Unix milliseconds) the iMet lane completes its date-less
    // frame time with. Default: the system clock. Tests inject a fixed one.
    // Call before streaming starts (not synchronized against pushes).
    void setWallClock(std::function<int64_t()> nowMs);
    // The AFSK lanes of this chain (packet counters, correlator rates), or
    // nullptr while they are disabled. Diagnostics; push thread only.
    const class AfskLanes* afskLanes() const;

    // Preferred demodulator (channel) rate: the embedded numeric profile
    // honours 48000 (25 kHz channels; Tab5 lock mode) or 96000; 0 = profile
    // default. The reference profile ignores it. Thread-safe; applied on the
    // next IQ block (a change rebuilds the channel filters).
    void setDemodRateHz(double hz) { demod_rate_hz_.store(hz, std::memory_order_relaxed); }
    // Rate the discriminator and decoders currently run at (0 before the
    // first IQ block).
    double channelRateHz() const;

    // In-channel IQ DC notch (default on; sonde_set_iq_dc_notch). The
    // embedded profile honours off for hosts that push a channel already
    // translated to DC from an offset tune; the reference profile ignores
    // it. Thread-safe; applied on the next IQ block.
    void setIqDcNotch(bool on) { iq_dc_notch_.store(on, std::memory_order_relaxed); }

    // Install a frequency scan plan. Thread-safe; takes effect on the next
    // IQ block. BAND sweeps are digital retunes within the pushed passband.
    void setScanPlan(const ScanPlan& plan);

private:
    void applyDecoderRequest();
    // Shared body of the IQ entry points: exactly one of `samples` (float)
    // and `iq16` (interleaved int16; embedded profile only) is non-null.
    void pushIQ(const Complex* samples, const int16_t* iq16, size_t count,
                double sr, double cf);

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::atomic<double> center_hz_{403e6};
    std::atomic<double> channel_bw_hz_{48000.0};  // total channel BW; cutoff = /2
    std::atomic<double> demod_rate_hz_{0.0};      // embedded-profile hint
    std::atomic<bool> iq_dc_notch_{true};         // embedded profile honours off
    std::atomic<int> decoders_req_{-1};           // pending requestDecoders()
    TelemetryCb on_telemetry_;
    StatsCb     on_stats_;
    SignalCb    on_signal_;
};

} // namespace sonde

#endif // SONDE_PIPELINE_H
