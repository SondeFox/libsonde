// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: the lane wiring and the packet-to-telemetry mapping are ported
// from the SondeFox app's Kotlin sources (first-party, not part of this
// repository): ImetPipeline, ImetTelemetry, C50Pipeline, ImetLane and C50Lane.
// See PROVENANCE.md.
//
// The two AFSK lanes of MultiDemod:
//
//   iMet-1 / iMet-4:  Demod (Bell 202, 1200 baud) -> SoftUart ->
//                     imet::FrameDecoder -> imet::IdentityTracker
//   SRS-C50:          Demod (2400 baud, 2900 / 4700 Hz) -> 2 x SoftUart
//                     (normal + inverted bit) -> 2 x c50::FrameDecoder
//
// One Telemetry is emitted per CRC-valid iMet GPS packet, merged with the PTU
// packet that follows it (or, when that one is lost, emitted on the next GPS
// packet or after a second of bits with the latest PTU packet), and per
// assembled C50 fix.

#ifndef SONDE_AFSK_LANES_H
#define SONDE_AFSK_LANES_H

#include "afsk_demod.h"
#include "c50_decoder.h"
#include "imet_decoder.h"
#include "types.h"

#include <complex>
#include <functional>
#include <memory>
#include <string>

namespace sonde {

class AfskLanes {
public:
    using TelemetryCb = std::function<void(const Telemetry&)>;
    using WallClock = std::function<int64_t()>;   // Unix milliseconds

    // A receiver clock before this instant (2024-01-01T00:00:00Z) is treated
    // as unset: an embedded host without network time. iMet frames carry no
    // date, so without a clock the frame time cannot be completed and no
    // identity can be derived; the frames are still emitted (generic iMet,
    // empty serial, timestamp 0).
    static constexpr int64_t kMinSaneClockMs = 1704067200000LL;

    AfskLanes();

    void setTelemetryCallback(TelemetryCb cb) { on_telemetry_ = std::move(cb); }
    // Default: the system clock.
    void setWallClock(WallClock nowMs) { clock_ = std::move(nowMs); }
    // Frequency at DC of the channel (the iMet identity hashes it, rounded
    // to 100 kHz). A change is a new signal: the identity state is dropped.
    void setListenFrequency(double hz);
    // New signal: forget demodulator, framer and identity state.
    void reset();

    // Channel IQ (reference numeric profile): the Kotlin chain. Once IQ has
    // been pushed, pushAudio is ignored until the next reset().
    void pushChannelIq(const std::complex<float>* iq, size_t count, double rate);
    // Discriminator audio: the integer front end (embedded numeric profile,
    // and FM-audio replay in either profile).
    void pushAudio(const float* audio, size_t count, double rate);

    struct Counters {
        uint64_t imet_packets_ok = 0;
        uint64_t imet_crc_failures = 0;
        uint64_t c50_packets_ok = 0;            // normal polarity
        uint64_t c50_packets_ok_inverted = 0;
        uint64_t c50_checksum_failures = 0;     // both polarities
    };
    Counters counters() const;
    // Rates the tone correlators run at (0 before the first push).
    double imetCorrelatorRateHz() const { return imet_.demod.correlatorRateHz(); }
    double c50CorrelatorRateHz() const { return c50_.demod.correlatorRateHz(); }

private:
    struct ImetLane final : afsk::BitSink, imet::FrameSink {
        explicit ImetLane(AfskLanes& o) : owner(o) {}
        void onBit(bool mark) override;
        void onImetGps(const imet::Gps& gps, const uint8_t* packet,
                       size_t len) override;
        void onImetPtu(const imet::Ptu& ptu) override;
        void ensureTracker();
        void emitPendingGps(bool paired);

        // One second of bits at 1200 baud: the PTU packet follows its GPS
        // packet well inside it.
        static constexpr int kPtuWaitBits = 1200;

        AfskLanes&         owner;
        afsk::Demod        demod{afsk::kImetParams};
        afsk::SoftUart     uart;
        imet::FrameDecoder frames;
        std::unique_ptr<imet::IdentityTracker> tracker;
        bool               have_ptu = false;
        imet::Ptu          last_ptu;
        bool               have_pending_gps = false;   // waiting for its PTU
        imet::Gps          pending_gps;
        std::string        pending_raw_hex;
        int64_t            pending_now_ms = 0;
        int                bits_since_gps = 0;
    };
    struct C50Lane final : afsk::BitSink, c50::FixSink {
        explicit C50Lane(AfskLanes& o) : owner(o) {}
        void onBit(bool mark) override;
        void onC50Fix(const c50::Fix& fix) override;

        AfskLanes&        owner;
        afsk::Demod       demod{afsk::kC50Params};
        afsk::SoftUart    uart, uart_inverted;
        c50::FrameDecoder frames, frames_inverted;
    };

    int64_t nowMs() const;
    void emit(const Telemetry& t) { if (on_telemetry_) on_telemetry_(t); }

    TelemetryCb on_telemetry_;
    WallClock   clock_;
    double      listen_hz_ = 0.0;
    bool        iq_active_ = false;
    ImetLane    imet_{*this};
    C50Lane     c50_{*this};
};

} // namespace sonde

#endif // SONDE_AFSK_LANES_H
