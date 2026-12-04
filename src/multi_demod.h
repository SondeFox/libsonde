// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Multi-type sonde demodulator. Sits one layer above the per-type decoders:
// it correlates the recovered bit stream against every registered sonde
// header, applies the right line coding, and dispatches a complete frame to
// the matching FrameDecoder (RS41/DFM/M10/M20).
//
// This lets the Pipeline detect and decode any supported sonde type, not just
// RS41, sharing one clock-recovery + header-detection step.

#ifndef SONDE_MULTI_DEMOD_H
#define SONDE_MULTI_DEMOD_H

#include "afsk_lanes.h"
#include "amateur_lanes.h"
#include "dfm_decoder.h"
#include "m10_decoder.h"
#include "numeric_profile.h"
#include "rs41_decoder.h"
#include "rs41_demod.h"   // for the RS41 path (its demod is special-cased)
#include "sonde_registry.h"
#include "types.h"

#if SONDE_EMBEDDED
#include "dfm_lane_embedded.h"
#endif

#include <complex>
#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

namespace sonde {

class MultiDemod {
public:
    using TelemetryCb = std::function<void(const Telemetry&)>;

    MultiDemod();

    void setTelemetryCallback(TelemetryCb cb) { on_telemetry_ = std::move(cb); }

    // Enable/disable decoder families. rs41Enabled gates the dedicated RS41
    // path; otherDecodersEnabled gates every non-RS41 lane (DFM/M10/M20/...).
    // Both default to enabled. afskEnabled gates the AFSK lanes (iMet-1 /
    // iMet-4 and SRS-C50, afsk_lanes.h); it defaults to DISABLED, so a host
    // that decodes those types itself never sees them twice.
    void setDecodersEnabled(bool rs41Enabled, bool otherDecodersEnabled,
                            bool afskEnabled = false);

    // Frequency at DC of the pushed channel. Only the iMet lane uses it (its
    // synthetic serial hashes the frequency); a change drops that identity.
    void setListenFrequency(double hz);
    // Wall clock (Unix ms) for the iMet date completion; default = system.
    void setWallClock(std::function<int64_t()> nowMs);
    // The AFSK lanes, or nullptr while they are disabled (diagnostics).
    const AfskLanes* afskLanes() const { return afsk_.get(); }

    // Amateur lanes (amateur_lanes.h): Horus Binary 4FSK and openSTRATOkit
    // RTTY, each DISABLED by default and allocated only while enabled.
    void setAmateurEnabled(bool horusEnabled, bool rttyEnabled);
    // Horus V1 / V2 payload-ID assignments (shared by every chain).
    void setHorusPayloadIds(std::shared_ptr<const HorusPayloadIdTable> table);
    // The channel IQ of this chain, centred on the listen frequency, BEFORE
    // the DC notch (a tone of a narrow FSK signal may sit on DC). Ignored
    // while both lanes are disabled.
    void pushAmateurIQ(const Complex* samples, size_t count, double sampleRate);
    bool amateurEnabled() const { return amateur_ != nullptr; }
    const AmateurLanes* amateurLanes() const { return amateur_.get(); }

    // Forget every piece of cross-frame decode state: the per-decoder
    // accumulators (DFM serial/position, RS41 calibration) and the lanes'
    // buffered audio/IQ, chip-clock locks, tone estimates, and the FM/MF
    // claim ledger. Called when the host retunes to a different frequency —
    // the next samples belong to a DIFFERENT signal, and nothing learned
    // from the previous sonde (above all a confirmed serial) may leak onto
    // it. The M10/M20 decoder is stateless per frame (nothing to clear);
    // framesEmitted() survives (lifetime statistic, not signal state).
    void reset();

    // Push hard bits (0/1) recovered from the FM-demodulated audio at the
    // given audio sample rate. The clock-recovery samples-per-bit is derived
    // per-type from the registry baud; we approximate by trying the dominant
    // baud and forwarding bits.
    void pushAudio(const float* samples, size_t count, double sampleRate);

    // Push the CHANNELIZED complex IQ (the same channel the FM discriminator
    // is fed from, at the same rate and block framing as pushAudio). Optional:
    // hosts that only have discriminator audio simply never call it. When
    // present it feeds the non-coherent per-tone matched-filter lanes, which
    // decode 2FSK types ~3 dB deeper than the discriminator (which has a
    // threshold near 10 dB CNR). Frames found by both front ends are
    // de-duplicated; each is decoded and emitted once.
    void pushChannelIQ(const Complex* samples, size_t count, double sampleRate);

    // Packet-radio frame (sonde_push_radio_symbols; additive). RS41: the
    // header bytes are prepended and the frame goes to the RS41 path's own
    // decoder (its calibration store and trust gates; RS41Demod::
    // decodeRawFrame). DFM: the registry header is prepended, the data bits
    // (every second chip) go to the DFM decoder with the frame slot taken
    // from in.time_us. Telemetry is stamped with the radio's RSSI and
    // frequency error and leaves through the telemetry callback, as from
    // the sample paths. The sample lanes are not touched.
    void pushRadioSymbols(const RadioSymbols& in);

    uint64_t framesEmitted() const { return rs41_.framesEmitted(); }

private:
    // Per-profile clock-recovery lane for the non-RS41 sonde types. Each lane
    // slices bits at its own baud rate and scans for its registry header.
    struct Lane {
        const SondeProfile* profile = nullptr;
        double spb = 0.0;            // samples per bit at the current rate
        double bit_pos = 0.0;        // fractional start of the next bit
        std::vector<float> audio;    // residual audio for this lane
        std::vector<uint8_t> bits;   // recovered hard bits
        size_t scanned = 0;          // header-scan cursor into bits
        // Manchester (DFM) lane state: the sync/slice search runs in the
        // sample domain, not on pre-sliced bits (see pushManchesterLane).
        std::vector<double> csum;    // prefix sums of `audio`
        // Nominal header grid; rebuilt with the lane's immutable spb/profile.
        // Frame slicing uses its separate re-locked grid, never this cache.
        std::vector<size_t> header_ends;
        std::vector<uint8_t> header_bits;
        size_t scan = 0;             // sample-domain scan cursor
        double clock_rel = 0.0;      // locked chip-clock offset (relative)
        uint64_t base = 0;           // stream index of buffer[0] (audio / iq)

        // --- Matched-filter (channel-IQ) lane state, used when mf == true ---
        // Soft chips come from two per-tone correlators instead of the FM
        // discriminator: mix the channel to each FSK tone, one-chip complex
        // window sum via prefix sums, chip = sign(|hi window| - |lo window|).
        bool mf = false;
        std::vector<Complex> iq;     // residual channel IQ
        // Complex prefix sums of the tone-mixed channel ([0] = hi, [1] = lo):
        // any chip window is then two complex subtractions + two norms, O(1),
        // for the header scan and the frame slicer alike.
        std::vector<std::complex<double>> mfsum[2];
        std::complex<double> mfphase[2] = {{1.0, 0.0}, {1.0, 0.0}};
        std::complex<double> mfstep[2] = {{1.0, 0.0}, {1.0, 0.0}};
        double tone_hi_hz = 0.0;     // estimated FSK tone frequencies within
        double tone_lo_hz = 0.0;     // the channel (relative to channel DC)
        bool tones_valid = false;
        std::vector<Complex> tone_buf;   // PSD block for tone estimation
        double tone_refresh = 0.0;       // samples until the next re-estimate
#if SONDE_EMBEDDED
        // Embedded biphase (M10/M20) lane: streaming integrate-and-dump with
        // a float accumulator and a Q24 chip clock (no per-sample double, no
        // audio buffering), plus the packed last-32-chip register per chip
        // so the header test is one XOR + popcount.
        float e_acc = 0.0f;
        uint64_t e_end_q = 0;        // Q24 end of the current chip (stream)
        uint64_t e_step_q = 0;       // Q24 samples per chip
        uint32_t e_left = 0;         // samples left in the current chip
        uint32_t e_reg = 0;
        std::vector<uint32_t> e_regs; // e_regs[i]: chips i-31..i, i = LSB
#endif
    };

    void setupLanes(double sampleRate);
    void setupManchesterHeader(Lane& lane);
    void pushLane(Lane& lane, const float* samples, size_t count);
    void processLane(Lane& lane);
    // Attempt one frame decode at lane.bits[pos]. Returns true when the frame
    // was consumed (decoded or definitively rejected); false when more bits
    // are needed. `advance` receives the scan-cursor step.
    bool tryLaneFrameAt(Lane& lane, size_t pos, size_t& advance);

    // Manchester (DFM) lane: sample-accurate header sync + timing search.
    // Shared by the FM-audio lane and the matched-filter lane; only the soft
    // chip metric differs (see softChip).
    void pushManchesterLane(Lane& lane, const float* samples, size_t count);
    void processManchesterLane(Lane& lane);
    // Chip-level header agreement of one integrate-and-dump grid anchored at
    // sample offset `t` (-1 = too many chip errors to be a sync candidate).
    int manchesterHeaderAgreementAt(const Lane& lane, size_t t) const;
    // Soft decision for the chip window [c0, c1): only the SIGN is meaningful
    // (positive = a '1' chip in normal polarity). FM lane: discriminator
    // integrate-and-dump. MF lane: per-tone window energy difference.
    double softChip(const Lane& lane, size_t c0, size_t c1) const;
    // Samples currently buffered for the lane's Manchester scan.
    size_t laneSamples(const Lane& lane) const {
        return lane.mf ? lane.iq.size() : lane.audio.size();
    }
    bool sliceManchesterChips(const Lane& lane, double start, double spc,
                              size_t nchips, int pol, uint8_t* chips) const;

    // Matched-filter lanes (fed by pushChannelIQ).
    void setupMfLanes(double sampleRate);
    void pushMfLane(Lane& lane, const Complex* samples, size_t count);
    void updateMfSums(Lane& lane);   // extend the per-tone prefix sums
    bool estimateMfTones(Lane& lane); // PSD peak-pick over lane.tone_buf

#if SONDE_EMBEDDED
    // Embedded profile: the Manchester (DFM) lanes run
    // on EmbeddedManchesterLane (integer, grid-searched; see
    // dfm_lane_embedded.h) and the biphase lanes on the streaming
    // integrate-and-dump below. The reference lane code is not used.
    struct EmbeddedManchester {
        const SondeProfile* profile = nullptr;
        EmbeddedManchesterLane lane;
    };
    class DfmFrameSink final : public ManchesterFrameSink {
    public:
        explicit DfmFrameSink(MultiDemod& owner) : owner_(owner) {}
        bool tryManchesterFrame(const uint8_t* bits, size_t nbits,
                                int64_t slot) override;
    private:
        MultiDemod& owner_;
    };
    void setupEmbeddedManchester(std::vector<EmbeddedManchester>& lanes,
                                 EmbeddedManchesterLane::Mode mode,
                                 double sampleRate);
    void pushLaneEmbedded(Lane& lane, const float* samples, size_t count);
    void processLaneEmbedded(Lane& lane);
    std::vector<EmbeddedManchester> emb_fm_;
    std::vector<EmbeddedManchester> emb_mf_;
    std::unordered_map<int, ManchesterClaims> emb_claims_;
    DfmFrameSink dfm_sink_{*this};

public:
    // Diagnostics: the embedded Manchester lanes (FM audio, channel IQ).
    const std::vector<EmbeddedManchester>& embeddedAudioLanes() const { return emb_fm_; }
    const std::vector<EmbeddedManchester>& embeddedIqLanes() const { return emb_mf_; }

private:
#endif

    RS41Demod rs41_;                 // full RS41 path (header/clock/frame)
    DFMDecoder dfm_;
    M10Decoder m10_;
    TelemetryCb on_telemetry_;
    std::vector<Lane> lanes_;
    std::vector<Lane> mf_lanes_;     // matched-filter lanes (channel IQ)
    // Per-type stream position just past the last decoded Manchester frame.
    // The FM and MF lanes see the same stream (1 audio sample per channel
    // sample), so whichever lane decodes a frame first claims it and the
    // other skips it — each off-air frame is decoded and emitted once.
    std::unordered_map<int, uint64_t> claim_end_;
    double rate_ = 0.0;
#if !SONDE_EMBEDDED
    // pushAudio(): the block with its samples brought into range; filled
    // only for a block that has one outside it.
    std::vector<float> audio_clean_;
#endif
    double lanes_rate_ = 0.0;        // sample rate lanes_ was built for
    double mf_rate_ = 0.0;           // sample rate mf_lanes_ was built for
    bool rs41_enabled_ = true;
    bool other_enabled_ = true;
    // AFSK lanes: allocated only while enabled.
    std::unique_ptr<AfskLanes> afsk_;
    // Amateur lanes: allocated only while enabled.
    std::unique_ptr<AmateurLanes> amateur_;
    std::shared_ptr<const HorusPayloadIdTable> horus_ids_;
    std::function<int64_t()> wall_clock_;
    double listen_hz_ = 0.0;
};

} // namespace sonde

#endif // SONDE_MULTI_DEMOD_H
