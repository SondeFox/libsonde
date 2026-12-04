// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 bit-level demodulator: consumes FM-demodulated audio and produces
// complete RS41 frames. Pipeline:
//   FM audio -> sample-accurate 64-bit header correlation (matched filter
//   over one-symbol integrate windows) -> per-frame symbol-clock search
//   (sampling phase + small baud-rate offsets) -> fractional integrate-and-
//   dump bit slice -> frame extraction (320/518 bytes) -> RS41Decoder

#ifndef SONDE_RS41_DEMOD_H
#define SONDE_RS41_DEMOD_H

#include "numeric_profile.h"
#include "rs41_decoder.h"
#include "rs41_protocol.h"
#include "types.h"

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace sonde {

class RS41Demod {
public:
    RS41Demod();

    // Set the expected audio sample rate (Hz). The symbol clock derives
    // samples-per-bit = sample_rate / 4800.
    void setSampleRate(double sr);

    // Feed real FM-demodulated audio samples. Emits a Telemetry for every
    // frame whose header correlates and that decodes with valid CRC.
    using TelemetryCb = std::function<void(const Telemetry&)>;
    void setTelemetryCallback(TelemetryCb cb) { on_telemetry_ = std::move(cb); }

    void pushAudio(const float* samples, size_t count);

    // Drop the buffered audio and every learned/accumulated cross-signal
    // quantity: the symbol-clock offset and the decoder's calibration store
    // belong to the signal we just left. Called on a retune. The lifetime
    // counters (framesEmitted/framesCrcOk) survive — they are statistics,
    // not signal state.
    void reset();

    // Packet-radio path (sonde_push_radio_symbols; additive): decode one raw
    // frame a radio captured after its own sync match. `frame` holds `avail`
    // bytes (320..518) exactly as off the air: the 8 header bytes in clear,
    // the body still whitened. The length is chosen as in the audio path
    // (the AUX packet probe at 0x12B selects 518 when that many bytes are
    // present); when the FRAME packet fails at that length the other one is
    // tried. Only the selected candidate enters the stateful decoder
    // (calibration store, identity gates). Returns true and fills `out` when
    // the decoder accepted the frame; nothing is emitted through the
    // callback (the caller stamps and emits). Counts as one attempt.
    bool decodeRawFrame(const uint8_t* frame, size_t avail, Telemetry& out);

    // Number of full frame decode attempts (header-synced) since construction.
    uint64_t framesEmitted() const { return frames_emitted_; }
    uint64_t framesCrcOk() const { return frames_crc_ok_; }
    // Timing candidates handed to RS41Decoder::inspectFrame (RS decode + CRC)
    // since construction: the retry-storm metric.
    uint64_t inspectCalls() const { return inspect_calls_; }

private:
    static constexpr int kClockCandidates = 13;   // 0, +/-1e-4 .. +/-6e-4
    static constexpr int kPhaseCandidates = 5;    // 0, +/-1, +/-2 samples
    static constexpr int kCandidates = kClockCandidates * kPhaseCandidates;
    static constexpr size_t kStdBits = static_cast<size_t>(rs41::kNDataLen) * 8u;
    static constexpr size_t kMaxBits = static_cast<size_t>(rs41::kFrameLenMax) * 8u;

#if SONDE_EMBEDDED
    // Embedded profile: Q16 fixed-point prefix sums with
    // wrap-around arithmetic. Every window the demod evaluates spans at most
    // one symbol, so a window difference never overflows int32 and the sums
    // need no rebasing when the buffer front is trimmed.
    using Sum = uint32_t;
#else
    // Reference profile: double prefix sums, rebuilt from the buffer front
    // whenever the front moves so every window sum keeps the exact rounding
    // of a per-push rebuild (byte-identical output).
    using Sum = double;
#endif

    void process();
    // Extend the prefix sums over newly buffered samples.
    void appendSamples(const float* samples, size_t count);
    // Drop up to `drop` samples from the buffer front (sums stay
    // window-exact); returns how many were dropped (the embedded profile
    // may defer a trim that would need an overlapping move).
    size_t trimFront(size_t drop);
    size_t bufferedSamples() const { return csum_.empty() ? 0 : csum_.size() - 1; }
    // Count of the 64 header symbol positions whose integrate-and-dump sign
    // matches the sync pattern when sliced starting at sample t with the
    // nominal symbol period. A near-64 count is a normal-polarity header, a
    // near-zero count an inverted one (units transmit in either FSK sense,
    // and a spectrum-conjugating receive chain flips the sense again).
    // Returns -1 early once NEITHER polarity can still match.
    int headerAgreementAt(size_t t) const;
    // Same value for the scan-cursor trigger test. The embedded profile with
    // an integer samples-per-bit answers it from per-phase shift registers
    // of window signs (one shift and one 64-bit popcount per sample) instead
    // of up to 64 window sums; anything the registers cannot cover exactly
    // falls back to headerAgreementAt.
    int headerTrigger(size_t t);
    // Advance t over [t, tend) to the first position whose trigger value is
    // >= 0 and return that value; -1 (t == tend) when none. Equivalent to
    // calling headerTrigger at every position in order.
    int scanTriggers(size_t& t, size_t tend);
    // Fractional integrate-and-dump of nbits symbols starting at (possibly
    // fractional) sample `start` with symbol period `spb`, in FSK polarity
    // `pol`. The caller has checked the span is buffered.
    void sliceBits(double start, double spb, size_t nbits, int pol,
                   uint8_t* bits) const;
    // Attempt to decode one frame whose header starts at sample `start`,
    // sliced in polarity `pol`. Searches sampling phase and symbol-clock
    // offset candidates, memoising every candidate outcome for this sync so
    // a retry after more audio only evaluates the candidates that lacked it.
    enum class TryResult { Decoded, Failed, NeedAudio };
    TryResult tryDecodeAt(size_t start, int pol, double& frame_end);
    void armSyncMemo(size_t start, int pol);

    double sample_rate_ = 48000.0;
    double spb_ = 10.0;          // nominal samples per bit (sample_rate / 4800)
    double spb_rel_ = 0.0;       // learned relative symbol-clock offset
    size_t hdr_span_ = 0;        // widest span one header correlation touches
    size_t sym_ = 1;             // whole samples per symbol (plateau search)
    // Nominal header grid: hdr_ends_[i] = llround((i + 1) * spb_).
    std::array<size_t, 64> hdr_ends_{};
#if !SONDE_EMBEDDED
    std::vector<float> audio_;   // rolling buffer of unconsumed audio
#endif
    std::vector<Sum> csum_;      // csum_[i] = sum(audio[0..i)) (window-exact)
    size_t scan_pos_ = 0;        // next sample index to test for header sync
#if SONDE_EMBEDDED
    // Header-trigger shift registers (headerTrigger). Positions absolute.
    void resetTriggerRegisters();
    uint64_t base_ = 0;          // absolute stream index of csum_[0]
    uint32_t reg_spb_ = 0;       // integer samples per bit, 0 = unusable
    std::vector<uint64_t> regs_; // per phase: newest window sign in bit 0
    uint64_t reg_next_ = 0;      // absolute start of the next window to shift in
    uint32_t reg_phase_ = 0;     // reg_next_ mod reg_spb_
    uint64_t reg_valid_from_ = 0;  // registers exact for triggers at t >= this
    uint64_t hdr_mask_ = 0;      // header bit i at register bit 63 - i
#endif
    // Bumped whenever the buffer front moves or the buffer is cleared: every
    // memoised result below is valid only for the generation it was made in.
    uint64_t gen_ = 0;

    // Header trigger + plateau result for the current scan position.
    struct PendingSync {
        bool valid = false;
        uint64_t gen = 0;
        size_t scan_pos = 0;
        size_t sync = 0;
        int pol = 0;
    } pending_;

    // Per-sync candidate memo.
    struct CandidateSlot {
        enum State : uint8_t { kPendingStd, kPendingExt, kDone } state = kDone;
        size_t need_std = 0;     // csum_.size() needed for the standard slice
        size_t need_max = 0;     // csum_.size() needed for the extended slice
    };
    struct SyncMemo {
        bool valid = false;
        uint64_t gen = 0;
        size_t sync = 0;
        int pol = 0;
        double spb_rel = 0.0;
        double rels[kClockCandidates] = {};
        CandidateSlot slots[kCandidates];
        bool best_present = false;
        int best_index = 0;
        int best_header_errors = 0;
        RS41FrameQuality best_quality{};
        std::array<uint8_t, rs41::kFrameLenMax> best_frame{};
        size_t best_frame_bytes = 0;
        double best_rel = 0.0;
        double best_start = 0.0;
        double best_spb = 0.0;
    } memo_;

    // Preallocated per-chain scratch (no per-push heap, small task stacks).
    std::array<uint8_t, kMaxBits> bits_{};
    std::array<uint8_t, rs41::kFrameLenMax> frame_{};

    // 64-bit sync pattern, one bit per element (the header is transmitted
    // un-whitened, so the on-air bits equal rs41::kHeaderBits).
    uint8_t header_bits_[64] = {};

    uint64_t frames_emitted_ = 0;
    uint64_t frames_crc_ok_  = 0;
    uint64_t inspect_calls_  = 0;
    TelemetryCb on_telemetry_;
    RS41Decoder decoder_;
};

// Process-wide total of RS41Demod inspectFrame calls (relaxed atomic; test
// and QEMU-harness diagnostic for chains the caller cannot reach directly).
uint64_t rs41InspectCallsTotal();

// Test knob (default on): stop the timing-candidate search once a candidate
// has the top possible rank. Output-identical either way; off restores the
// exhaustive candidate budget the retry-storm tests compare against.
void rs41SetCandidateEarlyStop(bool enabled);

// Test knob (default on; embedded profile only): answer the scan trigger
// from the shift registers. Off forces the direct correlation everywhere.
void rs41SetTriggerRegisters(bool enabled);

} // namespace sonde

#endif // SONDE_RS41_DEMOD_H
