// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Embedded (SONDE_EMBEDDED) Manchester/DFM lane for the ESP32-P4: no
// per-sample double, integer prefix sums, O(1)-per-sample work.
//
// Air interface (from dfm_decoder.cpp / sonde_registry.cpp): 2500 chips/s
// 2FSK, Manchester (bit 1 = chips 01, bit 0 = chips 10, i.e. the bit is the
// sign of chip2 - chip1), frames of 560 chips = 280 bits = 224 ms sent back
// to back, sync = the first 32 chips (0x45CF after Manchester decode). Units
// transmit in either FSK sense, so both polarities are searched.
//
// Pipeline per lane (FM-audio lane and matched-filter channel-IQ lane share
// everything below the soft chip metric):
//
//  1. Soft chip metric as integer prefix sums (uint32, wrap-around exact):
//     - audio lane: quantized discriminator output, window = S[b] - S[a];
//     - IQ lane: input boxcar-decimated by M (so ~8..16 samples per chip),
//       mixed against the two estimated FSK tones with a 32-bit phase
//       accumulator + Q12 sine table, four prefix sums (hi/lo, re/im);
//       window = |Shi[b]-Shi[a]|^2 - |Slo[b]-Slo[a]|^2 (int64).
//  2. Header search on a chip-phase grid only: kPhases sub-slots per chip;
//     at every sub-slot boundary the Manchester BIT ending there is decided
//     as sign(chip2 - chip1) (full-bit matched filter: ~3 dB over a single
//     chip, immune to a discriminator DC offset), shifted into one of
//     2*kPhases 16-bit hypothesis registers, and compared with 0x45CF by
//     XOR + popcount <= kHeaderBitErrors (either polarity).
//  3. On a hit (and only then) the frame is waited for, the header timing is
//     refined by maximising the soft header correlation over sample offsets,
//     and the 280 bits are sliced with a small phase/chip-clock candidate
//     search (nearest-first around the last locked clock). The 16-bit header
//     is checked before the remaining 264 bits are sliced. The DFM decoder
//     (exact header + Hamming(8,4) + correction gates) stays the arbiter.
//
// Everything after quantization is integer arithmetic, so given identical
// float input the lane's decisions are identical on every platform.

#ifndef SONDE_DFM_LANE_EMBEDDED_H
#define SONDE_DFM_LANE_EMBEDDED_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sonde {

// Receives one sliced Manchester frame candidate: `bits` are the 280
// post-Manchester bits (0/1), `slot` the frame's index on the nominal
// frame-slot grid (input-sample start / (560 chips at the nominal rate)).
// Returns true when the frame decoded (the lane then locks and claims it).
class ManchesterFrameSink {
public:
    virtual ~ManchesterFrameSink() = default;
    virtual bool tryManchesterFrame(const uint8_t* bits, size_t nbits,
                                    int64_t slot) = 0;
};

// Frames already decoded for one sonde type, by ANY of its lanes, as stream
// intervals [start, end) in input samples. Both lanes of a type (FM audio and
// channel IQ) see the same stream one sample per sample, so a frame one lane
// decoded is skipped by the other -- and, unlike a single high-water mark, a
// frame the first lane FAILED in the middle of a push is still tried by the
// second.
struct ManchesterClaims {
    static constexpr int kSlots = 16;
    uint64_t start[kSlots] = {};
    uint64_t end[kSlots] = {};
    int count = 0;
    int next = 0;
    void clear() { count = next = 0; }
    void add(uint64_t s, uint64_t e) {
        start[next] = s;
        end[next] = e;
        next = (next + 1) % kSlots;
        if (count < kSlots) ++count;
    }
    // A header candidate starting at `s` belongs to a claimed frame when it
    // lies in [start - tol, end - tol): the frame itself (or a timing alias
    // of its sync) or something inside its body. Returns that frame's end.
    bool find(uint64_t s, uint64_t tol, uint64_t* endOut) const {
        for (int i = 0; i < count; ++i) {
            const uint64_t lo = start[i] > tol ? start[i] - tol : 0;
            const uint64_t hi = end[i] > tol ? end[i] - tol : 0;
            if (s >= lo && s < hi) {
                if (endOut) *endOut = end[i];
                return true;
            }
        }
        return false;
    }
};

// Per-lane counters (diagnostics, benches, tests).
struct EmbeddedLaneStats {
    uint64_t samples = 0;     // input samples consumed
    uint64_t boundaries = 0;  // sub-slot boundaries evaluated
    uint64_t hits = 0;        // header hypothesis hits
    uint64_t attempts = 0;    // hits that reached refinement + slicing
    uint64_t candidates = 0;  // timing candidates sliced (header-checked)
    uint64_t full_slices = 0; // candidates whose header matched
    uint64_t decoded = 0;     // frames the sink accepted
    uint64_t claim_skips = 0; // hits inside a frame the sibling lane decoded
};

class EmbeddedManchesterLane {
public:
    enum class Mode : uint8_t { Audio, ChannelIq };

    // Sub-slot boundaries per chip (header-search phase hypotheses): the
    // default, and the largest value configure() accepts.
    static constexpr int kPhases = 4;
    static constexpr int kMaxPhases = 8;
    // Bit errors tolerated in the 16-bit decoded header during the search.
    static constexpr int kHeaderBitErrors = 1;
    static constexpr int kFrameChips = 560;
    static constexpr int kFrameBits = 280;

    EmbeddedManchesterLane();

    // (Re)build for `mode` at `sampleRate` (input samples/s) for a
    // Manchester profile with `chipRate` chips/s and the `headerChips`
    // registry pattern ("1001...", 32 chips, Manchester-valid). `phases`
    // (4 or 8; 0 = kPhases) sets the header-search grid density. Returns
    // false (lane inert) when the rate is too low or the header unusable.
    // All double arithmetic of the lane happens here, never per sample.
    bool configure(Mode mode, double sampleRate, int chipRate,
                   const char* headerChips, int headerLen, int phases = 0);
    bool configured() const { return configured_; }
    double sampleRate() const { return rate_; }
    int decimation() const { return static_cast<int>(m_); }
    int phases() const { return static_cast<int>(phases_); }

    // Forget all stream state (buffers, grid, lock, tone estimate).
    void reset();

    // Feed discriminator audio (Mode::Audio) or channel IQ (Mode::ChannelIq).
    // `claims` is the per-type ledger of decoded frames shared by the lanes
    // of a type (see ManchesterClaims).
    void pushAudio(const float* x, size_t n, ManchesterFrameSink& sink,
                   ManchesterClaims& claims);
    void pushIq(const std::complex<float>* x, size_t n,
                ManchesterFrameSink& sink, ManchesterClaims& claims);

    const EmbeddedLaneStats& stats() const { return stats_; }
    bool tonesValid() const { return tones_valid_; }
    float toneHiHz() const { return tone_hi_hz_; }
    float toneLoHz() const { return tone_lo_hz_; }

private:
    struct FmMetric;
    struct MfMetric;

    void restartGrid(uint64_t posQ);
    void appendAudioChunk(const float* x, size_t n);
    void appendIqChunk(const std::complex<float>* x, size_t n);
    void mixRetained();
    bool estimateTones();
    bool gridAudio();
    bool gridIq();
    bool onHit(uint64_t hereQ, int pol);
    bool plateauStep(int pol, uint64_t base, uint32_t hereUsed, uint32_t hereFrac);
    template <class Mt> void scan(ManchesterFrameSink& sink, ManchesterClaims& claims);
    template <class Mt> void attempt(ManchesterFrameSink& sink, ManchesterClaims& claims);
    uint64_t oldestValid() const {
        const uint64_t ring = n_ >= cap_ - 1 ? n_ - (cap_ - 1) : 0;
        return ring > valid_from_ ? ring : valid_from_;
    }

    // --- configuration (set by configure) ---
    bool configured_ = false;
    Mode mode_ = Mode::Audio;
    double rate_ = 0.0;          // input sample rate
    uint32_t m_ = 1;             // input samples per internal sample (IQ lane)
    uint32_t phases_ = kPhases;  // sub-slots per chip
    uint32_t warm_ = 0;          // boundaries before every register holds 16 bits
    uint64_t spc_q_ = 0;         // internal samples per chip, Q24
    uint32_t sub_int_ = 0;       // sub-slot step: integer samples
    uint32_t sub_frac_ = 0;      //   + fraction, Q32
    uint64_t spcc_q_[5] = {};    // chip-clock candidates, Q24
    uint64_t dph_q_[5] = {};     // timing offsets (two's complement, Q24)
    uint64_t span_q_ = 0;        // samples a frame attempt needs past start
    uint64_t slot_q_ = 0;        // INPUT samples per frame slot, Q24
    uint32_t chip_in_ = 1;       // input samples per chip (integer part)
    int refine_r_ = 1;           // sub-slot timing uncertainty (internal samples)
    int hdr_chips_ = 0;          // header length in chips (32)
    uint32_t hdr16_ = 0;         // decoded header bits (0x45CF)
    int8_t hdr_c_[64] = {};      // header chip template, +1/-1
    int32_t hdr_e_[65] = {};     // round(k * spc), k = 0..hdr_chips
    uint32_t cap_ = 0;           // ring capacity (power of two)
    uint32_t mask_ = 0;

    // --- stream state ---
    uint64_t n_ = 0;             // internal samples available (prefix index)
    uint64_t valid_from_ = 0;    // oldest prefix index ever written
    uint32_t acc_ = 0;           // audio prefix accumulator
    std::vector<uint32_t> cs_;   // audio prefix sums ring
    // IQ lane: decimation, raw ring (until the first tone estimate), mixer,
    // four interleaved prefix sums (hi re/im, lo re/im).
    uint32_t dec_count_ = 0;
    int32_t dec_re_ = 0, dec_im_ = 0;
    uint64_t n_raw_ = 0;         // decimated samples appended
    std::vector<int32_t> raw_;   // interleaved re/im, ring of cap_
    uint32_t ph_hi_ = 0, ph_lo_ = 0, inc_hi_ = 0, inc_lo_ = 0;
    uint32_t s_acc_[4] = {};
    std::vector<uint32_t> ms_;
    bool tones_valid_ = false;
    float tone_hi_hz_ = 0.0f, tone_lo_hz_ = 0.0f;
    std::vector<std::complex<float>> tone_buf_;
    uint32_t tone_hold_ = 0;     // internal samples until the next estimate
    uint32_t tone_hold_len_ = 0;
    uint32_t fft_n_ = 0;
    uint32_t tone_block_ = 0;
    float internal_rate_ = 0.0f;
    std::vector<float> fft_win_, fft_cos_, fft_sin_, fft_re_, fft_im_, psd_;
    std::vector<uint16_t> fft_rev_;

    // Header-search grid: next boundary at gint_ + gfrac_ / 2^32.
    uint64_t gint_ = 0;
    uint32_t gfrac_ = 0;
    uint32_t j_ = 0;             // boundaries since the last restart
    uint32_t pvf_[2 * kMaxPhases] = {};      // audio: prefix at boundary
    int32_t chipf_[2 * kMaxPhases] = {};     // audio: chip ending there
    uint32_t pvm_[2 * kMaxPhases][4] = {};   // IQ: prefixes at boundary
    int64_t chipm_[2 * kMaxPhases] = {};     // IQ: chip ending there
    uint32_t reg_[2 * kMaxPhases] = {};      // bit history per hypothesis
    // Hit plateau being collected (see plateauStep).
    uint32_t plat_left_ = 0;     // boundaries left in the window (0 = idle)
    int plat_pol_ = 1;
    uint64_t plat_first_ = 0, plat_last_ = 0; // Q24 hit positions
    // Pending hit (waiting for the frame's samples).
    bool pend_ = false;
    int pend_pol_ = 1;
    uint64_t pend_start_q_ = 0;  // estimated header start, Q24
    uint64_t pend_need_ = 0;     // n_ required for the attempt
    bool fail_valid_ = false;
    uint64_t fail_start_q_ = 0;  // last failed header start (no re-attempt)
    int locked_rel_ = 0;         // clock candidate index that last decoded

    EmbeddedLaneStats stats_;
};

} // namespace sonde

#endif // SONDE_DFM_LANE_EMBEDDED_H
