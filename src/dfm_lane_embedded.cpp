// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// See dfm_lane_embedded.h for the design. Fixed-point conventions:
//  - frame/timing positions are Q40.24 (uint64): integer part = sample index,
//    24 fractional bits; the search grid steps in (integer, Q32 fraction)
//    pairs and samples at floor(position); slicing samples at round(pos);
//  - prefix sums are uint32 and wrap; every window value is the difference of
//    two prefix values, exact as long as the true window fits in int32 (the
//    quantization scales below guarantee that).
// Per-sample and per-boundary work is 32-bit integer only (plus the float
// quantization multiply); int64 appears per boundary only in the IQ lane's
// energies, and double only in configure().

#include "dfm_lane_embedded.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

// No implicit FP contraction in the only float arithmetic with sums of
// products (the tone estimator), so host and P4 builds round identically.
// Clang: file-wide pragma. GCC: a per-function attribute on estimateTones()
// (a file-wide `#pragma GCC optimize` also changes inlining elsewhere; it
// cost ~3 % in the hot loops when tried).
#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#define SONDE_NO_FP_CONTRACT
#elif defined(__GNUC__)
#define SONDE_NO_FP_CONTRACT __attribute__((optimize("fp-contract=off")))
#else
#define SONDE_NO_FP_CONTRACT
#endif

#ifdef SONDE_DFM_LANE_TRACE
#include <cstdio>
#define LANE_TRACE(...) std::fprintf(stderr, __VA_ARGS__)
#else
#define LANE_TRACE(...) ((void)0)
#endif

namespace sonde {

namespace {

constexpr uint64_t kOne = uint64_t(1) << 24;       // 1.0 in Q24
constexpr uint64_t kHalf = uint64_t(1) << 23;      // 0.5 in Q24
constexpr size_t kChunk = 1024;                    // internal samples per step
constexpr float kAudioScale = 8192.0f;             // audio Q13 (|x| <= 4 rad)
constexpr float kIqScale = 4096.0f;                // IQ Q12 (|x| <= 8)
constexpr float kQMax = 32767.0f;
constexpr int kSinBits = 10;                       // 1024-entry sine table
constexpr int kSinSize = 1 << kSinBits;
constexpr int kSinQ = 12;                          // Q12 sine values
constexpr int64_t kNone = std::numeric_limits<int64_t>::min();

// Chip-clock candidates (fraction of nominal), same set as the reference
// lane: 200 ppm granularity keeps the residual drift across a 560-chip frame
// well under a tenth of a chip. kRelOrder[locked] lists them nearest-first
// around the last locked one (ties: the order of kClockRels).
constexpr double kClockRels[5] = {0.0, 2e-4, -2e-4, 4e-4, -4e-4};
constexpr int8_t kRelOrder[5][5] = {
    {0, 1, 2, 3, 4}, {1, 0, 3, 2, 4}, {2, 0, 4, 1, 3},
    {3, 1, 0, 2, 4}, {4, 2, 0, 1, 3},
};
// Timing offsets around the refined header start, in chips.
constexpr double kPhaseOffsetsChips[5] = {0.0, 1.0 / 24, -1.0 / 24, 2.0 / 24,
                                          -2.0 / 24};

// Matched-filter tone estimation (reference parity: Welch periodogram of
// 16 segments, Hann window, strongest bin + strongest bin at a plausible
// 2FSK shift, parabolic refinement, re-estimated every 1.5 s).
constexpr int kToneSegments = 16;
constexpr float kToneHoldSeconds = 1.5f;
constexpr float kToneSearchHz = 8000.0f;
constexpr float kToneMinSepHz = 1500.0f;
constexpr float kToneMaxSepHz = 12000.0f;

// popcount(x) <= kHeaderBitErrors (1): x has at most one bit set.
inline bool fewBits(uint32_t x) { return (x & (x - 1u)) == 0u; }

// A sample as an integer: clipped to +/-kQMax, and 0 (silence) for one that
// is not a number.
inline int32_t quant(float v, float scale) {
    float q = v * scale;
    if (q != q) q = 0.0f;
    q = std::fmax(q, -kQMax);
    q = std::fmin(q, kQMax);
    return static_cast<int32_t>(q);
}

// Q12 sine table with a quarter-wave tail so cos(i) = tab[i + 256].
// Unit phasors e^{j*2*pi*k/n}, k = 0..count-1, for n a power of two >= 4,
// with IEEE basic operations only (no libm: identical on every platform,
// and ~10x cheaper than sin/cos in soft double on the P4): cos/sin(2*pi/n)
// by repeated half-angle from pi/2, then the rotation recurrence restarted
// from the exact quadrant points every n/4 steps. Streams f(k, cos, sin).
template <typename F>
void forEachUnitPhasor(uint32_t n, uint32_t count, F&& f) {
    double cd = 0.0, sd = 1.0; // 2*pi/4
    for (uint32_t m = 4; m < n; m <<= 1) {
        const double ch = std::sqrt(0.5 * (1.0 + cd));
        sd = sd / (2.0 * ch);
        cd = ch;
    }
    const uint32_t q = n / 4;
    static constexpr double kQc[4] = {1.0, 0.0, -1.0, 0.0};
    static constexpr double kQs[4] = {0.0, 1.0, 0.0, -1.0};
    double x = 1.0, y = 0.0;
    for (uint32_t k = 0; k < count; ++k) {
        if (k % q == 0) {
            x = kQc[(k / q) & 3u];
            y = kQs[(k / q) & 3u];
        }
        f(k, x, y);
        const double nx = x * cd - y * sd;
        y = x * sd + y * cd;
        x = nx;
    }
}

void unitPhasors(uint32_t n, uint32_t count, double* c, double* s) {
    forEachUnitPhasor(n, count, [c, s](uint32_t k, double x, double y) {
        c[k] = x;
        s[k] = y;
    });
}

struct SinTable {
    int16_t v[kSinSize + kSinSize / 4];
    // Streamed, same values: the former double c[1280], s[1280] scratch put
    // 20.5 KB on the stack of whichever task first built a lane (the Tab5
    // decode task).
    SinTable() {
        constexpr uint32_t kCount = kSinSize + kSinSize / 4;
        forEachUnitPhasor(kSinSize, kCount, [this](uint32_t i, double, double s) {
            const double v0 = s * (1 << kSinQ);
            v[i] = static_cast<int16_t>(v0 < 0.0 ? -static_cast<int32_t>(0.5 - v0)
                                                 : static_cast<int32_t>(v0 + 0.5));
        });
    }
};
const SinTable& sinTable() {
    static const SinTable t;
    return t;
}

inline uint64_t absDiff(uint64_t a, uint64_t b) { return a > b ? a - b : b - a; }

// Extended Hamming(8,4) check of a 280-bit DFM frame using the decoder's
// block geometry (dfm_decoder.cpp: CONF at bit 16 with 7 codewords, DAT1 at
// 72 and DAT2 at 176 with 13; bit b of codeword c at start + b*W + c;
// syndrome weight 0 clean, 1 or 3 one error, else uncorrectable).
//
// With `rel` (per-bit reliability |soft value|), a codeword with an
// uncorrectable (even-weight) syndrome gets its least reliable bit flipped
// when that leaves it correctable: a soft-assisted single erasure (Chase-1).
// A flip is charged as a correction, and the decoder's own trust gates are
// applied to the charged counts here (<= 5 per block, <= 11 per frame;
// dfm_decoder.cpp kMaxBlockCorrections / kMaxFrameCorrections), so a frame
// leaves this lane only if it would pass those gates with every flip
// counted -- the decoder then sees at most one error per codeword.
// Returns the charged correction count, or -1 when the frame cannot pass.
// Selection only: the decoder repeats the decode and applies its gates.
constexpr int kGateBlock = 5;
constexpr int kGateFrame = 11;
// Blocks (bit 0 CONF, 1 DAT1, 2 DAT2) where the soft flip is allowed. Not
// CONF: the serial assembly lives there, and a flip-enabled miscorrection
// there forged serials on the synthetic C/N sweep. A frame that needed any
// flip must also stay within SONDE_DFM_CHASE_FRAME_MAX charged corrections:
// on the sweeps flips then add frames without
// adding a single wrong published position or serial over the no-flip lane.
#ifndef SONDE_DFM_CHASE_BLOCKS
#define SONDE_DFM_CHASE_BLOCKS 0x6
#endif
constexpr unsigned kChaseBlocks = SONDE_DFM_CHASE_BLOCKS;
#ifndef SONDE_DFM_CHASE_FRAME_MAX
#define SONDE_DFM_CHASE_FRAME_MAX 4
#endif
constexpr int kChaseFrameMax = SONDE_DFM_CHASE_FRAME_MAX;

int dfmCorrections(uint8_t* bits, const uint32_t* rel) {
    static constexpr int kStart[3] = {16, 72, 176};
    static constexpr int kWidth[3] = {7, 13, 13};
    int corr = 0;
    bool anyFlip = false;
    for (int blk = 0; blk < 3; ++blk) {
        const int w = kWidth[blk];
        int blockCorr = 0;
        bool flipped = false;
        for (int c = 0; c < w; ++c) {
            uint8_t* p = bits + kStart[blk] + c;
            auto weightOf = [&]() {
                const int d0 = p[0], d1 = p[w], d2 = p[2 * w], d3 = p[3 * w];
                return (d1 ^ d2 ^ d3 ^ p[4 * w]) + (d0 ^ d2 ^ d3 ^ p[5 * w]) +
                       (d0 ^ d1 ^ d3 ^ p[6 * w]) + (d0 ^ d1 ^ d2 ^ p[7 * w]);
            };
            int weight = weightOf();
            if (weight == 0) continue;
            if (weight == 1 || weight == 3) {
                ++blockCorr;
                continue;
            }
            if (rel == nullptr || ((kChaseBlocks >> blk) & 1u) == 0) return -1;
            // Flip the least reliable bit of this codeword (ties: lowest b).
            int lb = 0;
            for (int b = 1; b < 8; ++b) {
                if (rel[kStart[blk] + c + b * w] < rel[kStart[blk] + c + lb * w]) lb = b;
            }
            p[lb * w] ^= 1u;
            weight = weightOf();
            if (weight != 1 && weight != 3) return -1; // still >= 2 errors
            blockCorr += 2; // the flip and the correction it enables
            flipped = true;
        }
        // A block the decoder would merely withhold (> 5) is fine without
        // flips; with flips it must stay inside the gate.
        if (flipped && blockCorr > kGateBlock) return -1;
        anyFlip = anyFlip || flipped;
        corr += blockCorr;
    }
    if (anyFlip && corr > kChaseFrameMax) return -1;
    return corr;
}

} // namespace

// Soft chip metrics for refinement and slicing. `at` loads the prefix
// values at internal index k (the caller guarantees k is inside the ring);
// `chip` is the window value between two loaded prefix points (positive =
// a '1' chip in the normal sense).
struct EmbeddedManchesterLane::FmMetric {
    static constexpr int kWords = 1;
    const uint32_t* cs;
    uint32_t mask;
    explicit FmMetric(const EmbeddedManchesterLane& l)
        : cs(l.cs_.data()), mask(l.mask_) {}
    void at(uint64_t k, uint32_t* out) const {
        out[0] = cs[static_cast<uint32_t>(k) & mask];
    }
    static int64_t chip(const uint32_t* a, const uint32_t* b) {
        return static_cast<int32_t>(b[0] - a[0]);
    }
};

struct EmbeddedManchesterLane::MfMetric {
    static constexpr int kWords = 4;
    const uint32_t* ms;
    uint32_t mask;
    explicit MfMetric(const EmbeddedManchesterLane& l)
        : ms(l.ms_.data()), mask(l.mask_) {}
    void at(uint64_t k, uint32_t* out) const {
        const uint32_t* p = ms + 4u * (static_cast<uint32_t>(k) & mask);
        out[0] = p[0];
        out[1] = p[1];
        out[2] = p[2];
        out[3] = p[3];
    }
    static int64_t chip(const uint32_t* a, const uint32_t* b) {
        const int32_t hr = static_cast<int32_t>(b[0] - a[0]);
        const int32_t hi = static_cast<int32_t>(b[1] - a[1]);
        const int32_t lr = static_cast<int32_t>(b[2] - a[2]);
        const int32_t li = static_cast<int32_t>(b[3] - a[3]);
        // Each square fits in 64 bits; their sum and difference are taken
        // modulo 2^64, as in gridIq(): the same value wherever the signed
        // expression has one.
        const auto sq = [](int32_t v) {
            return static_cast<uint64_t>(static_cast<int64_t>(v) * v);
        };
        return static_cast<int64_t>(sq(hr) + sq(hi) - sq(lr) - sq(li));
    }
};

EmbeddedManchesterLane::EmbeddedManchesterLane() { (void)sinTable(); }

bool EmbeddedManchesterLane::configure(Mode mode, double sampleRate,
                                       int chipRate, const char* headerChips,
                                       int headerLen, int phases) {
    configured_ = false;
    if (!(sampleRate > 0.0) || chipRate <= 0 || headerChips == nullptr ||
        headerLen != 32) {
        return false; // the search registers hold 16 decoded header bits
    }
    if (phases == 0) phases = kPhases;
    if (phases != 4 && phases != 8) return false;
    const double spcIn = sampleRate / static_cast<double>(chipRate);
    if (spcIn < 2.0) return false; // undersampled (reference rule)

    // Header: chip template and the Manchester-decoded bit pattern.
    hdr_chips_ = headerLen;
    hdr16_ = 0;
    for (int i = 0; i < headerLen; ++i) {
        hdr_c_[i] = (headerChips[i] == '1') ? 1 : -1;
    }
    for (int k = 0; k < headerLen / 2; ++k) {
        const char c0 = headerChips[2 * k], c1 = headerChips[2 * k + 1];
        if (c0 == c1) return false; // not a Manchester header
        hdr16_ = (hdr16_ << 1) | (c1 == '1' ? 1u : 0u);
    }

    mode_ = mode;
    rate_ = sampleRate;
    phases_ = static_cast<uint32_t>(phases);
    // Hypothesis h = j mod 2P has floor(j / 2P) valid bits at boundary j
    // (its first visit after a restart straddles it): 16 from j = 32P on.
    warm_ = 32u * phases_;
    m_ = 1;
    if (mode == Mode::ChannelIq) {
        // Boxcar-decimate the channel to ~8..16 samples per chip: the tone
        // correlators integrate over a whole chip anyway, and the tones sit
        // well inside the decimated Nyquist (searched within +/-8 kHz).
        const double m = std::floor(spcIn / 8.0);
        m_ = static_cast<uint32_t>(std::min(8.0, std::max(1.0, m)));
    }
    const double spc = spcIn / m_;
    spc_q_ = static_cast<uint64_t>(std::llround(spc * kOne));
    const uint64_t subQ = spc_q_ / phases_;
    sub_int_ = static_cast<uint32_t>(subQ >> 24);
    sub_frac_ = static_cast<uint32_t>(subQ & (kOne - 1)) << 8;
    for (int i = 0; i < 5; ++i) {
        spcc_q_[i] =
            static_cast<uint64_t>(std::llround(spc * (1.0 + kClockRels[i]) * kOne));
        dph_q_[i] = static_cast<uint64_t>(
            std::llround(spc * kPhaseOffsetsChips[i] * kOne));
    }
    refine_r_ = std::min(63, static_cast<int>(std::ceil(spc / phases_)) + 1);
    const double maxDph = spc * 2.0 / 24.0;
    // An attempt reaches one chip + refine_r_ either side of the hit (the
    // one-chip sync aliases, see attempt()) and a frame plus slack past it.
    span_q_ = static_cast<uint64_t>(std::llround(
        ((kFrameChips + 2) * spc * (1.0 + 4e-4) + maxDph + refine_r_ + 2.0) *
        kOne));
    slot_q_ = static_cast<uint64_t>(std::llround(kFrameChips * spcIn * kOne));
    chip_in_ = static_cast<uint32_t>(std::max(1.0, spcIn));
    for (int k = 0; k <= headerLen; ++k) {
        hdr_e_[k] = static_cast<int32_t>(std::llround(k * spc));
    }

    // Ring: from ~1 chip + refine before the header start to a frame span
    // after it, plus one processing chunk of slack.
    uint64_t need = (span_q_ >> 24) + 2 * static_cast<uint64_t>(spc + refine_r_) +
                    kChunk + 64;

    if (mode == Mode::ChannelIq) {
        internal_rate_ = static_cast<float>(sampleRate / m_);
        uint32_t n = 64;
        while (n < 2048 && static_cast<double>(n) < sampleRate / m_ / 100.0) n <<= 1;
        fft_n_ = n;
        tone_block_ = n * kToneSegments;
        tone_hold_len_ = static_cast<uint32_t>(kToneHoldSeconds * sampleRate / m_);
        fft_win_.assign(n, 0.0f);
        fft_cos_.assign(n / 2, 0.0f);
        fft_sin_.assign(n / 2, 0.0f);
        fft_re_.assign(n, 0.0f);
        fft_im_.assign(n, 0.0f);
        psd_.assign(n, 0.0f);
        fft_rev_.assign(n, 0);
        // Periodic Hann window and the twiddles e^{-j*2*pi*k/n}.
        std::vector<double> pc(n), ps(n);
        unitPhasors(n, n, pc.data(), ps.data());
        for (uint32_t i = 0; i < n; ++i) {
            fft_win_[i] = static_cast<float>(0.5 - 0.5 * pc[i]);
        }
        for (uint32_t k = 0; k < n / 2; ++k) {
            fft_cos_[k] = static_cast<float>(pc[k]);
            fft_sin_[k] = static_cast<float>(-ps[k]);
        }
        uint32_t bits = 0;
        while ((1u << bits) < n) ++bits;
        for (uint32_t i = 0; i < n; ++i) {
            uint32_t r = 0;
            for (uint32_t b = 0; b < bits; ++b) r |= ((i >> b) & 1u) << (bits - 1 - b);
            fft_rev_[i] = static_cast<uint16_t>(r);
        }
        need = std::max<uint64_t>(need, tone_block_ + kChunk + 64);
    }
    uint32_t cap = 1024;
    while (cap < need) cap <<= 1;
    cap_ = cap;
    mask_ = cap - 1;

    configured_ = true;
    reset();
    return true;
}

void EmbeddedManchesterLane::reset() {
    n_ = 0;
    valid_from_ = 0;
    acc_ = 0;
    dec_count_ = 0;
    dec_re_ = dec_im_ = 0;
    n_raw_ = 0;
    ph_hi_ = ph_lo_ = 0;
    std::memset(s_acc_, 0, sizeof(s_acc_));
    tones_valid_ = false;
    tone_buf_.clear();
    tone_hold_ = 0;
    if (mode_ == Mode::Audio) {
        cs_.assign(configured_ ? cap_ : 0, 0u);
        raw_.clear();
        ms_.clear();
    } else {
        cs_.clear();
        raw_.assign(configured_ ? 2u * cap_ : 0, 0);
        ms_.assign(configured_ ? 4u * cap_ : 0, 0u);
        if (configured_) tone_buf_.reserve(tone_block_);
    }
    pend_ = false;
    fail_valid_ = false;
    locked_rel_ = 0;
    restartGrid(0);
    stats_ = EmbeddedLaneStats{};
}

void EmbeddedManchesterLane::restartGrid(uint64_t posQ) {
    gint_ = posQ >> 24;
    gfrac_ = static_cast<uint32_t>(posQ & (kOne - 1)) << 8;
    j_ = 0;
    plat_left_ = 0;
    std::memset(reg_, 0, sizeof(reg_));
}

void EmbeddedManchesterLane::appendAudioChunk(const float* x, size_t n) {
    uint32_t acc = acc_;
    uint32_t k = static_cast<uint32_t>(n_);
    uint32_t* cs = cs_.data();
    const uint32_t mask = mask_;
    for (size_t i = 0; i < n; ++i) {
        acc += static_cast<uint32_t>(quant(x[i], kAudioScale));
        cs[++k & mask] = acc;
    }
    acc_ = acc;
    n_ += n;
}

// Decimate by m_ (boxcar), then either mix straight into the prefix rings
// (tones known) or park the sample in the raw ring (before the first tone
// estimate). Tone blocks are collected from the same decimated stream.
void EmbeddedManchesterLane::appendIqChunk(const std::complex<float>* x,
                                           size_t n) {
    const int16_t* tab = sinTable().v;
    constexpr int kShift = 32 - kSinBits;
    constexpr int kQuarter = kSinSize / 4;
    const uint32_t mask = mask_;
    const uint32_t m = m_;
    uint32_t* ms = ms_.data();
    int32_t* raw = raw_.data();
    uint32_t cnt = dec_count_;
    int32_t dre = dec_re_, dim = dec_im_;
    uint32_t a0 = s_acc_[0], a1 = s_acc_[1], a2 = s_acc_[2], a3 = s_acc_[3];
    uint32_t ph = ph_hi_, pl = ph_lo_;
    uint32_t ih = inc_hi_, il = inc_lo_;
    uint32_t hold = tone_hold_;
    size_t i = 0;
    if (tones_valid_) {
        // Steady state: mix straight into the prefix rings; 32-bit local
        // counters, the 64-bit stream indices are synced only around a tone
        // re-estimate and at the end.
        uint32_t k = static_cast<uint32_t>(n_raw_);
        uint32_t nd = 0;
        for (; i < n; ++i) {
            dre += quant(x[i].real(), kIqScale);
            dim += quant(x[i].imag(), kIqScale);
            if (++cnt < m) continue;
            cnt = 0;
            const int32_t xr = dre, xi = dim;
            dre = dim = 0;
            const uint32_t jh = ph >> kShift, jl = pl >> kShift;
            const int32_t sh = tab[jh], ch = tab[jh + kQuarter];
            const int32_t sl = tab[jl], cl = tab[jl + kQuarter];
            ph += ih;
            pl += il;
            a0 += static_cast<uint32_t>((xr * ch - xi * sh) >> kSinQ);
            a1 += static_cast<uint32_t>((xr * sh + xi * ch) >> kSinQ);
            a2 += static_cast<uint32_t>((xr * cl - xi * sl) >> kSinQ);
            a3 += static_cast<uint32_t>((xr * sl + xi * cl) >> kSinQ);
            ++k;
            ++nd;
            uint32_t* p = ms + 4u * (k & mask);
            p[0] = a0;
            p[1] = a1;
            p[2] = a2;
            p[3] = a3;
            if (hold > 0) {
                --hold;
                continue;
            }
            tone_buf_.emplace_back(static_cast<float>(xr), static_cast<float>(xi));
            if (tone_buf_.size() < tone_block_) continue;
            n_raw_ += nd;
            n_ += nd;
            nd = 0;
            estimateTones(); // updates the increments only (phase-continuous)
            tone_buf_.clear();
            hold = tone_hold_len_;
            ih = inc_hi_;
            il = inc_lo_;
        }
        n_raw_ += nd;
        n_ += nd;
    }
    for (; i < n; ++i) {
        dre += quant(x[i].real(), kIqScale);
        dim += quant(x[i].imag(), kIqScale);
        if (++cnt < m) continue;
        cnt = 0;
        const int32_t xr = dre, xi = dim;
        dre = dim = 0;
        const uint32_t k = static_cast<uint32_t>(n_raw_);
        ++n_raw_;
        if (tones_valid_) {
            // x * e^{j*phase}; the phase increments are -2*pi*f/fs.
            const uint32_t jh = ph >> kShift, jl = pl >> kShift;
            const int32_t sh = tab[jh], ch = tab[jh + kQuarter];
            const int32_t sl = tab[jl], cl = tab[jl + kQuarter];
            ph += ih;
            pl += il;
            a0 += static_cast<uint32_t>((xr * ch - xi * sh) >> kSinQ);
            a1 += static_cast<uint32_t>((xr * sh + xi * ch) >> kSinQ);
            a2 += static_cast<uint32_t>((xr * cl - xi * sl) >> kSinQ);
            a3 += static_cast<uint32_t>((xr * sl + xi * cl) >> kSinQ);
            uint32_t* p = ms + 4u * ((k + 1u) & mask);
            p[0] = a0;
            p[1] = a1;
            p[2] = a2;
            p[3] = a3;
            ++n_;
        } else {
            raw[2u * (k & mask)] = xr;
            raw[2u * (k & mask) + 1u] = xi;
        }
        if (hold > 0) {
            --hold;
            continue;
        }
        tone_buf_.emplace_back(static_cast<float>(xr), static_cast<float>(xi));
        if (tone_buf_.size() < tone_block_) continue;
        // Everything up to this sample is mixed with the tones in force
        // when it arrived, so the stream does not depend on push framing.
        const bool was = tones_valid_;
        estimateTones();
        tone_buf_.clear();
        hold = tone_hold_len_;
        ih = inc_hi_;
        il = inc_lo_;
        if (tones_valid_ && !was) {
            // First estimate: mix the retained history (it includes the
            // block the estimate was made from) and search from its start.
            s_acc_[0] = a0; s_acc_[1] = a1; s_acc_[2] = a2; s_acc_[3] = a3;
            ph_hi_ = ph;
            ph_lo_ = pl;
            mixRetained();
            a0 = s_acc_[0]; a1 = s_acc_[1]; a2 = s_acc_[2]; a3 = s_acc_[3];
            ph = ph_hi_;
            pl = ph_lo_;
        }
    }
    dec_count_ = cnt;
    dec_re_ = dre;
    dec_im_ = dim;
    s_acc_[0] = a0; s_acc_[1] = a1; s_acc_[2] = a2; s_acc_[3] = a3;
    ph_hi_ = ph;
    ph_lo_ = pl;
    tone_hold_ = hold;
    if (!tones_valid_) n_ = n_raw_; // nothing mixed yet; keep indices aligned
}

// Mix the raw history retained before the first tone estimate.
void EmbeddedManchesterLane::mixRetained() {
    const uint64_t keep = std::min<uint64_t>(n_raw_, cap_ - kChunk - 64);
    n_ = n_raw_ - keep;
    valid_from_ = n_;
    std::memset(s_acc_, 0, sizeof(s_acc_));
    uint32_t* p0 = ms_.data() + 4u * (static_cast<uint32_t>(n_) & mask_);
    p0[0] = p0[1] = p0[2] = p0[3] = 0;
    restartGrid(n_ << 24);
    const int16_t* tab = sinTable().v;
    constexpr int kShift = 32 - kSinBits;
    constexpr int kQuarter = kSinSize / 4;
    for (uint64_t k = n_; k < n_raw_; ++k) {
        const uint32_t slot = static_cast<uint32_t>(k) & mask_;
        const int32_t xr = raw_[2u * slot];
        const int32_t xi = raw_[2u * slot + 1u];
        const uint32_t jh = ph_hi_ >> kShift, jl = ph_lo_ >> kShift;
        const int32_t sh = tab[jh], ch = tab[jh + kQuarter];
        const int32_t sl = tab[jl], cl = tab[jl + kQuarter];
        ph_hi_ += inc_hi_;
        ph_lo_ += inc_lo_;
        s_acc_[0] += static_cast<uint32_t>((xr * ch - xi * sh) >> kSinQ);
        s_acc_[1] += static_cast<uint32_t>((xr * sh + xi * ch) >> kSinQ);
        s_acc_[2] += static_cast<uint32_t>((xr * cl - xi * sl) >> kSinQ);
        s_acc_[3] += static_cast<uint32_t>((xr * sl + xi * cl) >> kSinQ);
        uint32_t* p = ms_.data() + 4u * ((static_cast<uint32_t>(k) + 1u) & mask_);
        std::memcpy(p, s_acc_, sizeof(s_acc_));
    }
    n_ = n_raw_;
}

// Welch periodogram of tone_buf_ (float radix-2 FFT), strongest bin plus the
// strongest bin at a plausible 2FSK shift from it, parabolic refinement.
// Keeps the previous estimate when no plausible pair is found.
SONDE_NO_FP_CONTRACT bool EmbeddedManchesterLane::estimateTones() {
    const uint32_t n = fft_n_;
    const uint32_t segs = static_cast<uint32_t>(tone_buf_.size()) / n;
    if (segs == 0) return false;
    float* psd = psd_.data();
    float* re = fft_re_.data();
    float* im = fft_im_.data();
    std::fill(psd_.begin(), psd_.end(), 0.0f);
    for (uint32_t seg = 0; seg < segs; ++seg) {
        const std::complex<float>* src = tone_buf_.data() + seg * n;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t r = fft_rev_[i];
            re[r] = src[i].real() * fft_win_[i];
            im[r] = src[i].imag() * fft_win_[i];
        }
        for (uint32_t len = 2; len <= n; len <<= 1) {
            const uint32_t half = len >> 1;
            const uint32_t tstep = n / len;
            for (uint32_t i = 0; i < n; i += len) {
                for (uint32_t k = 0; k < half; ++k) {
                    const float wr = fft_cos_[k * tstep];
                    const float wi = fft_sin_[k * tstep];
                    const uint32_t a = i + k, b = a + half;
                    const float vr = re[b] * wr - im[b] * wi;
                    const float vi = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - vr;
                    im[b] = im[a] - vi;
                    re[a] += vr;
                    im[a] += vi;
                }
            }
        }
        for (uint32_t k = 0; k < n; ++k) psd[k] += re[k] * re[k] + im[k] * im[k];
    }
    const float binHz = internal_rate_ / static_cast<float>(n);
    auto binFreq = [&](uint32_t k) {
        const float kf = (k < n / 2) ? static_cast<float>(k)
                                     : static_cast<float>(k) - static_cast<float>(n);
        return kf * binHz;
    };
    const float searchHz = std::min(kToneSearchHz, 0.45f * internal_rate_);
    auto pickPeak = [&](float excludeHz, bool haveExclude) {
        int best = -1;
        for (uint32_t k = 0; k < n; ++k) {
            const float f = binFreq(k);
            if (std::fabs(f) > searchHz) continue;
            if (haveExclude && std::fabs(f - excludeHz) < kToneMinSepHz) continue;
            if (best < 0 || psd[k] > psd[static_cast<uint32_t>(best)]) {
                best = static_cast<int>(k);
            }
        }
        return best;
    };
    auto refine = [&](uint32_t k) {
        const float p0 = psd[(k + n - 1) % n];
        const float p1 = psd[k];
        const float p2 = psd[(k + 1) % n];
        const float denom = p0 - 2.0f * p1 + p2;
        float d = (denom != 0.0f) ? 0.5f * (p0 - p2) / denom : 0.0f;
        d = std::min(0.5f, std::max(-0.5f, d));
        const float off = d * binHz;
        return binFreq(k) + off;
    };
    const int b1 = pickPeak(0.0f, false);
    if (b1 < 0) return false;
    const float f1 = refine(static_cast<uint32_t>(b1));
    const int b2 = pickPeak(f1, true);
    if (b2 < 0) return false;
    const float f2 = refine(static_cast<uint32_t>(b2));
    if (std::fabs(f1 - f2) > kToneMaxSepHz) return false;

    // Whole-Hz tones: keeps the mixer increments identical across platforms
    // unless a refinement lands within an ulp of a half-Hz boundary.
    tone_hi_hz_ = std::rint(std::max(f1, f2));
    tone_lo_hz_ = std::rint(std::min(f1, f2));
    const float scale = 2147483648.0f / internal_rate_; // 2^31 / fs
    const int32_t h = static_cast<int32_t>(std::lrint(-tone_hi_hz_ * scale));
    const int32_t l = static_cast<int32_t>(std::lrint(-tone_lo_hz_ * scale));
    inc_hi_ = static_cast<uint32_t>(h) << 1;
    inc_lo_ = static_cast<uint32_t>(l) << 1;
    tones_valid_ = true;
    return true;
}

// ---------------------------------------------------------------------------
// Header search on the sub-slot grid. At boundary j (position g_j) the chip
// window [g_{j-P}, g_j) gives chip_j; the Manchester bit ending at g_j is
// sign(chip_j - chip_{j-P}); it is shifted into hypothesis register
// j mod 2P and the register compared with the header (both senses).
// Returns true when a hit left a pending attempt.
// ---------------------------------------------------------------------------

bool EmbeddedManchesterLane::onHit(uint64_t hereQ, int pol) {
    ++stats_.hits;
    const uint64_t start = hereQ - static_cast<uint64_t>(hdr_chips_) * spc_q_;
    if (fail_valid_ &&
        absDiff(start, fail_start_q_) <
            spc_q_ + (static_cast<uint64_t>(refine_r_) << 24)) {
        return false; // the same failed header (or a one-chip alias of it)
    }
    pend_ = true;
    pend_pol_ = pol;
    pend_start_q_ = start;
    pend_need_ = ((start + span_q_) >> 24) + 2;
    return true;
}

// Hit plateau: on a clean signal every phase hypothesis within ~half a chip
// of the true sync matches, so the FIRST hit can sit up to half a chip
// early. Collect hits of the same sense for one chip (kPhases boundaries)
// and hand the plateau midpoint on (the reference lane's plateau rule).
bool EmbeddedManchesterLane::plateauStep(int pol, uint64_t base,
                                         uint32_t hereUsed, uint32_t hereFrac) {
    const uint64_t hereQ = ((base + hereUsed) << 24) | (hereFrac >> 8);
    if (plat_left_ == 0) {
        plat_first_ = plat_last_ = hereQ;
        plat_pol_ = pol;
        plat_left_ = phases_;
        return false;
    }
    if (pol == plat_pol_) plat_last_ = hereQ;
    if (--plat_left_ != 0) return false;
    return onHit(plat_first_ + (plat_last_ - plat_first_) / 2, plat_pol_);
}

bool EmbeddedManchesterLane::gridAudio() {
    if (gint_ > n_) return false;
    const uint64_t avail64 = n_ - gint_;
    const uint32_t avail =
        avail64 > 0x7FFFFFFFu ? 0x7FFFFFFFu : static_cast<uint32_t>(avail64);
    const uint64_t base = gint_;
    const uint32_t b32 = static_cast<uint32_t>(base);
    const uint32_t* cs = cs_.data();
    const uint32_t mask = mask_;
    const uint32_t hm = 2u * phases_ - 1u, P = phases_;
    const uint32_t si = sub_int_, sf = sub_frac_, warm = warm_, hdr = hdr16_;
    uint32_t used = 0, frac = gfrac_, j = j_;
    bool hit = false;
    while (used <= avail) {
        const uint32_t cur = cs[(b32 + used) & mask];
        const uint32_t h = j & hm, hp = (j - P) & hm;
        const int32_t c = static_cast<int32_t>(cur - pvf_[hp]);
        // Modulo 2^32, like the prefix sums: after a restart the first
        // boundaries still subtract what the registers held before it, and
        // such a difference need not fit (the bits it decides are discarded
        // by the warm-up count).
        const int32_t v = static_cast<int32_t>(static_cast<uint32_t>(c) -
                                               static_cast<uint32_t>(chipf_[hp]));
        pvf_[h] = cur;
        chipf_[h] = c;
        const uint32_t r = (reg_[h] << 1) | (v > 0 ? 1u : 0u);
        reg_[h] = r;
        const uint32_t hereUsed = used, hereFrac = frac;
        frac += sf;
        used += si + (frac < sf ? 1u : 0u);
        if (++j <= warm) continue;
        const uint32_t x = (r ^ hdr) & 0xFFFFu;
        const int pol = fewBits(x) ? 1 : (fewBits(x ^ 0xFFFFu) ? -1 : 0);
        if (pol == 0 && plat_left_ == 0) continue;
        if (plateauStep(pol, base, hereUsed, hereFrac)) {
            hit = true;
            break;
        }
    }
    stats_.boundaries += j - j_;
    gint_ = base + used;
    gfrac_ = frac;
    j_ = j;
    return hit;
}

bool EmbeddedManchesterLane::gridIq() {
    if (gint_ > n_) return false;
    const uint64_t avail64 = n_ - gint_;
    const uint32_t avail =
        avail64 > 0x7FFFFFFFu ? 0x7FFFFFFFu : static_cast<uint32_t>(avail64);
    const uint64_t base = gint_;
    const uint32_t b32 = static_cast<uint32_t>(base);
    const uint32_t* ms = ms_.data();
    const uint32_t mask = mask_;
    const uint32_t hm = 2u * phases_ - 1u, P = phases_;
    const uint32_t si = sub_int_, sf = sub_frac_, warm = warm_, hdr = hdr16_;
    uint32_t used = 0, frac = gfrac_, j = j_;
    bool hit = false;
    while (used <= avail) {
        const uint32_t* cur = ms + 4u * ((b32 + used) & mask);
        const uint32_t h = j & hm, hp = (j - P) & hm;
        const uint32_t* old = pvm_[hp];
        const int32_t hr = static_cast<int32_t>(cur[0] - old[0]);
        const int32_t hi = static_cast<int32_t>(cur[1] - old[1]);
        const int32_t lr = static_cast<int32_t>(cur[2] - old[2]);
        const int32_t li = static_cast<int32_t>(cur[3] - old[3]);
        // Each square fits in 64 bits; their sum and the difference below are
        // taken modulo 2^64, for the same reason as in gridAudio().
        const auto sq = [](int32_t a) {
            return static_cast<uint64_t>(static_cast<int64_t>(a) * a);
        };
        const int64_t c = static_cast<int64_t>(sq(hr) + sq(hi) - sq(lr) - sq(li));
        const int64_t v = static_cast<int64_t>(static_cast<uint64_t>(c) -
                                               static_cast<uint64_t>(chipm_[hp]));
        pvm_[h][0] = cur[0];
        pvm_[h][1] = cur[1];
        pvm_[h][2] = cur[2];
        pvm_[h][3] = cur[3];
        chipm_[h] = c;
        const uint32_t r = (reg_[h] << 1) | (v > 0 ? 1u : 0u);
        reg_[h] = r;
        const uint32_t hereUsed = used, hereFrac = frac;
        frac += sf;
        used += si + (frac < sf ? 1u : 0u);
        if (++j <= warm) continue;
        const uint32_t x = (r ^ hdr) & 0xFFFFu;
        const int pol = fewBits(x) ? 1 : (fewBits(x ^ 0xFFFFu) ? -1 : 0);
        if (pol == 0 && plat_left_ == 0) continue;
        if (plateauStep(pol, base, hereUsed, hereFrac)) {
            hit = true;
            break;
        }
    }
    stats_.boundaries += j - j_;
    gint_ = base + used;
    gfrac_ = frac;
    j_ = j;
    return hit;
}

template <class Mt>
void EmbeddedManchesterLane::scan(ManchesterFrameSink& sink,
                                  ManchesterClaims& claims) {
    for (;;) {
        if (pend_) {
            if (n_ < pend_need_) return;
            attempt<Mt>(sink, claims);
            continue;
        }
        // The grid can only fall out of the ring after a stall; restart.
        const uint64_t oldest = oldestValid();
        if (gint_ < oldest) restartGrid((oldest + 1) << 24);
        const bool hit = (Mt::kWords == 1) ? gridAudio() : gridIq();
        if (!hit) return;
    }
}

template <class Mt>
void EmbeddedManchesterLane::attempt(ManchesterFrameSink& sink,
                                     ManchesterClaims& claims) {
    constexpr int kW = Mt::kWords;
    const Mt mt(*this);
    pend_ = false;
    const uint64_t startQ = pend_start_q_;
    {
        uint64_t claimedEnd = 0;
        const uint64_t tol =
            chip_in_ * 2u + m_ * static_cast<uint64_t>(refine_r_ + 1);
        if (claims.find((startQ >> 24) * m_, tol, &claimedEnd)) {
            // A sibling lane decoded this frame: skip its body.
            LANE_TRACE("[%s] claimskip start=%.1f\n",
                       mode_ == Mode::Audio ? "fm" : "mf",
                       double(startQ) / kOne * m_);
            ++stats_.claim_skips;
            const uint64_t c = claimedEnd / m_;
            const uint64_t chip = (spc_q_ >> 24) + 1;
            const uint64_t resume = c > chip ? c - chip : 0;
            if (resume > gint_) restartGrid(resume << 24);
            return;
        }
    }
    ++stats_.attempts;
    const uint64_t oldest = oldestValid();

    // Signed soft header correlation at whole-sample offset t (kNone when
    // the window leaves the ring).
    auto corrAt = [&](int64_t t) -> int64_t {
        if (t < static_cast<int64_t>(oldest) ||
            static_cast<uint64_t>(t + hdr_e_[hdr_chips_]) > n_) {
            return kNone;
        }
        uint32_t p0[kW], p1[kW];
        mt.at(static_cast<uint64_t>(t + hdr_e_[0]), p0);
        int64_t acc = 0;
        for (int i = 0; i < hdr_chips_; ++i) {
            mt.at(static_cast<uint64_t>(t + hdr_e_[i + 1]), p1);
            const int64_t c = Mt::chip(p0, p1);
            acc += (hdr_c_[i] > 0) ? c : -c;
            for (int w = 0; w < kW; ++w) p0[w] = p1[w];
        }
        return acc;
    };

    // 1. Alias resolution: the DFM sync has one-chip-shifted aliases that
    //    match the INVERTED header at every decisive bit, so the hit (a hit
    //    plateau midpoint, itself uncertain by up to ~half a chip near
    //    structure-poor surroundings) may be one chip early or late with the
    //    wrong sense. The true alignment correlates over all 32 chips (an
    //    alias over ~17): take the largest |correlation| on a quarter-chip
    //    grid spanning +/-1.5 chips around the hit.
    int64_t centre = static_cast<int64_t>((startQ + kHalf) >> 24);
    {
        int64_t bestAbs = kNone;
        int64_t bestT = centre;
        const uint64_t quarter = spc_q_ / 4;
        for (int k = -6; k <= 6; ++k) {
            const int64_t t = static_cast<int64_t>(
                (startQ + static_cast<uint64_t>(static_cast<int64_t>(k)) * quarter +
                 kHalf) >> 24);
            const int64_t v = corrAt(t);
            if (v == kNone) continue;
            const int64_t a = v < 0 ? -v : v;
            if (a > bestAbs) {
                bestAbs = a;
                bestT = t;
            }
        }
        if (bestAbs == kNone) {
            fail_valid_ = true;
            fail_start_q_ = startQ;
            return;
        }
        centre = bestT;
    }
    // 2. Fine timing: maximise the correlation (sense taken at the centre)
    //    over +/-(sub-slot + 1) samples; plateau midpoint, parabolic fraction.
    const int r = refine_r_;
    int64_t corr[2 * 64 + 1];
    const int64_t c0 = corrAt(centre);
    const int64_t pol = c0 < 0 ? -1 : 1;
    int64_t best = kNone;
    int first = -1, last = -1;
    for (int d = -r; d <= r; ++d) {
        int64_t v = (d == 0) ? c0 : corrAt(centre + d);
        if (v != kNone) v *= pol;
        corr[d + r] = v;
        if (v == kNone) continue;
        if (v > best) {
            best = v;
            first = last = d + r;
        } else if (v == best && d + r == last + 1) {
            last = d + r;
        }
    }
    const int mid = (first + last) / 2;
    int64_t refined = (centre + (mid - r)) * static_cast<int64_t>(kOne);
    if (first == last && mid > 0 && mid < 2 * r && corr[mid - 1] != kNone &&
        corr[mid + 1] != kNone) {
        const int64_t den = corr[mid - 1] - 2 * corr[mid] + corr[mid + 1];
        if (den < 0) {
            float d = 0.5f * static_cast<float>(corr[mid - 1] - corr[mid + 1]) /
                      static_cast<float>(den);
            d = std::min(0.5f, std::max(-0.5f, d));
            refined += static_cast<int64_t>(d * static_cast<float>(kOne));
        }
    }

    // 3. Candidate slicing: bit = sign(pol * (chip2 - chip1)). The 16 header
    //    bits barely depend on the chip clock (+/-4e-4 over 32 chips), so the
    //    phase offsets are pre-screened at the locked clock; per clock the
    //    surviving phase whose slicing needs the fewest Hamming corrections
    //    goes to the decoder (a clean slicing stops the search at once): at
    //    marginal SNR the first slicing that merely passes can carry a
    //    3-error codeword "corrected" into a wrong nibble.
    uint8_t bits[kFrameBits];
    uint32_t rel[kFrameBits];
    uint8_t bestBits[kFrameBits];
    auto slice = [&](uint64_t s, uint64_t step, int k0, int k1, uint64_t& pos,
                     uint32_t* pa) {
        uint32_t pb[kW], pc[kW];
        if (k0 == 0) {
            pos = s;
            mt.at((pos + kHalf) >> 24, pa);
        }
        for (int k = k0; k < k1; ++k) {
            pos += step;
            mt.at((pos + kHalf) >> 24, pb);
            pos += step;
            mt.at((pos + kHalf) >> 24, pc);
            const int64_t v = Mt::chip(pb, pc) - Mt::chip(pa, pb);
            bits[k] = (v * pol > 0) ? 1u : 0u;
            const uint64_t a = static_cast<uint64_t>(v < 0 ? -v : v);
            rel[k] = a > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(a);
            for (int w = 0; w < kW; ++w) pa[w] = pc[w];
        }
    };
    auto header = [&]() {
        uint32_t h16 = 0;
        for (int k = 0; k < 16; ++k) h16 = (h16 << 1) | bits[k];
        return h16;
    };
    bool phaseOk[5] = {};
    bool anyOk = false;
    for (int pi = 0; pi < 5; ++pi) {
        const uint64_t s = static_cast<uint64_t>(refined) + dph_q_[pi];
        if (static_cast<int64_t>(s) < 0 || ((s + kHalf) >> 24) < oldest) continue;
        uint64_t pos;
        uint32_t pa[kW];
        slice(s, spcc_q_[locked_rel_], 0, 16, pos, pa);
        phaseOk[pi] = (header() == hdr16_);
        anyOk = anyOk || phaseOk[pi];
    }
    stats_.candidates += 5;
    if (anyOk) {
        for (int oi = 0; oi < 5; ++oi) {
            const int ri = kRelOrder[locked_rel_][oi];
            const uint64_t step = spcc_q_[ri];
            int bestCorr = std::numeric_limits<int>::max();
            int bestPi = -1;
            uint64_t bestS = 0;
            for (int pi = 0; pi < 5; ++pi) {
                if (!phaseOk[pi]) continue;
                const uint64_t s = static_cast<uint64_t>(refined) + dph_q_[pi];
                const uint64_t endQ = s + kFrameChips * step;
                if (((endQ + kHalf) >> 24) > n_) continue; // cannot happen (need)
                uint64_t pos;
                uint32_t pa[kW];
                slice(s, step, 0, 16, pos, pa);
                if (header() != hdr16_) continue; // the decoder would reject it
                ++stats_.full_slices;
                slice(s, step, 16, kFrameBits, pos, pa);
                const int corr = dfmCorrections(bits, rel);
                if (corr < 0 || corr > kGateFrame || corr >= bestCorr) continue;
                bestCorr = corr;
                bestPi = pi;
                bestS = s;
                std::memcpy(bestBits, bits, kFrameBits);
                if (corr == 0) break;
            }
            if (bestPi < 0) continue;
            const uint64_t sIn = bestS * m_;
            const uint64_t endQ = bestS + kFrameChips * step;
            const int64_t slot = static_cast<int64_t>((sIn + slot_q_ / 2) / slot_q_);
            // The decoder's own gates still arbitrate; a rejection of the
            // cleanest slicing at this clock moves on to the next clock.
            if (!sink.tryManchesterFrame(bestBits, kFrameBits, slot)) continue;
            ++stats_.decoded;
            claims.add(sIn >> 24, ((endQ + kHalf) >> 24) * m_);
            LANE_TRACE("[%s] decoded start=%.1f refined=%.2f rel=%d ph=%d pol=%d "
                       "slot=%lld corr=%d\n",
                       mode_ == Mode::Audio ? "fm" : "mf", double(startQ) / kOne * m_,
                       double(refined) / kOne * m_, ri, bestPi, int(pol),
                       static_cast<long long>(slot), bestCorr);
            locked_rel_ = ri;
            fail_valid_ = false;
            restartGrid(endQ > spc_q_ ? endQ - spc_q_ : 0);
            return;
        }
    }
    LANE_TRACE("[%s] failed start=%.1f refined=%.2f pol=%d\n",
               mode_ == Mode::Audio ? "fm" : "mf", double(startQ) / kOne * m_,
               double(refined) / kOne * m_, int(pol));
    fail_valid_ = true;
    fail_start_q_ = static_cast<uint64_t>(refined);
}

void EmbeddedManchesterLane::pushAudio(const float* x, size_t n,
                                       ManchesterFrameSink& sink,
                                       ManchesterClaims& claims) {
    if (!configured_ || mode_ != Mode::Audio || x == nullptr) return;
    while (n > 0) {
        const size_t c = std::min(n, kChunk);
        appendAudioChunk(x, c);
        stats_.samples += c;
        scan<FmMetric>(sink, claims);
        x += c;
        n -= c;
    }
}

void EmbeddedManchesterLane::pushIq(const std::complex<float>* x, size_t n,
                                    ManchesterFrameSink& sink,
                                    ManchesterClaims& claims) {
    if (!configured_ || mode_ != Mode::ChannelIq || x == nullptr) return;
    const size_t chunkIn = kChunk * m_;
    while (n > 0) {
        const size_t c = std::min(n, chunkIn);
        appendIqChunk(x, c);
        stats_.samples += c;
        if (tones_valid_) scan<MfMetric>(sink, claims);
        x += c;
        n -= c;
    }
}

} // namespace sonde
