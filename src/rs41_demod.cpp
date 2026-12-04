// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 bit-level demodulator.
//
// Air interface (Vaisala RS41): 4800 baud GFSK, one bit per symbol, sliced
// from the FM-discriminated audio by deviation sign. Which deviation sign
// carries bit 1 is NOT assumed: real units are found in both FSK senses, and
// anything that conjugates the spectrum in the receive chain flips the sense
// again, so the header is accepted in either polarity and the frame is sliced
// in the polarity the header matched with. Bytes are serialized
// least-significant bit first. The 8-byte sync
// header is transmitted in clear; the rest of the frame is scrambled with a
// 64-byte periodic XOR sequence indexed by absolute frame byte position.
//
// A real sonde's symbol clock is not exactly 4800 Hz relative to the
// receiver's sample clock (crystal tolerances on both ends add up to a few
// hundred ppm). Over a 2560-bit standard frame even 100 ppm walks the
// sampling point by more than a third of a symbol, so a fixed-phase
// integrate-and-dump loses the frame tail. Stages:
//   1. Sample-accurate sync: correlate the 64-bit header pattern against
//      one-symbol integrate-and-dump windows at EVERY sample offset (cheap
//      via a running prefix sum: 64 window sums per offset), then pick the
//      agreement plateau's midpoint as the sampling phase.
//   2. Symbol-clock search: slice the whole frame with fractional
//      integrate-and-dump at a small set of baud-offset candidates
//      (0, +/-100 .. +/-600 ppm, nearest-first around the last locked
//      offset) and +/- 2 samples of phase.
//   3. Pack bytes LSB-first, probe the AUX packet id at offset 0x12B for the
//      518-byte extended frame, and hand the raw frame to RS41Decoder (body
//      de-whitening, RS(255,231) correction, packet CRC). All candidates with
//      a valid early FRAME packet are ranked using the independent GPS and
//      tail packet CRCs. A complete time+position epoch wins and updates the
//      clock estimate; an early-only candidate remains useful as a diagnostic
//      frame but cannot poison the learned symbol clock.
//
// Retry economy (same output; far less work). A sync whose
// frame is still arriving is retried on every push. Every candidate outcome
// (header mismatch, inspected quality, "needs N samples") is a pure function
// of the buffered samples, so it is memoised per sync and per buffer
// generation: a retry only slices the candidates that lacked audio, and a
// candidate is never inspected twice. Prefix sums are extended incrementally
// instead of being rebuilt per push; in the reference profile they are
// recomputed from the buffer front only when the front moves, which keeps
// every window sum bit-identical to a per-push rebuild.

#include "rs41_demod.h"

#include "rs41_protocol.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <tuple>

#if SONDE_EMBEDDED
// Embedded profile: no implicit contraction (host == device).
#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif
#endif

namespace sonde {

namespace {

std::atomic<uint64_t> g_inspect_calls_total{0};
std::atomic<bool> g_candidate_early_stop{true};
std::atomic<bool> g_trigger_registers{true};

// Every packet CRC valid and RS-correctable: the best quality any candidate
// can have, so only fewer header errors can still outrank such a candidate.
bool allPacketsValid(const RS41FrameQuality& q) {
    return q.rs_correctable && q.validPacketCount() == 6;
}

// The highest rank betterCandidateQuality can give: all packets valid and a
// header without bit errors. No later candidate can beat it, and it
// completes the position epoch, so the search may stop.
bool isTopRank(const RS41FrameQuality& q, int header_errors) {
    return header_errors == 0 && allPacketsValid(q);
}

constexpr size_t kHeaderBitCount = 64;
// Accept the sync with up to this many bit errors (of 64). Tight enough that
// random data (expected 32 mismatches) essentially never false-triggers.
constexpr int kMaxHeaderBitErrors = 4;

// Symbol-clock offset candidates, as fractions of the nominal baud rate.
// +/-600 ppm in 100 ppm steps: at 100 ppm granularity the residual timing
// drift across a 2560-bit frame stays under ~0.15 symbol.
constexpr double kClockStep = 1e-4;
constexpr int kClockSteps = 6;

// Sampling-phase refinement around the correlation peak, in samples.
constexpr int kPhaseSearch[] = {0, 1, -1, 2, -2};

bool betterCandidateQuality(const RS41FrameQuality& candidate,
                            int candidate_header_errors,
                            const RS41FrameQuality& incumbent,
                            int incumbent_header_errors) {
    // Position completeness is the primary purpose of the timing search.
    // GPS3 and the count of independently valid late packets then distinguish
    // a tail-preserving slice from the observed FRAME-only false lock. Stable
    // search order remains the final tie-breaker when confidence is equal.
    return std::make_tuple(candidate.positionEpochComplete(),
                           candidate.gps3_crc_ok,
                           candidate.validLatePacketCount(),
                           candidate.validPacketCount(),
                           candidate.rs_correctable,
                           -candidate_header_errors) >
           std::make_tuple(incumbent.positionEpochComplete(),
                           incumbent.gps3_crc_ok,
                           incumbent.validLatePacketCount(),
                           incumbent.validPacketCount(),
                           incumbent.rs_correctable,
                           -incumbent_header_errors);
}

#if SONDE_EMBEDDED
// Q16 sample quantisation for the wrap-around prefix sums. Truncation is
// deterministic on every IEEE target (fcvt.w.s rtz on RISC-V) for a value
// that fits; one that does not (outside -32768 <= x < 32768, an infinity,
// NaN) has no defined conversion and counts as 0, which is what the AFSK
// front end makes of such audio too. Discriminator audio is within +/-pi;
// only a caller's own audio (sonde_push_fm_audio) or IQ far outside full
// scale gets here.
inline uint32_t toQ16(float x) {
    if (!(x >= -32768.0f && x < 32768.0f)) return 0u;
    return static_cast<uint32_t>(static_cast<int32_t>(x * 65536.0f));
}
inline int32_t windowSum(uint32_t a, uint32_t b) {
    return static_cast<int32_t>(b - a);
}
#endif

} // namespace

uint64_t rs41InspectCallsTotal() {
    return g_inspect_calls_total.load(std::memory_order_relaxed);
}

void rs41SetCandidateEarlyStop(bool enabled) {
    g_candidate_early_stop.store(enabled, std::memory_order_relaxed);
}

void rs41SetTriggerRegisters(bool enabled) {
    g_trigger_registers.store(enabled, std::memory_order_relaxed);
}

RS41Demod::RS41Demod() {
    for (size_t i = 0; i < kHeaderBitCount; ++i) {
        header_bits_[i] = static_cast<uint8_t>(rs41::kHeaderBits[i] - '0');
    }
    // Derived symbol-grid quantities for the default rate.
    hdr_span_ = static_cast<size_t>(std::llround(kHeaderBitCount * spb_)) + 1;
    sym_ = std::max<size_t>(1, static_cast<size_t>(spb_));
    for (size_t i = 0; i < kHeaderBitCount; ++i) {
        hdr_ends_[i] = static_cast<size_t>(std::llround((i + 1) * spb_));
    }
#if SONDE_EMBEDDED
    for (size_t i = 0; i < kHeaderBitCount; ++i) {
        if (header_bits_[i]) hdr_mask_ |= uint64_t{1} << (63 - i);
    }
    reg_spb_ = 10;   // 48 kS/s default: 10 samples per bit
    regs_.assign(reg_spb_, 0);
    resetTriggerRegisters();
#endif
}

void RS41Demod::setSampleRate(double sr) {
    if (!(sr > 0.0)) return;
    if (sr == sample_rate_ && spb_ > 0.0) return;
    sample_rate_ = sr;
    spb_ = sr / static_cast<double>(rs41::kBaudRate);
    hdr_span_ = static_cast<size_t>(std::llround(kHeaderBitCount * spb_)) + 1;
    sym_ = std::max<size_t>(1, static_cast<size_t>(spb_));
    for (size_t i = 0; i < kHeaderBitCount; ++i) {
        hdr_ends_[i] = static_cast<size_t>(std::llround((i + 1) * spb_));
    }
    // A rate change invalidates the buffered audio and symbol clock.
#if !SONDE_EMBEDDED
    audio_.clear();
#endif
    csum_.clear();
    scan_pos_ = 0;
    ++gen_;
    pending_.valid = false;
    memo_.valid = false;
#if SONDE_EMBEDDED
    // Shift registers need an exact integer grid (hdr_ends_[i] == (i+1)*spb).
    const long ispb = std::lround(spb_);
    reg_spb_ = (ispb >= 2 && ispb <= 64 && static_cast<double>(ispb) == spb_)
                   ? static_cast<uint32_t>(ispb) : 0u;
    regs_.assign(reg_spb_, 0);
    base_ = 0;
    resetTriggerRegisters();
#endif
}

#if SONDE_EMBEDDED
void RS41Demod::resetTriggerRegisters() {
    for (auto& r : regs_) r = 0;
    reg_next_ = base_;
    reg_phase_ = reg_spb_ ? static_cast<uint32_t>(base_ % reg_spb_) : 0u;
    reg_valid_from_ = base_;
}
#endif

namespace {
#if SONDE_EMBEDDED
inline uint32_t pop32(uint32_t v) {
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    v = (v + (v >> 4)) & 0x0F0F0F0Fu;
    return (v * 0x01010101u) >> 24;
}
#endif
} // namespace

int RS41Demod::headerTrigger(size_t t) {
#if SONDE_EMBEDDED
    if (reg_spb_ == 0 || !g_trigger_registers.load(std::memory_order_relaxed)) {
        return headerAgreementAt(t);
    }
    const uint64_t spb = reg_spb_;
    const uint64_t ta = base_ + t;
    const uint64_t last = ta + 63u * spb;   // start of the 64th header window
    if (reg_next_ > last + 1 || ta < reg_valid_from_) {
        return headerAgreementAt(t);         // registers past t: exact fallback
    }
    if (reg_next_ < base_ || reg_next_ + 64u * spb < ta) {
        // History trimmed away or a long scan jump: re-anchor at t (every
        // window a trigger at >= t needs is shifted in from here).
        for (auto& r : regs_) r = 0;
        reg_next_ = ta;
        reg_phase_ = static_cast<uint32_t>(ta % spb);
        reg_valid_from_ = ta;
    }
    const Sum* c = csum_.data() + static_cast<size_t>(reg_next_ - base_);
    const size_t count = static_cast<size_t>(last + 1 - reg_next_);
    uint64_t* regs = regs_.data();
    uint32_t phase = reg_phase_;
    for (size_t k = 0; k < count; ++k) {
        const uint64_t s = windowSum(c[k], c[k + reg_spb_]) > 0 ? 1u : 0u;
        regs[phase] = (regs[phase] << 1) | s;
        if (++phase == reg_spb_) phase = 0;
    }
    reg_next_ = last + 1;
    reg_phase_ = phase;
    const uint32_t last_phase = (phase == 0 ? reg_spb_ : phase) - 1;
    const uint64_t x = regs[last_phase] ^ hdr_mask_;
    const int agree = 64 - static_cast<int>(pop32(static_cast<uint32_t>(x)) +
                                            pop32(static_cast<uint32_t>(x >> 32)));
    // headerAgreementAt returns the count iff one polarity has <= 4 errors.
    return (agree <= kMaxHeaderBitErrors ||
            agree >= static_cast<int>(kHeaderBitCount) - kMaxHeaderBitErrors)
               ? agree : -1;
#else
    return headerAgreementAt(t);
#endif
}

#if SONDE_EMBEDDED
namespace {
struct Pop8 {
    uint8_t v[256];
    constexpr Pop8() : v() {
        for (int i = 0; i < 256; ++i) {
            int c = 0;
            for (int b = 0; b < 8; ++b) c += (i >> b) & 1;
            v[i] = static_cast<uint8_t>(c);
        }
    }
};
constexpr Pop8 kPop8{};
} // namespace
#endif

int RS41Demod::scanTriggers(size_t& t, size_t tend) {
    if (t >= tend) return -1;
    int trig = headerTrigger(t);   // also anchors the registers at t
    if (trig >= 0) return trig;
    ++t;
#if SONDE_EMBEDDED
    const uint64_t spb = reg_spb_;
    if (spb != 0 && g_trigger_registers.load(std::memory_order_relaxed) &&
        reg_next_ == base_ + (t - 1) + 63u * spb + 1) {
        // Registers sit exactly one window behind position t: per position,
        // shift in the window starting at t + 63 spb and test. A 16-bit
        // lookup pre-check rejects ~98 % of positions on noise (a header
        // needs <= 4 or >= 12 mismatches in its first 16 bits).
        const Sum* c = csum_.data();
        uint64_t* regs = regs_.data();
        const uint64_t mask = hdr_mask_;
        const uint32_t ispb = reg_spb_;
        uint32_t phase = reg_phase_;
        size_t rel = t + 63u * ispb;
        for (; t < tend; ++t, ++rel) {
            const uint64_t s = windowSum(c[rel], c[rel + ispb]) > 0 ? 1u : 0u;
            const uint64_t r = (regs[phase] << 1) | s;
            regs[phase] = r;
            if (++phase == ispb) phase = 0;
            const uint64_t x = r ^ mask;
            const uint32_t top = static_cast<uint32_t>(x >> 48);
            const uint32_t m16 = kPop8.v[top & 0xFFu] + kPop8.v[top >> 8];
            if (m16 > static_cast<uint32_t>(kMaxHeaderBitErrors) &&
                m16 < 16u - static_cast<uint32_t>(kMaxHeaderBitErrors)) {
                continue;
            }
            const int agree = 64 - static_cast<int>(pop32(static_cast<uint32_t>(x)) +
                                                    pop32(static_cast<uint32_t>(x >> 32)));
            if (agree <= kMaxHeaderBitErrors ||
                agree >= static_cast<int>(kHeaderBitCount) - kMaxHeaderBitErrors) {
                reg_next_ = base_ + rel + 1;
                reg_phase_ = phase;
                return agree;
            }
        }
        reg_next_ = base_ + rel;
        reg_phase_ = phase;
        return -1;
    }
#endif
    for (; t < tend; ++t) {
        trig = headerTrigger(t);
        if (trig >= 0) return trig;
    }
    return -1;
}

void RS41Demod::reset() {
    // Retune: the buffered audio, the learned symbol-clock offset, and the
    // decoder's cross-frame calibration store all belong to the previous
    // signal. Counters survive (lifetime statistics, not signal state).
#if !SONDE_EMBEDDED
    audio_.clear();
#endif
    csum_.clear();
    scan_pos_ = 0;
    spb_rel_ = 0.0;
    ++gen_;
    pending_.valid = false;
    memo_.valid = false;
#if SONDE_EMBEDDED
    base_ = 0;
    resetTriggerRegisters();
#endif
    decoder_.reset();
}

void RS41Demod::pushAudio(const float* samples, size_t count) {
    if (samples == nullptr || count == 0) return;
    if (spb_ < 1.0) return; // sample rate below baud rate: cannot slice
    appendSamples(samples, count);
    process();
}

void RS41Demod::appendSamples(const float* samples, size_t count) {
    if (csum_.empty()) csum_.push_back(Sum{0});
    const size_t old = csum_.size();
    csum_.resize(old + count);
    Sum* c = csum_.data() + old;
    Sum acc = c[-1];
#if SONDE_EMBEDDED
    for (size_t i = 0; i < count; ++i) {
        acc += toQ16(samples[i]);
        c[i] = acc;
    }
#else
    audio_.insert(audio_.end(), samples, samples + count);
    for (size_t i = 0; i < count; ++i) {
        acc = acc + static_cast<double>(samples[i]);
        c[i] = acc;
    }
#endif
}

size_t RS41Demod::trimFront(size_t drop) {
    if (drop == 0) return 0;
#if SONDE_EMBEDDED
    // Wrap-around sums are translation-invariant: just drop the front. Only
    // when the kept tail does not overlap the dropped head, so the move is a
    // memcpy (this target's newlib memmove is byte-wise and ~20x slower);
    // otherwise defer the trim to a later push.
    const size_t keep = csum_.size() - drop;
    if (keep > drop) return 0;
    std::memcpy(csum_.data(), csum_.data() + drop, keep * sizeof(Sum));
    csum_.resize(keep);
    base_ += drop;
#else
    audio_.erase(audio_.begin(), audio_.begin() + static_cast<ptrdiff_t>(drop));
    // Restart the running sum at the new front, exactly as a full rebuild
    // would (double rounding depends on where the running sum starts).
    csum_.resize(audio_.size() + 1);
    csum_[0] = 0.0;
    for (size_t i = 0; i < audio_.size(); ++i) {
        csum_[i + 1] = csum_[i] + static_cast<double>(audio_[i]);
    }
#endif
    ++gen_;
    return drop;
}

int RS41Demod::headerAgreementAt(size_t t) const {
    int agree = 0;
    const Sum* c = csum_.data() + t;
    Sum prev = c[0];
    for (size_t i = 0; i < kHeaderBitCount; ++i) {
        const Sum cur = c[hdr_ends_[i]];
#if SONDE_EMBEDDED
        agree += ((windowSum(prev, cur) > 0) == (header_bits_[i] != 0));
#else
        const double s = cur - prev;
        agree += ((s > 0.0) == (header_bits_[i] != 0));
#endif
        // Early out once NEITHER FSK polarity can still match: a near-64
        // count is a normal-sense header, a near-zero count an inverted one
        // (inverted-sense mismatches are the agreements).
        if (static_cast<int>(i + 1) - agree > kMaxHeaderBitErrors &&
            agree > kMaxHeaderBitErrors)
            return -1;
        prev = cur;
    }
    return agree;
}

void RS41Demod::sliceBits(double start, double spb, size_t nbits, int pol,
                          uint8_t* bits) const {
#if SONDE_EMBEDDED
    // 32.32 fixed-point symbol walk (per-candidate setup is the only double
    // arithmetic): boundary b_i = floor(start + i * spb + 1/2).
    constexpr double kOne = 4294967296.0;
    const uint64_t step = static_cast<uint64_t>(std::llround(spb * kOne));
    uint64_t pos = static_cast<uint64_t>(std::llround(start * kOne)) + 0x80000000ull;
    const uint32_t* c = csum_.data();
    uint32_t prev = c[static_cast<size_t>(pos >> 32)];
    if (pol > 0) {
        for (size_t i = 0; i < nbits; ++i) {
            pos += step;
            const uint32_t cur = c[static_cast<size_t>(pos >> 32)];
            bits[i] = windowSum(prev, cur) > 0 ? 1u : 0u;
            prev = cur;
        }
    } else {
        for (size_t i = 0; i < nbits; ++i) {
            pos += step;
            const uint32_t cur = c[static_cast<size_t>(pos >> 32)];
            bits[i] = windowSum(prev, cur) < 0 ? 1u : 0u;
            prev = cur;
        }
    }
#else
    size_t b0 = static_cast<size_t>(std::llround(start));
    for (size_t i = 0; i < nbits; ++i) {
        const size_t b1 =
            static_cast<size_t>(std::llround(start + (i + 1) * spb));
        bits[i] = ((csum_[b1] - csum_[b0]) * pol > 0.0) ? 1u : 0u;
        b0 = b1;
    }
#endif
}

void RS41Demod::armSyncMemo(size_t start, int pol) {
    // Baud-offset candidates, nearest-first around the last locked offset so
    // a tracking receiver usually decodes on the first attempt.
    double rels[2 * kClockSteps + 1];
    for (int k = -kClockSteps; k <= kClockSteps; ++k) {
        rels[k + kClockSteps] = k * kClockStep;
    }
    const auto nearer = [this](double a, double b) {
        return std::abs(a - spb_rel_) < std::abs(b - spb_rel_);
    };
#if SONDE_EMBEDDED
    // Platform-independent order for equidistant candidates, so the device
    // and the host embedded build pick identical frames.
    std::stable_sort(std::begin(rels), std::end(rels), nearer);
#else
    std::sort(std::begin(rels), std::end(rels), nearer);
#endif
    memo_.valid = true;
    memo_.gen = gen_;
    memo_.sync = start;
    memo_.pol = pol;
    memo_.spb_rel = spb_rel_;
    memo_.best_present = false;
    int idx = 0;
    for (int r = 0; r < kClockCandidates; ++r) {
        memo_.rels[r] = rels[r];
        const double spb_c = spb_ * (1.0 + rels[r]);
        for (int dph : kPhaseSearch) {
            CandidateSlot& slot = memo_.slots[idx++];
            const double s = static_cast<double>(start) + dph;
            if (s < 0.0) {
                slot.state = CandidateSlot::kDone;
                continue;
            }
            slot.state = CandidateSlot::kPendingStd;
            // A slice of nbits needs csum_[llround(s + nbits * spb_c)].
            slot.need_std = static_cast<size_t>(std::llround(s + kStdBits * spb_c)) + 1;
            slot.need_max = static_cast<size_t>(std::llround(s + kMaxBits * spb_c)) + 1;
        }
    }
}

RS41Demod::TryResult RS41Demod::tryDecodeAt(size_t start, int pol,
                                            double& frame_end) {
    if (!(memo_.valid && memo_.gen == gen_ && memo_.sync == start &&
          memo_.pol == pol && memo_.spb_rel == spb_rel_)) {
        armSyncMemo(start, pol);
    }

    const size_t avail = csum_.size();
    uint8_t* bits = bits_.data();
    uint8_t* frame = frame_.data();
    bool need_audio = false;

    auto packInto = [&](size_t first_byte, size_t nbytes) {
        for (size_t bi = 0; bi < nbytes; ++bi) {
            uint8_t b = 0;
            const uint8_t* p = bits + (first_byte + bi) * 8u;
            for (int j = 0; j < 8; ++j) {
                b = static_cast<uint8_t>(b | (p[j] << j));
            }
            frame[first_byte + bi] = b;
        }
    };
    auto headerErrors = [&]() {
        int errs = 0;
        for (size_t i = 0; i < kHeaderBitCount; ++i) {
            errs += (bits[i] != header_bits_[i]);
        }
        return errs;
    };

    // Early stop (same output): once the best candidate has
    // the top rank, the remaining candidates cannot replace it (only a
    // strictly better rank or an equal rank at a lower index would, and all
    // lower indices were already evaluated), and a complete position epoch
    // is decoded immediately, so they need not be sliced or inspected.
    const bool early_stop = g_candidate_early_stop.load(std::memory_order_relaxed);
    bool top = memo_.best_present &&
               isTopRank(memo_.best_quality, memo_.best_header_errors);
    int idx = 0;
    for (int r = 0; r < kClockCandidates && !(early_stop && top); ++r) {
        const double rel = memo_.rels[r];
        const double spb_c = spb_ * (1.0 + rel);
        for (int dph : kPhaseSearch) {
            if (early_stop && top) break;
            const int index = idx++;
            CandidateSlot& slot = memo_.slots[index];
            if (slot.state == CandidateSlot::kDone) continue;
            const double s = static_cast<double>(start) + dph;
            size_t frame_bytes = static_cast<size_t>(rs41::kNDataLen);
            int errs = 0;
            if (slot.state == CandidateSlot::kPendingStd) {
                if (slot.need_std > avail) {
                    need_audio = true;
                    continue;
                }
                if (early_stop && memo_.best_present &&
                    allPacketsValid(memo_.best_quality)) {
                    // Only strictly fewer header errors can outrank the
                    // best: check the 64 header bits before any RS work.
                    sliceBits(s, spb_c, kHeaderBitCount, pol, bits);
                    const int herrs = headerErrors();
                    if (herrs >= memo_.best_header_errors) {
                        slot.state = CandidateSlot::kDone;
                        continue;
                    }
                }
                sliceBits(s, spb_c, kStdBits, pol, bits);
                // The header must still match at this phase/clock candidate.
                errs = headerErrors();
                if (errs > kMaxHeaderBitErrors) {
                    slot.state = CandidateSlot::kDone;
                    continue;
                }
                packInto(0, static_cast<size_t>(rs41::kNDataLen));
                // Extended-frame probe: the AUX packet id (0x7E..) sits at
                // frame offset 0x12B when the 198 extra bytes are present.
                // De-scramble just that byte (whitening period 64, indexed
                // from frame byte 0).
                const uint8_t aux_plain = static_cast<uint8_t>(
                    frame[rs41::kPosAux] ^
                    rs41::kWhiteningMask[rs41::kPosAux % 64]);
                if (aux_plain == static_cast<uint8_t>(rs41::kPckAux >> 8)) {
                    if (slot.need_max > avail) {
                        slot.state = CandidateSlot::kPendingExt;
                        need_audio = true;
                        continue;
                    }
                    sliceBits(s, spb_c, kMaxBits, pol, bits);
                    packInto(static_cast<size_t>(rs41::kNDataLen),
                             static_cast<size_t>(rs41::kXDataLen));
                    frame_bytes = static_cast<size_t>(rs41::kFrameLenMax);
                }
            } else { // kPendingExt: header and AUX probe already passed
                if (slot.need_max > avail) {
                    need_audio = true;
                    continue;
                }
                sliceBits(s, spb_c, kMaxBits, pol, bits);
                errs = headerErrors();
                if (early_stop && memo_.best_present &&
                    allPacketsValid(memo_.best_quality) &&
                    errs >= memo_.best_header_errors) {
                    slot.state = CandidateSlot::kDone;
                    continue;
                }
                packInto(0, static_cast<size_t>(rs41::kFrameLenMax));
                frame_bytes = static_cast<size_t>(rs41::kFrameLenMax);
            }
            slot.state = CandidateSlot::kDone;

            ++inspect_calls_;
            g_inspect_calls_total.fetch_add(1, std::memory_order_relaxed);
            const RS41FrameQuality quality =
                decoder_.inspectFrame(frame, frame_bytes);
            if (!quality.frame_crc_ok) continue;

            // First-best in candidate order: replace on strictly better, or
            // on an equal rank from an earlier candidate (evaluated late
            // because it lacked audio on an earlier push).
            const bool better =
                !memo_.best_present ||
                betterCandidateQuality(quality, errs, memo_.best_quality,
                                       memo_.best_header_errors) ||
                (index < memo_.best_index &&
                 !betterCandidateQuality(memo_.best_quality,
                                         memo_.best_header_errors, quality,
                                         errs));
            if (better) {
                std::copy(frame, frame + frame_bytes, memo_.best_frame.begin());
                memo_.best_frame_bytes = frame_bytes;
                memo_.best_rel = rel;
                memo_.best_start = s;
                memo_.best_spb = spb_c;
                memo_.best_header_errors = errs;
                memo_.best_quality = quality;
                memo_.best_index = index;
                memo_.best_present = true;
                top = isTopRank(quality, errs);
            }
        }
    }

    // A still-incomplete candidate may be the tail-valid one; wait the few
    // extra samples needed to compare it when the current best has only an
    // early diagnostic. Once GPS1+GPS3 both validate, no incomplete candidate
    // can improve the position epoch and a capture ending at this frame must
    // not lose an otherwise complete fix.
    if (need_audio &&
        (!memo_.best_present || !memo_.best_quality.positionEpochComplete())) {
        return TryResult::NeedAudio;
    }
    if (!memo_.best_present) return TryResult::Failed;

    // Only the selected frame enters the stateful decoder. Rejected timing
    // hypotheses therefore cannot ingest calibration subframes or re-key the
    // decoder, even when their early FRAME packet happened to pass CRC.
    Telemetry t;
    if (!decoder_.decodeFrame(memo_.best_frame.data(), memo_.best_frame_bytes, t)) {
        return TryResult::Failed; // inspectFrame and decodeFrame are identical
    }
    if (t.crc_ok) ++frames_crc_ok_;
    if (on_telemetry_) on_telemetry_(t);

    // Preserve FRAME-only diagnostics, but keep tracking the most recent
    // timing candidate that certified both GPS time and late-frame position.
    if (memo_.best_quality.positionEpochComplete()) spb_rel_ = memo_.best_rel;
    frame_end = memo_.best_start +
                static_cast<double>(memo_.best_frame_bytes) * 8.0 * memo_.best_spb;
    return TryResult::Decoded;
}

bool RS41Demod::decodeRawFrame(const uint8_t* frame, size_t avail, Telemetry& out) {
    const size_t kStd = static_cast<size_t>(rs41::kNDataLen);
    const size_t kExt = static_cast<size_t>(rs41::kFrameLenMax);
    if (frame == nullptr || avail < kStd) return false;
    ++frames_emitted_;
    const bool ext_avail = avail >= kExt;
    const uint8_t aux_plain = static_cast<uint8_t>(
        frame[rs41::kPosAux] ^ rs41::kWhiteningMask[rs41::kPosAux % 64]);
    size_t len = (ext_avail && aux_plain == static_cast<uint8_t>(rs41::kPckAux >> 8)) ? kExt : kStd;
    ++inspect_calls_;
    g_inspect_calls_total.fetch_add(1, std::memory_order_relaxed);
    RS41FrameQuality q = decoder_.inspectFrame(frame, len);
    if (!q.frame_crc_ok && ext_avail) {
        // The probe can be wrong on a damaged frame: try the other length.
        const size_t other = len == kExt ? kStd : kExt;
        ++inspect_calls_;
        g_inspect_calls_total.fetch_add(1, std::memory_order_relaxed);
        const RS41FrameQuality q2 = decoder_.inspectFrame(frame, other);
        if (q2.frame_crc_ok) {
            len = other;
            q = q2;
        }
    }
    if (!q.frame_crc_ok) return false;
    if (!decoder_.decodeFrame(frame, len, out)) return false;
    if (out.crc_ok) ++frames_crc_ok_;
    return true;
}

void RS41Demod::process() {
    const size_t n = bufferedSamples();
    constexpr int kHdrBits = static_cast<int>(kHeaderBitCount);
    while (scan_pos_ + hdr_span_ <= n) {
        size_t sync = 0;
        int pol = 1;
        if (pending_.valid && pending_.gen == gen_ &&
            pending_.scan_pos == scan_pos_) {
            // Same trigger and plateau as the previous push (same samples,
            // same generation): reuse them.
            sync = pending_.sync;
            pol = pending_.pol;
        } else {
            pending_.valid = false;
            // First position in [scan_pos_, n - hdr_span_] whose header
            // correlation is a sync candidate (in order, as one per loop).
            const int trig = scanTriggers(scan_pos_, n - hdr_span_ + 1);
            if (trig < 0) break;   // none yet: wait for more audio
            // FSK polarity of this candidate: near-full agreement is a
            // normal-sense header, near-zero agreement an inverted-sense one.
            pol = (2 * trig >= kHdrBits) ? 1 : -1;

            // Sync candidate. The agreement stays at its maximum over a
            // plateau of sampling phases; take the plateau midpoint within
            // one symbol, ranking each phase in the polarity the trigger
            // matched with.
            int best_agree = -1;
            size_t first_best = scan_pos_, last_best = scan_pos_;
            bool incomplete = false;
            for (size_t t = scan_pos_; t <= scan_pos_ + sym_; ++t) {
                if (t + hdr_span_ > n) {
                    incomplete = true;
                    break;
                }
                const int raw = headerAgreementAt(t);
                const int a = (raw < 0) ? -1 : (pol > 0 ? raw : kHdrBits - raw);
                if (a > best_agree) {
                    best_agree = a;
                    first_best = last_best = t;
                } else if (a == best_agree) {
                    last_best = t;
                }
            }
            if (incomplete) break; // wait for enough audio to finish the search
            sync = (first_best + last_best) / 2;
            pending_.valid = true;
            pending_.gen = gen_;
            pending_.scan_pos = scan_pos_;
            pending_.sync = sync;
            pending_.pol = pol;
        }

        double frame_end = 0.0;
        const TryResult r = tryDecodeAt(sync, pol, frame_end);
        if (r == TryResult::NeedAudio) break; // retry here on the next push
        pending_.valid = false;
        memo_.valid = false;
        ++frames_emitted_;
        if (r == TryResult::Decoded) {
            scan_pos_ = static_cast<size_t>(std::ceil(frame_end));
        } else {
            // False sync or unrecoverable frame: resume one symbol later so
            // a real header just past this trigger is still found.
            scan_pos_ = sync + sym_;
        }
    }

    // Reclaim audio behind the scan cursor (keep a small guard for the
    // negative phase offsets of the fine search).
    const size_t guard = 4;
    if (scan_pos_ > guard) {
        scan_pos_ -= trimFront(scan_pos_ - guard);
    }
}

} // namespace sonde
