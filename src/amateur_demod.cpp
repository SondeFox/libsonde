// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see amateur_demod.h. Every constant below is the Kotlin's.

#include "amateur_demod.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace sonde {
namespace amateur {

long long roundHalfUp(double v) {
    const double f = std::floor(v);
    return static_cast<long long>(f) + ((v - f) >= 0.5 ? 1 : 0);
}

namespace {

constexpr double kPi = 3.141592653589793;

inline bool finite(Real v) { return std::isfinite(v); }

// The input rates a receiver takes: the Kotlin pipelines' own requirement
// (finite, 2 kHz to Int.MAX_VALUE). Everything a receiver derives from the
// rate (decimation, window and ring lengths, bins) is an integer conversion
// that is only defined inside it; outside it a push is ignored.
inline bool usableRate(double rate) { return rate >= 2000.0 && rate <= 2147483647.0; }

// Radix-2 FFT with the Kotlin's arithmetic (twiddles by recurrence), in three
// parts so that each caller pays only for what it needs.
//
// FftPlan holds what depends on the size alone: the per-stage twiddle steps
// (double-precision cos / sin, software on the embedded target, so computed
// once per receiver and not once per stage of every transform), and for each
// stage the twiddle half way through it, reached by the recurrence itself
// (butterflies() starts a second recurrence there).
struct FftPlan {
    static constexpr int kMaxStages = 13;       // 8192 points
    int  size = 0, stages = 0;
    Real step_re[kMaxStages], step_im[kMaxStages];
    Real mid_re[kMaxStages], mid_im[kMaxStages];

    void configure(int n) {
        size = n;
        stages = 0;
        for (int length = 2; length <= n; length *= 2, ++stages) {
            const Real sr = static_cast<Real>(std::cos(-2 * kPi / length));
            const Real si = static_cast<Real>(std::sin(-2 * kPi / length));
            step_re[stages] = sr;
            step_im[stages] = si;
            Real wr = 1, wi = 0;
            for (int k = 0; k < length / 4; ++k) {
                const Real next = wr * sr - wi * si;
                wi = wr * si + wi * sr;
                wr = next;
            }
            mid_re[stages] = wr;
            mid_im[stages] = wi;
        }
    }
};

// The bit-reversal permutation, in place. A caller that fills the buffers
// itself writes each sample straight to its place instead (nextReversed).
void bitReverse(Real* re, Real* im, int size) {
    int j = 0;
    for (int i = 1; i < size; ++i) {
        int bit = size / 2;
        while (j & bit) { j ^= bit; bit >>= 1; }
        j ^= bit;
        if (i < j) {
            std::swap(re[i], re[j]);
            std::swap(im[i], im[j]);
        }
    }
}

// The bit-reversed index after `j`, counting in the order bitReverse does.
inline int nextReversed(int j, int size) {
    int bit = size / 2;
    while (j & bit) { j ^= bit; bit >>= 1; }
    return j ^ bit;
}

// The butterfly stages on bit-reversed input: every butterfly of the Kotlin's
// transform, with its operands and its operations, in another order.
//
// The Kotlin walks the blocks of a stage and steps the twiddle inside each.
// The twiddle at a position is the same value in every block (the same
// recurrence from 1), and the butterflies of a stage touch disjoint pairs, so
// here the twiddle is stepped once per position and applied to that position
// in every block: size - 1 steps per transform instead of size / 2 per stage.
//
// Two stages are done in one pass over the data. A butterfly of the upper
// stage joins the outputs of two butterflies of the lower one, so four points
// (a, a + h, a + 2h, a + 3h; h is half the lower stage's length) are loaded
// once, go through their two lower and two upper butterflies and are stored
// once. The upper stage's twiddles at k and k + h are needed together; the
// second runs as its own recurrence from the plan's mid value, which is the
// recurrence's own value there.
//
// The first position of every stage has the twiddle 1 + 0i, and there the
// two products are not formed: 1 * x is x, and 0 * y is a zero for the finite
// y a transform of finite samples holds, so x - 0 * y is x. Only the sign of
// a zero result can differ from the multiplied form, and a zero's sign
// reaches nothing but the signs of other zeros through additions and
// multiplications; the callers take re * re + im * im of the result, which
// is the same number either way. (A transform that has overflowed holds an
// infinity, which the callers reject through the sum of the spectrum; with
// or without the product that sum is not finite.)
void butterflies(const FftPlan& plan, Real* re, Real* im) {
    const int size = plan.size;
    int stage = 0, length = 2;
    if (plan.stages & 1) {
        // An odd number of stages: the first on its own. Its twiddle is 1.
        for (int a = 0; a < size; a += 2) {
            const Real ar = re[a], ai = im[a], br = re[a + 1], bi = im[a + 1];
            re[a + 1] = ar - br; im[a + 1] = ai - bi;
            re[a] = ar + br; im[a] = ai + bi;
        }
        stage = 1;
        length = 4;
    }
    for (; stage + 1 < plan.stages; stage += 2, length *= 4) {
        const int h = length / 2;           // half the lower stage
        const int group = 4 * h;            // the upper stage's length
        const Real lr = plan.step_re[stage], li = plan.step_im[stage];
        const Real ur = plan.step_re[stage + 1], ui = plan.step_im[stage + 1];
        // Upper twiddle at h: the plan's mid value.
        Real vr = plan.mid_re[stage + 1], vi = plan.mid_im[stage + 1];
        // Position 0: the lower twiddle and the upper one at 0 are 1.
        for (int a = 0; a < size; a += group) {
            const int b = a + h, c = b + h, d = c + h;
            const Real ar = re[a], ai = im[a], br = re[b], bi = im[b];
            const Real cr = re[c], ci = im[c], dr = re[d], di = im[d];
            // Lower stage: (a, b) and (c, d).
            const Real b1r = ar - br, b1i = ai - bi;
            const Real a1r = ar + br, a1i = ai + bi;
            const Real d1r = cr - dr, d1i = ci - di;
            const Real c1r = cr + dr, c1i = ci + di;
            // Upper stage: (a, c) with 1, (b, d) with the twiddle at h.
            const Real tr = vr * d1r - vi * d1i;
            const Real ti = vr * d1i + vi * d1r;
            re[c] = a1r - c1r; im[c] = a1i - c1i;
            re[a] = a1r + c1r; im[a] = a1i + c1i;
            re[d] = b1r - tr; im[d] = b1i - ti;
            re[b] = b1r + tr; im[b] = b1i + ti;
        }
        // The twiddles after the first step of their recurrences (those from
        // 1 + 0i with the Kotlin's operations).
        const Real one = 1, zero = 0;
        Real wr = one * lr - zero * li, wi = one * li + zero * lr;     // lower, at k
        Real ur_k = one * ur - zero * ui, ui_k = one * ui + zero * ur; // upper, at k
        {
            const Real next = vr * ur - vi * ui;                       // upper, at k + h
            vi = vr * ui + vi * ur;
            vr = next;
        }
        for (int k = 1; k < h; ++k) {
            for (int a = k; a < size; a += group) {
                const int b = a + h, c = b + h, d = c + h;
                const Real ar = re[a], ai = im[a], br = re[b], bi = im[b];
                const Real cr = re[c], ci = im[c], dr = re[d], di = im[d];
                // Lower stage: (a, b) and (c, d), the same twiddle.
                const Real pr = wr * br - wi * bi;
                const Real pi = wr * bi + wi * br;
                const Real b1r = ar - pr, b1i = ai - pi;
                const Real a1r = ar + pr, a1i = ai + pi;
                const Real qr = wr * dr - wi * di;
                const Real qi = wr * di + wi * dr;
                const Real d1r = cr - qr, d1i = ci - qi;
                const Real c1r = cr + qr, c1i = ci + qi;
                // Upper stage: (a, c) at k, (b, d) at k + h.
                const Real sr = ur_k * c1r - ui_k * c1i;
                const Real si = ur_k * c1i + ui_k * c1r;
                re[c] = a1r - sr; im[c] = a1i - si;
                re[a] = a1r + sr; im[a] = a1i + si;
                const Real tr = vr * d1r - vi * d1i;
                const Real ti = vr * d1i + vi * d1r;
                re[d] = b1r - tr; im[d] = b1i - ti;
                re[b] = b1r + tr; im[b] = b1i + ti;
            }
            Real next = wr * lr - wi * li;
            wi = wr * li + wi * lr;
            wr = next;
            next = ur_k * ur - ui_k * ui;
            ui_k = ur_k * ui + ui_k * ur;
            ur_k = next;
            next = vr * ur - vi * ui;
            vi = vr * ui + vi * ur;
            vr = next;
        }
    }
}

// The median of `size` values (sorted[size / 2] in the Kotlin); `values` is
// scratch and is reordered.
inline Real medianOf(Real* values, int size) {
    std::nth_element(values, values + size / 2, values + size);
    return values[size / 2];
}

inline Real clampHalf(Real v) {
    return v < static_cast<Real>(-0.5) ? static_cast<Real>(-0.5)
                                       : (v > static_cast<Real>(0.5) ? static_cast<Real>(0.5) : v);
}

} // namespace

// ============================================================== Horus ====

// An FFT comb acquires arbitrary carrier offsets; lock is held through a burst.
//
// The first block that shows four lines takes the lock, as in the Kotlin, so
// that a short preamble is not missed. That block may hold only the first
// few milliseconds of a transmission: one or two tones and the splatter of
// their onset, which passes for the other two when the channel was quiet
// before. The comb found then sits one or two tone spacings off, three of its
// four tones are real, and a lock that was simply held would stay on it for
// good. So the search goes
// on while locked: a comb elsewhere that holds more power and whose weakest
// tone clearly beats the weakest of the locked one replaces it (Moved), and
// estimates near the lock are averaged and followed (Retuned), which also
// tracks a drifting transmitter that never pauses. The Kotlin ToneLocator
// does the same, decision for decision.
struct HorusReceiver::Locator {
    enum class Update { None, Lost, Found, Moved, Retuned };
    static constexpr int N = kFftSize;
    static constexpr int kMask = N - 1;         // N is a power of two
    // A comb at least this far from the locked one is another comb, not a
    // better estimate of the same: a quarter of the tone spacing.
    static constexpr double kMoveHz = kSpacingHz / 4;
    // ... and it wins when its weakest tone is this many times the weakest
    // of the locked comb (an empty slot of a misplaced comb holds noise or
    // splatter; a candidate's tones are all at least 5 times the floor) and
    // its four tones together hold more power than the locked four.
    static constexpr double kMoveRatio = 3.0;
    // Estimates near the lock: smoothing, and the error that is corrected.
    // A single estimate scatters by some 15 Hz on keyed tones.
    static constexpr double kTrackGain = 0.25;
    static constexpr double kRetuneHz = 20.0;

    Locator(double r, bool follow)
        : rate(static_cast<Real>(r)), bins_per_hz(static_cast<Real>(N / r)), following(follow) {
        plan.configure(N);
        for (int i = 0; i < N; ++i) {
            window[i] = static_cast<Real>(0.5 - 0.5 * std::cos(2 * kPi * i / (N - 1)));
            spectrum[i] = 0;
        }
        // Which combs the search tries, and where the tones of a comb are.
        // Both depend on the rate alone. The four bins of a comb are the
        // Kotlin's rounding of each tone's frequency; at every rate tried
        // they are the comb's first bin plus four fixed steps, and the search
        // then needs no arithmetic per tone. That is checked here for every
        // comb, with the expression itself; a rate where it does not hold
        // keeps the expression.
        max_bin = static_cast<int>(N / 2 - 3 * kSpacingHz * N / static_cast<double>(rate) - 3);
        fixed_steps = true;
        for (int bin = kFirstBin; bin < max_bin; ++bin) {
            int bins[4];
            combBins(bin, bins);
            for (int t = 0; t < 4; ++t) {
                if (bin == kFirstBin) step[t] = bins[t] - bin;
                else if (bins[t] - bin != step[t]) fixed_steps = false;
            }
        }
    }

    void reset() {
        count = 0; locked = false; missing = 0;
        for (Real& s : spectrum) s = 0;
    }

    // The search looks at some 450 combs of four tones per block, and since
    // it goes on while locked it is the lane's standing cost. So the
    // strongest bin within two of every bin is found once per block
    // (prepare), a comb costs four look-ups, and a peak is interpolated only
    // for a comb that takes the lead. The values are those of the Kotlin's
    // peak(), which does all of it per tone.
    void prepare() {
        for (int centre = 0; centre < N; ++centre) {
            int best = -2;
            Real power = -1;
            for (int d = -2; d <= 2; ++d) {
                const Real p = spectrum[(centre + d) & kMask];
                if (p > power) { power = p; best = d; }
            }
            near_power[centre] = power;
            near_offset[centre] = static_cast<int8_t>(best);
        }
    }

    int binOf(Real hz) const {
#if SONDE_EMBEDDED
        // No double arithmetic per tone: it is software on the target.
        return static_cast<int>(std::floor(hz * bins_per_hz + 0.5f));
#else
        return static_cast<int>(roundHalfUp(static_cast<double>(hz * N / rate)));
#endif
    }

    // The bins of the four tones of the comb whose first tone is on `bin`.
    void combBins(int bin, int* bins) const {
        const Real base = bin * rate / N;
        for (int t = 0; t < 4; ++t) bins[t] = binOf(base + t * static_cast<Real>(kSpacingHz));
    }

    // Power of the strongest bin within two of `bin`.
    Real powerNear(int bin) const { return near_power[bin & kMask]; }

    // Frequency of that peak, interpolated over its neighbours.
    Real peakHz(int bin) const {
        const int best = bin + near_offset[bin & kMask];
        const Real power = spectrum[best & kMask];
        const Real left = spectrum[(best - 1) & kMask];
        const Real right = spectrum[(best + 1) & kMask];
        const Real denominator = left - 2 * power + right;
        const Real fraction = denominator < static_cast<Real>(-1e-20)
            ? clampHalf(static_cast<Real>(0.5) * (left - right) / denominator) : 0;
        return (best + fraction) * rate / N;
    }

    // The comb with the most power among those whose four tones all stand
    // out of the floor (a DC spike is insufficient): its first tone, the
    // power of its weakest tone and of all four.
    bool search(Real floor, Real* first, Real* weakest, Real* total) const {
        Real score = 0, candidate = 0, candidate_min = 0;
        bool found = false;
        const Real gate = floor * 5;
        for (int bin = kFirstBin; bin < max_bin; ++bin) {
            int bins[4];
            if (fixed_steps) {
                for (int t = 0; t < 4; ++t) bins[t] = bin + step[t];
            } else {
                combBins(bin, bins);
            }
            Real sum = 0, minimum = 0;
            for (int t = 0; t < 4; ++t) {
                const Real power = powerNear(bins[t]);
                sum += power;
                minimum = t == 0 ? power : std::min(minimum, power);
            }
            if (minimum > gate && sum > score) {
                Real estimate = 0;
                for (int t = 0; t < 4; ++t) {
                    estimate += peakHz(bins[t]) - t * static_cast<Real>(kSpacingHz);
                }
                score = sum;
                candidate = estimate / 4;
                candidate_min = minimum;
                found = true;
            }
        }
        if (found) { *first = candidate; *weakest = candidate_min; *total = score; }
        return found;
    }

    // One sample into the block at `index`, windowed.
    void window_in(int index, Real r, Real q) {
        re[index] = r * window[index];
        im[index] = q * window[index];
    }

    // The next sample into the block; true when the block is complete
    // (frame()).
    bool add(Real r, Real q) {
        window_in(count, r, q);
        return ++count == N;
    }

    // The block's spectrum into the average, and what the lock does with it.
    Update frame(Real* tone) {
        count = 0;
        bitReverse(re, im, N);
        butterflies(plan, re, im);
        // The averaged spectrum, and in the same pass the copy the median is
        // selected in (the transform's buffer, which is free now) and the
        // sum that shows an overflowing input.
        Real total = 0;
        for (int i = 0; i < N; ++i) {
            const Real power = re[i] * re[i] + im[i] * im[i];
            const Real averaged = static_cast<Real>(0.4) * power + static_cast<Real>(0.6) * spectrum[i];
            spectrum[i] = averaged;
            re[i] = averaged;
            total += averaged;
        }
        if (!finite(total)) {
            // Not finite: start over instead of ordering NaNs.
            const bool was_locked = locked;
            reset();
            return was_locked ? Update::Lost : Update::None;
        }
        const Real floor = std::max(medianOf(re, N), static_cast<Real>(1e-20));
        prepare();
        Real candidate = 0, candidate_min = 0, candidate_sum = 0;
        if (locked) {
            int strong = 0;
            Real own_min = 0, own_sum = 0;
            for (int t = 0; t < 4; ++t) {
                const Real power = powerNear(binOf(first_tone + t * static_cast<Real>(kSpacingHz)));
                if (power > floor * 3) ++strong;
                own_min = t == 0 ? power : std::min(own_min, power);
                own_sum += power;
            }
            if (strong == 0) ++missing; else missing = 0;
            if (missing >= 6) { reset(); return Update::Lost; }
            if (!following) return Update::None;
            if (!search(floor, &candidate, &candidate_min, &candidate_sum)) return Update::None;
            const Real away = candidate - first_tone;
            if (away > static_cast<Real>(kMoveHz) || away < static_cast<Real>(-kMoveHz)) {
                // The locked comb keeps the lock while one of its tones is
                // merely unused for a moment: the other comb must also hold
                // more power in all.
                if (!(candidate_min > own_min * static_cast<Real>(kMoveRatio)) ||
                    !(candidate_sum > own_sum)) {
                    return Update::None;
                }
                first_tone = candidate;
                track = candidate;
                *tone = candidate;
                return Update::Moved;
            }
            track += static_cast<Real>(kTrackGain) * (candidate - track);
            const Real error = track - first_tone;
            if (!(error > static_cast<Real>(kRetuneHz) || error < static_cast<Real>(-kRetuneHz))) {
                return Update::None;
            }
            first_tone = track;
            *tone = track;
            return Update::Retuned;
        }
        if (!search(floor, &candidate, &candidate_min, &candidate_sum)) return Update::None;
        first_tone = candidate;
        track = candidate;
        locked = true;
        missing = 0;
        *tone = candidate;
        return Update::Found;
    }

    static constexpr int kFirstBin = -N / 2 + 3;    // the first comb tried

    Real rate;
    Real bins_per_hz;
    bool following;      // false: hold the first lock (regression tests only)
    FftPlan plan;
    int  max_bin = 0;            // one past the last comb tried
    bool fixed_steps = true;     // every comb's bins are its first bin + step[]
    int  step[4] = {0, 0, 0, 0};
    Real re[N], im[N], spectrum[N], window[N];
    Real near_power[N];      // strongest bin within two of each bin: its power
    int8_t near_offset[N];   // ... and where it is, -2..2
    int  count = 0;
    bool locked = false;
    Real first_tone = 0;
    Real track = 0;      // smoothed estimate of the locked comb's first tone
    int  missing = 0;
};

// Four sliding one-symbol correlators.
struct HorusReceiver::Correlator {
    Correlator(double rate, int len, Real first_tone) : length(len) {
        for (int t = 0; t < 4; ++t) {
            const double hz = static_cast<double>(first_tone) + t * kSpacingHz;
            step_re[t] = static_cast<Real>(std::cos(-2 * kPi * hz / rate));
            step_im[t] = static_cast<Real>(std::sin(-2 * kPi * hz / rate));
            phase_re[t] = 1; phase_im[t] = 0;
            sum_re[t] = 0; sum_im[t] = 0;
            ring_re[t].assign(static_cast<size_t>(len), 0);
            ring_im[t].assign(static_cast<size_t>(len), 0);
        }
    }

    // The same correlators on slightly different tones: the oscillators keep
    // their phase, and the sums run out the old products within one symbol.
    void retune(double rate, Real first_tone) {
        for (int t = 0; t < 4; ++t) {
            const double hz = static_cast<double>(first_tone) + t * kSpacingHz;
            step_re[t] = static_cast<Real>(std::cos(-2 * kPi * hz / rate));
            step_im[t] = static_cast<Real>(std::sin(-2 * kPi * hz / rate));
        }
    }

    bool ready() const { return count >= length; }

    void push(Real re, Real im) {
        const size_t at = static_cast<size_t>(index);
        for (int t = 0; t < 4; ++t) {
            const Real pr = phase_re[t], pi = phase_im[t];
            const Real r = re * pr - im * pi, q = re * pi + im * pr;
            sum_re[t] += r - ring_re[t][at];
            sum_im[t] += q - ring_im[t][at];
            ring_re[t][at] = r; ring_im[t][at] = q;
            phase_re[t] = pr * step_re[t] - pi * step_im[t];
            phase_im[t] = pr * step_im[t] + pi * step_re[t];
        }
        if (++index == length) index = 0;
        if (count < length) ++count;
#if SONDE_EMBEDDED
        // Single precision only: keep the oscillators on the unit circle and
        // the sliding sums equal to what their rings hold.
        if ((++housekeeping & 1023) == 0) {
            for (int t = 0; t < 4; ++t) {
                const float m = std::sqrt(phase_re[t] * phase_re[t] + phase_im[t] * phase_im[t]);
                if (m > 0) { phase_re[t] /= m; phase_im[t] /= m; }
            }
            if ((housekeeping & 65535) == 0) {
                for (int t = 0; t < 4; ++t) {
                    float sr = 0, si = 0;
                    for (int k = 0; k < length; ++k) {
                        sr += ring_re[t][static_cast<size_t>(k)];
                        si += ring_im[t][static_cast<size_t>(k)];
                    }
                    sum_re[t] = sr; sum_im[t] = si;
                }
            }
        }
#endif
    }

    int symbol() const {
        int best = 0;
        Real power = -1;
        for (int t = 0; t < 4; ++t) {
            const Real p = sum_re[t] * sum_re[t] + sum_im[t] * sum_im[t];
            if (p > power) { power = p; best = t; }
        }
        return best;
    }

    int  length;
    Real step_re[4], step_im[4], phase_re[4], phase_im[4], sum_re[4], sum_im[4];
    std::vector<Real> ring_re[4], ring_im[4];
    int  index = 0, count = 0;
#if SONDE_EMBEDDED
    uint32_t housekeeping = 0;
#endif
};

HorusReceiver::HorusReceiver() = default;
HorusReceiver::~HorusReceiver() = default;

void HorusReceiver::reset() {
    in_rate_ = 0.0;
    core_rate_ = 0.0;
    locator_.reset();
    correlator_.reset();
    acc_re_ = acc_im_ = 0;
    acc_n_ = 0;
    sample_index_ = 0;
    have_last_ = false;
    resetFramers();
}

void HorusReceiver::configure(double rate) {
    reset();
    in_rate_ = rate;
    decimation_ = static_cast<int>(std::max(1LL, roundHalfUp(rate / kTargetRateHz)));
    core_rate_ = rate / decimation_;
    scale_.configure(decimation_);
    window_ = static_cast<int>(std::max(4LL, roundHalfUp(core_rate_ / kBaud)));
    locator_ = std::make_unique<Locator>(core_rate_, lock_following_);
    clock_step_ = static_cast<Real>(kBaud * kPhases / core_rate_);
}

void HorusReceiver::resetFramers() {
    symbol_clock_ = 0;
    tick_index_ = 0;
    for (horus::FrameCollector& f : framers_) f.reset();
}

void HorusReceiver::push(const std::complex<float>* iq, size_t count, double rate, Sink& sink) {
    if (iq == nullptr || count == 0 || !usableRate(rate)) return;
    if (rate != in_rate_) configure(rate);
    sink_ = &sink;
    // Reuse the host's centred narrow IQ: one boxcar, no second mixer. The
    // sums live in locals for the length of the block (consume() does not
    // touch them), and a group's mean is taken as scale_ says.
    //
    // While no tones are locked, which is most of the time, a sample only
    // goes into the locator's block. Those samples are handled here (`quiet`
    // counts how many more may be: up to the one that completes the block)
    // and everything else goes through consume(): a locked receiver, the
    // sample that completes a block, a sample that is not finite. What
    // consume() would have done with a quiet sample is exactly this.
    const int decimation = decimation_;
    Locator& locator = *locator_;
    Real acc_re = acc_re_, acc_im = acc_im_;
    int acc_n = acc_n_;
    int quiet = correlator_ ? 0 : Locator::N - 1 - locator.count;
    int taken = 0;
    for (size_t i = 0; i < count; ++i) {
        acc_re += iq[i].real();
        acc_im += iq[i].imag();
        if (++acc_n != decimation) continue;
        const Real re = scale_.mean(acc_re), im = scale_.mean(acc_im);
        acc_re = 0; acc_im = 0; acc_n = 0;
        if (taken < quiet && finite(re) && finite(im)) {
            locator.window_in(locator.count + taken, re, im);
            ++taken;
            continue;
        }
        locator.count += taken;
        sample_index_ += taken;
        consume(re, im);
        quiet = correlator_ ? 0 : Locator::N - 1 - locator.count;
        taken = 0;
    }
    locator.count += taken;
    sample_index_ += taken;
    acc_re_ = acc_re; acc_im_ = acc_im; acc_n_ = acc_n;
    sink_ = nullptr;
}

void HorusReceiver::consume(Real re, Real im) {
    ++sample_index_;
    if (!finite(re) || !finite(im)) {
        locator_->reset();
        correlator_.reset();
        resetFramers();
        return;
    }
    if (locator_->add(re, im)) blockComplete();
    if (!correlator_) return;
    correlator_->push(re, im);
    symbol_clock_ += clock_step_;
    if (symbol_clock_ >= 1) {
        symbol_clock_ -= 1;
        const int phase = tick_index_++ % kPhases;
        if (tick_index_ >= kPhases * 1024) tick_index_ -= kPhases * 1024;
        if (correlator_->ready()) framers_[phase].push(correlator_->symbol(), lookup_, *this);
    }
}

// A locator block is complete: its verdict on the lock, before the sample
// that completed it goes to the correlators.
void HorusReceiver::blockComplete() {
    Real tone = 0;
    switch (locator_->frame(&tone)) {
        case Locator::Update::None:
            break;
        case Locator::Update::Lost:
            correlator_.reset();
            resetFramers();
            break;
        case Locator::Update::Found:
            if (!correlator_) {
                correlator_ = std::make_unique<Correlator>(core_rate_, window_, tone);
                ++acquisitions_;
                resetFramers();
            }
            break;
        case Locator::Update::Moved:
            // Another comb: what the framers hold was demodulated on the
            // wrong tones.
            correlator_ = std::make_unique<Correlator>(core_rate_, window_, tone);
            ++acquisitions_;
            resetFramers();
            break;
        case Locator::Update::Retuned:
            if (correlator_) correlator_->retune(core_rate_, tone);
            break;
    }
}

bool HorusReceiver::firstTone(double* hz) const {
    if (!locator_ || !locator_->locked) return false;
    if (hz) *hz = static_cast<double>(locator_->first_tone);
    return true;
}

// The eight clock phases can only agree on an identical packet: publish once.
void HorusReceiver::onHorusPacket(const horus::Packet& p) {
    const bool same = have_last_ && last_len_ == p.raw_len &&
                      std::memcmp(last_raw_, p.raw, p.raw_len) == 0;
    if (same && !(static_cast<double>(sample_index_ - last_sample_) > core_rate_ / 2)) return;
    have_last_ = true;
    std::memcpy(last_raw_, p.raw, p.raw_len);
    last_len_ = p.raw_len;
    last_sample_ = sample_index_;
    ++packets_ok_;
    if (sink_) sink_->onHorusTelemetry(p);
}

// =============================================================== RTTY ====

// Averaged-spectrum search for two tones `shift` apart. Lock is held through
// the payload's idle and key-up gaps and dropped only after both tones have
// been absent for several seconds.
//
// The pair search goes on while locked (setLockFollowing(false) turns that
// off for the regression tests; the Kotlin ToneLocator does the same). The
// acquisition
// thresholds assume a spectrum averaged over several frames. When the noise
// floor jumps (silence, then noise: a receiver or its gain switched on) the
// average is one frame old again, single noise bins pass for a tone pair,
// and that pair is then held for as long as there is noise, because one of
// its bins is "strong" often enough; a pair with one bin on the real mark
// tone is held for as long as the signal lasts. So the pair search goes on
// while locked: a pair elsewhere that passes the same tests, holds more
// power, and whose weaker tone clearly beats the weaker of the locked pair
// replaces it (Moved), and the recent samples are demodulated again.
struct RttyReceiver::Locator {
    enum class Update { None, Lost, Locked, Moved };

    static constexpr double kShiftToleranceHz = 90.0;
    static constexpr double kEdgeHz = 1000.0;
    static constexpr double kAcquireRatio = 8.0;
    static constexpr int kAcquireFrames = 8;
    // Mark and space within 15 dB of each other in the averaged spectrum.
    static constexpr double kBalanceRatio = 31.6;
    // The pair's stronger tone within 20 dB of the strongest non-DC bin.
    static constexpr double kStrongestRatio = 100.0;
    // A receiver's DC spike is not a competing signal.
    static constexpr int kDcBins = 2;
    // A tone line stands 6 dB above the mean of its 45-100 Hz neighbourhood.
    static constexpr double kLineRatio = 4.0;
    static constexpr double kLineInnerHz = 45.0;
    static constexpr double kLineOuterHz = 100.0;
    static constexpr double kTrackRatio = 4.0;
    static constexpr int kTrackBins = 3;
    static constexpr double kTrackGain = 0.5;
    static constexpr double kLostSeconds = 4.0;
    // A pair elsewhere wins when its weaker tone is this many times the
    // weaker of the locked pair (a bin of a misplaced pair holds noise; a
    // candidate's tones are both at least kAcquireRatio times the floor) and
    // the two together hold more power than the locked two.
    static constexpr double kMoveRatio = 3.0;

    // ~12 Hz bins resolve the 610 Hz pair.
    static int fftSizeFor(double rate) {
        int n = 256;
        while (n < 8192 && rate / n > 12.5) n *= 2;
        return n;
    }

    Locator(double r, double shift, bool follow)
        : size(fftSizeFor(r)), mask(size - 1), rate(static_cast<Real>(r)),
          shift_hz(static_cast<Real>(shift)), following(follow) {
        const size_t n = static_cast<size_t>(size);
        plan.configure(size);
        re.assign(n, 0); im.assign(n, 0); spectrum.assign(n, 0);
        line_state.assign(n, kLineUnknown);
        window.resize(n);
        for (int i = 0; i < size; ++i) {
            window[static_cast<size_t>(i)] =
                static_cast<Real>(0.5 - 0.5 * std::cos(2 * kPi * i / (size - 1)));
        }
        bin_hz = static_cast<Real>(r / size);
        lost_after = static_cast<int>(std::max(2LL, roundHalfUp(kLostSeconds * r / size)));
        const double bin = r / size;
        line_inner = static_cast<int>(std::max(2LL, roundHalfUp(kLineInnerHz / bin)));
        line_outer = static_cast<int>(
            std::max(static_cast<long long>(line_inner) + 2, roundHalfUp(kLineOuterHz / bin)));
        line_span = static_cast<Real>(2 * (line_outer - line_inner + 1));
        // The bounds of the pair search (findPair), which depend on the rate
        // alone: computed here because they are double arithmetic.
        const double search_bin = static_cast<double>(bin_hz);
        const double shift_bins = static_cast<double>(shift_hz) / search_bin;
        tolerance = static_cast<int>(std::max(1LL, roundHalfUp(kShiftToleranceHz / search_bin)));
        const int edge = static_cast<int>(roundHalfUp(kEdgeHz / search_bin));
        shift_round = static_cast<int>(roundHalfUp(shift_bins));
        first_low = -size / 2 + edge;
        last_low = size / 2 - edge - shift_round - tolerance;
    }

    void reset() {
        count = 0; frames = 0; locked = false; missing = 0;
        std::fill(spectrum.begin(), spectrum.end(), static_cast<Real>(0));
    }

    // The size is a power of two: a bin index wraps with a mask.
    Real at(int bin) const { return spectrum[static_cast<size_t>(bin & mask)]; }

    // Strongest bin within `radius` of `hz`, refined by a parabolic fit.
    void peak(Real hz, int radius) {
        const int bin = static_cast<int>(roundHalfUp(static_cast<double>(hz / bin_hz)));
        int best = bin;
        Real power = -1;
        for (int i = bin - radius; i <= bin + radius; ++i) {
            const Real p = at(i);
            if (p > power) { power = p; best = i; }
        }
        const Real left = at(best - 1), right = at(best + 1);
        const Real denominator = left - 2 * power + right;
        const Real fraction = denominator < static_cast<Real>(-1e-30)
            ? clampHalf(static_cast<Real>(0.5) * (left - right) / denominator) : 0;
        peak_hz = (best + fraction) * bin_hz;
        peak_power = power;
    }

    // A bin well above its 45-100 Hz surroundings on both sides.
    bool isLine(int bin) const {
        const Real* s = spectrum.data();
        Real sum = 0;
        for (int d = line_inner; d <= line_outer; ++d) {
            sum += s[(bin - d) & mask] + s[(bin + d) & mask];
        }
        return s[bin & mask] * line_span >= static_cast<Real>(kLineRatio) * sum;
    }

    // isLine, worked out at most once per bin and frame: the pair search asks
    // about the same bin as the low tone of up to 2 * tolerance + 1 pairs and
    // as the high tone of as many.
    bool line(int bin) {
        if (!line_state_current) {
            std::fill(line_state.begin(), line_state.end(), kLineUnknown);
            line_state_current = true;
        }
        uint8_t& state = line_state[static_cast<size_t>(bin & mask)];
        if (state == kLineUnknown) state = isLine(bin) ? kLineYes : kLineNo;
        return state == kLineYes;
    }

    // One sample has gone into the receiver's history; true when the frame
    // is complete (frame()).
    bool add() { return ++count == size; }

    // The frame is the last `size` samples of the receiver's history ring
    // (`next` is where the following sample will go, `capacity` the ring's
    // length): windowed here in one pass, each product written straight to
    // its bit-reversed place, instead of sample by sample into a second
    // buffer. Then the spectrum average and what the lock does with it.
    Update frame(const Real* history_re, const Real* history_im, size_t next, size_t capacity) {
        count = 0;
        {
            const size_t n = static_cast<size_t>(size);
            size_t from = next >= n ? next - n : next + capacity - n;
            const Real* w = window.data();
            Real* out_re = re.data();
            Real* out_im = im.data();
            int j = 0;
            for (int i = 0; i < size; ++i) {
                out_re[j] = history_re[from] * w[i];
                out_im[j] = history_im[from] * w[i];
                if (++from == capacity) from = 0;
                j = nextReversed(j, size);
            }
        }
        butterflies(plan, re.data(), im.data());
        // The averaged spectrum, and in the same pass the copy the median is
        // selected in (the transform's buffer, which is free now) and the
        // sum that shows an overflowing input.
        Real total = 0;
        {
            Real* r = re.data();
            const Real* q = im.data();
            Real* s = spectrum.data();
            if (frames == 0) {
                for (int i = 0; i < size; ++i) {
                    const Real power = r[i] * r[i] + q[i] * q[i];
                    s[i] = power;
                    r[i] = power;
                    total += power;
                }
            } else {
                for (int i = 0; i < size; ++i) {
                    const Real power = r[i] * r[i] + q[i] * q[i];
                    const Real averaged =
                        static_cast<Real>(0.3) * power + static_cast<Real>(0.7) * s[i];
                    s[i] = averaged;
                    r[i] = averaged;
                    total += averaged;
                }
            }
        }
        if (frames < 1 << 30) ++frames;
        line_state_current = false;
        if (!finite(total)) {
            // Not finite: start over instead of ordering NaNs.
            const bool was_locked = locked;
            reset();
            return was_locked ? Update::Lost : Update::None;
        }
        const Real floor = std::max(medianOf(re.data(), size), static_cast<Real>(1e-30));
        return locked ? track(floor) : acquire(floor);
    }

    Update track(Real floor) {
        peak(low_hz, kTrackBins);
        const Real low = peak_hz;
        const Real low_power = peak_power;
        const bool low_strong = peak_power > floor * static_cast<Real>(kTrackRatio);
        peak(high_hz, kTrackBins);
        const Real high = peak_hz;
        const Real high_power = peak_power;
        const bool high_strong = peak_power > floor * static_cast<Real>(kTrackRatio);
        if (following) {
            Real other_low = 0, other_high = 0, other_power = 0, other_weaker = 0;
            if (findPair(floor, &other_low, &other_high, &other_power, &other_weaker) &&
                std::fabs(other_low - low_hz) > static_cast<Real>(kShiftToleranceHz) &&
                other_power > low_power + high_power &&
                other_weaker > std::min(low_power, high_power) * static_cast<Real>(kMoveRatio)) {
                missing = 0;
                low_hz = other_low;
                high_hz = other_high;
                return Update::Moved;
            }
        }
        if (!low_strong && !high_strong) {
            if (++missing >= lost_after) { reset(); return Update::Lost; }
            return Update::None;
        }
        missing = 0;
        // Idle transmits only the mark tone; move the pair together so the
        // shift is kept.
        const Real delta = (low_strong && high_strong)
            ? ((low - low_hz) + (high - high_hz)) / 2
            : (low_strong ? low - low_hz : high - high_hz);
        if (std::fabs(delta) < bin_hz / 8) return Update::None;
        low_hz += static_cast<Real>(kTrackGain) * delta;
        high_hz += static_cast<Real>(kTrackGain) * delta;
        return Update::Locked;
    }

    Update acquire(Real floor) {
        Real low = 0, high = 0, power = 0, weaker = 0;
        if (!findPair(floor, &low, &high, &power, &weaker)) return Update::None;
        locked = true;
        missing = 0;
        low_hz = low;
        high_hz = high;
        return Update::Locked;
    }

    // The strongest pair of lines one shift apart that could be this
    // signal's mark and space: their frequencies, the power of the two and
    // of the weaker one.
    //
    // This runs on every frame, locked or not, and on a channel that holds
    // some other signal a large share of the bins passes the power gate, so
    // it is written to do little per bin: masks for the wrap, the line test
    // once per bin (line()), and a low bin that is not a line is dropped at
    // the first pair that asks, since no pair with it can be accepted. The
    // pairs accepted, and their order, are the Kotlin's.
    bool findPair(Real floor, Real* pair_low, Real* pair_high, Real* pair_power,
                  Real* pair_weaker) {
        // Single noise bins fluctuate wildly until several frames are
        // averaged; real tones then pass within a frame or two of keying.
        if (frames < kAcquireFrames) return false;
        const Real* s = spectrum.data();
        // Keyed FSK puts comparable energy in both tones, unlike splatter or
        // window leakage beside one carrier, and the pair must be near the
        // strongest signal in the channel (the DC bins apart).
        Real strongest = 0;
        const int last_bin = last_low + shift_round + tolerance;
        for (int b = first_low; b <= std::min(last_bin, -kDcBins - 1); ++b) {
            strongest = std::max(strongest, s[b & mask]);
        }
        for (int b = std::max(first_low, kDcBins + 1); b <= last_bin; ++b) {
            strongest = std::max(strongest, s[b & mask]);
        }
        Real best = 0;
        int best_low = 0, best_high = 0;
        const Real gate = floor * static_cast<Real>(kAcquireRatio);
        for (int low = first_low; low <= last_low; ++low) {
            const Real low_power = s[low & mask];
            if (low_power <= gate) continue;
            const int last_high = low + shift_round + tolerance;
            for (int high = low + shift_round - tolerance; high <= last_high; ++high) {
                const Real high_power = s[high & mask];
                if (high_power <= gate || low_power + high_power <= best) continue;
                const Real strong = std::max(low_power, high_power);
                if (std::min(low_power, high_power) * static_cast<Real>(kBalanceRatio) < strong) continue;
                if (strong * static_cast<Real>(kStrongestRatio) < strongest) continue;
                if (!line(low)) break;
                if (!line(high)) continue;
                best = low_power + high_power;
                best_low = low;
                best_high = high;
            }
        }
        if (best == 0) return false;
        peak(best_low * bin_hz, 1);
        const Real low = peak_hz;
        peak(best_high * bin_hz, 1);
        const Real high = peak_hz;
        if (std::fabs(high - low - shift_hz) > static_cast<Real>(kShiftToleranceHz)) {
            return false;
        }
        *pair_low = low;
        *pair_high = high;
        *pair_power = best;
        *pair_weaker = std::min(at(best_low), at(best_high));
        return true;
    }

    static constexpr uint8_t kLineUnknown = 0, kLineYes = 1, kLineNo = 2;

    int  size, mask;
    Real rate, shift_hz, bin_hz = 0;
    bool following;          // false: hold the first lock (regression tests only)
    FftPlan plan;
    std::vector<Real> re, im, spectrum, window;
    std::vector<uint8_t> line_state;    // line(): per bin, for the current frame
    bool line_state_current = false;
    int  lost_after = 2, line_inner = 2, line_outer = 4;
    Real line_span = 0;                 // bins in a line's two neighbourhoods
    // Pair search bounds, in bins.
    int  tolerance = 1, shift_round = 0, first_low = 0, last_low = 0;
    int  count = 0, frames = 0;
    bool locked = false;
    Real low_hz = 0, high_hz = 0;
    int  missing = 0;
    Real peak_hz = 0, peak_power = 0;
};

// Sliding one-bit correlators at the two tones; the normalised power
// difference is the soft bit.
struct RttyReceiver::TonePair {
    TonePair(double r, int len, Real low, Real high) : rate(r), length(len) {
        for (int t = 0; t < 2; ++t) {
            ring_re[t].assign(static_cast<size_t>(len), 0);
            ring_im[t].assign(static_cast<size_t>(len), 0);
        }
        retune(low, high);
    }

    void retune(Real low, Real high) {
        low_hz = low; high_hz = high;
        const Real hz[2] = {low, high};
        for (int t = 0; t < 2; ++t) {
            step_re[t] = static_cast<Real>(std::cos(-2 * kPi * static_cast<double>(hz[t]) / rate));
            step_im[t] = static_cast<Real>(std::sin(-2 * kPi * static_cast<double>(hz[t]) / rate));
        }
    }

    bool ready() const { return count >= length; }

    void push(Real re, Real im) {
        const size_t at = static_cast<size_t>(index);
        for (int t = 0; t < 2; ++t) {
            const Real pr = phase_re[t], pi = phase_im[t];
            const Real r = re * pr - im * pi, q = re * pi + im * pr;
            sum_re[t] += r - ring_re[t][at];
            sum_im[t] += q - ring_im[t][at];
            ring_re[t][at] = r; ring_im[t][at] = q;
            phase_re[t] = pr * step_re[t] - pi * step_im[t];
            phase_im[t] = pr * step_im[t] + pi * step_re[t];
        }
        if (++index == length) index = 0;
        if (count < length) ++count;
        if (++since_normalize >= 1024) {
            since_normalize = 0;
            for (int t = 0; t < 2; ++t) {
                const Real magnitude =
                    std::sqrt(phase_re[t] * phase_re[t] + phase_im[t] * phase_im[t]);
                if (magnitude > 0) { phase_re[t] /= magnitude; phase_im[t] /= magnitude; }
            }
#if SONDE_EMBEDDED
            if ((++recompute & 63) == 0) {
                for (int t = 0; t < 2; ++t) {
                    float sr = 0, si = 0;
                    for (int k = 0; k < length; ++k) {
                        sr += ring_re[t][static_cast<size_t>(k)];
                        si += ring_im[t][static_cast<size_t>(k)];
                    }
                    sum_re[t] = sr; sum_im[t] = si;
                }
            }
#endif
        }
    }

    // Positive when the higher tone dominates; bounded to [-1, 1].
    Real soft() const {
        const Real low = sum_re[0] * sum_re[0] + sum_im[0] * sum_im[0];
        const Real high = sum_re[1] * sum_re[1] + sum_im[1] * sum_im[1];
        const Real total = low + high;
        return total > static_cast<Real>(1e-30) ? (high - low) / total : 0;
    }

    double rate;
    int    length;
    Real   low_hz = 0, high_hz = 0;
    Real   step_re[2] = {0, 0}, step_im[2] = {0, 0};
    Real   phase_re[2] = {1, 1}, phase_im[2] = {0, 0};
    Real   sum_re[2] = {0, 0}, sum_im[2] = {0, 0};
    std::vector<Real> ring_re[2], ring_im[2];
    int    index = 0, count = 0, since_normalize = 0;
#if SONDE_EMBEDDED
    uint32_t recompute = 0;
#endif
};

// ------------------------------------------------------------ UartFramer --
//
// The one-bit integrator crosses zero about half a bit after the true start
// edge, so each bit is fully integrated (k + 1/2) bit periods after that
// crossing. One noisy crossing is a poor clock and transmitters run slightly
// off nominal (the measured tracker sends ~297.6 Bd), so each character's
// offset and bit period are chosen to maximise the summed decision magnitude
// over its start, data and first stop bit before any bit is decided.

namespace {
// Noise usually delays the detected crossing of a lone start bit, so the
// search reaches further on the early side.
constexpr double kMinOffset = -0.5;
constexpr double kMaxOffset = 0.3;
constexpr int kOffsetSteps = 16;
// A crossing whose start bit still reads clearly mark half a bit later was
// noise in the idle.
constexpr double kStartReject = 0.5;
constexpr double kMaxRateError = 0.015;
constexpr int kRateSteps = 3;
#if SONDE_EMBEDDED
// A probe time below this (in samples from the crossing) converts to a
// 32-bit integer and back exactly.
constexpr float kFastProbeLimit = 4.0e6f;
// At most this many bits per character (start, data, first stop) for the
// inline probes; more takes the general routine.
constexpr int kMaxInlineBits = 12;
#endif
} // namespace

void RttyReceiver::UartFramer::configure(double samples_per_bit, int data_bits) {
    samples_per_bit_ = samples_per_bit;
    data_bits_ = data_bits;
    last_bit_ = data_bits + 1;
    span_ = (last_bit_ + 0.5 + kMaxOffset) * samples_per_bit * (1 + kMaxRateError);
    size_t n = 64;
    while (static_cast<double>(n) < span_ + samples_per_bit + 2) n *= 2;
    history_.assign(n, 0);
    mask_ = n - 1;      // n is a power of two
#if SONDE_EMBEDDED
    // What the decision search needs that depends on the rate alone, each
    // value by the expression the search would evaluate per probe: the bit
    // periods and the offsets it tries.
    static_assert(kPeriods == 2 * kRateSteps + 1 && kOffsets == kOffsetSteps + 1,
                  "the framer's tables hold one entry per step");
    spb_f_ = static_cast<float>(samples_per_bit_);
    half_bit_f_ = 0.5f * spb_f_;
    span_f_ = static_cast<float>(span_);
    tables_bounded_ = n <= (static_cast<size_t>(1) << 24) && last_bit_ < kMaxInlineBits;
    for (int rate_step = -kRateSteps; rate_step <= kRateSteps; ++rate_step) {
        const float period =
            spb_f_ * (1.0f + static_cast<float>(kMaxRateError) * rate_step / kRateSteps);
        periods_[rate_step + kRateSteps] = period;
        if (!(std::fabs((last_bit_ + 0.5f) * period) < kFastProbeLimit)) tables_bounded_ = false;
    }
    for (int offset_step = 0; offset_step <= kOffsetSteps; ++offset_step) {
        offsets_[offset_step] = (static_cast<float>(kMinOffset) +
                                 static_cast<float>(kMaxOffset - kMinOffset) * offset_step /
                                     kOffsetSteps) * spb_f_;
        if (!(std::fabs(offsets_[offset_step]) < kFastProbeLimit)) tables_bounded_ = false;
    }
#endif
    reset();
}

void RttyReceiver::UartFramer::reset() {
    position_ = 0;
    previous_ = 0;
    crossing_active_ = false;
    crossing_ = -1.0;
    start_checked_ = false;
}

// Linearly interpolated soft decision at a past fractional sample time,
// clamped to the retained samples.
Real RttyReceiver::UartFramer::at(double time) const {
    // A crossing that follows an infinite soft bit has no time (push()). The
    // Kotlin's floor(time).toLong() is 0 then and its fraction is NaN, so its
    // probe is NaN whatever the samples hold; here the NaN is not converted.
    if (std::isnan(time)) return std::numeric_limits<Real>::quiet_NaN();
    const int64_t size = static_cast<int64_t>(history_.size());
    // A crossing just after a reset can probe before the first sample.
    const int64_t lowest = std::max<int64_t>(0, position_ - size + 1);
    int64_t base = static_cast<int64_t>(std::floor(time));
    if (base < lowest) base = lowest;
    if (base > position_ - 1) base = position_ - 1;
    const int64_t next = std::min(base + 1, position_ - 1);
    double fraction = time - static_cast<double>(base);
    fraction = fraction < 0.0 ? 0.0 : (fraction > 1.0 ? 1.0 : fraction);
    const Real a = history_[static_cast<size_t>(base) & mask_];
    const Real b = history_[static_cast<size_t>(next) & mask_];
    return static_cast<Real>(a + (b - a) * static_cast<Real>(fraction));
}

#if SONDE_EMBEDDED
// The same interpolation with the time measured from the crossing sample, so
// single precision keeps its resolution however long the stream has run.
Real RttyReceiver::UartFramer::atRel(float rel) const {
    if (std::isnan(rel)) return rel;    // as at(): no time, no value
    const int64_t size = static_cast<int64_t>(history_.size());
    const int64_t lowest = std::max<int64_t>(0, position_ - size + 1);
    const float fl = std::floor(rel);
    int64_t base = cross_n_ + static_cast<int64_t>(fl);
    float fraction = rel - fl;
    if (base < lowest) { base = lowest; fraction = 0.0f; }
    if (base > position_ - 1) { base = position_ - 1; fraction = 1.0f; }
    const int64_t next = std::min(base + 1, position_ - 1);
    const float a = history_[static_cast<size_t>(base) & mask_];
    const float b = history_[static_cast<size_t>(next) & mask_];
    return a + (b - a) * fraction;
}

namespace {
// atRel() for the decision search, which probes 1190 times per character:
// the same values by the same float operations, without a library floor, a
// 64-bit conversion or 64-bit clamps per probe. `lowest` and `newest` are the
// retained samples' bounds relative to the crossing sample, `origin` that
// sample's index (its low bits are all the ring mask keeps). Valid while
// |rel| < kFastProbeLimit, which the caller establishes once per decision.
inline float probe(const float* history, uint32_t mask, uint32_t origin, int32_t lowest,
                   int32_t newest, float rel) {
    int32_t base = static_cast<int32_t>(rel);       // towards zero
    float fl = static_cast<float>(base);
    if (fl > rel) { --base; fl = static_cast<float>(base); }   // floor
    float fraction = rel - fl;
    if (base < lowest) { base = lowest; fraction = 0.0f; }
    if (base > newest) { base = newest; fraction = 1.0f; }
    const int32_t next = base + 1 < newest ? base + 1 : newest;
    const float a = history[(origin + static_cast<uint32_t>(base)) & mask];
    const float b = history[(origin + static_cast<uint32_t>(next)) & mask];
    return a + (b - a) * fraction;
}
} // namespace
#endif

bool RttyReceiver::UartFramer::push(Real soft, int* character) {
    const int64_t n = position_++;
    history_[static_cast<size_t>(n) & mask_] = soft;
    if (!crossing_active_) {
        if (previous_ > 0 && soft <= 0) {
            crossing_active_ = true;
            start_checked_ = false;
#if SONDE_EMBEDDED
            cross_n_ = n - 1;
            cross_f_ = previous_ / (previous_ - soft);
            if (std::isnan(cross_f_)) {
                // The soft bit before the crossing was infinite (inf / inf;
                // the receiver's own soft bits never are, a caller's may
                // be). The crossing has no time, and what follows is what
                // the Kotlin's comparisons with a NaN time come to: no start
                // check, and the decision at the next sample, where every
                // probe is NaN (atRel) and the character is therefore 0.
                start_checked_ = true;
                check_at_ = decide_at_ = cross_n_;
            } else {
                // In 0..1, so these fit.
                check_at_ = cross_n_ + static_cast<int64_t>(std::ceil(cross_f_ + half_bit_f_));
                decide_at_ = cross_n_ + static_cast<int64_t>(std::ceil(cross_f_ + span_f_));
            }
#else
            // NaN after an infinite soft bit: the comparisons below are then
            // false, as the Kotlin's are, and at() answers NaN.
            crossing_ = static_cast<double>(n - 1) + previous_ / (previous_ - soft);
#endif
        }
        previous_ = soft;
        return false;
    }
#if SONDE_EMBEDDED
    // Reject a noise crossing in the idle mark without waiting a whole
    // character. A real start found late can already read near zero here, so
    // only a clear mark rejects.
    if (!start_checked_ && n >= check_at_) {
        if (soft > static_cast<float>(kStartReject)) { abandon(soft); return false; }
        start_checked_ = true;
    }
    if (n < decide_at_) return false;
    // The decision: of 7 bit periods and 17 offsets, the timing with the
    // largest summed decision magnitude over the character's bits. A probe
    // is at cross_f_ + offset + (k + 0.5f) * period, in that order.
    const int bits = last_bit_ + 1;
    const float* const history = history_.data();
    const uint32_t mask = static_cast<uint32_t>(mask_);
    const uint32_t origin = static_cast<uint32_t>(cross_n_);
    // The retained samples relative to the crossing sample. A crossing just
    // after a reset can probe before the first sample.
    const int64_t newest64 = position_ - 1 - cross_n_;
    const int64_t lowest64 =
        std::max<int64_t>(0, position_ - static_cast<int64_t>(history_.size()) + 1) - cross_n_;
    // The inline probes need every probe time to convert exactly: a crossing
    // inside its sample (always, for finite soft bits) and bounds that fit.
    // Anything else (non-finite input) takes the general routine, as before.
    const bool fast = inline_probes_ && tables_bounded_ && cross_f_ >= 0.0f && cross_f_ <= 1.0f &&
                      newest64 >= 0 && newest64 < (1 << 24) && lowest64 > -(1 << 24) &&
                      lowest64 <= newest64;
    const int32_t newest = static_cast<int32_t>(fast ? newest64 : 0);
    const int32_t lowest = static_cast<int32_t>(fast ? lowest64 : 0);
    float bit_centre[kMaxInlineBits];       // k + 0.5f
    for (int k = 0; k < bits && k < kMaxInlineBits; ++k) bit_centre[k] = k + 0.5f;
    float best_score = -1.0f, best_offset = 0.0f, best_period = spb_f_;
    for (int rate = 0; rate < kPeriods; ++rate) {
        const float period = periods_[rate];
        for (int offset_step = 0; offset_step < kOffsets; ++offset_step) {
            const float offset = offsets_[offset_step];
            const float start = cross_f_ + offset;
            float score = 0.0f;
            if (fast) {
                for (int k = 0; k < bits; ++k) {
                    score += std::fabs(probe(history, mask, origin, lowest, newest,
                                             start + bit_centre[k] * period));
                }
            } else {
                for (int k = 0; k < bits; ++k) {
                    score += std::fabs(atRel(start + (k + 0.5f) * period));
                }
            }
            if (score > best_score) { best_score = score; best_offset = offset; best_period = period; }
        }
    }
    auto bit = [&](int k) { return atRel(cross_f_ + best_offset + (k + 0.5f) * best_period); };
#else
    if (!start_checked_ && static_cast<double>(n) >= crossing_ + 0.5 * samples_per_bit_) {
        if (soft > kStartReject) { abandon(soft); return false; }
        start_checked_ = true;
    }
    if (static_cast<double>(n) < crossing_ + span_) return false;
    double best_score = -1.0, best_offset = 0.0, best_period = samples_per_bit_;
    for (int rate_step = -kRateSteps; rate_step <= kRateSteps; ++rate_step) {
        const double period = samples_per_bit_ * (1 + kMaxRateError * rate_step / kRateSteps);
        for (int offset_step = 0; offset_step <= kOffsetSteps; ++offset_step) {
            const double offset =
                (kMinOffset + (kMaxOffset - kMinOffset) * offset_step / kOffsetSteps) *
                samples_per_bit_;
            double score = 0.0;
            for (int k = 0; k <= last_bit_; ++k) {
                score += std::fabs(at(crossing_ + offset + (k + 0.5) * period));
            }
            if (score > best_score) { best_score = score; best_offset = offset; best_period = period; }
        }
    }
    auto bit = [&](int k) { return at(crossing_ + best_offset + (k + 0.5) * best_period); };
#endif
    bool have = false;
    if (bit(0) > 0) {
        // Not a start bit at the best timing: no character.
    } else if (bit(last_bit_) <= 0) {
        *character = kFramingError;
        have = true;
    } else {
        int value = 0;
        for (int k = 1; k <= data_bits_; ++k) {
            if (bit(k) > 0) value |= 1 << (k - 1);
        }
        *character = value;
        have = true;
    }
    abandon(soft);
    return have;
}

// ---------------------------------------------------------- RttyReceiver --

RttyReceiver::RttyReceiver() = default;
RttyReceiver::~RttyReceiver() = default;

void RttyReceiver::reset() {
    in_rate_ = 0.0;
    core_rate_ = 0.0;
    locator_.reset();
    tones_.reset();
    acc_re_ = acc_im_ = 0.0f;
    acc_n_ = 0;
    history_next_ = history_count_ = 0;
    sample_index_ = 0;
    have_last_ = false;
    resetFraming();
}

void RttyReceiver::configure(double rate) {
    reset();
    in_rate_ = rate;
    decimation_ = static_cast<int>(std::max(1LL, roundHalfUp(rate / kTargetRateHz)));
    core_rate_ = rate / decimation_;
    samples_per_bit_ = core_rate_ / sonde_amateur::kOpenStratoKitBaud;
    locator_ = std::make_unique<Locator>(core_rate_, sonde_amateur::kOpenStratoKitShiftHz,
                                         lock_following_);
    scale_.configure(decimation_);
    for (UartFramer& f : framers_) f.configure(samples_per_bit_, sonde_amateur::kOpenStratoKitDataBits);
    // The locator takes its frames from this ring, so it is never shorter
    // than a frame (a second is at least six frames at every rate).
    const size_t history = std::max(
        static_cast<size_t>(std::max(1LL, roundHalfUp(core_rate_ * kHistorySeconds))),
        static_cast<size_t>(locator_->size));
    history_re_.assign(history, 0);
    history_im_.assign(history, 0);
}

bool RttyReceiver::tones(double* low_hz, double* high_hz) const {
    if (!tones_) return false;
    if (low_hz) *low_hz = static_cast<double>(tones_->low_hz);
    if (high_hz) *high_hz = static_cast<double>(tones_->high_hz);
    return true;
}

void RttyReceiver::resetFraming() {
    for (UartFramer& f : framers_) f.reset();
    for (Assembler& a : assemblers_) a.reset();
}

void RttyReceiver::push(const std::complex<float>* iq, size_t count, double rate, Sink& sink) {
    if (iq == nullptr || count == 0 || !usableRate(rate)) return;
    if (rate != in_rate_) configure(rate);
    sink_ = &sink;
    // The centred boxcar the Kotlin channel uses, in single precision. The
    // sums live in locals for the length of the block (consume() does not
    // touch them), and a group's mean is taken as scale_ says.
    //
    // While no tone pair is locked, which is the lane's normal state, a
    // sample only goes into the history ring and the locator counts it.
    // Those samples are handled here (`quiet` counts how many more may be:
    // up to the one that completes the locator's frame) and everything else
    // goes through consume(): a locked receiver, the sample that completes a
    // frame, a sample that is not finite. What consume() would have done
    // with a quiet sample is exactly this.
    const int decimation = decimation_;
    Locator& locator = *locator_;
    Real* const history_re = history_re_.data();
    Real* const history_im = history_im_.data();
    const size_t capacity = history_re_.size();
    float acc_re = acc_re_, acc_im = acc_im_;
    int acc_n = acc_n_;
    size_t next = history_next_;
    int quiet = tones_ ? 0 : locator.size - 1 - locator.count;
    int taken = 0;
    auto settle = [&]() {
        history_next_ = next;
        history_count_ = std::min(capacity, history_count_ + static_cast<size_t>(taken));
        locator.count += taken;
        sample_index_ += taken;
        taken = 0;
    };
    for (size_t i = 0; i < count; ++i) {
        acc_re += iq[i].real();
        acc_im += iq[i].imag();
        if (++acc_n < decimation) continue;
        const float re = scale_.mean(acc_re), im = scale_.mean(acc_im);
        acc_re = 0.0f; acc_im = 0.0f; acc_n = 0;
        if (taken < quiet && finite(re) && finite(im)) {
            history_re[next] = static_cast<Real>(re);
            history_im[next] = static_cast<Real>(im);
            if (++next == capacity) next = 0;
            ++taken;
            continue;
        }
        settle();
        consume(static_cast<Real>(re), static_cast<Real>(im));
        next = history_next_;
        quiet = tones_ ? 0 : locator.size - 1 - locator.count;
    }
    settle();
    acc_re_ = acc_re; acc_im_ = acc_im; acc_n_ = acc_n;
    sink_ = nullptr;
}

void RttyReceiver::consume(Real re, Real im) {
    ++sample_index_;
    if (!finite(re) || !finite(im)) {
        locator_->reset();
        tones_.reset();
        resetFraming();
        history_count_ = 0;
        return;
    }
    const size_t history = history_re_.size();
    history_re_[history_next_] = re;
    history_im_[history_next_] = im;
    if (++history_next_ == history) history_next_ = 0;
    if (history_count_ < history) ++history_count_;
    // A locator frame is complete: its verdict on the lock, before this
    // sample goes to the correlators (true: the history was replayed, this
    // sample included).
    if (locator_->add() && frameComplete()) return;
    if (tones_) demodulate(re, im);
}

bool RttyReceiver::frameComplete() {
    switch (locator_->frame(history_re_.data(), history_im_.data(), history_next_,
                            history_re_.size())) {
        case Locator::Update::None:
            break;
        case Locator::Update::Lost:
            tones_.reset();
            resetFraming();
            break;
        case Locator::Update::Locked:
            if (!tones_) {
                startDemodulation();
                return true;
            }
            tones_->retune(locator_->low_hz, locator_->high_hz);
            break;
        case Locator::Update::Moved:
            // Another pair: what the framers hold was demodulated on tones
            // that were not this signal's.
            startDemodulation();
            return true;
    }
    return false;
}

// New correlators on the locator's pair, and the recent samples again
// through them: the lock lands a few characters into keying. The history
// already holds the current sample.
void RttyReceiver::startDemodulation() {
    const int length = static_cast<int>(std::max(4LL, roundHalfUp(samples_per_bit_)));
    tones_ = std::make_unique<TonePair>(core_rate_, length, locator_->low_hz, locator_->high_hz);
    ++acquisitions_;
    resetFraming();
    const size_t history = history_re_.size();
    size_t at = (history_next_ + history - history_count_) % history;
    for (size_t k = 0; k < history_count_; ++k) {
        demodulate(history_re_[at], history_im_[at]);
        if (++at == history) at = 0;
    }
}

void RttyReceiver::demodulate(Real re, Real im) {
    tones_->push(re, im);
    if (!tones_->ready()) return;
    const Real soft = tones_->soft();
    // Both tone polarities are framed, so a spectrally inverted host decodes.
    int value = 0;
    if (framers_[0].push(soft, &value)) character(0, value);
    if (framers_[1].push(-soft, &value)) character(1, value);
}

// Collects `$`-led sentences. A body never contains `$`, so a new `$` run
// closes whatever preceded it; CR / LF, a framing error or a non-printable
// character also closes or discards the buffer.
void RttyReceiver::character(int polarity, int value) {
    Assembler& a = assemblers_[polarity];
    if (value == '\n' || value == '\r') {
        flush(a);
    } else if (value == '$') {
        if (a.len > 0 && a.buf[a.len - 1] != '$') flush(a);
        if (a.len >= sonde_amateur::kUkhasMaxLength) a.len = 0;
        a.buf[a.len++] = '$';
    } else if (value == kFramingError || value < 0x20 || value > 0x7E) {
        a.len = 0;
    } else if (a.len == 0) {
        // Nothing before the first '$'.
    } else {
        a.buf[a.len++] = static_cast<char>(value);
        if (a.len > sonde_amateur::kUkhasMaxLength) a.len = 0;
    }
}

void RttyReceiver::flush(Assembler& a) {
    const size_t len = a.len;
    a.len = 0;
    if (len >= 2 && a.buf[0] == '$' && a.buf[1] == '$') candidate(a.buf, len);
}

void RttyReceiver::candidate(const char* text, size_t len) {
    sonde_amateur::OpenStratoKit decoded;
    if (!sonde_amateur::openStratoKitParse(text, len, &decoded)) {
        ++rejected_;
        return;
    }
    // Both polarity framers can only agree on an identical sentence.
    const bool same = have_last_ && last_sentence_.size() == decoded.sentence_len &&
                      std::memcmp(last_sentence_.data(), text, decoded.sentence_len) == 0;
    if (same && static_cast<double>(sample_index_ - last_sample_) < core_rate_ * 2) return;
    have_last_ = true;
    last_sentence_.assign(text, decoded.sentence_len);
    last_sample_ = sample_index_;
    ++sentences_ok_;
    if (sink_) sink_->onRttySentence(decoded, text, decoded.sentence_len);
}

namespace detail {
void transformForTest(Real* re, Real* im, int size) {
    FftPlan plan;
    plan.configure(size);
    bitReverse(re, im, size);
    butterflies(plan, re, im);
}
} // namespace detail

} // namespace amateur
} // namespace sonde
