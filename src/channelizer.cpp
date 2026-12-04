// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "channelizer.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(SONDE_MACOS_FIR_SIMD_RELEASE) && defined(__APPLE__) && defined(__aarch64__) && \
    defined(__apple_build_version__) && __apple_build_version__ == 21000101 && defined(__OPTIMIZE__)
#include <TargetConditionals.h>
#if TARGET_OS_OSX && !defined(__OPTIMIZE_SIZE__)
#include <arm_neon.h>
#define SONDE_APPLE_FIR_SIMD 1
#endif
#endif

namespace sonde {

namespace {

// pi as a double (the value of the non-standard M_PI, which strict ISO C++
// does not provide). The reference profile's filter design uses it.
[[maybe_unused]] constexpr double kPi = 3.14159265358979323846;

#if defined(SONDE_APPLE_FIR_SIMD)
// The current Apple Clang Release scalar loop rounds multiplication and addition
// separately for its four-tap bulk, then fuses the final N % 4 taps. Parallelize
// independent output windows, keeping that exact ascending arithmetic sequence.
// Local contraction control only; explicit vfmaq retains the reference tail.
void firFourWindows(const float* taps, size_t count, const Complex* first,
                    size_t stride, std::vector<Complex>& out) {
#pragma clang fp contract(off)
    const float* w0 = reinterpret_cast<const float*>(first);
    const float* w1 = reinterpret_cast<const float*>(first + stride);
    const float* w2 = reinterpret_cast<const float*>(first + 2 * stride);
    const float* w3 = reinterpret_cast<const float*>(first + 3 * stride);
    float32x4_t a01 = vdupq_n_f32(0.0f), a23 = vdupq_n_f32(0.0f);
    const size_t bulk = count & ~size_t{3};
    for (size_t k = 0; k < bulk; ++k) {
        const float32x4_t t = vdupq_n_f32(taps[k]);
        const float32x4_t x01 = vcombine_f32(vld1_f32(w0 + 2 * k), vld1_f32(w1 + 2 * k));
        const float32x4_t x23 = vcombine_f32(vld1_f32(w2 + 2 * k), vld1_f32(w3 + 2 * k));
        a01 = vaddq_f32(a01, vmulq_f32(t, x01));
        a23 = vaddq_f32(a23, vmulq_f32(t, x23));
    }
    for (size_t k = bulk; k < count; ++k) {
        const float32x4_t t = vdupq_n_f32(taps[k]);
        const float32x4_t x01 = vcombine_f32(vld1_f32(w0 + 2 * k), vld1_f32(w1 + 2 * k));
        const float32x4_t x23 = vcombine_f32(vld1_f32(w2 + 2 * k), vld1_f32(w3 + 2 * k));
        a01 = vfmaq_f32(a01, t, x01);
        a23 = vfmaq_f32(a23, t, x23);
    }
    out.emplace_back(vgetq_lane_f32(a01, 0), vgetq_lane_f32(a01, 1));
    out.emplace_back(vgetq_lane_f32(a01, 2), vgetq_lane_f32(a01, 3));
    out.emplace_back(vgetq_lane_f32(a23, 0), vgetq_lane_f32(a23, 1));
    out.emplace_back(vgetq_lane_f32(a23, 2), vgetq_lane_f32(a23, 3));
}
#endif

// Nominal channel rate the decimator aims for. MultiDemod derives its
// per-type samples-per-bit from whatever rate it is handed, so the actual
// output rate only needs to be near this, not exact.
constexpr double kChannelRateHz = 96000.0;

// The channel half-bandwidth (passband edge) is now a runtime parameter of
// configure(); its default lives in Channelizer::kDefaultCutoffHz (24 kHz).

#if !SONDE_EMBEDDED
// Renormalize the recursive NCO phasor every this many samples. The per-step
// magnitude error of a double-precision complex multiply is ~1e-16, so the
// drift over an interval is far below float resolution.
constexpr int kRenormInterval = 1024;

// Empirical main-lobe factor for a Blackman window: the transition band of a
// windowed-sinc of N taps spans ~5.5/N of the sample rate, for ~74 dB of
// stopband rejection.
constexpr double kBlackmanTransitionFactor = 5.5;

// Blackman window, n in [0, N-1].
double blackman(size_t n, size_t N) {
    if (N <= 1) return 1.0;
    const double x = static_cast<double>(n) / static_cast<double>(N - 1);
    return 0.42 - 0.5 * std::cos(2.0 * kPi * x) +
           0.08 * std::cos(4.0 * kPi * x);
}

// Windowed-sinc low-pass: cutoff fc (Hz) at sample rate fs, `ntaps` odd,
// unity DC gain.
std::vector<float> makeLowpassTaps(double fs, double fc, size_t ntaps) {
    if ((ntaps % 2) == 0) ++ntaps;
    std::vector<float> taps(ntaps);
    const double mid = static_cast<double>(ntaps - 1) / 2.0;
    const double w = 2.0 * fc / fs;
    double sum = 0.0;
    for (size_t n = 0; n < ntaps; ++n) {
        const double t = static_cast<double>(n) - mid;
        const double sinc =
            (t == 0.0) ? w : std::sin(kPi * w * t) / (kPi * t);
        const double h = sinc * blackman(n, ntaps);
        taps[n] = static_cast<float>(h);
        sum += h;
    }
    const float g = static_cast<float>(1.0 / sum);
    for (float& t : taps) t *= g;
    return taps;
}

// Triangular taps of length 2*D-1: the impulse response of two cascaded
// length-D moving averages, normalized to unity DC gain. As a decimate-by-D
// pre-filter it has second-order nulls at the multiples of the decimated
// rate (exactly where aliases fold onto DC) and squared-sinc rejection
// elsewhere.
std::vector<float> makeTriangularTaps(size_t D) {
    std::vector<float> taps(2 * D - 1);
    const double norm = 1.0 / (static_cast<double>(D) * static_cast<double>(D));
    for (size_t k = 0; k < taps.size(); ++k) {
        const double w = static_cast<double>(D) -
                         std::abs(static_cast<double>(k) -
                                  static_cast<double>(D - 1));
        taps[k] = static_cast<float>(w * norm);
    }
    return taps;
}

// Split the total decimation D into D1 (cheap triangular stage) * D2 (sharp
// windowed-sinc stage). The sharp stage wants a small factor so its input
// rate -- and with it the tap count for a fixed transition width -- stays
// low; a factor >= 4 leaves the triangular stage enough oversampling margin
// that everything folding into the channel lands >= ~45 dB down. Returns D
// itself (single sharp stage) when no divisor in [4, 16] exists: small D is
// cheap anyway, and a prime D (e.g. 31 at 3 MSPS) falls back to one longer
// polyphase-cost FIR.
size_t chooseSharpFactor(size_t D) {
    for (size_t d = 4; d <= 16 && d <= D; ++d) {
        if (D % d == 0) return d;
    }
    return D;
}
#endif // !SONDE_EMBEDDED

} // namespace

// ---------------------------------------------------------------------------
// FirDecimator
// ---------------------------------------------------------------------------

void FirDecimator::init(std::vector<float> taps, size_t decimation) {
    // Store reversed so the dot product walks oldest -> newest with the
    // convolution index already applied.
    std::reverse(taps.begin(), taps.end());
    // Scalar operations preserve nonfinite-coefficient NaN payload selection.
    // Production filter coefficients are finite; check once, outside the hot path.
    finite_taps_ = std::all_of(taps.begin(), taps.end(), [](float tap) { return std::isfinite(tap); });
    taps_ = std::move(taps);
    decim_ = std::max<size_t>(1, decimation);
    reset();
}

void FirDecimator::reset() {
    hist_.assign(2 * taps_.size(), Complex(0.0f, 0.0f));
    pos_ = 0;
    countdown_ = decim_;
}

void FirDecimator::process(const Complex* in, size_t n,
                           std::vector<Complex>& out) {
    const size_t N = taps_.size();
    if (N == 0 || n == 0) return;
    if (n >= N) {
        // Most kept windows lie entirely inside this input block. Read them
        // directly instead of mirror-writing every discarded input sample.
        // Only the first N-1 inputs can need history from the preceding call.
        const size_t first = countdown_ - 1;
        const size_t outputs = countdown_ > n ? 0 : 1 + (n - countdown_) / decim_;
        if (outputs != 0 && first < N - 1) {
            boundary_.resize(2 * (N - 1));
            std::copy_n(hist_.data() + pos_ + 1, N - 1, boundary_.data());
            std::copy_n(in, N - 1, boundary_.data() + N - 1);
        }
        for (size_t j = 0; j < outputs; ++j) {
            const size_t at = first + j * decim_;
#if defined(SONDE_APPLE_FIR_SIMD)
            if (finite_taps_ && at >= N - 1 && outputs - j >= 4) {
                firFourWindows(taps_.data(), N, in + at - (N - 1), decim_, out);
                j += 3;
                continue;
            }
#endif
            const Complex* w = at < N - 1 ? boundary_.data() + at : in + at - (N - 1);
            float re = 0.0f, im = 0.0f;
            for (size_t k = 0; k < N; ++k) {
                re += taps_[k] * w[k].real();
                im += taps_[k] * w[k].imag();
            }
            out.emplace_back(re, im);
        }
        countdown_ = outputs == 0 ? countdown_ - n : decim_ - (n - countdown_) % decim_;
        // Normalize the ring to pos_ == 0, retaining exactly the same latest
        // N samples. Short subsequent calls continue through the existing
        // ring path, so tiny blocks never require moving the full history.
        std::copy_n(in + n - N, N, hist_.data());
        std::copy_n(hist_.data(), N, hist_.data() + N);
        pos_ = 0;
        return;
    }
    for (size_t i = 0; i < n; ++i) {
        // Mirror-write: hist_[pos_ .. pos_+N-1] is always the last N samples
        // in oldest-to-newest order, contiguous in memory.
        hist_[pos_] = in[i];
        hist_[pos_ + N] = in[i];
        if (++pos_ == N) pos_ = 0;
        if (--countdown_ != 0) continue;
        countdown_ = decim_;
        const Complex* w = hist_.data() + pos_;
        float re = 0.0f, im = 0.0f;
        for (size_t k = 0; k < N; ++k) {
            re += taps_[k] * w[k].real();
            im += taps_[k] * w[k].imag();
        }
        out.emplace_back(re, im);
    }
}

// ---------------------------------------------------------------------------
// Channelizer
// ---------------------------------------------------------------------------

size_t Channelizer::decimationFor(double inputRateHz) {
    if (!(inputRateHz > 0.0)) return 1;
    const long ideal = std::lround(inputRateHz / kChannelRateHz);
    if (ideal < 1) return 1u;
    // Prefer a factor that SPLITS into a cheap triangular pre-decimator + a
    // short sharp stage. A prime (or awkward) factor has no divisor in
    // chooseSharpFactor's [4,16] window, so the whole decimation collapses onto
    // one long windowed-sinc evaluated every D inputs — measured at 3 MSPS
    // (D = 31, prime) that costs 1.6x what 6 MSPS (D = 62) costs, for HALF the
    // data. MultiDemod derives samples-per-bit from whatever rate it is handed,
    // so nudging D by a step or two (and the output rate with it) is free; only
    // the split matters. Search outward from the ideal and take the nearest
    // splittable factor, staying within ~15% of the target channel rate.
    // "Splittable" means a sharp factor f in [4,16] divides D AND leaves a
    // pre-decimation factor D/f >= 2 — that is exactly when have_stage1_ is
    // true. (f == D would give d1 == 1, i.e. still one stage, so it does not
    // count.) Small D (< 8) can never split; those rates keep their ideal
    // factor and are cheap anyway because the FIR runs at a low rate.
    const auto splittable = [](long d) {
        for (long f = 4; f <= 16 && f < d; ++f)
            if (d % f == 0 && d / f >= 2) return true;
        return false;
    };
    if (splittable(ideal)) return static_cast<size_t>(ideal);
    const long span = std::max(1L, ideal / 6);   // stay within ~15% of 96 kHz
    for (long off = 1; off <= span; ++off) {
        if (ideal - off >= 1 && splittable(ideal - off))
            return static_cast<size_t>(ideal - off);
        if (splittable(ideal + off)) return static_cast<size_t>(ideal + off);
    }
    return static_cast<size_t>(ideal);   // nothing splittable nearby: as before
}

void Channelizer::setDemodRateHint(double hz) {
    if (!(hz >= 0.0)) hz = 0.0;
    if (hz == demod_rate_hint_) return;
    demod_rate_hint_ = hz;
    hint_changed_ = true;
}

#if !SONDE_EMBEDDED

void Channelizer::configure(double inputRateHz, double offsetHz, double cutoffHz) {
    const bool rate_changed = !configured_ || inputRateHz != input_rate_;
    const bool cutoff_changed = !configured_ || cutoffHz != cutoff_hz_;
    const bool offset_changed = !configured_ || offsetHz != offset_hz_;
    if (!rate_changed && !cutoff_changed && !offset_changed) return;

    if (rate_changed || cutoff_changed) {
        input_rate_ = inputRateHz;
        cutoff_hz_ = cutoffHz;
        decim_ = decimationFor(inputRateHz);
        output_rate_ = inputRateHz / static_cast<double>(decim_);
        bypass_ = (decim_ == 1);
        if (!bypass_) {
            const size_t d2 = chooseSharpFactor(decim_);
            const size_t d1 = decim_ / d2;
            have_stage1_ = d1 > 1;
            if (have_stage1_) stage1_.init(makeTriangularTaps(d1), d1);
            // Sharp stage: flat passband to +/- cutoffHz, stopband ONE OCTAVE
            // above (2*passband) so a NARROW channel genuinely rejects the
            // out-of-channel noise instead of rolling off gently to the
            // decimated Nyquist. Clamped so the stopband never exceeds the
            // decimated Nyquist (anti-alias). For the wide default cutoff
            // (24 kHz, +/-24 kHz channel) 2*pass == Nyquist, so this reduces
            // to the original transition and leaves that path bit-identical.
            const double fs2 = inputRateHz / static_cast<double>(d1);
            const double nyq = output_rate_ / 2.0;
            const double pass_hz = std::min(cutoffHz, 0.9 * nyq);
            const double stop_hz = std::min(2.0 * pass_hz, nyq);
            const double transition = stop_hz - pass_hz;
            size_t ntaps = static_cast<size_t>(
                std::ceil(kBlackmanTransitionFactor * fs2 / transition));
            if (ntaps > 2047) ntaps = 2047;  // bound worst-case cost
            stage2_.init(
                makeLowpassTaps(fs2, (pass_hz + stop_hz) / 2.0, ntaps), d2);
        }
    }
    // The NCO increment depends on both the offset and the input rate.
    offset_hz_ = offsetHz;
    mixing_ = offsetHz != 0.0;
    // Multiply by e^{-j*2*pi*offset*t}: shift +offset down to DC.
    const double dphi = -2.0 * kPi * offset_hz_ / input_rate_;
    step_ = std::complex<double>(std::cos(dphi), std::sin(dphi));
    configured_ = true;
    reset();
}

void Channelizer::reset() {
    phasor_ = std::complex<double>(1.0, 0.0);
    renorm_countdown_ = kRenormInterval;
    if (!bypass_) {
        if (have_stage1_) stage1_.reset();
        stage2_.reset();
    }
}

void Channelizer::process(const Complex* in, size_t n,
                          std::vector<Complex>& out) {
    if (n == 0) return;
    if (bypass_ && !mixing_) {
        out.insert(out.end(), in, in + n);
        return;
    }

    const Complex* stream = in;
    if (mixing_) {
        mixed_.resize(n);
        for (size_t i = 0; i < n; ++i) {
            phasor_ *= step_;
            if (--renorm_countdown_ == 0) {
                renorm_countdown_ = kRenormInterval;
                phasor_ /= std::abs(phasor_);
            }
            mixed_[i] = in[i] * Complex(static_cast<float>(phasor_.real()),
                                        static_cast<float>(phasor_.imag()));
        }
        stream = mixed_.data();
    }

    if (bypass_) { // D == 1 with an NCO shift: no filtering needed
        out.insert(out.end(), stream, stream + n);
        return;
    }

    if (have_stage1_) {
        mid_.clear();
        stage1_.process(stream, n, mid_);
        stage2_.process(mid_.data(), mid_.size(), out);
    } else {
        stage2_.process(stream, n, out);
    }
}

#else // SONDE_EMBEDDED

// Embedded profile code below: no implicit contraction. Fused multiply-adds
// are written explicitly (std::fma) so host and device builds round
// identically. Everything above (FirDecimator, the
// reference helpers) keeps the default code generation.
#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

// ---------------------------------------------------------------------------
// Embedded profile.
// Design basis: standard CIC (Hogenauer), windowed-sinc and Kaiser half-band
// textbook designs; parameters from a design sweep.
// ---------------------------------------------------------------------------

namespace emb {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kRoundBias = 0x4B400000u;   // bits of 1.5 * 2^23
// Inverse-droop emphasis is followed up to pass + this fraction of the way
// to the design cutoff, then held (see blackmanLowpassCicComp). Swept 0 to 1
// on the 288/250 kS/s lock plans: 0.5 gives the flattest passband (0.11 dB)
// with no transition-band gain above the passband.
constexpr double kCompCapFraction = 0.5;

// Kernel polynomials on |r| <= pi/4 (Taylor series to r^17 / r^16: the
// truncation error is below 1e-16 there).
double sinKernel(double r) {
    const double r2 = r * r;
    double p = 1.0 / 355687428096000.0;          // 1/17!
    p = p * r2 - 1.0 / 1307674368000.0;          // 1/15!
    p = p * r2 + 1.0 / 6227020800.0;             // 1/13!
    p = p * r2 - 1.0 / 39916800.0;               // 1/11!
    p = p * r2 + 1.0 / 362880.0;                 // 1/9!
    p = p * r2 - 1.0 / 5040.0;                   // 1/7!
    p = p * r2 + 1.0 / 120.0;                    // 1/5!
    p = p * r2 - 1.0 / 6.0;                      // 1/3!
    return r + r * r2 * p;
}

double cosKernel(double r) {
    const double r2 = r * r;
    double p = 1.0 / 20922789888000.0;           // 1/16!
    p = p * r2 - 1.0 / 87178291200.0;            // 1/14!
    p = p * r2 + 1.0 / 479001600.0;              // 1/12!
    p = p * r2 - 1.0 / 3628800.0;                // 1/10!
    p = p * r2 + 1.0 / 40320.0;                  // 1/8!
    p = p * r2 - 1.0 / 720.0;                    // 1/6!
    p = p * r2 + 1.0 / 24.0;                     // 1/4!
    p = p * r2 - 0.5;                            // 1/2!
    return 1.0 + r2 * p;
}

// Modified Bessel function I0 by its power series (Kaiser window).
double besselI0(double x) {
    const double q = 0.25 * x * x;
    double term = 1.0, sum = 1.0;
    for (int k = 1; k < 64; ++k) {
        term *= q / (static_cast<double>(k) * static_cast<double>(k));
        sum += term;
        if (term < sum * 1e-17) break;
    }
    return sum;
}

double sqrtNewton(double v) {
    if (!(v > 0.0)) return 0.0;
    double x = v > 1.0 ? v : 1.0;
    for (int i = 0; i < 64; ++i) {
        const double nx = 0.5 * (x + v / x);
        if (nx == x) break;
        x = nx;
    }
    return x;
}

} // namespace

void detSinCos(double x, double& s, double& c) {
    // Cody-Waite reduction by pi/2 (two-part constant), then a quadrant swap.
    constexpr double kPio2Hi = 1.57079632673412561417e+00;
    constexpr double kPio2Lo = 6.07710050650619224932e-11;
    const double k = std::floor(x * (2.0 / kPi) + 0.5);
    const double r = (x - k * kPio2Hi) - k * kPio2Lo;
    const double sr = sinKernel(r), cr = cosKernel(r);
    const long q = static_cast<long>(k) & 3;
    switch (q < 0 ? q + 4 : q) {
        case 0: s = sr;  c = cr;  break;
        case 1: s = cr;  c = -sr; break;
        case 2: s = -sr; c = -cr; break;
        default: s = -cr; c = sr; break;
    }
}

void FloatNco::configure(double dphi, float g) {
    double s, c;
    detSinCos(dphi, s, c);
    step_re = static_cast<float>(c);
    step_im = static_cast<float>(s);
    gain = g;
    inv_gain2 = 1.0f / (g * g);
    reset();
}

void FloatNco::reset() {
    re = gain;
    im = 0.0f;
    since_renorm = 0;
}

void FloatNco::renormalize() {
    // One Newton step towards |phasor| == gain: x *= (3 - |x|^2/g^2) / 2.
    const float m2 = std::fma(re, re, im * im) * inv_gain2;
    const float k = std::fma(-0.5f, m2, 1.5f);
    re *= k;
    im *= k;
}

void CicDecimator::init(size_t decimation) {
    d_ = std::max<size_t>(1, std::min(decimation, kMaxDecimation));
    // Largest input scale keeping the CIC output (gain D^5) inside int32 for
    // a mixed component |x| <= 1.42 (CU8 input is |I|,|Q| <= 127.6/128, and
    // the NCO rotates by a unit phasor: <= 0.997 * sqrt(2)). Intermediate
    // integrator values wrap harmlessly (modular arithmetic); only the final
    // output must fit. Integer-valued, <= 2^20 (the round-to-nearest trick
    // needs |x * scale| < 2^22).
    double gain = 1.0;
    for (int i = 0; i < kOrder; ++i) gain *= static_cast<double>(d_);
    double scale = std::floor(2147483647.0 / (gain * 1.42));
    if (scale > 1048576.0) scale = 1048576.0;
    if (scale < 1.0) scale = 1.0;
    in_scale_ = static_cast<float>(scale);
    out_scale_ = static_cast<float>(1.0 / (scale * gain));
    uint32_t k = kRoundBias;
    for (int i = 0; i < kOrder; ++i) k *= static_cast<uint32_t>(d_);
    bias_out_ = k;
    reset();
}

void CicDecimator::reset() {
    phase_ = 0;
    for (int i = 0; i < kOrder; ++i) {
        int_i_[i] = int_q_[i] = 0;
        comb_i_[i] = comb_q_[i] = 0;
    }
}

namespace {

// Round-to-nearest float -> int for |v| < 2^22: v + 1.5 * 2^23 lands on the
// integer grid, and its IEEE bit pattern is kRoundBias + round(v).
constexpr float kRoundMagic = 12582912.0f;      // 1.5 * 2^23
inline uint32_t roundBits(float y) {            // y = v + kRoundMagic
    uint32_t b;
    std::memcpy(&b, &y, sizeof(b));
    return b;
}

// One comb section pass (order 5) on one rail; delays live in memory.
inline uint32_t combs(uint32_t x, uint32_t* d) {
    const uint32_t t0 = x - d[0];  d[0] = x;
    const uint32_t t1 = t0 - d[1]; d[1] = t0;
    const uint32_t t2 = t1 - d[2]; d[2] = t1;
    const uint32_t t3 = t2 - d[3]; d[3] = t2;
    const uint32_t t4 = t3 - d[4]; d[4] = t3;
    return t4;
}

} // namespace

size_t CicDecimator::run(const Complex* in, size_t n, FloatNco* nco, Complex* out) {
    const float* x = reinterpret_cast<const float*>(in);
    float* y = reinterpret_cast<float*>(out);
    // Hot state in locals (registers on RV32: 10 integrators + the phasor).
    uint32_t a0 = int_i_[0], a1 = int_i_[1], a2 = int_i_[2], a3 = int_i_[3], a4 = int_i_[4];
    uint32_t b0 = int_q_[0], b1 = int_q_[1], b2 = int_q_[2], b3 = int_q_[3], b4 = int_q_[4];
    const float oscale = out_scale_;
    size_t produced = 0;
    size_t k = 0;
    if (nco != nullptr) {
        float pr = nco->re, pi = nco->im;
        const float sr = nco->step_re, si = nco->step_im;
        uint32_t since = nco->since_renorm;
        while (k < n) {
            const size_t len = std::min(n - k, d_ - phase_);
            const float* p = x + 2 * k;
            for (size_t j = 0; j < len; ++j) {
                const float xr = p[2 * j], xi = p[2 * j + 1];
                // Mix and round in the same two fmas per rail: the magic
                // constant puts the result on the integer grid.
                const float mr = std::fma(xr, pr, std::fma(-xi, pi, kRoundMagic));
                const float mi = std::fma(xr, pi, std::fma(xi, pr, kRoundMagic));
                const float npr = std::fma(pr, sr, -(pi * si));
                const float npi = std::fma(pr, si, pi * sr);
                pr = npr;
                pi = npi;
                a0 += roundBits(mr);
                b0 += roundBits(mi);
                a1 += a0; a2 += a1; a3 += a2; a4 += a3;
                b1 += b0; b2 += b1; b3 += b2; b4 += b3;
            }
            k += len;
            phase_ += len;
            since += static_cast<uint32_t>(len);
            if (phase_ < d_) break;
            phase_ = 0;
            const uint32_t ci = combs(a4, comb_i_) - bias_out_;
            const uint32_t cq = combs(b4, comb_q_) - bias_out_;
            y[2 * produced] = static_cast<float>(static_cast<int32_t>(ci)) * oscale;
            y[2 * produced + 1] = static_cast<float>(static_cast<int32_t>(cq)) * oscale;
            ++produced;
            if (since >= FloatNco::kRenormSamples) {
                // Stream-position based (not block based): push framing
                // never changes the output.
                since = 0;
                nco->re = pr;
                nco->im = pi;
                nco->renormalize();
                pr = nco->re;
                pi = nco->im;
            }
        }
        nco->re = pr;
        nco->im = pi;
        nco->since_renorm = since;
    } else {
        const float s = in_scale_;
        while (k < n) {
            const size_t len = std::min(n - k, d_ - phase_);
            const float* p = x + 2 * k;
            for (size_t j = 0; j < len; ++j) {
                a0 += roundBits(std::fma(p[2 * j], s, kRoundMagic));
                b0 += roundBits(std::fma(p[2 * j + 1], s, kRoundMagic));
                a1 += a0; a2 += a1; a3 += a2; a4 += a3;
                b1 += b0; b2 += b1; b3 += b2; b4 += b3;
            }
            k += len;
            phase_ += len;
            if (phase_ < d_) break;
            phase_ = 0;
            const uint32_t ci = combs(a4, comb_i_) - bias_out_;
            const uint32_t cq = combs(b4, comb_q_) - bias_out_;
            y[2 * produced] = static_cast<float>(static_cast<int32_t>(ci)) * oscale;
            y[2 * produced + 1] = static_cast<float>(static_cast<int32_t>(cq)) * oscale;
            ++produced;
        }
    }
    int_i_[0] = a0; int_i_[1] = a1; int_i_[2] = a2; int_i_[3] = a3; int_i_[4] = a4;
    int_q_[0] = b0; int_q_[1] = b1; int_q_[2] = b2; int_q_[3] = b3; int_q_[4] = b4;
    return produced;
}

// ---------------------------------------------------------------------------
// Int16CicMixer. Provenance: authored for the ESP32-S3 tracker port from the
// identity in channelizer.h (a mixed FIR equals a rotated band-pass FIR) and
// CicDecimator above.
// ---------------------------------------------------------------------------

#if defined(SONDE_S3_SIMD)
extern "C" void sonde_s3_cicdot(const int16_t* x, const int16_t* coef, int32_t* out,
                                int nout, int step_bytes, int shift);
#endif

namespace {

#if !defined(SONDE_S3_SIMD)
// out[2m], out[2m+1] = (round + sum_{i<48} {A,B}[i] * x[i + m * step]) >> shift.
// The reference for s3_dsp.S: same sums, same rounding, no saturation ever
// reached (init() sizes the shift for a full-scale input). Compiled only
// where it is called, that is where the assembly routine is not.
void cicDotPortable(const int16_t* x, const int16_t* coef, int32_t* out,
                    size_t nout, size_t step, int shift) {
    const int64_t round = int64_t{1} << (shift - 1);
    const int16_t* a = coef;
    const int16_t* b = coef + 2 * Int16CicMixer::kWindowPairs;
    for (size_t m = 0; m < nout; ++m) {
        int64_t re = round, im = round;
        for (size_t i = 0; i < 2 * Int16CicMixer::kWindowPairs; ++i) {
            const int32_t v = x[i];
            re += v * static_cast<int32_t>(a[i]);
            im += v * static_cast<int32_t>(b[i]);
        }
        out[2 * m] = static_cast<int32_t>(re >> shift);
        out[2 * m + 1] = static_cast<int32_t>(im >> shift);
        x += step;
    }
}
#endif // !SONDE_S3_SIMD

} // namespace

void Int16CicMixer::init(size_t decimation, double dphi) {
    d_ = std::max<size_t>(1, std::min(decimation, kMaxDecimation));
    const size_t taps = static_cast<size_t>(CicDecimator::kOrder) * (d_ - 1) + 1;
    hist_ = taps - 1;
    // CIC impulse response: kOrder length-D boxcars convolved (integers).
    std::vector<double> h(1, 1.0);
    for (int o = 0; o < CicDecimator::kOrder; ++o) {
        std::vector<double> next(h.size() + d_ - 1, 0.0);
        for (size_t i = 0; i < h.size(); ++i)
            for (size_t j = 0; j < d_; ++j) next[i + j] += h[i];
        h.swap(next);
    }
    double peak = 0.0, gain = 0.0;
    for (double v : h) {
        peak = std::max(peak, v);
        gain += v;                                // D^5
    }
    // Largest power-of-two tap scale that keeps every tap inside int16.
    int tap_bits = 0;
    while (tap_bits < 14 && peak * static_cast<double>(1 << (tap_bits + 1)) <= 32767.0)
        ++tap_bits;
    const double tap_scale = static_cast<double>(1 << tap_bits);

    // Window in time order: w[i] = x[n_m - (taps - 1) + i]. Tap for w[i] is
    // h[taps - 1 - i] e^{-j dphi (taps - 1 - i)}, times the constant
    // e^{j dphi (D - 1)} so the output rotation starts at phase 0 (the first
    // output's newest sample is stream index D - 1). c = cr + j ci:
    //   re = sum cr I - ci Q,   im = sum ci I + cr Q.
    coef_store_.assign(4 * kWindowPairs + 8, 0);
    {
        // 16-byte aligned start inside the vector (the vector kernel loads
        // the taps with aligned loads).
        const uintptr_t p = reinterpret_cast<uintptr_t>(coef_store_.data());
        coef_ = coef_store_.data() + ((16 - (p & 15)) & 15) / 2;
    }
    int16_t* A = coef_;
    int16_t* B = coef_ + 2 * kWindowPairs;
    double sum_a = 0.0, sum_b = 0.0;
    for (size_t i = 0; i < taps; ++i) {
        const size_t k = taps - 1 - i;
        double sn, cs;
        detSinCos(dphi * (static_cast<double>(d_ - 1) - static_cast<double>(k)), sn, cs);
        const double cr = std::floor(h[k] * cs * tap_scale + 0.5);
        const double ci = std::floor(h[k] * sn * tap_scale + 0.5);
        A[2 * i] = static_cast<int16_t>(cr);
        A[2 * i + 1] = static_cast<int16_t>(-ci);
        B[2 * i] = static_cast<int16_t>(ci);
        B[2 * i + 1] = static_cast<int16_t>(cr);
        sum_a += std::abs(cr) + std::abs(ci);
        sum_b += std::abs(cr) + std::abs(ci);
    }
    // Shift so a full-scale input cannot leave int32 (never below 1: the
    // rounding term is 1 << (shift - 1)).
    const double bound = 32768.0 * std::max(sum_a, sum_b);
    shift_ = 1;
    while (bound / static_cast<double>(int64_t{1} << shift_) >= 2147483647.0) ++shift_;
    out_scale_ = static_cast<float>(static_cast<double>(int64_t{1} << shift_) /
                                    (tap_scale * gain * 32768.0));
    rot_.configure(dphi * static_cast<double>(d_), 1.0f);
    work_.assign(2 * hist_ + 64, 0);
    reset();
}

void Int16CicMixer::reset() {
    phase_ = 0;
    rot_.reset();
    if (!work_.empty()) std::memset(work_.data(), 0, 2 * hist_ * sizeof(int16_t));
}

size_t Int16CicMixer::run(const int16_t* iq, size_t n, Complex* out) {
    if (n == 0) return 0;
    // work_: [history, hist_ pairs][block, n pairs][padding]. The padding
    // covers the window's zero-tap tail and the vector kernel's read-ahead.
    const size_t need = 2 * (hist_ + n) + 2 * kWindowPairs + 32;
    if (work_.size() < need) work_.resize(need);
    int16_t* w = work_.data();
    std::memcpy(w + 2 * hist_, iq, n * 2 * sizeof(int16_t));

    // Outputs fall after every D-th input of the stream; the first one in
    // this block has its newest sample at block index j0.
    const size_t j0 = d_ - phase_ - 1;
    const size_t nout = n > j0 ? 1 + (n - 1 - j0) / d_ : 0;
    phase_ = (phase_ + n) % d_;
    if (nout) {
        if (sums_.size() < 2 * nout) sums_.resize(2 * nout);
        // The window of the output whose newest sample is block index j
        // starts hist_ pairs earlier: work pair index j.
        const int16_t* x = w + 2 * j0;
#if defined(SONDE_S3_SIMD)
        sonde_s3_cicdot(x, coef_, sums_.data(), static_cast<int>(nout),
                        static_cast<int>(4 * d_), shift_);
#else
        cicDotPortable(x, coef_, sums_.data(), nout, 2 * d_, shift_);
#endif
        const int32_t* sm = sums_.data();
        float* y = reinterpret_cast<float*>(out);
        const float k = out_scale_;
        float pr = rot_.re, pi = rot_.im;
        const float sr = rot_.step_re, si = rot_.step_im;
        uint32_t since = rot_.since_renorm;
        for (size_t m = 0; m < nout; ++m) {
            const float fr = static_cast<float>(sm[2 * m]) * k;
            const float fi = static_cast<float>(sm[2 * m + 1]) * k;
            y[2 * m] = std::fma(fr, pr, -(fi * pi));
            y[2 * m + 1] = std::fma(fr, pi, fi * pr);
            const float npr = std::fma(pr, sr, -(pi * si));
            const float npi = std::fma(pr, si, pi * sr);
            pr = npr;
            pi = npi;
            if (++since >= FloatNco::kRenormSamples) {
                // Counted in outputs of the stream, so push framing never
                // changes the result.
                since = 0;
                rot_.re = pr;
                rot_.im = pi;
                rot_.renormalize();
                pr = rot_.re;
                pi = rot_.im;
            }
        }
        rot_.re = pr;
        rot_.im = pi;
        rot_.since_renorm = since;
    }
    // Keep the newest hist_ pairs for the next block (regions overlap only
    // when the block is shorter than the history).
    if (n >= hist_) {
        std::memcpy(w, w + 2 * n, 2 * hist_ * sizeof(int16_t));
    } else {
        std::memmove(w, w + 2 * n, 2 * hist_ * sizeof(int16_t));
    }
    return nout;
}

void CicDecimator::process(const Complex* in, size_t n, FloatNco* nco,
                           std::vector<Complex>& out) {
    const size_t old = out.size();
    out.resize(old + n / d_ + 1);
    out.resize(old + run(in, n, nco, out.data() + old));
}

void SymFirDecimator::init(const std::vector<float>& taps, size_t decimation) {
    ntaps_ = taps.size() | 1u;
    half_ = (ntaps_ - 1) / 2;
    decim_ = std::max<size_t>(1, decimation);
    center_ = taps.empty() ? 1.0f : taps[half_];
    // A half-band has exact zeros at every even nonzero offset: walk the odd
    // offsets only.
    bool halfband = half_ >= 2;
    for (size_t o = 2; o <= half_ && halfband; o += 2) {
        if (taps[half_ + o] != 0.0f) halfband = false;
    }
    stride_ = halfband ? 2 : 1;
    pair_.clear();
    for (size_t o = 1; o <= half_; o += stride_) pair_.push_back(taps[half_ + o]);
    reset();
}

void SymFirDecimator::reset() {
    const size_t hist = ntaps_ > 0 ? ntaps_ - 1 : 0;
    hist_.assign(hist, Complex(0.0f, 0.0f));
    bnd_.assign(2 * hist, Complex(0.0f, 0.0f));
    countdown_ = decim_;
}

namespace {

// Symmetric dot product around the window center `c` (float pairs), pair k
// at offsets +-(1 + STRIDE * k). Fixed operation order: deterministic.
template <size_t STRIDE>
inline void symDot(const float* c, float center, const float* pc, size_t npairs,
                   float& re_out, float& im_out) {
    float re = center * c[0];
    float im = center * c[1];
    const float* lo = c - 2;
    const float* hi = c + 2;
    const float* end = pc + npairs;
    for (; pc != end; ++pc) {
        const float sr = lo[0] + hi[0];
        const float si = lo[1] + hi[1];
        re = std::fma(*pc, sr, re);
        im = std::fma(*pc, si, im);
        lo -= 2 * STRIDE;
        hi += 2 * STRIDE;
    }
    re_out = re;
    im_out = im;
}

} // namespace

size_t SymFirDecimator::run(const Complex* in, size_t n, Complex* out) {
    if (ntaps_ == 0 || n == 0) return 0;
    const size_t hist = ntaps_ - 1;
    // Output at block index i has its window (oldest first) starting at
    // stream position i - hist; windows reaching back before this block read
    // the boundary buffer [history | first `hist` inputs].
    size_t i = countdown_ - 1;
    if (i < hist) {
        std::memcpy(bnd_.data(), hist_.data(), hist * sizeof(Complex));
        std::memcpy(bnd_.data() + hist, in, std::min(n, hist) * sizeof(Complex));
    }
    const float* fin = reinterpret_cast<const float*>(in);
    const float* fbnd = reinterpret_cast<const float*>(bnd_.data());
    float* y = reinterpret_cast<float*>(out);
    const float* pc = pair_.data();
    const size_t npairs = pair_.size();
    size_t produced = 0;
    for (; i < n; i += decim_) {
        const float* w = (i >= hist) ? fin + 2 * (i - hist) : fbnd + 2 * i;
        const float* c = w + 2 * half_;
        if (stride_ == 2) {
            symDot<2>(c, center_, pc, npairs, y[2 * produced], y[2 * produced + 1]);
        } else {
            symDot<1>(c, center_, pc, npairs, y[2 * produced], y[2 * produced + 1]);
        }
        ++produced;
    }
    countdown_ = i - n + 1;
    // History = the newest `hist` samples of [history | block].
    if (n >= hist) {
        std::memcpy(hist_.data(), in + (n - hist), hist * sizeof(Complex));
    } else {
        Complex* h = hist_.data();
        for (size_t j = 0; j + n < hist; ++j) h[j] = h[j + n];   // tiny blocks only
        std::memcpy(h + (hist - n), in, n * sizeof(Complex));
    }
    return produced;
}

void SymFirDecimator::process(const Complex* in, size_t n,
                              std::vector<Complex>& out) {
    const size_t old = out.size();
    out.resize(old + n / decim_ + 1);
    out.resize(old + run(in, n, out.data() + old));
}

std::vector<float> blackmanLowpass(double fs, double fc, size_t ntaps) {
    if ((ntaps % 2) == 0) ++ntaps;
    std::vector<double> h(ntaps);
    const double mid = static_cast<double>(ntaps - 1) / 2.0;
    const double w = 2.0 * fc / fs;
    double sum = 0.0;
    for (size_t n = 0; n < ntaps; ++n) {
        const double t = static_cast<double>(n) - mid;
        double s, c;
        double sinc = w;
        if (t != 0.0) {
            detSinCos(kPi * w * t, s, c);
            sinc = s / (kPi * t);
        }
        const double x = ntaps > 1 ? static_cast<double>(n) / static_cast<double>(ntaps - 1) : 0.0;
        double s1, c1, s2, c2;
        detSinCos(2.0 * kPi * x, s1, c1);
        detSinCos(4.0 * kPi * x, s2, c2);
        h[n] = sinc * (0.42 - 0.5 * c1 + 0.08 * c2);
        sum += h[n];
    }
    std::vector<float> taps(ntaps);
    for (size_t n = 0; n < ntaps; ++n) taps[n] = static_cast<float>(h[n] / sum);
    // Exact symmetry (the deterministic design is symmetric to rounding).
    for (size_t n = 0; n < ntaps / 2; ++n) taps[ntaps - 1 - n] = taps[n];
    return taps;
}

std::vector<float> blackmanLowpassCicComp(double fs, double fc, size_t ntaps,
                                          double cic_rate, size_t cic_d,
                                          double pass_hz) {
    if (cic_d <= 1) return blackmanLowpass(fs, fc, ntaps);
    if ((ntaps % 2) == 0) ++ntaps;
    // Frequency-sampled ideal low-pass whose passband is the inverse of the
    // CIC droop, h(t) = (2/fs) * integral_0^fc D(f) cos(2 pi f t / fs) df
    // (Simpson, cos by a Chebyshev recurrence), then a Blackman window. The
    // inverse droop is held at its passband-edge value above `pass_hz`, so
    // the transition band is never boosted beyond the passband gain. The
    // integrand spans < 6 cycles over [0, fc] for every tap of these
    // designs, so 64 Simpson intervals keep the tap error < 1e-6 while the
    // one-off soft-double design cost stays a few M instructions on the P4.
    constexpr int kGrid = 64;                   // even
    const double df = fc / kGrid;
    const double cap_hz = pass_hz + kCompCapFraction * (fc - pass_hz);
    std::vector<double> dsp(kGrid + 1);
    for (int k = 0; k <= kGrid; ++k) {
        const double f = std::min(df * k, cap_hz);
        double g = 1.0;
        if (f > 0.0) {
            double s1, c1, s2, c2;
            detSinCos(kPi * f * static_cast<double>(cic_d) / cic_rate, s1, c1);
            detSinCos(kPi * f / cic_rate, s2, c2);
            const double r = s1 / (static_cast<double>(cic_d) * s2);
            g = 1.0;
            for (int o = 0; o < CicDecimator::kOrder; ++o) g *= r;
        }
        double inv = 1.0 / g;
        if (inv > 4.0) inv = 4.0;
        // Simpson weights.
        const double w = (k == 0 || k == kGrid) ? 1.0 : ((k % 2) ? 4.0 : 2.0);
        dsp[k] = inv * w * df / 3.0;
    }
    std::vector<double> h(ntaps);
    const double mid = static_cast<double>(ntaps - 1) / 2.0;
    double sum = 0.0;
    for (size_t n = 0; n < ntaps; ++n) {
        const double t = static_cast<double>(n) - mid;
        double sd, cd;
        detSinCos(2.0 * kPi * df * t / fs, sd, cd);
        double c_prev = cd;     // cos(-step) == cos(step)
        double c_cur = 1.0;     // cos(0)
        double acc = 0.0;
        for (int k = 0; k <= kGrid; ++k) {
            acc += dsp[k] * c_cur;
            const double c_next = 2.0 * cd * c_cur - c_prev;
            c_prev = c_cur;
            c_cur = c_next;
        }
        const double x = static_cast<double>(n) / static_cast<double>(ntaps - 1);
        double s1, c1, s2, c2;
        detSinCos(2.0 * kPi * x, s1, c1);
        detSinCos(4.0 * kPi * x, s2, c2);
        h[n] = (2.0 / fs) * acc * (0.42 - 0.5 * c1 + 0.08 * c2);
        sum += h[n];
    }
    std::vector<float> taps(ntaps);
    for (size_t n = 0; n < ntaps; ++n) taps[n] = static_cast<float>(h[n] / sum);
    for (size_t n = 0; n < ntaps / 2; ++n) taps[ntaps - 1 - n] = taps[n];
    return taps;
}

std::vector<float> kaiserHalfband(size_t ntaps, double beta) {
    if ((ntaps % 2) == 0) ++ntaps;
    const size_t half = (ntaps - 1) / 2;
    std::vector<double> h(ntaps, 0.0);
    const double i0b = besselI0(beta);
    double sum = 0.0;
    for (size_t n = 0; n < ntaps; ++n) {
        const long t = static_cast<long>(n) - static_cast<long>(half);
        double v;
        if (t == 0) {
            v = 0.5;
        } else if ((t % 2) == 0) {
            v = 0.0;   // exact half-band zeros
        } else {
            double s, c;
            detSinCos(0.5 * kPi * static_cast<double>(t), s, c);
            v = s / (kPi * static_cast<double>(t));
        }
        const double r = static_cast<double>(t) / static_cast<double>(half);
        const double win = besselI0(beta * sqrtNewton(1.0 - r * r)) / i0b;
        h[n] = v * win;
        sum += h[n];
    }
    std::vector<float> taps(ntaps);
    for (size_t n = 0; n < ntaps; ++n) taps[n] = static_cast<float>(h[n] / sum);
    for (size_t n = 0; n < ntaps / 2; ++n) taps[ntaps - 1 - n] = taps[n];
    return taps;
}

} // namespace emb

namespace {

// Stage-plan constants.
constexpr double kMidRateHz = 192000.0;     // CIC output with a half-band
constexpr double kHalfbandMinIn = 345600.0; // inputs >= 0.9 * 2 * 192 kS/s
constexpr double kCicOnlyMinIn = 172800.0;  // inputs >= 0.9 * 2 * 96 kS/s
constexpr size_t kHalfbandTaps = 23;        // Kaiser beta 8: -81 dB, 13 nonzero
constexpr double kHalfbandBeta = 8.0;
constexpr double kNarrowCutoffHz = 15000.0; // <= this may demodulate at 48 kS/s
constexpr double kDefaultDemodHz = 96000.0;
constexpr double kNarrowDemodHz = 48000.0;
constexpr double kBlackmanFactor = 5.5;     // as the reference channelizer

} // namespace

void Channelizer::planEmbedded(double inputRateHz, double cutoffHz) {
    // Demod rate: channels up to 30 kHz wide demodulate at 48 kS/s by
    // default: cheaper, and ~0.9 dB more sensitive than at 96 kS/s. Wider
    // channels need 96 kS/s.
    double target = demod_rate_hint_ > 0.0
                        ? demod_rate_hint_
                        : (cutoffHz <= kNarrowCutoffHz ? kNarrowDemodHz : kDefaultDemodHz);
    if (cutoffHz > kNarrowCutoffHz) target = std::max(target, kDefaultDemodHz);

    // Stage A: CIC down to ~192 kS/s (half-band follows) for wideband inputs.
    // Lock-mode inputs (~173-345 kS/s) decimate straight to
    // the demod rate: the CIC alias images then sit >= ~50 dB down at the
    // channel edge (>= ~75 dB at a sonde's +-7 kHz), traded for ~40 % of
    // the lock-mode channelizer cost (one short FIR at the demod rate).
    d1_ = 1;
    have_hb_ = false;
    if (inputRateHz >= kHalfbandMinIn) {
        d1_ = static_cast<size_t>(std::lround(inputRateHz / kMidRateHz));
        have_hb_ = true;
    } else if (inputRateHz >= kCicOnlyMinIn) {
        d1_ = static_cast<size_t>(std::lround(inputRateHz / target));
    }
    d1_ = std::max<size_t>(1, std::min(d1_, emb::CicDecimator::kMaxDecimation));
    have_cic_ = d1_ > 1;
    if (have_cic_) cic_.init(d1_);
    have_icic_ = have_cic_ && d1_ <= emb::Int16CicMixer::kMaxDecimation;
    double rate = inputRateHz / static_cast<double>(d1_);
    if (have_hb_) {
        hb_.init(emb::kaiserHalfband(kHalfbandTaps, kHalfbandBeta), 2);
        rate /= 2.0;
    }
    // Stage C: sharp channel filter at `rate`, decimating to the demod rate.
    size_t d2 = static_cast<size_t>(std::lround(rate / target));
    d2 = std::max<size_t>(1, d2);
    output_rate_ = rate / static_cast<double>(d2);
    decim_ = d1_ * (have_hb_ ? 2u : 1u) * d2;
    if (decim_ == 1) {
        // Input already at (or below) the channel rate: like the reference
        // (D == 1) it passes through untouched apart from the NCO shift.
        bypass_ = true;
        return;
    }
    const double nyq = output_rate_ / 2.0;
    const double pass_hz = std::min(cutoffHz, 0.9 * nyq);
    const double stop_hz = std::min(2.0 * pass_hz, nyq);
    size_t ntaps = static_cast<size_t>(
        std::ceil(kBlackmanFactor * rate / (stop_hz - pass_hz)));
    ntaps = std::min<size_t>(ntaps, 511);
    sharp_.init(emb::blackmanLowpassCicComp(rate, (pass_hz + stop_hz) / 2.0, ntaps,
                                            inputRateHz, d1_, pass_hz),
                d2);
    bypass_ = false;
}

void Channelizer::configure(double inputRateHz, double offsetHz, double cutoffHz) {
    const bool rate_changed = !configured_ || inputRateHz != input_rate_;
    const bool cutoff_changed = !configured_ || cutoffHz != cutoff_hz_;
    const bool offset_changed = !configured_ || offsetHz != offset_hz_;
    if (!rate_changed && !cutoff_changed && !offset_changed && !hint_changed_) return;

    if (rate_changed || cutoff_changed || hint_changed_) {
        input_rate_ = inputRateHz;
        cutoff_hz_ = cutoffHz;
        hint_changed_ = false;
        planEmbedded(inputRateHz, cutoffHz);
    }
    offset_hz_ = offsetHz;
    mixing_ = offsetHz != 0.0;
    // Phasor magnitude = the CIC input scale, so the mix lands directly in
    // the integrators' fixed-point domain.
    const float gain = have_cic_ ? cic_.inputScale() : 1.0f;
    nco_.configure(-2.0 * emb::kPi * offset_hz_ / input_rate_, gain);
    // The int16 entry point's front end carries the same mix in its taps.
    if (have_icic_) icic_.init(d1_, -2.0 * emb::kPi * offset_hz_ / input_rate_);
    configured_ = true;
    reset();
}

void Channelizer::reset() {
    nco_.reset();
    if (have_cic_) cic_.reset();
    if (have_icic_) icic_.reset();
    if (have_hb_) hb_.reset();
    sharp_.reset();
}

void Channelizer::process(const Complex* in, size_t n,
                          std::vector<Complex>& out) {
    if (n == 0 || !configured_) return;
    SONDE_PROF_BEGIN
    const Complex* stream = in;
    size_t count = n;
    if (have_cic_) {
        // Scratch grows once to the largest block seen; stages write through
        // raw pointers (no per-sample vector bookkeeping).
        if (mid_.size() < n / d1_ + 1) mid_.resize(n / d1_ + 1);
        count = cic_.run(in, n, mixing_ ? &nco_ : nullptr, mid_.data());
        stream = mid_.data();
    } else if (mixing_) {
        mixed_.resize(n);
        const float* x = reinterpret_cast<const float*>(in);
        float* y = reinterpret_cast<float*>(mixed_.data());
        // Renormalise every 256 samples of the stream (not of the block), so
        // the output does not depend on push framing.
        constexpr uint32_t kRenorm = 256;
        size_t i = 0;
        while (i < n) {
            const size_t run = std::min<size_t>(n - i, kRenorm - nco_.since_renorm);
            float pr = nco_.re, pi = nco_.im;
            const float sr = nco_.step_re, si = nco_.step_im;
            for (size_t j = i; j < i + run; ++j) {
                const float xr = x[2 * j], xi = x[2 * j + 1];
                y[2 * j] = std::fma(xr, pr, -(xi * pi));
                y[2 * j + 1] = std::fma(xr, pi, xi * pr);
                const float npr = std::fma(pr, sr, -(pi * si));
                const float npi = std::fma(pr, si, pi * sr);
                pr = npr;
                pi = npi;
            }
            nco_.re = pr;
            nco_.im = pi;
            i += run;
            nco_.since_renorm += static_cast<uint32_t>(run);
            if (nco_.since_renorm == kRenorm) {
                nco_.since_renorm = 0;
                nco_.renormalize();
            }
        }
        stream = mixed_.data();
    }
    SONDE_PROF(0); // NCO + CIC
    finish(stream, count, out);
}

void Channelizer::processInt16(const int16_t* iq, size_t n,
                               std::vector<Complex>& out) {
    if (n == 0 || !configured_) return;
    if (!have_icic_) {
        // No CIC in this plan (or one too long for the integer front end):
        // the float path, from a converted block.
        if (conv_.size() < n) conv_.resize(n);
        float* f = reinterpret_cast<float*>(conv_.data());
        const float scale = 1.0f / 32768.0f;
        for (size_t i = 0; i < 2 * n; ++i) f[i] = static_cast<float>(iq[i]) * scale;
        process(conv_.data(), n, out);
        return;
    }
    SONDE_PROF_BEGIN
    if (mid_.size() < n / d1_ + 1) mid_.resize(n / d1_ + 1);
    const size_t count = icic_.run(iq, n, mid_.data());
    SONDE_PROF(0); // integer mix + CIC
    finish(mid_.data(), count, out);
}

void Channelizer::finish(const Complex* stream, size_t count,
                         std::vector<Complex>& out) {
    SONDE_PROF_BEGIN
    if (bypass_) {
        out.insert(out.end(), stream, stream + count);
        return;
    }
    if (have_hb_) {
        if (mid2_.size() < count / 2 + 1) mid2_.resize(count / 2 + 1);
        count = hb_.run(stream, count, mid2_.data());
        stream = mid2_.data();
    }
    const size_t old = out.size();
    out.resize(old + count / sharp_.decimation() + 1);
    out.resize(old + sharp_.run(stream, count, out.data() + old));
    SONDE_PROF(1); // half-band + sharp FIR
}

#endif // SONDE_EMBEDDED

} // namespace sonde
