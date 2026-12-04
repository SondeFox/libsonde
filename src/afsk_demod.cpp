// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see afsk_demod.h.

#include "afsk_demod.h"

#include <algorithm>
#include <array>
#include <cmath>

// The IQ front end reproduces the Kotlin/JVM evaluation, which never fuses a
// multiply into an add; the integer front end has no float expression that
// could be fused. This TU also gets -ffp-contract=off from CMake.
#if defined(__clang__)
#pragma clang fp contract(off)
#pragma clang fp reassociate(off)
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

namespace sonde {
namespace afsk {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kPhaseWrap = 0x10000;  // one bit per 16-bit phase wrap
constexpr int kPhaseMid = 0x8000;    // transitions belong half a bit away

// Kotlin roundToInt (java.lang.Math.round): floor(x + 0.5).
inline int roundToInt(double x) { return static_cast<int>(std::floor(x + 0.5)); }

// Audio front end: discriminator radians to integers (pi -> 6434).
constexpr float kAudioScale = 2048.0f;
constexpr int kMaxCicDecimation = 256;
constexpr int kMaxAudioCorrLen = 15;   // bound of the 32-bit correlator sums

// One period of cos in Q14, shared by every lane (512 bytes).
const std::array<int16_t, 256>& cosTable() {
    static const std::array<int16_t, 256> table = [] {
        std::array<int16_t, 256> t{};
        for (int i = 0; i < 256; ++i) {
            t[static_cast<size_t>(i)] = static_cast<int16_t>(
                std::lround(16384.0 * std::cos(2.0 * kPi * i / 256.0)));
        }
        return t;
    }();
    return table;
}

// Energy response of the order-2 CIC (decimation d, input rate `rate`) at f.
double cicEnergyGain(double f, int d, double rate) {
    if (d <= 1) return 1.0;
    const double den = d * std::sin(kPi * f / rate);
    if (std::abs(den) < 1e-12) return 1.0;
    const double h = std::sin(kPi * f * d / rate) / den;  // one boxcar
    return h * h * h * h;                                 // two, squared
}

} // namespace

void Demod::reset() {
    mode_ = Mode::None;
    in_rate_ = 0.0;
}

void Demod::configure(Mode mode, double rate) {
    mode_ = mode;
    in_rate_ = rate;
    phase_ = 0;
    last_comparator_ = false;
    phase_nudge_ = kPhaseWrap / p_.nudge_divisor;

    if (mode == Mode::Iq) {
        // IqChannelizer: nearest integer decimation to the target, split into
        // two boxcars when a factor of five is available.
        const int total = std::max(1, roundToInt(rate / p_.channel_target_hz));
        decim2_ = (total % 5 == 0 && total > 5) ? 5 : 1;
        decim1_ = total / decim2_;
        corr_rate_ = rate / total;
        acc1_re_ = acc1_im_ = acc2_re_ = acc2_im_ = 0.0f;
        acc1_n_ = acc2_n_ = 0;
        prev_re_ = prev_im_ = 0.0;

        // AfskDemodulator: one bit period of quadrature references per tone.
        corr_len_ = std::max(2, roundToInt(corr_rate_ / p_.baud));
        const size_t n = static_cast<size_t>(corr_len_);
        ref_.assign(4 * n, 0.0);
        const double w_mark = 2.0 * kPi * p_.mark_hz / corr_rate_;
        const double w_space = 2.0 * kPi * p_.space_hz / corr_rate_;
        for (size_t k = 0; k < n; ++k) {
            ref_[4 * k + 0] = std::cos(w_mark * static_cast<double>(k));
            ref_[4 * k + 1] = std::sin(w_mark * static_cast<double>(k));
            ref_[4 * k + 2] = std::cos(w_space * static_cast<double>(k));
            ref_[4 * k + 3] = std::sin(w_space * static_cast<double>(k));
        }
        ring_.assign(n, 0.0);
        ring_idx_ = 0;
        prod_.clear();
    } else {
        cic_d_ = std::min(kMaxCicDecimation,
                          std::max(1, roundToInt(rate / p_.audio_target_hz)));
        cic_shift_ = 0;
        while ((2 << cic_shift_) <= cic_d_ * cic_d_) ++cic_shift_;
        cic_left_ = cic_d_;
        cic_i1_ = cic_i2_ = cic_z1_ = cic_z2_ = 0;
        corr_rate_ = rate / cic_d_;
        corr_len_ = std::max(2, roundToInt(corr_rate_ / p_.baud));
        prod_.assign(4 * static_cast<size_t>(corr_len_), 0);
        prod_pos_ = 0;
        acc_[0] = acc_[1] = acc_[2] = acc_[3] = 0;
        nco_m_ = nco_s_ = 0;
        nco_m_step_ = static_cast<uint32_t>(
            std::llround(p_.mark_hz / corr_rate_ * 4294967296.0));
        nco_s_step_ = static_cast<uint32_t>(
            std::llround(p_.space_hz / corr_rate_ * 4294967296.0));
        // The CIC attenuates the upper tone a little more than the lower one;
        // weigh each tone's amplitude by the other's response so the
        // comparator sees them level.
        const double gm = cicEnergyGain(p_.mark_hz, cic_d_, rate);
        const double gs = cicEnergyGain(p_.space_hz, cic_d_, rate);
        const double top = std::max(gm, gs);
        weight_m_ = static_cast<int32_t>(std::lround(1024.0 * std::sqrt(gs / top)));
        weight_s_ = static_cast<int32_t>(std::lround(1024.0 * std::sqrt(gm / top)));
        ref_.clear();
        ring_.clear();
    }
    phase_inc_ = roundToInt(kPhaseWrap * p_.baud / corr_rate_);
}

// Bit clock: transitions should sit half a bit from the sampling wrap; each
// one nudges the phase a fraction of a bit toward that alignment.
inline void Demod::clock(bool comparator, BitSink& sink) {
    if (comparator != last_comparator_) {
        last_comparator_ = comparator;
        phase_ += (phase_ < kPhaseMid) ? phase_nudge_ : -phase_nudge_;
        if (phase_ < 0) phase_ = 0;
    }
    phase_ += phase_inc_;
    if (phase_ >= kPhaseWrap) {
        phase_ -= kPhaseWrap;
        ++bits_;
        sink.onBit(comparator);
    }
}

void Demod::pushIq(const std::complex<float>* iq, size_t count, double rate,
                   BitSink& sink) {
    if (iq == nullptr || count == 0 || !usableRate(rate)) return;
    if (mode_ != Mode::Iq || rate != in_rate_) configure(Mode::Iq, rate);
    if (phase_inc_ > kPhaseWrap) return;    // under one sample per bit
    const float d1 = static_cast<float>(decim1_);
    const float d2 = static_cast<float>(decim2_);
    for (size_t i = 0; i < count; ++i) {
        acc1_re_ += iq[i].real();
        acc1_im_ += iq[i].imag();
        if (++acc1_n_ < decim1_) continue;
        const float s_re = acc1_re_ / d1;
        const float s_im = acc1_im_ / d1;
        acc1_re_ = 0.0f;
        acc1_im_ = 0.0f;
        acc1_n_ = 0;
        acc2_re_ += s_re;
        acc2_im_ += s_im;
        if (++acc2_n_ < decim2_) continue;
        const float o_re = acc2_re_ / d2;
        const float o_im = acc2_im_ / d2;
        acc2_re_ = 0.0f;
        acc2_im_ = 0.0f;
        acc2_n_ = 0;
        iqSample(o_re, o_im, sink);
    }
}

void Demod::iqSample(float re_f, float im_f, BitSink& sink) {
    const double re = static_cast<double>(re_f);
    const double im = static_cast<double>(im_f);
    // Quadrature FM discriminator: arg(x[n] * conj(x[n-1])).
    const double disc = std::atan2(prev_re_ * im - prev_im_ * re,
                                   prev_re_ * re + prev_im_ * im);
    prev_re_ = re;
    prev_im_ = im;

    const int n = corr_len_;
    ring_[static_cast<size_t>(ring_idx_)] = disc;
    if (++ring_idx_ == n) ring_idx_ = 0;

    // Correlate the window, oldest sample first, against both tones.
    double mi = 0.0, mq = 0.0, si = 0.0, sq = 0.0;
    int idx = ring_idx_;
    const double* ref = ref_.data();
    for (int k = 0; k < n; ++k) {
        const double a = ring_[static_cast<size_t>(idx)];
        mi += a * ref[4 * k + 0];
        mq += a * ref[4 * k + 1];
        si += a * ref[4 * k + 2];
        sq += a * ref[4 * k + 3];
        if (++idx == n) idx = 0;
    }
    clock((mi * mi + mq * mq) > (si * si + sq * sq), sink);
}

void Demod::quantize(const float* audio, size_t count, int32_t* out) {
    for (size_t i = 0; i < count; ++i) {
        float v = audio[i];
        if (!(v >= -4.0f && v <= 4.0f)) v = 0.0f;  // NaN, infinity, garbage
        out[i] = static_cast<int32_t>(v * kAudioScale + (v >= 0.0f ? 0.5f : -0.5f));
    }
}

void Demod::pushAudio(const float* audio, size_t count, double rate,
                      BitSink& sink) {
    if (audio == nullptr || !usableRate(rate)) return;
    int32_t q[256];
    while (count > 0) {
        const size_t n = std::min<size_t>(count, 256);
        quantize(audio, n, q);
        pushAudioQ(q, n, rate, sink);
        audio += n;
        count -= n;
    }
}

// Value ranges (|audio| <= 4 rad -> |x| <= 8192): the CIC output after the
// shift is below 2^14, a product with the Q14 table below 2^28 and below
// 2^24 once shifted, the sum of a bit period (at most 15 products) below
// 2^28; scaled down and weighted it stays below 2^30, so each energy is a
// sum of two squares below 2^61.
void Demod::pushAudioQ(const int32_t* audio, size_t count, double rate,
                       BitSink& sink) {
    if (audio == nullptr || count == 0 || !usableRate(rate)) return;
    if (mode_ != Mode::Audio || rate != in_rate_) configure(Mode::Audio, rate);
    // Beyond the decimation cap (input rates of several MHz) a bit period
    // would hold more products than the 32-bit sums are sized for.
    if (corr_len_ > kMaxAudioCorrLen) return;
    if (phase_inc_ > kPhaseWrap) return;    // under one sample per bit

    const int16_t* cosq = cosTable().data();
    const int d = cic_d_;
    const int shift = cic_shift_;
    const int len = corr_len_;
    int left = cic_left_;
    uint32_t i1 = cic_i1_, i2 = cic_i2_, z1 = cic_z1_, z2 = cic_z2_;
    uint32_t pm = nco_m_, ps = nco_s_;
    const uint32_t dm = nco_m_step_, ds = nco_s_step_;
    int pos = prod_pos_;
    int32_t a0 = acc_[0], a1 = acc_[1], a2 = acc_[2], a3 = acc_[3];
    int32_t* prod = prod_.data();
    const int32_t wm = weight_m_, ws = weight_s_;

    for (size_t i = 0; i < count; ++i) {
        const int32_t x = audio[i];
        int32_t q;
        if (d == 1) {
            q = x;
        } else {
            // Order-2 CIC in wrapping unsigned arithmetic: exact, no drift.
            i1 += static_cast<uint32_t>(x);
            i2 += i1;
            if (--left != 0) continue;
            left = d;
            const uint32_t c1 = i2 - z1;
            z1 = i2;
            const uint32_t c2 = c1 - z2;
            z2 = c1;
            q = static_cast<int32_t>(c2) >> shift;
        }

        // Sliding non-coherent correlators: add the newest product per
        // quadrature reference and drop the one a bit period old. The same
        // shifted integer is added and later subtracted, so the sums are
        // exact and never drift.
        const uint32_t im = (pm + 0x800000u) >> 24;
        const uint32_t is = (ps + 0x800000u) >> 24;
        pm += dm;
        ps += ds;
        const int32_t n0 = (q * cosq[im]) >> 4;
        const int32_t n1 = (q * cosq[(im + 192u) & 255u]) >> 4;  // sin
        const int32_t n2 = (q * cosq[is]) >> 4;
        const int32_t n3 = (q * cosq[(is + 192u) & 255u]) >> 4;
        int32_t* p = prod + 4 * pos;
        a0 += n0 - p[0];
        a1 += n1 - p[1];
        a2 += n2 - p[2];
        a3 += n3 - p[3];
        p[0] = n0;
        p[1] = n1;
        p[2] = n2;
        p[3] = n3;
        if (++pos == len) pos = 0;

        // Tone energies, each tone's amplitude weighted by the CIC response
        // at the other tone.
        const int32_t m_i = ((a0 >> 8) * wm) >> 10, m_q = ((a1 >> 8) * wm) >> 10;
        const int32_t s_i = ((a2 >> 8) * ws) >> 10, s_q = ((a3 >> 8) * ws) >> 10;
        const int64_t e_mark = static_cast<int64_t>(m_i) * m_i +
                               static_cast<int64_t>(m_q) * m_q;
        const int64_t e_space = static_cast<int64_t>(s_i) * s_i +
                                static_cast<int64_t>(s_q) * s_q;
        clock(e_mark > e_space, sink);
    }

    cic_left_ = left;
    cic_i1_ = i1;
    cic_i2_ = i2;
    cic_z1_ = z1;
    cic_z2_ = z2;
    nco_m_ = pm;
    nco_s_ = ps;
    prod_pos_ = pos;
    acc_[0] = a0;
    acc_[1] = a1;
    acc_[2] = a2;
    acc_[3] = a3;
}

} // namespace afsk
} // namespace sonde
