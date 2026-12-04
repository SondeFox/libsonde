// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Embedded numeric profile front end: passband ripple, CW rejection, NCO
// spurs and determinism.
//
// Built against the embedded profile (sonde_embedded on a reference host
// build, or sonde itself with SONDE_NUMERIC_PROFILE=embedded).

#include "test_harness.h"
#include "channelizer.h"
#include "numeric_profile.h"
#include "rs41_scene.h"
#include "pipeline.h"
#include "rs41_demod.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <string>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

using namespace sonde::test;
using sonde::Channelizer;
using sonde::Complex;

#if SONDE_EMBEDDED

namespace {

std::vector<Complex> tone(double f, double fs, size_t n, double amp = 0.5) {
    std::vector<Complex> v(n);
    for (size_t i = 0; i < n; ++i) {
        const double ph = 2.0 * M_PI * f * static_cast<double>(i) / fs;
        v[i] = Complex(static_cast<float>(amp * std::cos(ph)),
                       static_cast<float>(amp * std::sin(ph)));
    }
    return v;
}

double rms(const std::vector<Complex>& v, size_t skip) {
    double acc = 0.0;
    size_t n = 0;
    for (size_t i = skip; i < v.size(); ++i, ++n) acc += std::norm(v[i]);
    return n ? std::sqrt(acc / static_cast<double>(n)) : 0.0;
}

// Channel gain (linear) for a CW at f (relative to the passband center).
double cwGain(double fs, double f, double offset, double cutoff, double demod) {
    Channelizer ch;
    ch.setDemodRateHint(demod);
    ch.configure(fs, offset, cutoff);
    const size_t n = static_cast<size_t>(fs * 0.05);   // 50 ms
    auto in = tone(f, fs, n, 0.5);
    std::vector<Complex> out;
    ch.process(in.data(), in.size(), out);
    return rms(out, out.size() / 3) / 0.5;
}

// In-place radix-2 FFT (n power of two), double precision.
void fft(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2.0 * M_PI / static_cast<double>(len);
        const std::complex<double> wl(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t k = 0; k < len / 2; ++k) {
                const auto u = a[i + k];
                const auto v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

// Worst NCO spur (dBc) outside +/-4 bins of the carrier.
double ncoWorstSpurDbc(double fs, double f, float gain) {
    sonde::emb::FloatNco nco;
    nco.configure(-2.0 * M_PI * f / fs, gain);
    constexpr size_t kN = 1u << 16;
    // Run well past start-up so renormalisation is in steady state.
    std::vector<std::complex<double>> x(kN);
    for (size_t i = 0; i < (1u << 18) + kN; ++i) {
        if (i >= (1u << 18)) {
            const size_t k = i - (1u << 18);
            // 4-term Blackman-Harris window (-92 dB sidelobes).
            const double t = 2.0 * M_PI * static_cast<double>(k) / static_cast<double>(kN);
            const double w = 0.35875 - 0.48829 * std::cos(t) + 0.14128 * std::cos(2 * t) -
                             0.01168 * std::cos(3 * t);
            x[k] = std::complex<double>(nco.re, nco.im) * (w / gain);
        }
        const float npr = std::fma(nco.re, nco.step_re, -(nco.im * nco.step_im));
        const float npi = std::fma(nco.re, nco.step_im, nco.im * nco.step_re);
        nco.re = npr;
        nco.im = npi;
        if (++nco.since_renorm == 256) {
            nco.since_renorm = 0;
            nco.renormalize();
        }
    }
    fft(x);
    size_t peak = 0;
    for (size_t k = 1; k < kN; ++k) {
        if (std::norm(x[k]) > std::norm(x[peak])) peak = k;
    }
    double worst = 0.0;
    for (size_t k = 0; k < kN; ++k) {
        const size_t d = (k + kN - peak) % kN;
        if (d <= 4 || d >= kN - 4) continue;
        worst = std::max(worst, std::norm(x[k]));
    }
    return 10.0 * std::log10(worst / std::norm(x[peak]));
}

} // namespace

SONDE_TEST(embedded_det_sincos_matches_libm) {
    double worst = 0.0;
    for (int i = -4000; i <= 4000; ++i) {
        const double x = i * 0.00731;
        double s, c;
        sonde::emb::detSinCos(x, s, c);
        worst = std::max(worst, std::abs(s - std::sin(x)));
        worst = std::max(worst, std::abs(c - std::cos(x)));
    }
    std::printf("  detSinCos max |err| vs libm %.3g\n", worst);
    SONDE_CHECK(worst < 1e-14);
    return true;
}

SONDE_TEST(embedded_nco_spurs_below_minus_80_dbc) {
    const double cases[][2] = {{960000.0, 300000.0}, {960000.0, 123456.7},
                               {2304000.0, -287654.3}, {288000.0, 47123.0}};
    for (const auto& c : cases) {
        for (float gain : {1.0f, 262144.0f}) {
            const double spur = ncoWorstSpurDbc(c[0], c[1], gain);
            std::printf("  fs %.0f f %.1f gain %.0f: worst spur %.1f dBc\n",
                        c[0], c[1], static_cast<double>(gain), spur);
            SONDE_CHECK(spur <= -80.0);
        }
    }
    return true;
}

SONDE_TEST(embedded_p4_split_plan) {
    struct Case { double fs; size_t d1; bool hb; double out48; double out96; };
    const Case cases[] = {
        {960000.0, 5, true, 48000.0, 96000.0},
        {1536000.0, 8, true, 48000.0, 96000.0},
        {2304000.0, 12, true, 48000.0, 96000.0},
        {288000.0, 6, false, 48000.0, 96000.0},   // lock mode: CIC /6
    };
    for (const auto& c : cases) {
        Channelizer a;
        a.configure(c.fs, 0.0, 12500.0);           // default: 48 kS/s demod
        SONDE_CHECK(a.cicDecimation() == c.d1);
        SONDE_CHECK(a.hasHalfband() == c.hb);
        SONDE_CHECK_NEAR(a.outputRate(), c.out48, 1e-6);
        Channelizer b;
        b.setDemodRateHint(96000.0);
        b.configure(c.fs, 0.0, 12500.0);
        SONDE_CHECK_NEAR(b.outputRate(), c.out96, 1e-6);
        std::printf("  %.0f S/s: CIC/%zu%s, sharp %zu taps /%zu -> %.0f S/s\n",
                    c.fs, a.cicDecimation(), a.hasHalfband() ? " + HB/2" : "",
                    a.sharpTaps(), a.sharpDecimation(), a.outputRate());
    }
    // 250 kS/s lock mode: CIC /5 straight to 50 kS/s, sharp FIR at 50 kS/s.
    Channelizer l;
    l.configure(250000.0, 0.0, 12500.0);
    SONDE_CHECK(l.cicDecimation() == 5);
    SONDE_CHECK(l.sharpDecimation() == 1);
    SONDE_CHECK_NEAR(l.outputRate(), 50000.0, 1e-6);
    // Wide channel (48 kHz) always demodulates at ~96 kS/s.
    Channelizer w;
    w.setDemodRateHint(48000.0);
    w.configure(960000.0, 0.0, 24000.0);
    SONDE_CHECK_NEAR(w.outputRate(), 96000.0, 1e-6);
    return true;
}

SONDE_TEST(embedded_p4_passband_ripple_within_half_db) {
    for (double fs : {960000.0, 1536000.0, 2304000.0, 288000.0}) {
        for (double demod : {48000.0, 96000.0}) {
            double lo = 1e9, hi = 0.0;
            for (double f = -12500.0; f <= 12500.0; f += 2500.0) {
                const double g = cwGain(fs, 300000.0 * (fs > 500000.0) + f,
                                        300000.0 * (fs > 500000.0), 12500.0, demod);
                lo = std::min(lo, g);
                hi = std::max(hi, g);
            }
            const double ripple = 20.0 * std::log10(hi / lo);
            std::printf("  fs %.0f demod %.0f: passband ripple %.3f dB (gain %.4f..%.4f)\n",
                        fs, demod, ripple, lo, hi);
            SONDE_CHECK(ripple <= 0.5);
        }
    }
    return true;
}

SONDE_TEST(embedded_p4_cw_rejection_beyond_50khz) {
    // Full input span, 5 kHz steps (covers every CIC alias image), relative
    // to the +300 kHz channel. Worst case must clear 75 dB (the existing
    // reference channelizer's own worst case beyond 50 kHz is ~52 dB).
    for (double fs : {960000.0, 1536000.0, 2304000.0}) {
        double worst = -300.0, worst_f = 0.0;
        const double off = 300000.0;
        for (double d = -fs / 2.0; d < fs / 2.0; d += 5000.0) {
            const double rel = d;   // carrier offset from the channel center
            if (std::abs(rel) < 50000.0) continue;
            double f = off + rel;
            while (f >= fs / 2.0) f -= fs;
            while (f < -fs / 2.0) f += fs;
            const double g = cwGain(fs, f, off, 12500.0, 48000.0);
            const double db = 20.0 * std::log10(std::max(g, 1e-12));
            if (db > worst) { worst = db; worst_f = rel; }
        }
        std::printf("  fs %.0f: worst CW leakage %.1f dB at %+.0f Hz from the channel\n",
                    fs, worst, worst_f);
        SONDE_CHECK(worst <= -75.0);
    }
    return true;
}

SONDE_TEST(embedded_front_end_is_push_framing_invariant) {
    // Bit-exact output regardless of block framing (integer CIC, ordered
    // float ops), with the NCO active and inactive.
    for (double off : {0.0, 300000.0}) {
        const double fs = 960000.0;
        SceneParams p;
        p.rate = fs;
        p.offset_hz = off;
        p.seconds = 0.3;
        p.cn_db = 15.0;
        Rs41Scene scene(p);
        std::vector<float> buf(scene.total() * 2);
        scene.fill(buf.data(), scene.total());
        const Complex* in = reinterpret_cast<const Complex*>(buf.data());
        Channelizer a, b;
        a.configure(fs, off, 12500.0);
        b.configure(fs, off, 12500.0);
        std::vector<Complex> one, many;
        a.process(in, scene.total(), one);
        const size_t sizes[] = {16384, 4096, 1, 777, 3, 16384, 12345};
        size_t pos = 0, k = 0;
        while (pos < scene.total()) {
            const size_t n = std::min(sizes[k++ % 7], scene.total() - pos);
            b.process(in + pos, n, many);
            pos += n;
        }
        SONDE_CHECK(one.size() == many.size());
        for (size_t i = 0; i < one.size(); ++i) {
            SONDE_CHECK(one[i] == many[i]);
        }
    }
    return true;
}

// The int16 entry point (Int16CicMixer: the mix and the CIC as one integer
// band-pass FIR) against the float entry point on the same samples, at the
// lock-mode rates whose plan starts with a CIC it covers.
SONDE_TEST(embedded_int16_front_end_matches_float_front_end) {
    struct Case { double fs, off; };
    for (const Case c : {Case{250000.0, 10000.0}, Case{250000.0, 0.0},
                         Case{250000.0, -37000.0}, Case{240000.0, 61250.0},
                         Case{192000.0, 5000.0}}) {
        SceneParams p;
        p.rate = c.fs;
        p.offset_hz = c.off;
        p.seconds = 0.4;
        p.cn_db = 15.0;
        Rs41Scene scene(p);
        std::vector<float> buf(scene.total() * 2);
        scene.fill(buf.data(), scene.total());
        // Quantise to int16 at a modest level (as a radio delivers it), and
        // give the float path exactly the same values.
        std::vector<int16_t> q(buf.size());
        for (size_t i = 0; i < buf.size(); ++i) {
            q[i] = static_cast<int16_t>(std::lround(buf[i] * 6000.0f));
            buf[i] = static_cast<float>(q[i]) / 32768.0f;
        }
        Channelizer f, g;
        f.configure(c.fs, c.off, 12500.0);
        g.configure(c.fs, c.off, 12500.0);
        SONDE_CHECK(f.cicDecimation() > 1 && f.cicDecimation() <= 5);
        std::vector<Complex> a, b;
        f.process(reinterpret_cast<const Complex*>(buf.data()), scene.total(), a);
        g.processInt16(q.data(), scene.total(), b);
        SONDE_CHECK(a.size() == b.size());
        SONDE_CHECK(a.size() > 1000);
        // Same filter, same mix: the paths differ by the taps' int16 rounding
        // and by float rounding. Each path has its own float phasor (per
        // input sample there, per output here) whose step is rounded
        // separately, so the two outputs rotate against each other by
        // millihertz; compare what the demodulator consumes, the sample-to-
        // sample products, plus the magnitudes.
        double sig = 0.0, err = 0.0, mag_err = 0.0;
        for (size_t i = 200; i < a.size(); ++i) {
            const Complex da = a[i] * std::conj(a[i - 1]);
            const Complex db_ = b[i] * std::conj(b[i - 1]);
            sig += std::norm(da);
            err += std::norm(da - db_);
            const double m = std::abs(a[i]) - std::abs(b[i]);
            mag_err += m * m;
        }
        const double db = 10.0 * std::log10(err / sig);
        std::fprintf(stderr, "  fs %.0f off %.0f: int16 vs float front end %.1f dB\n", c.fs, c.off, db);
        SONDE_CHECK(db < -85.0);
        SONDE_CHECK(mag_err / static_cast<double>(a.size()) < 1e-10);
        SONDE_CHECK(db < -70.0);
    }
    return true;
}

SONDE_TEST(embedded_int16_front_end_is_push_framing_invariant) {
    const double fs = 250000.0, off = 10000.0;
    SceneParams p;
    p.rate = fs;
    p.offset_hz = off;
    p.seconds = 0.3;
    p.cn_db = 15.0;
    Rs41Scene scene(p);
    std::vector<float> buf(scene.total() * 2);
    scene.fill(buf.data(), scene.total());
    std::vector<int16_t> q(buf.size());
    for (size_t i = 0; i < buf.size(); ++i) {
        q[i] = static_cast<int16_t>(std::lround(buf[i] * 20000.0f));
    }
    Channelizer a, b;
    a.configure(fs, off, 12500.0);
    b.configure(fs, off, 12500.0);
    std::vector<Complex> one, many;
    a.processInt16(q.data(), scene.total(), one);
    const size_t sizes[] = {2048, 4096, 1, 777, 3, 19, 20, 21, 12345};
    size_t pos = 0, k = 0;
    while (pos < scene.total()) {
        const size_t n = std::min(sizes[k++ % 9], scene.total() - pos);
        b.processInt16(q.data() + 2 * pos, n, many);
        pos += n;
    }
    SONDE_CHECK(one.size() == many.size());
    for (size_t i = 0; i < one.size(); ++i) {
        SONDE_CHECK(one[i] == many[i]);
    }
    return true;
}

// A full-scale input must not overflow the integer sums (the shift is sized
// for it): the output of a full-scale tone at the channel centre has unit
// magnitude.
SONDE_TEST(embedded_int16_front_end_full_scale) {
    const double fs = 250000.0, off = 10000.0;
    const size_t n = 50000;
    std::vector<int16_t> q(2 * n);
    for (size_t i = 0; i < n; ++i) {
        const double ph = 2.0 * 3.14159265358979323846 * off * static_cast<double>(i) / fs;
        q[2 * i] = static_cast<int16_t>(std::lround(32767.0 * std::cos(ph)));
        q[2 * i + 1] = static_cast<int16_t>(std::lround(32767.0 * std::sin(ph)));
    }
    Channelizer c;
    c.configure(fs, off, 12500.0);
    std::vector<Complex> out;
    c.processInt16(q.data(), n, out);
    SONDE_CHECK(out.size() > 1000);
    for (size_t i = 200; i < out.size(); ++i) {
        SONDE_CHECK_NEAR(std::abs(out[i]), 1.0, 0.02);
    }
    return true;
}

SONDE_TEST(embedded_lock_mode_rates_decode_rs41) {
    // Lock mode: 225,001-300,000 S/s input, RS41 through sonde's Pipeline.
    for (double fs : {250000.0, 288000.0}) {
        SceneParams p;
        p.rate = fs;
        p.offset_hz = 50000.0;
        p.cn_db = 20.0;
        p.seconds = 4.5;
        p.seed = 9;
        Rs41Scene scene(p);
        sonde::Pipeline pl;
        pl.setDecodersEnabled(true, false);
        pl.setChannelBandwidthHz(25000.0);
        pl.setCenterFrequency(403e6 + p.offset_hz);
        size_t ok = 0;
        pl.setTelemetryCallback([&](const sonde::Telemetry& t) {
            ok += (t.crc_ok && t.position_epoch_complete) ? 1 : 0;
        });
        std::vector<float> buf(8192 * 2);
        for (;;) {
            const size_t n = scene.fill(buf.data(), 8192);
            if (n == 0) break;
            pl.pushIQFloat(reinterpret_cast<const Complex*>(buf.data()), n, fs, 403e6);
        }
        std::printf("  %.0f S/s: %zu/%zu frames, channel %.0f S/s\n", fs, ok,
                    scene.frames().size(), pl.channelRateHz());
        SONDE_CHECK(ok == scene.frames().size());
    }
    return true;
}

namespace {

struct ChainRun {
    std::vector<std::string> frames;
    uint64_t attempts = 0;
    uint64_t inspects = 0;
};

ChainRun runChain(const SceneParams& p, size_t push) {
    Rs41Scene scene(p);
    sonde::Pipeline pl;
    pl.setDecodersEnabled(true, false);
    pl.setChannelBandwidthHz(25000.0);
    pl.setCenterFrequency(403e6 + p.offset_hz);
    ChainRun r;
    pl.setTelemetryCallback([&](const sonde::Telemetry& t) { r.frames.push_back(t.raw_frame_hex); });
    pl.setStatsCallback([&](const sonde::DecoderStats& s) { r.attempts = s.frames_decoded; });
    const uint64_t before = sonde::rs41InspectCallsTotal();
    std::vector<float> buf(push * 2);
    for (;;) {
        const size_t n = scene.fill(buf.data(), push);
        if (n == 0) break;
        pl.pushIQFloat(reinterpret_cast<const Complex*>(buf.data()), n, p.rate, 403e6);
    }
    r.inspects = sonde::rs41InspectCallsTotal() - before;
    return r;
}

} // namespace

SONDE_TEST(embedded_trigger_registers_match_direct_correlation) {
    // The register trigger must give exactly the direct correlation's
    // answers: same syncs, same attempts, same frames, same inspections.
    const struct { double rate, cn; size_t push; } cases[] = {
        {960000.0, 9.0, 16384}, {960000.0, 25.0, 4096}, {288000.0, 8.5, 16384},
        {960000.0, 6.0, 16384}, {960000.0, 4.5, 4096}, {288000.0, 5.0, 4096}};
    for (const auto& c : cases) {
        SceneParams p;
        p.rate = c.rate;
        p.offset_hz = c.rate > 500000.0 ? 300000.0 : 50000.0;
        p.cn_db = c.cn;
        p.seconds = 8.5;
        p.seed = 21;
        sonde::rs41SetTriggerRegisters(false);
        const ChainRun direct = runChain(p, c.push);
        sonde::rs41SetTriggerRegisters(true);
        const ChainRun regs = runChain(p, c.push);
        std::printf("  %.0f S/s C/N %.1f push %zu: attempts %llu/%llu frames %zu/%zu inspects %llu/%llu\n",
                    c.rate, c.cn, c.push, static_cast<unsigned long long>(direct.attempts),
                    static_cast<unsigned long long>(regs.attempts), direct.frames.size(),
                    regs.frames.size(), static_cast<unsigned long long>(direct.inspects),
                    static_cast<unsigned long long>(regs.inspects));
        SONDE_CHECK(direct.attempts > 0);
        SONDE_CHECK(direct.attempts == regs.attempts);
        SONDE_CHECK(direct.inspects == regs.inspects);
        SONDE_CHECK(direct.frames == regs.frames);
    }
    return true;
}

#else

SONDE_TEST(embedded_dsp_skipped_in_reference_profile) {
    std::printf("  reference profile build: embedded DSP tests not applicable\n");
    return true;
}

#endif

int main() { return runAll(); }
