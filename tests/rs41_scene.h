// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Scenes: rate, offset, constant in-channel C/N; strong, marginal and
// noise-only. CU8 convention (x - 127.4) / 128. Frames from
// rs41_frame_builder.h.
//
// Deterministic streaming RS41 scene for the Tab5 DSP tests: a GFSK (BT 0.5,
// +/-2.4 kHz) carrier at `offset_hz` sending one standard frame per second
// (random idle bits in between) at a slightly offset symbol clock, plus
// complex white Gaussian noise scaled to a constant carrier-to-noise ratio
// measured in `cn_bandwidth_hz`, optionally round-tripped through the CU8
// quantizer the Tab5 front end sees. Samples are produced in blocks so long
// scenes need no large buffers.

#ifndef SONDE_TEST_RS41_SCENE_H
#define SONDE_TEST_RS41_SCENE_H

#include "rs41_frame_builder.h"
#include "rs41_protocol.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

namespace sonde::test {

struct SceneParams {
    double rate = 960000.0;
    double offset_hz = 300000.0;
    double cn_db = 25.0;           // in-channel C/N; ignored when !signal
    bool   signal = true;          // false = noise only
    bool   noise = true;           // false = clean carrier
    double seconds = 10.0;
    uint64_t seed = 1;
    double clock_ppm = 40.0;       // transmitter symbol-clock offset
    double cn_bandwidth_hz = 25000.0;
    double total_rms = 0.25;       // per-component RMS of signal + noise
    bool   cu8 = true;             // round-trip through (x - 127.4) / 128
    double frame_offset_s = 0.3;
    double deviation_hz = 2400.0;
    std::string serial = "S1234567";
};

struct SceneFrame {
    uint16_t counter = 0;
    size_t start_symbol = 0;
};

class Rs41Scene {
public:
    explicit Rs41Scene(const SceneParams& p) : p_(p), rng_(p.seed * 0x9E3779B97F4A7C15ull + 1) {
        baud_ = static_cast<double>(rs41::kBaudRate) * (1.0 + p.clock_ppm * 1e-6);
        total_ = static_cast<size_t>(std::llround(p.seconds * p.rate));
        const size_t nsym = static_cast<size_t>(std::ceil(p.seconds * baud_)) + 64;
        bits_.resize(nsym);
        for (auto& b : bits_) b = static_cast<int8_t>(next() & 1u);
        if (p.signal) {
            for (int k = 0;; ++k) {
                const size_t start = static_cast<size_t>(
                    std::llround((p.frame_offset_s + k) * baud_));
                if (start + rs41::kNDataLen * 8u > nsym - 8) break;
                RS41Input in;
                in.serial = p.serial;
                in.frame_counter = static_cast<uint16_t>(1000 + k);
                in.lat_deg = 50.0 + 0.001 * k;
                in.lon_deg = 8.0 + 0.0015 * k;
                in.alt_meters = 20000.0 - 5.0 * k;
                uint8_t frame[rs41::kNDataLen];
                buildRS41Frame(in, frame);
                for (size_t i = 0; i < rs41::kNDataLen * 8u; ++i) {
                    bits_[start + i] = static_cast<int8_t>((frame[i / 8] >> (i % 8)) & 1u);
                }
                frames_.push_back({in.frame_counter, start});
            }
        }
        // Gaussian-filtered rectangular pulse, tabulated over [-2, +3) symbols.
        const double sigma = std::sqrt(std::log(2.0)) / (2.0 * M_PI * 0.5);
        pulse_.resize(kPulseSpan * kPulseRes + 1);
        for (size_t i = 0; i < pulse_.size(); ++i) {
            const double u = static_cast<double>(i) / kPulseRes - 2.0; // symbol units
            // Integral of the Gaussian over the symbol interval [0, 1).
            const double a = (u - 0.0) / (sigma * std::sqrt(2.0));
            const double b = (u - 1.0) / (sigma * std::sqrt(2.0));
            pulse_[i] = 0.5 * (std::erf(a) - std::erf(b));
        }
        if (!p.signal) {
            amp_ = 0.0;
            sigma_ = p.total_rms;
        } else if (!p.noise) {
            amp_ = p.total_rms * std::sqrt(2.0);
            sigma_ = 0.0;
        } else {
            const double cn = std::pow(10.0, p.cn_db / 10.0);
            const double s_over_a = std::sqrt(p.rate / (2.0 * p.cn_bandwidth_hz * cn));
            amp_ = p.total_rms / std::sqrt(0.5 + s_over_a * s_over_a);
            sigma_ = amp_ * s_over_a;
        }
    }

    size_t total() const { return total_; }
    size_t produced() const { return pos_; }
    const std::vector<SceneFrame>& frames() const { return frames_; }
    double amplitude() const { return amp_; }

    // Fill up to n complex samples (interleaved float I,Q). Returns count.
    size_t fill(float* iq, size_t n) {
        n = std::min(n, total_ - pos_);
        const double dev = 2.0 * M_PI * p_.deviation_hz / p_.rate;
        const double off = 2.0 * M_PI * p_.offset_hz / p_.rate;
        for (size_t i = 0; i < n; ++i, ++pos_) {
            const double u = static_cast<double>(pos_) / p_.rate * baud_;
            const long k0 = static_cast<long>(std::floor(u));
            double g = 0.0;
            for (long k = k0 - 2; k <= k0 + 2; ++k) {
                if (k < 0 || static_cast<size_t>(k) >= bits_.size()) continue;
                const double x = (u - static_cast<double>(k) + 2.0) * kPulseRes;
                if (x < 0.0 || x >= static_cast<double>(pulse_.size() - 1)) continue;
                const size_t xi = static_cast<size_t>(x);
                const double fr = x - static_cast<double>(xi);
                const double pv = pulse_[xi] + (pulse_[xi + 1] - pulse_[xi]) * fr;
                g += (bits_[static_cast<size_t>(k)] ? 1.0 : -1.0) * pv;
            }
            phase_ += off + dev * g;
            if (phase_ > M_PI) phase_ -= 2.0 * M_PI;
            if (phase_ < -M_PI) phase_ += 2.0 * M_PI;
            double re = amp_ * std::cos(phase_);
            double im = amp_ * std::sin(phase_);
            if (sigma_ > 0.0) {
                double g1, g2;
                gauss(g1, g2);
                re += sigma_ * g1;
                im += sigma_ * g2;
            }
            if (p_.cu8) {
                re = quant(re);
                im = quant(im);
            }
            iq[2 * i] = static_cast<float>(re);
            iq[2 * i + 1] = static_cast<float>(im);
        }
        return n;
    }

private:
    static constexpr size_t kPulseRes = 64;
    static constexpr size_t kPulseSpan = 5;

    static double quant(double x) {
        double u = std::nearbyint(x * 128.0 + 127.4);
        u = std::min(255.0, std::max(0.0, u));
        return static_cast<double>((static_cast<float>(u) - 127.4f) / 128.0f);
    }
    uint64_t next() {  // splitmix64
        uint64_t z = (rng_ += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double uniform() {  // (0, 1]
        return (static_cast<double>(next() >> 11) + 1.0) * (1.0 / 9007199254740992.0);
    }
    void gauss(double& a, double& b) {
        const double r = std::sqrt(-2.0 * std::log(uniform()));
        const double t = 2.0 * M_PI * uniform();
        a = r * std::cos(t);
        b = r * std::sin(t);
    }

    SceneParams p_;
    uint64_t rng_;
    double baud_ = 4800.0;
    size_t total_ = 0;
    size_t pos_ = 0;
    double phase_ = 0.0;
    double amp_ = 0.0;
    double sigma_ = 0.0;
    std::vector<int8_t> bits_;
    std::vector<double> pulse_;
    std::vector<SceneFrame> frames_;
};

} // namespace sonde::test

#endif // SONDE_TEST_RS41_SCENE_H
