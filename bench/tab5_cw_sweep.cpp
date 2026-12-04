// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// CW sweep across the full input span, step <= 5 kHz, to compare the embedded
// front end point by point with the reference channelizer.
//
// Prints "offset_hz,gain_db" for a CW stepped across the whole input span
// relative to a channel at +300 kHz (or the passband centre for low rates).
// Built against the reference library (tab5_cw_sweep) and the embedded twin
// (tab5_cw_sweep_embedded), so the two outputs can be compared point by point.
//
//   tab5_cw_sweep RATE [CUTOFF_HZ] [STEP_HZ]

#include "channelizer.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

using sonde::Channelizer;
using sonde::Complex;

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s RATE [CUTOFF_HZ] [STEP_HZ]\n", argv[0]);
        return 2;
    }
    const double fs = std::atof(argv[1]);
    const double cutoff = argc > 2 ? std::atof(argv[2]) : 12500.0;
    const double step = argc > 3 ? std::atof(argv[3]) : 5000.0;
    const double off = fs > 500000.0 ? 300000.0 : 0.0;
    const size_t n = static_cast<size_t>(fs * 0.06);
    std::vector<Complex> in(n), out;
    for (double rel = -fs / 2.0; rel < fs / 2.0; rel += step) {
        double f = off + rel;
        while (f >= fs / 2.0) f -= fs;
        while (f < -fs / 2.0) f += fs;
        for (size_t i = 0; i < n; ++i) {
            const double ph = 2.0 * M_PI * f * static_cast<double>(i) / fs;
            in[i] = Complex(static_cast<float>(0.5 * std::cos(ph)),
                            static_cast<float>(0.5 * std::sin(ph)));
        }
        Channelizer ch;
        ch.configure(fs, off, cutoff);
        out.clear();
        ch.process(in.data(), n, out);
        double acc = 0.0;
        size_t cnt = 0;
        for (size_t i = out.size() / 3; i < out.size(); ++i, ++cnt) acc += std::norm(out[i]);
        const double g = cnt ? std::sqrt(acc / static_cast<double>(cnt)) / 0.5 : 0.0;
        std::printf("%.0f,%.2f\n", rel, 20.0 * std::log10(std::max(g, 1e-15)));
    }
    return 0;
}
