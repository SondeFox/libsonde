// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// scan_bench — measures what a band-scanner would actually cost.
//
// The open question for FFT-directed multi-chain scanning: the decoder lanes
// run at the ~96 kHz CHANNEL rate and so cost the same regardless of SDR rate,
// but the Channelizer front end (NCO + first decimation stage) runs at the FULL
// input rate. At 6 MSPS that term is 24x its 250 kHz value, and it is paid PER
// CHAIN. This measures both terms separately, on real hardware, so the design
// decision rests on numbers rather than extrapolation.
//
// Reports ns per input sample and % of ONE core needed to keep up in real time
// (i.e. cost_per_second_of_signal / 1 second).
//
//   scan_bench [seconds_of_signal_per_case]

#include "channelizer.h"
#include "context.h"
#include "pipeline.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <random>
#include <vector>

using namespace sonde;
using Clock = std::chrono::steady_clock;

namespace {

// A noise-like IQ block: worst case for any early-out, and representative of a
// band with no strong carrier hogging the AGC.
std::vector<Complex> makeIq(size_t n, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> g(0.0f, 0.2f);
    std::vector<Complex> v(n);
    for (size_t i = 0; i < n; ++i) v[i] = Complex(g(rng), g(rng));
    return v;
}

double secondsOf(const std::function<void()>& f) {
    const auto t0 = Clock::now();
    f();
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

// Cost of the channelizer front end alone (the term that scales with SDR rate).
void benchChannelizer(double rate, double signalSeconds, double offsetHz) {
    const size_t block = 65536;
    auto iq = makeIq(block, 1234);
    const size_t blocks =
        static_cast<size_t>(std::llround(rate * signalSeconds / block));
    Channelizer ch;
    ch.configure(rate, offsetHz, 12000.0 / 2.0);
    std::vector<Complex> out;
    out.reserve(block);

    const double sec = secondsOf([&] {
        for (size_t b = 0; b < blocks; ++b) {
            out.clear();
            ch.process(iq.data(), iq.size(), out);
        }
    });
    const double samples = static_cast<double>(blocks) * block;
    const double nsPer = sec / samples * 1e9;
    const double coreFrac = sec / signalSeconds;
    std::printf("  channelizer  %7.3f MSPS  %6.2f ns/sample  %6.1f%% of a core"
                "   (per chain)\n", rate / 1e6, nsPer, coreFrac * 100.0);
}

// Cost of a WHOLE chain: channelizer + FM discriminator + all decoder lanes.
// The delta against benchChannelizer is the rate-independent decode term.
void benchFullChain(double rate, double signalSeconds) {
    const size_t block = 65536;
    auto iq = makeIq(block, 99);
    const size_t blocks =
        static_cast<size_t>(std::llround(rate * signalSeconds / block));
    Pipeline pipe;
    pipe.setDecodersEnabled(true, true);   // every type: what a probe chain runs
    pipe.setCenterFrequency(403.0e6);
    pipe.setChannelBandwidthHz(12000.0);

    const double sec = secondsOf([&] {
        for (size_t b = 0; b < blocks; ++b)
            pipe.pushIQFloat(iq.data(), iq.size(), rate, 403.0e6);
    });
    const double coreFrac = sec / signalSeconds;
    std::printf("  full chain   %7.3f MSPS  %31s%6.1f%% of a core"
                "   (per chain)\n", rate / 1e6, "", coreFrac * 100.0);
}

} // namespace

int main(int argc, char** argv) {
    const double sig = (argc > 1) ? std::atof(argv[1]) : 2.0;
    std::printf("scan_bench: %.1f s of signal per case; %% = fraction of ONE core "
                "to keep up in real time\n\n", sig);

    std::printf("[1] Channelizer front end alone (scales with SDR rate):\n");
    for (double r : {250e3, 2.4e6, 3.0e6, 6.0e6})
        benchChannelizer(r, sig, 300e3);   // offset != 0: NCO active, the real case

    std::printf("\n[2] Full chain = channelizer + FM demod + all decoder lanes:\n");
    for (double r : {250e3, 2.4e6, 3.0e6, 6.0e6})
        benchFullChain(r, sig);

    std::printf("\n[3] Multi-chain projection at 6 MSPS (K independent chains):\n");
    {
        const double one = [&] {
            const size_t block = 65536;
            auto iq = makeIq(block, 7);
            const size_t blocks = static_cast<size_t>(std::llround(6.0e6 * sig / block));
            Pipeline pipe;
            pipe.setDecodersEnabled(true, true);
            pipe.setCenterFrequency(403.0e6);
            pipe.setChannelBandwidthHz(12000.0);
            return secondsOf([&] {
                for (size_t b = 0; b < blocks; ++b)
                    pipe.pushIQFloat(iq.data(), iq.size(), 6.0e6, 403.0e6);
            }) / sig;
        }();
        for (int k : {1, 2, 4, 8})
            std::printf("  K=%d chains -> %5.1f%% of a core  (%s)\n", k, one * k * 100.0,
                        one * k > 1.0 ? "EXCEEDS one core" :
                        one * k > 0.5 ? "heavy for a phone" : "affordable");
    }
    std::printf("\n[4] Multi-chain MEASURED at 6 MSPS via Context::setScanTargets\n"
                "    (K real chains, one shared IQ push, distinct in-band offsets):\n");
    {
        const size_t block = 65536;
        auto iq = makeIq(block, 42);
        const size_t blocks =
            static_cast<size_t>(std::llround(6.0e6 * sig / block));
        for (int k : {1, 2, 4, 6}) {
            Config cfg;
            cfg.use_worker_thread = false;   // measure DSP on this thread
            cfg.input_sample_rate = 6.0e6;
            cfg.center_frequency_hz = 403.0e6;
            cfg.enable_all_decoders = true;
            Context ctx(cfg);
            ctx.setChannelBandwidth(12000.0);
            std::vector<double> targets;
            for (int i = 0; i < k; ++i)
                targets.push_back(403.0e6 - 1.5e6 + i * (3.0e6 / k));
            ctx.setScanTargets(targets.data(), targets.size());
            const double coreFrac = secondsOf([&] {
                for (size_t b = 0; b < blocks; ++b)
                    ctx.pushIQFloat(reinterpret_cast<const float*>(iq.data()),
                                    block, 6.0e6, 403.0e6);
            }) / sig;
            std::printf("  K=%d chains -> %5.1f%% of a core  (measured)\n",
                        k, coreFrac * 100.0);
        }
    }
    std::printf("\nNote: a phone core is typically 2-3x slower per-thread than a "
                "desktop core — scale accordingly if this ran on the host.\n");
    return 0;
}
