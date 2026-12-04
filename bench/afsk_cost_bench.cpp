// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party development benchmark.
//
// Host cost of the AFSK lanes (iMet-1/iMet-4, SRS-C50), per input sample.
//
// The input is what the ESP32-S3 tracker pushes: 250 kS/s int16 IQ, 25 kHz
// channel (50 kS/s demodulator in the embedded profile). Two measurements:
//
//  1. Whole chain, Pipeline::pushIQInt16, by decoder set: the difference
//     between "RS41" and "RS41 + AFSK" is what the lanes add to a chain.
//  2. The demodulators alone on the channel-rate discriminator audio (and on
//     the channel IQ, the reference profile's front end), per channel sample.
//
// Wall-clock nanoseconds on the build host, minimum of several repeats; run
// it in an embedded-profile build (or the *_embedded twin) for the embedded
// numbers. The device cost is not measured here.

#include "afsk_demod.h"
#include "afsk_signal.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

using namespace sonde;
using sonde::test::afsk_signal::generate;
using Complex = std::complex<float>;

namespace {

double nowNs() {
    return std::chrono::duration<double, std::nano>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct CountSink final : afsk::BitSink {
    uint64_t bits = 0;
    void onBit(bool) override { ++bits; }
};

// A realistic byte stream (the cost barely depends on the data).
std::vector<std::vector<uint8_t>> payload() {
    std::vector<uint8_t> bytes;
    for (int i = 0; i < 400; ++i) bytes.push_back(static_cast<uint8_t>(i * 37 + 11));
    return {bytes};
}

double chainNsPerInput(const std::vector<int16_t>& iq16, double rate, bool rs41,
                       bool fsk, bool afsk_on, int repeats, int* frames) {
    const size_t n = iq16.size() / 2;
    double best = 1e30;
    for (int r = 0; r < repeats; ++r) {
        Pipeline pipe;
        pipe.setCenterFrequency(403e6);
        pipe.setChannelBandwidthHz(25000.0);
        pipe.setDecodersEnabled(rs41, fsk, afsk_on);
        int count = 0;
        pipe.setTelemetryCallback([&count](const Telemetry&) { ++count; });
        // Warm-up block: filter design and lane setup are not sample cost.
        pipe.pushIQInt16(iq16.data(), 4096, rate, 0.0);
        const double t0 = nowNs();
        for (size_t off = 4096; off < n; off += 4096) {
            pipe.pushIQInt16(iq16.data() + 2 * off, std::min<size_t>(4096, n - off), rate, 0.0);
        }
        best = std::min(best, (nowNs() - t0) / static_cast<double>(n - 4096));
        if (frames) *frames = count;
    }
    return best;
}

template <typename Push>
double demodNsPerSample(size_t n, int repeats, Push push) {
    double best = 1e30;
    for (int r = 0; r < repeats; ++r) {
        const double t0 = nowNs();
        push();
        best = std::min(best, (nowNs() - t0) / static_cast<double>(n));
    }
    return best;
}

} // namespace

int main() {
    std::printf("numeric profile: %s\n", SONDE_EMBEDDED ? "embedded" : "reference");
    const int kRepeats = 7;

    // --- 1. whole chain at the tracker's input format ----------------------
    {
        const double rate = 250000.0;
        const auto iq = generate(250000, 1200000, 1200000, 2200000, 3000, 350, 500, 40000,
                                 9, 80, 0, 40, payload());
        std::vector<int16_t> iq16(iq.size() * 2);
        for (size_t i = 0; i < iq.size(); ++i) {
            iq16[2 * i] = static_cast<int16_t>(iq[i].real() * 16384.0f);
            iq16[2 * i + 1] = static_cast<int16_t>(iq[i].imag() * 16384.0f);
        }
        std::printf("\nwhole chain, %.0f kS/s int16 IQ, 25 kHz channel, %zu samples "
                    "(ns per INPUT sample)\n", rate / 1e3, iq.size());
        struct Set { const char* name; bool rs41, fsk, afsk_on; };
        const Set sets[] = {
            {"RS41", true, false, false},
            {"RS41 + AFSK (iMet, C50)", true, false, true},
            {"AFSK only", false, false, true},
            {"RS41 + DFM/M10/M20", true, true, false},
            {"RS41 + DFM/M10/M20 + AFSK", true, true, true},
        };
        double base = 0.0;
        for (const Set& s : sets) {
            const double ns = chainNsPerInput(iq16, rate, s.rs41, s.fsk, s.afsk_on, kRepeats,
                                              nullptr);
            if (base == 0.0) base = ns;
            std::printf("  %-28s %7.2f ns  (%.2fx RS41-only)\n", s.name, ns, ns / base);
        }
    }

    // --- 2. demodulators alone, at channel rates ---------------------------
    std::printf("\ndemodulators alone (ns per CHANNEL sample; divide by the channel "
                "decimation for input samples)\n");
    for (int rate : {50000, 48000, 96000}) {
        const auto imet_iq = generate(rate, 1200000, 1200000, 2200000, 3000, 350, 500,
                                      20000, 3, 80, 0, 40, payload());
        const auto c50_iq = generate(rate, 2392000, 2907000, 4710000, 3000, 350, 500,
                                     20000, 4, 80, 0, 40, payload());
        const auto imet_audio = sonde::test::afsk_signal::discriminate(imet_iq);
        const auto c50_audio = sonde::test::afsk_signal::discriminate(c50_iq);
        CountSink sink;
        const double imet_a = demodNsPerSample(imet_audio.size(), kRepeats, [&] {
            afsk::Demod d(afsk::kImetParams);
            d.pushAudio(imet_audio.data(), imet_audio.size(), rate, sink);
        });
        const double c50_a = demodNsPerSample(c50_audio.size(), kRepeats, [&] {
            afsk::Demod d(afsk::kC50Params);
            d.pushAudio(c50_audio.data(), c50_audio.size(), rate, sink);
        });
        const double imet_i = demodNsPerSample(imet_iq.size(), kRepeats, [&] {
            afsk::Demod d(afsk::kImetParams);
            d.pushIq(imet_iq.data(), imet_iq.size(), rate, sink);
        });
        const double c50_i = demodNsPerSample(c50_iq.size(), kRepeats, [&] {
            afsk::Demod d(afsk::kC50Params);
            d.pushIq(c50_iq.data(), c50_iq.size(), rate, sink);
        });
        std::printf("  %5d Hz  audio front end: iMet %5.2f  C50 %5.2f  both %5.2f   |   "
                    "IQ front end: iMet %6.2f  C50 %6.2f  both %6.2f\n",
                    rate, imet_a, c50_a, imet_a + c50_a, imet_i, c50_i, imet_i + c50_i);
    }
    return 0;
}
