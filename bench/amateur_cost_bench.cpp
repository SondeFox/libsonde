// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Host cost of the Horus
// Binary and openSTRATOkit RTTY lanes per input sample, fed the way the
// ESP32-S3 tracker feeds libsonde (250 kS/s int16 IQ, 25 kHz channel), on a
// signal each lane is locked to (its busiest state), and the memory each lane
// allocates at that channel rate. Run it in both numeric profiles.

#include "amateur_demod.h"
#include "amateur_lanes.h"
#include "amateur_signal.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

using namespace sonde;
using namespace sonde::test;
using Complex = std::complex<float>;

namespace {

double nowNs() {
    return std::chrono::duration<double, std::nano>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::vector<int16_t> toInt16(const std::vector<Complex>& iq) {
    std::vector<int16_t> out(iq.size() * 2);
    for (size_t i = 0; i < iq.size(); ++i) {
        out[2 * i] = static_cast<int16_t>(iq[i].real() * 16384.0f);
        out[2 * i + 1] = static_cast<int16_t>(iq[i].imag() * 16384.0f);
    }
    return out;
}

struct Set {
    const char* name;
    bool rs41, fsk, afsk, horus, rtty;
};

double chainNsPerInput(const std::vector<int16_t>& iq16, double rate, const Set& s, int repeats,
                       int* frames) {
    const size_t n = iq16.size() / 2;
    double best = 1e30;
    for (int r = 0; r < repeats; ++r) {
        Pipeline pipe;
        pipe.setCenterFrequency(434.2e6);
        pipe.setChannelBandwidthHz(25000.0);
        pipe.setDecodersEnabled(s.rs41, s.fsk, s.afsk);
        pipe.setAmateurEnabled(s.horus, s.rtty);
        int count = 0;
        pipe.setTelemetryCallback([&count](const Telemetry&) { ++count; });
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

void run(const char* what, bool horus_signal, const std::vector<int16_t>& iq16, int want_frames) {
    const double rate = 250000.0;
    std::printf("\nwhole chain on a %s signal, %.0f kS/s int16 IQ, 25 kHz channel, %zu samples "
                "(ns per INPUT sample)\n", what, rate / 1e3, iq16.size() / 2);
    const Set sets[] = {
        {"RS41", true, false, false, false, false},
        {"RS41 + Horus", true, false, false, true, false},
        {"RS41 + RTTY", true, false, false, false, true},
        {"RS41 + Horus + RTTY", true, false, false, true, true},
        {"Horus + RTTY only", false, false, false, true, true},
        {"RS41 + AFSK (iMet, C50)", true, false, true, false, false},
        {"RS41 + DFM/M10/M20", true, true, false, false, false},
        {"everything", true, true, true, true, true},
    };
    double base = 0.0;
    for (const Set& s : sets) {
        int frames = 0;
        const double ns = chainNsPerInput(iq16, rate, s, 7, &frames);
        if (base == 0.0) base = ns;
        std::printf("  %-26s %7.2f ns  (%+.2f ns, %.2fx RS41-only)  frames %d%s\n", s.name, ns,
                    ns - base, ns / base, frames,
                    (horus_signal ? s.horus : s.rtty) && frames < want_frames ? "  <-- FEWER THAN SENT" : "");
    }
}

} // namespace

int main() {
    std::printf("numeric profile: %s\n", SONDE_EMBEDDED ? "embedded" : "reference");

    // Six Horus V1 packets, then four RTTY sentences.
    std::vector<std::string> packets(6, "3A1900123A1C11E635422A1C864169000005169D580D");
    const std::vector<int> horus_levels = amateur_signal::horusLevels(packets, 220, 40, 60);
    const auto horus = amateur_signal::generate(
        250000, 100000, {1000000, 1270000, 1540000, 1810000}, horus_levels, 500, 100000, 7);
    std::vector<std::string> sentences(
        4, "$$$$TEST1,42,12:34:56,50.123456,14.654321,1234,4.10,-12.5,55,9*AD00");
    const std::vector<int> rtty_levels = amateur_signal::rttyLevels(sentences, 300, 210, 90);
    const auto rtty = amateur_signal::generate(250000, 300000, {1195000, 1805000}, rtty_levels,
                                               500, 100000, 8);
    run("Horus", true, toInt16(horus), 6);
    // One sentence repeated; the repeats are more than two seconds apart,
    // so the receiver publishes each of them.
    run("RTTY", false, toInt16(rtty), 4);

    // What the lanes allocate, from the rates they run at.
    for (double channel : {50000.0, 48000.0, 96000.0, 83333.3}) {
        AmateurLanes lanes(true, true);
        std::vector<Complex> zeros(64);
        lanes.pushChannelIq(zeros.data(), zeros.size(), channel);
        const double h = lanes.horus()->coreRateHz(), r = lanes.rtty()->coreRateHz();
        const size_t real = sizeof(amateur::Real);
        const size_t horus_bytes = 5 * amateur::HorusReceiver::kFftSize * real +
                                   8 * static_cast<size_t>(h / 100.0 + 0.5) * real +
                                   sizeof(amateur::HorusReceiver);
        int fft = 256;
        while (fft < 8192 && r / fft > 12.5) fft *= 2;
        size_t framer = 64;
        while (static_cast<double>(framer) < (8.8 * 1.015 + 1.0) * r / 300.0 + 2) framer *= 2;
        // History, the locator's four float buffers and its byte per bin,
        // the tone correlators' rings, the framers' histories.
        const size_t rtty_bytes = 2 * static_cast<size_t>(r + 0.5) * real + 4 * static_cast<size_t>(fft) * real +
                                  static_cast<size_t>(fft) +
                                  4 * static_cast<size_t>(r / 300.0 + 0.5) * real + 2 * framer * real +
                                  sizeof(amateur::RttyReceiver);
        std::printf("\nchannel %.0f Hz: Horus runs at %.0f Hz, about %zu kB; RTTY at %.0f Hz "
                    "(FFT %d), about %zu kB (%zu kB of it the one-second history)\n",
                    channel, h, (horus_bytes + 512) / 1024, r, fft, (rtty_bytes + 512) / 1024,
                    (2 * static_cast<size_t>(r + 0.5) * real + 512) / 1024);
    }
    return 0;
}
