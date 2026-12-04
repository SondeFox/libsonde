// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party development benchmark.
//
// Packet yield of the AFSK lanes against noise, on synthetic 250 kS/s IQ
// (the ESP32-S3 tracker's input rate):
//
//   kotlin-arith   the lanes' IQ front end fed the input directly: the Kotlin
//                  chain's arithmetic (boxcar to 25 / 50 kHz, discriminator,
//                  correlators), i.e. what the phone apps decode today
//   pipeline 25k   this build's Pipeline with a 25 kHz channel
//   pipeline 48k   this build's Pipeline with the default 48 kHz channel
//
// 300 packets per point, each its own burst after an idle gap, one noise
// seed. White noise of standard deviation sigma per I/Q component on a
// carrier of amplitude 0.5; C/N is quoted in a 25 kHz bandwidth. Synthetic
// and single-seed: a comparison between paths, not a sensitivity figure.

#include "afsk_lanes.h"
#include "afsk_signal.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace sonde;
using sonde::test::afsk_signal::generate;
using Complex = std::complex<float>;

namespace {

constexpr int kPackets = 300;
constexpr int kRate = 250000;

std::vector<std::vector<uint8_t>> packets(bool c50_kind) {
    std::vector<std::vector<uint8_t>> bursts;
    uint32_t rng = 5;
    for (int i = 0; i < kPackets; ++i) {
        // Built in a fixed array and copied once: the sizes are then plain
        // to the compiler (assigning a list to an empty std::vector makes
        // GCC 13 at -O3 warn of a null pointer inside libstdc++, -Wnonnull).
        std::array<uint8_t, 14> p{};
        size_t n = 0;
        if (c50_kind) {
            // Unlisted ids: checksum-verified and counted, never folded.
            p[n++] = 0x00;
            p[n++] = 0xFF;
            p[n++] = static_cast<uint8_t>(0x20 + i % 16);
            for (int k = 0; k < 4; ++k) {
                rng = rng * 1664525u + 1013904223u;
                p[n++] = static_cast<uint8_t>(rng >> 24);
            }
            const uint16_t c = c50::FrameDecoder::checksum(&p[2]);
            p[n++] = static_cast<uint8_t>(c >> 8);
            p[n++] = static_cast<uint8_t>(c);
        } else {
            p[n++] = 0x01;   // PTU
            p[n++] = 0x01;
            for (int k = 0; k < 10; ++k) {
                rng = rng * 1664525u + 1013904223u;
                p[n++] = static_cast<uint8_t>(rng >> 24);
            }
            const uint16_t c = imet::FrameDecoder::crc16(p.data(), 12);
            p[n++] = static_cast<uint8_t>(c >> 8);
            p[n++] = static_cast<uint8_t>(c);
        }
        bursts.emplace_back(p.begin(), p.begin() + n);
    }
    return bursts;
}

uint64_t okCount(const AfskLanes::Counters& c, bool c50_kind) {
    return c50_kind ? c.c50_packets_ok : c.imet_packets_ok;
}

uint64_t viaLanesIq(const std::vector<Complex>& iq, bool c50_kind) {
    AfskLanes lanes;
    for (size_t off = 0; off < iq.size(); off += 4096) {
        lanes.pushChannelIq(iq.data() + off, std::min<size_t>(4096, iq.size() - off), kRate);
    }
    return okCount(lanes.counters(), c50_kind);
}

// The whole chain: this build's channelizer, discriminator and MultiDemod.
uint64_t viaPipeline(const std::vector<Complex>& iq, double bw, bool c50_kind) {
    Pipeline pipe;
    pipe.setCenterFrequency(403e6);
    pipe.setChannelBandwidthHz(bw);
    pipe.setDecodersEnabled(false, false, true);
    for (size_t off = 0; off < iq.size(); off += 4096) {
        pipe.pushIQFloat(iq.data() + off, std::min<size_t>(4096, iq.size() - off), kRate, 0.0);
    }
    const AfskLanes* lanes = pipe.afskLanes();
    return lanes ? okCount(lanes->counters(), c50_kind) : 0;
}

} // namespace

int main() {
    std::printf("numeric profile: %s; %d packets per point, %d S/s input\n",
                SONDE_EMBEDDED ? "embedded" : "reference", kPackets, kRate);
    for (int kind = 0; kind < 2; ++kind) {
        const bool c50_kind = kind == 1;
        std::printf("\n%s\n  sigma  C/N(25k)  kotlin-arith  pipeline 25k  pipeline 48k\n",
                    c50_kind ? "SRS-C50 (2392 baud, 2907 / 4710 Hz)" : "iMet (1200 baud)");
        for (int sigma_milli : {150, 250, 300, 350, 400, 450, 500}) {
            const auto bursts = packets(c50_kind);
            const auto iq = c50_kind
                ? generate(kRate, 2392000, 2907000, 4710000, 3000, 350, 500,
                           sigma_milli * 1000, 77, 160, 60, 40, bursts)
                : generate(kRate, 1200000, 1200000, 2200000, 3000, 350, 500,
                           sigma_milli * 1000, 77, 80, 60, 40, bursts);
            const double sigma = sigma_milli / 1000.0;
            const double cn_db =
                10.0 * std::log10(0.25 / (2.0 * sigma * sigma) * (kRate / 25000.0));
            std::printf("  %.2f   %5.1f dB   %12llu  %12llu  %12llu\n", sigma, cn_db,
                        static_cast<unsigned long long>(viaLanesIq(iq, c50_kind)),
                        static_cast<unsigned long long>(viaPipeline(iq, 25000.0, c50_kind)),
                        static_cast<unsigned long long>(viaPipeline(iq, 48000.0, c50_kind)));
        }
    }
    return 0;
}
