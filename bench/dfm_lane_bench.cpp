// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// dfm_lane_bench — DFM lane equivalence and cost oracle for the numeric
// profiles. Build it in BOTH profiles (default = reference; configure with
// -DSONDE_NUMERIC_PROFILE=embedded for the embedded lanes) and diff the
// outputs: every decoded DFM record is printed as one deterministic line.
//
//   dfm_lane_bench fixtures            # the three checked-in DFM captures
//   dfm_lane_bench sweep [rate] [push] # synthetic DFM, C/N sweep, frame counts
//   dfm_lane_bench cost [seconds]      # ns per demod sample, lanes only
//
// The sweep scene is a synthetic DFM (frame builder pinned against the
// decoder by test_other_sondes.cpp), FM-modulated with a smoothed chip
// stream, at a fixed tone offset, plus complex AWGN at the INPUT rate. C/N is
// quoted in a 10 kHz reference bandwidth. Fixed seeds: deterministic.

#include "dfm_frame_builder.h"
#include "multi_demod.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

using namespace sonde;
using namespace sonde::test;

namespace {

std::vector<int16_t> loadI16(const char* name) {
    std::string path = std::string(SONDE_TESTDATA_DIR "/") + name;
    std::vector<int16_t> raw;
    FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) return raw;
    int16_t buf[8192];
    size_t got;
    while ((got = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got);
    }
    std::fclose(f);
    return raw;
}

// `slot` = stream position at the end of the push that emitted the record,
// in DFM frame slots (560 chips): frames decoded by both profiles match by
// position, independent of their (possibly different) received bits.
void printRecord(const char* tag, int idx, double slot, const Telemetry& t) {
    std::printf("%s #%d slot=%.2f type=%d ser=%s conf=%d sub=%s lat=%.7f "
                "lon=%.7f alt=%.2f ts=%" PRId64 " sats=%d epoch=%d T=%.3f "
                "batt=%.3f hex=%s\n",
                tag, idx, slot, static_cast<int>(t.type), t.serial.c_str(),
                t.serial_confirmed ? 1 : 0, t.subtype.c_str(), t.latitude_deg,
                t.longitude_deg, t.altitude_meters, t.timestamp_utc_ms, t.sats,
                t.position_epoch_complete ? 1 : 0, t.temperature_c,
                static_cast<double>(t.battery_v), t.raw_frame_hex.c_str());
}

double nowSec() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

int runFixtures(size_t push) {
    // 1) 96 kHz FM-discriminator audio straight into MultiDemod.
    {
        const auto raw = loadI16("dfm_real_fm96k_i16.bin");
        std::vector<float> audio(raw.size());
        for (size_t i = 0; i < raw.size(); ++i) audio[i] = raw[i] / 10000.0f;
        MultiDemod demod;
        int n = 0;
        size_t pos = 0;
        const double slot = 560.0 * 96000.0 / 2500.0;
        demod.setTelemetryCallback([&](const Telemetry& t) {
            printRecord("fm96k", n++, pos / slot, t);
        });
        const double t0 = nowSec();
        for (size_t off = 0; off < audio.size(); off += push) {
            const size_t c = std::min<size_t>(push, audio.size() - off);
            pos = off + c;
            demod.pushAudio(audio.data() + off, c, 96000.0);
        }
        std::printf("fm96k frames=%d samples=%zu host_ns_per_sample=%.1f\n", n,
                    audio.size(), (nowSec() - t0) * 1e9 / audio.size());
    }
    // 2) 250 kHz IQ, inverted polarity, ~4 dB C/N, through the Pipeline.
    // 3) 50 kHz IQ, 30 s, serial assembly + confirmation.
    struct IqCase {
        const char* tag;
        const char* file;
        double rate;
        double cf;
        double target;
    } cases[] = {
        {"iq250k", "dfm_real_iq250k_i16.bin", 250000.0, 405.800e6, 405.801190e6},
        {"iq50k", "dfm_real_serial_iq50k_i16.bin", 50000.0, 405.800e6, 405.800e6},
    };
    for (const auto& c : cases) {
        const auto raw = loadI16(c.file);
        Pipeline pipe;
        pipe.setCenterFrequency(c.target);
        pipe.setChannelBandwidthHz(12000.0);
        int n = 0;
        size_t pos = 0;
        const double slot = 560.0 * c.rate / 2500.0;
        pipe.setTelemetryCallback([&](const Telemetry& t) {
            printRecord(c.tag, n++, pos / slot, t);
        });
        const size_t pairs = raw.size() / 2;
        const double t0 = nowSec();
        for (size_t off = 0; off < pairs; off += push) {
            const size_t k = std::min<size_t>(push, pairs - off);
            pos = off + k;
            pipe.pushIQInt16(raw.data() + 2 * off, k, c.rate, c.cf);
        }
        std::printf("%s frames=%d pairs=%zu host_ns_per_input=%.1f\n", c.tag, n,
                    pairs, (nowSec() - t0) * 1e9 / pairs);
    }
    return 0;
}

// --- Synthetic DFM scene ----------------------------------------------------

// Chip stream of `frames` back-to-back DFM frames. CONF rotates [idle 9,
// serial hi, serial lo]; DATs carry lat/lon (ch 2/3) so hasPosition() holds
// from the first frame; the DAT payload low bits vary per frame so every
// frame's bytes differ.
std::vector<uint8_t> dfmChips(int frames, uint32_t sn) {
    std::vector<uint8_t> chips;
    uint8_t bits[280], d1[13], d2[13], conf[7];
    for (int f = 0; f < frames; ++f) {
        fillDat(d1, uint32_t(int32_t(std::llround(48.123456 * 1e7))),
                uint16_t(100 + f), 2);
        fillDat(d2, uint32_t(int32_t(std::llround(11.654321 * 1e7))),
                uint16_t(9000 + f), 3);
        switch (f % 3) {
        case 0: {
            const uint8_t idle[7] = {9, 0, 0, 0, 0, 0, 0};
            std::memcpy(conf, idle, 7);
            break;
        }
        case 1: fillConfSerialHalf(conf, 0xA, uint16_t(sn >> 16), 0); break;
        default: fillConfSerialHalf(conf, 0xA, uint16_t(sn & 0xFFFF), 1); break;
        }
        buildDfmFrame(bits, conf, d1, d2);
        for (int i = 0; i < 280; ++i) {
            chips.push_back(uint8_t(bits[i] ^ 1u)); // Manchester 1 -> 01
            chips.push_back(bits[i]);
        }
    }
    return chips;
}

// FM-modulate the chip stream at `rate` (complex), tones at
// `centerHz` +/- `devHz`, chip transitions smoothed over half a chip (a crude
// GFSK), chip clock offset `ppm`, plus complex AWGN for C/N `cnDb` in 10 kHz.
std::vector<Complex> dfmScene(double rate, double centerHz, double devHz,
                              double cnDb, double ppm, uint32_t seed,
                              int frames) {
    const auto chips = dfmChips(frames, 25045244u);
    const double spc = rate / (2500.0 * (1.0 + ppm * 1e-6));
    const size_t lead = static_cast<size_t>(0.15 * rate);
    const size_t n = lead + static_cast<size_t>(chips.size() * spc) +
                     static_cast<size_t>(0.1 * rate);
    // The lead-in and tail carry random chips (a real DFM never stops
    // modulating), so the matched-filter tone estimator always sees both
    // tones; only the frames in the middle are decodable.
    std::mt19937 crng(seed * 7919u + 13u);
    std::vector<float> freq(n, 0.0f);
    float rnd = 1.0f;
    for (size_t i = 0; i < n; ++i) {
        const double c = (static_cast<double>(i) - static_cast<double>(lead)) / spc;
        if (i >= lead && static_cast<size_t>(c) < chips.size()) {
            freq[i] = chips[static_cast<size_t>(c)] ? 1.0f : -1.0f;
        } else {
            if (std::fmod(c + 1e6, 1.0) < 1.0 / spc) {
                rnd = (crng() & 1u) ? 1.0f : -1.0f;
            }
            freq[i] = rnd;
        }
    }
    // Moving-average smoothing over ~half a chip.
    const size_t w = std::max<size_t>(1, static_cast<size_t>(spc * 0.5));
    std::vector<float> sm(n, 0.0f);
    double acc = 0.0;
    for (size_t i = 0; i < n; ++i) {
        acc += freq[i];
        if (i >= w) acc -= freq[i - w];
        sm[i] = static_cast<float>(acc / static_cast<double>(w));
    }
    const double a = 1.0; // carrier amplitude
    // C/N in 10 kHz: carrier power a^2 vs noise power in 10 kHz = N0*1e4,
    // total complex noise variance per sample = N0 * rate.
    const double n0 = (a * a) / (std::pow(10.0, cnDb / 10.0) * 1e4);
    const double sigma = std::sqrt(n0 * rate / 2.0); // per real component
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0.0, sigma);
    std::vector<Complex> iq(n);
    double ph = 0.0;
    for (size_t i = 0; i < n; ++i) {
        ph += 2.0 * M_PI * (centerHz + devHz * sm[i]) / rate;
        if (ph > M_PI) ph -= 2.0 * M_PI;
        if (ph < -M_PI) ph += 2.0 * M_PI;
        iq[i] = Complex(static_cast<float>(a * std::cos(ph) + g(rng)),
                        static_cast<float>(a * std::sin(ph) + g(rng)));
    }
    return iq;
}

// Hamming(8,4) corrections per block (CONF, DAT1, DAT2) of a received frame
// as published in raw_frame_hex (decoder geometry, dfm_decoder.cpp).
void hexCorrections(const std::string& hex, int perBlock[3]) {
    uint8_t bits[280] = {};
    for (size_t i = 0; i < hex.size() && i < 70; ++i) {
        const int v = std::isdigit(static_cast<unsigned char>(hex[i])) ? hex[i] - '0'
                                                                       : hex[i] - 'A' + 10;
        for (int b = 0; b < 4; ++b) bits[4 * i + b] = uint8_t((v >> (3 - b)) & 1);
    }
    const int start[3] = {16, 72, 176}, width[3] = {7, 13, 13};
    for (int blk = 0; blk < 3; ++blk) {
        perBlock[blk] = 0;
        const int w = width[blk];
        for (int c = 0; c < w; ++c) {
            const uint8_t* q = bits + start[blk] + c;
            const int s0 = q[w] ^ q[2 * w] ^ q[3 * w] ^ q[4 * w];
            const int s1 = q[0] ^ q[2 * w] ^ q[3 * w] ^ q[5 * w];
            const int s2 = q[0] ^ q[w] ^ q[3 * w] ^ q[6 * w];
            const int s3 = q[0] ^ q[w] ^ q[2 * w] ^ q[7 * w];
            if (s0 + s1 + s2 + s3) ++perBlock[blk];
        }
    }
}

int runSweep(double rate, size_t push, bool dump = false) {
    const int kFrames = 24;
    std::printf("sweep rate=%.0f push=%zu frames_tx=%d profile=%s\n", rate, push,
                kFrames, SONDE_EMBEDDED ? "embedded" : "reference");
    int total = 0;
    for (double cn = -2.0; cn <= 12.01; cn += 1.0) {
        int frames = 0;
        int serials_bad = 0;
        int positions_bad = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            const auto iq = dfmScene(rate, 1500.0, 2400.0, cn, 30.0, seed,
                                     kFrames);
            Pipeline pipe;
            pipe.setCenterFrequency(403.0e6);
            pipe.setChannelBandwidthHz(12000.0);
            pipe.setTelemetryCallback([&](const Telemetry& t) {
                if (!t.crc_ok) return;
                ++frames;
                if (!t.serial.empty() && t.serial != "25045244") ++serials_bad;
                // Every frame carries the same fix: any other published
                // coordinate is an FEC miscorrection that passed the gates.
                const bool badPos = std::fabs(t.latitude_deg - 48.123456) > 1e-6 ||
                                    std::fabs(t.longitude_deg - 11.654321) > 1e-6;
                if (badPos) ++positions_bad;
                if (dump) {
                    int pb[3];
                    hexCorrections(t.raw_frame_hex, pb);
                    std::printf("rec cn=%.1f corr=%d conf=%d dat1=%d dat2=%d badpos=%d "
                                "badser=%d\n", cn, pb[0] + pb[1] + pb[2], pb[0], pb[1],
                                pb[2], badPos ? 1 : 0,
                                (!t.serial.empty() && t.serial != "25045244") ? 1 : 0);
                }
            });
            for (size_t off = 0; off < iq.size(); off += push) {
                pipe.pushIQFloat(iq.data() + off,
                                 std::min(push, iq.size() - off), rate, 403.0e6);
            }
        }
        total += frames;
        std::printf("cn10k=%5.1f dB frames=%3d/%d bad_serials=%d bad_positions=%d\n",
                    cn, frames, 4 * kFrames, serials_bad, positions_bad);
    }
    std::printf("total=%d\n", total);
    return 0;
}

// Discriminator audio with the Pipeline's leaky DC removal.
std::vector<float> discriminate(const std::vector<Complex>& iq) {
    std::vector<float> audio(iq.size());
    Complex prev(1.0f, 0.0f);
    double dc = 0.0;
    for (size_t i = 0; i < iq.size(); ++i) {
        const Complex g = iq[i] * std::conj(prev);
        const double ph = std::atan2(g.imag(), g.real());
        dc += (ph - dc) * 1e-3;
        audio[i] = static_cast<float>(ph - dc);
        prev = iq[i];
    }
    return audio;
}

// Export a demod-rate scene (channel IQ as interleaved float32 + its
// discriminator audio as float32) for the QEMU instruction-count harness.
// `offsetHz` places the FSK centre relative to the passband centre (lock
// mode: tens of kHz off, clear of the RTL DC spike; wide mode: +300 kHz).
int runScene(double rate, double cnDb, double seconds, const char* prefix,
             double offsetHz = 1500.0) {
    const int frames = static_cast<int>(seconds / 0.224) + 1;
    const auto iq = dfmScene(rate, offsetHz, 2400.0, cnDb, 30.0, 7, frames);
    const auto audio = discriminate(iq);
    const std::string a = std::string(prefix) + "_iq.f32";
    const std::string b = std::string(prefix) + "_fm.f32";
    FILE* f = std::fopen(a.c_str(), "wb");
    FILE* g = std::fopen(b.c_str(), "wb");
    if (f == nullptr || g == nullptr) return 1;
    std::fwrite(iq.data(), sizeof(Complex), iq.size(), f);
    std::fwrite(audio.data(), sizeof(float), audio.size(), g);
    std::fclose(f);
    std::fclose(g);
    std::printf("scene rate=%.0f cn10k=%.1f samples=%zu frames=%d\n", rate, cnDb,
                iq.size(), frames);
    return 0;
}

int runCost(double seconds) {
    // Lanes only (RS41 off): FM audio + channel IQ at the demod rate, on a
    // strong synthetic DFM and on pure noise.
    for (double rate : {96000.0, 48000.0, 24000.0}) {
        for (int strong = 1; strong >= 0; --strong) {
            const int frames = static_cast<int>(seconds / 0.224) + 1;
            auto iq = dfmScene(rate, 1500.0, 2400.0, strong ? 15.0 : -60.0, 30.0,
                               7, frames);
            const std::vector<float> audio = discriminate(iq);
            MultiDemod demod;
            demod.setDecodersEnabled(false, true);
            int n = 0;
            demod.setTelemetryCallback([&](const Telemetry&) { ++n; });
            const size_t push = 4096;
            const double t0 = nowSec();
            for (size_t off = 0; off < iq.size(); off += push) {
                const size_t c = std::min(push, iq.size() - off);
                demod.pushChannelIQ(iq.data() + off, c, rate);
                demod.pushAudio(audio.data() + off, c, rate);
            }
            const double dt = nowSec() - t0;
            std::printf("cost rate=%.0f %s frames=%d/%d ns_per_sample=%.1f "
                        "(profile=%s)\n",
                        rate, strong ? "strong" : "noise ", n, frames,
                        dt * 1e9 / iq.size(),
                        SONDE_EMBEDDED ? "embedded" : "reference");
        }
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "fixtures";
    if (mode == "fixtures") {
        return runFixtures(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 65536);
    }
    if (mode == "sweep") {
        const double rate = argc > 2 ? std::atof(argv[2]) : 250000.0;
        const size_t push = argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 16384;
        return runSweep(rate, push, argc > 4 && std::string(argv[4]) == "dump");
    }
    if (mode == "cost") return runCost(argc > 2 ? std::atof(argv[2]) : 5.0);
    if (mode == "scene" && argc > 5) {
        return runScene(std::atof(argv[2]), std::atof(argv[3]), std::atof(argv[4]),
                        argv[5], argc > 6 ? std::atof(argv[6]) : 1500.0);
    }
    std::fprintf(stderr, "usage: dfm_lane_bench fixtures [push] | sweep [rate] [push] | "
                         "cost [s] | scene rate cn_db seconds out_prefix [offset_hz]\n");
    return 2;
}
