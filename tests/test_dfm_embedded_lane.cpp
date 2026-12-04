// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// EmbeddedManchesterLane (the SONDE_EMBEDDED DFM lane) exercised directly, so
// the lane stays covered in BOTH numeric profiles' CI runs: synthetic frames
// at every plausible demod rate, both FSK senses, ragged pushes; FM + IQ lanes
// sharing a claim ledger; the three real DFM captures (via the reference
// channelizer + the pipeline's discriminator); long noise; push-size
// invariance.

#include "test_harness.h"
#include "channelizer.h"
#include "dfm_decoder.h"
#include "dfm_frame_builder.h"
#include "dfm_lane_embedded.h"
#include "portable_gauss.h"
#include "sonde_registry.h"

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using sonde::Complex;
using sonde::EmbeddedManchesterLane;
using sonde::ManchesterClaims;
using sonde::Telemetry;
using namespace sonde::test;

namespace {

constexpr uint32_t kLongNoiseSeed = 0xD0F1u;   // embedded_lanes_stay_silent_on_long_noise

const char* dfmHeader() {
    const sonde::SondeProfile* p = sonde::profileFor(sonde::Type::DFM);
    return p ? p->headerBits : "";
}

// Decoder-backed sink: decodes, records each frame's bits and telemetry.
struct Sink : sonde::ManchesterFrameSink {
    sonde::DFMDecoder dfm;
    std::vector<Telemetry> got;          // published (hasPosition) records
    std::vector<std::vector<uint8_t>> bits;
    std::vector<int64_t> slots;
    int decoded = 0;
    bool tryManchesterFrame(const uint8_t* b, size_t n, int64_t slot) override {
        dfm.noteFrameSlot(slot);
        Telemetry t;
        if (!dfm.decodeBits(b, n, t)) return false;
        ++decoded;
        bits.emplace_back(b, b + n);
        slots.push_back(slot);
        if (dfm.hasPosition()) got.push_back(t);
        return true;
    }
};

struct Scene {
    std::vector<float> audio;
    std::vector<Complex> iq;
};

// `frames` back-to-back DFM frames (lat 12.5, lon 23.25) between random-chip
// lead-in and tail, as discriminator-like audio (+/-0.7, polarity `pol`) and
// as 2FSK IQ (tones 1200 +/- 3000 Hz, unit amplitude).
Scene dfmScene(double rate, int pol, int frames, uint32_t seed) {
    uint8_t bits[280], lat[13], lon[13];
    const uint8_t conf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(lat, 125000000, 250, 2);
    fillDat(lon, 232500000, 9000, 3);
    buildDfmFrame(bits, conf, lat, lon);
    std::mt19937 rng(seed);
    std::vector<uint8_t> chips;
    for (int i = 0; i < 400; ++i) chips.push_back(uint8_t(rng() & 1u));
    for (int f = 0; f < frames; ++f) {
        for (int c = 0; c < 560; ++c) chips.push_back(uint8_t(bits[c / 2] ^ ((c % 2) == 0)));
    }
    for (int i = 0; i < 300; ++i) chips.push_back(uint8_t(rng() & 1u));
    Scene s;
    const double spc = rate / 2500.0;
    size_t emitted = 0;
    for (size_t c = 0; c < chips.size(); ++c) {
        const size_t end = static_cast<size_t>(std::llround((c + 1) * spc + 13.0));
        s.audio.insert(s.audio.end(), end - emitted, pol * (chips[c] ? 0.7f : -0.7f));
        emitted = end;
    }
    double phase = 0.0;
    for (float a : s.audio) {
        phase += 6.2831853071795864769 * (1200.0 + (a > 0.0f ? 3000.0 : -3000.0)) / rate;
        s.iq.emplace_back(static_cast<float>(std::cos(phase)),
                          static_cast<float>(std::sin(phase)));
    }
    return s;
}

template <class T, class F>
void pushRagged(const std::vector<T>& v, F&& push) {
    const size_t chunks[] = {1, 31, 1024, 4093, 8192, 7};
    for (size_t off = 0, k = 0; off < v.size(); ++k) {
        const size_t n = std::min(chunks[k % 6], v.size() - off);
        push(v.data() + off, n);
        off += n;
    }
}

std::vector<int16_t> loadI16(const char* name) {
    std::vector<int16_t> raw;
    FILE* f = std::fopen((std::string(SONDE_TESTDATA_DIR "/") + name).c_str(), "rb");
    if (f == nullptr) return raw;
    int16_t buf[8192];
    size_t n;
    while ((n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) raw.insert(raw.end(), buf, buf + n);
    std::fclose(f);
    return raw;
}

// Reference channelizer + the Pipeline's discriminator (IQ DC notch, atan2,
// leaky audio DC removal), so the lane sees what the pipeline would feed it.
struct Front {
    sonde::Channelizer chan;
    Complex prev{1.0f, 0.0f};
    Complex dc_iq{0.0f, 0.0f};
    double dc_audio = 0.0;
    std::vector<Complex> out, notched;
    std::vector<float> audio;
    void run(const Complex* x, size_t n) {
        out.clear();
        chan.process(x, n, out);
        notched.clear();
        audio.clear();
        for (Complex v : out) {
            dc_iq = Complex(dc_iq.real() + (v.real() - dc_iq.real()) * 3e-4f,
                            dc_iq.imag() + (v.imag() - dc_iq.imag()) * 3e-4f);
            v -= dc_iq;
            notched.push_back(v);
            const Complex g = v * std::conj(prev);
            const float ph = std::atan2(g.imag(), g.real());
            prev = v;
            dc_audio += (static_cast<double>(ph) - dc_audio) * 1e-3;
            audio.push_back(static_cast<float>(static_cast<double>(ph) - dc_audio));
        }
    }
};

// Real IQ capture through Front + both embedded lanes sharing one ledger.
struct IqRun {
    Sink sink;
    int fm_decoded = 0, iq_decoded = 0;
};
IqRun runIqCapture(const char* file, double rate, double offsetHz, size_t push) {
    IqRun r;
    const auto raw = loadI16(file);
    Front fe;
    fe.chan.configure(rate, offsetHz, 6000.0);
    EmbeddedManchesterLane fm, iq;
    fm.configure(EmbeddedManchesterLane::Mode::Audio, fe.chan.outputRate(), 2500,
                 dfmHeader(), 32);
    iq.configure(EmbeddedManchesterLane::Mode::ChannelIq, fe.chan.outputRate(), 2500,
                 dfmHeader(), 32);
    ManchesterClaims claims;
    std::vector<Complex> blk;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += push) {
        const size_t n = std::min(push, pairs - off);
        blk.resize(n);
        for (size_t i = 0; i < n; ++i) {
            blk[i] = Complex(raw[2 * (off + i)] / 32768.0f, raw[2 * (off + i) + 1] / 32768.0f);
        }
        fe.run(blk.data(), n);
        iq.pushIq(fe.notched.data(), fe.notched.size(), r.sink, claims);
        fm.pushAudio(fe.audio.data(), fe.audio.size(), r.sink, claims);
    }
    r.fm_decoded = static_cast<int>(fm.stats().decoded);
    r.iq_decoded = static_cast<int>(iq.stats().decoded);
    return r;
}

} // namespace

SONDE_TEST(claims_ledger_covers_frame_and_body_only) {
    ManchesterClaims c;
    c.add(1000, 22000);
    uint64_t end = 0;
    SONDE_CHECK(c.find(1000, 100, &end) && end == 22000);
    SONDE_CHECK(c.find(950, 100, &end));     // timing alias of the sync
    SONDE_CHECK(c.find(15000, 100, &end));   // inside the body
    SONDE_CHECK(!c.find(21950, 100, &end));  // the next back-to-back header
    SONDE_CHECK(!c.find(800, 100, &end));
    for (int i = 0; i < 40; ++i) c.add(100000u + i * 1000u, 100500u + i * 1000u);
    SONDE_CHECK(c.count == ManchesterClaims::kSlots);
    return true;
}

SONDE_TEST(embedded_lane_decodes_synthetic_frames_at_every_rate_and_sense) {
    const double rates[] = {24000.0, 44100.0, 48000.0, 48001.25, 50000.0,
                            250000.0 / 3.0, 96000.0};
    for (double rate : rates) {
        for (int pol : {1, -1}) {
            for (auto mode : {EmbeddedManchesterLane::Mode::Audio,
                              EmbeddedManchesterLane::Mode::ChannelIq}) {
                const Scene s = dfmScene(rate, pol, 3, 7u);
                EmbeddedManchesterLane lane;
                SONDE_CHECK(lane.configure(mode, rate, 2500, dfmHeader(), 32));
                Sink sink;
                ManchesterClaims claims;
                if (mode == EmbeddedManchesterLane::Mode::Audio) {
                    pushRagged(s.audio, [&](const float* x, size_t n) {
                        lane.pushAudio(x, n, sink, claims);
                    });
                } else {
                    pushRagged(s.iq, [&](const Complex* x, size_t n) {
                        lane.pushIq(x, n, sink, claims);
                    });
                }
                if (sink.decoded != 3) {
                    std::fprintf(stderr, "  rate %.2f pol %d mode %d: %d frames\n", rate, pol,
                                 int(mode), sink.decoded);
                }
                SONDE_CHECK(sink.decoded == 3);
                SONDE_CHECK(sink.got.size() == 3);
                for (const auto& t : sink.got) {
                    SONDE_CHECK_NEAR(t.latitude_deg, 12.5, 1e-7);
                    SONDE_CHECK_NEAR(t.longitude_deg, 23.25, 1e-7);
                }
                // Consecutive frame slots: one per 560 chips.
                SONDE_CHECK(sink.slots[1] == sink.slots[0] + 1);
                SONDE_CHECK(sink.slots[2] == sink.slots[1] + 1);
            }
        }
    }
    return true;
}

SONDE_TEST(embedded_fm_and_iq_lanes_share_claims_each_frame_once) {
    for (double rate : {48000.0, 96000.0}) {
        const Scene s = dfmScene(rate, -1, 5, 11u);
        EmbeddedManchesterLane fm, iq;
        SONDE_CHECK(fm.configure(EmbeddedManchesterLane::Mode::Audio, rate, 2500, dfmHeader(), 32));
        SONDE_CHECK(iq.configure(EmbeddedManchesterLane::Mode::ChannelIq, rate, 2500, dfmHeader(), 32));
        Sink sink;
        ManchesterClaims claims;
        for (size_t off = 0; off < s.audio.size(); off += 4096) {
            const size_t n = std::min<size_t>(4096, s.audio.size() - off);
            iq.pushIq(s.iq.data() + off, n, sink, claims);
            fm.pushAudio(s.audio.data() + off, n, sink, claims);
        }
        SONDE_CHECK(sink.decoded == 5);
        SONDE_CHECK(fm.stats().decoded + iq.stats().decoded == 5);
    }
    return true;
}

SONDE_TEST(embedded_lane_decodes_real_fm96k_capture) {
    const auto raw = loadI16("dfm_real_fm96k_i16.bin");
    SONDE_CHECK(raw.size() == 54000);
    std::vector<float> audio(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) audio[i] = raw[i] / 10000.0f;
    EmbeddedManchesterLane lane;
    SONDE_CHECK(lane.configure(EmbeddedManchesterLane::Mode::Audio, 96000.0, 2500, dfmHeader(), 32));
    Sink sink;
    ManchesterClaims claims;
    for (size_t off = 0; off < audio.size(); off += 16384) {
        lane.pushAudio(audio.data() + off, std::min<size_t>(16384, audio.size() - off), sink, claims);
    }
    SONDE_CHECK(sink.got.size() == 2);
    SONDE_CHECK_NEAR(sink.got[0].latitude_deg, -34.7207094, 1e-6);
    SONDE_CHECK_NEAR(sink.got[0].longitude_deg, 138.6927691, 1e-6);
    SONDE_CHECK_NEAR(sink.got[1].altitude_meters, 102.91, 1e-6);
    return true;
}

SONDE_TEST(embedded_lanes_decode_real_250k_capture_through_channelizer) {
    // Inverted polarity, ~4 dB C/N: the reference pipeline publishes 9.
    IqRun r = runIqCapture("dfm_real_iq250k_i16.bin", 250000.0, 1190.0, 16384);
    SONDE_CHECK(r.sink.got.size() >= 9);
    for (const auto& t : r.sink.got) {
        SONDE_CHECK(t.serial.empty());
        SONDE_CHECK_NEAR(t.latitude_deg, 34.75611, 3e-5);
        SONDE_CHECK_NEAR(t.longitude_deg, -93.30196, 6e-5);
        SONDE_CHECK(t.sats == 20);
    }
    return true;
}

SONDE_TEST(embedded_lanes_recover_serial_from_real_50k_capture) {
    IqRun r = runIqCapture("dfm_real_serial_iq50k_i16.bin", 50000.0, 0.0, 65536);
    // Reference pipeline: 99 records; the embedded lanes keep all of them
    // and add the frames the reference loses (110 through the pipeline).
    SONDE_CHECK(r.sink.got.size() >= 105);
    SONDE_CHECK(r.sink.got.back().serial == "25045244");
    SONDE_CHECK(r.sink.got.back().serial_confirmed);
    for (const auto& t : r.sink.got) {
        SONDE_CHECK(t.serial.empty() || t.serial == "25045244");
    }
    return true;
}

SONDE_TEST(embedded_lane_output_is_push_size_invariant) {
    // Each lane alone: the sliced frames (bits) must not depend on how the
    // stream is cut into pushes.
    const auto raw = loadI16("dfm_real_serial_iq50k_i16.bin");
    Front fe;
    fe.chan.configure(50000.0, 0.0, 6000.0);
    std::vector<Complex> all(raw.size() / 2);
    for (size_t i = 0; i < all.size(); ++i) {
        all[i] = Complex(raw[2 * i] / 32768.0f, raw[2 * i + 1] / 32768.0f);
    }
    fe.run(all.data(), all.size()); // 50 kS/s is a channelizer bypass rate
    for (auto mode : {EmbeddedManchesterLane::Mode::Audio,
                      EmbeddedManchesterLane::Mode::ChannelIq}) {
        std::vector<std::vector<std::vector<uint8_t>>> runs;
        for (size_t push : {size_t(1) << 16, size_t(4096), size_t(777)}) {
            EmbeddedManchesterLane lane;
            lane.configure(mode, 50000.0, 2500, dfmHeader(), 32);
            Sink sink;
            ManchesterClaims claims;
            for (size_t off = 0; off < fe.audio.size(); off += push) {
                const size_t n = std::min(push, fe.audio.size() - off);
                if (mode == EmbeddedManchesterLane::Mode::Audio) {
                    lane.pushAudio(fe.audio.data() + off, n, sink, claims);
                } else {
                    lane.pushIq(fe.notched.data() + off, n, sink, claims);
                }
            }
            runs.push_back(sink.bits);
        }
        // Measured: FM lane alone 41 frames, IQ lane alone ~110 (the
        // discriminator is below its threshold for much of this capture).
        SONDE_CHECK(runs[0].size() >= (mode == EmbeddedManchesterLane::Mode::Audio ? 35u : 100u));
        SONDE_CHECK(runs[0] == runs[1]);
        SONDE_CHECK(runs[0] == runs[2]);
    }
    return true;
}

SONDE_TEST(embedded_lanes_stay_silent_on_long_noise) {
    const double rate = 48000.0;
    const size_t n = static_cast<size_t>(rate * 60.0);
    // Noise that is the same numbers under every standard library
    // (portable_gauss.h).
    sonde::test::PortableGauss g(kLongNoiseSeed, 1.0f);
    EmbeddedManchesterLane fm, iq;
    fm.configure(EmbeddedManchesterLane::Mode::Audio, rate, 2500, dfmHeader(), 32);
    iq.configure(EmbeddedManchesterLane::Mode::ChannelIq, rate, 2500, dfmHeader(), 32);
    Sink sink;
    ManchesterClaims claims;
    std::vector<float> a(4096);
    std::vector<Complex> x(4096);
    for (size_t off = 0; off < n; off += 4096) {
        for (size_t i = 0; i < 4096; ++i) {
            const float re = 0.3f * g();
            const float im = 0.3f * g();
            x[i] = Complex(re, im);
            a[i] = 1.2f * g();
        }
        iq.pushIq(x.data(), 4096, sink, claims);
        fm.pushAudio(a.data(), 4096, sink, claims);
    }
    SONDE_CHECK(sink.decoded == 0);
    // Header false-alarm budget: <= 1 bit error in 16 over 2*8 hypotheses is
    // ~10 hits/s per lane on pure noise; each costs one refinement.
    SONDE_CHECK(fm.stats().hits < 60 * 30);
    SONDE_CHECK(iq.stats().hits < 60 * 30);
    return true;
}

int main() { return runAll(); }
