// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party test; the
// expected frames come from the real Kotlin decoders (see afsk_signal.h).
//
// Kotlin <-> C++ equivalence: every scenario in
// testdata/golden/afsk/afsk_equivalence.tsv is regenerated sample for sample
// and decoded by the native lanes; the telemetry must equal what the Kotlin
// iMet / C50 chains produced from the same samples, field for field. Three
// native paths are held to it, in both numeric profiles:
//
//   lanes/iq      AfskLanes fed the scenario IQ as the channel (the Kotlin
//                 chain's own arithmetic; what MultiDemod runs in the
//                 reference profile)
//   lanes/audio   AfskLanes fed a plain discriminator of that IQ (the integer
//                 front end; what MultiDemod runs in the embedded profile)
//   pipeline      Pipeline::pushIQFloat: this build's channelizer,
//                 discriminator and MultiDemod, at two channel bandwidths

#include "test_harness.h"
#include "afsk_signal.h"

#include "afsk_lanes.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <algorithm>
#include <string>
#include <vector>

using namespace sonde::test;
using afsk_signal::Scenario;
using sonde::AfskLanes;
using sonde::Telemetry;
using Complex = std::complex<float>;

namespace {

const std::vector<Scenario>& scenarios() {
    static const std::vector<Scenario> all = [] {
        std::vector<Scenario> v;
        if (!afsk_signal::loadScenarios(
                std::string(SONDE_GOLDEN_DIR) + "/afsk/afsk_equivalence.tsv", v)) {
            v.clear();
        }
        return v;
    }();
    return all;
}

bool sameLines(const Scenario& s, const char* path,
               const std::vector<std::string>& got) {
    if (got == s.telemetry) return true;
    std::fprintf(stderr, "  %s [%s]: %zu telemetry lines, Kotlin produced %zu\n",
                 s.name.c_str(), path, got.size(), s.telemetry.size());
    for (size_t i = 0; i < std::max(got.size(), s.telemetry.size()); ++i) {
        const std::string a = i < got.size() ? got[i] : "<missing>";
        const std::string b = i < s.telemetry.size() ? s.telemetry[i] : "<missing>";
        if (a != b) {
            std::fprintf(stderr, "   line %zu\n    native %s\n    kotlin %s\n", i,
                         a.c_str(), b.c_str());
        }
    }
    return false;
}

struct LaneResult {
    std::vector<std::string> lines;
    AfskLanes::Counters counters;
};

LaneResult runLanes(const Scenario& s, const std::vector<Complex>& iq, bool use_iq) {
    LaneResult r;
    AfskLanes lanes;
    lanes.setTelemetryCallback(
        [&r](const Telemetry& t) { r.lines.push_back(afsk_signal::telemetryLine(t)); });
    lanes.setWallClock([&s] { return s.clock_ms; });
    lanes.setListenFrequency(static_cast<double>(s.frequency_hz));
    const std::vector<float> audio =
        use_iq ? std::vector<float>() : afsk_signal::discriminate(iq);
    for (size_t off = 0; off < iq.size(); off += 4096) {
        const size_t n = std::min<size_t>(4096, iq.size() - off);
        if (use_iq) lanes.pushChannelIq(iq.data() + off, n, s.rate);
        else lanes.pushAudio(audio.data() + off, n, s.rate);
    }
    r.counters = lanes.counters();
    return r;
}

std::vector<std::string> runPipeline(const Scenario& s, const std::vector<Complex>& iq,
                                     double channel_bw_hz, double* channel_rate) {
    std::vector<std::string> lines;
    sonde::Pipeline pipe;
    pipe.setCenterFrequency(static_cast<double>(s.frequency_hz));
    pipe.setChannelBandwidthHz(channel_bw_hz);
    pipe.setDecodersEnabled(false, false, true);
    pipe.setWallClock([&s] { return s.clock_ms; });
    pipe.setTelemetryCallback([&lines](const Telemetry& t) {
        // The pipeline stamps the listen frequency on every frame.
        lines.push_back(afsk_signal::telemetryLine(t));
    });
    for (size_t off = 0; off < iq.size(); off += 4096) {
        const size_t n = std::min<size_t>(4096, iq.size() - off);
        pipe.pushIQFloat(iq.data() + off, n, s.rate, 0.0);
    }
    *channel_rate = pipe.channelRateHz();
    return lines;
}

// Packets the Kotlin framers accepted (iMet: column 0; C50: both polarities).
// `lock_allowance` packets may be missing on the polarity that carries data:
// see afsk_lanes_audio_front_end_equals_kotlin.
bool samePacketCounts(const Scenario& s, const char* path,
                      const AfskLanes::Counters& c, int64_t lock_allowance = 0) {
    const auto within = [lock_allowance](uint64_t native, int64_t kotlin) {
        const int64_t n = static_cast<int64_t>(native);
        return n <= kotlin && n >= kotlin - lock_allowance;
    };
    bool ok;
    if (s.kind == "imet") {
        ok = s.counters.size() == 2 && within(c.imet_packets_ok, s.counters[0]);
    } else {
        ok = s.counters.size() == 3 && within(c.c50_packets_ok, s.counters[0]) &&
             within(c.c50_packets_ok_inverted, s.counters[1]);
    }
    if (!ok) {
        std::fprintf(stderr, "  %s [%s]: packet counts differ from Kotlin "
                             "(imet %llu, c50 %llu / inverted %llu)\n",
                     s.name.c_str(), path,
                     static_cast<unsigned long long>(c.imet_packets_ok),
                     static_cast<unsigned long long>(c.c50_packets_ok),
                     static_cast<unsigned long long>(c.c50_packets_ok_inverted));
    }
    return ok;
}

} // namespace

SONDE_TEST(afsk_vectors_load) {
    SONDE_CHECK(scenarios().size() == 7);
    size_t imet = 0, c50 = 0, frames = 0;
    for (const Scenario& s : scenarios()) {
        (s.kind == "imet" ? imet : c50) += 1;
        frames += s.telemetry.size();
        SONDE_CHECK(!s.telemetry.empty() && !s.bursts.empty());
    }
    SONDE_CHECK(imet == 4 && c50 == 3);
    std::printf("  %zu scenarios, %zu Kotlin telemetry frames\n", scenarios().size(), frames);
    return true;
}

// The Kotlin chain's own arithmetic on the same samples: frames and both
// packet counters must match exactly (CRC / checksum failures included).
SONDE_TEST(afsk_lanes_iq_front_end_equals_kotlin) {
    SONDE_CHECK(!scenarios().empty());
    bool ok = true;
    for (const Scenario& s : scenarios()) {
        const std::vector<Complex> iq = afsk_signal::generate(s);
        const LaneResult r = runLanes(s, iq, true);
        ok = sameLines(s, "lanes/iq", r.lines) && ok;
        ok = samePacketCounts(s, "lanes/iq", r.counters) && ok;
        const int64_t failures = (s.kind == "imet")
                                     ? static_cast<int64_t>(r.counters.imet_crc_failures)
                                     : static_cast<int64_t>(r.counters.c50_checksum_failures);
        if (failures != s.counters.back()) {
            std::fprintf(stderr, "  %s [lanes/iq]: %lld failed candidates, Kotlin %lld\n",
                         s.name.c_str(), static_cast<long long>(failures),
                         static_cast<long long>(s.counters.back()));
            ok = false;
        }
    }
    SONDE_CHECK(ok);
    return true;
}

// The integer front end on a discriminator of the same samples: every frame
// must still match. Packet counts may fall one short of Kotlin's: a stream
// opens with idle marks, which give the bit clock no transition to lock on,
// so the first byte is sampled at whatever phase the clock starts with, and
// the two front ends start with different phases. The first packet of a C50
// stream (filler, as in the Kotlin tests' rotation) is lost that way in two
// scenarios; nothing after it is.
SONDE_TEST(afsk_lanes_audio_front_end_equals_kotlin) {
    SONDE_CHECK(!scenarios().empty());
    bool ok = true;
    int64_t short_packets = 0;
    for (const Scenario& s : scenarios()) {
        const std::vector<Complex> iq = afsk_signal::generate(s);
        const LaneResult r = runLanes(s, iq, false);
        ok = sameLines(s, "lanes/audio", r.lines) && ok;
        ok = samePacketCounts(s, "lanes/audio", r.counters, 1) && ok;
        const int64_t native = (s.kind == "imet")
            ? static_cast<int64_t>(r.counters.imet_packets_ok)
            : static_cast<int64_t>(r.counters.c50_packets_ok +
                                   r.counters.c50_packets_ok_inverted);
        const int64_t kotlin = s.counters[0] + (s.kind == "imet" ? 0 : s.counters[1]);
        std::printf("  %-20s packets: native %lld, Kotlin %lld\n", s.name.c_str(),
                    static_cast<long long>(native), static_cast<long long>(kotlin));
        short_packets += kotlin - native;
    }
    std::printf("  packets short of Kotlin over all scenarios: %lld\n",
                static_cast<long long>(short_packets));
    SONDE_CHECK(ok);
    return true;
}

SONDE_TEST(afsk_pipeline_equals_kotlin) {
    SONDE_CHECK(!scenarios().empty());
    bool ok = true;
    for (const Scenario& s : scenarios()) {
        const std::vector<Complex> iq = afsk_signal::generate(s);
        for (double bw : {48000.0, 25000.0}) {
            double channel_rate = 0.0;
            const std::vector<std::string> lines = runPipeline(s, iq, bw, &channel_rate);
            char path[64];
            std::snprintf(path, sizeof(path), "pipeline bw %.0f, channel %.0f Hz", bw,
                          channel_rate);
            std::printf("  %-20s %s: %zu frames\n", s.name.c_str(), path, lines.size());
            ok = sameLines(s, path, lines) && ok;
        }
    }
    SONDE_CHECK(ok);
    return true;
}

int main() {
    return runAll();
}
