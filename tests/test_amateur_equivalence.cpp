// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Replays
// testdata/golden/amateur/amateur_equivalence.tsv, which the SondeFox app's
// Kotlin test AmateurNativeEquivalenceExport (not part of this repository)
// exports from the real Kotlin decoders: the payload-ID list parser, the Horus
// link layer, every packet and sentence vector, and seven synthetic signal
// scenarios whose IQ this test regenerates bit for bit (amateur_signal.h).

#include "test_harness.h"
#include "amateur_signal.h"

#include "amateur_lanes.h"
#include "amateur_packets.h"
#include "horus_decoder.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace sonde::test;
using amateur_signal::Scenario;
using amateur_signal::Vectors;
using sonde::Telemetry;
using Complex = std::complex<float>;

namespace {

const Vectors& vectors() {
    static const Vectors all = [] {
        Vectors v;
        if (!amateur_signal::load(
                std::string(SONDE_GOLDEN_DIR) + "/amateur/amateur_equivalence.tsv", v)) {
            v = Vectors();
        }
        return v;
    }();
    return all;
}

std::shared_ptr<sonde::HorusPayloadIdTable> table() {
    auto t = std::make_shared<sonde::HorusPayloadIdTable>();
    t->set(vectors().registry.data(), vectors().registry.size());
    return t;
}

std::string optInt(int v) { return v < 0 ? "-" : std::to_string(v); }
std::string optBits(bool has, double v) { return has ? amateur_signal::bits(v) : "nan"; }

std::string join(const std::vector<std::string>& c, size_t from) {
    std::string out;
    for (size_t i = from; i < c.size(); ++i) {
        if (i > from) out += '\t';
        out += c[i];
    }
    return out;
}

// The PACKET columns of a P line.
std::string packetFields(const sonde::horus::Packet& p) {
    std::vector<std::string> f;
    f.push_back(p.version == sonde::horus::Version::V1 ? "V1"
                : p.version == sonde::horus::Version::V2 ? "V2" : "V3");
    f.push_back(optInt(p.payload_id));
    f.push_back(p.has_callsign ? p.callsign : "-");
    f.push_back(std::to_string(p.frame_counter));
    f.push_back(optInt(p.hour)); f.push_back(optInt(p.minute)); f.push_back(optInt(p.second));
    f.push_back(optInt(p.time_of_day));
    f.push_back(optBits(p.has_position, p.latitude_deg));
    f.push_back(optBits(p.has_position, p.longitude_deg));
    f.push_back(optBits(p.has_altitude, p.altitude_m));
    f.push_back(optBits(p.has_speed, p.speed_mps));
    f.push_back(optInt(p.satellites));
    f.push_back(optBits(p.has_temperature, p.temperature_c));
    f.push_back(optBits(p.has_battery, p.battery_v));
    f.push_back(optBits(p.has_climb, p.climb_mps));
    f.push_back(optBits(p.has_pressure, p.pressure_hpa));
    f.push_back(optBits(p.has_humidity, p.humidity_pct));
    f.push_back(optInt(p.via));
    f.push_back(p.upload_allowed ? "1" : "0");
    sonde_amateur::HorusV3 v3;
    const bool is_v3 = p.version == sonde::horus::Version::V3 &&
                       sonde_amateur::horusV3Decode(p.raw, p.raw_len, &v3);
    f.push_back(optBits(is_v3 && v3.has_internal_c, is_v3 ? v3.internal_c : 0.0));
    f.push_back(is_v3 ? optInt(v3.custom_len) : "-");
    f.push_back(std::to_string(p.corrected_bits));
    f.push_back(amateur_signal::hex(p.raw, p.raw_len));
    return join(f, 0);
}

bool sameLines(const Scenario& s, const char* path, const std::vector<std::string>& got) {
    if (got == s.telemetry) return true;
    std::fprintf(stderr, "  %s [%s]: %zu telemetry lines, Kotlin produced %zu\n", s.name.c_str(),
                 path, got.size(), s.telemetry.size());
    int shown = 0;
    for (size_t i = 0; i < std::max(got.size(), s.telemetry.size()) && shown < 4; ++i) {
        const std::string a = i < got.size() ? got[i] : "<missing>";
        const std::string b = i < s.telemetry.size() ? s.telemetry[i] : "<missing>";
        if (a != b) {
            ++shown;
            std::fprintf(stderr, "   line %zu\n    native %s\n    kotlin %s\n", i, a.c_str(),
                         b.c_str());
        }
    }
    return false;
}

// A sentence may open with any number of '$' (two or more): a '$' that noise
// frames in the unkeyed gap before a transmission joins the four the tracker
// sends, in the Kotlin assembler and here alike. Runs on different samples
// are therefore compared without the leading '$' run of the stored sentence.
std::string withoutLeadingDollars(const std::string& line) {
    std::vector<std::string> c = amateur_signal::splitTabs(line);
    if (c.size() > 20 && c[1] == "OPENSTRATOKIT") {
        size_t n = 0;
        while (c[20].compare(n, 2, "24") == 0) n += 2;
        c[20].erase(0, n);
    }
    return join(c, 0);
}

struct LaneResult {
    std::vector<std::string> lines;
    int64_t ok = 0, rejected = 0, acquisitions = 0;
    double core_rate = 0.0;
};

LaneResult runLanes(const Scenario& s, const std::vector<Complex>& iq, size_t block = 4096) {
    LaneResult r;
    const bool horus = s.kind == "horus";
    sonde::AmateurLanes lanes(horus, !horus);
    lanes.setTelemetryCallback(
        [&r](const Telemetry& t) { r.lines.push_back(amateur_signal::telemetryLine(t)); });
    lanes.setWallClock([&s] { return s.clock_ms; });
    lanes.setPayloadIds(table());
    for (size_t off = 0; off < iq.size(); off += block) {
        const size_t n = std::min(block, iq.size() - off);
        lanes.pushChannelIq(iq.data() + off, n, s.rate);
    }
    if (horus) {
        r.ok = static_cast<int64_t>(lanes.horus()->packetsOk());
        r.rejected = static_cast<int64_t>(lanes.horus()->rejectedFrames());
        r.acquisitions = static_cast<int64_t>(lanes.horus()->toneAcquisitions());
        r.core_rate = lanes.horus()->coreRateHz();
    } else {
        r.ok = static_cast<int64_t>(lanes.rtty()->sentencesOk());
        r.rejected = static_cast<int64_t>(lanes.rtty()->rejectedSentences());
        r.acquisitions = static_cast<int64_t>(lanes.rtty()->toneAcquisitions());
        r.core_rate = lanes.rtty()->coreRateHz();
    }
    return r;
}

std::vector<std::string> runPipeline(const Scenario& s, const std::vector<Complex>& iq, int rate,
                                     double channel_bw_hz, double* channel_rate) {
    std::vector<std::string> lines;
    const bool horus = s.kind == "horus";
    sonde::Pipeline pipe;
    pipe.setCenterFrequency(static_cast<double>(s.frequency_hz));
    pipe.setChannelBandwidthHz(channel_bw_hz);
    pipe.setDecodersEnabled(false, false);
    pipe.setAmateurEnabled(horus, !horus);
    pipe.setHorusPayloadIds(table());
    pipe.setWallClock([&s] { return s.clock_ms; });
    pipe.setTelemetryCallback([&lines](const Telemetry& t) {
        lines.push_back(withoutLeadingDollars(amateur_signal::telemetryLine(t)));
    });
    for (size_t off = 0; off < iq.size(); off += 4096) {
        const size_t n = std::min<size_t>(4096, iq.size() - off);
        pipe.pushIQFloat(iq.data() + off, n, rate, 0.0);
    }
    *channel_rate = pipe.channelRateHz();
    return lines;
}

} // namespace

SONDE_TEST(amateur_vectors_load) {
    const Vectors& v = vectors();
    SONDE_CHECK(v.scenarios.size() == 7);
    SONDE_CHECK(v.packets.size() > 3000 && v.sentences.size() > 400 && v.link.size() == 72);
    size_t frames = 0;
    for (const Scenario& s : v.scenarios) {
        frames += s.telemetry.size();
        SONDE_CHECK(!s.telemetry.empty() && !s.payloads.empty() && s.counters.size() == 3);
    }
    std::printf("  %zu packet, %zu sentence, %zu link-layer vectors; %zu scenarios, %zu Kotlin "
                "telemetry frames\n",
                v.packets.size(), v.sentences.size(), v.link.size(), v.scenarios.size(), frames);
    return true;
}

SONDE_TEST(payload_id_list_parser_equals_kotlin) {
    int bad = 0;
    for (const auto& c : vectors().registry_cases) {
        const std::string list = amateur_signal::text(c[1]);
        sonde::HorusPayloadIdTable t;
        const int n = t.set(list.data(), list.size());
        std::string got = "-";
        if (list.empty()) {
            // The Kotlin parser has no "clear": an empty list is null there.
            if (n != 0 || c[2] != "-") ++bad;
            continue;
        }
        if (n >= 0) {
            // Rebuild "id=callsign;..." in id order from the expected ids.
            got.clear();
            size_t at = 0;
            int found = 0;
            while (c[2] != "-" && at <= c[2].size()) {
                const size_t semi = c[2].find(';', at);
                const std::string item = c[2].substr(at, semi == std::string::npos ? semi : semi - at);
                const int id = std::stoi(item.substr(0, item.find('=')));
                std::string callsign;
                if (t.lookup(id, callsign)) {
                    if (!got.empty()) got += ';';
                    got += std::to_string(id) + "=" + callsign;
                    ++found;
                }
                if (semi == std::string::npos) break;
                at = semi + 1;
            }
            if (found != n || static_cast<size_t>(n) != t.size()) got = "<size mismatch>";
        }
        if (got != c[2]) {
            ++bad;
            std::fprintf(stderr, "  list '%s': native %s, kotlin %s\n", c[1].c_str(), got.c_str(),
                         c[2].c_str());
        }
    }
    SONDE_CHECK(vectors().registry_cases.size() == 20);
    SONDE_CHECK(bad == 0);
    return true;
}

SONDE_TEST(horus_link_layer_equals_kotlin) {
    int bad = 0, repaired = 0, refused = 0;
    for (const auto& c : vectors().encode) {
        const std::vector<uint8_t> raw = amateur_signal::unhex(c[1]);
        const sonde::horus::L2Profile* p = sonde::horus::profileForRawBytes(raw.size());
        SONDE_CHECK(p != nullptr);
        uint8_t wire[sonde::horus::kMaxWireBytes];
        SONDE_CHECK(sonde::horus::l2Encode(raw.data(), raw.size(), *p, wire));
        if (amateur_signal::hex(wire, static_cast<size_t>(p->wire_bytes)) != c[2]) ++bad;
    }
    for (const auto& c : vectors().link) {
        const sonde::horus::L2Profile* p =
            sonde::horus::profileForRawBytes(static_cast<size_t>(std::stoi(c[1])));
        SONDE_CHECK(p != nullptr);
        const std::vector<uint8_t> wire = amateur_signal::unhex(c[2]);
        uint8_t raw[sonde::horus::kMaxRawBytes];
        int corrected = -1;
        std::string got = "-";
        if (sonde::horus::l2Decode(wire.data(), wire.size(), *p, raw, &corrected)) {
            got = amateur_signal::hex(raw, static_cast<size_t>(p->raw_bytes)) + "\t" +
                  std::to_string(corrected);
            if (corrected > 0) ++repaired;
        } else {
            ++refused;
        }
        if (got != join(c, 3)) {
            ++bad;
            std::fprintf(stderr, "  L %s bytes: native %s\n", c[1].c_str(), got.substr(0, 80).c_str());
        }
    }
    std::printf("  %zu encodes, %zu decodes (%d with repaired bits, %d refused), %d mismatches\n",
                vectors().encode.size(), vectors().link.size(), repaired, refused, bad);
    SONDE_CHECK(bad == 0);
    return true;
}

SONDE_TEST(horus_packets_equal_kotlin) {
    const auto ids = table();
    const sonde::horus::PayloadIdLookup lookup = [&ids](int id, std::string& callsign) {
        return ids->lookup(id, callsign);
    };
    int bad = 0, accepted[4] = {0, 0, 0, 0};
    for (const auto& c : vectors().packets) {
        const std::vector<uint8_t> raw = amateur_signal::unhex(c[1]);
        sonde::horus::Packet p;
        std::string got = "-";
        if (sonde::horus::decodePacket(raw.data(), raw.size(), std::stoi(c[2]), lookup, &p)) {
            got = packetFields(p);
            ++accepted[static_cast<int>(p.version)];
        }
        const std::string want = join(c, 3);
        if (got != want) {
            if (++bad <= 6) {
                std::fprintf(stderr, "  P %s\n    native %s\n    kotlin %s\n", c[1].c_str(),
                             got.c_str(), want.c_str());
            }
        }
    }
    std::printf("  %zu packets: accepted V1 %d, V2 %d, V3 %d; %d mismatches\n",
                vectors().packets.size(), accepted[1], accepted[2], accepted[3], bad);
    SONDE_CHECK(accepted[1] > 20 && accepted[2] > 20 && accepted[3] > 100);
    SONDE_CHECK(bad == 0);
    return true;
}

SONDE_TEST(openstratokit_sentences_equal_kotlin) {
    int bad = 0, accepted = 0;
    for (const auto& c : vectors().sentences) {
        const std::string sentence = amateur_signal::text(c[1]);
        sonde_amateur::OpenStratoKit s;
        std::string got = "-";
        if (sonde_amateur::openStratoKitParse(sentence.data(), sentence.size(), &s)) {
            ++accepted;
            std::vector<std::string> f;
            f.push_back(s.callsign);
            f.push_back(std::to_string(s.packet_number));
            f.push_back(std::to_string(s.hour));
            f.push_back(std::to_string(s.minute));
            f.push_back(std::to_string(s.second));
            f.push_back(amateur_signal::bits(s.latitude_deg));
            f.push_back(amateur_signal::bits(s.longitude_deg));
            f.push_back(amateur_signal::bits(s.altitude_m));
            f.push_back(optBits(s.has_battery, s.battery_v));
            f.push_back(optBits(s.has_temperature, s.temperature_c));
            f.push_back(optBits(s.has_humidity, s.humidity_pct));
            f.push_back(optInt(s.satellites));
            f.push_back(s.has_custom_fields ? "1" : "0");
            f.push_back(sentence.substr(0, s.sentence_len));
            got = join(f, 0);
        }
        std::vector<std::string> want_cols(c.begin() + 2, c.end());
        if (want_cols.size() == 14) want_cols[13] = amateur_signal::text(want_cols[13]);
        const std::string want = join(want_cols, 0);
        if (got != want) {
            if (++bad <= 6) {
                std::fprintf(stderr, "  U %s\n    native %s\n    kotlin %s\n", c[1].c_str(),
                             got.c_str(), want.c_str());
            }
        }
    }
    std::printf("  %zu sentences: %d accepted, %d mismatches\n", vectors().sentences.size(),
                accepted, bad);
    SONDE_CHECK(accepted > 30);
    SONDE_CHECK(bad == 0);
    return true;
}

// The lanes on the very samples the Kotlin decoded, at the scenario's rate.
SONDE_TEST(amateur_lanes_equal_kotlin) {
    SONDE_CHECK(!vectors().scenarios.empty());
    bool ok = true;
    for (const Scenario& s : vectors().scenarios) {
        const std::vector<Complex> iq = amateur_signal::generate(s);
        const LaneResult r = runLanes(s, iq);
        ok = sameLines(s, "lanes", r.lines) && ok;
        std::printf("  %-20s core %.0f Hz: frames %zu/%zu, ok %lld/%lld, rejected %lld/%lld, "
                    "acquisitions %lld/%lld (native/Kotlin)\n",
                    s.name.c_str(), r.core_rate, r.lines.size(), s.telemetry.size(),
                    static_cast<long long>(r.ok), static_cast<long long>(s.counters[0]),
                    static_cast<long long>(r.rejected), static_cast<long long>(s.counters[1]),
                    static_cast<long long>(r.acquisitions), static_cast<long long>(s.counters[2]));
        if (r.ok != s.counters[0] || r.acquisitions != s.counters[2]) ok = false;
#if !SONDE_EMBEDDED
        // Double precision follows the Kotlin operation for operation, so
        // even the failed length / sync hypotheses are the same ones.
        if (r.rejected != s.counters[1]) ok = false;
#endif
        // Block boundaries must not matter.
        const LaneResult odd = runLanes(s, iq, 777);
        if (odd.lines != r.lines || odd.rejected != r.rejected) {
            std::fprintf(stderr, "  %s: result depends on the block size\n", s.name.c_str());
            ok = false;
        }
    }
    SONDE_CHECK(ok);
    return true;
}

// The whole Pipeline: the same payloads keyed at a receiver's input rate and
// 3 kHz off the scenario's tones, through the channelizer and the lanes' own
// boxcars. Different samples from the Kotlin run, so the claim is the decoded
// frames, not the counters.
SONDE_TEST(amateur_pipeline_decodes_the_kotlin_frames) {
    SONDE_CHECK(!vectors().scenarios.empty());
    bool ok = true;
    for (const Scenario& s : vectors().scenarios) {
        Scenario expected = s;
        for (std::string& line : expected.telemetry) line = withoutLeadingDollars(line);
        for (int rate : {250000, 96000}) {
            // The same noise density as the scenario had at its own rate.
            const int sigma = static_cast<int>(
                std::lround(s.sigma_micro * std::sqrt(static_cast<double>(rate) / s.rate)));
            const std::vector<Complex> iq = amateur_signal::generate(
                rate, s.baud_milli, s.tones_milli_hz, amateur_signal::levels(s), s.amp_milli,
                sigma, s.seed + 100);
            for (double bw : {25000.0, 48000.0}) {
                double channel_rate = 0.0;
                const std::vector<std::string> lines = runPipeline(s, iq, rate, bw, &channel_rate);
                char path[96];
                std::snprintf(path, sizeof(path), "pipeline %d S/s, bw %.0f, channel %.0f Hz", rate,
                              bw, channel_rate);
                std::printf("  %-20s %s: %zu of %zu frames\n", s.name.c_str(), path, lines.size(),
                            s.telemetry.size());
                ok = sameLines(expected, path, lines) && ok;
            }
        }
    }
    SONDE_CHECK(ok);
    return true;
}

int main() { return sonde::test::runAll(); }
