// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Test-only: the reader of
// testdata/golden/amateur/amateur_equivalence.tsv and the deterministic test
// transmitter, which mirrors the signal generator of the app's Kotlin exporter
// (AmateurNativeEquivalenceExport, not part of this repository) operation for
// operation (integer phase accumulators, a polynomial sine, an integer noise
// source: only IEEE-754 add, subtract, multiply and divide), so both languages
// produce the same float samples.
//
// File format, one record per line, tab separated, '#' comments. Text is
// UTF-8 with '%', '~', controls, DEL and non-ASCII bytes as %XX; "~" alone is
// the empty string. f64 / f32 are the IEEE-754 bit pattern in hex without
// padding, "nan" for an absent value.
//
//   I text                    the payload-ID list the Kotlin decoders used
//   G text result             HorusPayloadIds.parse: "id=callsign;..." or "-"
//   E rawhex wirehex          HorusL2.encode
//   L rawbytes wirehex (rawhex corrected | "-")       HorusL2.decode
//   P hex corrected (PACKET | "-")                    HorusPacketDecoder.decode
//     PACKET: version payload_id callsign frame hour minute second
//       time_of_day lat lon alt speed sats temperature battery climb
//       pressure humidity via upload_allowed internal_c custom_len
//       corrected rawhex
//   U text (SENTENCE | "-")                           OpenStratoKitSentence.parse
//     SENTENCE: callsign packet hour minute second lat lon alt battery
//       temperature humidity sats has_custom sentence(text)
//   S name kind rate baud_milli tones_milli_hz(comma list) amp_milli
//     sigma_micro seed frequency_hz clock_ms lead gap tail
//   B payload(text)           horus: raw packet hex; rtty: the sentence
//   T TELEMETRY               one per frame the Kotlin lane published
//     TELEMETRY: type serial subtype timestamp_ms lat lon alt speed heading
//       climb (f64) temp humidity pressure battery (f32) sats frame crc
//       serial_confirmed epoch_complete raw_frame_hex payload_id
//       payload_callsign baud_rate time_of_day
//   C ok rejected acquisitions
//   X                         end of scenario

#ifndef SONDE_TEST_AMATEUR_SIGNAL_H
#define SONDE_TEST_AMATEUR_SIGNAL_H

#include "horus_decoder.h"
#include "types.h"

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

namespace sonde::test::amateur_signal {

using Complex = std::complex<float>;

struct Scenario {
    std::string name;
    std::string kind;                 // "horus" or "rtty"
    int     rate = 0;
    int64_t baud_milli = 0;
    std::vector<int64_t> tones_milli_hz;
    int     amp_milli = 0;
    int     sigma_micro = 0;
    int64_t seed = 0;
    int64_t frequency_hz = 0;
    int64_t clock_ms = 0;
    int     lead = 0, gap = 0, tail = 0;
    std::vector<std::string> payloads;
    std::vector<std::string> telemetry;     // expected T lines, in order
    std::vector<int64_t> counters;
};

struct Vectors {
    std::string registry;
    std::vector<std::vector<std::string>> registry_cases, encode, link, packets, sentences;
    std::vector<Scenario> scenarios;
};

inline std::vector<std::string> splitTabs(const std::string& line) {
    std::vector<std::string> out;
    size_t at = 0;
    for (;;) {
        const size_t tab = line.find('\t', at);
        out.push_back(line.substr(at, tab == std::string::npos ? tab : tab - at));
        if (tab == std::string::npos) break;
        at = tab + 1;
    }
    return out;
}

inline std::string text(const std::string& v) {
    if (v == "~") return std::string();
    std::string out;
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i] == '%' && i + 2 < v.size()) {
            out.push_back(static_cast<char>(std::stoi(v.substr(i + 1, 2), nullptr, 16)));
            i += 2;
        } else {
            out.push_back(v[i]);
        }
    }
    return out;
}

inline std::vector<uint8_t> unhex(const std::string& h) {
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i + 1 < h.size(); i += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoi(h.substr(i, 2), nullptr, 16)));
    }
    return bytes;
}

inline std::string hex(const uint8_t* b, size_t n) {
    static const char kHex[] = "0123456789ABCDEF";
    std::string out;
    for (size_t i = 0; i < n; ++i) {
        out.push_back(kHex[b[i] >> 4]);
        out.push_back(kHex[b[i] & 15]);
    }
    return out;
}

inline std::string bits(double v) {
    if (std::isnan(v)) return "nan";
    uint64_t u;
    std::memcpy(&u, &v, sizeof u);
    char buf[24];
    std::snprintf(buf, sizeof buf, "%llx", static_cast<unsigned long long>(u));
    return buf;
}

inline std::string bits(float v) {
    if (std::isnan(v)) return "nan";
    uint32_t u;
    std::memcpy(&u, &v, sizeof u);
    char buf[16];
    std::snprintf(buf, sizeof buf, "%x", static_cast<unsigned>(u));
    return buf;
}

inline bool load(const std::string& path, Vectors& out) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    Scenario cur;
    bool open = false;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        const std::vector<std::string> c = splitTabs(line);
        if (c[0] == "I" && c.size() == 2) {
            out.registry = text(c[1]);
        } else if (c[0] == "G" && c.size() == 3) {
            out.registry_cases.push_back(c);
        } else if (c[0] == "E" && c.size() == 3) {
            out.encode.push_back(c);
        } else if (c[0] == "L") {
            out.link.push_back(c);
        } else if (c[0] == "P") {
            out.packets.push_back(c);
        } else if (c[0] == "U") {
            out.sentences.push_back(c);
        } else if (c[0] == "S") {
            if (c.size() != 14) return false;
            cur = Scenario();
            open = true;
            cur.name = c[1];
            cur.kind = c[2];
            cur.rate = std::stoi(c[3]);
            cur.baud_milli = std::stoll(c[4]);
            size_t at = 0;
            for (;;) {
                const size_t comma = c[5].find(',', at);
                cur.tones_milli_hz.push_back(std::stoll(c[5].substr(at, comma - at)));
                if (comma == std::string::npos) break;
                at = comma + 1;
            }
            cur.amp_milli = std::stoi(c[6]);
            cur.sigma_micro = std::stoi(c[7]);
            cur.seed = std::stoll(c[8]);
            cur.frequency_hz = std::stoll(c[9]);
            cur.clock_ms = std::stoll(c[10]);
            cur.lead = std::stoi(c[11]);
            cur.gap = std::stoi(c[12]);
            cur.tail = std::stoi(c[13]);
        } else if (c[0] == "B" && open && c.size() == 2) {
            cur.payloads.push_back(text(c[1]));
        } else if (c[0] == "T" && open) {
            cur.telemetry.push_back(line);
        } else if (c[0] == "C" && open) {
            for (size_t i = 1; i < c.size(); ++i) cur.counters.push_back(std::stoll(c[i]));
        } else if (c[0] == "X" && open) {
            out.scenarios.push_back(std::move(cur));
            open = false;
        } else {
            return false;
        }
    }
    return !open && !out.scenarios.empty();
}

inline double sinTurn(int64_t phase) {
    double t = static_cast<double>(phase & 0xFFFFFFFFLL) / 4294967296.0;
    if (t >= 0.5) t -= 1.0;
    if (t > 0.25) t = 0.5 - t;
    else if (t < -0.25) t = -0.5 - t;
    const double y = t * 6.283185307179586;
    const double y2 = y * y;
    double p = -2.505210838544172e-8;
    p = p * y2 + 2.755731922398589e-6;
    p = p * y2 - 1.984126984126984e-4;
    p = p * y2 + 8.333333333333333e-3;
    p = p * y2 - 0.16666666666666666;
    p = p * y2 + 1.0;
    return y * p;
}

// Horus Binary symbols: preamble cycling 0,1,2,3, then per packet the sync
// 0x2424 and the link-layer frame, most significant dibit first.
inline std::vector<int> horusLevels(const std::vector<std::string>& packets_hex, int lead,
                                    int gap, int tail) {
    std::vector<int> out;
    auto preamble = [&out](int n) {
        for (int i = 0; i < n; ++i) out.push_back(static_cast<int>(out.size() & 3));
    };
    auto byte = [&out](int b) {
        for (int shift : {6, 4, 2, 0}) out.push_back((b >> shift) & 3);
    };
    preamble(lead);
    for (size_t index = 0; index < packets_hex.size(); ++index) {
        if (index > 0) preamble(gap);
        const std::vector<uint8_t> raw = unhex(packets_hex[index]);
        const horus::L2Profile* profile = horus::profileForRawBytes(raw.size());
        if (profile == nullptr) continue;
        uint8_t wire[horus::kMaxWireBytes];
        horus::l2Encode(raw.data(), raw.size(), *profile, wire);
        byte(0x24);
        byte(0x24);
        for (int i = 0; i < profile->wire_bytes; ++i) byte(wire[i]);
    }
    preamble(tail);
    return out;
}

// RTTY bits (1 mark, 0 space, -1 carrier off): silence, then per sentence an
// idle mark, the text and CR LF as 7-bit characters (start, LSB first, two
// stops), and silence.
inline std::vector<int> rttyLevels(const std::vector<std::string>& texts, int lead, int gap,
                                   int tail) {
    std::vector<int> out;
    out.insert(out.end(), static_cast<size_t>(tail), -1);
    for (const std::string& t : texts) {
        out.insert(out.end(), static_cast<size_t>(lead), 1);
        for (char ch : t + "\r\n") {
            out.push_back(0);
            for (int bit = 0; bit < 7; ++bit) out.push_back((ch >> bit) & 1);
            out.push_back(1);
            out.push_back(1);
        }
        out.insert(out.end(), static_cast<size_t>(gap), -1);
    }
    return out;
}

inline std::vector<int> levels(const Scenario& s) {
    return s.kind == "horus" ? horusLevels(s.payloads, s.lead, s.gap, s.tail)
                             : rttyLevels(s.payloads, s.lead, s.gap, s.tail);
}

// Continuous-phase keying of `levels` (index into the tones, -1 = off), with
// every tone moved by offset_milli_hz (0 for the Kotlin-identical signal).
inline std::vector<Complex> generate(int rate, int64_t baud_milli,
                                     const std::vector<int64_t>& tones_milli_hz,
                                     const std::vector<int>& levels, int amp_milli,
                                     int sigma_micro, int64_t seed,
                                     int64_t offset_milli_hz = 0) {
    const int64_t kMask = 0xFFFFFFFFLL;
    const int64_t kQuarter = 0x40000000LL;
    const int64_t rate_milli = static_cast<int64_t>(rate) * 1000;
    const int64_t total =
        (static_cast<int64_t>(levels.size()) * rate_milli + baud_milli - 1) / baud_milli;
    std::vector<int64_t> steps;
    for (int64_t hz : tones_milli_hz) {
        steps.push_back((hz + offset_milli_hz) * 4294967296LL / rate_milli);
    }
    const double amp = amp_milli / 1000.0;
    const double sigma = sigma_micro / 1000000.0;
    uint64_t state = static_cast<uint64_t>(seed);
    auto noise = [&state]() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        int64_t sum = static_cast<int64_t>((state >> 48) & 0xFFFF) +
                      static_cast<int64_t>((state >> 32) & 0xFFFF);
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        sum += static_cast<int64_t>((state >> 48) & 0xFFFF) +
               static_cast<int64_t>((state >> 32) & 0xFFFF);
        return static_cast<double>(sum - 131070) / 37837.0;
    };
    std::vector<Complex> iq(static_cast<size_t>(total));
    int64_t phase = 0;
    for (int64_t n = 0; n < total; ++n) {
        const int level = levels[static_cast<size_t>((n * baud_milli) / rate_milli)];
        double i = sigma * noise();
        double q = sigma * noise();
        if (level >= 0) {
            phase = (phase + steps[static_cast<size_t>(level)]) & kMask;
            i += amp * sinTurn(phase + kQuarter);
            q += amp * sinTurn(phase);
        }
        iq[static_cast<size_t>(n)] = Complex(static_cast<float>(i), static_cast<float>(q));
    }
    return iq;
}

inline std::vector<Complex> generate(const Scenario& s) {
    return generate(s.rate, s.baud_milli, s.tones_milli_hz, levels(s), s.amp_milli,
                    s.sigma_micro, s.seed);
}

inline const char* kotlinTypeName(Type t) {
    switch (t) {
        case Type::HorusV1: return "HORUS_V1";
        case Type::HorusV2: return "HORUS_V2";
        case Type::HorusV3: return "HORUS_V3";
        case Type::OpenStratoKit: return "OPENSTRATOKIT";
        default: return "?";
    }
}

// A Telemetry in the T-line format, in the Kotlin SondeTelemetry's terms: the
// openSTRATOkit lane there leaves the Horus-named fields unset.
inline std::string telemetryLine(const Telemetry& t) {
    const bool horus = t.type != Type::OpenStratoKit;
    std::string line = "T";
    auto add = [&line](const std::string& v) { line += '\t'; line += v; };
    add(kotlinTypeName(t.type));
    add(t.serial);
    add(t.subtype.empty() ? "-" : t.subtype);
    add(std::to_string(t.timestamp_utc_ms));
    add(bits(t.latitude_deg)); add(bits(t.longitude_deg)); add(bits(t.altitude_meters));
    add(bits(t.speed_mps)); add(bits(t.heading_deg)); add(bits(t.climb_rate_mps));
    add(bits(t.temperature_c)); add(bits(t.humidity_pct)); add(bits(t.pressure_hpa));
    add(bits(t.battery_v));
    add(std::to_string(t.sats));
    add(std::to_string(t.frame_counter));
    add(t.crc_ok ? "1" : "0");
    add(t.serial_confirmed ? "1" : "0");
    add(t.position_epoch_complete ? "1" : "0");
    add(t.raw_frame_hex.empty() ? "-" : t.raw_frame_hex);
    add(horus && t.payload_id >= 0 ? std::to_string(t.payload_id) : "-");
    add(horus && !t.payload_callsign.empty() ? t.payload_callsign : "-");
    add(horus ? std::to_string(t.baud_rate) : "-");
    add(horus && t.time_of_day_seconds >= 0 ? std::to_string(t.time_of_day_seconds) : "-");
    return line;
}

} // namespace sonde::test::amateur_signal

#endif // SONDE_TEST_AMATEUR_SIGNAL_H
