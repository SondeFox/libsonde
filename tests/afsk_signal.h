// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Test support only.
//
// The C++ half of the Kotlin <-> C++ equivalence oracle.
//
// testdata/golden/afsk/afsk_equivalence.tsv is exported by the SondeFox app's
// Kotlin test AfskNativeEquivalenceExport (not part of this repository), which
// runs the real Kotlin decoders. Tab-separated lines:
//
//   S name kind rate baud_mBd mark_mHz space_mHz deviation_Hz offset_Hz
//     amp_milli sigma_micro seed frequency_Hz clock_ms lead_idle gap_idle
//     tail_idle                       one scenario (kind = imet | c50)
//   B <hex>                           one burst of bytes sent as 8N1 UART
//   T type serial confirmed timestamp_ms lat lon alt speed heading climb
//     temperature humidity pressure battery sats frame_counter hdop type_code
//                                     one telemetry the Kotlin chain produced
//   C ...                             Kotlin packet counters (imet: ok, crc
//                                     failures; c50: ok, ok inverted, failures)
//   X                                 end of scenario
//
// In a T line doubles are the raw IEEE-754 bits in hex, floats likewise,
// "nan" stands for any NaN, speed / heading / climb / hdop are rounded to
// 1e-6 (floor(v * 1e6 + 0.5)), "-" marks an absent serial, hdop or type code.
//
// generate() mirrors AfskEquivalenceSignal.generate in that Kotlin file
// operation for operation: integer phase accumulators, a polynomial sine and
// an integer noise source, so only IEEE-754 add / subtract / multiply /
// divide / floor are involved and both languages get the same float samples
// bit for bit. Contraction must stay off (the JVM never fuses).

#ifndef SONDE_TEST_AFSK_SIGNAL_H
#define SONDE_TEST_AFSK_SIGNAL_H

#include "types.h"

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

namespace sonde::test::afsk_signal {

using Complex = std::complex<float>;

struct Scenario {
    std::string name;
    std::string kind;
    int     rate = 0;
    int64_t baud_milli = 0;
    int64_t mark_milli_hz = 0;
    int64_t space_milli_hz = 0;
    int     deviation_hz = 0;
    int     offset_hz = 0;
    int     amp_milli = 0;
    int     sigma_micro = 0;
    int64_t seed = 0;
    int64_t frequency_hz = 0;
    int64_t clock_ms = 0;
    int     lead_idle = 0, gap_idle = 0, tail_idle = 0;
    std::vector<std::vector<uint8_t>> bursts;
    std::vector<std::string> telemetry;     // expected T lines, in order
    std::vector<int64_t> counters;          // the C line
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

inline bool loadScenarios(const std::string& path, std::vector<Scenario>& out) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    Scenario cur;
    bool open = false;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        const std::vector<std::string> c = splitTabs(line);
        if (c[0] == "S") {
            if (c.size() != 17) return false;
            cur = Scenario();
            open = true;
            cur.name = c[1];
            cur.kind = c[2];
            cur.rate = std::stoi(c[3]);
            cur.baud_milli = std::stoll(c[4]);
            cur.mark_milli_hz = std::stoll(c[5]);
            cur.space_milli_hz = std::stoll(c[6]);
            cur.deviation_hz = std::stoi(c[7]);
            cur.offset_hz = std::stoi(c[8]);
            cur.amp_milli = std::stoi(c[9]);
            cur.sigma_micro = std::stoi(c[10]);
            cur.seed = std::stoll(c[11]);
            cur.frequency_hz = std::stoll(c[12]);
            cur.clock_ms = std::stoll(c[13]);
            cur.lead_idle = std::stoi(c[14]);
            cur.gap_idle = std::stoi(c[15]);
            cur.tail_idle = std::stoi(c[16]);
        } else if (c[0] == "B" && open && c.size() == 2) {
            std::vector<uint8_t> bytes;
            for (size_t i = 0; i + 1 < c[1].size(); i += 2) {
                bytes.push_back(static_cast<uint8_t>(
                    std::stoi(c[1].substr(i, 2), nullptr, 16)));
            }
            cur.bursts.push_back(std::move(bytes));
        } else if (c[0] == "T" && open) {
            cur.telemetry.push_back(line);
        } else if (c[0] == "C" && open) {
            for (size_t i = 1; i < c.size(); ++i) cur.counters.push_back(std::stoll(c[i]));
        } else if (c[0] == "X" && open) {
            out.push_back(std::move(cur));
            open = false;
        } else {
            return false;
        }
    }
    return !open && !out.empty();
}

// sin(2*pi*phase/2^32): quarter-wave folding + degree-11 Taylor polynomial.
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

// Generic form (also used by the unit tests with their own byte streams).
inline std::vector<Complex> generate(
    int rate, int64_t baud_milli, int64_t mark_milli_hz, int64_t space_milli_hz,
    int deviation_hz, int offset_hz, int amp_milli, int sigma_micro, int64_t seed,
    int lead_idle, int gap_idle, int tail_idle,
    const std::vector<std::vector<uint8_t>>& bursts) {
    // 8N1, LSB first: idle marks, then start(0) + 8 data bits + stop(1).
    std::vector<uint8_t> bits;
    bits.insert(bits.end(), static_cast<size_t>(lead_idle), 1);
    for (size_t index = 0; index < bursts.size(); ++index) {
        if (index > 0) bits.insert(bits.end(), static_cast<size_t>(gap_idle), 1);
        for (uint8_t b : bursts[index]) {
            bits.push_back(0);
            for (int i = 0; i < 8; ++i) bits.push_back((b >> i) & 1);
            bits.push_back(1);
        }
    }
    bits.insert(bits.end(), static_cast<size_t>(tail_idle), 1);

    const int64_t kMask = 0xFFFFFFFFLL;
    const int64_t kQuarter = 0x40000000LL;
    const int64_t rate_milli = static_cast<int64_t>(rate) * 1000;
    const int64_t total =
        (static_cast<int64_t>(bits.size()) * rate_milli + baud_milli - 1) / baud_milli;
    const int64_t mark_step = mark_milli_hz * 4294967296LL / rate_milli;
    const int64_t space_step = space_milli_hz * 4294967296LL / rate_milli;
    const double dev_scale =
        static_cast<double>(static_cast<int64_t>(deviation_hz) * 4294967296LL / rate);
    const int64_t off_step = static_cast<int64_t>(offset_hz) * 4294967296LL / rate;
    const double amp = amp_milli / 1000.0;
    const double sigma = sigma_micro / 1000000.0;

    uint64_t state = static_cast<uint64_t>(seed);
    const auto noise = [&state]() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        int64_t sum = static_cast<int64_t>((state >> 48) & 0xFFFF) +
                      static_cast<int64_t>((state >> 32) & 0xFFFF);
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        sum += static_cast<int64_t>((state >> 48) & 0xFFFF) +
               static_cast<int64_t>((state >> 32) & 0xFFFF);
        return static_cast<double>(sum - 131070) / 37837.0;
    };

    std::vector<Complex> iq(static_cast<size_t>(total));
    int64_t tone = 0, carrier = 0;
    for (int64_t n = 0; n < total; ++n) {
        const bool bit = bits[static_cast<size_t>((n * baud_milli) / rate_milli)] != 0;
        tone = (tone + (bit ? mark_step : space_step)) & kMask;
        const double audio = sinTurn(tone);
        const int64_t inc = static_cast<int64_t>(std::floor(dev_scale * audio + 0.5));
        carrier = (carrier + off_step + inc) & kMask;
        const double i = amp * sinTurn(carrier + kQuarter) + sigma * noise();
        const double q = amp * sinTurn(carrier) + sigma * noise();
        iq[static_cast<size_t>(n)] =
            Complex(static_cast<float>(i), static_cast<float>(q));
    }
    return iq;
}

inline std::vector<Complex> generate(const Scenario& s) {
    return generate(s.rate, s.baud_milli, s.mark_milli_hz, s.space_milli_hz,
                    s.deviation_hz, s.offset_hz, s.amp_milli, s.sigma_micro, s.seed,
                    s.lead_idle, s.gap_idle, s.tail_idle, s.bursts);
}

// Plain quadrature discriminator, as a host that only has FM audio would
// supply it: arg(x[n] * conj(x[n-1])).
inline std::vector<float> discriminate(const std::vector<Complex>& iq) {
    std::vector<float> audio(iq.size());
    Complex prev(1.0f, 0.0f);
    for (size_t i = 0; i < iq.size(); ++i) {
        const Complex g = iq[i] * std::conj(prev);
        audio[i] = std::atan2(g.imag(), g.real());
        prev = iq[i];
    }
    return audio;
}

inline std::string bitsOf(double v) {
    if (std::isnan(v)) return "nan";
    uint64_t u;
    std::memcpy(&u, &v, sizeof(u));
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%llx", static_cast<unsigned long long>(u));
    return buf;
}

inline std::string bitsOf(float v) {
    if (std::isnan(v)) return "nan";
    uint32_t u;
    std::memcpy(&u, &v, sizeof(u));
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%x", static_cast<unsigned>(u));
    return buf;
}

inline std::string microOf(double v) {
    if (std::isnan(v)) return "nan";
    return std::to_string(static_cast<long long>(std::floor(v * 1e6 + 0.5)));
}

// The T line of one native telemetry (same columns as the Kotlin exporter).
inline std::string telemetryLine(const sonde::Telemetry& t) {
    const char* type = "?";
    switch (t.type) {
        case sonde::Type::iMet:  type = "IMET"; break;
        case sonde::Type::iMet1: type = "IMET1"; break;
        case sonde::Type::iMet4: type = "IMET4"; break;
        case sonde::Type::C50:   type = "C50"; break;
        default: break;
    }
    std::string hdop = "-", type_code = "-";
    for (int i = 0; i < t.raw_channel_count; ++i) {
        if (std::strcmp(t.raw_channels[i].name, "hdop") == 0) {
            hdop = microOf(t.raw_channels[i].value);
        } else if (std::strcmp(t.raw_channels[i].name, "c50_type_code") == 0) {
            type_code = std::to_string(static_cast<long long>(t.raw_channels[i].value));
        }
    }
    std::ostringstream o;
    o << "T\t" << type << '\t' << (t.serial.empty() ? "-" : t.serial) << '\t'
      << (t.serial_confirmed ? "1" : "0") << '\t' << t.timestamp_utc_ms << '\t'
      << bitsOf(t.latitude_deg) << '\t' << bitsOf(t.longitude_deg) << '\t'
      << bitsOf(t.altitude_meters) << '\t' << microOf(t.speed_mps) << '\t'
      << microOf(t.heading_deg) << '\t' << microOf(t.climb_rate_mps) << '\t'
      << bitsOf(t.temperature_c) << '\t' << bitsOf(t.humidity_pct) << '\t'
      << bitsOf(t.pressure_hpa) << '\t' << bitsOf(t.battery_v) << '\t' << t.sats
      << '\t' << t.frame_counter << '\t' << hdop << '\t' << type_code;
    return o.str();
}

} // namespace sonde::test::afsk_signal

#endif // SONDE_TEST_AFSK_SIGNAL_H
