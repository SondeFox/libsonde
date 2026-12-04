// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Deterministic DFM17 scene with a per-codeword ground truth, shared by
// bench/decoder_quality_bench.cpp and tests/test_decoder_trust.cpp:
//   makeDfmTruth(frames)  the transmitted frames (CONF rotation [0,1,2,X],
//                         X = 3..A, idle 9, serial halves on 0xA alternating
//                         per visit; nine-channel DAT cycle of a moving sonde)
//                         plus the exact sets of values that were sent;
//   makeDfmScene(...)     Gaussian-filtered 2FSK at any rate with AWGN at a
//                         C/N in 10 kHz, the composite at a fixed RMS (CU8
//                         round trip above 100 kS/s);
//   auditFrame(...)       which transmitted frame a received one is, and
//                         which of its codewords were miscorrected.
// Env DQB_CONF=stress sends a serial half in 2 of 3 frames; env DQB_BT sets
// the Gaussian BT (default 1.0 at the chip rate).

#ifndef SONDE_TESTS_DFM_QUALITY_SCENE_H
#define SONDE_TESTS_DFM_QUALITY_SCENE_H

#include "civil_time.h"
#include "dfm_frame_builder.h"
#include "pipeline.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

namespace sonde::test {

inline uint64_t splitmix(uint64_t& s) {
    uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

struct Gauss {
    uint64_t s;
    bool have = false;
    double spare = 0.0;
    explicit Gauss(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 7) {}
    double uniform() { return (static_cast<double>(splitmix(s) >> 11) + 1.0) * (1.0 / 9007199254740992.0); }
    double operator()() {
        if (have) {
            have = false;
            return spare;
        }
        const double r = std::sqrt(-2.0 * std::log(uniform()));
        const double t = 2.0 * M_PI * uniform();
        spare = r * std::sin(t);
        have = true;
        return r * std::cos(t);
    }
};

inline double cu8(double x) {
    double u = std::nearbyint(x * 128.0 + 127.4);
    u = std::min(255.0, std::max(0.0, u));
    return static_cast<double>((static_cast<float>(u) - 127.4f) / 128.0f);
}

// ---------------------------------------------------------------------------
// DFM
// ---------------------------------------------------------------------------

constexpr uint32_t kDfmSerial = 25045244u;
constexpr const char* kDfmSerialStr = "25045244";
constexpr int kDatCycle = 9; // DAT channels 0..8, one cycle per second

inline uint32_t packDate(int64_t ms) {
    const int64_t s = ms / 1000;
    int64_t days = s / 86400;
    const int64_t sod = s % 86400;
    // civil from days (inverse of daysFromCivil; Howard Hinnant's
    // public-domain date algorithm)
    days += 719468;
    const int64_t era = days / 146097;
    const unsigned doe = static_cast<unsigned>(days - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int y = static_cast<int>(yoe) + static_cast<int>(era) * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    const unsigned d = doy - (153 * mp + 2) / 5 + 1;
    const unsigned m = mp < 10 ? mp + 3 : mp - 9;
    y += (m <= 2);
    const int hour = static_cast<int>(sod / 3600);
    const int minute = static_cast<int>((sod / 60) % 60);
    return (uint32_t(y) << 20) | (uint32_t(m) << 16) | (uint32_t(d) << 11) |
           (uint32_t(hour) << 6) | uint32_t(minute);
}

struct DfmFrame {
    uint8_t bits[280];
    uint8_t conf[7];
    uint8_t dat[2][13];
};

struct DfmTruth {
    std::vector<DfmFrame> frames;
    std::set<int32_t> lat, lon, alt;
    std::set<int64_t> ts;
    std::map<int64_t, std::array<int32_t, 3>> fix; // ts -> lat, lon, alt
};

inline void fillConf(uint8_t nib[7], uint8_t ch, uint32_t payload) {
    nib[0] = ch;
    for (int i = 0; i < 6; ++i) nib[1 + i] = uint8_t((payload >> (20 - 4 * i)) & 0xF);
}

// Frame f of the scene. The CONF rotation and the DAT cycle are the measured
// structure (dfm_decoder.cpp survey); the values are synthetic.
inline DfmTruth makeDfmTruth(int frames) {
    DfmTruth t;
    // DQB_CONF=stress: the CONF block cycles [idle 9, serial hi, serial lo]
    // every three frames (the dfm_lane_bench scene), ~21x the serial-half
    // rate of the real rotation: a false-serial stress test.
    const char* confMode = std::getenv("DQB_CONF");
    const bool stress = confMode != nullptr && std::string(confMode) == "stress";
    // 2026-07-15 23:01:30Z, a minute rollover arrives after 30 s.
    const int64_t t0 = (daysFromCivil(2026, 7, 15) * 86400 + 23 * 3600 + 60 + 30) * 1000;
    t.frames.resize(static_cast<size_t>(frames));
    for (int f = 0; f < frames; ++f) {
        DfmFrame& fr = t.frames[static_cast<size_t>(f)];
        // CONF: [0, 1, 2, X], X = 3..A; 0xA alternates the serial halves.
        const int sub = f % 4;
        const int x = 3 + (f / 4) % 8;
        const int ch = stress ? (f % 3 == 0 ? 9 : 0xA) : (sub < 3 ? sub : x);
        switch (ch) {
        case 0: fillConf(fr.conf, 0, 0xA46866u + uint32_t(f % 7)); break;   // thermistor
        case 1: fillConf(fr.conf, 1, 0xA17E00u + uint32_t(f % 5)); break;
        case 2: fillConf(fr.conf, 2, 0xA2C400u + uint32_t(f % 3)); break;
        case 3: fillConf(fr.conf, 3, 0xB3359Au); break;                    // ref offset
        case 4: fillConf(fr.conf, 4, 0x9CFBC2u); break;                    // ref scale
        case 5: fillConf(fr.conf, 5, 0x015030u); break;                    // battery mV
        case 6: fillConf(fr.conf, 6, 0x07C3A0u); break;
        case 7: fillConf(fr.conf, 7, 0x001B70u); break;
        case 8: fillConf(fr.conf, 8, 0x07E900u); break;
        case 9: fillConf(fr.conf, 9, 0x000000u); break;                    // idle
        default: {
            const int visit = stress ? (f % 3) - 1 : f / 32;
            if (visit % 2 == 0) {
                fillConfSerialHalf(fr.conf, 0xA, uint16_t(kDfmSerial >> 16), 0);
            } else {
                fillConfSerialHalf(fr.conf, 0xA, uint16_t(kDfmSerial & 0xFFFF), 1);
            }
            break;
        }
        }
        for (int k = 0; k < 2; ++k) {
            const int g = 2 * f + k;
            const int c = g / kDatCycle;
            const int dch = g % kDatCycle;
            const int64_t ms = t0 + int64_t(c) * 1000;
            const double s = c;
            const int32_t lat = int32_t(std::llround((48.1 + 2.1e-5 * s) * 1e7));
            const int32_t lon = int32_t(std::llround((11.6 + 3.3e-5 * s) * 1e7));
            const int32_t alt = int32_t(std::llround((12000.0 + 5.1 * s) * 100.0));
            uint32_t hi = 0;
            uint16_t lo = 0;
            switch (dch) {
            case 0: hi = 0x0000C000u; lo = uint16_t(c & 0xFF); break;
            case 1: hi = 0; lo = uint16_t(ms % 60000); break;
            case 2: hi = uint32_t(lat); lo = uint16_t(950 + c % 50); break;
            case 3: hi = uint32_t(lon); lo = uint16_t(9000 + c % 100); break;
            case 4: hi = uint32_t(alt); lo = uint16_t(510); break;
            case 5: hi = 0x12345600u + uint32_t(c); lo = 0x0101; break;
            case 6: hi = 0x0ABCDE00u + uint32_t(c); lo = 0x0202; break;
            case 7: hi = 0x00FEDC00u + uint32_t(c); lo = 0x0303; break;
            default: hi = packDate(ms); lo = 0x1300; break;
            }
            fillDat(fr.dat[k], hi, lo, uint8_t(dch));
            if (dch == 2) t.lat.insert(lat);
            if (dch == 3) t.lon.insert(lon);
            if (dch == 4) t.alt.insert(alt);
            if (dch == 1) {
                t.ts.insert(ms);
                t.fix[ms] = {lat, lon, alt};
            }
        }
        buildDfmFrame(fr.bits, fr.conf, fr.dat[0], fr.dat[1]);
    }
    return t;
}

struct DfmScene {
    std::vector<Complex> iq;
    size_t lead = 0;
    double spc = 0.0; // input samples per chip
};

// Gaussian-filtered (BT 1.0 at the chip rate; env DQB_BT overrides: 0.5
// costs Manchester ~50 % of the frames even at 9 dB) Manchester 2FSK, random chips before/after the
// frames (a DFM never stops modulating), AWGN at C/N in 10 kHz, composite
// held at total_rms per component.
inline DfmScene makeDfmScene(const DfmTruth& t, double rate, double offsetHz, double cnDb,
                      uint64_t seed, bool noiseOnly = false) {
    std::vector<int8_t> chips;
    uint64_t rs = seed * 7919u + 13u;
    const int leadChips = 600, tailChips = 600;
    for (int i = 0; i < leadChips; ++i) chips.push_back((splitmix(rs) & 1u) ? 1 : -1);
    for (const auto& fr : t.frames) {
        for (int i = 0; i < 280; ++i) {
            chips.push_back(fr.bits[i] ? -1 : 1); // bit 1 -> chips 01
            chips.push_back(fr.bits[i] ? 1 : -1);
        }
    }
    for (int i = 0; i < tailChips; ++i) chips.push_back((splitmix(rs) & 1u) ? 1 : -1);

    DfmScene sc;
    sc.spc = rate / (2500.0 * (1.0 + 30e-6));
    sc.lead = static_cast<size_t>(leadChips * sc.spc);
    const size_t n = static_cast<size_t>(chips.size() * sc.spc);
    // Gaussian pulse over [-2, 3) chips (rs41_scene.h construction).
    constexpr int kRes = 64;
    const double bt = std::getenv("DQB_BT") ? std::atof(std::getenv("DQB_BT")) : 1.0;
    const double sigma = std::sqrt(std::log(2.0)) / (2.0 * M_PI * bt);
    std::vector<double> pulse(5 * kRes + 1);
    for (size_t i = 0; i < pulse.size(); ++i) {
        const double u = static_cast<double>(i) / kRes - 2.0;
        pulse[i] = 0.5 * (std::erf(u / (sigma * std::sqrt(2.0))) -
                          std::erf((u - 1.0) / (sigma * std::sqrt(2.0))));
    }
    constexpr double kTotalRms = 0.25;
    const double cn = std::pow(10.0, cnDb / 10.0);
    const double sOverA = std::sqrt(rate / (2.0 * 10000.0 * cn));
    double amp = kTotalRms / std::sqrt(0.5 + sOverA * sOverA);
    double sig = amp * sOverA;
    if (noiseOnly) {
        amp = 0.0;
        sig = kTotalRms;
    }
    const bool quant = rate > 100000.0;
    Gauss g(seed);
    sc.iq.resize(n);
    double ph = 0.0;
    const double dev = 2.0 * M_PI * 2400.0 / rate;
    const double off = 2.0 * M_PI * offsetHz / rate;
    for (size_t i = 0; i < n; ++i) {
        const double u = static_cast<double>(i) / sc.spc;
        const long k0 = static_cast<long>(u);
        double fq = 0.0;
        for (long k = k0 - 2; k <= k0 + 2; ++k) {
            if (k < 0 || static_cast<size_t>(k) >= chips.size()) continue;
            const double x = (u - static_cast<double>(k) + 2.0) * kRes;
            if (x < 0.0 || x >= static_cast<double>(pulse.size() - 1)) continue;
            const size_t xi = static_cast<size_t>(x);
            const double fr = x - static_cast<double>(xi);
            fq += chips[static_cast<size_t>(k)] * (pulse[xi] + (pulse[xi + 1] - pulse[xi]) * fr);
        }
        ph += off + dev * fq;
        if (ph > M_PI) ph -= 2.0 * M_PI;
        if (ph < -M_PI) ph += 2.0 * M_PI;
        double re = amp * std::cos(ph) + sig * g();
        double im = amp * std::sin(ph) + sig * g();
        if (quant) {
            re = cu8(re);
            im = cu8(im);
        }
        sc.iq[i] = Complex(static_cast<float>(re), static_cast<float>(im));
    }
    return sc;
}

inline void hexToBits(const std::string& hex, uint8_t bits[280]) {
    std::memset(bits, 0, 280);
    for (size_t i = 0; i < hex.size() && i < 70; ++i) {
        const char c = hex[i];
        const int v = (c >= '0' && c <= '9') ? c - '0' : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : 0;
        for (int b = 0; b < 4; ++b) bits[4 * i + b] = uint8_t((v >> (3 - b)) & 1);
    }
}

// Hamming(8,4) as in dfm_decoder.cpp: corrected nibble, -1 uncorrectable;
// `corrected` = non-zero syndrome.
inline int ham84(const uint8_t* q, int w, bool& corrected) {
    uint8_t d[4] = {q[0], q[w], q[2 * w], q[3 * w]};
    const int s0 = d[1] ^ d[2] ^ d[3] ^ q[4 * w];
    const int s1 = d[0] ^ d[2] ^ d[3] ^ q[5 * w];
    const int s2 = d[0] ^ d[1] ^ d[3] ^ q[6 * w];
    const int s3 = d[0] ^ d[1] ^ d[2] ^ q[7 * w];
    const int wt = s0 + s1 + s2 + s3;
    corrected = wt != 0;
    if (wt == 3) {
        if (!s0) d[0] ^= 1;
        else if (!s1) d[1] ^= 1;
        else if (!s2) d[2] ^= 1;
        else d[3] ^= 1;
    } else if (wt != 0 && wt != 1) {
        return -1;
    }
    return (d[0] << 3) | (d[1] << 2) | (d[2] << 1) | d[3];
}

struct FrameAudit {
    int tx = -1;      // transmitted frame index
    int dist = 999;   // bit distance to it
    int corr[3] = {}; // corrected codewords per block (CONF, DAT1, DAT2)
    int mis[3] = {};  // miscorrected codewords per block
    unsigned misMask[3] = {}; // which codewords (bit c = codeword c)
    uint8_t confCh = 0;
    uint8_t datCh[2] = {}; // decoded DAT channel nibbles
};

inline FrameAudit auditFrame(const DfmTruth& t, const std::string& hex) {
    FrameAudit a;
    uint8_t rx[280];
    hexToBits(hex, rx);
    for (size_t f = 0; f < t.frames.size(); ++f) {
        int d = 0;
        for (int i = 0; i < 280 && d < a.dist; ++i) d += rx[i] != t.frames[f].bits[i];
        if (d < a.dist) {
            a.dist = d;
            a.tx = static_cast<int>(f);
        }
    }
    if (a.tx < 0) return a;
    const DfmFrame& tx = t.frames[static_cast<size_t>(a.tx)];
    const int start[3] = {16, 72, 176}, width[3] = {7, 13, 13};
    for (int b = 0; b < 3; ++b) {
        for (int c = 0; c < width[b]; ++c) {
            bool corrected = false;
            const int v = ham84(rx + start[b] + c, width[b], corrected);
            if (corrected) ++a.corr[b];
            const uint8_t want = b == 0 ? tx.conf[c] : tx.dat[b - 1][c];
            if (v >= 0 && v != want) {
                ++a.mis[b];
                a.misMask[b] |= 1u << c;
            }
        }
    }
    bool dummy;
    a.confCh = uint8_t(ham84(rx + 16, 7, dummy) & 0xF);
    a.datCh[0] = uint8_t(ham84(rx + 72 + 12, 13, dummy) & 0xF);
    a.datCh[1] = uint8_t(ham84(rx + 176 + 12, 13, dummy) & 0xF);
    return a;
}

} // namespace sonde::test

#endif // SONDE_TESTS_DFM_QUALITY_SCENE_H
