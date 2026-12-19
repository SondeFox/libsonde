// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: the vectors and scenarios are ported from the first-party
// Kotlin tests of the SondeFox app (ImetDecoderTest, ImetIdentityTest and
// C50DecoderTest); the 22 C50 packets are the ones that test took from a real
// recording. Synthetic positions otherwise.
//
// AFSK lanes: iMet-1/iMet-4 and SRS-C50 framers, the iMet identity and its
// trust gates, the AFSK demodulator's two front ends, and the decoder gate.
// Runs in both numeric profiles.

#include "test_harness.h"
#include "afsk_signal.h"

#include "afsk_demod.h"
#include "afsk_lanes.h"
#include "c50_decoder.h"
#include "civil_time.h"
#include "imet_decoder.h"
#include "multi_demod.h"
#include "numeric_profile.h"
#include "sonde.h"
#include "target_store.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <string>
#include <vector>

using namespace sonde::test;
namespace imet = sonde::imet;
namespace c50 = sonde::c50;
namespace afsk = sonde::afsk;
using sonde::AfskLanes;
using sonde::Telemetry;
using sonde::Type;
using Complex = std::complex<float>;
using Bytes = std::vector<uint8_t>;

namespace {

constexpr double kPi = 3.14159265358979323846;

Bytes operator+(Bytes a, const Bytes& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

int roundToInt(double x) { return static_cast<int>(std::floor(x + 0.5)); }

// ------------------------------------------------------------ iMet builders

Bytes gpsPacket(float lat, float lon, int altM, int sats, int h, int m, int s) {
    Bytes p(18, 0);
    p[0] = 0x01; p[1] = 0x02;
    uint32_t lb, ob;
    std::memcpy(&lb, &lat, 4);
    std::memcpy(&ob, &lon, 4);
    for (int i = 0; i < 4; ++i) {
        p[2 + i] = static_cast<uint8_t>(lb >> (8 * i));
        p[6 + i] = static_cast<uint8_t>(ob >> (8 * i));
    }
    const int alt = altM + 5000;
    p[10] = static_cast<uint8_t>(alt); p[11] = static_cast<uint8_t>(alt >> 8);
    p[12] = static_cast<uint8_t>(sats);
    p[13] = static_cast<uint8_t>(h); p[14] = static_cast<uint8_t>(m);
    p[15] = static_cast<uint8_t>(s);
    const uint16_t c = imet::FrameDecoder::crc16(p.data(), 16);
    p[16] = static_cast<uint8_t>(c >> 8); p[17] = static_cast<uint8_t>(c);
    return p;
}

Bytes ptuPacket(int pcknum, double pHpa, double tC, double uPct, double batV) {
    Bytes p(14, 0);
    p[0] = 0x01; p[1] = 0x01;
    p[2] = static_cast<uint8_t>(pcknum); p[3] = static_cast<uint8_t>(pcknum >> 8);
    const int pr = roundToInt(pHpa * 100);
    p[4] = static_cast<uint8_t>(pr); p[5] = static_cast<uint8_t>(pr >> 8);
    p[6] = static_cast<uint8_t>(pr >> 16);
    const int t = roundToInt(tC * 100);
    p[7] = static_cast<uint8_t>(t); p[8] = static_cast<uint8_t>(t >> 8);
    const int u = roundToInt(uPct * 100);
    p[9] = static_cast<uint8_t>(u); p[10] = static_cast<uint8_t>(u >> 8);
    p[11] = static_cast<uint8_t>(roundToInt(batV * 10));
    const uint16_t c = imet::FrameDecoder::crc16(p.data(), 12);
    p[12] = static_cast<uint8_t>(c >> 8); p[13] = static_cast<uint8_t>(c);
    return p;
}

struct ImetCollector : imet::FrameSink {
    std::vector<imet::Gps> gps;
    std::vector<imet::Ptu> ptu;
    std::vector<bool> results;
    void onImetGps(const imet::Gps& g, const uint8_t*, size_t) override { gps.push_back(g); }
    void onImetPtu(const imet::Ptu& p) override { ptu.push_back(p); }
    void onImetFrameResult(bool ok) override { results.push_back(ok); }
};

int64_t epoch(int y, int mo, int d, int h, int mi, int s) {
    return sonde::daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
}

// 2026-07-27T11:57:41Z, the frame instant of the known-answer vectors.
const int64_t kT = epoch(2026, 7, 27, 11, 57, 41);

// One PTU + GPS frame at an absolute UTC instant; the receiver clock is the
// same instant, so date completion is exercised but neutral.
imet::IdentityResult frameResult(imet::IdentityTracker& tr, int counter,
                                 int64_t epochSeconds, int sats = 9) {
    tr.onPtu(counter);
    const int64_t sod = ((epochSeconds % 86400) + 86400) % 86400;
    return tr.onGps(sats, static_cast<int>(sod / 3600),
                    static_cast<int>((sod / 60) % 60), static_cast<int>(sod % 60),
                    epochSeconds * 1000);
}

std::string frame(imet::IdentityTracker& tr, int counter, int64_t epochSeconds,
                  int sats = 9) {
    return frameResult(tr, counter, epochSeconds, sats).serial;
}

// ------------------------------------------------------------- C50 builders

// Independent checksum: the weighted-sum Fletcher formulation, deliberately
// different from the production running-difference loop.
void refChecksum(int id, const uint8_t p[4], int& a, int& b) {
    a = (id + p[0] + p[1] + p[2] + p[3]) % 256;
    b = 255 - (5 * id + 4 * p[0] + 3 * p[1] + 2 * p[2] + p[3]) % 256;
}

Bytes c50Packet(int id, int32_t payload) {
    const uint32_t u = static_cast<uint32_t>(payload);
    const uint8_t p[4] = {static_cast<uint8_t>(u >> 24), static_cast<uint8_t>(u >> 16),
                          static_cast<uint8_t>(u >> 8), static_cast<uint8_t>(u)};
    int a, b;
    refChecksum(id, p, a, b);
    return Bytes{0x00, 0xFF, static_cast<uint8_t>(id), p[0], p[1], p[2], p[3],
                 static_cast<uint8_t>(a), static_cast<uint8_t>(b)};
}

Bytes c50Float(int id, float v) {
    int32_t bits;
    std::memcpy(&bits, &v, 4);
    return c50Packet(id, bits);
}

// Decimal degrees as the signed NMEA-style DDMM.MMMMM x 1e5.
int32_t nmea(double degrees) {
    const double a = std::fabs(degrees);
    const int whole = static_cast<int>(a);
    const int32_t v = whole * 10000000 +
                      static_cast<int32_t>(std::floor((a - whole) * 60.0 * 1e5 + 0.5));
    return degrees < 0 ? -v : v;
}

Bytes hexPacket(const char* s) {
    Bytes out;
    for (size_t i = 0; s[i] && s[i + 1]; i += 2) {
        out.push_back(static_cast<uint8_t>(std::stoi(std::string(s + i, 2), nullptr, 16)));
    }
    return out;
}

// A full rotation ending in the altitude packet, with settle filler.
Bytes rotationBytes() {
    return c50Float(0x02, 1.25f) + c50Float(0x02, 1.25f) + c50Packet(0x64, 2468) +
           c50Packet(0x66, 228) + c50Packet(0x14, 180719) + c50Packet(0x15, 111147) +
           c50Packet(0x16, nmea(47.169699)) + c50Packet(0x1B, 5810) +
           c50Float(0x03, -48.18532f) + c50Float(0x10, 12.5f) +
           c50Packet(0x17, nmea(9.104492)) + c50Packet(0x18, 249685);
}

struct C50Collector : c50::FixSink {
    std::vector<c50::Fix> fixes;
    void onC50Fix(const c50::Fix& f) override { fixes.push_back(f); }
};

void pushAll(c50::FrameDecoder& d, C50Collector& c, const Bytes& bytes) {
    for (uint8_t b : bytes) d.pushByte(b, c);
}

// ---------------------------------------------------- RF chain (independent)

// 8N1 UART levels: idle 1s, then per byte start 0, 8 data LSB first, stop 1.
std::vector<uint8_t> uartBits(const Bytes& bytes, int leadIdle, int trailIdle = 20) {
    std::vector<uint8_t> bits(static_cast<size_t>(leadIdle), 1);
    for (uint8_t b : bytes) {
        bits.push_back(0);
        for (int i = 0; i < 8; ++i) bits.push_back((b >> i) & 1);
        bits.push_back(1);
    }
    bits.insert(bits.end(), static_cast<size_t>(trailIdle), 1);
    return bits;
}


// Phase-continuous AFSK audio, then FM onto a complex carrier at DC (the
// Kotlin tests' AprsTestEncoder, with libm: independent of the production
// tables and of the equivalence generator).
std::vector<Complex> afskFmIq(const std::vector<uint8_t>& levels, double rate,
                              double baud, double markHz, double spaceHz,
                              double deviationHz) {
    const double spb = rate / baud;
    const size_t total = static_cast<size_t>(std::ceil(levels.size() * spb));
    std::vector<double> audio(total, 0.0);
    double phase = 0.0;
    for (size_t idx = 0; idx < levels.size(); ++idx) {
        const double f = levels[idx] ? markHz : spaceHz;
        const size_t from = static_cast<size_t>(std::floor(idx * spb + 0.5));
        const size_t to = static_cast<size_t>(std::floor((idx + 1) * spb + 0.5));
        for (size_t at = from; at < std::min(to, total); ++at) {
            phase += 2.0 * kPi * f / rate;
            audio[at] = std::sin(phase);
        }
    }
    std::vector<Complex> iq(total);
    double carrier = 0.0;
    for (size_t i = 0; i < total; ++i) {
        carrier += 2.0 * kPi * deviationHz * audio[i] / rate;
        iq[i] = Complex(static_cast<float>(std::cos(carrier)),
                        static_cast<float>(std::sin(carrier)));
    }
    return iq;
}

struct LaneRun {
    std::vector<Telemetry> telemetry;
    AfskLanes::Counters counters;
};

enum class FrontEnd { Iq, Audio };

LaneRun runLanes(const std::vector<Complex>& iq, double rate, FrontEnd fe,
                 double listenHz = 403e6,
                 int64_t clockMs = 1785153465000LL /* 2026-07-27T11:57:45Z */) {
    LaneRun run;
    AfskLanes lanes;
    lanes.setTelemetryCallback([&run](const Telemetry& t) { run.telemetry.push_back(t); });
    lanes.setWallClock([clockMs] { return clockMs; });
    lanes.setListenFrequency(listenHz);
    const std::vector<float> audio =
        (fe == FrontEnd::Audio) ? afsk_signal::discriminate(iq) : std::vector<float>();
    for (size_t off = 0; off < iq.size(); off += 1024) {
        const size_t n = std::min<size_t>(1024, iq.size() - off);
        if (fe == FrontEnd::Iq) lanes.pushChannelIq(iq.data() + off, n, rate);
        else lanes.pushAudio(audio.data() + off, n, rate);
    }
    run.counters = lanes.counters();
    return run;
}

struct BitCollector : afsk::BitSink {
    std::vector<uint8_t> bits;
    void onBit(bool mark) override { bits.push_back(mark ? 1 : 0); }
};

} // namespace

// ============================================================ iMet framer ==

SONDE_TEST(imet_crc16_aug_ccitt_matches_the_catalogue_check_value) {
    const char* s = "123456789";
    SONDE_CHECK(imet::FrameDecoder::crc16(reinterpret_cast<const uint8_t*>(s), 9) == 0xE5CC);
    return true;
}

SONDE_TEST(imet_gps_and_ptu_packets_decode_through_the_byte_framer) {
    ImetCollector c;
    imet::FrameDecoder framer;
    const Bytes stream = gpsPacket(34.56789f, -145.67891f, 12345, 9, 12, 34, 56) +
                         ptuPacket(321, 226.55, -51.23, 12.5, 5.6);
    for (uint8_t b : stream) framer.pushByte(b, c);

    SONDE_CHECK(c.gps.size() == 1);
    SONDE_CHECK_NEAR(c.gps[0].latitude_deg, 34.56789, 1e-4);
    SONDE_CHECK_NEAR(c.gps[0].longitude_deg, -145.67891, 1e-4);
    SONDE_CHECK(c.gps[0].altitude_meters == 12345.0);
    SONDE_CHECK(c.gps[0].num_sats == 9);
    SONDE_CHECK(c.gps[0].hour == 12 && c.gps[0].minute == 34 && c.gps[0].second == 56);
    SONDE_CHECK(std::isnan(c.gps[0].speed_mps) && std::isnan(c.gps[0].heading_deg) &&
                std::isnan(c.gps[0].climb_mps));
    SONDE_CHECK(c.ptu.size() == 1);
    SONDE_CHECK(c.ptu[0].packet_number == 321);
    SONDE_CHECK_NEAR(c.ptu[0].pressure_hpa, 226.55, 1e-9);
    SONDE_CHECK_NEAR(c.ptu[0].temperature_c, -51.23, 1e-9);
    SONDE_CHECK_NEAR(c.ptu[0].humidity_pct, 12.5, 1e-9);
    SONDE_CHECK_NEAR(c.ptu[0].battery_v, 5.6, 1e-9);
    SONDE_CHECK(c.results == std::vector<bool>({true, true}));
    return true;
}

SONDE_TEST(imet_corrupted_packet_is_rejected_and_the_stream_realigns) {
    ImetCollector c;
    imet::FrameDecoder framer;
    Bytes bad = gpsPacket(12.0f, -34.0f, 1000, 8, 1, 2, 3);
    bad[5] ^= 0x40;                                   // corrupt a lat byte
    const Bytes good = gpsPacket(12.5f, -34.5f, 2000, 8, 1, 2, 4);
    for (uint8_t b : bad + good) framer.pushByte(b, c);
    SONDE_CHECK(c.gps.size() == 1);
    SONDE_CHECK_NEAR(c.gps[0].latitude_deg, 12.5, 1e-4);
    SONDE_CHECK(framer.crcFailures() > 0);
    // The corrupt packet can hold another SOH/known-id pair after the slip,
    // so pin the counter contract, not an exact failure count.
    SONDE_CHECK(framer.crcFailures() ==
                static_cast<uint64_t>(std::count(c.results.begin(), c.results.end(), false)));
    SONDE_CHECK(std::count(c.results.begin(), c.results.end(), true) == 1);
    SONDE_CHECK(c.results.back());
    return true;
}

SONDE_TEST(imet_physically_impossible_ptu_values_are_absent) {
    ImetCollector c;
    imet::FrameDecoder framer;
    for (uint8_t b : ptuPacket(7, 854.6, -273.15, 344.54, 5.9)) framer.pushByte(b, c);
    SONDE_CHECK(c.ptu.size() == 1);
    SONDE_CHECK(std::isnan(c.ptu[0].temperature_c));
    SONDE_CHECK(std::isnan(c.ptu[0].humidity_pct));
    SONDE_CHECK_NEAR(c.ptu[0].pressure_hpa, 854.6, 1e-9);
    SONDE_CHECK_NEAR(c.ptu[0].battery_v, 5.9, 1e-9);
    return true;
}

SONDE_TEST(imet_extended_gps_xdata_and_unknown_ids) {
    ImetCollector c;
    imet::FrameDecoder framer;
    // eGPS: east 3 m/s, north -4 m/s -> 5 m/s at heading 143.13 deg; up 2.5.
    Bytes e(30, 0);
    e[0] = 0x01; e[1] = 0x05;
    const float vals[2] = {-33.5f, 151.25f};
    std::memcpy(&e[2], &vals[0], 4);
    std::memcpy(&e[6], &vals[1], 4);
    e[10] = static_cast<uint8_t>(25000 & 0xFF); e[11] = static_cast<uint8_t>(25000 >> 8);
    e[12] = 10;
    const float v[3] = {3.0f, -4.0f, 2.5f};
    std::memcpy(&e[13], &v[0], 4);
    std::memcpy(&e[17], &v[1], 4);
    std::memcpy(&e[21], &v[2], 4);
    e[25] = 1; e[26] = 2; e[27] = 3;
    uint16_t crc = imet::FrameDecoder::crc16(e.data(), 28);
    e[28] = static_cast<uint8_t>(crc >> 8); e[29] = static_cast<uint8_t>(crc);
    // XDATA with a 5-byte payload: CRC-checked, counted, not decoded.
    Bytes x = {0x01, 0x03, 5, 0xDE, 0xAD, 0xBE, 0xEF, 0x42, 0, 0};
    crc = imet::FrameDecoder::crc16(x.data(), 8);
    x[8] = static_cast<uint8_t>(crc >> 8); x[9] = static_cast<uint8_t>(crc);
    const Bytes junk = {0x01, 0x09, 0x55, 0x01};   // SOH + unknown id, stray SOH
    for (uint8_t b : junk + x + e) framer.pushByte(b, c);

    SONDE_CHECK(framer.packetsOk() == 2);
    SONDE_CHECK(c.gps.size() == 1);
    SONDE_CHECK(c.gps[0].altitude_meters == 20000.0);
    SONDE_CHECK(c.gps[0].hour == 1 && c.gps[0].minute == 2 && c.gps[0].second == 3);
    SONDE_CHECK_NEAR(c.gps[0].speed_mps, 5.0, 1e-9);
    SONDE_CHECK_NEAR(c.gps[0].heading_deg, 143.13010235415598, 1e-9);
    SONDE_CHECK_NEAR(c.gps[0].climb_mps, 2.5, 1e-12);
    // Out-of-range latitude: CRC-valid, counted, never published.
    Bytes far = gpsPacket(91.0f, 0.0f, 0, 9, 1, 1, 1);
    for (uint8_t b : far) framer.pushByte(b, c);
    SONDE_CHECK(framer.packetsOk() == 3 && c.gps.size() == 1);
    return true;
}

SONDE_TEST(soft_uart_frames_8n1_and_drops_framing_errors) {
    afsk::SoftUart uart;
    const auto send = [&uart](const char* bits) {
        std::vector<int> out;
        for (const char* p = bits; *p; ++p) {
            const int b = uart.pushBit(*p == '1');
            if (b >= 0) out.push_back(b);
        }
        return out;
    };
    // No idle mark yet: a leading 0 is not a start bit.
    SONDE_CHECK(send("0000").empty());
    // Idle, then 0xA5 LSB first (1010 0101), stop.
    SONDE_CHECK(send("1" "0" "10100101" "1") == std::vector<int>({0xA5}));
    // Back to back: the stop bit doubles as the idle mark.
    SONDE_CHECK(send("0" "00000000" "1") == std::vector<int>({0x00}));
    // Framing error (stop reads 0): the byte is dropped, and a space is not
    // taken for a start bit again until a mark has been seen.
    SONDE_CHECK(send("0" "11111111" "0").empty());
    SONDE_CHECK(send("0000000000").empty());
    SONDE_CHECK(send("1" "0" "11110000" "1") == std::vector<int>({0x0F}));
    return true;
}

// ========================================================== iMet identity ==

SONDE_TEST(sha256_known_answers) {
    static const char kHex[] = "0123456789abcdef";
    const auto digest = [](const std::string& s) {
        uint8_t d[32];
        imet::sha256(reinterpret_cast<const uint8_t*>(s.data()), s.size(), d);
        std::string out;
        for (uint8_t b : d) { out.push_back(kHex[b >> 4]); out.push_back(kHex[b & 15]); }
        return out;
    };
    // FIPS 180-4 / NIST example vectors.
    SONDE_CHECK(digest("") ==
                "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    SONDE_CHECK(digest("abc") ==
                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    SONDE_CHECK(digest("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
                "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    // 55 / 56 / 64 bytes straddle the one-block / two-block padding boundary
    // (values from `shasum -a 256`).
    SONDE_CHECK(digest(std::string(55, 'a')) ==
                "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318");
    SONDE_CHECK(digest(std::string(56, 'a')) ==
                "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a");
    SONDE_CHECK(digest(std::string(64, 'a')) ==
                "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
    return true;
}

SONDE_TEST(imet_identifier_known_answer_vectors) {
    // iMet-4: frame 11:57:41Z, counter 3600 s -> power-on 10:57:41Z.
    SONDE_CHECK(imet::identifier(epoch(2026, 7, 27, 10, 57, 41), 403.000) == "IMET-AC91DCB7");
    // iMet-1: the same counter halved -> power-on 11:27:41Z.
    SONDE_CHECK(imet::identifier(epoch(2026, 7, 27, 11, 27, 41), 403.000) == "IMET-2DBCEB52");
    const int64_t power_on = epoch(2026, 7, 27, 10, 57, 41);
    // Nearest 100 kHz.
    SONDE_CHECK(imet::identifier(power_on, 402.340) == "IMET-02176EA2");
    SONDE_CHECK(imet::identifier(power_on, 402.300) == "IMET-02176EA2");
    // Exact 50 kHz tie rounds half-to-even: down to 402.2.
    SONDE_CHECK(imet::identifier(power_on, 402.250) == "IMET-2D6A287B");
    SONDE_CHECK(imet::identifier(power_on, 402.200) == "IMET-2D6A287B");
    // Zero counter: power-on equals the frame time.
    SONDE_CHECK(imet::identifier(kT, 405.700) == "IMET-A0878676");
    SONDE_CHECK_NEAR(imet::roundFrequencyMhz(402.25), 402.2, 1e-9);
    SONDE_CHECK_NEAR(imet::roundFrequencyMhz(402.35), 402.4, 1e-9);
    SONDE_CHECK_NEAR(imet::roundFrequencyMhz(402.34), 402.3, 1e-9);
    SONDE_CHECK_NEAR(imet::roundFrequencyMhz(405.70), 405.7, 1e-9);
    return true;
}

SONDE_TEST(imet_date_completion_across_midnight) {
    int64_t e = 0;
    // Sonde before midnight, receiver after: previous day.
    SONDE_CHECK(imet::frameEpochSeconds(23, 59, 58, epoch(2026, 7, 28, 0, 0, 5) * 1000, e));
    SONDE_CHECK(e == epoch(2026, 7, 27, 23, 59, 58));
    // Sonde after midnight, receiver before: next day.
    SONDE_CHECK(imet::frameEpochSeconds(0, 0, 2, epoch(2026, 7, 27, 23, 59, 57) * 1000, e));
    SONDE_CHECK(e == epoch(2026, 7, 28, 0, 0, 2));
    // Outside the window the receiver date is used unchanged.
    SONDE_CHECK(imet::frameEpochSeconds(12, 0, 0, epoch(2026, 7, 27, 12, 0, 3) * 1000, e));
    SONDE_CHECK(e == epoch(2026, 7, 27, 12, 0, 0));
    SONDE_CHECK(imet::frameEpochSeconds(23, 30, 0, epoch(2026, 7, 27, 23, 30, 1) * 1000, e));
    SONDE_CHECK(e == epoch(2026, 7, 27, 23, 30, 0));
    // Out-of-range fields are rejected.
    const int64_t now = epoch(2026, 7, 27, 12, 0, 0) * 1000;
    SONDE_CHECK(!imet::frameEpochSeconds(24, 0, 0, now, e));
    SONDE_CHECK(!imet::frameEpochSeconds(-1, 0, 0, now, e));
    SONDE_CHECK(!imet::frameEpochSeconds(12, 60, 0, now, e));
    SONDE_CHECK(!imet::frameEpochSeconds(12, 0, 60, now, e));
    return true;
}

SONDE_TEST(imet_tracker_derives_the_imet4_vector_after_candidate_consensus) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 3599, kT - 1).empty());   // first usable frame
    SONDE_CHECK(frame(tr, 3600, kT).empty());       // candidate vote 1
    SONDE_CHECK(frame(tr, 3601, kT + 1).empty());   // candidate vote 2
    const imet::IdentityResult r = frameResult(tr, 3602, kT + 2);
    SONDE_CHECK(r.serial == "IMET-AC91DCB7");
    SONDE_CHECK(r.model == imet::Model::IMet4);
    SONDE_CHECK(r.confirmed());
    return true;
}

SONDE_TEST(imet_tracker_current_is_the_latch_without_a_vote) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(!tr.current().confirmed());
    for (int i = 0; i < 4; ++i) frame(tr, 3596 + i, kT - 4 + i);
    const imet::IdentityResult r = tr.current();
    SONDE_CHECK(r.serial == "IMET-AC91DCB7" && r.model == imet::Model::IMet4);
    // current() decides nothing: asking again changes nothing.
    SONDE_CHECK(tr.current().serial == "IMET-AC91DCB7");
    // A counter restart quarantines the latch: no identity until it resolves.
    tr.onPtu(10);
    SONDE_CHECK(!tr.current().confirmed());
    return true;
}

SONDE_TEST(imet_tracker_halves_the_counter_once_the_pair_votes_imet1) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 3598, kT - 1).empty());   // counter +2 over 1 s
    SONDE_CHECK(frame(tr, 3600, kT).empty());
    SONDE_CHECK(frame(tr, 3602, kT + 1).empty());
    const imet::IdentityResult r = frameResult(tr, 3604, kT + 2);
    SONDE_CHECK(r.serial == "IMET-2DBCEB52");
    SONDE_CHECK(r.model == imet::Model::IMet1);
    return true;
}

SONDE_TEST(imet_duplicate_candidates_cannot_substitute_for_the_second_cadence_vote) {
    imet::IdentityTracker tr(403.000);
    const int64_t power_on = epoch(2026, 7, 27, 11, 55, 0);
    SONDE_CHECK(frame(tr, 100, power_on + 100).empty());
    SONDE_CHECK(frame(tr, 101, power_on + 101).empty());   // one iMet-4 vote
    for (int i = 0; i < imet::IdentityTracker::kConsensusWindow + 2; ++i) {
        const imet::IdentityResult pending = frameResult(tr, 101, power_on + 101);
        SONDE_CHECK(pending.serial.empty());
        SONDE_CHECK(pending.model == imet::Model::Undetermined);
    }
    const imet::IdentityResult confirmed = frameResult(tr, 102, power_on + 102);
    SONDE_CHECK(confirmed.serial == imet::identifier(power_on, 403.000));
    SONDE_CHECK(confirmed.model == imet::Model::IMet4);
    return true;
}

SONDE_TEST(imet_no_identifier_before_any_ptu_packet_supplies_the_counter) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(tr.onGps(9, 11, 57, 40, (kT - 1) * 1000).serial.empty());
    SONDE_CHECK(tr.onGps(9, 11, 57, 41, kT * 1000).serial.empty());
    SONDE_CHECK(frame(tr, 3599, kT + 1).empty());
    SONDE_CHECK(frame(tr, 3600, kT + 2).empty());
    SONDE_CHECK(frame(tr, 3601, kT + 3).empty());
    SONDE_CHECK(!frame(tr, 3602, kT + 4).empty());
    return true;
}

SONDE_TEST(imet_satellite_gate_delays_consensus_but_cannot_erase_a_latched_identity) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 3599, kT - 1).empty());
    SONDE_CHECK(frame(tr, 3600, kT).empty());
    SONDE_CHECK(frame(tr, 3601, kT + 1, 3).empty());   // 3 sats: no vote
    SONDE_CHECK(frame(tr, 3602, kT + 2).empty());
    const std::string id = frame(tr, 3603, kT + 3);
    SONDE_CHECK(!id.empty());
    const imet::IdentityResult unlocked = frameResult(tr, 3604, kT + 4, 3);
    SONDE_CHECK(unlocked.serial == id);
    SONDE_CHECK(unlocked.model == imet::Model::IMet4);
    return true;
}

SONDE_TEST(imet_a_non_advancing_counter_or_clock_never_decides_the_type) {
    {
        imet::IdentityTracker tr(403.000);
        SONDE_CHECK(frame(tr, 3598, kT - 3).empty());   // reference
        SONDE_CHECK(frame(tr, 3598, kT - 2).empty());   // frozen: no vote
        SONDE_CHECK(frame(tr, 3598, kT - 1).empty());
        SONDE_CHECK(frame(tr, 3600, kT).empty());
        SONDE_CHECK(frame(tr, 3602, kT + 1).empty());
        SONDE_CHECK(frame(tr, 3604, kT + 2) == "IMET-2DBCEB52");
    }
    {
        imet::IdentityTracker tr(403.000);
        SONDE_CHECK(frame(tr, 3596, kT - 1).empty());   // reference
        SONDE_CHECK(frame(tr, 3598, kT - 1).empty());   // same second: no vote
        SONDE_CHECK(frame(tr, 3600, kT).empty());
        SONDE_CHECK(frame(tr, 3602, kT + 1).empty());
        SONDE_CHECK(frame(tr, 3604, kT + 2) == "IMET-2DBCEB52");
    }
    return true;
}

SONDE_TEST(imet_identifier_is_stable_across_a_long_run_of_frames) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 3600, kT).empty());
    std::set<std::string> ids;
    for (int i = 1; i <= 600; ++i) {
        const std::string id = frame(tr, 3600 + i, kT + i);
        if (!id.empty()) ids.insert(id);
    }
    SONDE_CHECK(ids.size() == 1);
    SONDE_CHECK(*ids.begin() == "IMET-AC91DCB7");
    return true;
}

SONDE_TEST(imet_consecutive_power_on_seconds_reach_consensus_then_stay_latched) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 100, kT).empty());
    const std::string expected = imet::identifier(kT - 100, 403.000);
    SONDE_CHECK(expected != imet::identifier(kT - 99, 403.000));
    SONDE_CHECK(expected != imet::identifier(kT - 98, 403.000));
    // Reusing counter 101 while GPS time advances reproduces adjacent
    // power-on seconds; none becomes visible without consensus.
    SONDE_CHECK(frame(tr, 101, kT + 1).empty());   // expected: vote 1
    SONDE_CHECK(frame(tr, 101, kT + 2).empty());   // +1 second
    SONDE_CHECK(frame(tr, 101, kT + 3).empty());   // +2 seconds
    SONDE_CHECK(frame(tr, 104, kT + 4).empty());   // expected: vote 2
    SONDE_CHECK(frame(tr, 105, kT + 5) == expected);
    SONDE_CHECK(frame(tr, 105, kT + 6) == expected);   // stale counter: same id
    return true;
}

SONDE_TEST(imet_sustained_pairing_jitter_cannot_replace_a_latched_identity) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 100, kT).empty());
    SONDE_CHECK(frame(tr, 101, kT + 1).empty());
    SONDE_CHECK(frame(tr, 102, kT + 2).empty());
    const std::string established = frame(tr, 103, kT + 3);
    SONDE_CHECK(!established.empty());
    for (int i = 0; i < imet::IdentityTracker::kReplacementConsensusWindow + 3; ++i) {
        SONDE_CHECK(frame(tr, 103 + i, kT + 4 + i) == established);
    }
    return true;
}

SONDE_TEST(imet_reordered_counter_relearns_cadence_without_leaking_the_latched_model) {
    imet::IdentityTracker tr(403.000);
    const int64_t power_on = epoch(2026, 7, 27, 11, 55, 0);
    SONDE_CHECK(frame(tr, 100, power_on + 100).empty());
    SONDE_CHECK(frame(tr, 101, power_on + 101).empty());
    SONDE_CHECK(frame(tr, 102, power_on + 102).empty());
    const imet::IdentityResult established = frameResult(tr, 103, power_on + 103);
    SONDE_CHECK(established.model == imet::Model::IMet4);

    const imet::IdentityResult reordered = frameResult(tr, 102, power_on + 104);
    SONDE_CHECK(reordered.serial.empty());
    SONDE_CHECK(reordered.model == imet::Model::Undetermined);
    SONDE_CHECK(frameResult(tr, 104, power_on + 104).serial.empty());
    const imet::IdentityResult resumed = frameResult(tr, 105, power_on + 105);
    SONDE_CHECK(resumed.serial == established.serial);
    SONDE_CHECK(resumed.model == imet::Model::IMet4);
    return true;
}

SONDE_TEST(imet_strong_distant_consensus_rotates_to_a_new_same_frequency_session) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 100, kT).empty());
    SONDE_CHECK(frame(tr, 101, kT + 1).empty());
    SONDE_CHECK(frame(tr, 102, kT + 2).empty());
    const std::string old_id = frame(tr, 103, kT + 3);
    SONDE_CHECK(!old_id.empty());

    const int64_t new_frame = kT + 3600;
    const std::string expected_new = imet::identifier(new_frame - 10, 403.000);
    SONDE_CHECK(old_id != expected_new);
    const imet::IdentityResult first = frameResult(tr, 10, new_frame);
    SONDE_CHECK(first.serial.empty());
    SONDE_CHECK(first.model == imet::Model::Undetermined);
    for (int counter = 11; counter <= 16; ++counter) {
        SONDE_CHECK(frame(tr, counter, new_frame + counter - 10).empty());
    }
    const imet::IdentityResult replacement = frameResult(tr, 17, new_frame + 7);
    SONDE_CHECK(replacement.serial == expected_new);
    SONDE_CHECK(replacement.model == imet::Model::IMet4);
    SONDE_CHECK(frame(tr, 18, new_frame + 8) == expected_new);
    return true;
}

SONDE_TEST(imet_duplicate_replacement_candidates_cannot_substitute_for_model_consensus) {
    imet::IdentityTracker tr(403.000);
    const int64_t old_power_on = epoch(2026, 7, 27, 11, 55, 0);
    SONDE_CHECK(frame(tr, 100, old_power_on + 100).empty());
    SONDE_CHECK(frame(tr, 101, old_power_on + 101).empty());
    SONDE_CHECK(frame(tr, 102, old_power_on + 102).empty());
    SONDE_CHECK(!frame(tr, 103, old_power_on + 103).empty());

    const int64_t new_power_on = old_power_on + 3600;
    SONDE_CHECK(frame(tr, 10, new_power_on + 10).empty());
    SONDE_CHECK(frame(tr, 11, new_power_on + 11).empty());   // one model vote
    for (int i = 0; i < imet::IdentityTracker::kReplacementConsensusWindow + 2; ++i) {
        const imet::IdentityResult pending = frameResult(tr, 11, new_power_on + 11);
        SONDE_CHECK(pending.serial.empty());
        SONDE_CHECK(pending.model == imet::Model::Undetermined);
    }
    const imet::IdentityResult replacement = frameResult(tr, 12, new_power_on + 12);
    SONDE_CHECK(replacement.serial == imet::identifier(new_power_on, 403.000));
    SONDE_CHECK(replacement.model == imet::Model::IMet4);
    return true;
}

SONDE_TEST(imet_opposite_model_with_same_synthetic_identity_cannot_retain_stale_model) {
    imet::IdentityTracker tr(403.000);
    const int64_t power_on = epoch(2026, 7, 27, 11, 55, 0);
    SONDE_CHECK(frame(tr, 100, power_on + 100).empty());
    SONDE_CHECK(frame(tr, 101, power_on + 101).empty());
    SONDE_CHECK(frame(tr, 102, power_on + 102).empty());
    const imet::IdentityResult established = frameResult(tr, 103, power_on + 103);
    SONDE_CHECK(established.model == imet::Model::IMet4);

    // An already-running iMet-1 whose counter derives the same power-on hash.
    for (const auto& step : {std::pair<int, int64_t>{400, 200}, {402, 201}, {404, 202}}) {
        const imet::IdentityResult r = frameResult(tr, step.first, power_on + step.second);
        SONDE_CHECK(r.serial.empty());
        SONDE_CHECK(r.model == imet::Model::Undetermined);
    }
    for (int counter = 406; counter <= 414; counter += 2) {
        const imet::IdentityResult pending = frameResult(tr, counter, power_on + counter / 2);
        SONDE_CHECK(pending.serial.empty());
        SONDE_CHECK(pending.model == imet::Model::Undetermined);
    }
    const imet::IdentityResult switched = frameResult(tr, 416, power_on + 208);
    SONDE_CHECK(switched.serial == established.serial);
    SONDE_CHECK(switched.model == imet::Model::IMet1);
    return true;
}

SONDE_TEST(imet_u16_counter_wrap_preserves_the_same_power_on_identity) {
    imet::IdentityTracker tr(403.000);
    const int64_t power_on = epoch(2026, 7, 27, 0, 0, 0);
    const int64_t first = power_on + 64996;
    SONDE_CHECK(frame(tr, 64996, first).empty());
    SONDE_CHECK(frame(tr, 64997, first + 1).empty());
    SONDE_CHECK(frame(tr, 64998, first + 2).empty());
    const imet::IdentityResult established = frameResult(tr, 64999, first + 3);
    SONDE_CHECK(!established.serial.empty());
    SONDE_CHECK(established.model == imet::Model::IMet4);
    const int64_t wrapped_frame = power_on + 65536;
    const imet::IdentityResult wrapped = frameResult(tr, 0, wrapped_frame);
    SONDE_CHECK(wrapped.serial == established.serial);
    SONDE_CHECK(wrapped.model == established.model);
    const imet::IdentityResult after = frameResult(tr, 1, wrapped_frame + 1);
    SONDE_CHECK(after.serial == established.serial && after.model == established.model);
    SONDE_CHECK(established.serial == imet::identifier(power_on, 403.000));
    return true;
}

SONDE_TEST(imet_high_to_low_new_session_is_not_mistaken_for_a_counter_wrap) {
    imet::IdentityTracker tr(403.000);
    const int64_t old_power_on = epoch(2026, 7, 27, 0, 0, 0);
    const int64_t old_frame = old_power_on + 65000;
    SONDE_CHECK(frame(tr, 65000, old_frame).empty());
    SONDE_CHECK(frame(tr, 65001, old_frame + 1).empty());
    SONDE_CHECK(frame(tr, 65002, old_frame + 2).empty());
    const std::string old_id = frame(tr, 65003, old_frame + 3);
    SONDE_CHECK(!old_id.empty());

    const int64_t new_frame = old_frame + 10;
    const std::string expected_new = imet::identifier(new_frame, 403.000);
    SONDE_CHECK(old_id != expected_new);
    SONDE_CHECK(frame(tr, 0, new_frame).empty());
    SONDE_CHECK(frame(tr, 1, new_frame + 1).empty());   // type reference
    for (int counter = 2; counter <= 7; ++counter) {
        SONDE_CHECK(frame(tr, counter, new_frame + counter).empty());
    }
    SONDE_CHECK(frame(tr, 8, new_frame + 8) == expected_new);
    return true;
}

SONDE_TEST(imet_proven_rapid_counter_restart_bypasses_the_pairing_jitter_shortcut) {
    imet::IdentityTracker tr(403.000);
    // iMet-1: power-on is kT - 15 s.
    SONDE_CHECK(frame(tr, 30, kT).empty());
    SONDE_CHECK(frame(tr, 32, kT + 1).empty());
    SONDE_CHECK(frame(tr, 34, kT + 2).empty());
    const std::string old_id = frame(tr, 36, kT + 3);
    SONDE_CHECK(!old_id.empty());

    const int64_t new_frame = kT + 10;
    const std::string expected_new = imet::identifier(new_frame, 403.000);
    SONDE_CHECK(old_id != expected_new);
    SONDE_CHECK(frame(tr, 0, new_frame).empty());
    for (int counter = 2; counter <= 12; counter += 2) {
        SONDE_CHECK(frame(tr, counter, new_frame + counter / 2).empty());
    }
    SONDE_CHECK(frame(tr, 14, new_frame + 7) == expected_new);
    return true;
}

SONDE_TEST(imet_restart_during_the_first_thirty_counts_is_quarantined_and_replaced) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 5, kT).empty());
    SONDE_CHECK(frame(tr, 6, kT + 1).empty());
    SONDE_CHECK(frame(tr, 7, kT + 2).empty());
    const std::string old_id = frame(tr, 8, kT + 3);
    SONDE_CHECK(!old_id.empty());

    const int64_t new_frame = kT + 6;
    const std::string expected_new = imet::identifier(new_frame, 403.000);
    SONDE_CHECK(old_id != expected_new);
    SONDE_CHECK(frame(tr, 0, new_frame).empty());
    for (int counter = 1; counter <= 6; ++counter) {
        SONDE_CHECK(frame(tr, counter, new_frame + counter).empty());
    }
    SONDE_CHECK(frame(tr, 7, new_frame + 7) == expected_new);
    SONDE_CHECK(frame(tr, 8, new_frame + 8) == expected_new);
    return true;
}

SONDE_TEST(imet_nearby_second_session_with_a_nondecreasing_counter_is_not_merged) {
    imet::IdentityTracker tr(403.000);
    const int64_t first_power_on = epoch(2026, 7, 27, 11, 55, 0);
    const int64_t first_frame = first_power_on + 100;
    SONDE_CHECK(frame(tr, 100, first_frame).empty());
    SONDE_CHECK(frame(tr, 101, first_frame + 1).empty());
    SONDE_CHECK(frame(tr, 102, first_frame + 2).empty());
    const std::string first_id = frame(tr, 103, first_frame + 3);
    SONDE_CHECK(!first_id.empty());

    // Another running unit, power-on ten seconds earlier: outside the +/-2 s
    // pairing jitter, with no counter rollback to flag it.
    const int64_t second_power_on = first_power_on - 10;
    const int64_t second_first_frame = first_frame + 13;
    const int first_counter = static_cast<int>(second_first_frame - second_power_on);
    const std::string expected_second = imet::identifier(second_power_on, 403.000);
    SONDE_CHECK(first_id != expected_second);
    std::string decided;
    const int bound = imet::IdentityTracker::kTypeConsensusWindow +
                      imet::IdentityTracker::kReplacementConsensusWindow;
    for (int i = 0; i < bound; ++i) {
        const std::string r = frame(tr, first_counter + i, second_first_frame + i);
        if (!r.empty()) {
            SONDE_CHECK(r != first_id);   // the transition never leaks the old id
            decided = r;
            break;
        }
    }
    SONDE_CHECK(decided == expected_second);
    return true;
}

SONDE_TEST(imet_unclassifiable_cadence_cannot_clear_a_contradictory_model_quarantine) {
    imet::IdentityTracker tr(403.000);
    const int64_t power_on = epoch(2026, 7, 27, 11, 55, 0);
    SONDE_CHECK(frame(tr, 100, power_on + 100).empty());
    SONDE_CHECK(frame(tr, 101, power_on + 101).empty());
    SONDE_CHECK(frame(tr, 102, power_on + 102).empty());
    const std::string established = frame(tr, 103, power_on + 103);
    SONDE_CHECK(!established.empty());

    const imet::IdentityResult contradictory = frameResult(tr, 105, power_on + 104);
    SONDE_CHECK(contradictory.serial.empty());
    SONDE_CHECK(contradictory.model == imet::Model::Undetermined);
    const imet::IdentityResult unclassifiable = frameResult(tr, 106, power_on + 106);
    SONDE_CHECK(unclassifiable.serial.empty());
    SONDE_CHECK(unclassifiable.model == imet::Model::Undetermined);
    const imet::IdentityResult restored = frameResult(tr, 107, power_on + 107);
    SONDE_CHECK(restored.serial == established);
    SONDE_CHECK(restored.model == imet::Model::IMet4);
    return true;
}

SONDE_TEST(imet_ambiguous_advancing_pair_waits_for_a_clean_imet1_ratio) {
    imet::IdentityTracker tr(403.000);
    SONDE_CHECK(frame(tr, 100, kT).empty());
    const imet::IdentityResult ambiguous = frameResult(tr, 104, kT + 3);   // dc 4, dt 3
    SONDE_CHECK(ambiguous.serial.empty());
    SONDE_CHECK(ambiguous.model == imet::Model::Undetermined);
    SONDE_CHECK(frame(tr, 106, kT + 4).empty());   // clean 2x pair
    SONDE_CHECK(frame(tr, 108, kT + 5).empty());
    const imet::IdentityResult resolved = frameResult(tr, 110, kT + 6);
    SONDE_CHECK(resolved.serial == imet::identifier(kT + 4 - 106 / 2, 403.000));
    SONDE_CHECK(resolved.model == imet::Model::IMet1);
    return true;
}

// ==================================================================== C50 ==

SONDE_TEST(c50_checksum_matches_an_independent_fletcher_implementation) {
    // A known wire packet first: serial 2468 carries A = 0x11, B = 0x55.
    const uint8_t known[5] = {0x64, 0x00, 0x00, 0x09, 0xA4};
    SONDE_CHECK(c50::FrameDecoder::checksum(known) == ((0x11 << 8) | 0x55));
    uint32_t rng = 42;
    for (int i = 0; i < 500; ++i) {
        uint8_t v[5];
        for (uint8_t& b : v) {
            rng = rng * 1664525u + 1013904223u;
            b = static_cast<uint8_t>(rng >> 24);
        }
        int a, b;
        refChecksum(v[0], v + 1, a, b);
        SONDE_CHECK(c50::FrameDecoder::checksum(v) == ((a << 8) | b));
    }
    return true;
}

SONDE_TEST(c50_signed_nmea_position_decodes_in_all_four_quadrants) {
    // Worked values confirmed against the real recording.
    SONDE_CHECK_NEAR(c50::FrameDecoder::nmeaToDegrees(0x1BC1678B), 46.9432978, 1e-7);
    SONDE_CHECK_NEAR(c50::FrameDecoder::nmeaToDegrees(0x03D54F9F), 6.7185332, 1e-7);
    const double quadrants[4][2] = {{47.169699, 9.104492}, {34.56789, -145.67891},
                                    {-33.868800, 151.209300}, {-34.928500, -58.381600}};
    for (const auto& q : quadrants) {
        C50Collector c;
        c50::FrameDecoder framer;
        pushAll(framer, c, c50Packet(0x16, nmea(q[0])) + c50Packet(0x17, nmea(q[1])) +
                               c50Packet(0x18, 12345));
        SONDE_CHECK(c.fixes.size() == 1);
        SONDE_CHECK_NEAR(c.fixes[0].latitude_deg, q[0], 5e-7);
        SONDE_CHECK_NEAR(c.fixes[0].longitude_deg, q[1], 5e-7);
    }
    return true;
}

SONDE_TEST(c50_a_rotation_of_packets_folds_into_one_fix) {
    C50Collector c;
    c50::FrameDecoder framer;
    pushAll(framer, c, rotationBytes());
    SONDE_CHECK(c.fixes.size() == 1);
    const c50::Fix& f = c.fixes[0];
    SONDE_CHECK_NEAR(f.latitude_deg, 47.169699, 5e-7);
    SONDE_CHECK_NEAR(f.longitude_deg, 9.104492, 5e-7);
    SONDE_CHECK_NEAR(f.altitude_meters, 24968.5, 1e-9);
    SONDE_CHECK(f.has_air_temperature);
    SONDE_CHECK_NEAR(f.air_temperature_c, -48.18532, 1e-4);
    SONDE_CHECK(f.has_humidity);
    SONDE_CHECK_NEAR(f.humidity_pct, 12.5, 1e-6);
    SONDE_CHECK(f.has_gps_quality && f.num_sats == 10);
    SONDE_CHECK_NEAR(f.hdop, 0.58, 1e-9);
    SONDE_CHECK(f.has_date && f.year == 2019 && f.month == 7 && f.day == 18);
    SONDE_CHECK(f.has_time && f.hour == 11 && f.minute == 11 && f.second == 47);
    SONDE_CHECK(f.has_serial && f.serial_decimal == 2468);
    SONDE_CHECK(f.has_type_code && f.type_code == 228);
    SONDE_CHECK(framer.packetsOk() == 12);
    return true;
}

SONDE_TEST(c50_corrupted_packet_is_rejected_and_the_stream_realigns) {
    C50Collector c;
    c50::FrameDecoder framer;
    Bytes bad = c50Packet(0x16, nmea(12.0));
    bad[5] ^= 0x40;
    pushAll(framer, c, bad + c50Packet(0x16, nmea(47.5)) + c50Packet(0x17, nmea(9.5)) +
                           c50Packet(0x18, 10000));
    SONDE_CHECK(c.fixes.size() == 1);
    SONDE_CHECK_NEAR(c.fixes[0].latitude_deg, 47.5, 5e-7);   // not the corrupt 12
    SONDE_CHECK(framer.checksumFailures() > 0);
    SONDE_CHECK(framer.packetsOk() == 3);
    return true;
}

SONDE_TEST(c50_a_stale_position_half_is_not_paired_across_rotations) {
    C50Collector c;
    c50::FrameDecoder framer;
    pushAll(framer, c, c50Packet(0x16, nmea(47.0)));
    for (int i = 0; i < 41; ++i) pushAll(framer, c, c50Float(0x02, 1.5f));
    pushAll(framer, c, c50Packet(0x17, nmea(9.0)) + c50Packet(0x18, 10000));
    SONDE_CHECK(c.fixes.empty());                  // stale latitude: no fix
    pushAll(framer, c, c50Packet(0x16, nmea(47.1)) + c50Packet(0x18, 10100));
    SONDE_CHECK(c.fixes.size() == 1);
    SONDE_CHECK_NEAR(c.fixes[0].latitude_deg, 47.1, 5e-7);
    SONDE_CHECK_NEAR(c.fixes[0].longitude_deg, 9.0, 5e-7);
    return true;
}

SONDE_TEST(c50_range_gates_keep_checksum_valid_but_misframed_values_out) {
    C50Collector c;
    c50::FrameDecoder framer;
    pushAll(framer, c, c50Packet(0x16, nmea(91.0)) + c50Packet(0x17, nmea(9.0)) +
                           c50Packet(0x18, 10000));
    SONDE_CHECK(c.fixes.empty());                  // no accepted latitude
    pushAll(framer, c, c50Packet(0x16, nmea(47.0)) + c50Packet(0x17, nmea(181.0)) +
                           c50Float(0x03, -50.0f) + c50Float(0x03, 150.0f) +
                           c50Float(0x10, 111.0f) + c50Packet(0x14, 320719) +
                           c50Packet(0x15, 245959) + c50Packet(0x18, -6000));
    SONDE_CHECK(c.fixes.empty());                  // altitude gate blocked
    pushAll(framer, c, c50Packet(0x18, 123450));
    SONDE_CHECK(c.fixes.size() == 1);
    const c50::Fix& f = c.fixes[0];
    SONDE_CHECK_NEAR(f.latitude_deg, 47.0, 5e-7);
    SONDE_CHECK_NEAR(f.longitude_deg, 9.0, 5e-7);  // 181 never folded
    SONDE_CHECK_NEAR(f.altitude_meters, 12345.0, 1e-9);
    SONDE_CHECK(f.has_air_temperature);
    SONDE_CHECK_NEAR(f.air_temperature_c, -50.0, 1e-9);   // 150 never folded
    SONDE_CHECK(!f.has_humidity && !f.has_date && !f.has_time);
    return true;
}

SONDE_TEST(c50_acceptance_oracle_22_real_packets_produce_exactly_one_fix) {
    static const char* const kWire[] = {
        "00FF64000009A41155", "00FF0046E0EF4D621C", "00FF140002C1EFC624",
        "00FF023FC31579920D", "00FF150001B22AF205", "00FF161C132AD342C1",
        "00FF1B000016B2E39A", "00FF180003CF210BBF", "00FF03C240B75B175F",
        "00FF1245E63800756F", "00FF100000000010AF", "00FF0945A612CCD2DC",
        "00FF66000000E44A1D", "00FF0046E0EFE6FB83", "00FF01473461F4D18C",
        "00FF023FC41B062671", "00FF140002C1EFC624", "00FF03C240BDC587E9",
        "00FF150001B22BF304", "00FF170566DB87E409", "00FF1B000016B2E39A",
        "00FF180003CF553F8B",
    };
    C50Collector c;
    c50::FrameDecoder framer;
    for (const char* pkt : kWire) pushAll(framer, c, hexPacket(pkt));
    SONDE_CHECK(framer.packetsOk() == 22);
    SONDE_CHECK(framer.checksumFailures() == 0);
    // Exactly one: the first altitude packet precedes that rotation's
    // longitude, so only the second has a complete fresh pair behind it.
    SONDE_CHECK(c.fixes.size() == 1);
    const c50::Fix& f = c.fixes[0];
    SONDE_CHECK(f.has_serial && f.serial_decimal == 2468);
    SONDE_CHECK(f.has_type_code && f.type_code == 228);
    SONDE_CHECK_NEAR(f.latitude_deg, 47.169699, 1e-6);
    SONDE_CHECK_NEAR(f.longitude_deg, 9.104492, 1e-6);
    SONDE_CHECK_NEAR(f.altitude_meters, 24968.5, 1e-9);
    SONDE_CHECK_NEAR(f.air_temperature_c, -48.18532, 1e-4);
    SONDE_CHECK(f.has_humidity && f.humidity_pct == 0.0);   // real dry-strat zero
    SONDE_CHECK(f.num_sats == 10);
    SONDE_CHECK_NEAR(f.hdop, 0.58, 1e-9);
    SONDE_CHECK(f.year == 2019 && f.month == 7 && f.day == 18);
    SONDE_CHECK(f.hour == 11 && f.minute == 11 && f.second == 47);
    return true;
}

// =============================================================== RF chain ==

SONDE_TEST(imet_full_rf_chain_decodes_a_frame_from_synthesized_iq) {
    // A 1200-baud AFSK transmission at 24 kHz IQ: a GPS packet whose PTU
    // packet never comes (it goes out after a second of bits), then a GPS
    // packet and the PTU packet that follows it.
    const auto levels =
        uartBits(gpsPacket(12.3456f, -34.5678f, 8000, 11, 23, 59, 58), 60, 1300) +
        uartBits(gpsPacket(12.3457f, -34.5679f, 8005, 11, 23, 59, 59) +
                     ptuPacket(1234, 355.0, -40.5, 3.25, 5.9),
                 0);
    const auto iq = afskFmIq(levels, 24000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 24000.0, fe);
        SONDE_CHECK(run.counters.imet_packets_ok == 3);
        SONDE_CHECK(run.telemetry.size() == 2);
        const Telemetry& first = run.telemetry[0];
        SONDE_CHECK(first.type == Type::iMet);
        SONDE_CHECK(first.serial.empty() && !first.serial_confirmed);
        SONDE_CHECK(first.crc_ok);
        SONDE_CHECK_NEAR(first.latitude_deg, 12.3456, 1e-4);
        SONDE_CHECK(first.altitude_meters == 8000.0);
        SONDE_CHECK(first.sats == 11);
        // No PTU packet yet: every PTU field is absent, not zero.
        SONDE_CHECK(std::isnan(first.temperature_c) && std::isnan(first.pressure_hpa) &&
                    std::isnan(first.humidity_pct) && std::isnan(first.battery_v));
        SONDE_CHECK(first.frame_counter == 0);
        // Basic GPS: no velocity.
        SONDE_CHECK(std::isnan(first.speed_mps) && std::isnan(first.heading_deg) &&
                    std::isnan(first.climb_rate_mps));
        // 23:59:58 heard at 11:57:45 on 2026-07-27: same date.
        SONDE_CHECK(first.timestamp_utc_ms == epoch(2026, 7, 27, 23, 59, 58) * 1000);
        SONDE_CHECK(first.raw_frame_hex.size() == 36);
        const Telemetry& second = run.telemetry[1];
        SONDE_CHECK_NEAR(second.latitude_deg, 12.3457, 1e-4);
        SONDE_CHECK(second.timestamp_utc_ms == epoch(2026, 7, 27, 23, 59, 59) * 1000);
        SONDE_CHECK_NEAR(second.temperature_c, -40.5, 1e-4);
        SONDE_CHECK_NEAR(second.pressure_hpa, 355.0, 1e-3);
        SONDE_CHECK_NEAR(second.humidity_pct, 3.25, 1e-4);
        SONDE_CHECK_NEAR(second.battery_v, 5.9, 1e-4);
        SONDE_CHECK(second.frame_counter == 1234);
    }
    return true;
}

SONDE_TEST(imet_lane_confirms_identity_and_model_together) {
    // Eight GPS + PTU frames, iMet-4 cadence, power-on 10:57:41Z at 403 MHz.
    Bytes bytes;
    for (int i = 0; i < 8; ++i) {
        bytes = bytes + gpsPacket(12.0f, -34.0f, 1500 + i, i == 6 ? 3 : 9, 11, 57, 37 + i) +
                ptuPacket(3596 + i, 850.0, -12.5, 40.0, 5.9);
    }
    const auto iq = afskFmIq(uartBits(bytes, 60), 24000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 24000.0, fe);
        SONDE_CHECK(run.telemetry.size() == 8);
        for (int i = 0; i < 8; ++i) {
            const Telemetry& t = run.telemetry[static_cast<size_t>(i)];
            if (i < 3) {
                SONDE_CHECK(t.type == Type::iMet && t.serial.empty() && !t.serial_confirmed);
            } else {
                SONDE_CHECK(t.type == Type::iMet4);
                SONDE_CHECK(t.serial == "IMET-AC91DCB7" && t.serial_confirmed);
            }
            // Fewer than four satellites: the latched identity stays, the
            // sonde clock is not trusted.
            const int64_t expect_ms = (i == 6) ? 0 : epoch(2026, 7, 27, 11, 57, 37 + i) * 1000;
            SONDE_CHECK(t.timestamp_utc_ms == expect_ms);
            SONDE_CHECK(t.frame_counter == static_cast<uint32_t>(3596 + i));
        }
    }
    // An unset receiver clock (embedded host without network time): frames
    // are still decoded, but no date means no timestamp and no identity.
    const LaneRun no_clock = runLanes(iq, 24000.0, FrontEnd::Audio, 403e6, 5000);
    SONDE_CHECK(no_clock.telemetry.size() == 8);
    for (const Telemetry& t : no_clock.telemetry) {
        SONDE_CHECK(t.type == Type::iMet && t.serial.empty() && !t.serial_confirmed);
        SONDE_CHECK(t.timestamp_utc_ms == 0);
    }
    // A different tuned frequency is a different identity.
    const LaneRun other = runLanes(iq, 24000.0, FrontEnd::Audio, 402.3e6);
    SONDE_CHECK(other.telemetry.back().serial == "IMET-02176EA2");
    return true;
}

// The sonde sends each GPS packet before the PTU packet of the same second,
// and the tracking network pairs the fix with the PTU packet that follows it:
// measured against SondeHub, its frame counter at the same GPS second is one
// more than that of the PTU packet before the GPS packet, and its PTU values
// are those of the following packet. Pairing with the earlier packet put the
// power-on instant one second late and gave every iMet a different serial.
SONDE_TEST(imet_lane_pairs_each_gps_packet_with_the_ptu_packet_that_follows_it) {
    // The PTU packet of 11:57:36 precedes the run; then GPS 11:57:37+i is
    // followed by PTU 3596+i. Paired with the following packet the power-on
    // instant is 10:57:41Z (IMET-AC91DCB7); paired with the earlier one it
    // would be 10:57:42Z.
    Bytes bytes = ptuPacket(3595, 850.0, -12.0, 40.0, 5.9);
    for (int i = 0; i < 8; ++i) {
        bytes = bytes + gpsPacket(12.0f, -34.0f, 1500 + i, 9, 11, 57, 37 + i) +
                ptuPacket(3596 + i, 850.0, -12.5 - i, 40.0, 5.9);
    }
    const auto iq = afskFmIq(uartBits(bytes, 60), 24000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 24000.0, fe);
        SONDE_CHECK(run.telemetry.size() == 8);
        for (int i = 0; i < 8; ++i) {
            const Telemetry& t = run.telemetry[static_cast<size_t>(i)];
            SONDE_CHECK(t.altitude_meters == 1500.0 + i);
            SONDE_CHECK(t.frame_counter == static_cast<uint32_t>(3596 + i));
            SONDE_CHECK_NEAR(t.temperature_c, -12.5 - i, 1e-4);
            if (i >= 3) SONDE_CHECK(t.serial == "IMET-AC91DCB7" && t.type == Type::iMet4);
        }
    }
    SONDE_CHECK(imet::identifier(epoch(2026, 7, 27, 10, 57, 42), 403.000) != "IMET-AC91DCB7");
    return true;
}

// A lost PTU packet: the GPS packet before it goes out when the next GPS
// packet arrives, with the latest PTU packet as before, and the latched
// identity without a vote, so the older counter cannot move the power-on
// estimate or quarantine the identity.
SONDE_TEST(imet_lane_a_lost_ptu_packet_neither_votes_nor_drops_the_fix) {
    Bytes bytes;
    for (int i = 0; i < 6; ++i) {
        bytes = bytes + gpsPacket(12.0f, -34.0f, 1500 + i, 9, 11, 57, 37 + i) +
                ptuPacket(3596 + i, 850.0, -12.5 - i, 40.0, 5.9);
    }
    bytes = bytes + gpsPacket(12.0f, -34.0f, 1506, 9, 11, 57, 43) +   // its PTU is lost
            gpsPacket(12.0f, -34.0f, 1507, 9, 11, 57, 44) +
            ptuPacket(3603, 850.0, -20.0, 40.0, 5.9);
    const auto iq = afskFmIq(uartBits(bytes, 60), 24000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 24000.0, fe);
        SONDE_CHECK(run.telemetry.size() == 8);
        const Telemetry& lost = run.telemetry[6];
        SONDE_CHECK(lost.altitude_meters == 1506.0);
        SONDE_CHECK(lost.timestamp_utc_ms == epoch(2026, 7, 27, 11, 57, 43) * 1000);
        SONDE_CHECK(lost.serial == "IMET-AC91DCB7" && lost.type == Type::iMet4);
        SONDE_CHECK(lost.frame_counter == 3601);
        SONDE_CHECK_NEAR(lost.temperature_c, -17.5, 1e-4);
        const Telemetry& next = run.telemetry[7];
        SONDE_CHECK(next.altitude_meters == 1507.0);
        SONDE_CHECK(next.frame_counter == 3603);
        SONDE_CHECK(next.serial == "IMET-AC91DCB7" && next.type == Type::iMet4);
    }
    return true;
}

// buildImetTelemetry: an out-of-range sonde clock stays absent (0) rather
// than borrowing the receive time, and a quarantined identity goes out as
// generic iMet with no serial.
SONDE_TEST(imet_invalid_sonde_time_stays_absent_and_restart_clears_identity) {
    Bytes bytes;
    for (int i = 0; i < 5; ++i) {
        bytes = bytes + gpsPacket(12.0f, -34.0f, 1500, 9, i == 4 ? 24 : 11, 57, 37 + i) +
                ptuPacket(3596 + i, 850.0, -12.5, 40.0, 5.9);
    }
    // A counter restart on the same frequency one hour later.
    bytes = bytes + gpsPacket(12.0f, -34.0f, 1500, 9, 12, 57, 41) +
            ptuPacket(10, 850.0, -12.5, 40.0, 5.9);
    const auto iq = afskFmIq(uartBits(bytes, 60), 24000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    const LaneRun run = runLanes(iq, 24000.0, FrontEnd::Audio);
    SONDE_CHECK(run.telemetry.size() == 6);
    SONDE_CHECK(run.telemetry[3].serial == "IMET-AC91DCB7");
    // Hour 24: the latched identity stays, the timestamp does not exist.
    SONDE_CHECK(run.telemetry[4].serial == "IMET-AC91DCB7");
    SONDE_CHECK(run.telemetry[4].type == Type::iMet4);
    SONDE_CHECK(run.telemetry[4].timestamp_utc_ms == 0);
    // Restart: quarantined, so neither the old serial nor the old model.
    const Telemetry& q = run.telemetry[5];
    SONDE_CHECK(q.type == Type::iMet && q.serial.empty() && !q.serial_confirmed);
    SONDE_CHECK(q.timestamp_utc_ms == epoch(2026, 7, 27, 12, 57, 41) * 1000);
    return true;
}

SONDE_TEST(c50_full_rf_chain_decodes_a_rotation_from_synthesized_iq) {
    // Transmit at the sonde's MEASURED tones (2907 / 4710 Hz), not the
    // correlator centres (2900 / 4700).
    const auto iq = afskFmIq(uartBits(rotationBytes(), 120), 48000.0, 2400.0, 2907.0,
                             4710.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 48000.0, fe);
        SONDE_CHECK(run.counters.c50_packets_ok > 0);
        SONDE_CHECK(run.counters.c50_packets_ok_inverted == 0);
        SONDE_CHECK(run.telemetry.size() == 1);
        const Telemetry& t = run.telemetry[0];
        SONDE_CHECK(t.type == Type::C50);
        SONDE_CHECK(t.serial == "SC5009A4" && t.serial_confirmed);
        SONDE_CHECK(t.crc_ok);
        SONDE_CHECK_NEAR(t.latitude_deg, 47.169699, 5e-7);
        SONDE_CHECK_NEAR(t.longitude_deg, 9.104492, 5e-7);
        SONDE_CHECK_NEAR(t.altitude_meters, 24968.5, 1e-9);
        SONDE_CHECK_NEAR(t.temperature_c, -48.18532, 1e-4);
        SONDE_CHECK_NEAR(t.humidity_pct, 12.5, 1e-6);
        SONDE_CHECK(std::isnan(t.pressure_hpa) && std::isnan(t.battery_v));
        SONDE_CHECK(std::isnan(t.speed_mps) && std::isnan(t.climb_rate_mps));
        SONDE_CHECK(t.sats == 10);
        SONDE_CHECK(t.timestamp_utc_ms == epoch(2019, 7, 18, 11, 11, 47) * 1000);
    }
    return true;
}

SONDE_TEST(c50_inverted_tone_assignment_decodes_on_the_second_lane) {
    const auto iq = afskFmIq(uartBits(rotationBytes(), 120), 48000.0, 2400.0, 4710.0,
                             2907.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 48000.0, fe);
        SONDE_CHECK(run.counters.c50_packets_ok == 0);
        SONDE_CHECK(run.counters.c50_packets_ok_inverted > 0);
        SONDE_CHECK(run.telemetry.size() == 1);
        SONDE_CHECK_NEAR(run.telemetry[0].latitude_deg, 47.169699, 5e-7);
    }
    return true;
}

SONDE_TEST(c50_off_nominal_bit_clock_is_tracked_by_the_fast_dpll) {
    // Real C50s clock their 2400 baud a few tenths of a percent low.
    const auto iq = afskFmIq(uartBits(rotationBytes(), 120), 48000.0, 2392.0, 2907.0,
                             4710.0, 3000.0);
    for (FrontEnd fe : {FrontEnd::Iq, FrontEnd::Audio}) {
        const LaneRun run = runLanes(iq, 48000.0, fe);
        SONDE_CHECK(run.counters.c50_packets_ok > 0);
        SONDE_CHECK(run.telemetry.size() == 1);
        SONDE_CHECK_NEAR(run.telemetry[0].altitude_meters, 24968.5, 1e-9);
        SONDE_CHECK(run.telemetry[0].serial == "SC5009A4");
    }
    return true;
}

SONDE_TEST(c50_fix_without_serial_or_clock_stays_anonymous_and_untimed) {
    const Bytes bytes = c50Float(0x02, 1.25f) + c50Float(0x02, 1.25f) +
                        c50Packet(0x16, nmea(-33.8688)) + c50Packet(0x17, nmea(151.2093)) +
                        c50Packet(0x14, 310219) /* 31 February: not a date */ +
                        c50Packet(0x15, 111147) + c50Packet(0x18, 5000);
    const auto iq = afskFmIq(uartBits(bytes, 120), 48000.0, 2400.0, 2907.0, 4710.0, 3000.0);
    const LaneRun run = runLanes(iq, 48000.0, FrontEnd::Audio);
    SONDE_CHECK(run.telemetry.size() == 1);
    const Telemetry& t = run.telemetry[0];
    SONDE_CHECK(t.serial.empty() && !t.serial_confirmed);
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.sats == -1);
    SONDE_CHECK(std::isnan(t.temperature_c) && std::isnan(t.humidity_pct));
    SONDE_CHECK_NEAR(t.latitude_deg, -33.8688, 5e-7);
    SONDE_CHECK_NEAR(t.altitude_meters, 500.0, 1e-9);
    return true;
}

// ============================================================ demodulator ==

SONDE_TEST(afsk_demod_rates_follow_the_input_rate) {
    BitCollector sink;
    const std::vector<Complex> iq(64, Complex(1.0f, 0.0f));
    const std::vector<float> audio(64, 0.0f);
    struct Case { double rate; double iq_imet, iq_c50, au_imet, au_c50; };
    const Case cases[] = {
        {96000.0, 24000.0, 48000.0, 12000.0, 24000.0},
        {48000.0, 24000.0, 48000.0, 12000.0, 24000.0},
        {50000.0, 25000.0, 50000.0, 12500.0, 25000.0},
        {250000.0, 25000.0, 50000.0, 250000.0 / 21, 25000.0},
        {24000.0, 24000.0, 24000.0, 12000.0, 24000.0},
    };
    for (const Case& c : cases) {
        afsk::Demod imet(afsk::kImetParams), c50d(afsk::kC50Params);
        imet.pushIq(iq.data(), iq.size(), c.rate, sink);
        c50d.pushIq(iq.data(), iq.size(), c.rate, sink);
        SONDE_CHECK_NEAR(imet.correlatorRateHz(), c.iq_imet, 1e-6);
        SONDE_CHECK_NEAR(c50d.correlatorRateHz(), c.iq_c50, 1e-6);
        imet.pushAudio(audio.data(), audio.size(), c.rate, sink);
        c50d.pushAudio(audio.data(), audio.size(), c.rate, sink);
        SONDE_CHECK_NEAR(imet.correlatorRateHz(), c.au_imet, 1e-6);
        SONDE_CHECK_NEAR(c50d.correlatorRateHz(), c.au_c50, 1e-6);
        SONDE_CHECK(imet.correlatorLength() >= 8 && imet.correlatorLength() <= 12);
        SONDE_CHECK(c50d.correlatorLength() >= 8 && c50d.correlatorLength() <= 12);
    }
    return true;
}

// The integer audio front end: deterministic input (no libm), every block
// framing gives the same bits, and the bit stream itself is pinned so the two
// numeric profiles, and any target, are held to the same integers.
SONDE_TEST(afsk_audio_front_end_is_framing_invariant_and_bit_exact) {
    Bytes bytes;
    for (int i = 0; i < 96; ++i) bytes.push_back(static_cast<uint8_t>(i * 37 + 11));
    const std::vector<std::vector<uint8_t>> bursts = {bytes};
    struct Case { const afsk::Params* p; int rate; int64_t baud, mark, space; uint64_t hash; };
    const Case cases[] = {
        {&afsk::kImetParams, 48000, 1200000, 1200000, 2200000, 0x33605f29389e89c0ULL},
        {&afsk::kImetParams, 50000, 1200000, 1200000, 2200000, 0xeb4b740b356412f3ULL},
        {&afsk::kC50Params, 48000, 2392000, 2907000, 4710000, 0xeb4b740b356412f3ULL},
        {&afsk::kC50Params, 96000, 2392000, 2907000, 4710000, 0xeb4b740b356412f3ULL},
    };
    bool hashes_ok = true;
    for (const Case& c : cases) {
        // AFSK audio straight from the deterministic generator's tone phase:
        // 0.4 rad peak with a small DC term, as a discriminator would give.
        const auto iq = afsk_signal::generate(c.rate, c.baud, c.mark, c.space, 0, 0, 1000,
                                              0, 1, 40, 0, 20, bursts);
        std::vector<float> audio(iq.size());
        {
            std::vector<uint8_t> bits(40, 1);
            for (uint8_t b : bytes) {
                bits.push_back(0);
                for (int i = 0; i < 8; ++i) bits.push_back((b >> i) & 1);
                bits.push_back(1);
            }
            bits.insert(bits.end(), 20, 1);
            const int64_t rate_milli = static_cast<int64_t>(c.rate) * 1000;
            const int64_t mark_step = c.mark * 4294967296LL / rate_milli;
            const int64_t space_step = c.space * 4294967296LL / rate_milli;
            int64_t tone = 0;
            for (size_t n = 0; n < audio.size(); ++n) {
                const bool bit =
                    bits[static_cast<size_t>((static_cast<int64_t>(n) * c.baud) / rate_milli)] != 0;
                tone = (tone + (bit ? mark_step : space_step)) & 0xFFFFFFFFLL;
                audio[n] = static_cast<float>(0.4 * afsk_signal::sinTurn(tone) + 0.03);
            }
        }
        BitCollector whole;
        afsk::Demod a(*c.p);
        a.pushAudio(audio.data(), audio.size(), c.rate, whole);
        SONDE_CHECK(whole.bits.size() > 900);

        BitCollector pieces;
        afsk::Demod b(*c.p);
        uint32_t rng = 7;
        for (size_t off = 0; off < audio.size();) {
            rng = rng * 1664525u + 1013904223u;
            const size_t n = std::min<size_t>(1 + (rng >> 24) % 97, audio.size() - off);
            b.pushAudio(audio.data() + off, n, c.rate, pieces);
            off += n;
        }
        SONDE_CHECK(pieces.bits == whole.bits);

        // The UART finds every byte in those bits.
        afsk::SoftUart uart;
        Bytes got;
        for (uint8_t bit : whole.bits) {
            const int v = uart.pushBit(bit != 0);
            if (v >= 0) got.push_back(static_cast<uint8_t>(v));
        }
        SONDE_CHECK(got == bytes);

        uint64_t h = 1469598103934665603ULL;   // FNV-1a over the bits
        for (uint8_t bit : whole.bits) { h ^= bit; h *= 1099511628211ULL; }
        if (h != c.hash) {
            std::fprintf(stderr, "  rate %d baud %lld: bit hash 0x%016llx (pinned 0x%016llx)\n",
                         c.rate, static_cast<long long>(c.baud),
                         static_cast<unsigned long long>(h),
                         static_cast<unsigned long long>(c.hash));
            hashes_ok = false;
        }
    }
    SONDE_CHECK(hashes_ok);
    return true;
}

SONDE_TEST(afsk_audio_front_end_survives_garbage_and_full_scale_input) {
    BitCollector sink;
    afsk::Demod d(afsk::kC50Params);
    std::vector<float> audio(20000);
    uint32_t rng = 99;
    for (size_t i = 0; i < audio.size(); ++i) {
        rng = rng * 1664525u + 1013904223u;
        switch (rng >> 29) {
            case 0: audio[i] = std::nanf(""); break;
            case 1: audio[i] = 1e30f; break;
            case 2: audio[i] = -1e30f; break;
            case 3: audio[i] = 3.1415927f; break;
            case 4: audio[i] = -3.1415927f; break;
            default: audio[i] = static_cast<float>(static_cast<int32_t>(rng >> 8) % 4000) / 1000.0f;
        }
    }
    d.pushAudio(audio.data(), audio.size(), 48000.0, sink);
    SONDE_CHECK(d.bitsEmitted() > 0);
    d.pushAudio(audio.data(), audio.size(), 2400000.0, sink);   // decimation 100
    SONDE_CHECK(d.correlatorLength() == 10);
    // Past the decimation cap the lane goes quiet instead of overflowing.
    const uint64_t before = d.bitsEmitted();
    d.pushAudio(audio.data(), audio.size(), 40e6, sink);
    SONDE_CHECK(d.correlatorLength() > 15);
    SONDE_CHECK(d.bitsEmitted() == before);
    return true;
}

// A rate is a caller's number like any sample. Outside 1 Hz .. Int.MAX_VALUE
// (or not a number) a push is ignored and the front end keeps its
// configuration; a rate that leaves the correlators less than one sample per
// bit configures it and emits nothing (its bit clock would run away). A real
// signal decodes afterwards. The sanitizer build shows that no ratio of such
// a rate is converted to an integer.
SONDE_TEST(afsk_front_ends_ignore_unusable_rates) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    Bytes bytes;
    for (int i = 0; i < 3; ++i) bytes = bytes + ptuPacket(100 + i, 850.0, 10.0, 40.0, 5.9);
    const auto iq = afskFmIq(uartBits(bytes, 60), 48000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    const auto audio = afsk_signal::discriminate(iq);
    for (int front = 0; front < 2; ++front) {
        BitCollector sink;
        afsk::Demod d(afsk::kImetParams);
        const auto push = [&](double rate) {
            if (front == 0) d.pushIq(iq.data(), iq.size(), rate, sink);
            else d.pushAudio(audio.data(), audio.size(), rate, sink);
        };
        push(48000.0);
        const uint64_t good = d.bitsEmitted();
        const double configured = d.correlatorRateHz();
        SONDE_CHECK(good > 0 && configured > 0.0);
        for (double rate : {0.0, -1.0, -48000.0, 0.5, 1e-300, 2147483648.0, 1e300, inf, -inf, nan}) {
            SONDE_CHECK(!afsk::Demod::usableRate(rate));
            push(rate);
            SONDE_CHECK(d.bitsEmitted() == good);
            SONDE_CHECK(d.correlatorRateHz() == configured);
        }
        // Fewer samples than bits: 1, 2 and 600 per second at 1200 baud.
        for (double rate : {1.0, 2.0, 600.0}) {
            SONDE_CHECK(afsk::Demod::usableRate(rate));
            push(rate);
            SONDE_CHECK(d.bitsEmitted() == good);
        }
        // The largest rate taken: configured, and (the audio front end) quiet
        // past its decimation cap.
        push(2147483647.0);
        SONDE_CHECK(d.correlatorRateHz() > 0.0);
        const uint64_t before = d.bitsEmitted();
        push(48000.0);
        SONDE_CHECK(d.bitsEmitted() - before == good);
    }
    // The lanes: a push at an unusable rate does not claim the stream for
    // the IQ front end, so discriminator audio still decodes.
    sonde::AfskLanes lanes;
    for (double rate : {0.0, -1.0, 1e300, inf, nan}) {
        lanes.pushChannelIq(iq.data(), iq.size(), rate);
        lanes.pushAudio(audio.data(), audio.size(), rate);
    }
    lanes.pushAudio(audio.data(), audio.size(), 48000.0);
    SONDE_CHECK(lanes.counters().imet_packets_ok == 3);
    return true;
}

// ================================================================== gates ==

SONDE_TEST(multi_demod_afsk_lanes_are_off_by_default_and_gated) {
    Bytes bytes;
    for (int i = 0; i < 3; ++i) {
        bytes = bytes + gpsPacket(12.0f, -34.0f, 1500, 9, 11, 57, 40 + i) +
                ptuPacket(100 + i, 850.0, 10.0, 40.0, 5.9);
    }
    const auto iq = afskFmIq(uartBits(bytes, 60), 48000.0, 1200.0, 1200.0, 2200.0, 3000.0);
    const auto audio = afsk_signal::discriminate(iq);
    const auto run = [&](bool others, bool afsk_on, bool configure) {
        sonde::MultiDemod multi;
        int imet_frames = 0;
        multi.setTelemetryCallback([&imet_frames](const Telemetry& t) {
            if (t.type == Type::iMet || t.type == Type::iMet1 || t.type == Type::iMet4) {
                ++imet_frames;
            }
        });
        if (configure) multi.setDecodersEnabled(true, others, afsk_on);
        multi.setListenFrequency(403e6);
        multi.pushChannelIQ(iq.data(), iq.size(), 48000.0);
        multi.pushAudio(audio.data(), audio.size(), 48000.0);
        return imet_frames;
    };
    SONDE_CHECK(run(true, false, false) == 0);   // defaults: no AFSK lanes
    SONDE_CHECK(run(true, false, true) == 0);    // "others" alone does not enable them
    SONDE_CHECK(run(false, true, true) == 3);    // exactly once per GPS packet
    SONDE_CHECK(run(true, true, true) == 3);
    return true;
}

namespace {
struct ApiEvents {
    int imet = 0, imet_confirmed = 0, c50 = 0, other = 0, renamed = 0;
    std::string serial, previous;
    sonde_telemetry last{};
};
void onApiEvent(const sonde_event* e, void* user) {
    auto* ev = static_cast<ApiEvents*>(user);
    if (e->type == SONDE_EVENT_TARGET_RENAMED) {
        ++ev->renamed;
        if (e->previous_serial) ev->previous = e->previous_serial;
        return;
    }
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry& t = *e->telemetry;
    if (t.type == SONDE_TYPE_IMET || t.type == SONDE_TYPE_IMET1 || t.type == SONDE_TYPE_IMET4) {
        ++ev->imet;
        if (t.serial_confirmed) { ++ev->imet_confirmed; ev->serial = t.serial; }
        ev->last = t;
    } else if (t.type == SONDE_TYPE_SRSC50) {
        ++ev->c50;
        ev->last = t;
    } else {
        ++ev->other;
    }
}

void pushThroughApi(const std::vector<Complex>& iq, double rate, int rs41, int others,
                    bool call_set_decoders, ApiEvents& ev, std::vector<sonde_target_info>* targets) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.center_frequency_hz = 403e6;
    cfg.enable_all_decoders = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    sonde_set_event_callback(ctx, onApiEvent, &ev);
    if (call_set_decoders) sonde_set_decoders(ctx, rs41, others);
    for (size_t off = 0; off < iq.size(); off += 8192) {
        const size_t n = std::min<size_t>(8192, iq.size() - off);
        sonde_push_iq(ctx, reinterpret_cast<const float*>(iq.data() + off), n, rate, 403e6);
    }
    if (targets) {
        targets->resize(8);
        targets->resize(sonde_get_active_targets(ctx, targets->data(), targets->size()));
    }
    sonde_context_destroy(ctx);
}
} // namespace

// The whole path a host uses: C API gate -> channelizer -> discriminator ->
// lane -> telemetry event -> target store. The receiver clock is the real
// one here, so only clock-independent facts are asserted.
SONDE_TEST(c_api_gate_emits_imet_and_c50_with_their_own_types) {
    Bytes imet_bytes;
    for (int i = 0; i < 6; ++i) {
        imet_bytes = imet_bytes + gpsPacket(12.25f, -34.5f, 1500 + i, 9, 11, 57, 37 + i) +
                     ptuPacket(3596 + i, 850.0, -12.5, 40.0, 5.9);
    }
    std::vector<std::vector<uint8_t>> imet_bursts = {imet_bytes};
    // 96 kS/s float IQ, 3 kHz deviation, carrier 350 Hz off the tuned centre.
    const auto imet_iq = afsk_signal::generate(96000, 1200000, 1200000, 2200000, 3000, 350,
                                               500, 20000, 11, 80, 0, 40, imet_bursts);
    {
        ApiEvents off, fsk_only, on;
        std::vector<sonde_target_info> targets;
        pushThroughApi(imet_iq, 96000.0, 0, 0, false, off, nullptr);
        pushThroughApi(imet_iq, 96000.0, 1, SONDE_DECODERS_FSK, true, fsk_only, nullptr);
        pushThroughApi(imet_iq, 96000.0, 0, SONDE_DECODERS_AFSK, true, on, &targets);
        SONDE_CHECK(off.imet == 0);          // enable_all_decoders does not include AFSK
        SONDE_CHECK(fsk_only.imet == 0);     // nor does the legacy others = 1
        SONDE_CHECK(on.imet == 6 && on.c50 == 0 && on.other == 0);
        SONDE_CHECK(on.imet_confirmed == 3); // frames 4..6, after the consensus
        SONDE_CHECK(on.serial.size() == 13 && on.serial.compare(0, 5, "IMET-") == 0);
        SONDE_CHECK(on.last.type == SONDE_TYPE_IMET4);
        SONDE_CHECK(on.last.crc_ok == 1 && on.last.sats == 9);
        SONDE_CHECK_NEAR(on.last.latitude_deg, 12.25, 1e-6);
        SONDE_CHECK_NEAR(on.last.frequency_hz, 403e6, 1.0);   // stamped by the pipeline
        SONDE_CHECK(on.last.frame_counter == 3601);
        SONDE_CHECK(std::isnan(on.last.speed_mps));
        SONDE_CHECK(on.last.timestamp_utc_ms % 86400000LL == (11 * 3600 + 57 * 60 + 42) * 1000LL);
        // The pending frames surfaced under the generic provisional key; the
        // confirming frame adopts it: one rename, one target left.
        SONDE_CHECK(on.renamed == 1);
        SONDE_CHECK(on.previous == "iMet-403000kHz");
        SONDE_CHECK(targets.size() == 1);
        SONDE_CHECK(on.serial == targets[0].serial);
        SONDE_CHECK(targets[0].type == SONDE_TYPE_IMET4);
    }
    {
        std::vector<std::vector<uint8_t>> c50_bursts = {rotationBytes(), rotationBytes()};
        const auto c50_iq = afsk_signal::generate(96000, 2392000, 2907000, 4710000, 3000, 350,
                                                  500, 20000, 12, 160, 24, 40, c50_bursts);
        ApiEvents fsk_only, on;
        std::vector<sonde_target_info> targets;
        pushThroughApi(c50_iq, 96000.0, 1, SONDE_DECODERS_FSK, true, fsk_only, nullptr);
        pushThroughApi(c50_iq, 96000.0, 1, SONDE_DECODERS_FSK | SONDE_DECODERS_AFSK, true, on,
                       &targets);
        SONDE_CHECK(fsk_only.c50 == 0);
        SONDE_CHECK(on.c50 == 2 && on.imet == 0 && on.other == 0);
        SONDE_CHECK(std::string(on.last.serial) == "SC5009A4");
        SONDE_CHECK(on.last.serial_confirmed == 1);
        SONDE_CHECK_NEAR(on.last.altitude_meters, 24968.5, 1e-9);
        SONDE_CHECK(on.last.timestamp_utc_ms == epoch(2019, 7, 18, 11, 11, 47) * 1000);
        SONDE_CHECK(targets.size() == 1 && targets[0].type == SONDE_TYPE_SRSC50);
    }
    return true;
}

SONDE_TEST(target_store_adopts_the_generic_imet_provisional_entry) {
    sonde::TargetStore store;
    Telemetry pending;
    pending.type = Type::iMet;
    pending.frequency_hz = 403e6;
    std::string retired;
    SONDE_CHECK(store.update(pending, &retired));
    SONDE_CHECK(retired.empty());
    SONDE_CHECK(store.find("iMet-403000kHz") != nullptr);
    Telemetry confirmed = pending;
    confirmed.type = Type::iMet1;
    confirmed.serial = "IMET-2DBCEB52";
    confirmed.serial_confirmed = true;
    store.update(confirmed, &retired);
    SONDE_CHECK(retired == "iMet-403000kHz");
    SONDE_CHECK(store.find("iMet-403000kHz") == nullptr);
    SONDE_CHECK(store.find("IMET-2DBCEB52") != nullptr);
    return true;
}

int main() {
    return runAll();
}
