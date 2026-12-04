// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Meteomodem M10 / M20 telemetry decoder.
//
// Air interface facts:
//  - GFSK with biphase-mark line coding: 2 chips per data bit (the on-air
//    chip rate is twice the data rate), no forward error correction.
//  - M10: ~9616 chips/s, 101-byte frames. Frame type bytes 0x9F/0x8F carry
//    the original GPS receiver's solution (fraction-of-circle lat/lon,
//    GPS week + time-of-week); type 0xAF units (sold as "M10+") carry a
//    different GNSS module whose solution is NMEA-shaped (1e-6-degree
//    lat/lon, UTC clock+date) at DIFFERENT offsets. Type 0x49 frames are
//    status frames with the whole GPS block zeroed (no position).
//  - M20:  9600 chips/s,  70-byte frames, frame type byte 0x20.
//  - Multi-byte fields are big-endian.
//  - Frame layout: [0] = payload length byte (0x64 for M10, 0x45 for M20),
//    [1] = type byte, then telemetry, with a 16-bit check value stored
//    big-endian in the last two bytes. The check covers all preceding bytes.

#include "m10_decoder.h"

#include "civil_time.h"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <vector>

namespace sonde {

namespace {

constexpr double kPi = 3.14159265358979323846;

// GPS epoch (1980-01-06T00:00:00Z) expressed as Unix seconds.
constexpr double kGpsUnixEpochS = 315964800.0;
constexpr double kSecondsPerWeek = 604800.0;

// M10 frame geometry. Type bytes 0x9F/0x8F share one GPS field layout;
// type 0xAF ("M10+", different GNSS module) uses another.
constexpr size_t kM10FrameLen = 101;
static_assert(M10Decoder::kMaxFrameLen == kM10FrameLen,
              "public frame bound must match the M10 geometry");
constexpr bool isM10StdTypeByte(uint8_t b) { return b == 0x9F || b == 0x8F; }
constexpr uint8_t kM10PlusTypeByte = 0xAF;

// M20 frame geometry.
constexpr size_t kM20FrameLen = 70;
constexpr uint8_t kM20TypeByte = 0x20;

inline uint16_t beU16(const uint8_t* p) {
    return uint16_t((uint16_t(p[0]) << 8) | p[1]);
}
inline int16_t beI16(const uint8_t* p) { return int16_t(beU16(p)); }
inline uint32_t beU24(const uint8_t* p) {
    return (uint32_t(p[0]) << 16) | (uint32_t(p[1]) << 8) | p[2];
}
inline uint32_t beU32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
           (uint32_t(p[2]) << 8) | p[3];
}
inline int32_t beI32(const uint8_t* p) { return int32_t(beU32(p)); }

// Convert an East/North/Up velocity triple (m/s) into speed / heading / climb.
void fillMotion(Telemetry& out, double vE, double vN, double vU) {
    out.speed_mps = std::hypot(vE, vN);
    double heading = std::atan2(vE, vN) * 180.0 / kPi;
    if (heading < 0.0) heading += 360.0;
    out.heading_deg = heading;
    out.climb_rate_mps = vU;
}

// GPS week + time-of-week -> Unix ms (leap seconds not applied; consistent
// with the rest of the pipeline).
void fillGpsTime(Telemetry& out, int week, double towSeconds) {
    out.gps_week = week;
    out.gps_tow_seconds = towSeconds;
    if (week > 0) {
        out.timestamp_utc_ms = int64_t(
            (kGpsUnixEpochS + double(week) * kSecondsPerWeek + towSeconds) *
            1000.0);
    }
}

// Render raw sonde ID bytes as a stable hex serial with a model prefix.
// (Meteomodem's printable serial formatting can be layered on later; the raw
// ID bytes uniquely identify the unit.)
std::string hexSerial(const char* prefix, const uint8_t* p, size_t n) {
    std::string s(prefix);
    char buf[3];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(buf, sizeof(buf), "%02X", p[i]);
        s += buf;
    }
    return s;
}

bool saneFix(const Telemetry& t) {
    return std::isfinite(t.latitude_deg) && std::fabs(t.latitude_deg) <= 90.0 &&
           std::isfinite(t.longitude_deg) &&
           std::fabs(t.longitude_deg) <= 180.0 &&
           std::isfinite(t.altitude_meters) && t.altitude_meters > -1500.0 &&
           t.altitude_meters < 60000.0;
}

// ---------------------------------------------------------------------------
// Cross-frame continuity gate: thresholds
// ---------------------------------------------------------------------------
// (Design rationale at the gate itself, before repairPassesContinuity below.)
//
// The bounds are PHYSICS bounds on what one radiosonde can do between two
// frames, deliberately generous so no genuine flight is ever refused, yet
// far below the km-scale jumps a corrupted mid/high position byte produces:
//  - Horizontal: strong jetstream transport is ~100 m/s; 150 m/s adds margin.
//  - Vertical: ascent is ~5 m/s, but post-burst free-fall in thin air can
//    briefly approach 100 m/s; 120 m/s adds margin.
//  - Slack terms cover GPS solution noise and same-second duplicate decodes
//    (dt = 0) while staying well under harmful corruption magnitudes: a
//    corrupted position/altitude LSB moves the fix by metres (harmless and
//    admitted); anything from the second byte up moves it by kilometres
//    (caught).
//  - Reference age cap: beyond 300 s the allowed ball (~45 km) stops meaning
//    anything and the reference plausibly belongs to a lost or different
//    flight phase; the repair is refused and the track waits for a clean
//    frame.
constexpr double kMaxRepairRefAgeS = 300.0;
constexpr double kMaxHorizSpeedMps = 150.0;
constexpr double kMaxVertSpeedMps  = 120.0;
constexpr double kHorizSlackM      = 500.0;
constexpr double kVertSlackM       = 300.0;

// Equirectangular ground distance in metres. Exact enough at gate scales
// (hundreds of metres to tens of km); at continental scales it is inaccurate
// but still enormous, which is all the gate needs to refuse. Longitude
// wrap-around across the antimeridian is handled.
double horizontalDistanceM(double lat1, double lon1, double lat2, double lon2) {
    constexpr double kMetersPerDegLat = 111320.0;
    const double dLat = lat2 - lat1;
    double dLon = lon2 - lon1;
    if (dLon > 180.0) dLon -= 360.0;
    if (dLon < -180.0) dLon += 360.0;
    const double meanLatRad = (lat1 + lat2) * 0.5 * kPi / 180.0;
    return std::hypot(dLat * kMetersPerDegLat,
                      dLon * kMetersPerDegLat * std::cos(meanLatRad));
}

} // namespace

// ---------------------------------------------------------------------------
// Line coding
// ---------------------------------------------------------------------------

void M10Decoder::biphaseDecode(const uint8_t* rawChips, size_t nDataBits,
                               uint8_t* outBytes) {
    // Biphase-mark: each data-bit cell is two chips. A level transition opens
    // every cell and a mid-cell transition encodes 1, so the data bit is the
    // XOR of the cell's two chips — polarity-inversion immune. Decoded bits
    // are packed MSB-first.
    uint8_t acc = 0;
    for (size_t i = 0; i < nDataBits; ++i) {
        const uint8_t bit = uint8_t((rawChips[2 * i] ^ rawChips[2 * i + 1]) & 1u);
        acc = uint8_t((acc << 1) | bit);
        if ((i & 7u) == 7u) {
            outBytes[i >> 3] = acc;
            acc = 0;
        }
    }
    // Left-align any trailing partial byte.
    if (nDataBits & 7u) outBytes[nDataBits >> 3] = uint8_t(acc << (8u - (nDataBits & 7u)));
}

// ---------------------------------------------------------------------------
// Frame check function
// ---------------------------------------------------------------------------
//
// The M10/M20 frame check is a 16-bit GF(2)-LINEAR sequential machine: the
// state starts at 0 and every per-byte operation the transmitter performs is
// built from XOR / shift / rotate / bit-select, all of which are linear over
// GF(2). Any such machine is completely characterised by
//
//     state' = A(state) XOR L(byte)
//
// for one fixed linear map A : GF(2)^16 -> GF(2)^16 (the state transition)
// and one fixed linear map L : GF(2)^8 -> GF(2)^16 (the input injection) —
// and by nothing else. The tables below ARE those two maps, split by
// linearity into independently applicable halves:
//
//     kStepLo[v] = A(state whose low  byte is v, high byte 0)
//     kStepHi[v] = A(state whose high byte is v, low  byte 0)
//     kInject[b] = L(b)
//
// so one byte of input advances the state as
//     state' = kStepHi[state >> 8] ^ kStepLo[state & 0xFF] ^ kInject[byte]
// and the check value of a frame is the state after folding in every byte.
//
// The regression anchors are a real off-air captured frame (whose stored
// check bytes came from an actual Meteomodem transmitter, independent of any
// implementation) and recorded golden vectors — see
// tests/test_m10_checksum.cpp.
//
// Two structural facts, visible in the tables and load-bearing for the error
// corrector below:
//   - kInject[] values never touch the high state byte: an input byte lands
//     in the LOW byte only and migrates up on the next step (kStepLo[v] has
//     high byte v).
//   - kStepHi[] is 128-periodic and never sets the high byte: state bit 15
//     does not influence the next state, so A is singular (rank 15) and
//     repeated application loses information.

namespace {

constexpr uint16_t kStepHi[256] = {
    0x0000, 0x0002, 0x0005, 0x0007, 0x000A, 0x0008, 0x000F, 0x000D,
    0x0014, 0x0016, 0x0011, 0x0013, 0x001E, 0x001C, 0x001B, 0x0019,
    0x0028, 0x002A, 0x002D, 0x002F, 0x0022, 0x0020, 0x0027, 0x0025,
    0x003C, 0x003E, 0x0039, 0x003B, 0x0036, 0x0034, 0x0033, 0x0031,
    0x0050, 0x0052, 0x0055, 0x0057, 0x005A, 0x0058, 0x005F, 0x005D,
    0x0044, 0x0046, 0x0041, 0x0043, 0x004E, 0x004C, 0x004B, 0x0049,
    0x0078, 0x007A, 0x007D, 0x007F, 0x0072, 0x0070, 0x0077, 0x0075,
    0x006C, 0x006E, 0x0069, 0x006B, 0x0066, 0x0064, 0x0063, 0x0061,
    0x00A0, 0x00A2, 0x00A5, 0x00A7, 0x00AA, 0x00A8, 0x00AF, 0x00AD,
    0x00B4, 0x00B6, 0x00B1, 0x00B3, 0x00BE, 0x00BC, 0x00BB, 0x00B9,
    0x0088, 0x008A, 0x008D, 0x008F, 0x0082, 0x0080, 0x0087, 0x0085,
    0x009C, 0x009E, 0x0099, 0x009B, 0x0096, 0x0094, 0x0093, 0x0091,
    0x00F0, 0x00F2, 0x00F5, 0x00F7, 0x00FA, 0x00F8, 0x00FF, 0x00FD,
    0x00E4, 0x00E6, 0x00E1, 0x00E3, 0x00EE, 0x00EC, 0x00EB, 0x00E9,
    0x00D8, 0x00DA, 0x00DD, 0x00DF, 0x00D2, 0x00D0, 0x00D7, 0x00D5,
    0x00CC, 0x00CE, 0x00C9, 0x00CB, 0x00C6, 0x00C4, 0x00C3, 0x00C1,
    0x0000, 0x0002, 0x0005, 0x0007, 0x000A, 0x0008, 0x000F, 0x000D,
    0x0014, 0x0016, 0x0011, 0x0013, 0x001E, 0x001C, 0x001B, 0x0019,
    0x0028, 0x002A, 0x002D, 0x002F, 0x0022, 0x0020, 0x0027, 0x0025,
    0x003C, 0x003E, 0x0039, 0x003B, 0x0036, 0x0034, 0x0033, 0x0031,
    0x0050, 0x0052, 0x0055, 0x0057, 0x005A, 0x0058, 0x005F, 0x005D,
    0x0044, 0x0046, 0x0041, 0x0043, 0x004E, 0x004C, 0x004B, 0x0049,
    0x0078, 0x007A, 0x007D, 0x007F, 0x0072, 0x0070, 0x0077, 0x0075,
    0x006C, 0x006E, 0x0069, 0x006B, 0x0066, 0x0064, 0x0063, 0x0061,
    0x00A0, 0x00A2, 0x00A5, 0x00A7, 0x00AA, 0x00A8, 0x00AF, 0x00AD,
    0x00B4, 0x00B6, 0x00B1, 0x00B3, 0x00BE, 0x00BC, 0x00BB, 0x00B9,
    0x0088, 0x008A, 0x008D, 0x008F, 0x0082, 0x0080, 0x0087, 0x0085,
    0x009C, 0x009E, 0x0099, 0x009B, 0x0096, 0x0094, 0x0093, 0x0091,
    0x00F0, 0x00F2, 0x00F5, 0x00F7, 0x00FA, 0x00F8, 0x00FF, 0x00FD,
    0x00E4, 0x00E6, 0x00E1, 0x00E3, 0x00EE, 0x00EC, 0x00EB, 0x00E9,
    0x00D8, 0x00DA, 0x00DD, 0x00DF, 0x00D2, 0x00D0, 0x00D7, 0x00D5,
    0x00CC, 0x00CE, 0x00C9, 0x00CB, 0x00C6, 0x00C4, 0x00C3, 0x00C1,
};

constexpr uint16_t kStepLo[256] = {
    0x0000, 0x0141, 0x0282, 0x03C3, 0x0444, 0x0505, 0x06C6, 0x0787,
    0x0888, 0x09C9, 0x0A0A, 0x0B4B, 0x0CCC, 0x0D8D, 0x0E4E, 0x0F0F,
    0x1050, 0x1111, 0x12D2, 0x1393, 0x1414, 0x1555, 0x1696, 0x17D7,
    0x18D8, 0x1999, 0x1A5A, 0x1B1B, 0x1C9C, 0x1DDD, 0x1E1E, 0x1F5F,
    0x20A0, 0x21E1, 0x2222, 0x2363, 0x24E4, 0x25A5, 0x2666, 0x2727,
    0x2828, 0x2969, 0x2AAA, 0x2BEB, 0x2C6C, 0x2D2D, 0x2EEE, 0x2FAF,
    0x30F0, 0x31B1, 0x3272, 0x3333, 0x34B4, 0x35F5, 0x3636, 0x3777,
    0x3878, 0x3939, 0x3AFA, 0x3BBB, 0x3C3C, 0x3D7D, 0x3EBE, 0x3FFF,
    0x4000, 0x4141, 0x4282, 0x43C3, 0x4444, 0x4505, 0x46C6, 0x4787,
    0x4888, 0x49C9, 0x4A0A, 0x4B4B, 0x4CCC, 0x4D8D, 0x4E4E, 0x4F0F,
    0x5050, 0x5111, 0x52D2, 0x5393, 0x5414, 0x5555, 0x5696, 0x57D7,
    0x58D8, 0x5999, 0x5A5A, 0x5B1B, 0x5C9C, 0x5DDD, 0x5E1E, 0x5F5F,
    0x60A0, 0x61E1, 0x6222, 0x6363, 0x64E4, 0x65A5, 0x6666, 0x6727,
    0x6828, 0x6969, 0x6AAA, 0x6BEB, 0x6C6C, 0x6D2D, 0x6EEE, 0x6FAF,
    0x70F0, 0x71B1, 0x7272, 0x7333, 0x74B4, 0x75F5, 0x7636, 0x7777,
    0x7878, 0x7939, 0x7AFA, 0x7BBB, 0x7C3C, 0x7D7D, 0x7EBE, 0x7FFF,
    0x8001, 0x8140, 0x8283, 0x83C2, 0x8445, 0x8504, 0x86C7, 0x8786,
    0x8889, 0x89C8, 0x8A0B, 0x8B4A, 0x8CCD, 0x8D8C, 0x8E4F, 0x8F0E,
    0x9051, 0x9110, 0x92D3, 0x9392, 0x9415, 0x9554, 0x9697, 0x97D6,
    0x98D9, 0x9998, 0x9A5B, 0x9B1A, 0x9C9D, 0x9DDC, 0x9E1F, 0x9F5E,
    0xA0A1, 0xA1E0, 0xA223, 0xA362, 0xA4E5, 0xA5A4, 0xA667, 0xA726,
    0xA829, 0xA968, 0xAAAB, 0xABEA, 0xAC6D, 0xAD2C, 0xAEEF, 0xAFAE,
    0xB0F1, 0xB1B0, 0xB273, 0xB332, 0xB4B5, 0xB5F4, 0xB637, 0xB776,
    0xB879, 0xB938, 0xBAFB, 0xBBBA, 0xBC3D, 0xBD7C, 0xBEBF, 0xBFFE,
    0xC001, 0xC140, 0xC283, 0xC3C2, 0xC445, 0xC504, 0xC6C7, 0xC786,
    0xC889, 0xC9C8, 0xCA0B, 0xCB4A, 0xCCCD, 0xCD8C, 0xCE4F, 0xCF0E,
    0xD051, 0xD110, 0xD2D3, 0xD392, 0xD415, 0xD554, 0xD697, 0xD7D6,
    0xD8D9, 0xD998, 0xDA5B, 0xDB1A, 0xDC9D, 0xDDDC, 0xDE1F, 0xDF5E,
    0xE0A1, 0xE1E0, 0xE223, 0xE362, 0xE4E5, 0xE5A4, 0xE667, 0xE726,
    0xE829, 0xE968, 0xEAAB, 0xEBEA, 0xEC6D, 0xED2C, 0xEEEF, 0xEFAE,
    0xF0F1, 0xF1B0, 0xF273, 0xF332, 0xF4B5, 0xF5F4, 0xF637, 0xF776,
    0xF879, 0xF938, 0xFAFB, 0xFBBA, 0xFC3D, 0xFD7C, 0xFEBF, 0xFFFE,
};

constexpr uint16_t kInject[256] = {
    0x0000, 0x00A0, 0x0001, 0x00A1, 0x0002, 0x00A2, 0x0003, 0x00A3,
    0x0005, 0x00A5, 0x0004, 0x00A4, 0x0007, 0x00A7, 0x0006, 0x00A6,
    0x000A, 0x00AA, 0x000B, 0x00AB, 0x0008, 0x00A8, 0x0009, 0x00A9,
    0x000F, 0x00AF, 0x000E, 0x00AE, 0x000D, 0x00AD, 0x000C, 0x00AC,
    0x0014, 0x00B4, 0x0015, 0x00B5, 0x0016, 0x00B6, 0x0017, 0x00B7,
    0x0011, 0x00B1, 0x0010, 0x00B0, 0x0013, 0x00B3, 0x0012, 0x00B2,
    0x001E, 0x00BE, 0x001F, 0x00BF, 0x001C, 0x00BC, 0x001D, 0x00BD,
    0x001B, 0x00BB, 0x001A, 0x00BA, 0x0019, 0x00B9, 0x0018, 0x00B8,
    0x0028, 0x0088, 0x0029, 0x0089, 0x002A, 0x008A, 0x002B, 0x008B,
    0x002D, 0x008D, 0x002C, 0x008C, 0x002F, 0x008F, 0x002E, 0x008E,
    0x0022, 0x0082, 0x0023, 0x0083, 0x0020, 0x0080, 0x0021, 0x0081,
    0x0027, 0x0087, 0x0026, 0x0086, 0x0025, 0x0085, 0x0024, 0x0084,
    0x003C, 0x009C, 0x003D, 0x009D, 0x003E, 0x009E, 0x003F, 0x009F,
    0x0039, 0x0099, 0x0038, 0x0098, 0x003B, 0x009B, 0x003A, 0x009A,
    0x0036, 0x0096, 0x0037, 0x0097, 0x0034, 0x0094, 0x0035, 0x0095,
    0x0033, 0x0093, 0x0032, 0x0092, 0x0031, 0x0091, 0x0030, 0x0090,
    0x0050, 0x00F0, 0x0051, 0x00F1, 0x0052, 0x00F2, 0x0053, 0x00F3,
    0x0055, 0x00F5, 0x0054, 0x00F4, 0x0057, 0x00F7, 0x0056, 0x00F6,
    0x005A, 0x00FA, 0x005B, 0x00FB, 0x0058, 0x00F8, 0x0059, 0x00F9,
    0x005F, 0x00FF, 0x005E, 0x00FE, 0x005D, 0x00FD, 0x005C, 0x00FC,
    0x0044, 0x00E4, 0x0045, 0x00E5, 0x0046, 0x00E6, 0x0047, 0x00E7,
    0x0041, 0x00E1, 0x0040, 0x00E0, 0x0043, 0x00E3, 0x0042, 0x00E2,
    0x004E, 0x00EE, 0x004F, 0x00EF, 0x004C, 0x00EC, 0x004D, 0x00ED,
    0x004B, 0x00EB, 0x004A, 0x00EA, 0x0049, 0x00E9, 0x0048, 0x00E8,
    0x0078, 0x00D8, 0x0079, 0x00D9, 0x007A, 0x00DA, 0x007B, 0x00DB,
    0x007D, 0x00DD, 0x007C, 0x00DC, 0x007F, 0x00DF, 0x007E, 0x00DE,
    0x0072, 0x00D2, 0x0073, 0x00D3, 0x0070, 0x00D0, 0x0071, 0x00D1,
    0x0077, 0x00D7, 0x0076, 0x00D6, 0x0075, 0x00D5, 0x0074, 0x00D4,
    0x006C, 0x00CC, 0x006D, 0x00CD, 0x006E, 0x00CE, 0x006F, 0x00CF,
    0x0069, 0x00C9, 0x0068, 0x00C8, 0x006B, 0x00CB, 0x006A, 0x00CA,
    0x0066, 0x00C6, 0x0067, 0x00C7, 0x0064, 0x00C4, 0x0065, 0x00C5,
    0x0063, 0x00C3, 0x0062, 0x00C2, 0x0061, 0x00C1, 0x0060, 0x00C0,
};

// One byte of input: state' = A(state) ^ L(byte).
inline uint16_t checkStep(uint16_t state, uint8_t byte) {
    return uint16_t(kStepHi[state >> 8] ^ kStepLo[state & 0xFFu] ^
                    kInject[byte]);
}

// The state transition alone: A(state). (Equal to checkStep(state, 0)
// because L(0) = 0; kept separate for readability in the syndrome walk.)
inline uint16_t advanceState(uint16_t state) {
    return uint16_t(kStepHi[state >> 8] ^ kStepLo[state & 0xFFu]);
}

} // namespace

uint16_t M10Decoder::checkM10(const uint8_t* frame, int len) {
    uint16_t state = 0;
    for (int i = 0; i < len; ++i) state = checkStep(state, frame[i]);
    return state;
}

// ---------------------------------------------------------------------------
// Single-byte error correction (receiver-side; the air interface has no FEC)
// ---------------------------------------------------------------------------
//
// Because the check function is linear with zero initial state, the check
// value of (frame XOR error) is checkM10(frame) XOR checkM10(error). A frame
// corrupted in a single byte at span offset k with bit pattern e therefore
// fails validation with the SYNDROME
//
//     syndrome := computed_check XOR stored_check = A^d(L(e)),  d = span-1-k
//
// which depends only on the error and on d, the number of update steps that
// ran after the corrupted byte — not on the frame contents and not on the
// frame length. A corrupted STORED-CHECK byte instead gives the syndrome
// (e << 8) (high byte) or e (low byte). Inverting the syndrome map yields
// the unique repair when one exists; where several (position, pattern)
// candidates share a syndrome the only safe answer is to REFUSE.
//
// Ambiguity is MEASURED, not assumed (see M10Decoder::correctionStats and
// the exhaustive checks in tests/test_m10_checksum.cpp). Measured on the
// built table (spans up to 99, i.e. the M10 geometry, plus the two check
// bytes: 101 x 255 = 25755 candidates against 65536 syndromes):
//   - 12578 candidates (48.8%) map to a globally unique syndrome and are
//     correctable; 13177 fall into 5793 shared syndromes and are refused.
//   - No candidate has syndrome 0: every single-byte error is DETECTED.
//   - The whole d = 0 class (a corrupted LAST data byte) collides with the
//     corrupted-check-low-byte class — L lands in the low state byte exactly
//     like a check-low-byte error — so neither is ever corrected. This is a
//     structural property of the protocol's checksum, not a table defect.
// The singularity of A (state bit 15 is dropped each step) makes distant-
// byte syndromes progressively collide; correctability is highest near the
// frame tail. For the shorter M20 span the table is shared and therefore
// CONSERVATIVE: a syndrome ambiguous only because of would-be M10 positions
// d in [68, 98] is still refused for M20 — never wrong, only conservative.
//
// VALIDATION HONESTY: the project has ZERO real M10/M20 captures containing
// transmission errors. This corrector is validated ONLY against synthetic
// frames with injected single-byte errors (tests/test_m10_checksum.cpp).
// Real captures would let us measure (a) how often real corruption is a
// single byte at all, versus bursts or bit-slips that span bytes — the
// biphase-mark cell structure gives some reason to expect byte-spanning
// damage — and (b) the real-world miscorrection exposure: a multi-byte
// error whose syndrome aliases a unique single-byte candidate is silently
// "repaired" into a checksum-valid frame with wrong bytes. Measured on
// synthetic RANDOM two-byte errors this aliasing hits ~35% (see the exposure
// test) — notably above the naive unique/65536 ~ 19% because a two-byte
// syndrome is the XOR of two single-byte syndromes and concentrates in the
// same low-rank subspaces. Per-frame field plausibility cannot catch such a
// frame (it is checksum-valid and self-consistent in isolation), which is
// why decodeFrame adds the CROSS-FRAME continuity gate (see decodeFrame),
// and why frames that fail their checksum unrepaired are retained
// (lastFailedFrame) so the emission layer can capture the real-world error
// data this validation is blocked on. Until real captures exist, treat the
// corrector's net benefit as unquantified in the field; every repaired frame
// is therefore marked (lastFrameCorrected, Telemetry::frame_corrected) and
// carries serial_confirmed == false.
//
// Memory/speed: the syndrome map is a direct-indexed 65536-entry uint16
// table (128 KiB) built lazily on the first correction attempt (~1 ms,
// once); a lookup is O(1). Sessions that never see a failed M10/M20
// checksum never allocate it.

namespace {

// Syndrome-map entry encoding: (code << 8) | pattern, pattern always
// nonzero. code 0..98 is d (steps remaining; span offset = span-1-d);
// kCodeCheckHi / kCodeCheckLo mean a corrupted stored-check byte. A zero low
// byte cannot occur in a real entry, so two such values serve as markers.
constexpr uint16_t kSynUnmapped = 0x0000;  // no single-byte cause exists
constexpr uint16_t kSynAmbiguous = 0xFF00; // several causes: refuse
constexpr int kCodeCheckHi = 0x70;
constexpr int kCodeCheckLo = 0x71;
// Longest checksummed span the decoder handles (M10: 101-byte frame minus
// the two check bytes), hence the largest possible "steps remaining".
constexpr int kMaxStepsRemaining = int(kM10FrameLen) - 2 - 1; // 98

struct SyndromeTable {
    std::vector<uint16_t> map; // 65536 entries = 128 KiB, heap, built once
    M10Decoder::CorrectionStats stats{};

    SyndromeTable() : map(65536, kSynUnmapped) {
        // Group sizes, only needed while building the stats.
        std::vector<uint16_t> count(65536, 0);
        auto place = [&](uint16_t syn, int code, int e) {
            ++stats.candidates;
            if (syn == 0) { // undetectable error: checksum can't even see it
                ++stats.undetectable;
                return;
            }
            ++count[syn];
            uint16_t& slot = map[syn];
            if (slot == kSynUnmapped)
                slot = uint16_t((code << 8) | e);
            else
                slot = kSynAmbiguous;
        };
        for (int e = 1; e < 256; ++e) {
            uint16_t syn = kInject[e]; // d = 0: the error byte just went in
            for (int d = 0; d <= kMaxStepsRemaining; ++d) {
                place(syn, d, e);
                syn = advanceState(syn); // one more step ran after the error
            }
            place(uint16_t(e << 8), kCodeCheckHi, e);
            place(uint16_t(e), kCodeCheckLo, e);
        }
        for (uint32_t syn = 0; syn < 65536; ++syn) {
            if (count[syn] == 1) ++stats.unique_syndromes;
            if (count[syn] >= 2) {
                ++stats.ambiguous_syndromes;
                stats.ambiguous_candidates += count[syn];
            }
        }
    }
};

const SyndromeTable& syndromeTable() {
    static const SyndromeTable t; // thread-safe lazy init (magic static)
    return t;
}

} // namespace

M10Decoder::CorrectionStats M10Decoder::correctionStats() {
    return syndromeTable().stats;
}

int M10Decoder::correctSingleByteError(const uint8_t* frame, size_t len,
                                       uint8_t* repaired) {
    if (frame == nullptr || repaired == nullptr || len < 4 ||
        len > kM10FrameLen)
        return -1;
    const int span = int(len) - 2;
    const uint16_t syndrome =
        uint16_t(checkM10(frame, span) ^ beU16(frame + len - 2));
    if (syndrome == 0) return -1; // frame already validates: nothing to fix
    const uint16_t entry = syndromeTable().map[syndrome];
    if (entry == kSynUnmapped || entry == kSynAmbiguous) return -1;
    const int code = entry >> 8;
    const uint8_t pattern = uint8_t(entry & 0xFFu);
    int offset;
    if (code == kCodeCheckHi) {
        offset = int(len) - 2;
    } else if (code == kCodeCheckLo) {
        offset = int(len) - 1;
    } else {
        if (code >= span) return -1; // candidate lies outside this frame
        offset = span - 1 - code;
    }
    std::memcpy(repaired, frame, len);
    repaired[offset] ^= pattern;
    return offset;
}

// ---------------------------------------------------------------------------
// Cross-frame continuity gate (repaired frames only)
// ---------------------------------------------------------------------------
//
// WHY IT EXISTS: ~35% of random TWO-byte errors alias a uniquely-mapped
// single-byte syndrome (measured; see the honesty note above), and the
// resulting "repaired" frame is checksum-valid and field-plausible IN
// ISOLATION — every per-frame gate passes, yet the position can be wrong by
// anything from metres to a hemisphere. The information that catches this is
// cross-frame: a real radiosonde cannot teleport. Weak signal — exactly when
// a chaser depends on the last few frames — is also exactly when multi-byte
// errors dominate, so an ungated repair could be NET NEGATIVE in the field.
//
// DESIGN:
//  - The reference is the last accepted CLEAN frame that carried a finite
//    position and a frame-borne timestamp. Repaired frames NEVER update it:
//    if they could, a chain of individually-plausible miscorrections could
//    random-walk the reference — and with it the track — arbitrarily far.
//    Anchoring every repair to the last clean fix bounds the total damage of
//    ANY run of consecutive repairs to one tolerance ball around ground
//    truth. This is the "hold until corroborated" idea in gate form: rather
//    than buffering a repaired frame until a later clean frame confirms it —
//    which would demand emission re-ordering, a responsibility of the
//    emission layer, and would delay the chase display in exactly the weak-
//    signal moments repairs exist for — a repair is only accepted when the
//    clean track ALREADY vouches for it, and it can never influence what
//    vouches for the next frame.
//  - A repaired frame is accepted only if ALL hold:
//      * a reference exists, of the same sonde Type and the SAME SERIAL
//        (a repair may never introduce a new sonde identity — this also
//        closes the forged-serial path onto the local display, and makes a
//        stale reference after a retune merely conservative);
//      * the frame's own claimed time is 0..kMaxRepairRefAgeS AFTER the
//        reference (time never runs backwards; a stale ball is refused);
//      * its position/altitude are within slack + v_max * dt of the
//        reference (see the threshold rationale where they are defined);
//      * its decoded velocity is physically sane (|v_h| <= 150, |v_z| <=
//        120 m/s) — velocity fields are not continuity-checkable but ARE
//        boundable.
//  - A repaired frame that CANNOT be corroborated is DISCARDED, not
//    published: no reference yet (start of track, after a retune), no
//    position (zero-satellite frames), no timestamp. A repair that cannot be
//    corroborated may be a miscorrection that happens to satisfy the 16-bit
//    check; losing the marginal liveness of a repaired no-fix frame is the
//    accepted cost.
//
// LIMITS (honesty): dt comes from the frame's OWN claimed time, so a
// corruption that lands in the time field can widen the allowed ball up to
// the 300 s cap (~45 km at 150 m/s) while remaining accepted if the position
// also moved consistently — this gate bounds the damage of RANDOM corruption
// and removes teleports/identity forgery; it is not proof against an
// adversarially self-consistent forgery (nothing receiver-side is). It also
// inherits the checksum's blindness: a multi-byte error with syndrome 0
// validates as a CLEAN frame and could poison the reference itself — no
// receiver can distinguish that case, which is why the reference bounds are
// physics-wide rather than tight. The gate's measured residual exposure is
// pinned in tests/test_m10_checksum.cpp (exposure test): accepted
// miscorrections keep the reference serial and stay inside the dt-scaled
// ball — the failure mode left is "slightly wrong nearby fix", no longer
// "wrong continent" or "phantom sonde".

bool M10Decoder::repairPassesContinuity(const Telemetry& t) const {
    if (!track_ref_.valid) return false;
    if (t.type != track_ref_.type) return false;
    if (t.serial.empty() || t.serial != track_ref_.serial) return false;
    if (t.timestamp_utc_ms == 0 || track_ref_.timestamp_utc_ms == 0)
        return false;
    const double dtS =
        double(t.timestamp_utc_ms - track_ref_.timestamp_utc_ms) * 1e-3;
    if (dtS < 0.0 || dtS > kMaxRepairRefAgeS) return false;
    if (!std::isfinite(t.latitude_deg) || !std::isfinite(t.longitude_deg) ||
        !std::isfinite(t.altitude_meters))
        return false;
    // Velocity plausibility (bounds, not continuity: velocity is derived per
    // frame and a corrupted high byte shows up as an absurd speed).
    if (!(t.speed_mps <= kMaxHorizSpeedMps) ||
        !(std::fabs(t.climb_rate_mps) <= kMaxVertSpeedMps))
        return false;
    // Position step from the last clean fix, bounded by physics over the
    // claimed elapsed time.
    const double horiz =
        horizontalDistanceM(track_ref_.latitude_deg, track_ref_.longitude_deg,
                            t.latitude_deg, t.longitude_deg);
    if (horiz > kHorizSlackM + kMaxHorizSpeedMps * dtS) return false;
    if (std::fabs(t.altitude_meters - track_ref_.altitude_meters) >
        kVertSlackM + kMaxVertSpeedMps * dtS)
        return false;
    return true;
}

void M10Decoder::reset() {
    last_frame_corrected_ = false;
    last_correction_offset_ = -1;
    last_failed_ = FailedFrame{};
    track_ref_ = TrackRef{};
}

// ---------------------------------------------------------------------------
// Frame decode
// ---------------------------------------------------------------------------

bool M10Decoder::decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) {
    last_frame_corrected_ = false;
    last_correction_offset_ = -1;
    last_failed_.frame_len = 0; // the previous retained failed frame is stale
    if (bytes == nullptr || len < 4) return false;

    // Validate the trailing big-endian 16-bit check value over the preceding
    // bytes before trusting any field.
    const uint16_t computed = checkM10(bytes, int(len) - 2);
    const uint16_t stored = beU16(bytes + len - 2);
    const bool checksumFailed = computed != stored;

    // Retain a checksum-failed frame for the development capture (see
    // lastFailedFrame() in the header) and refuse it. Frames wider than the
    // M10 geometry cannot be retained (fixed storage) — they are not
    // plausible M10/M20 frames anyway.
    auto retainFailedAndRefuse = [&](RepairOutcome why, int uniqueOff) {
        if (len <= kMaxFrameLen) {
            last_failed_.frame_len = len;
            std::memcpy(last_failed_.frame, bytes, len);
            last_failed_.computed_check = computed;
            last_failed_.stored_check = stored;
            last_failed_.repair = why;
            last_failed_.refused_repair_offset = uniqueOff;
        }
        last_frame_corrected_ = false;
        last_correction_offset_ = -1;
        return false;
    };

    const uint8_t* f = bytes;
    uint8_t repaired[kM10FrameLen];
    if (checksumFailed) {
        // One single-byte repair attempt, behind gates STRICTER than the
        // normal path — a repair must never manufacture a frame the received
        // bytes didn't already imply:
        //  - the length byte AND type byte must ALREADY read as a known
        //    frame geometry, and the buffer length must be EXACTLY the
        //    geometry those bytes declare (the uncorrected path never even
        //    checks byte 0). This keeps noise bursts that merely header-
        //    matched from being "repaired" into one of the ~19% of random
        //    syndromes that look correctable, inherently refuses repairs
        //    when bytes 0/1 themselves took the hit, and — the exact-length
        //    part — stops CROSS-LANE slices: M10 and M20 share the sync
        //    pattern, so the M10 lane hands this decoder 101-byte slices of
        //    M20 transmissions whose first 70 bytes are a real M20 frame
        //    (valid geometry bytes!) followed by garbage; with only a >=
        //    length check the corrector could launder such a slice into a
        //    checksum-valid buffer and double-emit the frame;
        //  - the repair may not touch bytes 0/1: a unique syndrome pointing
        //    at a byte that already reads as valid geometry means the
        //    single-byte-error model is likely wrong for this frame;
        //  - the repaired frame must re-validate, and must then pass the
        //    same type dispatch and field-plausibility gates (saneFix, the
        //    zero-satellite gate) as any clean frame below — and, beyond
        //    them, the cross-frame continuity gate (see above).
        if (len > kM10FrameLen)
            return retainFailedAndRefuse(RepairOutcome::NotAttempted, -1);
        const bool m10Geometry =
            len == kM10FrameLen && bytes[0] == 0x64 &&
            (isM10StdTypeByte(bytes[1]) || bytes[1] == kM10PlusTypeByte);
        const bool m20Geometry =
            len == kM20FrameLen && bytes[0] == 0x45 && bytes[1] == kM20TypeByte;
        if (!m10Geometry && !m20Geometry)
            return retainFailedAndRefuse(RepairOutcome::NotAttempted, -1);
        const int off = correctSingleByteError(bytes, len, repaired);
        if (off < 0) // no unique single-byte explanation: refused
            return retainFailedAndRefuse(RepairOutcome::NoUniqueRepair, -1);
        if (off < 2) // a byte-0/1 repair target
            return retainFailedAndRefuse(RepairOutcome::RepairRefused, off);
        if (checkM10(repaired, int(len) - 2) != beU16(repaired + len - 2))
            return retainFailedAndRefuse(RepairOutcome::RepairRefused, off);
        f = repaired;
        last_frame_corrected_ = true;
        last_correction_offset_ = off;
    }

    bool ok = false;
    if (isM10StdTypeByte(f[1]) && len >= kM10FrameLen) {
        ok = parseM10(f, len, out);
    } else if (f[1] == kM10PlusTypeByte && len >= kM10FrameLen) {
        ok = parseM10Plus(f, len, out);
    } else if (f[1] == kM20TypeByte && len >= kM20FrameLen) {
        ok = parseM20(f, len, out);
    }
    if (!ok) {
        // A repaired frame that fails the field gates is checksum-failed
        // evidence too (the repair was refused by plausibility). A CLEAN
        // frame failing them is not corruption evidence: not retained.
        if (last_frame_corrected_)
            return retainFailedAndRefuse(RepairOutcome::RepairRefused,
                                         last_correction_offset_);
        return false;
    }

    if (last_frame_corrected_) {
        // Cross-frame continuity gate: a repaired frame must be a plausible
        // step from the last CLEAN accepted fix, or it is discarded — a
        // repair may confirm the track, never invent or move it.
        if (!repairPassesContinuity(out))
            return retainFailedAndRefuse(RepairOutcome::RepairRefused,
                                         last_correction_offset_);
    } else if (std::isfinite(out.latitude_deg) &&
               std::isfinite(out.longitude_deg) &&
               std::isfinite(out.altitude_meters) &&
               out.timestamp_utc_ms != 0) {
        // Only CLEAN frames may (re)define the continuity reference (see the
        // gate design note above for why repaired frames never do).
        track_ref_.valid = true;
        track_ref_.type = out.type;
        track_ref_.serial = out.serial;
        track_ref_.latitude_deg = out.latitude_deg;
        track_ref_.longitude_deg = out.longitude_deg;
        track_ref_.altitude_meters = out.altitude_meters;
        track_ref_.timestamp_utc_ms = out.timestamp_utc_ms;
    }

    out.crc_ok = true;
    // One M10/M20 frame carries the whole fix — time and position come
    // out of the same checksum-protected span — so an accepted frame is
    // a single-epoch snapshot by construction (unlike DFM, which spreads
    // one fix over several frames; see Telemetry::position_epoch_complete).
    out.position_epoch_complete = true;
    // The serial bytes sit inside the checksum-protected span, so a
    // parsed serial from an accepted frame is confirmed by construction —
    // UNLESS the frame was repaired: a repair rests on the single-byte
    // -error model, and a multi-byte error aliasing a correctable
    // syndrome could forge any field, the serial included. Anything
    // feeding a public database (SondeHub) requires serial_confirmed, so
    // a corrected frame must not set it (same discipline as DFM's
    // FEC-miscorrection rule in types.h).
    out.serial_confirmed = !out.serial.empty() && !last_frame_corrected_;
    // Repair status rides on the telemetry itself so hosts and capture files
    // can tell a reconstructed frame from a clean one.
    out.frame_corrected = last_frame_corrected_;
    out.correction_offset = last_correction_offset_;
    // Raw frame bytes AS RECEIVED (pre-repair), for the development capture:
    // the received bytes replay the whole validation/repair decision offline,
    // whereas the repaired bytes cannot reproduce the received frame (the
    // XOR pattern is not recoverable from the repaired side). On clean frames
    // the two are identical. M10: 202 hex chars; M20: 140.
    static const char kHexDigits[] = "0123456789ABCDEF";
    out.raw_frame_hex.clear();
    out.raw_frame_hex.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        out.raw_frame_hex.push_back(kHexDigits[bytes[i] >> 4]);
        out.raw_frame_hex.push_back(kHexDigits[bytes[i] & 0xF]);
    }
    return true;
}

bool M10Decoder::parseM10(const uint8_t* f, size_t len, Telemetry& out) {
    (void)len;
    out.type = Type::M10;

    // Serial and frame counter are valid regardless of GPS fix, so set them
    // first: a checksum-valid frame is always surfaced (the sonde shows as
    // "receiving"), even before it has a position.
    // Sonde ID bytes @ 0x5D (5 bytes); frame counter @ 0x62. The serial is the
    // bare hex (no type prefix) so it dedups against the same sonde's frames.
    out.serial = hexSerial("", f + 0x5D, 5);
    out.frame_counter = f[0x62];

    // Satellites used in the GPS solution: u8 @ 0x1E (the GPS-UTC leap-second
    // count sits next to it @ 0x1F). With zero satellites the transmitter fills
    // the position fields with the receiver's power-up defaults (~90 deg N,
    // 0 deg E, 150 m; frozen time-of-week; zero velocity) — verified against an
    // off-air capture of an unfixed unit. We still EMIT the frame (so the unit
    // is visible while it acquires), but mark the position UNAVAILABLE (NaN)
    // rather than reporting the bogus default, so it is never plotted at 90N/0E.
    if (f[0x1E] == 0) {
        const double nan = std::nan("");
        out.latitude_deg = nan;
        out.longitude_deg = nan;
        out.altitude_meters = nan;
        return true;
    }

    // GPS velocity: East/North/Up, signed 16-bit big-endian. M10 raw units
    // are 1/200 m/s (NOT 1/100 like the M20).
    const double vE = beI16(f + 0x04) / 200.0;
    const double vN = beI16(f + 0x06) / 200.0;
    const double vU = beI16(f + 0x08) / 200.0;
    fillMotion(out, vE, vN, vU);

    // GPS time: time-of-week in milliseconds (u32 @ 0x0A), week (u16 @ 0x20).
    const double towS = double(beU32(f + 0x0A)) * 1e-3;
    fillGpsTime(out, beU16(f + 0x20), towS);

    // Position: latitude/longitude as signed 32-bit fractions of a full
    // circle (degrees = value * 360 / 2^32); altitude in millimetres.
    constexpr double kCircleDeg = 360.0 / 4294967296.0;
    out.latitude_deg = beI32(f + 0x0E) * kCircleDeg;
    out.longitude_deg = beI32(f + 0x12) * kCircleDeg;
    out.altitude_meters = beI32(f + 0x16) * 1e-3;

    // (serial + frame counter already set above, before the fix gate)
    return saneFix(out);
}

bool M10Decoder::parseM10Plus(const uint8_t* f, size_t len, Telemetry& out) {
    (void)len;
    out.type = Type::M10;

    // GPS velocity: East (i16 @ 0x0F), North (i16 @ 0x11), Up (i16 @ 0x13),
    // big-endian, raw units 1/100 m/s on this variant.
    const double vE = beI16(f + 0x0F) / 100.0;
    const double vN = beI16(f + 0x11) / 100.0;
    const double vU = beI16(f + 0x13) / 100.0;
    fillMotion(out, vE, vN, vU);

    // Position: latitude/longitude signed 32-bit big-endian in 1e-6 degree
    // @ 0x04/0x08; altitude SIGNED 24-bit big-endian centimetres @ 0x0C.
    out.latitude_deg = beI32(f + 0x04) * 1e-6;
    out.longitude_deg = beI32(f + 0x08) * 1e-6;
    int32_t altRaw = int32_t(beU24(f + 0x0C));
    if (altRaw & 0x800000) altRaw -= 0x1000000; // sign-extend 24 -> 32 bits
    out.altitude_meters = altRaw / 100.0;

    // UTC clock: decimal-packed 24-bit big-endian fields, time HHMMSS @ 0x15
    // and date DDMMYY @ 0x18 (no GPS week/TOW on this variant).
    const uint32_t hms = beU24(f + 0x15);
    const uint32_t dmy = beU24(f + 0x18);
    const int hh = int(hms / 10000), mi = int((hms / 100) % 100), ss = int(hms % 100);
    const int dd = int(dmy / 10000), mo = int((dmy / 100) % 100), yy = int(dmy % 100);
    if (hh < 24 && mi < 60 && ss < 60 && mo >= 1 && mo <= 12 && dd >= 1 && dd <= 31) {
        out.timestamp_utc_ms =
            (daysFromCivil(2000 + yy, mo, dd) * 86400 + hh * 3600 + mi * 60 + ss) *
            int64_t(1000);
    }

    // Sonde ID bytes @ 0x5D (5 bytes) and frame counter @ 0x62 sit at the
    // same offsets as on 0x9F/0x8F frames.
    out.serial = hexSerial("", f + 0x5D, 5);
    out.frame_counter = f[0x62];

    return saneFix(out);
}

bool M10Decoder::parseM20(const uint8_t* f, size_t len, Telemetry& out) {
    (void)len;
    out.type = Type::M20;

    // GPS velocity: East (i16 @ 0x0B), North (i16 @ 0x0D), Up (i16 @ 0x18),
    // all big-endian, raw units 1/100 m/s.
    const double vE = beI16(f + 0x0B) / 100.0;
    const double vN = beI16(f + 0x0D) / 100.0;
    const double vU = beI16(f + 0x18) / 100.0;
    fillMotion(out, vE, vN, vU);

    // Altitude: SIGNED 24-bit big-endian centimetres @ 0x08.
    int32_t altRaw = static_cast<int32_t>(beU24(f + 0x08));
    if (altRaw & 0x800000) altRaw |= ~0xFFFFFF; // sign-extend 24 -> 32 bits
    out.altitude_meters = altRaw / 100.0;

    // GPS time: time-of-week in whole seconds (24-bit BE @ 0x0F), week
    // (u16 BE @ 0x26).
    fillGpsTime(out, beU16(f + 0x26), double(beU24(f + 0x0F)));

    // Sonde ID bytes @ 0x12 (3 bytes); frame/packet counter @ 0x15. Bare hex
    // serial (no type prefix) so frames from one sonde dedup together.
    out.serial = hexSerial("", f + 0x12, 3);
    out.frame_counter = f[0x15];

    // Position: signed 32-bit big-endian, degrees * 1e6.
    out.latitude_deg = beI32(f + 0x1C) * 1e-6;
    out.longitude_deg = beI32(f + 0x20) * 1e-6;

    return saneFix(out);
}

} // namespace sonde
