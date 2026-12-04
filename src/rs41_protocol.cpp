// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 protocol utilities: sync header, whitening mask, CRC-16/CCITT,
// interleaved RS(255,231) error correction, WGS84 ECEF geodesy, and GPS
// week/TOW to Unix time conversion.

#include "rs41_protocol.h"
#include "reed_solomon.h"

#include <array>
#include <cmath>

namespace sonde::rs41 {

// ---------------------------------------------------------------------------
// Constant tables
// ---------------------------------------------------------------------------

// 64-bit RS41 sync header as an NRZ bit string, exactly as transmitted
// (LSB-first within each byte). The header goes out UN-whitened.
const char kHeaderBits[65] =
    "0000100001101101010100111000100001000100011010010100100000011111";

// The same header as 8 bytes.
const uint8_t kHeaderBytes[8] = {
    0x10, 0xB6, 0xCA, 0x11, 0x22, 0x96, 0x12, 0xF8,
};

// 64-byte periodic whitening sequence. The RS41 scrambles every frame byte
// after the header with this mask: frame[n] ^= mask[n % 64], where n counts
// from the first header byte (the header occupies mask positions 0..7 but is
// itself sent in clear). XOR is an involution, so the same operation both
// whitens and de-whitens.
const uint8_t kWhiteningMask[64] = {
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98,
    0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1,
    0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C,
    0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23,
    0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
};

// ---------------------------------------------------------------------------
// CRC-16/CCITT-FALSE: polynomial 0x1021, init 0xFFFF, no bit reflection,
// no final XOR. Known answer: crc16("123456789") == 0x29B1.
// ---------------------------------------------------------------------------

namespace {

constexpr std::array<uint16_t, 256> makeCrc16Table() {
    std::array<uint16_t, 256> table{};
    for (int b = 0; b < 256; ++b) {
        uint16_t reg = static_cast<uint16_t>(b << 8);
        for (int bit = 0; bit < 8; ++bit) {
            reg = (reg & 0x8000u) ? static_cast<uint16_t>((reg << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(reg << 1);
        }
        table[static_cast<size_t>(b)] = reg;
    }
    return table;
}

constexpr std::array<uint16_t, 256> kCrc16Table = makeCrc16Table();

} // namespace

uint16_t crc16(const uint8_t* data, int len) {
    uint16_t crc = 0xFFFFu;
    for (int i = 0; i < len; ++i) {
        crc = static_cast<uint16_t>(
            (crc << 8) ^ kCrc16Table[((crc >> 8) ^ data[i]) & 0xFFu]);
    }
    return crc;
}

// ---------------------------------------------------------------------------
// Whitening
// ---------------------------------------------------------------------------

void applyWhitening(uint8_t* frame, int len) {
    // The header (bytes 0..7) is transmitted in clear; whitening covers the
    // body only, with the mask indexed by absolute frame position.
    for (int n = kHeaderLen; n < len; ++n) {
        frame[n] ^= kWhiteningMask[n & 63];
    }
}

// ---------------------------------------------------------------------------
// Error correction
//
// The RS41 channel code is RS(255,231) over GF(2^8) (field polynomial 0x11D,
// fcr = 0), with two codewords interleaved across the frame body:
//   codeword 0: message = even-offset body bytes frame[kMsgPos + 2i],
//               parity  = frame[kParPos + 0  .. kParPos + 23]
//   codeword 1: message = odd-offset body bytes  frame[kMsgPos + 2i + 1],
//               parity  = frame[kParPos + 24 .. kParPos + 47]
// Message positions beyond the delivered frame are treated as zero padding
// (a shortened code). Each 255-symbol codeword is laid out for the decoder
// as [parity(24) | message(231)], both low-degree-first.
// ---------------------------------------------------------------------------

int errorCorrect(uint8_t* frame, int frame_len) {
    if (frame == nullptr || frame_len < kParPos + 2 * kRsR) {
        return -1;
    }

    static const ReedSolomon rs(12, 0); // RS(255,231), fcr=0

    int total_corrected = 0;
    for (int cwi = 0; cwi < 2; ++cwi) {
        uint8_t cw[kRsN] = {};
        const int par_off = kParPos + cwi * kRsR;

        for (int i = 0; i < kRsR; ++i) {
            cw[i] = frame[par_off + i];
        }
        for (int i = 0; i < kRsK; ++i) {
            const int idx = kMsgPos + 2 * i + cwi;
            cw[kRsR + i] = (idx < frame_len) ? frame[idx] : 0;
        }

        const int corrected = rs.decode(cw);
        if (corrected < 0) {
            return corrected; // uncorrectable
        }
        total_corrected += corrected;

        for (int i = 0; i < kRsR; ++i) {
            frame[par_off + i] = cw[i];
        }
        for (int i = 0; i < kRsK; ++i) {
            const int idx = kMsgPos + 2 * i + cwi;
            if (idx < frame_len) {
                frame[idx] = cw[kRsR + i];
            }
        }
    }
    return total_corrected;
}

// ---------------------------------------------------------------------------
// WGS84 geodesy
// ---------------------------------------------------------------------------

namespace {

// WGS84 reference ellipsoid.
constexpr double kWgs84A  = 6378137.0;          // semi-major axis, m
constexpr double kWgs84B  = 6356752.31424518;   // semi-minor axis, m
constexpr double kWgs84E2 = (kWgs84A * kWgs84A - kWgs84B * kWgs84B) /
                            (kWgs84A * kWgs84A);              // first ecc.^2
constexpr double kWgs84Ep2 = (kWgs84A * kWgs84A - kWgs84B * kWgs84B) /
                             (kWgs84B * kWgs84B);             // second ecc.^2
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;   // pi: M_PI is not ISO C++

} // namespace

void ecefToGeodetic(double X, double Y, double Z,
                    double& lat_deg, double& lon_deg, double& alt_m) {
    const double p = std::hypot(X, Y);

    // Bowring's closed-form initial estimate via the parametric latitude.
    const double theta = std::atan2(Z * kWgs84A, p * kWgs84B);
    const double st = std::sin(theta), ct = std::cos(theta);
    double phi = std::atan2(Z + kWgs84Ep2 * kWgs84B * st * st * st,
                            p - kWgs84E2 * kWgs84A * ct * ct * ct);

    // Fixed-point refinement of the geodetic latitude:
    //   tan(phi) = Z / (p - e^2 N cos(phi)),  N = a / sqrt(1 - e^2 sin^2 phi)
    // A couple of iterations reaches well below the 1e-7 deg / 1 mm target.
    for (int iter = 0; iter < 3; ++iter) {
        const double sp = std::sin(phi);
        const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sp * sp);
        phi = std::atan2(Z + kWgs84E2 * N * sp, p);
    }

    const double sp = std::sin(phi), cp = std::cos(phi);
    const double W = std::sqrt(1.0 - kWgs84E2 * sp * sp);
    // h = p cos(phi) + Z sin(phi) - a W  (valid at all latitudes, including
    // near the poles where p/cos(phi) is ill-conditioned).
    alt_m   = p * cp + Z * sp - kWgs84A * W;
    lat_deg = phi * kRadToDeg;
    lon_deg = std::atan2(Y, X) * kRadToDeg;
}

void ecefVelToMotion(double Vx, double Vy, double Vz,
                     double lat_deg, double lon_deg,
                     double& speed_mps, double& heading_deg, double& climb_mps) {
    const double phi = lat_deg / kRadToDeg;
    const double lam = lon_deg / kRadToDeg;
    const double sp = std::sin(phi), cp = std::cos(phi);
    const double sl = std::sin(lam), cl = std::cos(lam);

    // Rotate the ECEF velocity into the local north/east/up frame at
    // (lat, lon). Rows are the local unit vectors expressed in ECEF.
    const double vN = -sp * cl * Vx - sp * sl * Vy + cp * Vz;
    const double vE = -sl * Vx      + cl * Vy;
    const double vU =  cp * cl * Vx + cp * sl * Vy + sp * Vz;

    speed_mps = std::hypot(vN, vE);
    double hdg = std::atan2(vE, vN) * kRadToDeg; // true heading
    if (hdg < 0.0)    hdg += 360.0;
    if (hdg >= 360.0) hdg -= 360.0;
    heading_deg = hdg;
    climb_mps = vU;
}

// ---------------------------------------------------------------------------
// GPS time
// ---------------------------------------------------------------------------

int64_t gpsToUnixMs(int gps_week, double tow_seconds) {
    // The RS41 transmits raw GPS time (week + time-of-week) and carries NO
    // leap-second information in its frame. Per the SondeHub convention
    // (projecthorus/sondehub-infra wiki, "Sonde-Telemetry-Validation" ->
    // Common Issues): "use whatever time is provided by the sonde as-is,
    // unless GPS leap second information is included" — and specifically
    // "Vaisala RS41 sondes transmit GPS time - this is what is uploaded to
    // SondeHub without any conversions." So we deliberately do NOT apply the
    // ~18 s GPS-UTC leap offset: the wider station network uploads GPS time,
    // and correcting to UTC would put every SondeFox RS41 datetime 18 s BEHIND
    // every other station's. Empirically confirmed
    // against live api.v2.sondehub.org data (RS41 datetime ~+16 s ahead of
    // time_received = GPS time). We return GPS time as a Unix-epoch-ms value;
    // the caller stores it in timestamp_utc_ms (historical name — for a
    // GPS-time sonde it carries GPS time) and uploads it verbatim as datetime.
    // Fractional seconds are preserved (ms resolution), never truncated.
    constexpr int64_t kGpsEpochUnixMs = 315964800LL * 1000LL;
    constexpr int64_t kMsPerWeek = 7LL * 24LL * 3600LL * 1000LL;
    return kGpsEpochUnixMs +
           static_cast<int64_t>(gps_week) * kMsPerWeek +
           static_cast<int64_t>(std::llround(tow_seconds * 1000.0));
}

} // namespace sonde::rs41
