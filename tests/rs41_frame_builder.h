// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// RS41 synthetic frame builder — used by tests to construct a fully valid
// RS41 frame from known fields, so the decoder can be verified without RF
// captures. Follows the real air-interface conventions:
//   - the 8-byte sync header is placed in clear (never whitened),
//   - the frame-type byte 0x0F (standard, 320 bytes) at 0x038,
//   - the body is a chain of [type][LEN][payload][crc16-lo][crc16-hi]
//     packets at the fixed positions (FRAME 0x7928 @0x039, PTU 0x7A2A @0x065,
//     GPS1 0x7C1E @0x093, GPS2 0x7D59 @0x0B5, GPS3 0x7B15 @0x112, and the
//     0x7611 tail filler @0x12B that ends exactly at byte 320), each with a
//     valid CRC-16/CCITT over its payload,
//   - two interleaved RS(255,231) parity blocks over the plain body,
//   - XOR whitening over bytes [8, 320) only.
//
// Round-trips with RS41Decoder::decodeFrame.

#ifndef SONDE_RS41_FRAME_BUILDER_H
#define SONDE_RS41_FRAME_BUILDER_H

#include "reed_solomon.h"
#include "rs41_calibration.h"
#include "rs41_protocol.h"

#include <cstring>
#include <string>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

namespace sonde::test {

struct RS41Input {
    std::string serial = "N1234567";
    uint16_t frame_counter = 100;
    uint8_t  battery_tenths = 28;      // 2.8 V
    int gps_week = 2200;
    uint32_t gps_tow_ms = 3 * 86400 * 1000ULL; // Wed 00:00
    double lat_deg = 50.0;
    double lon_deg = 8.0;
    double alt_meters = 25000.0;
    double speed_mps = 8.0;
    double heading_deg = 270.0;
    double climb_mps = -5.0;
    // Rotating calconf subframe carried by this frame: index byte at 0x052,
    // 16 payload bytes after it (defaults — index 0, zero payload — keep
    // legacy frames byte-identical). Both sit inside the CRC-protected FRAME
    // packet, exactly as on air.
    uint8_t cal_index = 0;
    uint8_t cal_data[rs41::kSubframeBytes] = {};
    // Raw PTU measurements: twelve 24-bit little-endian oscillator counts in
    // the pck_PTU payload (temperature triplet = meas[0..2], humidity
    // triplet = meas[3..5]).
    uint32_t ptu_meas[12] = {};
};

// WGS84 -> ECEF (inverse of rs41_protocol ecefToGeodetic), for the builder.
inline void geodeticToEcef(double lat_deg, double lon_deg, double alt_m,
                           double& X, double& Y, double& Z) {
    constexpr double kA = 6378137.0;
    constexpr double kB = 6356752.31424518;
    constexpr double a2_b2 = kA * kA - kB * kB;
    constexpr double e2 = a2_b2 / (kA * kA);
    double phi = lat_deg * M_PI / 180.0;
    double lam = lon_deg * M_PI / 180.0;
    double sp = std::sin(phi), cp = std::cos(phi);
    double sl = std::sin(lam), cl = std::cos(lam);
    double N = kA / std::sqrt(1.0 - e2 * sp * sp);
    X = (N + alt_m) * cp * cl;
    Y = (N + alt_m) * cp * sl;
    Z = (N * (1.0 - e2) + alt_m) * sp;
}

// NED motion -> ECEF velocity (inverse of ecefVelToMotion).
inline void motionToEcefVel(double speed, double heading_deg, double climb,
                            double lat_deg, double lon_deg,
                            double& Vx, double& Vy, double& Vz) {
    double phi = lat_deg * M_PI / 180.0;
    double lam = lon_deg * M_PI / 180.0;
    double sp = std::sin(phi), cp = std::cos(phi);
    double sl = std::sin(lam), cl = std::cos(lam);
    double h = heading_deg * M_PI / 180.0;
    double vN = speed * std::cos(h);
    double vE = speed * std::sin(h);
    double vU = climb;
    // Inverse of the NED rotation in rs41_protocol.cpp.
    Vx = -vN * sp * cl - vE * sl + vU * cp * cl;
    Vy = -vN * sp * sl + vE * cl + vU * cp * sl;
    Vz =  vN * cp                 + vU * sp;
}

// Encode `in` into a full 320-byte RS41 frame exactly as it comes off the
// air (plain header, whitened body) — ready for RS41Decoder::decodeFrame.
inline void buildRS41Frame(const RS41Input& in, uint8_t out[rs41::kNDataLen]) {
    std::memset(out, 0, rs41::kNDataLen);

    // 1) Plain (un-whitened) header + standard frame-type byte.
    std::memcpy(out, rs41::kHeaderBytes, rs41::kHeaderLen);
    out[rs41::kPosFrameType] = rs41::kFrameTypeStd;

    // 2) Packet scaffolding: [type][LEN] at each fixed position. The low
    //    byte of each packet-id constant is that packet's fixed LEN.
    auto stampId = [&](int pos, uint16_t pck) {
        out[pos]     = static_cast<uint8_t>(pck >> 8);
        out[pos + 1] = static_cast<uint8_t>(pck & 0xFF);
    };
    stampId(rs41::kPosFrame, rs41::kPckFrame);
    stampId(rs41::kPosPTU,   rs41::kPckPTU);
    stampId(rs41::kPosGPS1,  rs41::kPckGPS1);
    stampId(rs41::kPosGPS2,  rs41::kPckGPS2);
    stampId(rs41::kPosGPS3,  rs41::kPckGPS3);
    stampId(rs41::kPosAux,   rs41::kPckZeroStd); // std frame: 0x7611 filler

    // 3) FRAME packet payload: counter, serial, battery.
    out[rs41::kPosFrameNb + 0] = static_cast<uint8_t>(in.frame_counter & 0xFF);
    out[rs41::kPosFrameNb + 1] = static_cast<uint8_t>(in.frame_counter >> 8);
    char sid[8];
    std::memset(sid, 0, sizeof(sid));
    std::memcpy(sid, in.serial.c_str(), std::min<size_t>(8, in.serial.size()));
    std::memcpy(out + rs41::kPosSondeID, sid, 8);
    out[rs41::kPosBattVolts] = in.battery_tenths;

    // 4) GPS1 payload: week + TOW.
    out[rs41::kPosGPSweek + 0] = static_cast<uint8_t>(in.gps_week & 0xFF);
    out[rs41::kPosGPSweek + 1] = static_cast<uint8_t>(in.gps_week >> 8);
    out[rs41::kPosGPSiTOW + 0] = static_cast<uint8_t>(in.gps_tow_ms & 0xFF);
    out[rs41::kPosGPSiTOW + 1] = static_cast<uint8_t>((in.gps_tow_ms >> 8) & 0xFF);
    out[rs41::kPosGPSiTOW + 2] = static_cast<uint8_t>((in.gps_tow_ms >> 16) & 0xFF);
    out[rs41::kPosGPSiTOW + 3] = static_cast<uint8_t>((in.gps_tow_ms >> 24) & 0xFF);

    // 5) GPS3 payload: ECEF position (cm) and velocity (cm/s).
    double X, Y, Z;
    geodeticToEcef(in.lat_deg, in.lon_deg, in.alt_meters, X, Y, Z);
    int32_t Xi = static_cast<int32_t>(std::lround(X * 100.0));
    int32_t Yi = static_cast<int32_t>(std::lround(Y * 100.0));
    int32_t Zi = static_cast<int32_t>(std::lround(Z * 100.0));
    auto putI32 = [&](int pos, int32_t v) {
        for (int i = 0; i < 4; ++i) out[pos + i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFF);
    };
    putI32(rs41::kPosEcefX, Xi);
    putI32(rs41::kPosEcefY, Yi);
    putI32(rs41::kPosEcefZ, Zi);

    double Vx, Vy, Vz;
    motionToEcefVel(in.speed_mps, in.heading_deg, in.climb_mps,
                    in.lat_deg, in.lon_deg, Vx, Vy, Vz);
    auto putI16 = [&](int pos, int16_t v) {
        out[pos + 0] = static_cast<uint8_t>(v & 0xFF);
        out[pos + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
    };
    putI16(rs41::kPosEcefV + 0, static_cast<int16_t>(std::lround(Vx * 100.0)));
    putI16(rs41::kPosEcefV + 2, static_cast<int16_t>(std::lround(Vy * 100.0)));
    putI16(rs41::kPosEcefV + 4, static_cast<int16_t>(std::lround(Vz * 100.0)));

    // 5b) Calconf subframe (index byte + 16 payload bytes at 0x052, inside
    //     the FRAME packet) and the twelve 24-bit LE raw PTU measurements.
    //
    //     The PTU payload starts at kPosPTU + 2, derived from the AIR FORMAT --
    //     the packet header is [type][LEN] and LEN is the low byte of the id
    //     (rs41_protocol.h) -- deliberately NOT from whatever offset the decoder
    //     happens to read. A fixture generated to agree with its reader
    //     cannot detect that the reader is wrong. A fixture encodes the
    //     SPEC; the reader is the thing under test.
    //     Written BEFORE sealing so the packet CRCs cover them, exactly as on air.
    constexpr int kPtuPayload = rs41::kPosPTU + 2;
    out[rs41::kPosCalData] = in.cal_index;
    std::memcpy(out + rs41::kPosCalData + 1, in.cal_data, rs41::kSubframeBytes);
    for (int i = 0; i < 12; ++i) {
        const uint32_t v = in.ptu_meas[i];
        out[kPtuPayload + 3 * i + 0] = static_cast<uint8_t>(v & 0xFF);
        out[kPtuPayload + 3 * i + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
        out[kPtuPayload + 3 * i + 2] = static_cast<uint8_t>((v >> 16) & 0xFF);
    }

    // 6) Seal every packet: CRC-16/CCITT over the LEN payload bytes, stored
    //    little-endian right after the payload.
    auto sealPacket = [&](int pos) {
        const int plen = out[pos + 1];
        const uint16_t crc = rs41::crc16(out + pos + 2, plen);
        out[pos + 2 + plen + 0] = static_cast<uint8_t>(crc & 0xFF);
        out[pos + 2 + plen + 1] = static_cast<uint8_t>(crc >> 8);
    };
    sealPacket(rs41::kPosFrame);
    sealPacket(rs41::kPosPTU);
    sealPacket(rs41::kPosGPS1);
    sealPacket(rs41::kPosGPS2);
    sealPacket(rs41::kPosGPS3);
    sealPacket(rs41::kPosAux);

    // 7) Compute RS parity for both interleaved codewords over the PLAIN
    //    body and store into the parity region [8..55]. The encoder takes
    //    the message block (even/odd bytes from offset 56, zero-padded to
    //    231 symbols) and produces 24 parity bytes each.
    ReedSolomon rs(12, 0);
    uint8_t kblock1[255] = {}, kblock2[255] = {};
    for (int i = 0; i < rs41::kRsK; ++i) {
        int idx = rs41::kMsgPos + 2 * i;
        kblock1[i] = (idx     < rs41::kNDataLen) ? out[idx]     : 0;
        kblock2[i] = (idx + 1 < rs41::kNDataLen) ? out[idx + 1] : 0;
    }
    uint8_t par1[24], par2[24];
    rs.encode(kblock1, rs41::kRsK, par1);
    rs.encode(kblock2, rs41::kRsK, par2);
    for (int i = 0; i < rs41::kRsR; ++i) {
        out[rs41::kParPos + i]              = par1[i];
        out[rs41::kParPos + i + rs41::kRsR] = par2[i];
    }

    // 8) Whiten the body (bytes 8..320). The header stays in clear, exactly
    //    as transmitted; the decoder de-whitens the body before parsing.
    rs41::applyWhitening(out, rs41::kNDataLen);
}

// Modulate a 320-byte off-air RS41 frame into FM audio samples for the
// demodulator-in-the-loop test. NRZ bits map to +/- frequency deviation; the
// differential FM demod recovers the bit sign. `sample_rate` default 48 kHz,
// `baud` 4800. `samples_per_bit` must be >= ~8 for clean recovery. A short
// zero tail is appended so the demodulator's final symbol window closes
// inside the buffer (a real transmitter keeps running after the frame).
inline std::vector<float> modulateRS41ToAudio(const uint8_t frame[rs41::kNDataLen],
                                              double sample_rate = 48000.0,
                                              double baud = 4800.0) {
    const double spb = sample_rate / baud;
    const int spb_i = std::max(1, static_cast<int>(std::round(spb)));
    // Each bit produces `spb_i` audio samples at +/- dev. The pipeline's
    // pushFMAudio feeds these straight into the RS41 symbol slicer, which
    // slices on sign — so the magnitude just needs to be nonzero and
    // consistent. We use +/-1 for clarity.
    std::vector<float> out;
    out.reserve(static_cast<size_t>(rs41::kNDataLen) * 8u * static_cast<size_t>(spb_i) + 4u * spb_i);
    // Bits are transmitted LSB-first within each byte (matches the
    // rs41::kHeaderBits sync-string ordering and the demodulator's packing).
    for (int i = 0; i < rs41::kNDataLen * 8; ++i) {
        uint8_t bit = (frame[i / 8] >> (i % 8)) & 1;
        float v = bit ? 1.0f : -1.0f;
        for (int s = 0; s < spb_i; ++s) out.push_back(v);
    }
    for (int s = 0; s < 4 * spb_i; ++s) out.push_back(0.0f);
    return out;
}

} // namespace sonde::test

#endif // SONDE_RS41_FRAME_BUILDER_H
