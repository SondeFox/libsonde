// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 protocol constants and pure utilities: header bits, whitening mask,
// CRC-16/CCITT, ECEF->WGS84, GPS week/TOW -> UTC. These are Vaisala RS41
// protocol facts (constants, offsets, standard algorithms).

#ifndef SONDE_RS41_PROTOCOL_H
#define SONDE_RS41_PROTOCOL_H

#include <cstdint>
#include <string>

namespace sonde::rs41 {

// --- Frame geometry (RS41 air-protocol constants) ---
constexpr int kHeaderLen   = 8;
constexpr int kParPos      = 8;     // parity bytes start here
constexpr int kMsgPos      = 56;    // interleaved message bytes start here
constexpr int kNDataLen    = 320;   // standard frame length
constexpr int kXDataLen    = 198;   // extended (aux) extra bytes
constexpr int kFrameLenMax = kNDataLen + kXDataLen; // 518
constexpr int kRsN = 255;
constexpr int kRsR = 24;
constexpr int kRsK = kRsN - kRsR;   // 231

// Air interface: 4800 baud GFSK, 1 bit/symbol.
constexpr int kBaudRate = 4800;

// 64-bit sync header, NRZ bit string exactly as transmitted (the header goes
// out UN-whitened; whitening starts at frame byte 8). The bits are the
// LSB-first serialization of kHeaderBytes.
extern const char kHeaderBits[65];           // null-terminated 64 chars
extern const uint8_t kHeaderBytes[8];        // 0x10 B6 CA 11 22 96 12 F8

// 64-byte whitening/XOR mask. Applied frame[n] ^= mask[n % 64] to every byte
// AFTER the 8-byte header; the mask index n is the absolute byte position
// within the frame, i.e. the header occupies (but does not consume) mask
// positions 0..7.
extern const uint8_t kWhiteningMask[64];

// Fixed packet IDs. Each packet is laid out [type][LEN][payload][crc16], so
// the low byte of each 16-bit id constant is the packet's fixed LEN byte
// (e.g. 0x7928: type 0x79, 40-byte payload). Successive packets abut:
// next_pos = pos + 2 + LEN + 2.
constexpr uint16_t kPckFrame = 0x7928;   // pos 0x039
constexpr uint16_t kPckPTU   = 0x7A2A;   // pos 0x065
constexpr uint16_t kPckGPS1  = 0x7C1E;   // pos 0x093
constexpr uint16_t kPckGPS2  = 0x7D59;   // pos 0x0B5
constexpr uint16_t kPckGPS3  = 0x7B15;   // pos 0x112 (ECEF pos/vel)
constexpr uint16_t kPckAux   = 0x7E00;   // pos 0x12B
constexpr uint16_t kPckZero  = 0x7600;
constexpr uint16_t kPckZeroStd = 0x7611; // std-frame tail filler: ends at 320
constexpr uint16_t kPckPosDateTime = 0x8226; // firmware >= 0x50dd
constexpr uint16_t kPckCrypt = 0x80A7;       // encrypted RS41-SGM (skip)

// Frame-type byte: selects the standard vs extended (aux) frame length.
constexpr int kPosFrameType = 0x038;
constexpr uint8_t kFrameTypeStd = 0x0F;
constexpr uint8_t kFrameTypeExt = 0xF0;

// Packet positions within a de-whitened frame.
constexpr int kPosFrame     = 0x039;
constexpr int kPosPTU       = 0x065;
constexpr int kPosGPS1      = 0x093;
constexpr int kPosGPS2      = 0x0B5;
constexpr int kPosGPS3      = 0x112;
constexpr int kPosAux       = 0x12B;

// Field offsets within a de-whitened standard frame.
constexpr int kPosFrameNb   = 0x03B;   // u16 LE
constexpr int kPosSondeID   = 0x03D;   // 8-byte ASCII
constexpr int kPosBattVolts = 0x045;   // byte/10 V
constexpr int kPosGPSweek   = 0x095;   // u16 LE
constexpr int kPosGPSiTOW   = 0x097;   // u32 LE, ms
constexpr int kPosEcefX     = 0x114;   // i32 LE, cm
constexpr int kPosEcefY     = 0x118;
constexpr int kPosEcefZ     = 0x11C;
constexpr int kPosEcefV     = 0x120;   // 3x i16 LE, cm/s
// Satellites used in the fix: byte 18 of the GPS3 payload, i.e. immediately
// after the three ECEF velocity components. Inside the same CRC-checked
// packet as the position it describes, so a CRC-valid GPS3 certifies both.
// Verified against 414 frames of a real RS41-SG cross-checked with six
// independent receivers via SondeHub: 414/414 exact on every frame whose
// GPS3 CRC passed.
constexpr int kPosNumSats   = 0x126;   // u8

// --- CRC-16/CCITT, poly 0x1021, init 0xFFFF, no refin/refout.
uint16_t crc16(const uint8_t* data, int len);

// Apply/remove the whitening mask in place over frame bytes [8, len). The
// 8-byte header is transmitted in clear and left untouched; the mask index
// for byte n is n % 64 (absolute frame position). XOR is an involution, so
// the same call both whitens and de-whitens.
void applyWhitening(uint8_t* frame, int len);

// Run the two interleaved RS(255,231) codewords and write corrected bytes back.
// Returns the number of symbols corrected (sum across both codewords), or a
// negative value if uncorrectable.
int errorCorrect(uint8_t* frame, int frame_len);

// ECEF (metres) -> WGS84 geodetic lat(deg)/lon(deg)/alt(m).
// (Standard WGS84 ellipsoid: a=6378137.0, b=6356752.31424518.)
void ecefToGeodetic(double X, double Y, double Z,
                    double& lat_deg, double& lon_deg, double& alt_m);

// Rotate ECEF velocity (m/s) into local NED and return horizontal speed,
// heading (deg, true), and vertical (climb) rate.
void ecefVelToMotion(double Vx, double Vy, double Vz,
                     double lat_deg, double lon_deg,
                     double& speed_mps, double& heading_deg, double& climb_mps);

// GPS week + seconds-of-week -> Unix epoch milliseconds of GPS TIME (NOT
// leap-corrected UTC). Epoch: GPS start 1980-01-06T00:00:00Z = 315964800 s
// Unix; callers pass the full (rollover-resolved) week number. Per the
// SondeHub convention the RS41's GPS time is uploaded as-is (no leap-second
// conversion) to match the reference network — see the .cpp for the full
// rationale.
int64_t gpsToUnixMs(int gps_week, double tow_seconds);

} // namespace sonde::rs41

#endif // SONDE_RS41_PROTOCOL_H
