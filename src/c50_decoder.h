// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin C50Decoder (first-party, not
// part of this repository): same packet layout, id table, range gates and
// pairing rule; its unit-test vectors, including the 22 packets from a real
// recording, are ported in tests/test_afsk_lanes.cpp.
// See PROVENANCE.md.
//
// Meteolabor SRS-C50 packet framer and telemetry assembler.

#ifndef SONDE_C50_DECODER_H
#define SONDE_C50_DECODER_H

#include <cstddef>
#include <cstdint>

namespace sonde {
namespace c50 {

// One merged snapshot. The sonde sends a single quantity per packet, so a fix
// is assembled from a rotation of packets (about 14) and published when the
// altitude packet, last of the position triplet in id order, is accepted.
// The position is always fresh; every other field is the most recent accepted
// value, with a has_* flag that stays false until first seen.
struct Fix {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double altitude_meters = 0.0;      // above the geoid
    bool   has_air_temperature = false;
    double air_temperature_c = 0.0;
    bool   has_humidity = false;       // exactly 0.0 % is a real reading
    double humidity_pct = 0.0;
    bool   has_gps_quality = false;
    int    num_sats = 0;
    double hdop = 0.0;
    bool   has_date = false;
    int    year = 0, month = 0, day = 0;
    bool   has_time = false;
    int    hour = 0, minute = 0, second = 0;
    bool   has_serial = false;
    int    serial_decimal = 0;         // the number printed on the label
    bool   has_type_code = false;
    int    type_code = 0;              // 228 = C50, 229 = C50 + auxiliary
};

class FixSink {
public:
    virtual ~FixSink() = default;
    virtual void onC50Fix(const Fix& fix) = 0;
};

// Every packet is nine bytes:
//
//     offset 0..1   0x00 0xFF   fixed preamble
//     offset 2      packet id
//     offset 3..6   payload, 32-bit big-endian
//     offset 7..8   checksum A, B
//
// The preamble can occur inside a payload, so it only marks a candidate; the
// checksum (Fletcher-16 over offsets 2..6 with the second sum one's-
// complemented) is the validity gate. On a failure the framer slips one byte.
// Payloads are IEEE-754 binary32 for the measurements and integers for date
// and time (packed decimal DDMMYY / HHMMSS), position (signed NMEA-style
// DDMM.MMMMM x 1e5), altitude (signed decimetres), GPS quality (10000 x HDOP
// + satellites), serial (16 bits) and type code. A checksum-valid packet can
// still be mis-framed, so every field is range-gated before it is folded in.
class FrameDecoder {
public:
    static constexpr int kPacketLen = 9;
    static constexpr int kIdAirTemperature = 0x03;
    static constexpr int kIdHumidity = 0x10;
    static constexpr int kIdDate = 0x14;
    static constexpr int kIdTime = 0x15;
    static constexpr int kIdLatitude = 0x16;
    static constexpr int kIdLongitude = 0x17;
    static constexpr int kIdAltitude = 0x18;
    static constexpr int kIdGpsQuality = 0x1B;
    static constexpr int kIdSerial = 0x64;
    static constexpr int kIdType = 0x66;

    // A latitude and a longitude further apart than this many accepted
    // packets are never paired into a fix (weak-signal staleness bound).
    static constexpr int64_t kMaxPairSeparation = 40;

    // Fletcher-16 over the five bytes [id, p0..p3]; returns (A << 8) | B.
    static uint16_t checksum(const uint8_t* idAndPayload);
    // Signed NMEA-style DDMM.MMMMM x 1e5 to decimal degrees.
    static double nmeaToDegrees(int32_t value);

    void pushByte(int b, FixSink& sink);
    // Forget buffered bytes and the running snapshot (a new signal); the
    // packet counters are lifetime statistics and survive.
    void reset() {
        len_ = 0;
        snap_ = Fix();
        has_latitude_ = has_longitude_ = false;
        latitude_at_ = longitude_at_ = 0;
    }

    uint64_t packetsOk() const { return packets_ok_; }
    uint64_t checksumFailures() const { return checksum_failures_; }

private:
    void hunt(FixSink& sink);
    void fold(const uint8_t* p, FixSink& sink);

    uint8_t  buf_[4 * kPacketLen] = {};
    int      len_ = 0;
    uint64_t packets_ok_ = 0;
    uint64_t checksum_failures_ = 0;

    // Running snapshot. The position halves remember the accepted-packet
    // ordinal they arrived at so staleness can be bounded.
    Fix     snap_;
    bool    has_latitude_ = false, has_longitude_ = false;
    int64_t latitude_at_ = 0, longitude_at_ = 0;
};

} // namespace c50
} // namespace sonde

#endif // SONDE_C50_DECODER_H
