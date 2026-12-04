// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see c50_decoder.h.

#include "c50_decoder.h"

#include <cmath>
#include <cstring>

namespace sonde {
namespace c50 {

namespace {

constexpr int kPreamble0 = 0x00;
constexpr int kPreamble1 = 0xFF;

constexpr double kAltitudeMinM = -500.0;
constexpr double kAltitudeMaxM = 60000.0;
constexpr double kTemperatureMinC = -150.0;
constexpr double kTemperatureMaxC = 100.0;
constexpr double kHumidityMaxPct = 110.0;   // the sensor reads to 110

inline double floatFromBits(int32_t raw) {
    float f;
    std::memcpy(&f, &raw, sizeof(f));
    return static_cast<double>(f);
}

} // namespace

// Computed as the sonde does: A starts at the id, B at its complement, and
// each payload byte does A += p then B -= A (all mod 256). A is sent first.
uint16_t FrameDecoder::checksum(const uint8_t* b) {
    unsigned a = b[0];
    unsigned c = 0xFFu - a;
    for (int i = 1; i <= 4; ++i) {
        a = (a + b[i]) & 0xFFu;
        c = (c - a) & 0xFFu;
    }
    return static_cast<uint16_t>((a << 8) | c);
}

// Truncation toward zero and a remainder that follows the dividend's sign
// make both parts negative together, so one expression serves all four
// quadrants; 179 deg 59.99999' (1_795_999_999) fits signed 32-bit.
double FrameDecoder::nmeaToDegrees(int32_t value) {
    const int32_t degrees_part = value / 10000000;
    const int32_t minutes_part = value % 10000000;
    return degrees_part + minutes_part / 6000000.0;
}

void FrameDecoder::pushByte(int b, FixSink& sink) {
    if (len_ == static_cast<int>(sizeof(buf_))) {
        // Pathological non-packet data filled the buffer; slip one byte.
        std::memmove(buf_, buf_ + 1, static_cast<size_t>(len_ - 1));
        --len_;
    }
    buf_[len_++] = static_cast<uint8_t>(b & 0xFF);
    hunt(sink);
}

void FrameDecoder::hunt(FixSink& sink) {
    int start = 0;
    while (len_ - start >= 2) {
        if (buf_[start] != kPreamble0 || buf_[start + 1] != kPreamble1) {
            ++start;
            continue;
        }
        if (len_ - start < kPacketLen) break;       // wait for more bytes

        const uint8_t* p = buf_ + start;
        const uint16_t wire = static_cast<uint16_t>((p[7] << 8) | p[8]);
        if (checksum(p + 2) == wire) {
            ++packets_ok_;
            fold(p, sink);
            start += kPacketLen;
        } else {
            ++checksum_failures_;
            ++start;                                // slip one byte, realign
        }
    }
    if (start > 0) {
        std::memmove(buf_, buf_ + start, static_cast<size_t>(len_ - start));
        len_ -= start;
    }
}

// Range-gates the accepted packet at `p` and folds it into the snapshot.
void FrameDecoder::fold(const uint8_t* p, FixSink& sink) {
    const int32_t raw = static_cast<int32_t>(
        (static_cast<uint32_t>(p[3]) << 24) | (static_cast<uint32_t>(p[4]) << 16) |
        (static_cast<uint32_t>(p[5]) << 8) | static_cast<uint32_t>(p[6]));
    switch (p[2]) {
        case kIdAirTemperature: {
            const double t = floatFromBits(raw);
            if (std::isfinite(t) && t >= kTemperatureMinC && t <= kTemperatureMaxC) {
                snap_.has_air_temperature = true;
                snap_.air_temperature_c = t;
            }
            break;
        }
        case kIdHumidity: {
            // 0.0 % is a real reading in the dry stratosphere.
            const double u = floatFromBits(raw);
            if (std::isfinite(u) && u >= 0.0 && u <= kHumidityMaxPct) {
                snap_.has_humidity = true;
                snap_.humidity_pct = u;
            }
            break;
        }
        case kIdDate: {
            const int d = raw / 10000;
            const int m = (raw / 100) % 100;
            const int y = raw % 100;
            if (raw >= 0 && d >= 1 && d <= 31 && m >= 1 && m <= 12) {
                snap_.has_date = true;
                snap_.day = d;
                snap_.month = m;
                snap_.year = 2000 + y;
            }
            break;
        }
        case kIdTime: {
            const int h = raw / 10000;
            const int m = (raw / 100) % 100;
            const int s = raw % 100;
            if (raw >= 0 && h <= 23 && m <= 59 && s <= 59) {
                snap_.has_time = true;
                snap_.hour = h;
                snap_.minute = m;
                snap_.second = s;
            }
            break;
        }
        case kIdLatitude: {
            const double lat = nmeaToDegrees(raw);
            if (std::fabs(lat) <= 90.0) {
                snap_.latitude_deg = lat;
                has_latitude_ = true;
                latitude_at_ = static_cast<int64_t>(packets_ok_);
            }
            break;
        }
        case kIdLongitude: {
            const double lon = nmeaToDegrees(raw);
            if (std::fabs(lon) <= 180.0) {
                snap_.longitude_deg = lon;
                has_longitude_ = true;
                longitude_at_ = static_cast<int64_t>(packets_ok_);
            }
            break;
        }
        case kIdAltitude: {
            // Publishes the merged snapshot: altitude follows the position
            // pair in id order, so a rotation is complete when it arrives.
            const double alt = raw / 10.0;
            if (alt < kAltitudeMinM || alt > kAltitudeMaxM) break;
            if (!has_latitude_ || !has_longitude_) break;
            const int64_t apart = latitude_at_ - longitude_at_;
            if ((apart < 0 ? -apart : apart) > kMaxPairSeparation) break;
            Fix fix = snap_;
            fix.altitude_meters = alt;
            sink.onC50Fix(fix);
            break;
        }
        case kIdGpsQuality:
            if (raw >= 0) {
                snap_.has_gps_quality = true;
                snap_.num_sats = raw % 100;
                snap_.hdop = (raw / 100) / 100.0;
            }
            break;
        case kIdSerial:
            if (raw >= 0 && raw <= 0xFFFF) {
                snap_.has_serial = true;
                snap_.serial_decimal = raw;
            }
            break;
        case kIdType:
            snap_.has_type_code = true;
            snap_.type_code = raw;
            break;
        default:
            break;  // other ids: checksum-verified and counted, not folded
    }
}

} // namespace c50
} // namespace sonde
