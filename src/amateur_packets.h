// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin sources (first-party, not
// part of this repository): HorusV3Packet, HorusV1Packet (crc16,
// HorusPayloadIds.validCallsign), UkhasSentence and OpenStratoKitSentence.
// Protocol facts are the ones those sources record; PROVENANCE.md lists where
// they come from.
//
// Packet-level codecs of the Amateur payloads, shared by the decoder lanes in
// libsonde and by a SondeHub uploader built on it (which re-verifies the
// checksum-protected original at admission and again when it builds the
// request, as the Kotlin HorusSourcePolicy / OpenStratoKitSourcePolicy do).
//
// Header only on purpose: both libraries include this one text, neither
// links the other, and a firmware that links both gets one inline definition.
// No heap, no exceptions, no dependency beyond the C library.

#ifndef SONDE_AMATEUR_PACKETS_H
#define SONDE_AMATEUR_PACKETS_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace sonde_amateur {

// HorusPayloadIds.validCallsign: 1..64 of [A-Za-z0-9-/_].
constexpr size_t kCallsignMax = 64;

inline bool validCallsign(const char* s, size_t n) {
    if (s == nullptr || n < 1 || n > kCallsignMax) return false;
    for (size_t i = 0; i < n; ++i) {
        const char c = s[i];
        const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                        (c >= '0' && c <= '9') || c == '-' || c == '/' || c == '_';
        if (!ok) return false;
    }
    return true;
}

// CRC-16/CCITT-FALSE: x^16+x^12+x^5+1, initial FFFF, no reflection, no XOR.
inline uint16_t crc16(const uint8_t* p, size_t n) {
    unsigned crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= static_cast<unsigned>(p[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = ((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u)) & 0xFFFFu;
        }
    }
    return static_cast<uint16_t>(crc);
}

// ------------------------------------------------------------ Horus V3 --

// The fields of a checksum- and grammar-valid Horus Binary V3 packet that the
// lanes and the uploader use. Everything else in the packet (extra sensors,
// counts, custom octets, unknown extension additions) is validated exactly as
// the Kotlin reader validates it and then dropped; a host that wants it
// re-reads the raw packet.
struct HorusV3 {
    char   callsign[16] = {0};      // 1..15 characters
    int    frame_counter = 0;       // 0..65535
    int    time_of_day = -1;        // -1 = unknown; 0..86400 (86400 kept as sent)
    bool   has_position = false;    // false when both coordinates are 0
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    bool   has_altitude = false;    // false for the -1000 m sentinel
    double altitude_m = 0.0;
    bool   has_speed = false;
    double speed_mps = 0.0;
    int    satellites = -1;         // -1 = absent
    bool   has_climb = false;
    double climb_mps = 0.0;
    bool   has_pressure = false;
    double pressure_hpa = 0.0;
    bool   has_humidity = false;
    double humidity_pct = 0.0;
    bool   has_internal_c = false;  // temperatures container, channel 0
    double internal_c = 0.0;
    bool   has_external_c = false;  // channel 1: HorusTelemetry.temperatureC
    double external_c = 0.0;
    bool   has_battery = false;     // voltages container, channel 0
    double battery_v = 0.0;
    int    gnss = -1;
    int    custom_len = -1;         // -1 = absent, else 0..128 octets
    int    via = -1;                // -1 = absent; 0 normal, 1 nohub, 2..7 reserved
    int    unknown_extensions = 0;
    // (via absent or 0) and no unknown extension addition.
    bool   upload_allowed = false;
};

namespace detail {

class V3Bits {
public:
    V3Bits(const uint8_t* bytes, size_t len, size_t pos)
        : b_(bytes), nbits_(len * 8), pos_(pos) {}

    bool ok() const { return ok_; }
    void fail() { ok_ = false; }
    void require(bool cond) { if (!cond) ok_ = false; }
    int remaining() const { return static_cast<int>(nbits_ - pos_); }

    uint32_t read(int count) {
        if (!ok_ || count < 0 || count > 31 || count > remaining()) {
            ok_ = false;
            return 0;
        }
        uint32_t v = 0;
        for (int i = 0; i < count; ++i) {
            v = (v << 1) | ((b_[pos_ / 8] >> (7 - pos_ % 8)) & 1u);
            ++pos_;
        }
        return v;
    }
    bool boolean() { return read(1) != 0; }

    int constrained(int minimum, int maximum) {
        const int64_t range = static_cast<int64_t>(maximum) - minimum + 1;
        int width = 0;
        int64_t capacity = 1;
        while (capacity < range) { capacity <<= 1; ++width; }
        const uint32_t offset = read(width);
        if (static_cast<int64_t>(offset) >= range) { ok_ = false; return minimum; }
        return minimum + static_cast<int>(offset);
    }

    // Reads `count` octets into out (>= 128 bytes). Returns the count, or -1.
    int octets(int count, uint8_t* out) {
        if (!ok_ || count < 0 || count > 128 || count > remaining() / 8) {
            ok_ = false;
            return -1;
        }
        for (int i = 0; i < count; ++i) out[i] = static_cast<uint8_t>(read(8));
        return ok_ ? count : -1;
    }

    int length() {
        const int first = static_cast<int>(read(8));
        if (!ok_) return 0;
        if (first < 128) return first;
        // Fragmented values cannot fit a 128-octet packet.
        if ((first & 64) != 0) { ok_ = false; return 0; }
        const int value = ((first & 63) << 8) | static_cast<int>(read(8));
        if (!ok_ || value < 128) { ok_ = false; return 0; }
        return value;
    }

    int smallLength() {
        if (!boolean()) return static_cast<int>(read(6)) + 1;
        const int v = length();
        if (v <= 64) ok_ = false;
        return v;
    }

    // out may be nullptr (validation only); cap includes the terminator.
    void characters(int minimum, int maximum, const char* alphabet, int alphabet_len,
                    char* out, size_t cap) {
        const int size = constrained(minimum, maximum);
        if (!ok_ || size > remaining() / 6) { ok_ = false; return; }
        for (int i = 0; i < size; ++i) {
            const int value = static_cast<int>(read(6));
            if (!ok_ || value >= alphabet_len) { ok_ = false; return; }
            if (out != nullptr && static_cast<size_t>(i) + 1 < cap) out[i] = alphabet[value];
        }
        if (out != nullptr && cap > 0) {
            out[static_cast<size_t>(size) < cap ? static_cast<size_t>(size) : cap - 1] = '\0';
        }
    }

    void finishEncoding() {
        // UPER completes its final octet with zero bits; the rest of the
        // fixed-size radio frame is CRC-covered filler.
        const int padding = static_cast<int>((8 - pos_ % 8) % 8);
        if (read(padding) != 0) ok_ = false;
    }

private:
    const uint8_t* b_;
    size_t nbits_;
    size_t pos_;
    bool ok_ = true;
};

// A two's-complement INTEGER in its minimal encoding.
inline bool signedIntegerValid(const uint8_t* bytes, int n) {
    if (n < 1) return false;
    if (n > 1) {
        const int first = bytes[0];
        const bool next_negative = (bytes[1] & 128) != 0;
        if ((first == 0 && !next_negative) || (first == 255 && next_negative)) return false;
    }
    return true;
}

// -?[1-9]([0-9]*[1-9])?\.E(\+0|-?[1-9][0-9]*), the whole text.
inline bool decimalRealValid(const uint8_t* t, int n) {
    int i = 0;
    if (i < n && t[i] == '-') ++i;
    const int digits = i;
    while (i < n && t[i] >= '0' && t[i] <= '9') ++i;
    if (i == digits) return false;
    if (t[digits] == '0' || t[i - 1] == '0') return false;
    if (i + 1 >= n || t[i] != '.' || t[i + 1] != 'E') return false;
    i += 2;
    if (i + 2 == n && t[i] == '+' && t[i + 1] == '0') return true;
    if (i < n && t[i] == '-') ++i;
    if (i >= n || t[i] < '1' || t[i] > '9') return false;
    ++i;
    while (i < n && t[i] >= '0' && t[i] <= '9') ++i;
    return i == n;
}

// CER/DER REAL contents.
inline bool realValid(const uint8_t* bytes, int n) {
    if (n == 0) return true;
    const int first = bytes[0];
    if (first >= 64 && first <= 67) return n == 1;
    if (first == 3) return decimalRealValid(bytes + 1, n - 1);
    if ((first & 128) == 0 || (first & 60) != 0) return false;
    int offset = 1;
    int exponent_size;
    if ((first & 3) < 3) {
        exponent_size = (first & 3) + 1;
    } else {
        if (n <= offset) return false;
        exponent_size = bytes[offset++];
        if (exponent_size <= 3) return false;
    }
    if (exponent_size >= n - offset) return false;
    if (!signedIntegerValid(bytes + offset, exponent_size)) return false;
    offset += exponent_size;
    return bytes[offset] != 0 && (bytes[n - 1] & 1) != 0;
}

inline void v3Integer(V3Bits& bits) {
    uint8_t tmp[128];
    const int n = bits.octets(bits.length(), tmp);
    if (n < 0 || !signedIntegerValid(tmp, n)) bits.fail();
}

inline void v3Real(V3Bits& bits) {
    uint8_t tmp[128];
    const int n = bits.octets(bits.length(), tmp);
    if (n < 0 || !realValid(tmp, n)) bits.fail();
}

inline void v3Text(V3Bits& bits) {
    static const char kText[] =
        " +-/0123456789=ABCDEFGHIJKLMNOPQRSTUVWXYZ_abcdefghijklmnopqrstuvwxyz.";
    const int alphabet = static_cast<int>(sizeof(kText) - 1);
    const int count = bits.constrained(0, 255);
    if (!bits.ok() || count > bits.remaining() / 7) { bits.fail(); return; }
    bool ascii = true, indexed = true;
    for (int i = 0; i < count; ++i) {
        const int code = static_cast<int>(bits.read(7));
        if (code == 0 || memchr(kText, code, static_cast<size_t>(alphabet)) == nullptr) ascii = false;
        if (code >= alphabet) indexed = false;
    }
    // Empty text is valid; otherwise one of the two alphabets must hold.
    if (count > 0 && !ascii && !indexed) bits.fail();
}

inline void v3Sensor(V3Bits& bits) {
    static const char kName[] = "-0123456789abcdefghijklmnopqrstuvwxyz";
    const bool has_name = bits.boolean();
    const bool has_values = bits.boolean();
    if (has_name) {
        bits.characters(1, 20, kName, static_cast<int>(sizeof(kName) - 1), nullptr, 0);
    }
    if (!has_values || !bits.ok()) return;
    switch (bits.read(2)) {
        case 0: v3Text(bits); break;
        case 1: {
            const int n = bits.constrained(1, 4);
            for (int i = 0; i < n && bits.ok(); ++i) v3Integer(bits);
            break;
        }
        case 2: {
            const int n = bits.constrained(1, 4);
            for (int i = 0; i < n && bits.ok(); ++i) v3Real(bits);
            break;
        }
        default:
            for (int i = 0; i < 8; ++i) bits.boolean();
            break;
    }
}

} // namespace detail

// HorusV3Packet.decode: lengths 32/48/64/96/128, CRC-16 over bytes[2..] stored
// little-endian in bytes[0..1], then the schema-specific UPER body.
inline bool horusV3Decode(const uint8_t* bytes, size_t len, HorusV3* out) {
    if (bytes == nullptr || out == nullptr) return false;
    if (len != 32 && len != 48 && len != 64 && len != 96 && len != 128) return false;
    const unsigned expected = bytes[0] | (static_cast<unsigned>(bytes[1]) << 8);
    if (crc16(bytes + 2, len - 2) != expected) return false;

    static const char kCallsign[] =
        "-/0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";
    HorusV3 p;
    detail::V3Bits bits(bytes, len, 16);
    const bool extended = bits.boolean();
    bool present[11];
    for (bool& b : present) b = bits.boolean();
    bits.characters(1, 15, kCallsign, static_cast<int>(sizeof(kCallsign) - 1), p.callsign,
                    sizeof(p.callsign));
    p.frame_counter = bits.constrained(0, 65535);
    const int transmitted_time = bits.constrained(-1, 86400);
    const int latitude = bits.constrained(-9000000, 9000000);
    const int longitude = bits.constrained(-18000000, 18000000);
    const int altitude = bits.constrained(-1000, 50000);
    if (present[0]) {
        const int n = bits.constrained(1, 4);
        for (int i = 0; i < n && bits.ok(); ++i) detail::v3Sensor(bits);
    }
    if (present[1]) { p.has_speed = true; p.speed_mps = bits.constrained(0, 512) / 3.6; }
    if (present[2]) p.satellites = bits.constrained(0, 31);
    if (present[3]) { p.has_climb = true; p.climb_mps = bits.constrained(-32767, 32767) / 100.0; }
    if (present[4]) { p.has_pressure = true; p.pressure_hpa = bits.constrained(0, 12000) / 10.0; }
    if (present[5]) {
        bool ch[4];
        for (bool& c : ch) c = bits.boolean();
        for (int i = 0; i < 4; ++i) {
            if (!ch[i]) continue;
            const double v = bits.constrained(-1023, 1023) / 10.0;
            if (i == 0) { p.has_internal_c = true; p.internal_c = v; }
            if (i == 1) { p.has_external_c = true; p.external_c = v; }
        }
    }
    if (present[6]) { p.has_humidity = true; p.humidity_pct = bits.constrained(0, 100); }
    if (present[7]) {
        bool ch[4];
        for (bool& c : ch) c = bits.boolean();
        for (int i = 0; i < 4; ++i) {
            if (!ch[i]) continue;
            const double v = bits.constrained(0, 16383) / 1000.0;
            if (i == 0) { p.has_battery = true; p.battery_v = v; }
        }
    }
    if (present[8]) {
        const int n = bits.constrained(1, 8);
        for (int i = 0; i < n && bits.ok(); ++i) detail::v3Integer(bits);
    }
    if (present[9]) p.gnss = bits.constrained(0, 5);
    if (present[10]) {
        uint8_t tmp[128];
        p.custom_len = bits.octets(bits.constrained(0, 255), tmp);
    }
    if (extended && bits.ok()) {
        const int count = bits.smallLength();
        bits.require(count <= bits.remaining());
        // count <= remaining <= 1024 once the check above passed.
        bool additions[1024];
        bool any = false;
        const int n = bits.ok() ? count : 0;
        for (int i = 0; i < n; ++i) {
            additions[i] = bits.boolean();
            any = any || additions[i];
        }
        bits.require(any);
        for (int i = 0; i < n && bits.ok(); ++i) {
            if (!additions[i]) continue;
            uint8_t value[128];
            const int size = bits.octets(bits.length(), value);
            bits.require(size > 0);
            if (!bits.ok()) break;
            if (i == 0) {
                bits.require(size == 1 && (value[0] & 31) == 0);
                p.via = value[0] >> 5;
            } else {
                ++p.unknown_extensions;
            }
        }
    }
    bits.finishEncoding();
    if (!bits.ok()) return false;

    p.time_of_day = transmitted_time >= 0 ? transmitted_time : -1;
    p.has_position = latitude != 0 || longitude != 0;
    if (p.has_position) {
        p.latitude_deg = latitude / 100000.0;
        p.longitude_deg = longitude / 100000.0;
    }
    p.has_altitude = altitude != -1000;
    if (p.has_altitude) p.altitude_m = altitude;
    p.upload_allowed = (p.via == -1 || p.via == 0) && p.unknown_extensions == 0;
    *out = p;
    return true;
}

// ------------------------------------------------- UKHAS / openSTRATOkit --

// Bounds the assembler buffer and any re-verification of a stored copy.
constexpr size_t kUkhasMaxLength = 256;
// openSTRATOkit's on-air contract.
constexpr int kOpenStratoKitBaud = 300;
constexpr double kOpenStratoKitShiftHz = 610.0;
constexpr int kOpenStratoKitDataBits = 7;

inline int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// UkhasSentence.verifiedBody: two or more '$', a body without '$' or '*',
// then '*' and four hexadecimal digits of CRC-16/CCITT-FALSE over the body.
// Trailing CR / LF are ignored. On success [*body, *body + *body_len) is the
// body inside `text` and *sentence_len the length without the line ending.
inline bool ukhasVerifiedBody(const char* text, size_t len, size_t* body, size_t* body_len,
                              size_t* sentence_len) {
    if (text == nullptr) return false;
    while (len > 0 && (text[len - 1] == '\r' || text[len - 1] == '\n')) --len;
    if (len > kUkhasMaxLength) return false;
    size_t start = 0;
    while (start < len && text[start] == '$') ++start;
    if (start < 2) return false;
    if (len < 5) return false;
    const size_t star = len - 5;
    if (star <= start || text[star] != '*') return false;
    unsigned expected = 0;
    for (size_t i = star + 1; i < len; ++i) {
        const int d = hexDigit(text[i]);
        if (d < 0) return false;
        expected = (expected << 4) | static_cast<unsigned>(d);
    }
    for (size_t i = start; i < star; ++i) {
        const unsigned char c = static_cast<unsigned char>(text[i]);
        if (c == '$' || c == '*' || c < 0x20 || c > 0x7E) return false;
    }
    if (crc16(reinterpret_cast<const uint8_t*>(text) + start, star - start) != expected) {
        return false;
    }
    *body = start;
    *body_len = star - start;
    *sentence_len = len;
    return true;
}

// One checksum-valid openSTRATOkit tracker sentence. Unavailable or
// out-of-range auxiliary values are absent.
struct OpenStratoKit {
    char    callsign[kCallsignMax + 1] = {0};
    int64_t packet_number = 0;
    int     hour = 0, minute = 0, second = 0;
    double  latitude_deg = 0.0, longitude_deg = 0.0, altitude_m = 0.0;
    bool    has_battery = false;
    double  battery_v = 0.0;
    bool    has_temperature = false;      // external (AHT10)
    double  temperature_c = 0.0;
    bool    has_humidity = false;
    double  humidity_pct = 0.0;
    int     satellites = -1;              // -1 = absent (more than 99)
    bool    has_custom_fields = false;
    size_t  sentence_len = 0;             // without CR / LF

    int timeOfDaySeconds() const { return (hour * 60 + minute) * 60 + second; }
};

namespace detail {

inline bool asciiDigit(char c) { return c >= '0' && c <= '9'; }

// An optional '-', digits, then exactly `places` decimals (no point when 0).
inline bool fixedDecimal(const char* t, size_t n, int places, double* out) {
    if (n == 0 || n > 16) return false;
    size_t i = t[0] == '-' ? 1 : 0;
    const size_t integer_start = i;
    while (i < n && asciiDigit(t[i])) ++i;
    if (i == integer_start) return false;
    if (places == 0) {
        if (i != n) return false;
    } else {
        if (i >= n || t[i] != '.') return false;
        const size_t fraction_start = ++i;
        while (i < n && asciiDigit(t[i])) ++i;
        if (i != n || i - fraction_start != static_cast<size_t>(places)) return false;
    }
    char buf[20];
    memcpy(buf, t, n);
    buf[n] = '\0';
    *out = strtod(buf, nullptr);   // at most 16 characters: always finite
    return true;
}

// A fixed-decimals value, or Arduino's printed non-finite tokens as an
// explicit "unavailable". Returns false for anything else.
inline bool auxiliary(const char* t, size_t n, int places, bool* has, double* value) {
    auto is = [&](const char* token) { return n == strlen(token) && memcmp(t, token, n) == 0; };
    if (is("nan") || is("inf") || is("-inf") || is("ovf")) {
        *has = false;
        return true;
    }
    if (!fixedDecimal(t, n, places, value)) return false;
    *has = true;
    return true;
}

inline bool twoDigits(const char* t, int* out) {
    if (!asciiDigit(t[0]) || !asciiDigit(t[1])) return false;
    *out = (t[0] - '0') * 10 + (t[1] - '0');
    return true;
}

} // namespace detail

// OpenStratoKitSentence.parse:
// $$CALL,packet,HH:MM:SS,lat,lon,alt,batt,temp,humidity,sats[,custom...]*CRC
// with 6, 6, 0, 2, 1 and 0 decimals in the numeric fields.
inline bool openStratoKitParse(const char* text, size_t len, OpenStratoKit* out) {
    size_t body = 0, body_len = 0, sentence_len = 0;
    if (out == nullptr || !ukhasVerifiedBody(text, len, &body, &body_len, &sentence_len)) {
        return false;
    }
    // split(','): the first ten fields, and whether anything follows them.
    const char* field[10];
    size_t field_len[10];
    int fields = 0;
    size_t at = body;
    const size_t end = body + body_len;
    bool more = false;
    for (;;) {
        size_t stop = at;
        while (stop < end && text[stop] != ',') ++stop;
        if (fields < 10) {
            field[fields] = text + at;
            field_len[fields] = stop - at;
            ++fields;
        } else {
            more = true;
            break;
        }
        if (stop == end) break;
        at = stop + 1;
    }
    if (fields < 10) return false;

    OpenStratoKit r;
    if (!validCallsign(field[0], field_len[0])) return false;
    memcpy(r.callsign, field[0], field_len[0]);
    r.callsign[field_len[0]] = '\0';

    if (field_len[1] < 1 || field_len[1] > 10) return false;
    for (size_t i = 0; i < field_len[1]; ++i) {
        if (!detail::asciiDigit(field[1][i])) return false;
        r.packet_number = r.packet_number * 10 + (field[1][i] - '0');
    }

    const char* time = field[2];
    if (field_len[2] != 8 || time[2] != ':' || time[5] != ':') return false;
    if (!detail::twoDigits(time, &r.hour) || r.hour > 23) return false;
    if (!detail::twoDigits(time + 3, &r.minute) || r.minute > 59) return false;
    if (!detail::twoDigits(time + 6, &r.second) || r.second > 59) return false;

    if (!detail::fixedDecimal(field[3], field_len[3], 6, &r.latitude_deg) ||
        !(r.latitude_deg >= -90.0 && r.latitude_deg <= 90.0)) return false;
    if (!detail::fixedDecimal(field[4], field_len[4], 6, &r.longitude_deg) ||
        !(r.longitude_deg >= -180.0 && r.longitude_deg <= 180.0)) return false;
    if (!detail::fixedDecimal(field[5], field_len[5], 0, &r.altitude_m)) return false;

    bool has_battery = false, has_temperature = false, has_humidity = false;
    double battery = 0.0, temperature = 0.0, humidity = 0.0;
    if (!detail::auxiliary(field[6], field_len[6], 2, &has_battery, &battery)) return false;
    if (!detail::auxiliary(field[7], field_len[7], 1, &has_temperature, &temperature)) return false;
    if (!detail::auxiliary(field[8], field_len[8], 0, &has_humidity, &humidity)) return false;

    if (field_len[9] < 1 || field_len[9] > 3) return false;
    int sats = 0;
    for (size_t i = 0; i < field_len[9]; ++i) {
        if (!detail::asciiDigit(field[9][i])) return false;
        sats = sats * 10 + (field[9][i] - '0');
    }

    // The firmware zeroes both readings before polling the sensor, so an
    // exact 0 / 0 pair is what an absent or failed AHT10 transmits.
    const bool sensor_absent = has_temperature && has_humidity && temperature == 0.0 &&
                               humidity == 0.0;
    if (has_battery && battery >= 0.0 && battery <= 30.0) {
        r.has_battery = true;
        r.battery_v = battery;
    }
    if (has_temperature && !sensor_absent && temperature >= -100.0 && temperature <= 100.0) {
        r.has_temperature = true;
        r.temperature_c = temperature;
    }
    if (has_humidity && !sensor_absent && humidity >= 0.0 && humidity <= 100.0) {
        r.has_humidity = true;
        r.humidity_pct = humidity;
    }
    r.satellites = sats <= 99 ? sats : -1;
    r.has_custom_fields = more;
    r.sentence_len = sentence_len;
    *out = r;
    return true;
}

} // namespace sonde_amateur

#endif // SONDE_AMATEUR_PACKETS_H
