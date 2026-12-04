// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see horus_decoder.h.

#include "horus_decoder.h"

#include "amateur_packets.h"

#include <cmath>
#include <cstring>

namespace sonde {
namespace horus {

// Constants measured, not guessed by length (PROVENANCE.md says how).
const L2Profile kProfiles[kProfileCount] = {
    {22, 43, 337, 8, 1},
    {32, 63, 389, 4, 1},
    {48, 92, 457, 12, 0},
    {64, 124, 613, 8, 1},
    {96, 184, 911, 12, 0},
    {128, 247, 1223, 4, 1},
};

const L2Profile* profileForRawBytes(size_t size) {
    for (const L2Profile& p : kProfiles) {
        if (static_cast<size_t>(p.raw_bytes) == size) return &p;
    }
    return nullptr;
}

namespace {

constexpr int kGenerator = 0xc75;

int remainder23(int word) {
    int value = word;
    for (int i = 22; i >= 11; --i) {
        if (value & (1 << i)) value ^= kGenerator << (i - 11);
    }
    return value;
}

struct Tables {
    uint8_t whitening[kMaxWireBytes * 8];
    // Every weight-0..3 error pattern generates the perfect code's 2048
    // syndromes; no external table is imported.
    int32_t corrections[2048];

    Tables() {
        for (int i = 0; i < 15; ++i) whitening[i] = (0x6fc0 >> i) & 1;
        for (int i = 15; i < kMaxWireBytes * 8; ++i) {
            whitening[i] = whitening[i - 15] ^ whitening[i - 14];
        }
        std::memset(corrections, 0, sizeof(corrections));
        auto add = [this](int error) { corrections[remainder23(error)] = error; };
        add(0);
        for (int a = 0; a < 23; ++a) {
            add(1 << a);
            for (int b = a + 1; b < 23; ++b) {
                add((1 << a) | (1 << b));
                for (int c = b + 1; c < 23; ++c) add((1 << a) | (1 << b) | (1 << c));
            }
        }
    }
};

// Built on the heap at the first use and kept for good: about 10 kB that a
// receiver with the Horus lane off never allocates, and that an embedded host
// does not carry in its internal RAM (a static object lands in .bss there:
// measured on the ESP32-S3 build, where internal RAM is what runs out first).
const Tables& tables() {
    static const Tables* const t = new Tables();
    return *t;
}

int readBits(const uint8_t* bytes, int start, int count) {
    int value = 0;
    for (int i = start; i < start + count; ++i) {
        value = (value << 1) | ((bytes[i >> 3] >> (7 - (i & 7))) & 1);
    }
    return value;
}

void writeBits(uint8_t* bytes, int start, int count, int value) {
    for (int n = 0; n < count; ++n) {
        const int i = start + n;
        const int mask = 1 << (7 - (i & 7));
        const int bit = ((value >> (count - n - 1)) & 1) << (7 - (i & 7));
        bytes[i >> 3] = static_cast<uint8_t>((bytes[i >> 3] & ~mask) | bit);
    }
}

int popcount(unsigned v) {
    int n = 0;
    for (; v != 0; v &= v - 1) ++n;
    return n;
}

unsigned u8(const uint8_t* b, int i) { return b[i]; }
unsigned u16(const uint8_t* b, int i) { return b[i] | (static_cast<unsigned>(b[i + 1]) << 8); }
float f32(const uint8_t* b, int i) {
    const uint32_t bits = b[i] | (static_cast<uint32_t>(b[i + 1]) << 8) |
                          (static_cast<uint32_t>(b[i + 2]) << 16) |
                          (static_cast<uint32_t>(b[i + 3]) << 24);
    float f;
    std::memcpy(&f, &bits, sizeof f);
    return f;
}

// The registry (or the built-in table) names the ID, and the name is a
// callsign SondeHub could carry.
void resolveCallsign(int id, const PayloadIdLookup& lookup, Packet* p) {
    std::string name;
    const bool found = (lookup && lookup(id, name)) || builtinPayloadId(id, name);
    if (found && sonde_amateur::validCallsign(name.data(), name.size())) {
        p->has_callsign = true;
        p->callsign = name;
    }
}

bool coordinatesValid(double lat, double lon) {
    return std::isfinite(lat) && std::isfinite(lon) && lat >= -90.0 && lat <= 90.0 &&
           lon >= -180.0 && lon <= 180.0;
}

// Published 22-byte V1 fields.
bool decodeV1(const uint8_t* b, size_t len, int corrected, const PayloadIdLookup& lookup,
              Packet* out) {
    if (len != 22 || corrected < 0 || sonde_amateur::crc16(b, 20) != u16(b, 20)) return false;
    const int h = static_cast<int>(u8(b, 3)), m = static_cast<int>(u8(b, 4)),
              s = static_cast<int>(u8(b, 5));
    if (h > 23 || m > 59 || s > 59) return false;
    const double lat = static_cast<double>(f32(b, 6));
    const double lon = static_cast<double>(f32(b, 10));
    if (!coordinatesValid(lat, lon)) return false;
    Packet p;
    p.version = Version::V1;
    p.payload_id = static_cast<int>(u8(b, 0));
    resolveCallsign(p.payload_id, lookup, &p);
    p.frame_counter = static_cast<int>(u16(b, 1));
    p.hour = h; p.minute = m; p.second = s;
    p.time_of_day = (h * 60 + m) * 60 + s;
    p.has_position = true; p.latitude_deg = lat; p.longitude_deg = lon;
    p.has_altitude = true; p.altitude_m = static_cast<double>(u16(b, 14));
    p.has_speed = true; p.speed_mps = u8(b, 16) / 3.6;
    p.satellites = static_cast<int>(u8(b, 17));
    p.has_temperature = true; p.temperature_c = static_cast<double>(static_cast<int8_t>(b[18]));
    p.has_battery = true; p.battery_v = u8(b, 19) * (5.0 / 255.0);
    p.corrected_bits = corrected;
    std::memcpy(p.raw, b, len);
    p.raw_len = len;
    *out = p;
    return true;
}

// Published 32-byte V2 fields; the nine custom bytes stay opaque.
bool decodeV2(const uint8_t* b, size_t len, int corrected, const PayloadIdLookup& lookup,
              Packet* out) {
    if (len != 32 || corrected < 0 || sonde_amateur::crc16(b, 30) != u16(b, 30)) return false;
    const int h = static_cast<int>(u8(b, 4)), m = static_cast<int>(u8(b, 5)),
              s = static_cast<int>(u8(b, 6));
    if (h > 23 || m > 59 || s > 59) return false;
    const double lat = static_cast<double>(f32(b, 7));
    const double lon = static_cast<double>(f32(b, 11));
    if (!coordinatesValid(lat, lon)) return false;
    Packet p;
    p.version = Version::V2;
    p.payload_id = static_cast<int>(u16(b, 0));
    resolveCallsign(p.payload_id, lookup, &p);
    p.frame_counter = static_cast<int>(u16(b, 2));
    p.hour = h; p.minute = m; p.second = s;
    p.time_of_day = (h * 60 + m) * 60 + s;
    p.has_position = true; p.latitude_deg = lat; p.longitude_deg = lon;
    p.has_altitude = true; p.altitude_m = static_cast<double>(u16(b, 15));
    p.has_speed = true; p.speed_mps = u8(b, 17) / 3.6;
    p.satellites = static_cast<int>(u8(b, 18));
    p.has_temperature = true; p.temperature_c = static_cast<double>(static_cast<int8_t>(b[19]));
    p.has_battery = true; p.battery_v = u8(b, 20) * (5.0 / 255.0);
    p.corrected_bits = corrected;
    std::memcpy(p.raw, b, len);
    p.raw_len = len;
    *out = p;
    return true;
}

bool decodeV3(const uint8_t* b, size_t len, int corrected, Packet* out) {
    sonde_amateur::HorusV3 v;
    if (corrected < 0 || !sonde_amateur::horusV3Decode(b, len, &v)) return false;
    Packet p;
    p.version = Version::V3;
    p.has_callsign = true;
    p.callsign = v.callsign;
    p.frame_counter = v.frame_counter;
    p.time_of_day = v.time_of_day;
    if (v.time_of_day >= 0 && v.time_of_day <= 86399) {
        p.hour = v.time_of_day / 3600;
        p.minute = v.time_of_day / 60 % 60;
        p.second = v.time_of_day % 60;
    }
    p.has_position = v.has_position; p.latitude_deg = v.latitude_deg; p.longitude_deg = v.longitude_deg;
    p.has_altitude = v.has_altitude; p.altitude_m = v.altitude_m;
    p.has_speed = v.has_speed; p.speed_mps = v.speed_mps;
    p.satellites = v.satellites;
    // The V3 standard temperature is the external channel.
    p.has_temperature = v.has_external_c; p.temperature_c = v.external_c;
    p.has_battery = v.has_battery; p.battery_v = v.battery_v;
    p.has_climb = v.has_climb; p.climb_mps = v.climb_mps;
    p.has_pressure = v.has_pressure; p.pressure_hpa = v.pressure_hpa;
    p.has_humidity = v.has_humidity; p.humidity_pct = v.humidity_pct;
    p.via = v.via;
    p.upload_allowed = v.upload_allowed;
    p.corrected_bits = corrected;
    std::memcpy(p.raw, b, len);
    p.raw_len = len;
    *out = p;
    return true;
}

} // namespace

bool builtinPayloadId(int id, std::string& callsign) {
    // The sole built-in assignment (see PROVENANCE.md).
    if (id != 58) return false;
    callsign = "9A4AM-4FSK";
    return true;
}

bool l2Decode(const uint8_t* wire, size_t wire_len, const L2Profile& profile,
              uint8_t* raw, int* corrected_bits) {
    if (wire_len != static_cast<size_t>(profile.wire_bytes)) return false;
    const Tables& t = tables();
    uint8_t coded[kMaxWireBytes];
    std::memset(coded, 0, sizeof(coded));
    const int wire_bits = profile.wireBits();
    for (int i = 0; i < wire_bits; ++i) {
        const int j = static_cast<int>(
            (static_cast<int64_t>(i) * profile.interleave_multiplier) % wire_bits);
        const int bit = ((wire[j >> 3] >> (j & 7)) & 1) ^ t.whitening[j];
        if (bit) coded[i >> 3] = static_cast<uint8_t>(coded[i >> 3] | (1 << (i & 7)));
    }
    const int raw_bits = profile.rawBits();
    const int words = profile.words();
    // The qualified trailing padding has neither Golay nor CRC protection.
    if (readBits(coded, raw_bits + words * 11, profile.paddingBits()) != 0) return false;
    std::memcpy(raw, coded, static_cast<size_t>(profile.raw_bytes));
    int corrected = 0;
    for (int w = 0; w < words; ++w) {
        const bool last = w == words - 1;
        const int count = last ? profile.final_word_data_bits : 12;
        const int shift = last ? profile.final_word_shift : 0;
        const int data = readBits(raw, w * 12, count) << shift;
        const int word = (data << 11) | readBits(coded, raw_bits + w * 11, 11);
        const int error = t.corrections[remainder23(word)];
        corrected += popcount(static_cast<unsigned>(error));
        const int repaired = static_cast<int>(static_cast<unsigned>(word ^ error) >> 11);
        if (last && (repaired & profile.finalVirtualPaddingMask()) != 0) return false;
        writeBits(raw, w * 12, count, static_cast<int>(static_cast<unsigned>(repaired) >> shift));
    }
    if (corrected_bits) *corrected_bits = corrected;
    return true;
}

bool l2Encode(const uint8_t* raw, size_t raw_len, const L2Profile& profile, uint8_t* wire) {
    if (raw_len != static_cast<size_t>(profile.raw_bytes)) return false;
    const Tables& t = tables();
    uint8_t coded[kMaxWireBytes];
    std::memset(coded, 0, sizeof(coded));
    std::memcpy(coded, raw, raw_len);
    const int words = profile.words();
    for (int w = 0; w < words; ++w) {
        const bool last = w == words - 1;
        const int count = last ? profile.final_word_data_bits : 12;
        const int shift = last ? profile.final_word_shift : 0;
        const int data = readBits(raw, w * 12, count) << shift;
        writeBits(coded, profile.rawBits() + w * 11, 11, remainder23(data << 11));
    }
    std::memset(wire, 0, static_cast<size_t>(profile.wire_bytes));
    const int wire_bits = profile.wireBits();
    for (int i = 0; i < wire_bits; ++i) {
        const int j = static_cast<int>(
            (static_cast<int64_t>(i) * profile.interleave_multiplier) % wire_bits);
        const int bit = ((coded[i >> 3] >> (i & 7)) & 1) ^ t.whitening[j];
        if (bit) wire[j >> 3] = static_cast<uint8_t>(wire[j >> 3] | (1 << (j & 7)));
    }
    return true;
}

// Packet grammar and checksum establish the version, never raw length alone.
bool decodePacket(const uint8_t* bytes, size_t len, int corrected_bits,
                  const PayloadIdLookup& lookup, Packet* out) {
    if (bytes == nullptr || out == nullptr || corrected_bits < 0 ||
        profileForRawBytes(len) == nullptr) {
        return false;
    }
    if (len == 22) return decodeV1(bytes, len, corrected_bits, lookup, out);
    Packet v2, v3;
    const bool is_v2 = len == 32 && decodeV2(bytes, len, corrected_bits, lookup, &v2);
    const bool is_v3 = decodeV3(bytes, len, corrected_bits, &v3);
    if (is_v2 && is_v3) return false;
    if (is_v2) { *out = v2; return true; }
    if (is_v3) { *out = v3; return true; }
    return false;
}

void FrameCollector::reset() {
    sequence_ = 0;
    sync_ = 0;
    sync_bits_ = 0;
    n_candidates_ = 0;
}

void FrameCollector::push(int symbol, const PayloadIdLookup& lookup, PacketSink& sink) {
    if (symbol < 0 || symbol > 3) return;
    ring_[static_cast<size_t>(sequence_ % kRing)] = static_cast<uint8_t>(symbol);
    ++sequence_;
    int i = 0;
    while (i < n_candidates_) {
        Candidate& candidate = candidates_[i];
        const L2Profile& profile = kProfiles[candidate.profile_index];
        if (sequence_ - candidate.start == profile.wire_bytes * 4LL) {
            uint8_t wire[kMaxWireBytes];
            for (int byte = 0; byte < profile.wire_bytes; ++byte) {
                int value = 0;
                for (int dibit = 0; dibit < 4; ++dibit) {
                    const int64_t position = (candidate.start + byte * 4LL + dibit) % kRing;
                    value = (value << 2) | ring_[static_cast<size_t>(position)];
                }
                wire[byte] = static_cast<uint8_t>(value);
            }
            uint8_t raw[kMaxRawBytes];
            int corrected = 0;
            Packet packet;
            if (l2Decode(wire, static_cast<size_t>(profile.wire_bytes), profile, raw, &corrected) &&
                decodePacket(raw, static_cast<size_t>(profile.raw_bytes), corrected, lookup,
                             &packet)) {
                // A complete CRC and unique grammar establish this boundary.
                // Discard sync hypotheses that overlap the accepted frame.
                n_candidates_ = 0;
                sync_ = 0;
                sync_bits_ = 0;
                sink.onHorusPacket(packet);
                return;
            }
            sink.onHorusRejected();
            if (++candidate.profile_index == kProfileCount) {
                for (int k = i; k + 1 < n_candidates_; ++k) candidates_[k] = candidates_[k + 1];
                --n_candidates_;
                continue;
            }
        }
        ++i;
    }
    sync_ = ((sync_ << 2) | static_cast<unsigned>(symbol)) & 0xffffu;
    sync_bits_ = sync_bits_ + 2 > 16 ? 16 : sync_bits_ + 2;
    if (sync_bits_ == 16 && popcount(sync_ ^ 0x2424u) <= 1) {
        if (n_candidates_ < kMaxCandidates) {
            candidates_[n_candidates_].start = sequence_;
            candidates_[n_candidates_].profile_index = 0;
            ++n_candidates_;
        } else {
            sink.onHorusRejected();
        }
    }
}

} // namespace horus
} // namespace sonde
