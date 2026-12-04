// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see amateur_lanes.h.

#include "amateur_lanes.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace sonde {

namespace {

const double kNaN = std::numeric_limits<double>::quiet_NaN();

void hexEncode(const uint8_t* bytes, size_t len, std::string& out) {
    static const char kHex[] = "0123456789ABCDEF";
    out.clear();
    out.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[bytes[i] >> 4]);
        out.push_back(kHex[bytes[i] & 0x0F]);
    }
}

std::string trim(const std::string& s) {
    // Kotlin String.trim() on the ASCII a registry line can hold.
    size_t a = 0, b = s.size();
    auto space = [](char c) {
        return c == ' ' || (c >= 0x09 && c <= 0x0D) || (c >= 0x1C && c <= 0x1F);
    };
    while (a < b && space(s[a])) ++a;
    while (b > a && space(s[b - 1])) --b;
    return s.substr(a, b - a);
}

} // namespace

// --- HorusPayloadIdTable ----------------------------------------------------

int HorusPayloadIdTable::set(const char* text, size_t len) {
    if (text == nullptr || len == 0) {
        std::lock_guard<std::mutex> lk(mu_);
        entries_.clear();
        return 0;
    }
    if (len > 262144) return -1;
    std::vector<std::pair<int, std::string>> parsed;
    size_t at = 0;
    while (at <= len) {
        // lineSequence(): LF, CR LF or CR end a line.
        size_t end = at;
        while (end < len && text[end] != '\n' && text[end] != '\r') ++end;
        const std::string value = trim(std::string(text + at, end - at));
        at = end + 1;
        if (end < len && text[end] == '\r' && at < len && text[at] == '\n') ++at;
        if (!value.empty() && value[0] != '#') {
            const size_t comma = value.find(',');
            if (comma == std::string::npos || value.find(',', comma + 1) != std::string::npos) {
                return -1;
            }
            const std::string id_text = trim(value.substr(0, comma));
            if (id_text.empty()) return -1;
            long long id = 0;
            for (char c : id_text) {
                if (c < '0' || c > '9') return -1;
                id = id * 10 + (c - '0');
                if (id > 2147483647LL) return -1;   // toIntOrNull
            }
            if (id > 65535) return -1;
            const std::string callsign = trim(value.substr(comma + 1));
            if (!sonde_amateur::validCallsign(callsign.data(), callsign.size())) return -1;
            for (const auto& e : parsed) {
                if (e.first == id) return -1;
            }
            if (parsed.size() >= 4096) return -1;
            parsed.emplace_back(static_cast<int>(id), callsign);
        }
        if (end >= len) break;
    }
    if (parsed.empty()) return -1;
    std::sort(parsed.begin(), parsed.end());
    const int n = static_cast<int>(parsed.size());
    std::lock_guard<std::mutex> lk(mu_);
    entries_.swap(parsed);
    return n;
}

bool HorusPayloadIdTable::lookup(int id, std::string& callsign) const {
    {
        std::lock_guard<std::mutex> lk(mu_);
        auto it = std::lower_bound(entries_.begin(), entries_.end(), id,
                                   [](const std::pair<int, std::string>& e, int v) {
                                       return e.first < v;
                                   });
        if (it != entries_.end() && it->first == id) {
            callsign = it->second;
            return true;
        }
    }
    return horus::builtinPayloadId(id, callsign);
}

size_t HorusPayloadIdTable::size() const {
    std::lock_guard<std::mutex> lk(mu_);
    return entries_.size();
}

// --- time -------------------------------------------------------------------

bool nearestHorusUtcDay(int hour, int minute, int second, int64_t received_ms,
                        int64_t* utc_ms) {
    if (hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59 ||
        received_ms < 946684800000LL) {
        return false;
    }
    const int64_t day = 86400000LL;
    const int64_t base = (received_ms / day) * day +   // received_ms > 0: floor
                         ((hour * 60LL + minute) * 60LL + second) * 1000LL;
    int64_t best = base - day;
    for (int64_t candidate : {base, base + day}) {
        // minBy keeps the first of equal distances.
        if (std::llabs(candidate - received_ms) < std::llabs(best - received_ms)) best = candidate;
    }
    *utc_ms = best;
    return true;
}

// --- AmateurLanes -----------------------------------------------------------

AmateurLanes::AmateurLanes(bool horus, bool rtty) {
    if (horus) {
        horus_ = std::make_unique<amateur::HorusReceiver>();
        horus_->setPayloadIdLookup([this](int id, std::string& callsign) {
            return ids_ ? ids_->lookup(id, callsign) : horus::builtinPayloadId(id, callsign);
        });
    }
    if (rtty) rtty_ = std::make_unique<amateur::RttyReceiver>();
}

void AmateurLanes::setPayloadIds(std::shared_ptr<const HorusPayloadIdTable> table) {
    ids_ = std::move(table);
}

int64_t AmateurLanes::nowMs() const {
    if (clock_) return clock_();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

void AmateurLanes::reset() {
    if (horus_) horus_->reset();
    if (rtty_) rtty_->reset();
}

void AmateurLanes::pushChannelIq(const std::complex<float>* iq, size_t count, double rate) {
    if (iq == nullptr || count == 0 || !(rate > 0.0)) return;
    // Stage cost counters (numeric_profile.h), one per receiver so that a
    // target can report them apart: 5 Horus, 6 RTTY.
#if SONDE_EMBEDDED
    SONDE_PROF_BEGIN
#endif
    if (horus_) horus_->push(iq, count, rate, *this);
#if SONDE_EMBEDDED
    SONDE_PROF(5); // Horus Binary lane
#endif
    if (rtty_) rtty_->push(iq, count, rate, *this);
#if SONDE_EMBEDDED
    SONDE_PROF(6); // openSTRATOkit RTTY lane
#endif
}

// HorusTelemetry.toSondeTelemetry. Missing physical values stay NaN / -1; the
// time of day is dated from the receiver clock, never replaced by it.
void AmateurLanes::onHorusTelemetry(const horus::Packet& p) {
    Telemetry t;
    const char* version = "V1";
    switch (p.version) {
        case horus::Version::V1: t.type = Type::HorusV1; version = "V1"; break;
        case horus::Version::V2: t.type = Type::HorusV2; version = "V2"; break;
        case horus::Version::V3: t.type = Type::HorusV3; version = "V3"; break;
    }
    t.subtype = version;
    if (p.has_callsign) {
        t.serial = p.callsign;
        t.payload_callsign = p.callsign;
    } else {
        // An unassigned V1 / V2 ID stays numeric and local.
        t.serial = std::string("HORUS") + version + "-" + std::to_string(p.payload_id);
    }
    t.payload_id = p.payload_id;
    t.baud_rate = amateur::HorusReceiver::kBaud;
    t.time_of_day_seconds = p.time_of_day;
    int64_t utc = 0;
    if (nearestHorusUtcDay(p.hour, p.minute, p.second, nowMs(), &utc)) t.timestamp_utc_ms = utc;
    t.latitude_deg = p.has_position ? p.latitude_deg : kNaN;
    t.longitude_deg = p.has_position ? p.longitude_deg : kNaN;
    t.altitude_meters = p.has_altitude ? p.altitude_m : kNaN;
    t.speed_mps = p.has_speed ? p.speed_mps : kNaN;
    t.heading_deg = kNaN;
    t.climb_rate_mps = p.has_climb ? p.climb_mps : kNaN;
    if (p.has_temperature) t.temperature_c = static_cast<float>(p.temperature_c);
    if (p.has_humidity) t.humidity_pct = static_cast<float>(p.humidity_pct);
    if (p.has_pressure) t.pressure_hpa = static_cast<float>(p.pressure_hpa);
    if (p.has_battery) t.battery_v = static_cast<float>(p.battery_v);
    t.sats = p.satellites;
    t.frame_counter = static_cast<uint32_t>(p.frame_counter);
    t.crc_ok = true;
    t.serial_confirmed = true;
    t.position_epoch_complete = p.has_position && p.has_altitude;
    hexEncode(p.raw, p.raw_len, t.raw_frame_hex);
    t.addRawChannel("horus_corrected_bits", static_cast<double>(p.corrected_bits));
    if (p.via >= 0) t.addRawChannel("horus_via", static_cast<double>(p.via));
    emit(t);
}

// OpenStratoKitTelemetry.toSondeTelemetry. The checksum-protected sentence
// travels as raw_frame_hex (its ASCII bytes) so an uploader can re-verify
// identity and values from the original.
void AmateurLanes::onRttySentence(const sonde_amateur::OpenStratoKit& s, const char* sentence,
                                  size_t len) {
    Telemetry t;
    t.type = Type::OpenStratoKit;
    t.serial = s.callsign;
    t.payload_callsign = s.callsign;
    t.baud_rate = sonde_amateur::kOpenStratoKitBaud;
    t.time_of_day_seconds = s.timeOfDaySeconds();
    int64_t utc = 0;
    if (nearestHorusUtcDay(s.hour, s.minute, s.second, nowMs(), &utc)) t.timestamp_utc_ms = utc;
    t.latitude_deg = s.latitude_deg;
    t.longitude_deg = s.longitude_deg;
    t.altitude_meters = s.altitude_m;
    t.speed_mps = kNaN;
    t.heading_deg = kNaN;
    t.climb_rate_mps = kNaN;
    if (s.has_temperature) t.temperature_c = static_cast<float>(s.temperature_c);
    if (s.has_humidity) t.humidity_pct = static_cast<float>(s.humidity_pct);
    if (s.has_battery) t.battery_v = static_cast<float>(s.battery_v);
    t.sats = s.satellites;
    t.frame_counter = static_cast<uint32_t>(s.packet_number);
    t.crc_ok = true;
    t.serial_confirmed = true;
    t.position_epoch_complete = true;
    hexEncode(reinterpret_cast<const uint8_t*>(sentence), len, t.raw_frame_hex);
    emit(t);
}

} // namespace sonde
