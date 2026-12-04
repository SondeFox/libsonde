// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: the lane wiring and the packet-to-telemetry mapping are ported
// from the SondeFox app's Kotlin sources (first-party, not part of this
// repository): HorusLane (toSondeTelemetry, nearestHorusUtcDay), RttyLane
// (toSondeTelemetry) and HorusPayloadIds.parse.
// See PROVENANCE.md.
//
// The two Amateur lanes of MultiDemod, each allocated only while enabled:
//
//   Horus Binary v1 / v2 / v3:  HorusReceiver -> one Telemetry per
//                               checksum-valid packet
//   openSTRATOkit RTTY:         RttyReceiver  -> one Telemetry per
//                               checksum-valid sentence in the kit's layout

#ifndef SONDE_AMATEUR_LANES_H
#define SONDE_AMATEUR_LANES_H

#include "amateur_demod.h"
#include "types.h"

#include <complex>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace sonde {

// Horus V1 / V2 payload-ID assignments (the packets carry a number; SondeHub
// wants the callsign). Thread-safe: a host may replace the table while
// chains decode.
class HorusPayloadIdTable {
public:
    // HorusPayloadIds.parse: one "id,callsign" per line, '#' comments and
    // blank lines ignored. Fails closed (returns -1 and keeps the previous
    // table) on a malformed, oversized, duplicate or ambiguous list, and on
    // an empty one. Returns the number of assignments otherwise. nullptr or
    // len == 0 clears the table (returns 0).
    int set(const char* text, size_t len);
    // The table, else the single built-in assignment (58 -> 9A4AM-4FSK).
    bool lookup(int id, std::string& callsign) const;
    size_t size() const;

private:
    mutable std::mutex mu_;
    std::vector<std::pair<int, std::string>> entries_;   // sorted by id
};

// Ordinary UTC time of day gets the nearest date around `received_ms`; false
// for an unknown time or a receiver clock before 2000-01-01.
bool nearestHorusUtcDay(int hour, int minute, int second, int64_t received_ms,
                        int64_t* utc_ms);

class AmateurLanes final : private amateur::HorusReceiver::Sink,
                           private amateur::RttyReceiver::Sink {
public:
    using TelemetryCb = std::function<void(const Telemetry&)>;
    using WallClock = std::function<int64_t()>;   // Unix milliseconds

    AmateurLanes(bool horus, bool rtty);

    bool horusEnabled() const { return horus_ != nullptr; }
    bool rttyEnabled() const { return rtty_ != nullptr; }

    void setTelemetryCallback(TelemetryCb cb) { on_telemetry_ = std::move(cb); }
    // Default: the system clock. The packets carry a time of day only.
    void setWallClock(WallClock nowMs) { clock_ = std::move(nowMs); }
    void setPayloadIds(std::shared_ptr<const HorusPayloadIdTable> table);
    // New signal: forget tone lock, framers and duplicate suppression.
    void reset();

    // Channel IQ of one chain, centred on its listen frequency.
    void pushChannelIq(const std::complex<float>* iq, size_t count, double rate);

    const amateur::HorusReceiver* horus() const { return horus_.get(); }
    const amateur::RttyReceiver* rtty() const { return rtty_.get(); }

private:
    void onHorusTelemetry(const horus::Packet& packet) override;
    void onRttySentence(const sonde_amateur::OpenStratoKit& fields, const char* sentence,
                        size_t len) override;
    int64_t nowMs() const;
    void emit(const Telemetry& t) { if (on_telemetry_) on_telemetry_(t); }

    TelemetryCb on_telemetry_;
    WallClock   clock_;
    std::shared_ptr<const HorusPayloadIdTable> ids_;
    std::unique_ptr<amateur::HorusReceiver> horus_;
    std::unique_ptr<amateur::RttyReceiver>  rtty_;
};

} // namespace sonde

#endif // SONDE_AMATEUR_LANES_H
