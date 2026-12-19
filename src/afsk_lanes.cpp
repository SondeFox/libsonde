// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: see afsk_lanes.h.

#include "afsk_lanes.h"

#include "civil_time.h"

#include <chrono>
#include <cmath>
#include <cstdio>

namespace sonde {

namespace {

void hexEncode(const uint8_t* bytes, size_t len, std::string& out) {
    static const char kHex[] = "0123456789ABCDEF";
    out.clear();
    out.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[bytes[i] >> 4]);
        out.push_back(kHex[bytes[i] & 0x0F]);
    }
}

// Absent stays absent: NaN in, NaN out.
inline float toFloat(double v) { return static_cast<float>(v); }

int daysInMonth(int y, int m) {
    static const int kDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    return (m == 2 && leap) ? 29 : kDays[m - 1];
}

} // namespace

AfskLanes::AfskLanes() = default;

int64_t AfskLanes::nowMs() const {
    if (clock_) return clock_();
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

void AfskLanes::setListenFrequency(double hz) {
    if (std::llround(hz) == std::llround(listen_hz_)) return;
    listen_hz_ = hz;
    imet_.tracker.reset();   // the identity belongs to one frequency
    imet_.have_pending_gps = false;
}

void AfskLanes::reset() {
    iq_active_ = false;
    imet_.demod.reset();
    imet_.uart.reset();
    imet_.frames.reset();
    imet_.tracker.reset();
    imet_.have_ptu = false;
    imet_.have_pending_gps = false;
    c50_.demod.reset();
    c50_.uart.reset();
    c50_.uart_inverted.reset();
    c50_.frames.reset();
    c50_.frames_inverted.reset();
}

void AfskLanes::pushChannelIq(const std::complex<float>* iq, size_t count,
                              double rate) {
    if (iq == nullptr || count == 0 || !afsk::Demod::usableRate(rate)) return;
    iq_active_ = true;
    imet_.demod.pushIq(iq, count, rate, imet_);
    c50_.demod.pushIq(iq, count, rate, c50_);
}

void AfskLanes::pushAudio(const float* audio, size_t count, double rate) {
    if (iq_active_) return;   // the IQ front end owns this stream
    if (audio == nullptr || !afsk::Demod::usableRate(rate)) return;
    // One float-to-integer conversion per block, shared by both lanes.
    int32_t q[256];
    while (count > 0) {
        const size_t n = count < 256 ? count : 256;
        afsk::Demod::quantize(audio, n, q);
        imet_.demod.pushAudioQ(q, n, rate, imet_);
        c50_.demod.pushAudioQ(q, n, rate, c50_);
        audio += n;
        count -= n;
    }
}

AfskLanes::Counters AfskLanes::counters() const {
    Counters c;
    c.imet_packets_ok = imet_.frames.packetsOk();
    c.imet_crc_failures = imet_.frames.crcFailures();
    c.c50_packets_ok = c50_.frames.packetsOk();
    c.c50_packets_ok_inverted = c50_.frames_inverted.packetsOk();
    c.c50_checksum_failures = c50_.frames.checksumFailures() +
                              c50_.frames_inverted.checksumFailures();
    return c;
}

// --- iMet -------------------------------------------------------------------

void AfskLanes::ImetLane::onBit(bool mark) {
    // The bit clock runs whenever samples flow, so a bit count is a time
    // limit: a GPS packet whose PTU packet never arrives is still emitted.
    if (have_pending_gps && ++bits_since_gps > kPtuWaitBits) emitPendingGps(false);
    const int b = uart.pushBit(mark);
    if (b >= 0) frames.pushByte(b, *this);
}

void AfskLanes::ImetLane::ensureTracker() {
    if (!tracker && owner.listen_hz_ > 0.0) {
        tracker = std::make_unique<imet::IdentityTracker>(
            static_cast<double>(std::llround(owner.listen_hz_)) / 1e6);
    }
}

// The sonde sends each GPS packet before the PTU packet of the same second:
// the tracking network pairs a GPS fix with the PTU packet that follows it
// (measured against SondeHub: at the same GPS second its frame counter is one
// more than that of the PTU packet before the GPS packet, and its PTU values
// are those of the following packet). So a GPS packet is held until the next
// PTU packet and emitted with it.
void AfskLanes::ImetLane::onImetPtu(const imet::Ptu& ptu) {
    last_ptu = ptu;
    have_ptu = true;
    ensureTracker();
    if (tracker) tracker->onPtu(ptu.packet_number);
    if (have_pending_gps) emitPendingGps(true);
}

void AfskLanes::ImetLane::onImetGps(const imet::Gps& gps, const uint8_t* packet,
                                    size_t len) {
    // A second GPS packet before any PTU packet: the PTU packet of the held
    // one was lost.
    if (have_pending_gps) emitPendingGps(false);
    pending_gps = gps;
    pending_raw_hex.clear();
    hexEncode(packet, len, pending_raw_hex);
    pending_now_ms = owner.nowMs();
    bits_since_gps = 0;
    have_pending_gps = true;
}

// One CRC-valid GPS packet plus the latest PTU packet (buildImetTelemetry).
// The wall clock is read once, when the GPS packet arrived, and used for both
// the date completion and the identity, so a packet cannot be internally
// inconsistent at a day boundary. `paired`: the PTU packet that followed the
// GPS packet has just arrived and its counter votes on the identity. An
// unpaired GPS packet carries the latest PTU packet as before, and the
// latched identity without a vote.
void AfskLanes::ImetLane::emitPendingGps(bool paired) {
    have_pending_gps = false;
    const imet::Gps& gps = pending_gps;
    const int64_t now = pending_now_ms;
    const bool clock_ok = now >= kMinSaneClockMs;
    ensureTracker();
    imet::IdentityResult id;
    if (clock_ok && tracker) {
        id = paired ? tracker->onGps(gps.num_sats, gps.hour, gps.minute, gps.second, now)
                    : tracker->current();
    }

    Telemetry t;
    switch (id.model) {
        case imet::Model::IMet1:        t.type = Type::iMet1; break;
        case imet::Model::IMet4:        t.type = Type::iMet4; break;
        case imet::Model::Undetermined: t.type = Type::iMet; break;
    }
    // Pending identity: the serial stays empty (the target store keys such
    // telemetry by type + frequency until the confirmed serial adopts it).
    t.serial = id.serial;
    t.serial_confirmed = id.confirmed();
    // The sonde's own clock, or nothing: receive time never stands in for a
    // measurement time.
    int64_t epoch = 0;
    if (clock_ok && gps.num_sats >= imet::IdentityTracker::kMinSats &&
        imet::frameEpochSeconds(gps.hour, gps.minute, gps.second, now, epoch)) {
        t.timestamp_utc_ms = epoch * 1000;
    }
    t.latitude_deg = gps.latitude_deg;
    t.longitude_deg = gps.longitude_deg;
    t.altitude_meters = gps.altitude_meters;
    // Basic GPS packets carry no velocity: NaN, never a fabricated zero.
    t.speed_mps = gps.speed_mps;
    t.heading_deg = gps.heading_deg;
    t.climb_rate_mps = gps.climb_mps;
    if (have_ptu) {
        t.temperature_c = toFloat(last_ptu.temperature_c);
        t.humidity_pct = toFloat(last_ptu.humidity_pct);
        t.pressure_hpa = toFloat(last_ptu.pressure_hpa);
        t.battery_v = toFloat(last_ptu.battery_v);
        t.frame_counter = static_cast<uint32_t>(last_ptu.packet_number);
    }
    t.sats = gps.num_sats;
    t.crc_ok = true;
    t.position_epoch_complete = true;   // position and time share one packet
    t.raw_frame_hex = pending_raw_hex;
    owner.emit(t);
}

// --- SRS-C50 ----------------------------------------------------------------

// Two framing lanes, one per bit polarity: a single-polarity decoder returns
// exactly zero packets when the mark / space assignment is reversed. Each
// lane keeps its own snapshot, so the garbage on the wrong one never pollutes
// the right one.
void AfskLanes::C50Lane::onBit(bool mark) {
    int b = uart.pushBit(mark);
    if (b >= 0) frames.pushByte(b, *this);
    b = uart_inverted.pushBit(!mark);
    if (b >= 0) frames_inverted.pushByte(b, *this);
}

void AfskLanes::C50Lane::onC50Fix(const c50::Fix& fix) {
    Telemetry t;
    t.type = Type::C50;
    if (fix.has_serial) {
        // Tracking-network style id: "SC50" + the serial as four hex digits.
        char serial[16];
        std::snprintf(serial, sizeof(serial), "SC50%04X",
                      static_cast<unsigned>(fix.serial_decimal) & 0xFFFFu);
        t.serial = serial;
        t.serial_confirmed = true;      // read from a checksum-valid packet
    }
    // Date and time arrive in separate packets; both must have been heard
    // (and form a real calendar date) before a fix carries the sonde's clock.
    if (fix.has_date && fix.has_time &&
        fix.day <= daysInMonth(fix.year, fix.month)) {
        const int64_t days = daysFromCivil(fix.year, fix.month, fix.day);
        t.timestamp_utc_ms =
            (days * 86400 + fix.hour * 3600 + fix.minute * 60 + fix.second) * 1000;
    }
    t.latitude_deg = fix.latitude_deg;
    t.longitude_deg = fix.longitude_deg;
    t.altitude_meters = fix.altitude_meters;
    // The C50 transmits no velocity.
    t.speed_mps = std::nan("");
    t.heading_deg = std::nan("");
    t.climb_rate_mps = std::nan("");
    if (fix.has_air_temperature) t.temperature_c = toFloat(fix.air_temperature_c);
    if (fix.has_humidity) t.humidity_pct = toFloat(fix.humidity_pct);
    if (fix.has_gps_quality) {
        t.sats = fix.num_sats;
        t.addRawChannel("hdop", fix.hdop);
    }
    if (fix.has_type_code) {
        t.addRawChannel("c50_type_code", static_cast<double>(fix.type_code));
    }
    t.crc_ok = true;
    t.position_epoch_complete = true;   // as the Kotlin lane reports it
    owner.emit(t);
}

} // namespace sonde
