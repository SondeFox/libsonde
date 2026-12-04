// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Vaisala RS41 frame decoder. Consumes raw off-air frame bytes (320-byte
// standard or 518-byte extended; header plain, body still whitened), removes
// the 64-byte XOR body whitening, runs the two interleaved RS(255,231)
// codewords, validates the FRAME-packet CRC-16/CCITT, and extracts telemetry:
//   frame counter  u16 LE @ 0x03B      serial   8 ASCII @ 0x03D
//   battery        1/10 V @ 0x045      GPS week u16 LE  @ 0x095
//   GPS iTOW  u32 LE ms @ 0x097
//   ECEF X/Y/Z  i32 LE cm @ 0x114/0x118/0x11C
//   ECEF Vx/Vy/Vz i16 LE cm/s @ 0x120
// ECEF position/velocity are converted to WGS84 geodetic and local
// speed/heading/climb. Each corrected frame also feeds the rotating 16-byte
// calconf subframe (index byte @ 0x052) into the CalibrationStore.

#include "rs41_decoder.h"
#include "numeric_profile.h"
#include "rs41_protocol.h"

// Public C ABI — included ONLY for sizeof(sonde_telemetry::raw_frame_hex),
// the narrowest point the hex-encoded frame must pass through downstream.
// The bound is read from the struct itself (and pinned by a static_assert at
// the fill site) so the decoder can never silently outgrow the ABI mirror.
#include <sonde.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#if SONDE_DECODER_TRUST_GATES
#include <atomic>
#include <cstdint>
#endif

namespace sonde {

namespace {

#if SONDE_DECODER_TRUST_GATES
// Frames the identity gate in parseCorrected() withheld while they named a
// serial a later frame can corroborate (process-wide, relaxed atomic; trust
// gates only, so the reference profile is untouched). Read through
// sonde_rs41_withheld_frames() below. A scan probe that starts a fresh
// context per probe has no trusted serial yet, so on a faded
// sonde its first FRAME-CRC-only frame is withheld until the next one names
// the same serial; the probe reads this count to wait for that frame.
std::atomic<uint32_t> g_rs41_withheld{0};
#endif

inline uint16_t readU16le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

inline uint32_t readU32le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t readI32le(const uint8_t* p) {
    return static_cast<int32_t>(readU32le(p));
}

inline int16_t readI16le(const uint8_t* p) {
    return static_cast<int16_t>(readU16le(p));
}

} // namespace

bool RS41Decoder::checkPacketCrc(const uint8_t* frame, size_t flen, size_t pos,
                                 uint16_t expected_pck) const {
    // Packet layout: [type][LEN] payload[LEN] [crc-lo][crc-hi]. The 16-bit id
    // constants encode type<<8 | LEN (each packet has a fixed length, so the
    // LEN byte is part of the id). CRC-16/CCITT (poly 0x1021, init 0xFFFF)
    // over the LEN payload bytes, stored little-endian after the payload.
    if (pos + 2 > flen) return false;
    if (frame[pos]     != static_cast<uint8_t>(expected_pck >> 8) ||
        frame[pos + 1] != static_cast<uint8_t>(expected_pck & 0xFF)) {
        return false;
    }
    const size_t plen = frame[pos + 1];
    if (pos + 2 + plen + 2 > flen) return false;
    const uint16_t computed = rs41::crc16(frame + pos + 2, static_cast<int>(plen));
    const uint16_t stored   = readU16le(frame + pos + 2 + plen);
    return computed == stored;
}

bool RS41Decoder::checkPacketTypeCrc(const uint8_t* frame, size_t flen,
                                     size_t pos, uint8_t expected_type) const {
    // Extended AUX packets have a variable LEN byte, so only their type is
    // fixed. The packet still carries the same payload CRC layout.
    if (pos + 2 > flen || frame[pos] != expected_type) return false;
    const size_t plen = frame[pos + 1];
    if (pos + 2 + plen + 2 > flen) return false;
    const uint16_t computed = rs41::crc16(frame + pos + 2,
                                          static_cast<int>(plen));
    const uint16_t stored = readU16le(frame + pos + 2 + plen);
    return computed == stored;
}

RS41FrameQuality RS41Decoder::inspectCorrectedFrame(
        const uint8_t* frame, size_t len, bool rsCorrectable) const {
    RS41FrameQuality quality;
    if (frame == nullptr || len < static_cast<size_t>(rs41::kNDataLen)) {
        return quality;
    }

    quality.rs_correctable = rsCorrectable;
    quality.frame_crc_ok =
        checkPacketCrc(frame, len, rs41::kPosFrame, rs41::kPckFrame);
    quality.ptu_crc_ok =
        checkPacketCrc(frame, len, rs41::kPosPTU, rs41::kPckPTU);
    quality.gps1_crc_ok =
        checkPacketCrc(frame, len, rs41::kPosGPS1, rs41::kPckGPS1);
    quality.gps2_crc_ok =
        checkPacketCrc(frame, len, rs41::kPosGPS2, rs41::kPckGPS2);
    quality.gps3_crc_ok =
        checkPacketCrc(frame, len, rs41::kPosGPS3, rs41::kPckGPS3);
    quality.tail_crc_ok =
        len > static_cast<size_t>(rs41::kNDataLen)
            ? checkPacketTypeCrc(frame, len, rs41::kPosAux,
                                 static_cast<uint8_t>(rs41::kPckAux >> 8))
            : checkPacketCrc(frame, len, rs41::kPosAux,
                             rs41::kPckZeroStd);
    return quality;
}

RS41FrameQuality RS41Decoder::inspectFrame(const uint8_t* bytes,
                                            size_t len) const {
    RS41FrameQuality quality;
    if (bytes == nullptr || len < static_cast<size_t>(rs41::kNDataLen)) {
        return quality;
    }

    // Exactly the same whitening/error-correction path as decodeFrame(), but
    // entirely on stack storage. No calibration or serial-key state is read
    // or written while timing candidates are being compared.
    uint8_t frame[rs41::kFrameLenMax] = {};
    const size_t n = std::min(len, static_cast<size_t>(rs41::kFrameLenMax));
    std::memcpy(frame, bytes, n);
    rs41::applyWhitening(frame, static_cast<int>(n));
    const bool rs_ok = rs41::errorCorrect(frame, static_cast<int>(n)) >= 0;
    return inspectCorrectedFrame(frame, n, rs_ok);
}

bool RS41Decoder::decodeFrame(const uint8_t* bytes, size_t len, Telemetry& out) {
    if (bytes == nullptr || len < static_cast<size_t>(rs41::kNDataLen)) {
        return false;
    }

    // Work on a local copy: de-whitening and RS correction mutate the frame.
    uint8_t frame[rs41::kFrameLenMax] = {};
    const size_t n = std::min(len, static_cast<size_t>(rs41::kFrameLenMax));
    std::memcpy(frame, bytes, n);

    rs41::applyWhitening(frame, static_cast<int>(n));

    // Best-effort error correction; the per-packet CRC below is the final
    // arbiter of validity, so an uncorrectable codeword doesn't abort here.
    // The verdict is kept, though: an uncorrectable frame can be left
    // HALF-corrected (codeword 0's fixes are written back before codeword 1
    // reports failure), and a 16-bit packet CRC can collide into passing on
    // bytes RS never validated — so the verdict feeds calibration provenance
    // in parseCorrected, where it gates what may be CONFIRMED.
    const bool rs_ok = rs41::errorCorrect(frame, static_cast<int>(n)) >= 0;

    return parseCorrected(frame, n, out, rs_ok);
}

bool RS41Decoder::parseCorrected(const uint8_t* frame, size_t len, Telemetry& out,
                                 bool rsCorrectable) {
    if (frame == nullptr || len < static_cast<size_t>(rs41::kNDataLen)) {
        return false;
    }

    const RS41FrameQuality quality =
        inspectCorrectedFrame(frame, len, rsCorrectable);

    out = Telemetry{};
    out.type   = Type::RS41;
    out.crc_ok = quality.frame_crc_ok;

    // Frame counter: first two payload bytes of the FRAME packet.
    out.frame_counter = readU16le(frame + rs41::kPosFrameNb);

    // Serial: 8 ASCII characters, NUL-padded on shorter IDs. Read from a
    // CRC-16-protected packet, so it is confirmed whenever the CRC passed.
    out.serial.clear();
    for (int i = 0; i < 8; ++i) {
        const char c = static_cast<char>(frame[rs41::kPosSondeID + i]);
        if (c < 0x20 || c > 0x7E) break;
        out.serial.push_back(c);
    }
    out.serial_confirmed = out.crc_ok;

#if SONDE_DECODER_TRUST_GATES
    // Identity corroboration. A
    // FRAME CRC is one 16-bit check; on a frame RS declared uncorrectable the
    // demod got there by searching 65 timing hypotheses, so a collision is
    // ~65 / 65536 per marginal sync, not 2^-16. Reproduced in a sweep
    // (forced 96 kS/s demod, 6 dB): RS failed, GPS1/GPS3 failed, FRAME
    // CRC passed, serial "[12+4=67" (the true "S1234567" with 6 bit errors)
    // went out with serial_confirmed = 1 and re-keyed the calibration store.
    // The FRAME packet's identity is accepted when it stands on more than that
    // one CRC: RS-correctable, or GPS1 + GPS3 also valid (three independent
    // CRCs), or the serial was already seen on such a frame, or the previous
    // FRAME-only frame named the same serial (two collisions never agree).
    // Anything else is withheld: crc_ok = 0, so it neither reaches the
    // target table nor re-keys the calibration (below) and decodeFrame()
    // returns false. A genuine RS-failed frame of a known sonde is unaffected.
    if (out.crc_ok) {
        const bool strong = rsCorrectable || quality.positionEpochComplete();
        const bool corroborated =
            strong || (!out.serial.empty() &&
                       (out.serial == trusted_serial_ || out.serial == pending_serial_));
        if (corroborated) {
            if (!out.serial.empty()) trusted_serial_ = out.serial;
            pending_serial_.clear();
        } else {
            pending_serial_ = out.serial;
            out.crc_ok = false;
            out.serial_confirmed = false;
            if (!out.serial.empty()) g_rs41_withheld.fetch_add(1, std::memory_order_relaxed);
        }
    }
#endif

    out.battery_v = static_cast<float>(frame[rs41::kPosBattVolts]) / 10.0f;

    // GPS time and position live in their own packets (GPS1 = week/iTOW,
    // GPS3 = ECEF pos/vel), each carrying its own CRC — out.crc_ok above
    // covers only the FRAME packet and says nothing about them. Same defect
    // class as the PTU packet (validated below): reading these fields
    // unchecked emitted corrupt-but-crc_ok time/position whenever channel
    // errors landed in a GPS packet the RS correction couldn't repair. If a
    // GPS packet's CRC fails, its fields stay absent for this frame
    // (Telemetry defaults: timestamp 0 = unknown, position 0,0) rather than
    // poisoning the track with a confidently wrong fix.
    const bool gps1_ok = quality.gps1_crc_ok;
    if (gps1_ok) {
        // GPS time: week number + integer time-of-week in milliseconds.
        out.gps_week        = readU16le(frame + rs41::kPosGPSweek);
        const uint32_t itow = readU32le(frame + rs41::kPosGPSiTOW);
        out.gps_tow_seconds = static_cast<double>(itow) / 1000.0;
        out.timestamp_utc_ms =
            rs41::gpsToUnixMs(out.gps_week, out.gps_tow_seconds);
    }

    const bool gps3_ok = quality.gps3_crc_ok;
    if (gps3_ok) {
        // ECEF position (cm -> m) and geodetic conversion.
        const double X = readI32le(frame + rs41::kPosEcefX) / 100.0;
        const double Y = readI32le(frame + rs41::kPosEcefY) / 100.0;
        const double Z = readI32le(frame + rs41::kPosEcefZ) / 100.0;
        rs41::ecefToGeodetic(X, Y, Z, out.latitude_deg, out.longitude_deg,
                             out.altitude_meters);

        // ECEF velocity (cm/s -> m/s) rotated into local speed/heading/climb.
        const double Vx = readI16le(frame + rs41::kPosEcefV + 0) / 100.0;
        const double Vy = readI16le(frame + rs41::kPosEcefV + 2) / 100.0;
        const double Vz = readI16le(frame + rs41::kPosEcefV + 4) / 100.0;
        rs41::ecefVelToMotion(Vx, Vy, Vz, out.latitude_deg, out.longitude_deg,
                              out.speed_mps, out.heading_deg,
                              out.climb_rate_mps);

        // Satellites used in THIS fix. It rides inside the same CRC-checked
        // packet as the position it describes, so the gps3_ok that certified
        // the position certifies the count too. Written only inside this
        // branch: a frame whose GPS3 CRC failed keeps the "never decoded"
        // sentinel rather than inheriting a stale count from an earlier frame.
        out.sats = static_cast<int>(frame[rs41::kPosNumSats]);
    }

    // The calibration store is keyed by the SONDE, not by the dial: frequency
    // is only a proxy for identity, and a relaunch reusing the vacated
    // frequency arrives with NO retune, so the retune reset never fires. The
    // serial in the FRAME packet is CRC-protected, so the key is exact: a
    // CRC-valid frame naming a different serial discards the store outright.
    // Never blend — blended coefficients silently convert the new sonde's raw
    // PTU counts into wrong temperature/humidity, and every frame remains
    // individually valid, so no CRC downstream can catch it.
    if (out.crc_ok && !out.serial.empty() && out.serial != cal_serial_) {
        if (!cal_serial_.empty()) cal_ = rs41::CalibrationStore{};
        cal_serial_ = out.serial;
    }

    // Accumulate the rotating calconf subframe, tagged with THIS frame's
    // FRAME-packet CRC verdict: the calconf index byte and payload ride
    // inside that packet (0x052..0x062 of its 0x03B..0x062 payload), so
    // crc_ok certifies exactly the bytes being deposited. Ingesting even from
    // CRC-failed frames keeps the 51-subframe rotation accumulating fast,
    // which is what lets PTU come up promptly — but a CRC failure means RS
    // did NOT fully correct the frame, so those deposits are recorded as
    // unconfirmed and availability() refuses to build a PTU conversion on
    // them. "A transient bad subframe is overwritten next rotation" is no
    // defence: measured on a real RS41 at 1.6 dB median SNR it needed 51
    // more frames just as reception dropped for 359, and four temperatures
    // came out +16.3 K warm first — the
    // mitigation is unavailable exactly when the fault occurs. (A CRC-failed
    // frame cannot re-key the store above — its serial is untrusted — so at
    // worst it deposits transient unconfirmed subframes that the next
    // CRC-valid frame of a new unit discards along with the store.)
    //
    // Confirmation demands BOTH signals: the FRAME-packet CRC certifies the
    // deposited bytes directly, and RS correctability certifies the frame
    // around them. crc_ok alone is not enough — when RS reports a frame
    // uncorrectable it may have left it half-corrected (codeword 0 written
    // back, codeword 1 abandoned), and a 16-bit CRC on such a frame can
    // collide into passing at 2^-16 per damaged frame, odds a 359-frame
    // dropout window makes real.
    cal_.ingest(frame, len, rsCorrectable && out.crc_ok);

    // Self-reported model ("RS41-SG"/"RS41-SGP"/"RS41-SGM") once calconf
    // subframe 0x21 has rotated in on a CONFIRMED frame — sondeTypeString
    // itself refuses to vouch for an unconfirmed 0x21, because a
    // damaged-but-printable copy ("RS41-SG" with the 'P' shot off,
    // "RS41-SGQ") defeats any content check and would surface in a public
    // database. The "RS41" prefix gate stays as belt-and-braces beneath it.
    // Anything not starting "RS41" is treated as not-yet-known.
    char model[9];
    cal_.sondeTypeString(model);
    if (std::strncmp(model, "RS41", 4) == 0) out.subtype = model;

    // Burst-kill countdown, from the rotating calconf rather than this frame.
    // -1 until subframe 0x32 is confirmed; a confirmed inactive timer remains
    // the on-air u16 sentinel 65535 so downstream uploaders match other RS41
    // implementations. See CalibrationStore::burstTimerSeconds for the
    // standing caveat that only that inactive sentinel has been seen off-air.
    //
    // MUST stay BELOW the serial re-key above, beside the subtype read, for
    // the same reason the subtype read is here: read before it, the first
    // CRC-valid frame of a RELAUNCH reusing the vacated frequency would carry
    // the PREVIOUS sonde's still-confirmed 0x32 slot and publish its burst
    // countdown under the new sonde's serial — a cutdown a chaser would wait
    // for that is never coming. Reproduced with a compiled probe before this
    // was moved: sonde B's first frame reported sonde A's timer, the second
    // reported -1.
    out.burst_timer_seconds = cal_.burstTimerSeconds();

    // out.crc_ok is the POSITION packet's CRC (kPckFrame). It says nothing
    // about the PTU packet, which is a separate packet in the chain carrying
    // its own CRC -- so crc_ok=1 says nothing about the counts. Validate the
    // packet that
    // actually carries the measurement.
    const bool ptu_ok = quality.ptu_crc_ok;
    if (out.crc_ok && ptu_ok) {
        const auto avail = cal_.availability();
        // Raw measurement channels from the CRC-validated PTU packet: the
        // sensor / reference-low / reference-high oscillator-count triplets
        // the physical conversions below consume. Exposed per frame for
        // offline analysis; the counts exist on every PTU-valid frame,
        // before any calibration has accumulated.
        uint32_t meas[12];
        cal_.rawMeasurements(frame, meas);
        out.addRawChannel("therm", meas[0]);      // temperature sensor count
        out.addRawChannel("ref_offset", meas[1]); // temp reference-low count
        out.addRawChannel("ref_scale", meas[2]);  // temp reference-high count
        out.addRawChannel("humid", meas[3]);      // humidity sensor count
        // Pressure count only on a unit that DECLARES a barometer ('P' in its
        // own type block): on non-P units — every RS41-SG — the field is not a
        // measurement and emitting it would be fabrication.
        //
        // Gated on hasPressureSensor(), NOT on avail.pressure, and the
        // difference is the point: avail.pressure additionally demands the
        // coefficient subframes, which gate the CONVERSION. The raw count is
        // worth recording as soon as we know a sensor exists, because on an
        // RS41-SGP those counts are precisely what a capture needs to derive
        // the conversion in the first place. Waiting for coefficients we
        // cannot yet interpret would throw away the only useful evidence.
        if (cal_.hasPressureSensor()) out.addRawChannel("press", meas[9]);
        if (avail.temperature) {
            // Calibration constants actually used by convertTemperature: the
            // two reference-resistor values bracketing the sensor count.
            out.addRawChannel("cal_rf1", cal_.rf1());
            out.addRawChannel("cal_rf2", cal_.rf2());
            // convertTemperature returns NaN when the calibration converts to
            // something impossible — availability() only proves the subframes
            // ARRIVED, not that their contents agree. Leave the field absent
            // rather than publish a number we do not believe.
            float r_ohm = std::numeric_limits<float>::quiet_NaN();
            const float tc =
                cal_.convertTemperature(meas[0], meas[1], meas[2], &r_ohm);
            // The interpolated sensor resistance the conversion derived, when
            // it got far enough to derive one.
            if (std::isfinite(r_ohm)) out.addRawChannel("r_ohm", r_ohm);
            if (std::isfinite(tc)) {
                out.temperature_c = tc;
                // SG units need CRC-validated GPS altitude for ISA pressure
                // compensation. A future decoded SGP pressure can make RH
                // independent of GPS altitude, but Telemetry's default
                // altitude (0) must never be mistaken for sea level when the
                // GPS3 packet failed its CRC.
                const bool humidityHasPressureBasis =
                    gps3_ok || std::isfinite(out.pressure_hpa);
                if (avail.humidity && humidityHasPressureBasis) {
                    const float rh = cal_.convertHumidity(
                        meas, tc, out.altitude_meters, out.pressure_hpa);
                    if (std::isfinite(rh)) {
                        out.humidity_pct = rh;
                        // Dew point is DERIVED from (T, RH) via the published
                        // Magnus inversion — it is a measurement exactly when
                        // humidity is one, so it lives under the SAME gates
                        // (confirmed calibration, valid pressure basis, and a
                        // finite accepted RH). At exactly 0 %RH dewPointC
                        // returns NaN because dew point is undefined.
                        const float dewPoint = rs41::dewPointC(tc, rh);
                        if (std::isfinite(dewPoint)) {
                            out.dew_point_c = dewPoint;
                        }
                    }
                }
            }
        }
    }

    // One RS41 frame carries the whole fix, but its identity, GPS time, and
    // position packets have independent CRCs. A FRAME-only diagnostic is not
    // a complete position epoch: both GPS1 (time) and GPS3 (position) must be
    // certified under the same valid frame identity.
    out.position_epoch_complete = quality.positionEpochComplete();

    // Whole-frame record: the FULL de-whitened, RS-corrected frame, hex
    // encoded. Deliberately the entire frame, not a prefix — the development
    // capture treats this as the record that lets a flight be re-analyzed
    // offline, and the rotating calconf fragment (index byte at 0x052 + 16
    // payload bytes) is what makes the humidity calibration layout
    // independently recoverable and remains necessary for validating future
    // units. A 64-byte fill would end at byte 0x03F, BEFORE the calconf
    // bytes: a perfect multi-hour recording would hold none of the
    // transmitted coefficients needed to reproduce a PTU result.
    //
    // Bound: the C-ABI mirror (sonde_telemetry::raw_frame_hex, sonde.h) is
    // the narrowest downstream hop; it is sized so the largest RS41 frame
    // (518-byte extended/XDATA = 1036 hex chars, + NUL) fits whole — the
    // static_assert pins that at compile time, so a real frame is NEVER
    // truncated. parseCorrected() is a public entry point, though, so if a
    // caller ever hands it something longer than the ABI can mirror, we
    // truncate DELIBERATELY here, to the last whole byte that fits — rather
    // than let the strncpy at the ABI edge shear a hex pair mid-byte.
    static const char kHex[] = "0123456789ABCDEF";
    constexpr size_t kHexCap = sizeof(sonde_telemetry::raw_frame_hex) - 1; // NUL
    static_assert(static_cast<size_t>(rs41::kFrameLenMax) * 2 <= kHexCap,
                  "C-ABI raw_frame_hex must hold a full extended RS41 frame");
    const size_t hexBytes = std::min(len, kHexCap / 2);
    out.raw_frame_hex.clear();
    out.raw_frame_hex.reserve(hexBytes * 2);
    for (size_t i = 0; i < hexBytes; ++i) {
        out.raw_frame_hex.push_back(kHex[(frame[i] >> 4) & 0xF]);
        out.raw_frame_hex.push_back(kHex[frame[i] & 0xF]);
    }

    return out.crc_ok;
}

#if SONDE_DECODER_TRUST_GATES
// Count of RS41 frames withheld by the identity gate (see g_rs41_withheld).
// C linkage, DELIBERATELY NOT part of the versioned sonde.h ABI (like
// sonde_get_failed_frame_capture in multi_demod.cpp): it exists only where
// the trust gates are compiled in, and its one consumer (the Tab5 decode
// task) declares it locally as a weak symbol:
//
//     extern "C" uint32_t sonde_rs41_withheld_frames(void);
//
// Thread-safe; it never resets (callers compare two readings).
extern "C" uint32_t sonde_rs41_withheld_frames(void) {
    return g_rs41_withheld.load(std::memory_order_relaxed);
}
#endif

} // namespace sonde
