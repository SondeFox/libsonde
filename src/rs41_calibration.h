// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// RS41 calibration subframe accumulator. RS41 transmits one 16-byte
// calibration/conf subframe per frame (51 total, indices 0x00..0x32), rotating
// one per frame at offset 0x052. Physical PTU values can only be computed once
// enough CRC-confirmed subframes have accumulated (temperature needs
// 0x03..0x07; humidity needs 0x03..0x14 and 0x2A..0x2E; pressure conversion
// remains separately gated on the unit's 'P' type tag and its coefficients).
//
// This accumulator stores the subframes as they arrive and reports which PTU
// quantities are computable.

#ifndef SONDE_RS41_CALIBRATION_H
#define SONDE_RS41_CALIBRATION_H

#include <cstdint>
#include <array>
#include <cmath>
#include <limits>

namespace sonde::rs41 {

constexpr int kNumSubframes = 0x33;        // 0x00..0x32 inclusive => 51
constexpr int kSubframeBytes = 16;
constexpr int kPosCalData = 0x052;         // subframe index byte lives here
constexpr int kCalDataBytes = 51 * 16;     // total calibration blob

// Which PTU quantities are computable from the subframes seen so far.
struct PtuAvailability {
    bool temperature = false;
    bool humidity = false;
    bool pressure = false;
};

// --- Humidity calibration layout --------------------------------------------
//
// The RS41's humidity computation is CALIBRATION-BASED: the sonde transmits
// its own per-unit factory coefficients in the rotating calconf blob, and the
// physically correct pipeline is
//
//   1. humidity-sensor temperature from its OWN measurement channel
//      (raw triplet meas[6..8]) via its own polynomial,
//   2. capacitance normalisation of the humidity channel (meas[3..5]) from
//      the unit's calibration constants,
//   3. the per-unit RH calibration surface (a coefficient matrix the sonde
//      itself transmits) mapping normalised capacitance + sensor temperature
//      to RH at the sensor,
//   4. temperature and pressure compensation (using decoded pressure when
//      available, otherwise a layered ISA estimate from GPS altitude),
//   5. translation of RH from sensor temperature to ambient temperature via
//      a published saturation-vapour-pressure model (Hyland-Wexler 1983 /
//      WMO Magnus — see the free functions below).
//
// The complete coefficient layout is pinned from CRC-clean, full-rotation
// captures. The conversion uses only the transmitted per-unit IEEE-754
// coefficients and published atmospheric/vapour-pressure equations. This
// named constant documents the feature state for callers and tests.
constexpr bool kHumidityCalibrationResolved = true;

// --- Published-science humidity physics -------------------------------------
// Standard meteorology, implemented from the published formulae; independent
// of any radiosonde decoder. All pressures in hPa, temperatures in deg C.
// Per WMO radiosonde convention, RH is reported with respect to liquid water
// at all temperatures (including below 0 C), so both forms are "over water".

// Saturation vapour pressure over liquid water, Hyland & Wexler (1983)
// formulation (ASHRAE). Stated range 0..200 C; used below 0 C for
// supercooled water per the WMO reporting convention. NaN on non-finite input.
float saturationVaporPressureHPa(float tempC);

// Saturation vapour pressure over liquid water, WMO Magnus form
// (WMO Guide No. 8, Annex 4.B): stated range -45..60 C. NaN on non-finite
// input.
float saturationVaporPressureMagnusHPa(float tempC);

// Dew point (deg C) from ambient temperature and relative humidity, by
// inverting the Magnus form. For rhPct <= 100 the result is <= tempC by
// construction (monotonicity of the Magnus curve). NaN when rhPct <= 0 or
// any input is non-finite.
float dewPointC(float tempC, float rhPct);

// Translate an RH measured AT THE SENSOR's temperature to the RH at ambient
// temperature: vapour pressure is absolute, so e = rh_s/100 * es(T_sensor)
// and rh_ambient = 100 * e / es(T_ambient). The RS41 heats its humidity
// sensor, so T_sensor > T_ambient and the translation raises RH. Result is
// NOT clamped (values > 100 indicate supersaturation or bad inputs; the
// caller decides). NaN on non-finite input.
float rhSensorToAmbient(float rhAtSensorPct, float sensorTempC,
                        float ambientTempC);

class CalibrationStore {
public:
    // Ingest one de-whitened, RS-corrected frame. `frameCrcValid` is the
    // FRAME-packet CRC verdict for THIS frame: the calconf index byte (0x052)
    // and its 16 payload bytes ride inside that packet's CRC-protected
    // payload (0x03B..0x062), so the flag certifies exactly the bytes being
    // deposited. Returns the subframe index the frame carried (or -1 if the
    // frame is too short / the index is outside the rotation).
    //
    // Provenance rules (what availability() builds on):
    //  - ANY deposit marks the subframe SEEN — accumulation stays fast, and a
    //    CRC-failed frame usually still carries mostly-repaired bytes;
    //  - only a CRC-VALID deposit marks it CONFIRMED (a later valid
    //    re-delivery upgrades an unconfirmed slot);
    //  - a CRC-failed re-delivery never overwrites a CONFIRMED slot — bytes
    //    certified by a CRC are not degraded to an uncertified copy.
    int ingest(const uint8_t* frame, size_t frameLen, bool frameCrcValid);

    // True once all 51 subframes have been received (calconf complete).
    bool complete() const { return count_ >= kNumSubframes; }
    int count() const { return count_; }

    // Raw calibration byte at a flat offset into the 51*16 blob.
    uint8_t byteAt(int flat) const { return bytes_[flat]; }
    const uint8_t* bytes() const { return bytes_.data(); }
    bool hasSubframe(int idx) const { return seen_[idx]; }
    // True only when the slot's CURRENT bytes were deposited by a frame whose
    // FRAME-packet CRC passed. hasSubframe() answers "did it arrive";
    // this answers "can it be trusted" — the distinction availability() is
    // gated on (see the +16.3 K field incident described there).
    bool hasConfirmedSubframe(int idx) const { return confirmed_[idx]; }

    // Burst-kill countdown in seconds. A confirmed on-air 0xFFFF means the
    // timer is inactive and is returned verbatim as 65535, matching the
    // representation published by other RS41 implementations. -1 is reserved
    // for unavailable data (subframe 0x32 not yet CRC-confirmed), so callers
    // can distinguish "inactive" from "not known" without inventing a value.
    //
    // Flat offset 0x320 = subframe 0x32, bytes 0..1, u16 LE. Located by
    // ELIMINATION on a real RS41-SG (461 frames): subframe 0x32 is
    // the ONLY one of the 51 whose payload changed during the flight — the
    // other 50 were byte-identical every rotation — so a countdown can live
    // nowhere else. Within 0x32, only bytes 0..1 carried the constant 0xFFFF
    // that six independent SondeHub receivers reported for every one of those
    // frames; the bytes that DID vary cannot be it, precisely because
    // SondeHub's value never varied.
    //
    // HONESTY: that capture never saw the timer ARMED. It read 0xFFFF end to
    // end, because the timer only counts on descent and the capture covered
    // ascent only. The offset is therefore CONFIRMED for the inactive
    // sentinel and the countdown itself is UNVERIFIED — a capture spanning
    // descent is what would prove it counts down. Callers must treat a
    // non-sentinel value as unproven.
    int burstTimerSeconds() const {
        if (!confirmed_[0x32]) return -1;
        return int(bytes_[0x320]) | (int(bytes_[0x321]) << 8);
    }

    // True when the unit DECLARES a barometer (the 'P' marker in its own type
    // block) — regardless of whether the pressure coefficient subframes have
    // confirmed yet. Deliberately weaker than availability().pressure, which
    // additionally requires the coefficients and gates the CONVERSION. This
    // one gates only whether the raw count is worth recording: on an RS41-SGP
    // the raw counts are exactly what a future capture needs in order to
    // derive the conversion at all, and waiting for coefficients we cannot
    // yet interpret would discard them.
    bool hasPressureSensor() const {
        return confirmed_[0x21] && bytes_[0x21F] == 'P';
    }

    // Raw PTU measurement triplets (12 values, 3 bytes each) from pck_PTU at
    // 0x065. These are the sensor frequencies/counts before physical conversion.
    void rawMeasurements(const uint8_t* frame, uint32_t out[12]) const;

    // Report which physical PTU values can be computed from current data.
    // Gated on CONFIRMED subframes (CRC-certified provenance), not on mere
    // arrival — see the mapping and the field evidence in the definition.
    PtuAvailability availability() const;

    // The sonde's self-reported type string ("RS41-SG"/"RS41-SGP"/"RS41-SGM"),
    // an 8-byte NUL/space-padded ASCII field occupying the LAST 8 bytes of
    // subframe 0x21 (flat 0x218..0x21F — verified on a real off-air RS41-SG:
    // "52 53 34 31 2d 53 47 00" at 0x218; the 'P' the pressure check reads at
    // 0x21F is simply the 8th character of "RS41-SGP"). Empty until subframe
    // 0x21 has been CONFIRMED (delivered under a passing FRAME-packet CRC):
    // the string is uploaded verbatim as the public `subtype`, and a
    // damaged-but-printable copy passes any content check. `out` must hold 9
    // bytes (8 chars + NUL): "RS41-SGP" fills the field exactly, with no room
    // for a terminator on air.
    void sondeTypeString(char out[9]) const;

    // --- Physical PTU conversion -------------------------------------------
    // Each reads 4-byte little-endian IEEE-754 float coefficients from the
    // accumulated calconf blob at the fixed RS41 calibration offsets.
    /** Reference-resistor f1 (subframe 0x03, offset 13). */
    float rf1() const;
    /** Reference-resistor f2 (subframe 0x04, offset 1). */
    float rf2() const;
    /** Convert raw temperature measurements meas[0..2] -> degrees Celsius.
     *  When `r_ohm_out` is non-null it receives the interpolated sensor
     *  resistance (ohm) the conversion computes internally; it is written
     *  only when the conversion gets far enough to derive one (untouched on
     *  the early-out validity gates). */
    float convertTemperature(uint32_t f, uint32_t f1, uint32_t f2,
                             float* r_ohm_out = nullptr) const;
    /** Humidity normalization pair calibU[2] (subframe 0x07). */
    void humidityCal(float calibU[2]) const;
    /** Convert all raw PTU measurements to ambient %RH.
     *
     *  meas[3..5] is the humidity capacitance triplet and meas[6..8] is the
     *  humidity-sensor-temperature triplet. `ambientTempC` must be the
     *  validated result of convertTemperature(meas[0..2]). Pressure is used
     *  when finite; otherwise it is estimated from the CRC-validated GPS
     *  geometric altitude. Returns NaN for unavailable/invalid calibration,
     *  inputs, or an implausible pre-clamp result. */
    float convertHumidity(
        const uint32_t meas[12], float ambientTempC, double altitudeM,
        float decodedPressureHPa =
            std::numeric_limits<float>::quiet_NaN()) const;

private:
    std::array<uint8_t, kCalDataBytes> bytes_{};
    std::array<uint8_t, kNumSubframes> seen_{};
    // Per-subframe provenance: set only when the depositing frame's
    // FRAME-packet CRC passed. seen_ tracks ARRIVAL (progress/accumulation);
    // confirmed_ tracks TRUST (what PTU conversions may be built on).
    std::array<uint8_t, kNumSubframes> confirmed_{};
    int count_ = 0;
};

} // namespace sonde::rs41

#endif // SONDE_RS41_CALIBRATION_H
