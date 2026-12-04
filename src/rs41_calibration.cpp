// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Vaisala RS41 calibration/configuration ("calconf") subframe accumulator.
//
// The RS41 rotates one 16-byte calconf subframe per transmitted frame: the
// subframe index byte sits at frame offset 0x052 and the 16 payload bytes
// follow immediately. 51 subframes (indices 0x00..0x32) together form an
// 816-byte calibration blob holding, among other things, the IEEE-754
// little-endian float coefficients needed to convert the raw ratiometric PTU
// oscillator counts into physical temperature/humidity/pressure values.

#include "rs41_calibration.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace sonde::rs41 {

namespace {

// PTU measurement packet (id 0x7A2A) at frame offset 0x065. The header is TWO
// bytes -- [type][LEN] -- because the low byte of each 16-bit id constant IS
// the LEN byte (0x7A2A: type 0x7A, 0x2A = 42-byte payload); see rs41_protocol.h
// and RS41Decoder::checkPacketCrc, which CRCs `LEN` bytes starting at pos + 2.
// The payload is twelve 24-bit little-endian oscillator counts (sensor /
// reference-low / reference-high triplets for temperature, humidity,
// humidity-sensor temperature, and pressure) = 36 of those 42 bytes.
//
// The payload starts at pos + 2: there is no third header byte. A reader at
// pos + 3 leaves the sensor count superficially plausible while the two
// REFERENCE counts -- which are physically constant -- come out varying by
// exact multiples of 65536 (pure high-byte garbage). The packet CRC passing
// at pos + 2 is the proof of the correct offset: a 42-byte CRC starting one
// byte early could not match.
constexpr int kPtuPacketPos = 0x065;
constexpr int kPtuMeasPos   = kPtuPacketPos + 2;
constexpr int kPtuMeasCount = 12;

// Flat byte offsets into the 51*16 calibration blob (RS41 calconf layout).
// Coefficients are 4-byte little-endian IEEE-754 floats.
constexpr int kOffRf1       = 0x03D; // reference resistance 1
constexpr int kOffRf2       = 0x041; // reference resistance 2
constexpr int kOffCf1       = 0x045; // humidity reference capacitance 1
constexpr int kOffCf2       = 0x049; // humidity reference capacitance 2
constexpr int kOffTaylorT   = 0x04D; // taylorT[3]
constexpr int kOffCalT      = 0x059; // ambient-temperature input scale
constexpr int kOffPolyT     = 0x05D; // ambient-temperature correction [6]
constexpr int kOffCalibU    = 0x075; // humidity normalization pair [2]
constexpr int kOffMatrixU   = 0x07D; // RH surface [7][6], row-major
constexpr int kOffTaylorTU  = 0x125; // humidity-sensor-temperature curve [3]
constexpr int kOffCalTU     = 0x131; // humidity-sensor-temperature input scale
constexpr int kOffPolyTrh   = 0x135; // humidity-sensor-temperature correction [6]
constexpr int kOffVectorBp  = 0x2A6; // pressure compensation parameters [3]
constexpr int kOffMatrixBt  = 0x2BA; // temperature compensation [3][4]

constexpr int kTaylorCount = 3;
constexpr int kCorrectionPolyCount = 6;
constexpr int kHumidityRows = 7;
constexpr int kHumidityCols = 6;
constexpr int kPressureTerms = 3;
constexpr int kPressureTempCols = 4;
// ASCII sonde type string: the LAST 8 bytes of subframe 0x21. Verified on a
// real off-air RS41-SG capture: flat 0x210..0x217 hold two non-ASCII floats
// (burst-kill sentinels ff ff ff c6 = -32767.0f) and "RS41-SG\0" sits at
// 0x218..0x21F. "RS41-SGP" fills all 8 bytes (its final 'P' at 0x21F is what
// availability() reads as the pressure-sensor marker).
constexpr int kOffTypeString = 0x21 * kSubframeBytes + 8; // 0x218
constexpr int kTypeStringLen = 8;

// Read one little-endian IEEE-754 float from the blob.
inline float readF32(const uint8_t* p) {
    const uint32_t bits = static_cast<uint32_t>(p[0]) |
                          (static_cast<uint32_t>(p[1]) << 8) |
                          (static_cast<uint32_t>(p[2]) << 16) |
                          (static_cast<uint32_t>(p[3]) << 24);
    float v;
    static_assert(sizeof(v) == sizeof(bits), "RS41 coefficients require f32");
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

bool readFiniteCoefficients(const uint8_t* blob, int offset, double* out,
                            int count) {
    for (int i = 0; i < count; ++i) {
        const float value = readF32(blob + offset + 4 * i);
        if (!std::isfinite(value)) return false;
        out[i] = static_cast<double>(value);
    }
    return true;
}

// Coefficients are stored constant term first. Horner evaluation in double
// avoids magnifying float-rounding through the sixth-order calibration fits.
double polynomial(const double* coefficients, int count, double x) {
    double value = 0.0;
    for (int i = count - 1; i >= 0; --i) {
        value = value * x + coefficients[i];
    }
    return value;
}

double estimatePressureHPa(double geometricAltitudeM) {
    constexpr double kMinAltitudeM = -1000.0;
    constexpr double kMaxAltitudeM = 60000.0;
    constexpr double kEarthRadiusM = 6356766.0;
    if (!std::isfinite(geometricAltitudeM) ||
        geometricAltitudeM < kMinAltitudeM ||
        geometricAltitudeM > kMaxAltitudeM) {
        return std::numeric_limits<double>::quiet_NaN();
    }

    const double geopotentialM =
        kEarthRadiusM * geometricAltitudeM /
        (kEarthRadiusM + geometricAltitudeM);
    double pressureHPa;
    if (geopotentialM <= 11000.0) {
        const double base = 1.0 - 2.25577e-5 * geopotentialM;
        if (!(base > 0.0)) return std::numeric_limits<double>::quiet_NaN();
        pressureHPa = 1013.25 * std::pow(base, 5.25588);
    } else if (geopotentialM <= 20000.0) {
        pressureHPa =
            226.321 * std::exp(-0.000157688 * (geopotentialM - 11000.0));
    } else {
        const double base = 1.0 + 4.61574e-6 * (geopotentialM - 20000.0);
        if (!(base > 0.0)) return std::numeric_limits<double>::quiet_NaN();
        pressureHPa = 54.7489 * std::pow(base, -34.1632);
    }
    return pressureHPa;
}

double saturationVaporPressureHPaDouble(double tempC) {
    if (!std::isfinite(tempC)) {
        return std::numeric_limits<double>::quiet_NaN();
    }

    // Hyland-Wexler is expressed on the IPTS-68 temperature scale. Convert
    // the incoming ITS-90 kelvin temperature to theta before evaluating it.
    const double kelvin = 273.15 + tempC;
    if (!(kelvin > 0.0)) return std::numeric_limits<double>::quiet_NaN();
    const double theta =
        -0.4931358 +
        kelvin * (1.0046094296 +
                  kelvin * (-1.3746454e-5 + kelvin * 1.2743214e-8));
    if (!(theta > 0.0) || !std::isfinite(theta)) {
        return std::numeric_limits<double>::quiet_NaN();
    }

    constexpr double c0 = -5.8002206e3;
    constexpr double c1 = 1.3914993;
    constexpr double c2 = -4.8640239e-2;
    constexpr double c3 = 4.1764768e-5;
    constexpr double c4 = -1.4452093e-8;
    constexpr double c5 = 6.5459673;
    const double lnPa =
        c0 / theta + c1 +
        theta * (c2 + theta * (c3 + theta * c4)) + c5 * std::log(theta);
    const double pressureHPa = std::exp(lnPa) / 100.0;
    return std::isfinite(pressureHPa)
               ? pressureHPa
               : std::numeric_limits<double>::quiet_NaN();
}

} // namespace

int CalibrationStore::ingest(const uint8_t* frame, size_t frameLen,
                             bool frameCrcValid) {
    if (frame == nullptr ||
        frameLen < static_cast<size_t>(kPosCalData + 1 + kSubframeBytes)) {
        return -1;
    }
    const int idx = frame[kPosCalData];
    if (idx >= kNumSubframes) return -1; // index outside the 0x00..0x32 rotation

    // A confirmed slot holds bytes certified by the depositing frame's
    // FRAME-packet CRC. An uncertified re-delivery must not replace them: a
    // frame fails that CRC precisely when RS correction did NOT fully repair
    // it, so of the two copies the incoming one is the one known to come from
    // a damaged frame. Unconfirmed slots take the freshest copy either way.
    if (!frameCrcValid && confirmed_[idx]) return idx;

    std::memcpy(bytes_.data() + idx * kSubframeBytes,
                frame + kPosCalData + 1, kSubframeBytes);
    if (!seen_[idx]) {
        seen_[idx] = 1;
        ++count_;
    }
    if (frameCrcValid) confirmed_[idx] = 1;
    return idx;
}

void CalibrationStore::rawMeasurements(const uint8_t* frame, uint32_t out[12]) const {
    for (int i = 0; i < kPtuMeasCount; ++i) {
        const uint8_t* p = frame + kPtuMeasPos + 3 * i;
        out[i] = static_cast<uint32_t>(p[0]) |
                 (static_cast<uint32_t>(p[1]) << 8) |
                 (static_cast<uint32_t>(p[2]) << 16);
    }
}

PtuAvailability CalibrationStore::availability() const {
    PtuAvailability a;

    // Gate on CONFIRMED subframes, not merely SEEN ones. seen_ answers "did a
    // subframe with this index arrive"; it says nothing about whether the
    // bytes now in the slot can be trusted. Measured on one RS41 flight
    // (1.6 dB median SNR): frames failing the FRAME-packet CRC —
    // meaning RS correction had NOT fully repaired them — deposited a corrupt
    // additive constant into the temperature set, mere arrival declared the
    // conversion available, and the next CRC-valid frames emitted four
    // temperatures a near-constant +16.3 K warm. The output envelope in
    // convertTemperature cannot see that: -46 C at 14.6 km is a perfectly
    // plausible reading. And the "overwritten next rotation" defence needed
    // 51 more frames just as reception dropped for 359 — CRC failures cluster
    // at the edge of range, exactly where reception is intermittent. Only
    // provenance closes this.
    //
    // Each gate lists exactly the subframes its conversion READS (flat float
    // offsets from the constants above; fields straddle subframe boundaries):
    //
    //   temperature  rf1/rf2/cf fields and taylorT start in 0x03..0x05;
    //                calT + polyT end in subframe 0x07.
    a.temperature = confirmed_[0x03] && confirmed_[0x04] &&
                    confirmed_[0x05] && confirmed_[0x06] &&
                    confirmed_[0x07];

    //   humidity     ambient-T coefficients 0x03..0x07; calibU, matrixU,
    //                taylorTU, calTU, and polyTrh through 0x14; vectorBp and
    //                matrixBt in 0x2A..0x2E. Every byte used by the result
    //                must have CRC-confirmed provenance before RH is exposed.
    a.humidity = kHumidityCalibrationResolved;
    for (int subframe = 0x03; subframe <= 0x14; ++subframe) {
        a.humidity = a.humidity && confirmed_[subframe];
    }
    for (int subframe = 0x2A; subframe <= 0x2E; ++subframe) {
        a.humidity = a.humidity && confirmed_[subframe];
    }

    //   pressure     'P' marker byte 0x21F -> 0x21 (only the RS41-SGP
    //                variant carries a sensor), coefficient block spanning
    //                subframes 0x25..0x2A.
    a.pressure = confirmed_[0x21] && (bytes_[0x21F] == 'P') &&
                 confirmed_[0x25] && confirmed_[0x26] && confirmed_[0x27] &&
                 confirmed_[0x28] && confirmed_[0x29] && confirmed_[0x2A];
    return a;
}

void CalibrationStore::sondeTypeString(char out[9]) const {
    out[0] = '\0';
    // CONFIRMED, not merely seen: this string is published verbatim as the
    // public `subtype`, and a damaged-but-printable copy defeats any content
    // check — shoot the final 'P' off "RS41-SGP" and the remainder reads
    // "RS41-SG", a prefix-valid string that reports the pressure variant as
    // the non-pressure model for a whole ~51-frame rotation. Only the
    // FRAME-packet CRC of the depositing frame can vouch for these bytes.
    if (!confirmed_[0x21]) return;
    int n = 0;
    for (int i = 0; i < kTypeStringLen; ++i) {
        const char c = static_cast<char>(bytes_[kOffTypeString + i]);
        if (c < 0x20 || c > 0x7E) break; // printable ASCII only (field is NUL-padded)
        out[n++] = c;
    }
    // Trim trailing spaces ("RS41-SG " pads with blanks on some units).
    while (n > 0 && out[n - 1] == ' ') --n;
    out[n] = '\0';
}

float CalibrationStore::rf1() const { return readF32(bytes_.data() + kOffRf1); }
float CalibrationStore::rf2() const { return readF32(bytes_.data() + kOffRf2); }

void CalibrationStore::humidityCal(float calibU[2]) const {
    for (int i = 0; i < 2; ++i) {
        calibU[i] = readF32(bytes_.data() + kOffCalibU + 4 * i);
    }
}

float CalibrationStore::convertTemperature(uint32_t f, uint32_t f1, uint32_t f2,
                                           float* r_ohm_out) const {
    constexpr double kMinTempC = -95.0;
    constexpr double kMaxTempC = 60.0;
    const float nan = std::numeric_limits<float>::quiet_NaN();

    // The public conversion is independently provenance-safe: callers cannot
    // bypass the same CRC-confirmed subframe gate used by the decoder.
    if (!availability().temperature) return nan;

    const double r1 = static_cast<double>(rf1());
    const double r2 = static_cast<double>(rf2());
    const double calT = static_cast<double>(readF32(bytes_.data() + kOffCalT));
    double taylorT[kTaylorCount];
    double polyT[kCorrectionPolyCount];
    if (!std::isfinite(r1) || !std::isfinite(r2) || !std::isfinite(calT) ||
        !readFiniteCoefficients(bytes_.data(), kOffTaylorT, taylorT,
                                kTaylorCount) ||
        !readFiniteCoefficients(bytes_.data(), kOffPolyT, polyT,
                                kCorrectionPolyCount)) {
        return nan;
    }

    // A conversion must depend on the measured resistance. Bounds on the two
    // additive terms are deliberately broad sensor-physics checks retained
    // from the hardened pre-humidity path: a platinum R->T zero-resistance
    // intercept lies near -256 C, while polyT[0] is a residual factory
    // correction rather than a second temperature scale. Without these gates
    // corrupt constants can shift a reading to a plausible in-envelope value.
    constexpr double kMinTaylorInterceptC = -350.0;
    constexpr double kMaxTaylorInterceptC = -150.0;
    constexpr double kMaxAdditiveCorrectionK = 10.0;
    if (taylorT[1] == 0.0 && taylorT[2] == 0.0) return nan;
    if (!(taylorT[0] >= kMinTaylorInterceptC &&
          taylorT[0] <= kMaxTaylorInterceptC) ||
        !(std::fabs(polyT[0]) <= kMaxAdditiveCorrectionK)) {
        return nan;
    }

    const double measurementSpan =
        static_cast<double>(f2) - static_cast<double>(f1);
    const double resistanceSpan = r2 - r1;
    if (measurementSpan == 0.0 || resistanceSpan == 0.0 || calT == 0.0) {
        return nan;
    }

    const double q =
        (static_cast<double>(f) - static_cast<double>(f1)) / measurementSpan;
    const double resistance = r1 + resistanceSpan * q;
    if (!std::isfinite(q) || !std::isfinite(resistance)) return nan;

    if (r_ohm_out != nullptr &&
        std::fabs(resistance) <= std::numeric_limits<float>::max()) {
        *r_ohm_out = static_cast<float>(resistance);
    }

    const double t0 = polynomial(taylorT, kTaylorCount, resistance * calT);
    const double ambientTempC =
        t0 + polynomial(polyT, kCorrectionPolyCount, t0);
    if (!std::isfinite(t0) || !std::isfinite(ambientTempC) ||
        ambientTempC < kMinTempC || ambientTempC > kMaxTempC) {
        return nan;
    }
    return static_cast<float>(ambientTempC);
}

float CalibrationStore::convertHumidity(const uint32_t meas[12],
                                        float ambientTempC, double altitudeM,
                                        float decodedPressureHPa) const {
    constexpr double kMinAirTempC = -95.0;
    constexpr double kMaxAirTempC = 60.0;
    constexpr double kMinSensorTempC = -120.0;
    constexpr double kMaxSensorTempC = 100.0;
    constexpr double kMinPressureHPa = 0.1;
    constexpr double kMaxPressureHPa = 1100.0;
    constexpr double kMinRawRhPct = -20.0;
    constexpr double kMaxRawRhPct = 120.0;
    constexpr double kMinDenominatorMagnitude = 1.0e-12;
    const float nan = std::numeric_limits<float>::quiet_NaN();

    if (meas == nullptr || !availability().humidity ||
        !std::isfinite(ambientTempC) || ambientTempC < kMinAirTempC ||
        ambientTempC > kMaxAirTempC) {
        return nan;
    }

    const double r1 = static_cast<double>(rf1());
    const double r2 = static_cast<double>(rf2());
    const double cf1 =
        static_cast<double>(readF32(bytes_.data() + kOffCf1));
    const double cf2 =
        static_cast<double>(readF32(bytes_.data() + kOffCf2));
    const double calTU =
        static_cast<double>(readF32(bytes_.data() + kOffCalTU));
    double calibU[2];
    double matrixU[kHumidityRows * kHumidityCols];
    double taylorTU[kTaylorCount];
    double polyTrh[kCorrectionPolyCount];
    double vectorBp[kPressureTerms];
    double matrixBt[kPressureTerms * kPressureTempCols];

    if (!std::isfinite(r1) || !std::isfinite(r2) || !std::isfinite(cf1) ||
        !std::isfinite(cf2) || !std::isfinite(calTU) ||
        !readFiniteCoefficients(bytes_.data(), kOffCalibU, calibU, 2) ||
        !readFiniteCoefficients(bytes_.data(), kOffMatrixU, matrixU,
                                kHumidityRows * kHumidityCols) ||
        !readFiniteCoefficients(bytes_.data(), kOffTaylorTU, taylorTU,
                                kTaylorCount) ||
        !readFiniteCoefficients(bytes_.data(), kOffPolyTrh, polyTrh,
                                kCorrectionPolyCount) ||
        !readFiniteCoefficients(bytes_.data(), kOffVectorBp, vectorBp,
                                kPressureTerms) ||
        !readFiniteCoefficients(bytes_.data(), kOffMatrixBt, matrixBt,
                                kPressureTerms * kPressureTempCols)) {
        return nan;
    }

    // The independent humidity-sensor thermometer must likewise be a real
    // resistance-dependent platinum conversion, not an all-zero/constant
    // coefficient block dressed as a measurement. Use the same deliberately
    // broad intercept/correction bounds as ambient temperature.
    constexpr double kMinTaylorInterceptC = -350.0;
    constexpr double kMaxTaylorInterceptC = -150.0;
    constexpr double kMaxAdditiveCorrectionK = 10.0;
    if ((taylorTU[1] == 0.0 && taylorTU[2] == 0.0) ||
        !(taylorTU[0] >= kMinTaylorInterceptC &&
          taylorTU[0] <= kMaxTaylorInterceptC) ||
        !(std::fabs(polyTrh[0]) <= kMaxAdditiveCorrectionK)) {
        return nan;
    }

    // At least one transmitted surface coefficient must make RH depend on
    // normalized capacitance. A surface made only from row zero can emit a
    // plausible temperature-only constant despite carrying no humidity-sensor
    // information; an all-zero surface is the most dangerous instance (0 %RH).
    bool surfaceDependsOnCapacitance = false;
    for (int i = 1; i < kHumidityRows; ++i) {
        for (int j = 0; j < kHumidityCols; ++j) {
            surfaceDependsOnCapacitance =
                surfaceDependsOnCapacitance ||
                matrixU[i * kHumidityCols + j] != 0.0;
        }
    }
    if (!surfaceDependsOnCapacitance) return nan;

    const double resistanceSpan = r2 - r1;
    const double capacitanceSpan = cf2 - cf1;
    const double humidMeasurementSpan =
        static_cast<double>(meas[5]) - static_cast<double>(meas[4]);
    const double sensorTempMeasurementSpan =
        static_cast<double>(meas[8]) - static_cast<double>(meas[7]);
    if (resistanceSpan == 0.0 || capacitanceSpan == 0.0 || calTU == 0.0 ||
        calibU[0] == 0.0 || calibU[1] == 0.0 ||
        humidMeasurementSpan == 0.0 || sensorTempMeasurementSpan == 0.0) {
        return nan;
    }

    // The humidity-sensor temperature has an independent ratiometric channel.
    const double qTU =
        (static_cast<double>(meas[6]) - static_cast<double>(meas[7])) /
        sensorTempMeasurementSpan;
    const double rU = r1 + resistanceSpan * qTU;
    const double tU = polynomial(taylorTU, kTaylorCount, rU * calTU);
    const double tRh =
        tU + polynomial(polyTrh, kCorrectionPolyCount, tU);
    if (!std::isfinite(qTU) || !std::isfinite(rU) || !std::isfinite(tU) ||
        !std::isfinite(tRh) || tU < kMinSensorTempC ||
        tU > kMaxSensorTempC || tRh < kMinSensorTempC ||
        tRh > kMaxSensorTempC) {
        return nan;
    }
    const double tP = (tRh - 20.0) / 180.0;

    // Convert the humidity oscillator count to calibrated normalized
    // capacitance. qU and C deliberately use the humidity triplet, not the
    // adjacent sensor-temperature triplet above.
    const double qU =
        (static_cast<double>(meas[3]) - static_cast<double>(meas[4])) /
        humidMeasurementSpan;
    const double capacitance = cf1 + capacitanceSpan * qU;
    double cP = (capacitance / calibU[0] - 1.0) * calibU[1];
    if (!std::isfinite(qU) || !std::isfinite(capacitance) ||
        !std::isfinite(cP)) {
        return nan;
    }

    // A decoded barometric pressure takes precedence. SG units have none, so
    // NaN explicitly requests the layered ISA estimate from geometric GPS
    // altitude. Infinity is invalid rather than an estimate request.
    double pressureHPa;
    if (std::isnan(decodedPressureHPa)) {
        pressureHPa = estimatePressureHPa(altitudeM);
    } else if (std::isfinite(decodedPressureHPa)) {
        pressureHPa = static_cast<double>(decodedPressureHPa);
    } else {
        return nan;
    }
    if (!std::isfinite(pressureHPa) || pressureHPa < kMinPressureHPa ||
        pressureHPa > kMaxPressureHPa) {
        return nan;
    }

    // Pressure/temperature compensation. Each L_i is its Bt row polynomial
    // in normalized sensor temperature; the Bp entry supplies b_i.
    const double normalizedPressure = pressureHPa / 1000.0;
    double correction = 0.0;
    double capacitancePower = 1.0;
    for (int i = 0; i < kPressureTerms; ++i) {
        const double b = vectorBp[i];
        const double pressureDenominator = 1.0 + b * normalizedPressure;
        const double capacitanceDenominator = 1.0 + b;
        if (!std::isfinite(pressureDenominator) ||
            !std::isfinite(capacitanceDenominator) ||
            std::fabs(pressureDenominator) < kMinDenominatorMagnitude ||
            std::fabs(capacitanceDenominator) < kMinDenominatorMagnitude) {
            return nan;
        }
        const double l = polynomial(matrixBt + i * kPressureTempCols,
                                    kPressureTempCols, tP);
        const double term =
            l * (b * normalizedPressure / pressureDenominator -
                 b * capacitancePower / capacitanceDenominator);
        if (!std::isfinite(l) || !std::isfinite(term)) return nan;
        correction += term;
        if (!std::isfinite(correction)) return nan;
        if (i + 1 < kPressureTerms) {
            capacitancePower *= cP;
            if (!std::isfinite(capacitancePower)) return nan;
        }
    }
    cP -= correction;
    if (!std::isfinite(cP)) return nan;

    // matrixU is row-major [capacitance power][temperature power]. Evaluate
    // each temperature row with Horner, then Horner across capacitance.
    double rhAtSensorPct = 0.0;
    for (int i = kHumidityRows - 1; i >= 0; --i) {
        const double row = polynomial(matrixU + i * kHumidityCols,
                                      kHumidityCols, tP);
        if (!std::isfinite(row)) return nan;
        rhAtSensorPct = rhAtSensorPct * cP + row;
        if (!std::isfinite(rhAtSensorPct)) return nan;
    }

    const double esSensor = saturationVaporPressureHPaDouble(tRh);
    const double esAmbient =
        saturationVaporPressureHPaDouble(static_cast<double>(ambientTempC));
    if (!std::isfinite(rhAtSensorPct) || !std::isfinite(esSensor) ||
        !std::isfinite(esAmbient) || esAmbient <= 0.0) {
        return nan;
    }
    const double rawAmbientRhPct = rhAtSensorPct * esSensor / esAmbient;
    if (!std::isfinite(rawAmbientRhPct) || rawAmbientRhPct < kMinRawRhPct ||
        rawAmbientRhPct > kMaxRawRhPct) {
        return nan;
    }
    return static_cast<float>(std::clamp(rawAmbientRhPct, 0.0, 100.0));
}

// --- Published-science humidity physics -------------------------------------
// Implemented from the published formulae; no decoder ancestry. RH is
// reported with respect to liquid water at all temperatures (WMO radiosonde
// convention), so both saturation curves are the over-water forms.

float saturationVaporPressureHPa(float tempC) {
    // Hyland & Wexler (1983), saturation vapour pressure over liquid water,
    // with ITS-90 kelvin converted to the equation's theta scale first. The
    // internal implementation retains double precision for the RH ratio.
    return static_cast<float>(
        saturationVaporPressureHPaDouble(static_cast<double>(tempC)));
}

// WMO Magnus constants (Guide to Instruments and Methods of Observation,
// WMO-No. 8, Annex 4.B, over water): es = 6.112 hPa * exp(17.62*t/(243.12+t)).
namespace {
constexpr double kMagnusEs0HPa = 6.112;
constexpr double kMagnusA      = 17.62;
constexpr double kMagnusB      = 243.12; // deg C
} // namespace

float saturationVaporPressureMagnusHPa(float tempC) {
    if (!std::isfinite(tempC)) return std::numeric_limits<float>::quiet_NaN();
    const double t = static_cast<double>(tempC);
    if (t <= -kMagnusB) return std::numeric_limits<float>::quiet_NaN();
    return static_cast<float>(kMagnusEs0HPa *
                              std::exp(kMagnusA * t / (kMagnusB + t)));
}

float dewPointC(float tempC, float rhPct) {
    // Invert the Magnus form: with e = rh/100 * es(T) and x = ln(e/6.112),
    // solving es(Td) = e gives Td = B*x / (A - x). Monotone in rh, and for
    // rh <= 100, e <= es(T) => x <= x_sat => Td <= T: the dew point can
    // never exceed the air temperature.
    if (!std::isfinite(tempC) || !std::isfinite(rhPct) || rhPct <= 0.0f) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    const float es = saturationVaporPressureMagnusHPa(tempC);
    if (!std::isfinite(es)) return std::numeric_limits<float>::quiet_NaN();
    const double e = static_cast<double>(rhPct) / 100.0 *
                     static_cast<double>(es);
    const double x = std::log(e / kMagnusEs0HPa);
    if (x >= kMagnusA) return std::numeric_limits<float>::quiet_NaN();
    return static_cast<float>(kMagnusB * x / (kMagnusA - x));
}

float rhSensorToAmbient(float rhAtSensorPct, float sensorTempC,
                        float ambientTempC) {
    // Vapour pressure is a property of the air, not of the thermometer that
    // measured it: e = rh_s/100 * es(T_sensor) is the same e at ambient, so
    // rh_ambient = 100 * e / es(T_ambient). The RS41 runs its humidity
    // sensor heated (T_sensor > T_ambient), which depresses the RH it sees;
    // this translation restores the ambient value. Deliberately NOT clamped:
    // a result > 100 means supersaturation or inconsistent inputs, and the
    // caller (the final pipeline) decides how to bound it.
    const float esS = saturationVaporPressureHPa(sensorTempC);
    const float esA = saturationVaporPressureHPa(ambientTempC);
    if (!std::isfinite(rhAtSensorPct) || !std::isfinite(esS) ||
        !std::isfinite(esA) || esA <= 0.0f) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return rhAtSensorPct * esS / esA;
}

} // namespace sonde::rs41
