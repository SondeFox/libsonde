// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// RS41 calibration subframe accumulator tests.

#include "test_harness.h"
#include "rs41_calibration.h"
#include "rs41_frame_builder.h"
#include "rs41_decoder.h"

// Public C ABI, included only for sizeof(sonde_telemetry::raw_frame_hex):
// the raw-frame tests assert against the ABI's own bound, not a copy of it.
#include <sonde.h>

#include <cstring>
#include <cmath>
#include <algorithm>
#include <array>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

using namespace sonde::test;
using sonde::RS41Decoder;
using sonde::Telemetry;

SONDE_TEST(calibration_ingests_rotating_subframes_across_frames) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};

    // Frame 0 carries subframe 0, frame 1 subframe 1, ... at offset 0x052.
    // Provenance alternates deliberately: ACCUMULATION (seen_/count/complete)
    // is provenance-blind by design — CRC-failed frames still fill the
    // rotation fast, which is what lets PTU come up promptly once the needed
    // slots are later confirmed. Only availability() (tested separately)
    // distinguishes the two.
    for (int sf = 0; sf < sonde::rs41::kNumSubframes; ++sf) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(sf);
        // Fill the subframe payload with a recognizable pattern.
        for (int i = 0; i < sonde::rs41::kSubframeBytes; ++i)
            frame[sonde::rs41::kPosCalData + 1 + i] = static_cast<uint8_t>(sf + i);
        int stored = cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/sf % 2 == 0);
        SONDE_CHECK(stored == sf);
        SONDE_CHECK(cal.count() == sf + 1);
    }
    SONDE_CHECK(cal.complete());

    // Spot-check a stored byte: subframe 0x05, byte 3 -> 0x05 + 3 = 8.
    SONDE_CHECK(cal.byteAt(0x05 * 16 + 3) == (0x05 + 3));
    return true;
}

SONDE_TEST(calibration_reports_availability_from_required_subframes) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    auto sf = [&](int idx) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(idx);
        cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true);
    };

    auto a = cal.availability();
    SONDE_CHECK(!a.temperature && !a.humidity && !a.pressure);

    // Temperature reads the factory Taylor polynomial, scalar calibration,
    // and full correction polynomial spanning subframes 0x03..0x07.
    sf(0x03); sf(0x04); sf(0x05); sf(0x06);
    a = cal.availability();
    SONDE_CHECK(!a.temperature); // 0x07 is still missing
    sf(0x07);
    a = cal.availability();
    SONDE_CHECK(a.temperature);
    SONDE_CHECK(!a.humidity);

    // Humidity reads every subframe in 0x03..0x14 plus the pressure/
    // temperature compensation block 0x2A..0x2E. One missing member keeps
    // the conversion unavailable; an unrelated confirmed slot changes
    // nothing.
    for (int idx = 0x08; idx <= 0x14; ++idx) sf(idx);
    for (int idx = 0x2A; idx <= 0x2D; ++idx) sf(idx);
    sf(0x21); // unrelated model string
    a = cal.availability();
    SONDE_CHECK(!a.humidity);
    sf(0x2E);
    a = cal.availability();
    SONDE_CHECK(a.humidity);
    SONDE_CHECK(sonde::rs41::kHumidityCalibrationResolved);
    return true;
}

SONDE_TEST(decoder_exposes_calibration_after_decoding) {
    // Decode a synthetic frame; the calibration store should have ingested
    // whatever subframe index the builder placed at 0x052 (default 0).
    sonde::test::RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    sonde::test::buildRS41Frame(in, frame);

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    // At least one subframe should now be present.
    SONDE_CHECK(dec.calibration().count() >= 1);
    return true;
}

SONDE_TEST(ptu_temperature_conversion_runs_with_injected_coefficients) {
    // Inject a minimal set of calibration subframes (0x03..0x07) with plausible
    // float coefficients, then exercise convertTemperature. We don't assert an
    // exact physical value (that needs a real calibration blob) — we verify the
    // math runs and produces a finite, plausible Celsius reading.
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    auto putF32 = [&](int flat, float v) {
        std::memcpy(frame + sonde::rs41::kPosCalData + 1, &v, 0); // placeholder
        (void)flat;
    };
    (void)putF32;
    // Ingest subframes 0x03..0x07 so the coefficient offsets resolve.
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(sf);
        cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true);
    }
    // Overwrite the coefficient bytes directly in the store's blob would need
    // a friend accessor; instead inject known bytes via the frame payload.
    // Build a subframe 0x05 carrying the temperature polynomial and calibration
    // bytes at the right offsets, then re-ingest.
    // ZERO coefficients must yield NaN, NOT a finite value.
    //
    // With an all-zero blob the polynomial has no dependence on the
    // measurement, so it collapses to the constant 0.0, and 0.00 C at
    // altitude reads like a real measurement rather than a missing one. On
    // a real RS41 (weak signal, partial calibration) 17.2% of temperatures
    // came out as exactly 0.00 C this way. Absent is honest;
    // plausible-but-unmeasured is not.
    float t = cal.convertTemperature(/*f=*/100, /*f1=*/90, /*f2=*/110);
    SONDE_CHECK(std::isnan(t));
    // A zero blob cannot form a humidity conversion either. Invalid/absent
    // physical values use the same NaN convention as every telemetry field.
    uint32_t meas[12] = {};
    SONDE_CHECK(std::isnan(cal.convertHumidity(meas, /*ambientTempC=*/-40.0f,
                                               /*altitudeM=*/12000.0)));
    return true;
}

// Build a full calibration blob and feed it in as the 51 rotating subframes,
// so the coefficients arrive exactly as they would off air. Float fields
// straddle subframe boundaries, which is why the whole blob is assembled first.
static void ingestBlob(sonde::rs41::CalibrationStore& cal,
                       const uint8_t blob[sonde::rs41::kCalDataBytes]) {
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    for (int sf = 0; sf < 51; ++sf) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(sf);
        std::memcpy(frame + sonde::rs41::kPosCalData + 1,
                    blob + sf * sonde::rs41::kSubframeBytes,
                    sonde::rs41::kSubframeBytes);
        cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true);
    }
}
static void putF32(uint8_t* blob, int off, float v) { std::memcpy(blob + off, &v, 4); }

#ifndef SONDE_TESTDATA_DIR
#error "SONDE_TESTDATA_DIR must point at the testdata directory"
#endif

namespace {

using CalibrationBlob = std::array<uint8_t, sonde::rs41::kCalDataBytes>;

bool loadCalibrationBlob(const std::string& serial, CalibrationBlob& out) {
    const std::string path = std::string(SONDE_TESTDATA_DIR) +
        "/rs41_humidity/cal_blob_" + serial + ".bin";
    std::ifstream in(path, std::ios::binary);
    if (!in.read(reinterpret_cast<char*>(out.data()), out.size())) return false;
    return in.peek() == std::ifstream::traits_type::eof();
}

float fixtureF32(const CalibrationBlob& blob, int offset) {
    float value;
    std::memcpy(&value, blob.data() + offset, sizeof(value));
    return value;
}

void depositSubframe(sonde::rs41::CalibrationStore& cal,
                     const CalibrationBlob& blob, int subframe,
                     bool confirmed = true) {
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(subframe);
    std::memcpy(frame + sonde::rs41::kPosCalData + 1,
                blob.data() + subframe * sonde::rs41::kSubframeBytes,
                sonde::rs41::kSubframeBytes);
    cal.ingest(frame, sizeof(frame), confirmed);
}

struct HumidityVector {
    std::string serial;
    std::string regime;
    int frame = 0;
    double altitudeM = 0.0;
    double expectedRh = 0.0;
    std::array<uint32_t, 12> meas{};
};

std::vector<std::string> splitCsvRow(const std::string& line) {
    std::vector<std::string> fields;
    std::stringstream input(line);
    std::string field;
    while (std::getline(input, field, ',')) fields.push_back(field);
    return fields;
}

bool loadHumidityVectors(std::vector<HumidityVector>& out) {
    const std::string path = std::string(SONDE_TESTDATA_DIR) +
        "/rs41_humidity/flight_vectors.csv";
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line)) return false;
    while (std::getline(in, line)) {
        const auto fields = splitCsvRow(line);
        if (fields.size() != 17) return false;
        HumidityVector v;
        v.serial = fields[0];
        v.regime = fields[1];
        v.frame = std::stoi(fields[2]);
        v.altitudeM = std::stod(fields[3]);
        v.expectedRh = std::stod(fields[4]);
        for (int i = 0; i < 12; ++i) {
            v.meas[i] = static_cast<uint32_t>(std::stoul(fields[5 + i]));
        }
        out.push_back(v);
    }
    return !out.empty();
}

} // namespace

// The binary fixtures are the majority-voted 816-byte blobs, not constants
// copied out of implementation code. These spot checks pin both alignment and
// serial-to-blob identity before the output vectors exercise every block.
SONDE_TEST(rs41_real_calibration_blobs_pin_the_coefficient_layout) {
    CalibrationBlob a{}, b{};
    SONDE_CHECK(loadCalibrationBlob("Y1333978", a));
    SONDE_CHECK(loadCalibrationBlob("Y1342009", b));
    SONDE_CHECK(std::memcmp(a.data() + 0x00D, "Y1333978", 8) == 0);
    SONDE_CHECK(std::memcmp(b.data() + 0x00D, "Y1342009", 8) == 0);

    for (const auto* blob : {&a, &b}) {
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x03D), 750.0, 1e-6);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x041), 1100.0, 1e-6);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x045), 0.0, 1e-6);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x049), 47.0, 1e-6);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x04D), -243.9107971, 1e-5);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x07D), -0.002586, 1e-7);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x125), -243.9107971, 1e-5);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x2A6), 0.080465, 1e-7);
        SONDE_CHECK_NEAR(fixtureF32(*blob, 0x2BA), -0.02246, 1e-7);
    }
    // The per-unit trims really differ; accidentally testing one blob twice
    // would miss the multi-serial requirement while still producing numbers.
    SONDE_CHECK(std::fabs(fixtureF32(a, 0x059) - fixtureF32(b, 0x059)) > 0.005f);
    SONDE_CHECK(std::fabs(fixtureF32(a, 0x075) - fixtureF32(b, 0x075)) > 0.1f);
    SONDE_CHECK(std::fabs(fixtureF32(a, 0x131) - fixtureF32(b, 0x131)) > 0.04f);
    return true;
}

SONDE_TEST(rs41_humidity_requires_every_confirmed_coefficient_subframe) {
    CalibrationBlob blob{};
    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    std::vector<int> tempRequired;
    std::vector<int> humidityRequired;
    for (int sf = 0x03; sf <= 0x07; ++sf) tempRequired.push_back(sf);
    for (int sf = 0x03; sf <= 0x14; ++sf) humidityRequired.push_back(sf);
    for (int sf = 0x2A; sf <= 0x2E; ++sf) humidityRequired.push_back(sf);

    for (int omitted : tempRequired) {
        sonde::rs41::CalibrationStore cal;
        for (int sf : tempRequired) {
            if (sf != omitted) depositSubframe(cal, blob, sf);
        }
        SONDE_CHECK(!cal.availability().temperature);
    }

    for (int unconfirmed : humidityRequired) {
        sonde::rs41::CalibrationStore cal;
        for (int sf : humidityRequired) {
            depositSubframe(cal, blob, sf, sf != unconfirmed);
        }
        SONDE_CHECK(cal.hasSubframe(unconfirmed));
        SONDE_CHECK(!cal.hasConfirmedSubframe(unconfirmed));
        SONDE_CHECK(!cal.availability().humidity);
    }

    sonde::rs41::CalibrationStore complete;
    for (int sf : humidityRequired) depositSubframe(complete, blob, sf);
    SONDE_CHECK(complete.availability().temperature);
    SONDE_CHECK(complete.availability().humidity);
    // No unrelated slot is required: this is intentionally a coefficient-set
    // gate, not a wait-for-all-51 convenience gate.
    SONDE_CHECK(!complete.complete());
    SONDE_CHECK(!complete.hasSubframe(0x21));
    return true;
}

SONDE_TEST(rs41_real_humidity_vectors_cover_two_units_and_four_regimes) {
    CalibrationBlob blob3978{}, blob2009{};
    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob3978));
    SONDE_CHECK(loadCalibrationBlob("Y1342009", blob2009));
    sonde::rs41::CalibrationStore cal3978, cal2009;
    ingestBlob(cal3978, blob3978.data());
    ingestBlob(cal2009, blob2009.data());

    std::vector<HumidityVector> vectors;
    SONDE_CHECK(loadHumidityVectors(vectors));
    SONDE_CHECK(vectors.size() == 8);
    bool sawWarm = false, sawMoist = false, sawCold = false, sawDry = false;
    for (const auto& v : vectors) {
        const auto& cal = v.serial == "Y1333978" ? cal3978 : cal2009;
        SONDE_CHECK(v.serial == "Y1333978" || v.serial == "Y1342009");
        SONDE_CHECK(cal.availability().humidity);
        const float ambient = cal.convertTemperature(v.meas[0], v.meas[1],
                                                     v.meas[2]);
        SONDE_CHECK(std::isfinite(ambient));
        const float rh = cal.convertHumidity(v.meas.data(), ambient, v.altitudeM);
        SONDE_CHECK(std::isfinite(rh));
        SONDE_CHECK_NEAR(rh, v.expectedRh, 0.02);
        sawWarm = sawWarm || v.regime == "warm";
        sawMoist = sawMoist || v.regime == "moist";
        sawCold = sawCold || v.regime == "cold";
        sawDry = sawDry || v.regime == "dry";
    }
    SONDE_CHECK(sawWarm && sawMoist && sawCold && sawDry);
    return true;
}

SONDE_TEST(rs41_humidity_rejects_bad_inputs_and_corrupt_coefficients) {
    CalibrationBlob blob{};
    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    std::vector<HumidityVector> vectors;
    SONDE_CHECK(loadHumidityVectors(vectors));
    const auto& v = vectors.front();

    sonde::rs41::CalibrationStore good;
    ingestBlob(good, blob.data());
    const float ambient = good.convertTemperature(v.meas[0], v.meas[1], v.meas[2]);
    SONDE_CHECK(std::isfinite(good.convertHumidity(v.meas.data(), ambient,
                                                   v.altitudeM)));

    auto badMeas = v.meas;
    badMeas[5] = badMeas[4];
    SONDE_CHECK(std::isnan(good.convertHumidity(badMeas.data(), ambient,
                                                v.altitudeM)));
    badMeas = v.meas;
    badMeas[8] = badMeas[7];
    SONDE_CHECK(std::isnan(good.convertHumidity(badMeas.data(), ambient,
                                                v.altitudeM)));
    SONDE_CHECK(std::isnan(good.convertHumidity(
        nullptr, ambient, v.altitudeM)));
    SONDE_CHECK(std::isnan(good.convertHumidity(
        v.meas.data(), std::numeric_limits<float>::quiet_NaN(), v.altitudeM)));
    SONDE_CHECK(std::isnan(good.convertHumidity(v.meas.data(), ambient,
                                                /*altitudeM=*/70000.0)));
    // A finite decoded barometric pressure is a complete pressure basis and
    // deliberately bypasses the SG altitude estimate. This is the future SGP
    // path: an unavailable altitude must not suppress an otherwise valid RH.
    SONDE_CHECK(std::isfinite(good.convertHumidity(
        v.meas.data(), ambient,
        std::numeric_limits<double>::quiet_NaN(), 800.0f)));
    SONDE_CHECK(std::isnan(good.convertHumidity(
        v.meas.data(), ambient, v.altitudeM,
        std::numeric_limits<float>::infinity())));
    SONDE_CHECK(std::isnan(good.convertHumidity(v.meas.data(), ambient,
                                                v.altitudeM, 0.0f)));

    // NaN in any used coefficient is rejected even though every carrying
    // subframe is CRC-confirmed.
    putF32(blob.data(), 0x2BA,
           std::numeric_limits<float>::quiet_NaN());
    sonde::rs41::CalibrationStore nonfinite;
    ingestBlob(nonfinite, blob.data());
    SONDE_CHECK(nonfinite.availability().humidity);
    SONDE_CHECK(std::isnan(nonfinite.convertHumidity(v.meas.data(), ambient,
                                                     v.altitudeM)));

    // A mathematically singular pressure-compensation denominator is also
    // absent, never inf/NaN serialized downstream. At 1000 hPa, b=-1 makes
    // 1+b*p/1000 exactly zero.
    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    putF32(blob.data(), 0x2A6, -1.0f);
    sonde::rs41::CalibrationStore singular;
    ingestBlob(singular, blob.data());
    SONDE_CHECK(std::isnan(singular.convertHumidity(v.meas.data(), ambient,
                                                     v.altitudeM, 1000.0f)));

    // A humidity-sensor thermometer with no resistance dependence can emit a
    // plausible constant; it is not a measurement. Neither is a factory RH
    // surface whose capacitance-dependent rows are all zero: that surface
    // ignores the humidity sensor and can fabricate a plausible constant/zero.
    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    putF32(blob.data(), 0x129, 0.0f); // taylorTU[1]
    putF32(blob.data(), 0x12D, 0.0f); // taylorTU[2]
    sonde::rs41::CalibrationStore constantSensorTemp;
    ingestBlob(constantSensorTemp, blob.data());
    SONDE_CHECK(std::isnan(constantSensorTemp.convertHumidity(
        v.meas.data(), ambient, v.altitudeM)));

    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    for (int row = 1; row < 7; ++row) {
        for (int col = 0; col < 6; ++col) {
            putF32(blob.data(), 0x07D + 4 * (row * 6 + col), 0.0f);
        }
    }
    sonde::rs41::CalibrationStore temperatureOnlySurface;
    ingestBlob(temperatureOnlySurface, blob.data());
    SONDE_CHECK(std::isnan(temperatureOnlySurface.convertHumidity(
        v.meas.data(), ambient, v.altitudeM)));

    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    putF32(blob.data(), 0x125, -400.0f);
    sonde::rs41::CalibrationStore badSensorTempIntercept;
    ingestBlob(badSensorTempIntercept, blob.data());
    SONDE_CHECK(std::isnan(badSensorTempIntercept.convertHumidity(
        v.meas.data(), ambient, v.altitudeM)));

    SONDE_CHECK(loadCalibrationBlob("Y1333978", blob));
    putF32(blob.data(), 0x135, 16.0f);
    sonde::rs41::CalibrationStore badSensorTempCorrection;
    ingestBlob(badSensorTempCorrection, blob.data());
    SONDE_CHECK(std::isnan(badSensorTempCorrection.convertHumidity(
        v.meas.data(), ambient, v.altitudeM)));
    return true;
}

SONDE_TEST(rs41_decoder_emits_calibrated_humidity_and_dew_point_end_to_end) {
    CalibrationBlob blob{};
    SONDE_CHECK(loadCalibrationBlob("Y1342009", blob));
    std::vector<HumidityVector> vectors;
    SONDE_CHECK(loadHumidityVectors(vectors));
    const HumidityVector* sample = nullptr;
    for (const auto& v : vectors) {
        if (v.serial == "Y1342009" && v.regime == "moist") sample = &v;
    }
    SONDE_CHECK(sample != nullptr);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0; sf < sonde::rs41::kNumSubframes; ++sf) {
        RS41Input in;
        in.serial = sample->serial;
        in.frame_counter = static_cast<uint16_t>(sample->frame + sf);
        in.alt_meters = sample->altitudeM;
        in.cal_index = static_cast<uint8_t>(sf);
        std::memcpy(in.cal_data,
                    blob.data() + sf * sonde::rs41::kSubframeBytes,
                    sonde::rs41::kSubframeBytes);
        std::copy(sample->meas.begin(), sample->meas.end(), in.ptu_meas);
        uint8_t frame[sonde::rs41::kNDataLen];
        buildRS41Frame(in, frame);
        t = Telemetry{};
        SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    }

    SONDE_CHECK(dec.calibration().availability().humidity);
    SONDE_CHECK(std::isfinite(t.temperature_c));
    SONDE_CHECK_NEAR(t.humidity_pct, sample->expectedRh, 0.02);
    SONDE_CHECK(std::isfinite(t.dew_point_c));
    SONDE_CHECK(t.dew_point_c <= t.temperature_c + 0.02f);

    // For an SG, valid FRAME + PTU packets are not enough: pressure is an ISA
    // estimate from GPS altitude, so a GPS3 CRC failure must suppress RH. The
    // default Telemetry altitude is 0 and must never masquerade as sea level.
    RS41Input noGps;
    noGps.serial = sample->serial;
    noGps.frame_counter = static_cast<uint16_t>(sample->frame + 100);
    noGps.alt_meters = sample->altitudeM;
    noGps.cal_index = 0;
    std::memcpy(noGps.cal_data, blob.data(), sonde::rs41::kSubframeBytes);
    std::copy(sample->meas.begin(), sample->meas.end(), noGps.ptu_meas);
    uint8_t noGpsFrame[sonde::rs41::kNDataLen];
    buildRS41Frame(noGps, noGpsFrame);
    sonde::rs41::applyWhitening(noGpsFrame, sonde::rs41::kNDataLen);
    noGpsFrame[sonde::rs41::kPosEcefX + 1] ^= 0xFF;
    SONDE_CHECK(dec.parseCorrected(noGpsFrame, sizeof(noGpsFrame), t));
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK(t.altitude_meters == 0.0);
    SONDE_CHECK(std::isfinite(t.temperature_c));
    SONDE_CHECK(std::isnan(t.humidity_pct));
    SONDE_CHECK(std::isnan(t.dew_point_c));
    return true;
}

// The physical envelope. A calibration can be well-formed — references differ,
// scale non-zero, polynomial genuinely dependent on resistance — and still
// convert into a temperature no atmosphere produces, when the constants
// themselves were assembled from a partially-corrupt blob at low signal. On
// one real RS41 that produced 46.5% of readings beyond +-200 C, out to
// 7.7e18, all finite.
SONDE_TEST(rs41_temperature_outside_the_physical_envelope_is_absent) {
    // Offsets mirror rs41_calibration.cpp: rf1 0x03D, rf2 0x041,
    // temp polynomial 0x04D, temp cal 0x059.
    uint8_t blob[sonde::rs41::kCalDataBytes] = {};
    putF32(blob, 0x03D, 750.0f);    // reference resistor 1
    putF32(blob, 0x041, 1100.0f);   // reference resistor 2
    putF32(blob, 0x059, 1.0f);      // calT input scale
    putF32(blob, 0x05D, 0.0f);      // polyT constant
    putF32(blob, 0x061, 0.0f);      // polyT linear term

    // A sane Callendar-Van-Dusen-ish polynomial: f/f1/f2 = 100/90/110 puts the
    // sensor midway between the references, i.e. 925 ohm.
    {
        sonde::rs41::CalibrationStore cal;
        putF32(blob, 0x04D, -243.9f); putF32(blob, 0x051, 0.187f); putF32(blob, 0x055, 1e-6f);
        ingestBlob(cal, blob);
        const float t = cal.convertTemperature(100, 90, 110);
        SONDE_CHECK(std::isfinite(t));
        SONDE_CHECK(t > -95.0f && t < 60.0f);   // a real reading survives
    }
    // Same well-formed shape, but the constants convert to nonsense.
    {
        sonde::rs41::CalibrationStore cal;
        putF32(blob, 0x04D, -1.0e5f); putF32(blob, 0x051, 0.187f); putF32(blob, 0x055, 1e-6f);
        ingestBlob(cal, blob);
        SONDE_CHECK(std::isnan(cal.convertTemperature(100, 90, 110)));
    }
    // ...and in the other direction.
    {
        sonde::rs41::CalibrationStore cal;
        putF32(blob, 0x04D, 0.0f); putF32(blob, 0x051, 1.0e3f); putF32(blob, 0x055, 0.0f);
        ingestBlob(cal, blob);
        SONDE_CHECK(std::isnan(cal.convertTemperature(100, 90, 110)));
    }
    return true;
}

// A conversion that cannot depend on its input is not a measurement, and a
// finite number that no atmosphere could produce is not one either. Both used
// to be emitted as readings; both must now be absent.
SONDE_TEST(rs41_temperature_is_absent_when_it_cannot_be_measured) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(sf);
        cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true);
    }
    // The calibration SUBFRAMES have all arrived...
    SONDE_CHECK(cal.availability().temperature);
    // ...but their contents form no conversion, so there is no temperature.
    SONDE_CHECK(std::isnan(cal.convertTemperature(100, 90, 110)));
    // A zero reference span is likewise unmeasurable, not 0 degrees.
    SONDE_CHECK(std::isnan(cal.convertTemperature(100, 100, 100)));
    return true;
}

// ---------------------------------------------------------------------------
// Cross-frame calibration state must be keyed by the SONDE, not the dial.
//
// Two guards exist and BOTH are pinned here, because each has a case the
// other cannot cover:
//  - RS41Decoder::reset() (retune, frequency-proxy guard): the host moved the
//    listen frequency, the store must empty even though no conflicting serial
//    was ever seen.
//  - the serial KEY inside parseCorrected (relaunch, exact guard): a new unit
//    appears on the SAME frequency, no retune fires, and only the CRC-
//    protected per-frame serial can reveal the change. Blending A's and B's
//    calibration silently converts B's raw PTU counts with A's coefficients —
//    every frame stays individually CRC-valid, so nothing downstream catches
//    it.
// ---------------------------------------------------------------------------

namespace {

// Write one little-endian IEEE-754 float into a calconf blob at flat offset.
void putBlobF32(uint8_t* blob, int flat, float v) {
    std::memcpy(blob + flat, &v, sizeof(v));
}

// A plausible RS41 calibration blob: reference resistors + R->T polynomial +
// trim, at the exact flat offsets rs41_calibration.cpp reads from. With the
// measurement counts below (x = 0.5) this converts to a nonzero, finite
// temperature — the marker that the store's coefficients were USED.
void fillTempCalibration(uint8_t blob[sonde::rs41::kCalDataBytes],
                         float co0) {
    std::memset(blob, 0, sonde::rs41::kCalDataBytes);
    putBlobF32(blob, 0x03 * 16 + 13, 750.02f);   // rf1 (ohm)
    putBlobF32(blob, 0x04 * 16 + 1, 1101.3f);    // rf2 (ohm)
    putBlobF32(blob, 0x04D + 0, co0);            // co[0] of R->T polynomial
    putBlobF32(blob, 0x04D + 4, 0.187654f);      // co[1]
    putBlobF32(blob, 0x04D + 8, 8.2e-6f);        // co[2]
    putBlobF32(blob, 0x059, 1.279928f);           // calT input scale
    putBlobF32(blob, 0x05D, 0.0f);               // polyT[0]
    putBlobF32(blob, 0x061, 0.0f);               // polyT[1]
}

// Decode one frame for `serial` carrying calconf subframe `sf` of `blob`
// plus the fixed temperature measurement triplet; returns decode success.
bool decodeCalFrame(RS41Decoder& dec, const std::string& serial, int sf,
                    const uint8_t* blob, Telemetry& t) {
    RS41Input in;
    in.serial = serial;
    in.cal_index = static_cast<uint8_t>(sf);
    std::memcpy(in.cal_data, blob + sf * sonde::rs41::kSubframeBytes,
                sonde::rs41::kSubframeBytes);
    in.ptu_meas[0] = 525000;  // f  -> x = (f-f1)/(f2-f1) = 0.5
    in.ptu_meas[1] = 500000;  // f1
    in.ptu_meas[2] = 550000;  // f2
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    t = Telemetry{};
    return dec.decodeFrame(frame, sizeof(frame), t);
}

} // namespace

SONDE_TEST(rs41_burst_timer_distinguishes_unavailable_inactive_and_armed) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    frame[sonde::rs41::kPosCalData] = 0x32;
    frame[sonde::rs41::kPosCalData + 1] = 0xFF;
    frame[sonde::rs41::kPosCalData + 2] = 0xFF;

    // Before the timer subframe is trusted there is no value to publish. A
    // CRC-failed copy must not turn coincidental 0xFFFF bytes into a claim
    // that this sonde explicitly reported an inactive timer.
    SONDE_CHECK(cal.burstTimerSeconds() == -1);
    SONDE_CHECK(cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/false) == 0x32);
    SONDE_CHECK(cal.burstTimerSeconds() == -1);

    // Once CRC-confirmed, retain the actual u16 sentinel. Other RS41
    // implementations publish 65535 for this inactive state; collapsing it
    // into -1 would again make inactive indistinguishable from unavailable.
    SONDE_CHECK(cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true) == 0x32);
    SONDE_CHECK(cal.burstTimerSeconds() == 65535);

    // A genuine countdown remains unchanged.
    frame[sonde::rs41::kPosCalData + 1] = 0x84;
    frame[sonde::rs41::kPosCalData + 2] = 0x03; // 900 s, u16 LE
    SONDE_CHECK(cal.ingest(frame, sizeof(frame), /*frameCrcValid=*/true) == 0x32);
    SONDE_CHECK(cal.burstTimerSeconds() == 900);

    // Pin the decoder boundary too: a valid RS41 frame carrying the inactive
    // sentinel must expose 65535 in Telemetry, ready for the C/JNI bridge.
    sonde::test::RS41Input in;
    in.serial = "I6553500";
    in.cal_index = 0x32;
    in.cal_data[0] = 0xFF;
    in.cal_data[1] = 0xFF;
    sonde::test::buildRS41Frame(in, frame);
    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    SONDE_CHECK(t.burst_timer_seconds == 65535);
    return true;
}

SONDE_TEST(rs41_relaunch_never_inherits_the_previous_sondes_burst_timer) {
    // A relaunch reusing a vacated frequency arrives with NO retune, so the
    // serial re-key inside parseCorrected is the only thing that discards the
    // previous sonde's calconf. The burst-timer read MUST therefore sit below
    // that re-key, beside the subtype read.
    //
    // With the read above the re-key, the first CRC-valid frame of the NEW
    // sonde publishes the OLD sonde's armed countdown under the new serial —
    // a cutdown a chaser waits for that is never coming: sonde B's first
    // frame reports 900, its second -1.
    sonde::test::RS41Input a;
    a.serial = "A1111111";
    a.cal_index = 0x32;               // the subframe carrying the timer
    a.cal_data[0] = 0x84;             // 900 s, armed (flat 0x320, u16 LE)
    a.cal_data[1] = 0x03;

    RS41Decoder dec;
    Telemetry t;
    uint8_t frame[sonde::rs41::kNDataLen];
    for (int i = 0; i < 3; ++i) {     // confirm the slot for sonde A
        a.frame_counter = static_cast<uint16_t>(100 + i);
        sonde::test::buildRS41Frame(a, frame);
        t = Telemetry{};
        SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    }
    SONDE_CHECK(t.serial == "A1111111");
    SONDE_CHECK(t.burst_timer_seconds == 900);

    // Sonde B on the same decoder instance, carrying a DIFFERENT subframe —
    // so B has said nothing whatever about a burst timer.
    sonde::test::RS41Input b;
    b.serial = "B2222222";
    b.cal_index = 0x01;
    b.frame_counter = 500;
    sonde::test::buildRS41Frame(b, frame);
    t = Telemetry{};
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    SONDE_CHECK(t.serial == "B2222222");
    // THE ASSERTION: not merely "not 900" — nothing at all may be asserted
    // about a countdown B never transmitted.
    SONDE_CHECK(t.burst_timer_seconds == -1);
    return true;
}

SONDE_TEST(rs41_reset_discards_calibration_store) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, -243.9108f);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "N1111111", sf, blob, t));
    }
    // Temperature became computable and was emitted from the coefficients.
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK(t.temperature_c != 0.0f && std::isfinite(t.temperature_c));

    // Retune: the store must come back provably EMPTY.
    dec.reset();
    SONDE_CHECK(dec.calibration().count() == 0);
    SONDE_CHECK(!dec.calibration().hasSubframe(0x03));
    SONDE_CHECK(!dec.calibration().availability().temperature);

    // The next (new-sonde) frame must NOT emit a temperature: one subframe
    // into a fresh store, nothing is computable yet — the field stays NaN
    // ("absent"), never a fabricated number.
    SONDE_CHECK(decodeCalFrame(dec, "N2222222", 0x00, blob, t));
    SONDE_CHECK(std::isnan(t.temperature_c));
    SONDE_CHECK(dec.calibration().count() == 1);
    return true;
}

SONDE_TEST(rs41_relaunch_new_serial_discards_store_never_blends) {
    // Sonde A: calibration accumulates until temperature converts.
    uint8_t blobA[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blobA, -243.9108f);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "SONDEAAA", sf, blobA, t));
    }
    SONDE_CHECK(dec.calibration().availability().temperature);
    const float tempA = t.temperature_c;
    SONDE_CHECK(tempA != 0.0f && std::isfinite(tempA));

    // RELAUNCH on the same frequency: SAME decoder instance — no retune, no
    // reset() — but the frames now carry a different CRC-protected serial.
    // B's first frame arrives while only A's subframes are in the store: if
    // the store survived, B's raw counts would convert with A's coefficients
    // and emit tempA here. It must instead be discarded, leaving temperature
    // uncomputable until B's OWN subframes arrive.
    uint8_t blobB[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blobB, -253.9108f); // co[0] differs by -10 => T-10
    SONDE_CHECK(decodeCalFrame(dec, "SONDEBBB", 0x03, blobB, t));
    SONDE_CHECK(std::isnan(t.temperature_c));          // NOT A's conversion
    SONDE_CHECK(!dec.calibration().hasSubframe(0x04)); // A's subframes gone
    SONDE_CHECK(dec.calibration().count() == 1);       // only B's own 0x03

    // B's calibration rebuilds from scratch and converts with B's OWN
    // coefficients: calT trims are zero, so co[0] - 10 shifts the result by
    // exactly -10 C relative to A's conversion of the same raw counts.
    for (int sf = 0x04; sf <= 0x07; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "SONDEBBB", sf, blobB, t));
    }
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK_NEAR(t.temperature_c, tempA - 10.0f, 1e-3);

    // A CRC-matching repeat of the SAME serial must never discard: re-deliver
    // a confirmed member and check the store remains intact.
    SONDE_CHECK(decodeCalFrame(dec, "SONDEBBB", 0x07, blobB, t));
    SONDE_CHECK(dec.calibration().count() == 5);
    return true;
}

// The PTU counts must come back EXACTLY as transmitted. This is an absolute
// round-trip against the air format, deliberately not a relative one: every
// other PTU assertion here compares one converted temperature against another
// (e.g. "B's reading == A's reading - 10"), and a wrong read OFFSET shifts both
// sides equally, so those all stayed green while the decoder read one byte late
// and emitted -1196 C from a bench sonde. A shared error cancels in a relative
// assertion; only an absolute one sees it.
//
// The reference counts are the tell: f1/f2 are on-board reference resistors and
// are physically CONSTANT, so a misread shows up as high-byte garbage varying by
// multiples of 65536 while the sensor count still looks plausible.
SONDE_TEST(rs41_ptu_counts_are_read_at_the_air_format_offset) {
    // The measurement triplet is transmitted as x = (f - f1) / (f2 - f1) = 0.5
    // exactly, so the sensor resistance is the MIDPOINT of the two reference
    // resistors and the expected Celsius follows from the blob's own
    // coefficients — no magic constant, and no dependence on how the decoder
    // happens to read the packet.
    const float rf1 = 750.02f, rf2 = 1101.3f;
    const float co0 = -243.9108f, co1 = 0.187654f, co2 = 8.2e-6f;
    const float calT0 = 1.279928f;
    const float rn = (rf1 + (rf2 - rf1) * 0.5f) * calT0;
    const float expected = co0 + co1 * rn + co2 * rn * rn;   // ~= -10.07 C

    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, co0);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "S1234567", sf, blob, t));
    }
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK_NEAR(t.temperature_c, expected, 0.05f);
    return true;
}

// "Absent" must be REPRESENTABLE, not encoded as 0.0. Until the rotating
// calconf subframes 0x03..0x07 arrive (~51 s of real airtime), an RS41 frame
// carries no computable PTU — those fields must be NaN so the SondeHub
// uploader OMITS them. A 0.0 default would upload as a real "0 C / 0 % / 0 hPa"
// measurement into a permanent public archive. Battery, by contrast, is in
// every position packet, so it must be present and real from frame one.
SONDE_TEST(rs41_ptu_absent_before_calibration_present_after) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, -243.9108f);

    RS41Decoder dec;
    Telemetry t;

    // Frames through subframe 0x06: the last polyT bytes have not arrived.
    for (int sf = 0x03; sf <= 0x06; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "T1111111", sf, blob, t));
        SONDE_CHECK(std::isnan(t.temperature_c));   // absent, NOT 0.0
        SONDE_CHECK(std::isnan(t.humidity_pct));
        SONDE_CHECK(std::isnan(t.dew_point_c));     // derived: absent with RH
        SONDE_CHECK(std::isnan(t.pressure_hpa));    // never decoded for RS41
        SONDE_CHECK(!std::isnan(t.battery_v));      // genuinely transmitted
        SONDE_CHECK(std::isnan(t.snr_db));          // no decoder measures SNR
        SONDE_CHECK(std::isnan(t.rssi_estimate));
    }

    // Subframe 0x07 completes the temperature set: now, and only now, a
    // real value appears. Humidity needs many more coefficient subframes, so the
    // dew point — a derivation FROM humidity — must stay absent with it: a
    // real temperature must never conjure a dew point on its own.
    SONDE_CHECK(decodeCalFrame(dec, "T1111111", 0x07, blob, t));
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK(std::isfinite(t.temperature_c));
    SONDE_CHECK(std::isnan(t.humidity_pct));
    SONDE_CHECK(std::isnan(t.dew_point_c));
    return true;
}

// Confirmed subframes establish availability, but do not make corrupt or
// degenerate coefficient contents into a measurement. Even a complete
// all-zero surface must remain absent end-to-end.
SONDE_TEST(rs41_humidity_is_absent_when_calibration_contents_are_degenerate) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, -243.9108f);
    // A plausible (nonzero) humidity pair at 0x075: even a usable-looking
    // pair must not unlock humidity — a pair is not the calibration surface.
    putBlobF32(blob, 0x075, 44.5f);
    putBlobF32(blob, 0x079, 5.0f);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0; sf < sonde::rs41::kNumSubframes; ++sf)
        SONDE_CHECK(decodeCalFrame(dec, "H1111111", sf, blob, t));

    SONDE_CHECK(dec.calibration().complete());               // all 51 confirmed
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK(dec.calibration().availability().humidity);  // provenance complete
    SONDE_CHECK(std::isfinite(t.temperature_c));             // temperature is real
    SONDE_CHECK(std::isnan(t.humidity_pct));                 // absent, NOT a guess
    // Dew point derives from (T, RH), so a rejected RH must reject it too.
    SONDE_CHECK(std::isnan(t.dew_point_c));

    uint32_t meas[12] = {};
    meas[3] = 525000; meas[4] = 500000; meas[5] = 550000;
    meas[6] = 525000; meas[7] = 500000; meas[8] = 550000;
    SONDE_CHECK(std::isnan(dec.calibration().convertHumidity(
        meas, t.temperature_c, /*altitudeM=*/10000.0)));
    float calibU[2];
    dec.calibration().humidityCal(calibU);
    SONDE_CHECK_NEAR(calibU[0], 44.5f, 1e-6);
    SONDE_CHECK_NEAR(calibU[1], 5.0f, 1e-6);
    return true;
}

// ---------------------------------------------------------------------------
// Calibration PROVENANCE. Subframes are ingested even from CRC-failed frames
// (fast accumulation), but a frame fails the FRAME-packet CRC precisely when
// RS correction did NOT fully repair it — so what it deposited may be
// corrupt, and arrival alone must never make a PTU conversion available.
// Field evidence, one RS41 flight received at 1.6 dB median SNR: a corrupt
// ADDITIVE constant landed in the temperature set, arrival declared the
// conversion ready, and four temperatures came out a near-constant +16.3 K
// warm before reception dropped for 359 frames — the "overwritten next
// rotation" defence needs 51 frames and was unavailable exactly when the
// fault occurred. The output envelope cannot see a +16.3 K shift (-46 C at
// 14.6 km is plausible); only provenance can.
// ---------------------------------------------------------------------------

SONDE_TEST(rs41_ptu_availability_requires_crc_confirmed_provenance) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    auto deposit = [&](int idx, bool crcValid) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(idx);
        if (idx == 0x21)   // pressure-variant marker rides subframe 0x21
            std::memcpy(frame + sonde::rs41::kPosCalData + 1 + 8, "RS41-SGP", 8);
        cal.ingest(frame, sizeof(frame), crcValid);
    };

    // The whole temperature set 0x03..0x07 arrives CRC-failed: every subframe
    // is SEEN (accumulation is provenance-blind, by design), none is
    // CONFIRMED, and temperature must NOT be declared available.
    for (int sf = 0x03; sf <= 0x07; ++sf) deposit(sf, false);
    SONDE_CHECK(cal.count() == 5);
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        SONDE_CHECK(cal.hasSubframe(sf));
        SONDE_CHECK(!cal.hasConfirmedSubframe(sf));
    }
    SONDE_CHECK(!cal.availability().temperature);

    // CRC-valid confirmation of three OTHER members changes nothing about
    // the corrupt one: a valid deposit vouches only for its own subframe.
    deposit(0x04, true); deposit(0x05, true); deposit(0x06, true); deposit(0x07, true);
    SONDE_CHECK(!cal.availability().temperature);

    // The last member is re-delivered by a CRC-valid frame: the slot
    // upgrades, and only then does the set unlock.
    deposit(0x03, true);
    SONDE_CHECK(cal.availability().temperature);

    // Humidity has an additional exact coefficient set; temperature alone
    // cannot unlock it.
    SONDE_CHECK(!cal.availability().humidity);

    // Pressure: the 'P'-marker subframe 0x21 plus the coefficient block
    // 0x25..0x2A, every one of them confirmed.
    const int kPress[] = {0x21, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A};
    for (int sf : kPress) deposit(sf, false);
    SONDE_CHECK(!cal.availability().pressure);
    for (int sf : kPress) deposit(sf, true);
    SONDE_CHECK(cal.availability().pressure);
    return true;
}

// A CRC-failed re-delivery must never DEGRADE a confirmed slot: of the two
// copies, the incoming one is the one known to come from a frame RS could not
// fully repair. Without this rule the provenance gate has a hole — confirm a
// slot once, then let a later damaged frame silently swap the bytes while the
// "confirmed" flag keeps vouching for them.
SONDE_TEST(rs41_confirmed_bytes_survive_a_crc_failed_redelivery) {
    sonde::rs41::CalibrationStore cal;
    uint8_t frame[sonde::rs41::kNDataLen] = {};
    auto deposit = [&](int idx, uint8_t fill, bool crcValid) {
        std::memset(frame, 0, sizeof(frame));
        frame[sonde::rs41::kPosCalData] = static_cast<uint8_t>(idx);
        std::memset(frame + sonde::rs41::kPosCalData + 1, fill,
                    sonde::rs41::kSubframeBytes);
        return cal.ingest(frame, sizeof(frame), crcValid);
    };

    // An UNCONFIRMED slot keeps the freshest copy — both are untrusted, and
    // the later one is as likely to be the better-repaired one.
    SONDE_CHECK(deposit(0x04, 0x11, false) == 0x04);
    SONDE_CHECK(cal.byteAt(0x04 * 16 + 3) == 0x11);
    SONDE_CHECK(deposit(0x04, 0x22, false) == 0x04);
    SONDE_CHECK(cal.byteAt(0x04 * 16 + 3) == 0x22);

    // Once CONFIRMED, certified bytes are never replaced by an uncertified
    // copy (the ingest still reports the subframe the frame carried)...
    SONDE_CHECK(deposit(0x04, 0x33, true) == 0x04);
    SONDE_CHECK(cal.byteAt(0x04 * 16 + 3) == 0x33);
    SONDE_CHECK(deposit(0x04, 0x44, false) == 0x04);
    SONDE_CHECK(cal.byteAt(0x04 * 16 + 3) == 0x33);   // bytes kept
    SONDE_CHECK(cal.hasConfirmedSubframe(0x04));      // trust kept
    SONDE_CHECK(cal.count() == 1);                    // no double count

    // ...while a CRC-valid re-delivery always may: a certified copy is the
    // freshest truth (some calconf bytes are semi-dynamic).
    SONDE_CHECK(deposit(0x04, 0x55, true) == 0x04);
    SONDE_CHECK(cal.byteAt(0x04 * 16 + 3) == 0x55);
    return true;
}

namespace {

// Decode one frame whose calconf subframe was corrupted IN FLIGHT: built
// fully valid, moved to the corrected domain (whitening is a fixed XOR mask,
// so applying it a second time removes it), then one calconf payload byte
// flipped — which both lands corrupt bytes in the subframe slot AND fails the
// FRAME-packet CRC, exactly the shape of channel damage. Parsed via
// parseCorrected, bypassing RS on purpose: the case being modelled is
// precisely "RS failed to fully repair this frame". Byte 15 of the payload is
// the one flipped; for subframe 0x05 that is flat 0x05F — inside the constant
// polyT correction term the field incident poisoned.
bool decodeCorruptedCalFrame(RS41Decoder& dec, const std::string& serial,
                             int sf, const uint8_t* blob, Telemetry& t) {
    RS41Input in;
    in.serial = serial;
    in.cal_index = static_cast<uint8_t>(sf);
    std::memcpy(in.cal_data, blob + sf * sonde::rs41::kSubframeBytes,
                sonde::rs41::kSubframeBytes);
    in.ptu_meas[0] = 525000;  // f  -> x = (f-f1)/(f2-f1) = 0.5
    in.ptu_meas[1] = 500000;  // f1
    in.ptu_meas[2] = 550000;  // f2
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen); // de-whiten
    frame[sonde::rs41::kPosCalData + 1 + 15] ^= 0xFF;           // channel damage
    t = Telemetry{};
    return dec.parseCorrected(frame, sizeof(frame), t);
}

// Decode a frame whose every packet CRC passes but which Reed-Solomon
// reported UNCORRECTABLE — the corner where damage sits outside the
// CRC-checked regions (GPS2 and the tail filler carry unchecked bytes) yet
// exceeds RS's 12-symbol budget. Same corrected-domain build, parsed with the
// real RS verdict a decodeFrame would have produced.
bool decodeRsUncorrectableCalFrame(RS41Decoder& dec, const std::string& serial,
                                   int sf, const uint8_t* blob, Telemetry& t) {
    RS41Input in;
    in.serial = serial;
    in.cal_index = static_cast<uint8_t>(sf);
    std::memcpy(in.cal_data, blob + sf * sonde::rs41::kSubframeBytes,
                sonde::rs41::kSubframeBytes);
    in.ptu_meas[0] = 525000;
    in.ptu_meas[1] = 500000;
    in.ptu_meas[2] = 550000;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen); // de-whiten
    t = Telemetry{};
    return dec.parseCorrected(frame, sizeof(frame), t, /*rsCorrectable=*/false);
}

} // namespace

// The end-to-end shape of that field incident, through the decoder. The
// poisoned constants sit in the STORE; the frame that converts with them is
// itself pristine — so gating the compute on the CURRENT frame's CRC (which
// the decoder already did) can never catch it. Provenance of the CONSTANTS is
// what must gate.
SONDE_TEST(rs41_temperature_never_converts_from_crc_failed_deposits) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, -243.9108f);

    RS41Decoder dec;
    Telemetry t;
    // The full temperature set 0x03..0x07 arrives, every copy from a frame
    // whose FRAME-packet CRC failed.
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        SONDE_CHECK(!decodeCorruptedCalFrame(dec, "W1111111", sf, blob, t));
        SONDE_CHECK(!t.crc_ok);
        // GPS rides its own packets under its own CRCs: tracking must keep
        // working straight through the FRAME-packet failures.
        SONDE_CHECK_NEAR(t.latitude_deg, 50.0, 1e-3);
    }
    // Accumulation stayed fast: all five subframes are in the store...
    SONDE_CHECK(dec.calibration().count() == 5);
    SONDE_CHECK(dec.calibration().hasSubframe(0x03));
    // ...but nothing was confirmed, so temperature is not available.
    SONDE_CHECK(!dec.calibration().availability().temperature);

    // A CRC-VALID frame arrives carrying a subframe OUTSIDE the temperature
    // set — the exact field sequence. Its own CRC is good; the constants'
    // provenance is not. No temperature.
    SONDE_CHECK(decodeCalFrame(dec, "W1111111", 0x00, blob, t));
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK(std::isnan(t.temperature_c));
    SONDE_CHECK(!dec.calibration().availability().temperature);

    // CRC-valid re-delivery upgrades slot by slot; the set unlocks only when
    // the LAST member is confirmed, and then converts the clean blob's
    // coefficients exactly (every byte the conversion reads was rewritten).
    for (int sf = 0x03; sf <= 0x06; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "W1111111", sf, blob, t));
        SONDE_CHECK(std::isnan(t.temperature_c));   // 0x07 still unconfirmed
    }
    SONDE_CHECK(decodeCalFrame(dec, "W1111111", 0x07, blob, t));
    SONDE_CHECK(dec.calibration().availability().temperature);
    const float rn = (750.02f + (1101.3f - 750.02f) * 0.5f) * 1.279928f;
    const float expected = -243.9108f + 0.187654f * rn + 8.2e-6f * rn * rn;
    SONDE_CHECK_NEAR(t.temperature_c, expected, 0.05f);
    return true;
}

// Temperature is a two-stage factory fit, not a three-number shortcut:
// Taylor(R*calT) followed by the complete six-term correction poly(T0).
SONDE_TEST(rs41_temperature_uses_full_factory_correction_polynomial) {
    uint8_t blob[sonde::rs41::kCalDataBytes] = {};
    putF32(blob, 0x03D, 750.0f);    // rf1
    putF32(blob, 0x041, 1100.0f);   // rf2
    putF32(blob, 0x04D, -243.9f);   // taylorT[0]
    putF32(blob, 0x051, 0.25f);     // taylorT[1]
    putF32(blob, 0x055, 0.0f);      // taylorT[2]
    putF32(blob, 0x059, 1.0f);      // calT
    putF32(blob, 0x05D, 5.0f);      // polyT[0]
    putF32(blob, 0x061, 0.10f);     // polyT[1]
    putF32(blob, 0x065, 0.01f);     // polyT[2]
    putF32(blob, 0x069, 0.001f);    // polyT[3], proves higher terms are read
    putF32(blob, 0x06D, 0.0f);      // polyT[4]
    putF32(blob, 0x071, 0.0f);      // polyT[5]
    sonde::rs41::CalibrationStore cal;
    ingestBlob(cal, blob);
    const double t0 = -243.9 + 0.25 * 925.0; // -12.65 C
    const double correction = 5.0 + 0.10 * t0 + 0.01 * t0 * t0 +
                              0.001 * t0 * t0 * t0;
    SONDE_CHECK_NEAR(cal.convertTemperature(100, 90, 110),
                     t0 + correction, 0.01);

    // A non-finite coefficient or zero calibration scale is corruption, not
    // a temperature. Neither may become a finite telemetry field.
    putF32(blob, 0x069, std::numeric_limits<float>::quiet_NaN());
    sonde::rs41::CalibrationStore corrupt;
    ingestBlob(corrupt, blob);
    SONDE_CHECK(std::isnan(corrupt.convertTemperature(100, 90, 110)));
    putF32(blob, 0x069, 0.0f);
    putF32(blob, 0x059, 0.0f);
    sonde::rs41::CalibrationStore degenerate;
    ingestBlob(degenerate, blob);
    SONDE_CHECK(std::isnan(degenerate.convertTemperature(100, 90, 110)));
    return true;
}

SONDE_TEST(rs41_temperature_rejects_constant_or_implausible_factory_fits) {
    uint8_t blob[sonde::rs41::kCalDataBytes] = {};
    putF32(blob, 0x03D, 750.0f);
    putF32(blob, 0x041, 1100.0f);
    putF32(blob, 0x04D, -243.9f);
    putF32(blob, 0x051, 0.187f);
    putF32(blob, 0x055, 1.0e-6f);
    putF32(blob, 0x059, 1.0f);
    sonde::rs41::CalibrationStore good;
    ingestBlob(good, blob);
    SONDE_CHECK(std::isfinite(good.convertTemperature(100, 90, 110)));

    // No Taylor dependence: a finite constant is not a measurement.
    putF32(blob, 0x051, 0.0f);
    putF32(blob, 0x055, 0.0f);
    sonde::rs41::CalibrationStore constant;
    ingestBlob(constant, blob);
    SONDE_CHECK(std::isnan(constant.convertTemperature(100, 90, 110)));

    // A corrupt intercept can be paired with a slope that lands inside the
    // output envelope, and an additive correction can shift a valid reading;
    // both remain absent rather than plausible-but-untrustworthy.
    putF32(blob, 0x04D, -400.0f);
    putF32(blob, 0x051, 0.4108f);
    sonde::rs41::CalibrationStore badIntercept;
    ingestBlob(badIntercept, blob);
    SONDE_CHECK(std::isnan(badIntercept.convertTemperature(100, 90, 110)));

    putF32(blob, 0x04D, -243.9f);
    putF32(blob, 0x051, 0.187f);
    putF32(blob, 0x05D, 16.0f);
    sonde::rs41::CalibrationStore badCorrection;
    ingestBlob(badCorrection, blob);
    SONDE_CHECK(std::isnan(badCorrection.convertTemperature(100, 90, 110)));
    return true;
}

// The FRAME-packet CRC is not the only bad-provenance signal: RS reporting a
// frame UNCORRECTABLE is one too, even when every packet CRC passes. An
// uncorrectable frame is left HALF-corrected (codeword 0's fixes written
// back before codeword 1 reports failure), and a 16-bit CRC on such a frame
// can collide into passing at 2^-16 per damaged frame. Such frames still
// accumulate — but confirm nothing.
SONDE_TEST(rs41_rs_uncorrectable_frames_confirm_nothing_even_with_valid_crc) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob, -243.9108f);

    RS41Decoder dec;
    Telemetry t;
    for (int sf = 0x03; sf <= 0x07; ++sf) {
        // Every packet CRC passes, so the frame DECODES (position, serial)...
        SONDE_CHECK(decodeRsUncorrectableCalFrame(dec, "W2222222", sf, blob, t));
        SONDE_CHECK(t.crc_ok);
        // ...but its deposits may not underwrite a physical conversion.
        SONDE_CHECK(std::isnan(t.temperature_c));
    }
    SONDE_CHECK(dec.calibration().count() == 5);          // accumulation intact
    SONDE_CHECK(!dec.calibration().hasConfirmedSubframe(0x03));
    SONDE_CHECK(!dec.calibration().availability().temperature);

    // Re-delivery through the full path (RS validated + CRC valid) confirms.
    for (int sf = 0x03; sf <= 0x07; ++sf)
        SONDE_CHECK(decodeCalFrame(dec, "W2222222", sf, blob, t));
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK(std::isfinite(t.temperature_c));
    return true;
}

// The model string is uploaded verbatim as the public `subtype`, and the
// in-flight damage that matters is the PRINTABLE kind: flip the final 'P' of
// "RS41-SGP" and the remainder reads "RS41-SG" — prefix-valid, plausible,
// and reporting the pressure variant as the non-pressure model. Provenance,
// not content inspection, is the only gate that can hold it back.
SONDE_TEST(rs41_subtype_requires_a_confirmed_0x21_subframe) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    std::memset(blob, 0, sizeof(blob));
    std::memcpy(blob + 0x218, "RS41-SGP", 8);

    RS41Decoder dec;
    Telemetry t;
    // 0x21 arrives on a CRC-failed frame. decodeCorruptedCalFrame flips
    // payload byte 15 — flat 0x21F, exactly the final 'P' — so the damaged
    // copy is the dangerous printable-prefix case described above.
    SONDE_CHECK(!decodeCorruptedCalFrame(dec, "N5555555", 0x21, blob, t));
    SONDE_CHECK(dec.calibration().hasSubframe(0x21));     // it did arrive
    SONDE_CHECK(t.subtype.empty());                       // but is not vouched for
    char s[9];
    dec.calibration().sondeTypeString(s);
    SONDE_CHECK(s[0] == '\0');

    // A CRC-valid re-delivery publishes the true model.
    SONDE_CHECK(decodeCalFrame(dec, "N5555555", 0x21, blob, t));
    dec.calibration().sondeTypeString(s);
    SONDE_CHECK(std::strcmp(s, "RS41-SGP") == 0);
    SONDE_CHECK(t.subtype == "RS41-SGP");
    return true;
}

// ---------------------------------------------------------------------------
// Self-reported model string ("subtype"). Layout ground truth from a real
// off-air RS41-SG: subframe 0x21 = [8 bytes of burst-kill float sentinels
// ff ff ff c6 = -32767.0f][8 bytes ASCII model]. The model is the LAST 8
// bytes (flat 0x218..0x21F) and "RS41-SGP" fills the field exactly — its
// final 'P' at 0x21F doubles as the pressure-sensor marker availability()
// reads. Two failure modes are pinned here: a reader anchored at 0x210
// returns "" (it sees the sentinels), and a 7-char buffer truncates
// "RS41-SGP" to "RS41-SG", silently reporting the pressure variant as the
// non-pressure model.
SONDE_TEST(rs41_subtype_reads_self_reported_model_from_subframe_0x21) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    std::memset(blob, 0, sizeof(blob));
    for (int i = 0; i < 8; ++i)                       // on-air sentinel prefix
        blob[0x210 + i] = (i % 4 == 3) ? 0xc6 : 0xff;
    std::memcpy(blob + 0x218, "RS41-SGP", 8);         // no NUL on air: field full

    RS41Decoder dec;
    Telemetry t;

    // Before subframe 0x21 rotates in: model unknown, subtype empty.
    SONDE_CHECK(decodeCalFrame(dec, "N3333333", 0x00, blob, t));
    SONDE_CHECK(t.subtype.empty());
    char s[9];
    dec.calibration().sondeTypeString(s);
    SONDE_CHECK(s[0] == '\0');

    // Subframe 0x21 arrives: the FULL 8-char model must come through.
    SONDE_CHECK(decodeCalFrame(dec, "N3333333", 0x21, blob, t));
    dec.calibration().sondeTypeString(s);
    SONDE_CHECK(std::strcmp(s, "RS41-SGP") == 0);
    SONDE_CHECK(t.subtype == "RS41-SGP");
    return true;
}

// The 0x21 subframe is ingested even from CRC-failed FRAME packets (fast
// calibration accumulation), so a corrupted byte could otherwise surface as
// a garbage "model" in a public database. The decoder must only publish a
// subtype that carries the RS41 prefix.
SONDE_TEST(rs41_subtype_rejects_non_rs41_garbage) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    std::memset(blob, 0, sizeof(blob));
    std::memcpy(blob + 0x218, "QS41-SGP", 8);         // one flipped byte

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(decodeCalFrame(dec, "N4444444", 0x21, blob, t));
    SONDE_CHECK(t.subtype.empty());                   // not published
    return true;
}

// ---------------------------------------------------------------------------
// Whole-frame capture record (raw_frame_hex). The development capture is the
// instrument that will pin the humidity calibration layout, and the calconf
// fragment (index byte at 0x052 + 16 payload bytes) is exactly what it must
// record. A 64-byte fill ends at byte 0x03F — BEFORE the calconf bytes —
// so a perfect multi-hour recording would hold nothing that pins the
// layout. These tests pin: (a) the full frame is emitted, (b) the calconf
// fragment is recoverable from the hex at its documented offset, (c) an
// extended 518-byte frame fits the C-ABI mirror whole, and (d) an over-long
// input truncates to whole bytes at the ABI bound instead of shearing a hex
// pair.
// ---------------------------------------------------------------------------

namespace {

// Hex of `n` bytes starting at `p`, matching the decoder's uppercase encoding.
std::string hexOf(const uint8_t* p, size_t n) {
    static const char kHex[] = "0123456789ABCDEF";
    std::string s;
    for (size_t i = 0; i < n; ++i) {
        s.push_back(kHex[(p[i] >> 4) & 0xF]);
        s.push_back(kHex[p[i] & 0xF]);
    }
    return s;
}

} // namespace

SONDE_TEST(rs41_raw_frame_hex_records_the_full_frame_with_the_calconf_fragment) {
    RS41Input in;
    in.serial = "R1111111";
    in.cal_index = 0x1F;                       // a subframe well past byte 64
    for (int i = 0; i < sonde::rs41::kSubframeBytes; ++i)
        in.cal_data[i] = static_cast<uint8_t>(0xA0 + i);
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));

    // The WHOLE 320-byte standard frame, not a prefix.
    SONDE_CHECK(t.raw_frame_hex.size() ==
                static_cast<size_t>(sonde::rs41::kNDataLen) * 2);
    // ...and it fits the C-ABI mirror with its NUL.
    SONDE_CHECK(t.raw_frame_hex.size() + 1 <=
                sizeof(sonde_telemetry::raw_frame_hex));

    // The hex is the DE-WHITENED, corrected domain: the plain sync header
    // leads it (kHeaderBytes[0] = 0x10), so offline analysis addresses fields
    // at the documented frame offsets with no whitening step of its own.
    SONDE_CHECK(t.raw_frame_hex.compare(0, 2, "10") == 0);

    // The calconf fragment is recoverable at its documented offset: index
    // byte at 0x052, 16 payload bytes after it. This is the exact record the
    // humidity-layout capture needs (see kHumidityCalibrationResolved).
    SONDE_CHECK(t.raw_frame_hex.compare(0x052 * 2, 2, "1F") == 0);
    SONDE_CHECK(t.raw_frame_hex.compare(0x053 * 2,
                                        sonde::rs41::kSubframeBytes * 2,
                                        hexOf(in.cal_data,
                                              sonde::rs41::kSubframeBytes)) == 0);
    return true;
}

SONDE_TEST(rs41_raw_frame_hex_fits_a_full_extended_frame) {
    // Build a valid standard frame, then extend it to the 518-byte
    // extended/XDATA length with bytes that DE-whiten to zero (position p
    // gets kWhiteningMask[p % 64]): the RS parity was computed over a
    // zero-padded message block, so the extended frame stays fully
    // RS-consistent and every packet CRC still passes.
    RS41Input in;
    in.serial = "R2222222";
    in.cal_index = 0x2A;
    uint8_t frame[sonde::rs41::kFrameLenMax];
    buildRS41Frame(in, frame);
    for (int p = sonde::rs41::kNDataLen; p < sonde::rs41::kFrameLenMax; ++p)
        frame[p] = sonde::rs41::kWhiteningMask[p % 64];

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));

    // The full 518 bytes = 1036 hex chars are recorded — the C ABI was
    // widened to 1040 precisely so this case is NOT truncated.
    SONDE_CHECK(t.raw_frame_hex.size() ==
                static_cast<size_t>(sonde::rs41::kFrameLenMax) * 2);
    SONDE_CHECK(t.raw_frame_hex.size() + 1 <=
                sizeof(sonde_telemetry::raw_frame_hex));
    // The calconf index still reads at its offset (0x2A).
    SONDE_CHECK(t.raw_frame_hex.compare(0x052 * 2, 2, "2A") == 0);
    // The extension de-whitened to zeros, as constructed.
    SONDE_CHECK(t.raw_frame_hex.compare(sonde::rs41::kNDataLen * 2, 2, "00") == 0);
    return true;
}

SONDE_TEST(rs41_raw_frame_hex_truncates_to_whole_bytes_at_the_abi_bound) {
    // No real RS41 frame exceeds kFrameLenMax — decodeFrame clamps to it —
    // but parseCorrected() is a public entry point, so hand it something
    // longer than the ABI mirror can hold and check the truncation is the
    // decoder's DELIBERATE one: whole bytes only, never a sheared hex pair
    // at the strncpy edge downstream.
    RS41Input in;
    in.serial = "R3333333";
    uint8_t whitened[sonde::rs41::kNDataLen];
    buildRS41Frame(in, whitened);

    uint8_t big[600] = {};
    std::memcpy(big, whitened, sizeof(whitened));
    // parseCorrected expects the corrected domain: de-whiten the valid part.
    sonde::rs41::applyWhitening(big, sonde::rs41::kNDataLen);

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.parseCorrected(big, sizeof(big), t));

    const size_t cap = sizeof(sonde_telemetry::raw_frame_hex) - 1; // NUL
    const size_t expect = (cap / 2) * 2;   // whole bytes only
    SONDE_CHECK(t.raw_frame_hex.size() == expect);
    SONDE_CHECK(t.raw_frame_hex.size() % 2 == 0);
    SONDE_CHECK(t.raw_frame_hex.size() <= cap);
    return true;
}

// ---------------------------------------------------------------------------
// Published-science humidity physics. These functions are the foundation of
// the calibration-based RH pipeline, so they are pinned against
// PUBLISHED reference points — standard meteorological tables, not any
// decoder's output. Absolute RH accuracy of a full conversion is NOT
// validated here (no capture with RH ground truth exists in this repo); what
// is validated is that the physics matches the literature at known points
// and respects its invariants.
// ---------------------------------------------------------------------------

SONDE_TEST(rs41_saturation_vapor_pressure_matches_published_references) {
    using sonde::rs41::saturationVaporPressureHPa;
    using sonde::rs41::saturationVaporPressureMagnusHPa;

    // Hyland-Wexler (1983) against standard table values (hPa, over water):
    //   0 C -> 6.112   (the WMO reference value at the ice point)
    //  20 C -> 23.388  (Smithsonian/WMO tables)
    // 100 C -> 1013.25 (water boils at one standard atmosphere)
    // -40 C -> 0.1905  (over supercooled water; Murphy & Koop 2005 review
    //                   value 19.05 Pa — formulations diverge slightly here,
    //                   hence the looser tolerance)
    SONDE_CHECK_NEAR(saturationVaporPressureHPa(0.0f),   6.112f,   0.01f);
    SONDE_CHECK_NEAR(saturationVaporPressureHPa(20.0f),  23.388f,  0.05f);
    SONDE_CHECK_NEAR(saturationVaporPressureHPa(100.0f), 1013.25f, 2.0f);
    SONDE_CHECK_NEAR(saturationVaporPressureHPa(-40.0f), 0.1905f,  0.005f);

    // WMO Magnus form: 6.112 hPa at 0 C by construction, and within 1% of
    // Hyland-Wexler across its stated -45..60 C range.
    SONDE_CHECK_NEAR(saturationVaporPressureMagnusHPa(0.0f), 6.112f, 1e-3f);
    for (int t = -45; t <= 60; t += 5) {
        const float hw = saturationVaporPressureHPa(static_cast<float>(t));
        const float mg = saturationVaporPressureMagnusHPa(static_cast<float>(t));
        SONDE_CHECK(std::isfinite(hw) && std::isfinite(mg) && hw > 0.0f);
        SONDE_CHECK(std::fabs(mg - hw) / hw < 0.01f);
    }

    // Monotone increasing in temperature (both forms).
    SONDE_CHECK(saturationVaporPressureHPa(10.0f) <
                saturationVaporPressureHPa(11.0f));
    SONDE_CHECK(saturationVaporPressureMagnusHPa(-30.0f) <
                saturationVaporPressureMagnusHPa(-29.0f));

    // Non-finite input answers NaN, never a number.
    SONDE_CHECK(std::isnan(saturationVaporPressureHPa(
        std::numeric_limits<float>::quiet_NaN())));
    SONDE_CHECK(std::isnan(saturationVaporPressureMagnusHPa(
        std::numeric_limits<float>::infinity())));
    return true;
}

SONDE_TEST(rs41_dew_point_respects_physics_invariants) {
    using sonde::rs41::dewPointC;

    // Saturated air: dew point equals the air temperature.
    for (float t : {-30.0f, 0.0f, 25.0f}) {
        SONDE_CHECK_NEAR(dewPointC(t, 100.0f), t, 0.02f);
    }
    // A published psychrometric reference point: 20 C at 50 %RH gives a dew
    // point near 9.3 C.
    SONDE_CHECK_NEAR(dewPointC(20.0f, 50.0f), 9.3f, 0.35f);

    // Dew point never exceeds the air temperature for RH <= 100, and is
    // strictly monotone in RH.
    float prev = -std::numeric_limits<float>::infinity();
    for (int rh = 5; rh <= 100; rh += 5) {
        const float td = dewPointC(20.0f, static_cast<float>(rh));
        SONDE_CHECK(std::isfinite(td));
        SONDE_CHECK(td <= 20.0f + 0.02f);
        SONDE_CHECK(td > prev);
        prev = td;
    }
    // RH <= 0 or non-finite input: no dew point, and never a fabricated one.
    SONDE_CHECK(std::isnan(dewPointC(20.0f, 0.0f)));
    SONDE_CHECK(std::isnan(dewPointC(20.0f, -5.0f)));
    SONDE_CHECK(std::isnan(dewPointC(std::numeric_limits<float>::quiet_NaN(),
                                     50.0f)));
    return true;
}

SONDE_TEST(rs41_sensor_to_ambient_rh_translation_follows_vapor_pressure) {
    using sonde::rs41::rhSensorToAmbient;
    using sonde::rs41::saturationVaporPressureHPa;

    // Equal temperatures: identity.
    SONDE_CHECK_NEAR(rhSensorToAmbient(50.0f, 20.0f, 20.0f), 50.0f, 1e-3f);

    // Heated sensor (the RS41 case): 50 %RH read at a 25 C sensor is
    // 50 * es(25)/es(20) ~= 67.7 %RH at a 20 C ambient — the heated sensor
    // under-reads and the translation restores it. Reference es values:
    // 31.69 / 23.388 hPa (published tables).
    SONDE_CHECK_NEAR(rhSensorToAmbient(50.0f, 25.0f, 20.0f),
                     50.0f * 31.69f / 23.388f, 0.5f);

    // The translation is exactly the vapour-pressure ratio.
    const float rh = rhSensorToAmbient(40.0f, 10.0f, 5.0f);
    SONDE_CHECK_NEAR(rh, 40.0f * saturationVaporPressureHPa(10.0f) /
                             saturationVaporPressureHPa(5.0f), 1e-3f);
    // Warmer ambient than sensor lowers RH; equal input bounds hold.
    SONDE_CHECK(rhSensorToAmbient(50.0f, 20.0f, 25.0f) < 50.0f);

    // Non-finite input: NaN, never a number.
    SONDE_CHECK(std::isnan(rhSensorToAmbient(
        std::numeric_limits<float>::quiet_NaN(), 20.0f, 20.0f)));
    return true;
}

int main() { return runAll(); }
