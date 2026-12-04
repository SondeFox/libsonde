// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Raw measurement channel emission (sonde::Telemetry::raw_channels), the
// feed for offline temperature curve-fitting from dev captures. The
// properties pinned here are exactly the ones that would silently poison a
// captured dataset if they regressed:
//   1. RS41: the PTU triplet keys carry the RIGHT member of the measurement
//      triplet (a swapped therm/ref_offset mapping fits a garbage curve that
//      still LOOKS like data).
//   2. RS41: "press" only on a pressure-equipped unit; "cal_rf1"/"cal_rf2"/
//      "r_ohm" only once temperature calibration is genuinely available.
//      Absence is the honest state — regressing into fabrication is easy.
//   3. DFM: a channel rides ONLY with the frame whose CONF block measured
//      it — never carried forward. A stale carry-forward is invisible in the
//      values themselves, which is what makes it the dangerous bug class.
//   4. The emission cap holds, and decoders with nothing to say (M10/M20)
//      emit zero channels.

#include "test_harness.h"
#include "rs41_frame_builder.h"
#include "dfm_frame_builder.h"
#include "rs41_calibration.h"
#include "rs41_decoder.h"
#include "dfm_decoder.h"
#include "m10_decoder.h"

#include <sonde.h>

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

using namespace sonde::test;
using sonde::RS41Decoder;
using sonde::Telemetry;

// The C ABI mirror must stay the same shape as the native emitter, or the
// JNI copy truncates silently.
static_assert(Telemetry::kMaxRawChannels == SONDE_MAX_RAW_CHANNELS,
              "raw-channel caps must match across the C ABI");

namespace {

// Look a raw channel up by key; nullptr = absent (absence is meaningful and
// asserted as such below). Also verifies the key appears at most once — a
// duplicate would make the capture ambiguous.
const double* findRaw(const Telemetry& t, const char* name, bool* dup = nullptr) {
    const double* found = nullptr;
    for (int i = 0; i < t.raw_channel_count; ++i) {
        if (std::strcmp(t.raw_channels[i].name, name) == 0) {
            if (found != nullptr && dup != nullptr) *dup = true;
            found = &t.raw_channels[i].value;
        }
    }
    return found;
}

// ---- RS41 helpers (mirrors test_rs41_calibration.cpp) ----------------------

void putBlobF32(uint8_t* blob, int flat, float v) {
    std::memcpy(blob + flat, &v, sizeof(v));
}

// Reference resistors + factory R->T and correction polynomials at the offsets
// rs41_calibration.cpp reads. With the x = 0.5 measurement triplet below the
// conversion yields a finite in-envelope Celsius, so the decoder walks the
// whole conversion path (and derives r_ohm on the way).
constexpr float kRf1 = 750.02f;
constexpr float kRf2 = 1101.3f;
void fillTempCalibration(uint8_t blob[sonde::rs41::kCalDataBytes]) {
    std::memset(blob, 0, sonde::rs41::kCalDataBytes);
    putBlobF32(blob, 0x03D, kRf1);          // reference resistor 1 (ohm)
    putBlobF32(blob, 0x041, kRf2);          // reference resistor 2 (ohm)
    putBlobF32(blob, 0x04D, -243.9108f);    // taylorT[0]
    putBlobF32(blob, 0x051, 0.187654f);     // taylorT[1]
    putBlobF32(blob, 0x055, 8.2e-6f);       // taylorT[2]
    putBlobF32(blob, 0x059, 1.279928f);     // calT resistance scale
    // polyT[0..5] remain zero from memset; their final byte is in subframe 7.
}

// Distinct PTU counts, all different, so any swapped key mapping changes an
// asserted value (equal counts could mask a swap).
constexpr uint32_t kMeasTherm    = 525000;  // meas[0]: x = (f-f1)/(f2-f1) = 0.5
constexpr uint32_t kMeasRefOff   = 500000;  // meas[1]
constexpr uint32_t kMeasRefScale = 550000;  // meas[2]
constexpr uint32_t kMeasHumid    = 612345;  // meas[3]
constexpr uint32_t kMeasPress    = 333333;  // meas[9]

// Decode one frame for `serial` carrying calconf subframe `sf` of `blob`
// plus the fixed PTU measurement counts above.
bool decodeCalFrame(RS41Decoder& dec, const std::string& serial, int sf,
                    const uint8_t* blob, Telemetry& t) {
    RS41Input in;
    in.serial = serial;
    in.cal_index = static_cast<uint8_t>(sf);
    if (blob != nullptr) {
        std::memcpy(in.cal_data, blob + sf * sonde::rs41::kSubframeBytes,
                    sonde::rs41::kSubframeBytes);
    }
    in.ptu_meas[0] = kMeasTherm;
    in.ptu_meas[1] = kMeasRefOff;
    in.ptu_meas[2] = kMeasRefScale;
    in.ptu_meas[3] = kMeasHumid;
    in.ptu_meas[9] = kMeasPress;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    t = Telemetry{};
    return dec.decodeFrame(frame, sizeof(frame), t);
}

// ---- DFM helpers -----------------------------------------------------------

// CONF block carrying one analog measurement: nibble 0 = channel id,
// nibbles 1..6 = 24-bit payload (1 exponent nibble + 5 mantissa nibbles;
// value = mantissa / 2^exponent — see dfm_decoder.cpp handleConf).
void fillConfAnalog(uint8_t nib[7], uint8_t ch, uint32_t payload24) {
    nib[0] = ch;
    for (int i = 0; i < 6; ++i)
        nib[1 + i] = uint8_t((payload24 >> (20 - 4 * i)) & 0xF);
}

// Build and decode one DFM frame with the given CONF block and inert DAT
// channels (ch 15 carries nothing).
bool decodeDfmConf(sonde::DFMDecoder& dec, const uint8_t conf[7],
                   Telemetry& t) {
    uint8_t dat1[13], dat2[13], bits[280];
    fillDat(dat1, 0, 0, 15);
    fillDat(dat2, 0, 0, 15);
    buildDfmFrame(bits, conf, dat1, dat2);
    t = Telemetry{};
    return dec.decodeBits(bits, 280, t);
}

// ---- M10/M20 helpers (mirrors test_other_sondes.cpp) -----------------------

void putBE16(std::vector<uint8_t>& f, size_t off, uint16_t v) {
    f[off] = uint8_t(v >> 8);
    f[off + 1] = uint8_t(v & 0xFF);
}
void putBE24(std::vector<uint8_t>& f, size_t off, uint32_t v) {
    f[off] = uint8_t((v >> 16) & 0xFF);
    f[off + 1] = uint8_t((v >> 8) & 0xFF);
    f[off + 2] = uint8_t(v & 0xFF);
}
void putBE32(std::vector<uint8_t>& f, size_t off, uint32_t v) {
    f[off] = uint8_t(v >> 24);
    f[off + 1] = uint8_t((v >> 16) & 0xFF);
    f[off + 2] = uint8_t((v >> 8) & 0xFF);
    f[off + 3] = uint8_t(v & 0xFF);
}
void storeCheck(std::vector<uint8_t>& f) {
    const uint16_t cs = sonde::M10Decoder::checkM10(f.data(), int(f.size()) - 2);
    f[f.size() - 2] = uint8_t(cs >> 8);
    f[f.size() - 1] = uint8_t(cs & 0xFF);
}

// 101-byte type-0x9F M10 frame with a valid fix and trailing checksum.
std::vector<uint8_t> buildM10Frame() {
    std::vector<uint8_t> f(101, 0);
    f[0] = 0x64;
    f[1] = 0x9F;
    putBE16(f, 0x04, uint16_t(int16_t(200)));
    putBE16(f, 0x06, uint16_t(int16_t(-400)));
    putBE16(f, 0x08, uint16_t(int16_t(100)));
    putBE32(f, 0x0A, 345600000u);
    putBE32(f, 0x0E, uint32_t(int32_t(std::llround(48.0 * 4294967296.0 / 360.0))));
    putBE32(f, 0x12, uint32_t(int32_t(std::llround(11.0 * 4294967296.0 / 360.0))));
    putBE32(f, 0x16, uint32_t(int32_t(std::llround(5000.0 * 1000.0))));
    f[0x1E] = 7;
    f[0x1F] = 18;
    putBE16(f, 0x20, 2300);
    const uint8_t sn[5] = {0x12, 0x34, 0x56, 0x78, 0x9A};
    std::memcpy(&f[0x5D], sn, 5);
    f[0x62] = 42;
    storeCheck(f);
    return f;
}

// 70-byte M20 frame with a valid fix and trailing checksum.
std::vector<uint8_t> buildM20Frame() {
    std::vector<uint8_t> f(70, 0);
    f[0] = 0x45;
    f[1] = 0x20;
    putBE24(f, 0x08, uint32_t(std::llround(3000.0 * 100.0)));
    putBE16(f, 0x0B, uint16_t(int16_t(150)));
    putBE16(f, 0x0D, uint16_t(int16_t(-250)));
    putBE24(f, 0x0F, 345600u);
    f[0x12] = 0x12; f[0x13] = 0x34; f[0x14] = 0x56;
    f[0x15] = 7;
    putBE16(f, 0x18, uint16_t(int16_t(80)));
    putBE32(f, 0x1C, uint32_t(int32_t(std::llround(-33.5 * 1e6))));
    putBE32(f, 0x20, uint32_t(int32_t(std::llround(151.25 * 1e6))));
    putBE16(f, 0x26, 2300);
    storeCheck(f);
    return f;
}

} // namespace

// ---------------------------------------------------------------------------
// Property 1: RS41 raw triplet keys carry the right measurement values.
// ---------------------------------------------------------------------------

// Every key's VALUE is compared against the count the frame was built with,
// and all four counts are distinct, so any swapped mapping (the classic
// therm/ref_offset transposition) fails on the value, not just on presence.
// A fresh decoder has NO calibration, so this frame must also carry exactly
// these four channels and nothing else — no cal constants, no r_ohm, no
// pressure — pinning the "absent until real" half of property 2.
SONDE_TEST(rs41_raw_triplet_values_match_the_frame_ptu_counts) {
    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(decodeCalFrame(dec, "R1111111", 0x00, nullptr, t));
    SONDE_CHECK(t.crc_ok);

    SONDE_CHECK(t.raw_channel_count == 4);
    bool dup = false;
    const double* therm  = findRaw(t, "therm", &dup);
    const double* refOff = findRaw(t, "ref_offset", &dup);
    const double* refSc  = findRaw(t, "ref_scale", &dup);
    const double* humid  = findRaw(t, "humid", &dup);
    SONDE_CHECK(!dup);
    SONDE_CHECK(therm  != nullptr && *therm  == double(kMeasTherm));
    SONDE_CHECK(refOff != nullptr && *refOff == double(kMeasRefOff));
    SONDE_CHECK(refSc  != nullptr && *refSc  == double(kMeasRefScale));
    SONDE_CHECK(humid  != nullptr && *humid  == double(kMeasHumid));

    // No calibration has arrived and this is not a pressure unit: emitting
    // any of these here would be fabrication, not measurement.
    SONDE_CHECK(findRaw(t, "press") == nullptr);
    SONDE_CHECK(findRaw(t, "cal_rf1") == nullptr);
    SONDE_CHECK(findRaw(t, "cal_rf2") == nullptr);
    SONDE_CHECK(findRaw(t, "r_ohm") == nullptr);
    return true;
}

// ---------------------------------------------------------------------------
// Property 2: RS41 conditional channels appear only when they are real.
// ---------------------------------------------------------------------------

// cal_rf1/cal_rf2/r_ohm must stay absent while the temperature calibration
// set (subframes 0x03..0x07) is still incomplete, then appear with the
// values the conversion actually used: the two reference-resistor floats
// from the blob and the interpolated sensor resistance (x = 0.5 puts it at
// the exact midpoint of rf1/rf2).
SONDE_TEST(rs41_cal_constants_and_r_ohm_appear_only_with_calibration) {
    uint8_t blob[sonde::rs41::kCalDataBytes];
    fillTempCalibration(blob);

    RS41Decoder dec;
    Telemetry t;

    // Subframes 0x03..0x06: calibration incomplete, constants absent even
    // though rf1/rf2 bytes are already IN the store's blob.
    for (int sf = 0x03; sf <= 0x06; ++sf) {
        SONDE_CHECK(decodeCalFrame(dec, "R2222222", sf, blob, t));
        SONDE_CHECK(findRaw(t, "cal_rf1") == nullptr);
        SONDE_CHECK(findRaw(t, "cal_rf2") == nullptr);
        SONDE_CHECK(findRaw(t, "r_ohm") == nullptr);
        SONDE_CHECK(t.raw_channel_count == 4);   // just the raw triplet + humid
    }

    // Subframe 0x07 completes the set: constants + derived resistance appear.
    SONDE_CHECK(decodeCalFrame(dec, "R2222222", 0x07, blob, t));
    SONDE_CHECK(dec.calibration().availability().temperature);
    SONDE_CHECK(std::isfinite(t.temperature_c));  // the conversion really ran
    SONDE_CHECK(t.raw_channel_count == 7);
    const double* rf1 = findRaw(t, "cal_rf1");
    const double* rf2 = findRaw(t, "cal_rf2");
    const double* rOhm = findRaw(t, "r_ohm");
    SONDE_CHECK(rf1 != nullptr && *rf1 == double(kRf1));
    SONDE_CHECK(rf2 != nullptr && *rf2 == double(kRf2));
    SONDE_CHECK(rOhm != nullptr);
    SONDE_CHECK_NEAR(*rOhm, double(kRf1) + (double(kRf2) - double(kRf1)) * 0.5,
                     1e-3);
    // Still not a pressure unit.
    SONDE_CHECK(findRaw(t, "press") == nullptr);
    return true;
}

// "press" requires the pressure-equipped variant: the 'P' marker byte in
// subframe 0x21 (flat 0x21F, the last char of "RS41-SGP") AND the pressure
// coefficient subframes 0x25..0x2A. A non-P model with the same coefficient
// subframes present must NOT emit it.
SONDE_TEST(rs41_press_appears_only_on_a_pressure_equipped_unit) {
    const int kPressSubframes[] = {0x21, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A};

    // Pressure-equipped unit: "RS41-SGP" fills the model field, final 'P' at
    // 0x21F is the marker availability() reads.
    {
        uint8_t blob[sonde::rs41::kCalDataBytes];
        std::memset(blob, 0, sizeof(blob));
        std::memcpy(blob + 0x218, "RS41-SGP", 8);
        RS41Decoder dec;
        Telemetry t;
        for (int sf : kPressSubframes)
            SONDE_CHECK(decodeCalFrame(dec, "P1111111", sf, blob, t));
        SONDE_CHECK(dec.calibration().availability().pressure);
        const double* press = findRaw(t, "press");
        SONDE_CHECK(press != nullptr && *press == double(kMeasPress));
    }

    // Same subframes, non-P model ("RS41-SG": no 'P' at 0x21F): the pressure
    // field bytes in the PTU packet are NOT a measurement on this unit.
    {
        uint8_t blob[sonde::rs41::kCalDataBytes];
        std::memset(blob, 0, sizeof(blob));
        std::memcpy(blob + 0x218, "RS41-SG", 7);
        RS41Decoder dec;
        Telemetry t;
        for (int sf : kPressSubframes)
            SONDE_CHECK(decodeCalFrame(dec, "P2222222", sf, blob, t));
        SONDE_CHECK(!dec.calibration().availability().pressure);
        SONDE_CHECK(findRaw(t, "press") == nullptr);
        SONDE_CHECK(t.raw_channel_count == 4);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Property 3: DFM channels ride only with the frame that measured them.
// ---------------------------------------------------------------------------

// Payload encoding: exponent nibble + 5 mantissa nibbles, value =
// mantissa / 2^exponent. Values chosen distinct and exactly representable.
constexpr uint32_t kDfmThermPayload = (4u << 20) | 102400u; // 102400/16 = 6400
constexpr uint32_t kDfmRefOffPayload = 800u;                // 800/1  = 800
constexpr uint32_t kDfmRefScalePayload = 1600u;             // 1600/1 = 1600

// The critical anti-carry-forward pin. One CONF analog channel arrives per
// frame; the accumulator holds all three across frames for the temperature
// ratio — but the RAW channel list must contain only what THIS frame
// measured. A regression here is invisible in the values (the stale count is
// a perfectly plausible number), so absence is asserted frame by frame.
SONDE_TEST(dfm_raw_channel_rides_only_with_the_frame_that_measured_it) {
    sonde::DFMDecoder dec;
    uint8_t conf[7];
    Telemetry t;

    // Null channel 9 first: identifies the corroborated DFM17-layout
    // generation (serial channel nul+1 = 0xA) so the r_ohm arm below is
    // reachable. Carries no analog measurement.
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    SONDE_CHECK(decodeDfmConf(dec, nulConf, t));
    SONDE_CHECK(t.raw_channel_count == 0);

    // Frame 1: thermistor count (ch 0) only.
    fillConfAnalog(conf, 0, kDfmThermPayload);
    SONDE_CHECK(decodeDfmConf(dec, conf, t));
    SONDE_CHECK(t.raw_channel_count == 1);
    const double* therm = findRaw(t, "therm");
    SONDE_CHECK(therm != nullptr && *therm == 6400.0);

    // Frame 2: offset reference (ch 3). therm was measured LAST frame, not
    // this one — it must be gone.
    fillConfAnalog(conf, 3, kDfmRefOffPayload);
    SONDE_CHECK(decodeDfmConf(dec, conf, t));
    SONDE_CHECK(findRaw(t, "therm") == nullptr);         // no stale carry-forward
    SONDE_CHECK(t.raw_channel_count == 1);
    const double* refOff = findRaw(t, "ref_offset");
    SONDE_CHECK(refOff != nullptr && *refOff == 800.0);

    // Frame 3: scale reference (ch 4). All three ratio inputs are now in the
    // accumulator, so the derived resistance + the two fitted constants ride
    // along — legitimately, because ch 4 is one of the ratio's inputs and was
    // measured by THIS frame. r = (6400 - 800) / 1600 * kThermScaleOhms.
    fillConfAnalog(conf, 4, kDfmRefScalePayload);
    SONDE_CHECK(decodeDfmConf(dec, conf, t));
    SONDE_CHECK(findRaw(t, "therm") == nullptr);
    SONDE_CHECK(findRaw(t, "ref_offset") == nullptr);
    const double* refSc = findRaw(t, "ref_scale");
    SONDE_CHECK(refSc != nullptr && *refSc == 1600.0);
    const double* rOhm = findRaw(t, "r_ohm");
    SONDE_CHECK(rOhm != nullptr);
    SONDE_CHECK_NEAR(*rOhm, (6400.0 - 800.0) / 1600.0 * 332000.0, 1e-6);
    SONDE_CHECK(findRaw(t, "cal_scale_ohm") != nullptr);
    // No cal_shunt_ohm: the conversion applies no shunt term, and a capture
    // carrying a constant the conversion does not apply would let an offline
    // refit silently model a correction that is not in the data.
    SONDE_CHECK(findRaw(t, "cal_shunt_ohm") == nullptr);
    SONDE_CHECK(t.raw_channel_count == 3);

    // Frame 4: analog ch 1 (deliberately unnamed — not the air thermistor).
    // The accumulator still holds all three ratio inputs, so a lazy r_ohm
    // emission here would be built ENTIRELY from stale counts. Nothing may
    // ride out.
    fillConfAnalog(conf, 1, 1234u);
    SONDE_CHECK(decodeDfmConf(dec, conf, t));
    SONDE_CHECK(t.raw_channel_count == 0);
    return true;
}

// ---------------------------------------------------------------------------
// Property 4: emission cap + silent decoders emit zero.
// ---------------------------------------------------------------------------

SONDE_TEST(raw_channel_count_never_exceeds_the_cap) {
    Telemetry t;
    for (int i = 0; i < 3 * Telemetry::kMaxRawChannels; ++i)
        t.addRawChannel("overflow_probe", double(i));
    SONDE_CHECK(t.raw_channel_count == Telemetry::kMaxRawChannels);
    SONDE_CHECK(t.raw_channel_count <= SONDE_MAX_RAW_CHANNELS);
    // The entries that fit are intact (the drop is silent, not corrupting).
    for (int i = 0; i < Telemetry::kMaxRawChannels; ++i) {
        SONDE_CHECK(std::strcmp(t.raw_channels[i].name, "overflow_probe") == 0);
        SONDE_CHECK(t.raw_channels[i].value == double(i));
    }
    // An over-long key is truncated to fit its fixed field, never overflowed.
    Telemetry t2;
    t2.addRawChannel("a_key_far_longer_than_the_fixed_24_byte_field", 1.0);
    SONDE_CHECK(std::strlen(t2.raw_channels[0].name) ==
                sizeof(t2.raw_channels[0].name) - 1);
    return true;
}

// M10 and M20 expose no raw measurement channels: a fully decoded,
// checksum-valid frame must carry zero — not a fabricated placeholder.
SONDE_TEST(m10_and_m20_emit_zero_raw_channels) {
    {
        auto f = buildM10Frame();
        sonde::M10Decoder dec;
        Telemetry t;
        SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
        SONDE_CHECK(t.type == sonde::Type::M10);
        SONDE_CHECK(t.raw_channel_count == 0);
    }
    {
        auto f = buildM20Frame();
        sonde::M10Decoder dec;
        Telemetry t;
        SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
        SONDE_CHECK(t.type == sonde::Type::M20);
        SONDE_CHECK(t.raw_channel_count == 0);
    }
    return true;
}

int main() { return runAll(); }
