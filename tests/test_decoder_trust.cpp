// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Decoder trust gates (SONDE_DECODER_TRUST_GATES, numeric_profile.h): the
// false-serial / false-field defects reproduced as deterministic vectors.
// Built against both profiles; each test asserts the gated behaviour where
// the gates are on and documents the ungated behaviour where they are off
// (the reference profile, whose output must stay byte-identical).

#include "test_harness.h"

#include "dfm_decoder.h"
#include "dfm_frame_builder.h"
#include "dfm_quality_scene.h"
#include "numeric_profile.h"
#include "pipeline.h"
#include "rs41_decoder.h"
#include "rs41_frame_builder.h"

#include "civil_time.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using namespace sonde;
using namespace sonde::test;

namespace {

// ---------------------------------------------------------------------------
// RS41: FRAME-CRC-only frames.
// ---------------------------------------------------------------------------

// A frame exactly as it comes off the air, then damaged in the GPS region
// (both interleaved RS codewords get 20 byte errors, so RS fails and the
// GPS1/GPS2 CRCs fail) while the FRAME packet stays intact: the shape of
// the forced-96k sweep frame ("[12+4=67", RS failed, FRAME CRC passed).
void rs41FrameOnly(const std::string& serial, uint16_t fc, uint8_t out[rs41::kNDataLen]) {
    RS41Input in;
    in.serial = serial;
    in.frame_counter = fc;
    buildRS41Frame(in, out);
    for (int i = rs41::kPosGPS1; i < rs41::kPosGPS1 + 40; ++i) out[i] ^= 0x5A;
}

void rs41Clean(const std::string& serial, uint16_t fc, uint8_t out[rs41::kNDataLen]) {
    RS41Input in;
    in.serial = serial;
    in.frame_counter = fc;
    buildRS41Frame(in, out);
}

SONDE_TEST(rs41_frame_only_vector_is_rs_failed_frame_crc_ok) {
    uint8_t f[rs41::kNDataLen];
    rs41FrameOnly("[12+4=67", 998, f);
    RS41Decoder dec;
    const RS41FrameQuality q = dec.inspectFrame(f, sizeof f);
    SONDE_CHECK(!q.rs_correctable);
    SONDE_CHECK(q.frame_crc_ok);
    SONDE_CHECK(!q.gps1_crc_ok && !q.positionEpochComplete());
    return true;
}

SONDE_TEST(rs41_lone_frame_crc_identity_is_withheld) {
    uint8_t f[rs41::kNDataLen];
    rs41FrameOnly("[12+4=67", 998, f);
    RS41Decoder dec;
    Telemetry t;
    const bool ok = dec.decodeFrame(f, sizeof f, t);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!ok);
    SONDE_CHECK(!t.crc_ok);
    SONDE_CHECK(!t.serial_confirmed);
#else
    // Ungated behaviour (reference profile): the forged
    // identity is published as confirmed.
    SONDE_CHECK(ok && t.crc_ok && t.serial_confirmed && t.serial == "[12+4=67");
#endif
    return true;
}

SONDE_TEST(rs41_frame_only_of_known_serial_is_kept) {
    uint8_t f[rs41::kNDataLen];
    RS41Decoder dec;
    Telemetry t;
    rs41Clean("S1234567", 1000, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t) && t.serial_confirmed);
    rs41FrameOnly("S1234567", 1001, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t));
    SONDE_CHECK(t.crc_ok && t.serial_confirmed && t.serial == "S1234567");
    SONDE_CHECK(t.frame_counter == 1001);
    SONDE_CHECK(!t.position_epoch_complete);
    return true;
}

SONDE_TEST(rs41_forged_serial_after_known_one_is_withheld) {
    uint8_t f[rs41::kNDataLen];
    RS41Decoder dec;
    Telemetry t;
    rs41Clean("S1234567", 1000, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t));
    rs41FrameOnly("[12+4=67", 998, f);
    const bool ok = dec.decodeFrame(f, sizeof f, t);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!ok && !t.crc_ok);
    // ... and the known serial still passes afterwards.
    rs41FrameOnly("S1234567", 1002, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t) && t.serial_confirmed);
#else
    SONDE_CHECK(ok && t.serial_confirmed);
#endif
    return true;
}

SONDE_TEST(rs41_two_frame_only_sightings_corroborate) {
    // A new sonde heard only at marginal SNR (RS never succeeds): the second
    // FRAME-only frame naming the same serial corroborates the first.
    uint8_t f[rs41::kNDataLen];
    RS41Decoder dec;
    Telemetry t;
    rs41FrameOnly("T7654321", 10, f);
    const bool first = dec.decodeFrame(f, sizeof f, t);
    rs41FrameOnly("T7654321", 11, f);
    const bool second = dec.decodeFrame(f, sizeof f, t);
    SONDE_CHECK(second && t.serial_confirmed && t.serial == "T7654321");
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!first);
#else
    SONDE_CHECK(first);
#endif
    // Interleaved different serials never corroborate each other.
    RS41Decoder dec2;
    rs41FrameOnly("A0000001", 1, f);
    dec2.decodeFrame(f, sizeof f, t);
    rs41FrameOnly("B0000002", 2, f);
    const bool other = dec2.decodeFrame(f, sizeof f, t);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!other);
#else
    SONDE_CHECK(other);
#endif
    return true;
}

SONDE_TEST(rs41_withheld_frame_does_not_rekey_calibration) {
    uint8_t f[rs41::kNDataLen];
    RS41Decoder dec;
    Telemetry t;
    RS41Input in;
    in.serial = "S1234567";
    in.frame_counter = 1000;
    in.cal_index = 0x21;
    std::memcpy(in.cal_data, "RS41-SG\0\0\0\0\0\0\0\0", 16);
    buildRS41Frame(in, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t));
    SONDE_CHECK(dec.calibration().hasConfirmedSubframe(0x21));
    rs41FrameOnly("[12+4=67", 998, f);
    dec.decodeFrame(f, sizeof f, t);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(dec.calibration().hasConfirmedSubframe(0x21));
#else
    // Ungated: the forged identity re-keys (discards) the store.
    SONDE_CHECK(!dec.calibration().hasConfirmedSubframe(0x21));
#endif
    return true;
}

SONDE_TEST(rs41_reset_forgets_trusted_serial) {
    uint8_t f[rs41::kNDataLen];
    RS41Decoder dec;
    Telemetry t;
    rs41Clean("S1234567", 1000, f);
    SONDE_CHECK(dec.decodeFrame(f, sizeof f, t));
    dec.reset();
    rs41FrameOnly("S1234567", 1001, f);
    const bool ok = dec.decodeFrame(f, sizeof f, t);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!ok); // a retune starts from no trusted identity
#else
    SONDE_CHECK(ok);
#endif
    return true;
}

// ---------------------------------------------------------------------------
// DFM: FEC miscorrections. A Hamming(8,4) codeword with 3 bit
// errors decodes to a wrong nibble while counting as ONE correction.
// ---------------------------------------------------------------------------

constexpr int kConfStart = 16, kConfW = 7, kDat1Start = 72, kDatW = 13;

// Flip the bits of codeword `c` of the block at `start` (width `w`) selected
// by `mask` (bit b = codeword bit b; bits 0..3 data, 4..7 parity).
void flipCodeword(uint8_t* bits, int start, int w, int c, unsigned mask) {
    for (int b = 0; b < 8; ++b) {
        if (mask & (1u << b)) bits[start + b * w + c] ^= 1u;
    }
}
// Three data bits of one codeword: miscorrected into nibble ^ 0xE.
constexpr unsigned kMiscorrect = 0x7;

struct DfmFeed {
    DFMDecoder dec;
    Telemetry t;
    uint8_t bits[280];
    uint8_t conf[7] = {9, 0, 0, 0, 0, 0, 0};
    uint8_t d1[13], d2[13];
    DfmFeed() {
        fillDat(d1, 0, 0, 0);
        fillDat(d2, 0, 0, 0);
    }
    // Build, optionally damage, stamp (slot >= 0) and decode one frame.
    bool push(int64_t slot, void (*damage)(uint8_t*) = nullptr) {
        buildDfmFrame(bits, conf, d1, d2);
        if (damage) damage(bits);
        if (slot >= 0) dec.noteFrameSlot(slot);
        t = Telemetry{};
        return dec.decodeBits(bits, 280, t);
    }
};

// Five correctable single-bit errors in DAT1: CONF clean, frame total 5.
void fiveDatErrors(uint8_t* b) {
    for (int c = 0; c < 5; ++c) flipCodeword(b, kDat1Start, kDatW, c, 0x1);
}
void miscorrectHalfNibble(uint8_t* b) { flipCodeword(b, kConfStart, kConfW, 2, kMiscorrect); }

constexpr uint16_t kHi = 0x017E, kLo = 0x28FC; // 25045244

SONDE_TEST(dfm_vector_miscorrects_with_one_correction) {
    uint8_t bits[280];
    uint8_t conf[7], d[13];
    fillConfSerialHalf(conf, 0xA, kHi, 0);
    fillDat(d, 0, 0, 0);
    buildDfmFrame(bits, conf, d, d);
    miscorrectHalfNibble(bits);
    DFMDecoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeBits(bits, 280, t)); // accepted: 1 correction only
    return true;
}

SONDE_TEST(dfm_miscorrected_half_never_names_the_sonde) {
    DfmFeed f;
    int64_t s = 0;
    SONDE_CHECK(f.push(s++)); // idle slot 9 -> serial slot 0xA
    fillConfSerialHalf(f.conf, 0xA, kHi, 0);
    SONDE_CHECK(f.push(s++, miscorrectHalfNibble));
    fillConfSerialHalf(f.conf, 0xA, kLo, 1);
    SONDE_CHECK(f.push(s++));
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(f.t.serial.empty()); // hidden until repeated
    fillConfSerialHalf(f.conf, 0xA, kHi, 0);
    SONDE_CHECK(f.push(s++));
    fillConfSerialHalf(f.conf, 0xA, kLo, 1);
    SONDE_CHECK(f.push(s++));
    SONDE_CHECK(f.t.serial == "25045244" && !f.t.serial_confirmed);
#else
    // Ungated: the forged value is published (unconfirmed).
    SONDE_CHECK(!f.t.serial.empty() && f.t.serial != "25045244");
#endif
    return true;
}

SONDE_TEST(dfm_repeated_untrusted_assembly_confirms) {
    DfmFeed f;
    int64_t s = 0;
    SONDE_CHECK(f.push(s++));
    for (int round = 0; round < 2; ++round) {
        fillConfSerialHalf(f.conf, 0xA, kHi, 0);
        SONDE_CHECK(f.push(s++, fiveDatErrors));
        fillConfSerialHalf(f.conf, 0xA, kLo, 1);
        SONDE_CHECK(f.push(s++, fiveDatErrors));
#if SONDE_DECODER_TRUST_GATES
        if (round == 0) SONDE_CHECK(f.t.serial.empty());
#else
        if (round == 0) SONDE_CHECK(f.t.serial == "25045244" && !f.t.serial_confirmed);
#endif
    }
    SONDE_CHECK(f.t.serial == "25045244" && f.t.serial_confirmed);
    return true;
}

SONDE_TEST(dfm_untrusted_disagreeing_assembly_keeps_identity) {
    DfmFeed f;
    int64_t s = 0;
    SONDE_CHECK(f.push(s++));
    for (int round = 0; round < 2; ++round) {
        fillConfSerialHalf(f.conf, 0xA, kHi, 0);
        SONDE_CHECK(f.push(s++));
        fillConfSerialHalf(f.conf, 0xA, kLo, 1);
        SONDE_CHECK(f.push(s++));
    }
    SONDE_CHECK(f.t.serial == "25045244" && f.t.serial_confirmed);
    // An untrusted assembly of another value (frame total 5 corrections).
    fillConfSerialHalf(f.conf, 0xA, 0x0123, 0);
    SONDE_CHECK(f.push(s++, fiveDatErrors));
    fillConfSerialHalf(f.conf, 0xA, 0x4567, 1);
    SONDE_CHECK(f.push(s++, fiveDatErrors));
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(f.t.serial == "25045244" && f.t.serial_confirmed);
#else
    SONDE_CHECK(f.t.serial != "25045244" && !f.t.serial_confirmed);
#endif
    // A TRUSTED disagreeing assembly still invalidates (relaunch defence).
    fillConfSerialHalf(f.conf, 0xA, 0x0123, 0);
    SONDE_CHECK(f.push(s++));
    fillConfSerialHalf(f.conf, 0xA, 0x4567, 1);
    SONDE_CHECK(f.push(s++));
    SONDE_CHECK(f.t.serial == std::to_string((0x0123u << 16) | 0x4567u));
#if SONDE_DECODER_TRUST_GATES
    // ... and having been seen untrusted just before, it is confirmed.
    SONDE_CHECK(f.t.serial_confirmed);
#endif
    return true;
}

// 2026-07-24 12:30 UTC, the date word.
constexpr uint32_t kDate = (2026u << 20) | (7u << 16) | (24u << 11) | (12u << 6) | 30u;
const int64_t kMinuteMs = (daysFromCivil(2026, 7, 24) * 86400 + 12 * 3600 + 30 * 60) * 1000;

// One DFM cycle: date + time (slot s), lat + lon (s + 1), alt (s + 2).
void cycle(DfmFeed& f, int64_t s, uint16_t ms, int32_t lat7, int32_t lon7, int32_t alt2,
           int16_t climb2) {
    fillDat(f.d1, kDate, 0x1300, 8);
    fillDat(f.d2, 0, ms, 1);
    f.push(s);
    fillDat(f.d1, uint32_t(lat7), 1000, 2); // 10 m/s
    fillDat(f.d2, uint32_t(lon7), 9000, 3);
    f.push(s + 1);
    fillDat(f.d1, uint32_t(alt2), uint16_t(climb2), 4);
    fillDat(f.d2, 0, 0, 0);
    f.push(s + 2);
}

SONDE_TEST(dfm_epoch_needs_two_consistent_cycles) {
    DfmFeed f;
    cycle(f, 0, 10000, 481000000, 116000000, 1000000, 500);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(!f.t.position_epoch_complete);
#else
    SONDE_CHECK(f.t.position_epoch_complete);
#endif
    cycle(f, 5, 11000, 481000020, 116000030, 1000500, 500);
    SONDE_CHECK(f.t.position_epoch_complete);
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 11000);
    return true;
}

SONDE_TEST(dfm_time_word_off_the_slot_clock_is_held) {
    DfmFeed f;
    cycle(f, 0, 10000, 481000000, 116000000, 1000000, 500);
    cycle(f, 5, 11000, 481000020, 116000030, 1000500, 500);
    // Nibble 1 of the ms word miscorrected: 12000 + 4096.
    fillDat(f.d1, kDate, 0x1300, 8);
    fillDat(f.d2, 0, 12000 + 4096, 1);
    f.push(9);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(f.t.timestamp_utc_ms == 0);
#else
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 16096);
#endif
    cycle(f, 14, 13000, 481000040, 116000060, 1001000, 500);
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 13000);
    SONDE_CHECK(f.t.position_epoch_complete);
    return true;
}

SONDE_TEST(dfm_minute_nibble_error_in_date_is_held) {
    DfmFeed f;
    cycle(f, 0, 10000, 481000000, 116000000, 1000000, 500);
    cycle(f, 5, 11000, 481000020, 116000030, 1000500, 500);
    // Date word with minute 32 instead of 30 (inside the 5-minute bound).
    fillDat(f.d1, kDate + 2, 0x1300, 8);
    fillDat(f.d2, 0, 12000, 1);
    f.push(9);
    fillDat(f.d1, 481000030, 1000, 2);
    fillDat(f.d2, 116000045, 9000, 3);
    f.push(10);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(f.t.timestamp_utc_ms == 0); // held: unknown, not +2 min
#else
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 120000 + 12000);
#endif
#if SONDE_DECODER_TRUST_GATES
    cycle(f, 14, 13000, 481000040, 116000060, 1001000, 500);
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 13000);
#endif
    return true;
}

SONDE_TEST(dfm_wrong_first_date_word_never_stamps_an_epoch) {
    // The FIRST date word is miscorrected (minute 31 for 30): nothing can
    // contradict a bootstrap, and the date channel never rewinds its base.
    DfmFeed f;
    fillDat(f.d1, kDate + 1, 0x1300, 8);
    fillDat(f.d2, 0, 10000, 1);
    f.push(0);
    fillDat(f.d1, 481000000, 1000, 2);
    fillDat(f.d2, 116000000, 9000, 3);
    f.push(1);
    fillDat(f.d1, 1000000, 500, 4);
    fillDat(f.d2, 0, 0, 0);
    f.push(2);
    int64_t s = 5;
    int complete = 0, wrong = 0;
    for (int k = 0; k < 8; ++k) {
        const uint16_t ms = uint16_t(11000 + 1000 * k);
        cycle(f, s, ms, 481000020 + 20 * k, 116000030 + 30 * k, 1000560 + 560 * k, 500);
        if (f.t.position_epoch_complete) {
            ++complete;
            if (f.t.timestamp_utc_ms != kMinuteMs + ms) ++wrong;
        }
        s += (k % 2 == 0) ? 4 : 5;
    }
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(wrong == 0);  // never an archive epoch at 12:31
    SONDE_CHECK(complete > 0); // ...and rebased onto 12:30 within the run
    SONDE_CHECK(f.t.timestamp_utc_ms == kMinuteMs + 18000);
#else
    (void)complete;
    SONDE_CHECK(wrong > 0); // ungated: epochs stamped a minute late
#endif
    return true;
}

SONDE_TEST(dfm_position_jump_is_held_until_it_repeats) {
    DfmFeed f;
    cycle(f, 0, 10000, 481000000, 116000000, 1000000, 500);
    cycle(f, 5, 11000, 481000020, 116000030, 1000500, 500);
    // Latitude nibble 3 miscorrected: +0.0049 deg (~550 m in ~1 s at 10 m/s).
    cycle(f, 9, 12000, 481000040 + 49152, 116000060, 1001000, 500);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(std::abs(f.t.latitude_deg - 48.1000020) < 1e-9); // held
    SONDE_CHECK(!f.t.position_epoch_complete);
#else
    SONDE_CHECK(std::abs(f.t.latitude_deg - 48.1049192) < 1e-9);
#endif
    cycle(f, 14, 13000, 481000060, 116000090, 1001500, 500);
    SONDE_CHECK(std::abs(f.t.latitude_deg - 48.1000060) < 1e-9);
    SONDE_CHECK(f.t.position_epoch_complete);
    // A genuine relocation (two consistent far fixes) is adopted.
    cycle(f, 18, 14000, 482000000, 116000120, 1002000, 500);
    cycle(f, 23, 15000, 482000020, 116000150, 1002500, 500);
    SONDE_CHECK(std::abs(f.t.latitude_deg - 48.2000020) < 1e-9);
    return true;
}

SONDE_TEST(dfm_altitude_off_the_climb_prediction_is_held) {
    DfmFeed f;
    cycle(f, 0, 10000, 481000000, 116000000, 1000000, 500);
    cycle(f, 5, 11000, 481000020, 116000030, 1000560, 500);
    // Altitude nibble 4 miscorrected: +40.96 m on a 5 m/s ascent.
    cycle(f, 9, 12000, 481000040, 116000060, 1001010 + 4096, 500);
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(std::abs(f.t.altitude_meters - 10005.60) < 1e-6); // held
#else
    SONDE_CHECK(std::abs(f.t.altitude_meters - 10051.06) < 1e-6);
#endif
    cycle(f, 14, 13000, 481000060, 116000090, 1001570, 500);
    SONDE_CHECK(std::abs(f.t.altitude_meters - 10015.70) < 1e-6);
    SONDE_CHECK(f.t.position_epoch_complete);
    return true;
}

// End to end on the receive chain: the low-C/N scene seed on which the
// embedded profile published a forged serial on 102 records before the gates
// (decoder_quality_bench dfm 20571 4096 0 0 8 60, seed 50003).
SONDE_TEST(dfm_low_cn_scene_publishes_no_false_serial) {
    const DfmTruth truth = makeDfmTruth(267);
    const DfmScene sc = makeDfmScene(truth, 20571.0, 1500.0, 0.0, 50003u);
    Pipeline pipe;
    pipe.setCenterFrequency(403.0e6);
    pipe.setChannelBandwidthHz(12000.0);
    int frames = 0, wrongSerial = 0, uploads = 0, grossUploads = 0;
    pipe.setTelemetryCallback([&](const Telemetry& r) {
        if (!r.crc_ok) return;
        ++frames;
        if (!r.serial.empty() && r.serial != kDfmSerialStr) ++wrongSerial;
        if (!r.serial.empty() && r.serial_confirmed && r.position_epoch_complete &&
            r.timestamp_utc_ms > 0) {
            ++uploads;
            const auto it = truth.fix.find(r.timestamp_utc_ms);
            const bool gross =
                it == truth.fix.end() ||
                std::abs(r.latitude_deg * 1e7 - it->second[0]) > 9000.0 ||  // ~100 m
                std::abs(r.longitude_deg * 1e7 - it->second[1]) > 13500.0 ||
                std::abs(r.altitude_meters * 100.0 - it->second[2]) > 5000.0;
            grossUploads += gross;
        }
    });
    for (size_t off = 0; off < sc.iq.size(); off += 4096) {
        pipe.pushIQFloat(sc.iq.data() + off, std::min<size_t>(4096, sc.iq.size() - off),
                         20571.0, 403.0e6);
    }
    std::printf("  frames %d wrong-serial records %d uploads %d gross %d\n", frames,
                wrongSerial, uploads, grossUploads);
#if SONDE_EMBEDDED
    SONDE_CHECK(frames > 150);
#endif
#if SONDE_DECODER_TRUST_GATES
    SONDE_CHECK(wrongSerial == 0);
    SONDE_CHECK(grossUploads == 0);
#endif
    return true;
}

SONDE_TEST(dfm_gates_need_the_slot_clock) {
    // A caller that never stamps frames keeps the ungated rules: the
    // 0.0049 deg jump is under positionStepOk's 0.05 deg and is applied.
    DfmFeed f;
    fillDat(f.d1, 481000000, 1000, 2);
    fillDat(f.d2, 116000000, 9000, 3);
    SONDE_CHECK(f.push(-1));
    fillDat(f.d1, 481000000 + 49152, 1000, 2);
    SONDE_CHECK(f.push(-1));
    SONDE_CHECK(std::abs(f.t.latitude_deg - 48.1049152) < 1e-9);
    return true;
}

} // namespace

int main() { return runAll(); }
