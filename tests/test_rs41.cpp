// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// RS41 decoder tests. Builds a fully valid synthetic frame (RS-encoded,
// CRC-checked, whitened) and verifies the decoder recovers every field, then
// verifies robustness to injected byte errors within the RS correction power.

#include "test_harness.h"
#include "rs41_frame_builder.h"
#include "rs41_decoder.h"
#include "rs41_demod.h"
#include "numeric_profile.h"

#include <cstdio>
#include <cmath>
#include <vector>

using namespace sonde::test;
using sonde::RS41Decoder;
using sonde::RS41Demod;
using sonde::Telemetry;
using sonde::Type;

namespace {

// Produce a clean NRZ waveform whose transmitter symbol clock is fractionally
// offset from the receiver's nominal 4800-baud clock. Unlike the integer-SPB
// helper in rs41_frame_builder.h, this deliberately lets bit boundaries walk
// through the receiver sample grid over the frame.
std::vector<float> modulateRS41WithClockOffset(
        const uint8_t frame[sonde::rs41::kNDataLen], double clock_offset) {
    constexpr double kSampleRate = 48000.0;
    const double actual_spb =
        (kSampleRate / sonde::rs41::kBaudRate) * (1.0 + clock_offset);
    constexpr size_t kBits =
        static_cast<size_t>(sonde::rs41::kNDataLen) * 8u;
    const size_t signal_samples =
        static_cast<size_t>(std::ceil(kBits * actual_spb));
    const size_t tail_samples =
        static_cast<size_t>(std::ceil(4.0 * actual_spb));

    std::vector<float> out(signal_samples + tail_samples, 0.0f);
    for (size_t sample = 0; sample < signal_samples; ++sample) {
        const size_t bit = std::min(
            kBits - 1,
            static_cast<size_t>(std::floor(sample / actual_spb)));
        out[sample] = ((frame[bit / 8] >> (bit % 8)) & 1u) ? 1.0f : -1.0f;
    }
    return out;
}

} // namespace

SONDE_TEST(rs41_crc16_matches_known_polynomial) {
    // "123456789" with CRC-16/CCITT (0x1021, init 0xFFFF, no refin/refout) = 0x29B1.
    const uint8_t ascii[] = {'1','2','3','4','5','6','7','8','9'};
    uint16_t crc = sonde::rs41::crc16(ascii, 9);
    SONDE_CHECK(crc == 0x29B1);
    return true;
}

SONDE_TEST(rs41_decodes_synthetic_frame_roundtrip) {
    RS41Input in;
    in.serial = "P4567890";
    in.frame_counter = 4242;
    in.battery_tenths = 31;
    in.gps_week = 2255;
    in.gps_tow_ms = 5ull * 86400ull * 1000ull + 13ull * 3600ull * 1000ull;
    in.lat_deg = 51.5074;
    in.lon_deg = -0.1278;
    in.alt_meters = 18750.0;
    in.speed_mps = 9.4;
    in.heading_deg = 245.0;
    in.climb_mps = -4.7;

    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));

    SONDE_CHECK(t.type == Type::RS41);
    SONDE_CHECK(t.serial == in.serial);
    SONDE_CHECK(t.frame_counter == in.frame_counter);
    SONDE_CHECK_NEAR(t.battery_v, 3.1f, 0.05f);
    SONDE_CHECK_NEAR(t.latitude_deg, in.lat_deg, 1e-5);
    SONDE_CHECK_NEAR(t.longitude_deg, in.lon_deg, 1e-5);
    SONDE_CHECK_NEAR(t.altitude_meters, in.alt_meters, 0.5);
    SONDE_CHECK_NEAR(t.speed_mps, in.speed_mps, 0.05);
    SONDE_CHECK_NEAR(t.heading_deg, in.heading_deg, 0.5);
    SONDE_CHECK_NEAR(t.climb_rate_mps, in.climb_mps, 0.05);
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK(t.position_epoch_complete);
    return true;
}

SONDE_TEST(rs41_frame_inspection_is_state_free_and_reports_packet_quality) {
    RS41Input in;
    in.cal_index = 7;
    in.cal_data[0] = 0xA5;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    RS41Decoder dec;
    const sonde::RS41FrameQuality quality =
        dec.inspectFrame(frame, sizeof(frame));
    SONDE_CHECK(quality.rs_correctable);
    SONDE_CHECK(quality.positionEpochComplete());
    SONDE_CHECK(quality.validPacketCount() == 6);
    SONDE_CHECK(dec.calibration().count() == 0);

    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    SONDE_CHECK(dec.calibration().count() == 1);
    SONDE_CHECK(dec.calibration().hasConfirmedSubframe(7));
    return true;
}

SONDE_TEST(rs41_corrects_injected_errors_up_to_rs_power) {
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    // Inject 8 byte errors in the message region (well under the 24-symbol
    // combined RS correction power). The decoder should still recover the
    // serial and position exactly.
    for (int i = 0; i < 8; ++i) frame[60 + i * 11] ^= static_cast<uint8_t>(0x5A + i);

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    SONDE_CHECK(t.serial == in.serial);
    SONDE_CHECK_NEAR(t.latitude_deg, in.lat_deg, 1e-5);
    SONDE_CHECK_NEAR(t.longitude_deg, in.lon_deg, 1e-5);
    return true;
}

SONDE_TEST(rs41_builder_frame_uses_real_air_conventions) {
    // The synthetic frame must match the real air interface: plain
    // (un-whitened) header, standard frame-type byte, and a TLV packet chain
    // [type][LEN][payload][crc16le] whose fixed ids abut at
    // pos += 2 + LEN + 2 and end exactly at byte 320.
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    // Header goes out in clear.
    for (int i = 0; i < sonde::rs41::kHeaderLen; ++i) {
        SONDE_CHECK(frame[i] == sonde::rs41::kHeaderBytes[i]);
    }

    // De-whiten the body and check the frame-type byte + packet chain.
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen);
    SONDE_CHECK(frame[sonde::rs41::kPosFrameType] == sonde::rs41::kFrameTypeStd);

    const uint16_t ids[] = {
        sonde::rs41::kPckFrame, sonde::rs41::kPckPTU, sonde::rs41::kPckGPS1,
        sonde::rs41::kPckGPS2,  sonde::rs41::kPckGPS3, sonde::rs41::kPckZeroStd,
    };
    size_t pos = sonde::rs41::kPosFrame;
    for (uint16_t id : ids) {
        SONDE_CHECK(frame[pos]     == static_cast<uint8_t>(id >> 8));
        SONDE_CHECK(frame[pos + 1] == static_cast<uint8_t>(id & 0xFF));
        const size_t len = frame[pos + 1];
        const uint16_t crc = sonde::rs41::crc16(frame + pos + 2,
                                                static_cast<int>(len));
        const uint16_t stored = static_cast<uint16_t>(
            frame[pos + 2 + len] | (frame[pos + 2 + len + 1] << 8));
        SONDE_CHECK(crc == stored);
        pos += 2 + len + 2;
    }
    SONDE_CHECK(pos == static_cast<size_t>(sonde::rs41::kNDataLen));
    return true;
}

SONDE_TEST(rs41_decodes_real_offair_capture_fixture) {
    // 1.71 s FM-discriminator slice of a real off-air RS41 capture (96 kHz
    // mono, stored int16 = float * 1e4) holding two complete frames of sonde
    // N3920808 plus one truncated frame tail. Exercises every real-signal
    // convention end to end: plain header sync, body whitening, interleaved
    // RS(255,231) with genuine channel bit errors, TLV packet CRCs, and the
    // ~100 ppm symbol-clock offset that requires the demod's timing search.
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/rs41_real_fm96k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() > 100000);

    std::vector<float> audio(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        audio[i] = static_cast<float>(raw[i]) / 10000.0f;
    }

    RS41Demod demod;
    demod.setSampleRate(96000.0);
    std::vector<Telemetry> frames;
    demod.setTelemetryCallback([&](const Telemetry& t) { frames.push_back(t); });
    constexpr size_t kChunk = 16384; // stream in blocks like the live path
    for (size_t off = 0; off < audio.size(); off += kChunk) {
        demod.pushAudio(audio.data() + off,
                        std::min(kChunk, audio.size() - off));
    }

    SONDE_CHECK(frames.size() == 2);
    SONDE_CHECK(frames[0].crc_ok);
    SONDE_CHECK(frames[1].crc_ok);
    SONDE_CHECK(frames[0].serial == "N3920808");
    SONDE_CHECK(frames[1].serial == "N3920808");
    SONDE_CHECK(frames[0].frame_counter == 111);
    SONDE_CHECK(frames[1].frame_counter == 112);
    SONDE_CHECK_NEAR(frames[0].latitude_deg,  -34.72077, 5e-4);
    SONDE_CHECK_NEAR(frames[0].longitude_deg, 138.69278, 5e-4);
    SONDE_CHECK_NEAR(frames[0].altitude_meters, 87.0, 5.0);
    SONDE_CHECK_NEAR(frames[0].battery_v, 3.1f, 0.05f);
    SONDE_CHECK(frames[0].gps_week == 2040);
    return true;
}

SONDE_TEST(rs41_decodes_real_offair_capture_fixture_inverted_polarity) {
    // Same real capture with the discriminator audio NEGATED — exactly what an
    // inverted-FSK transmitter or a spectrum-conjugating receive chain
    // produces. The demod must be polarity-agnostic: same two frames, same
    // serial. This fails (zero frames) if the header correlator or the bit
    // slicer assumes a single deviation sign.
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/rs41_real_fm96k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() > 100000);

    std::vector<float> audio(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        audio[i] = -static_cast<float>(raw[i]) / 10000.0f; // inverted sign
    }

    RS41Demod demod;
    demod.setSampleRate(96000.0);
    std::vector<Telemetry> frames;
    demod.setTelemetryCallback([&](const Telemetry& t) { frames.push_back(t); });
    constexpr size_t kChunk = 16384; // stream in blocks like the live path
    for (size_t off = 0; off < audio.size(); off += kChunk) {
        demod.pushAudio(audio.data() + off,
                        std::min(kChunk, audio.size() - off));
    }

    SONDE_CHECK(frames.size() == 2);
    SONDE_CHECK(frames[0].crc_ok);
    SONDE_CHECK(frames[1].crc_ok);
    SONDE_CHECK(frames[0].serial == "N3920808");
    SONDE_CHECK(frames[1].serial == "N3920808");
    SONDE_CHECK(frames[0].frame_counter == 111);
    SONDE_CHECK(frames[1].frame_counter == 112);
    return true;
}

SONDE_TEST(rs41_demod_prefers_late_packet_valid_timing_candidate) {
    RS41Input in;
    in.serial = "T1234567";
    in.frame_counter = 2580;
    in.lat_deg = 12.34560;
    in.lon_deg = -34.56780;
    in.alt_meters = 15234.0;

    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    // At +500 ppm, a nominal-clock slice remains close enough to recover the
    // early FRAME packet but has walked by roughly one symbol at GPS3. The
    // +500 ppm hypothesis recovers the whole frame. The demodulator must
    // compare both instead of accepting the early-CRC-only candidate first.
    const auto audio = modulateRS41WithClockOffset(frame, 5e-4);
    RS41Demod demod;
    demod.setSampleRate(48000.0);
    std::vector<Telemetry> frames;
    demod.setTelemetryCallback([&](const Telemetry& t) { frames.push_back(t); });
    demod.pushAudio(audio.data(), audio.size());

    SONDE_CHECK(frames.size() == 1);
    SONDE_CHECK(frames[0].crc_ok);
    SONDE_CHECK(frames[0].position_epoch_complete);
    SONDE_CHECK_NEAR(frames[0].latitude_deg, in.lat_deg, 1e-5);
    SONDE_CHECK_NEAR(frames[0].longitude_deg, in.lon_deg, 1e-5);
    return true;
}

SONDE_TEST(rs41_demod_preserves_frame_only_diagnostic) {
    RS41Input in;
    in.serial = "D1234567";
    in.frame_counter = 3412;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    // Damage thirteen symbols in one RS codeword inside GPS3, beyond its
    // twelve-symbol correction capacity, while leaving the early FRAME
    // packet intact. This models a frame that can identify the sonde/counter
    // but cannot certify a position.
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen);
    for (int i = 0; i < 13; ++i) {
        frame[sonde::rs41::kPosGPS3 + 2 + 2 * i] ^=
            static_cast<uint8_t>(0x31 + i);
    }
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen);

    const auto audio = modulateRS41ToAudio(frame);
    RS41Demod demod;
    demod.setSampleRate(48000.0);
    std::vector<Telemetry> frames;
    demod.setTelemetryCallback([&](const Telemetry& t) { frames.push_back(t); });
#if SONDE_DECODER_TRUST_GATES
    // A lone FRAME CRC on an RS-failed frame is not an identity: the
    // diagnostic is kept for a
    // sonde a corroborated frame already named, so one goes first.
    {
        RS41Input c = in;
        c.frame_counter = static_cast<uint16_t>(in.frame_counter - 1);
        uint8_t clean[sonde::rs41::kNDataLen];
        buildRS41Frame(c, clean);
        const auto a0 = modulateRS41ToAudio(clean);
        demod.pushAudio(a0.data(), a0.size());
        SONDE_CHECK(frames.size() == 1 && frames[0].position_epoch_complete);
        frames.clear();
    }
#endif
    demod.pushAudio(audio.data(), audio.size());

    SONDE_CHECK(frames.size() == 1);
    SONDE_CHECK(frames[0].crc_ok);
    SONDE_CHECK(frames[0].serial == in.serial);
    SONDE_CHECK(frames[0].frame_counter == in.frame_counter);
    SONDE_CHECK(!frames[0].position_epoch_complete);
    SONDE_CHECK(frames[0].latitude_deg == 0.0);
    SONDE_CHECK(frames[0].longitude_deg == 0.0);
    return true;
}

SONDE_TEST(rs41_gps_to_unix_sends_gps_time_no_leap_correction) {
    // SondeHub convention: the RS41 transmits GPS time and carries no
    // leap-second info, so we upload GPS TIME AS-IS (no UTC conversion) to
    // match the reference network. GPS week 2200 + 0 TOW = 2022-03-06T00:00:00
    // GPS time = 1646524800 s in Unix-epoch form (18 s AHEAD of the true UTC
    // 1646524782 that a leap correction would give). No offset is subtracted.
    SONDE_CHECK(sonde::rs41::gpsToUnixMs(2200, 0.0) ==
                int64_t(1646524800) * 1000);
    // Mid-week with fractional seconds rounds to the millisecond (fractional
    // seconds preserved, never truncated to the second).
    SONDE_CHECK(sonde::rs41::gpsToUnixMs(2200, 12.345) ==
                int64_t(1646524800) * 1000 + 12345);
    // End to end through a decoded frame: builder defaults are week 2200 + 3
    // days TOW -> 1646524800 + 259200 = 1646784000 s (GPS time as-is).
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.decodeFrame(frame, sizeof(frame), t));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1646784000) * 1000);
    return true;
}

// ---- RS41: GPS subpackets carry their own CRCs and must be validated -------
//
// out.crc_ok reflects the FRAME packet only. GPS1 (week/iTOW) and GPS3 (ECEF
// pos/vel) are separate packets with their own CRC-16s — the same defect
// class already fixed for PTU: reading their fields unchecked emitted
// corrupt-but-crc_ok time/position whenever channel errors past the RS
// correction power landed in a GPS packet. The tests damage ONE byte in the
// de-whitened frame and parse via parseCorrected (the post-RS entry point),
// exactly what the decoder sees when RS could not repair a burst.

SONDE_TEST(rs41_gps3_crc_failure_withholds_position_not_frame) {
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen); // de-whiten
    frame[sonde::rs41::kPosEcefX + 1] ^= 0xFF; // burst inside GPS3 payload

    RS41Decoder dec;
    Telemetry t;
    // The FRAME packet is intact: the frame still decodes and names its
    // serial — but the corrupt ECEF must NOT surface as a position.
    SONDE_CHECK(dec.parseCorrected(frame, sizeof(frame), t));
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK(t.serial == in.serial);
    SONDE_CHECK(t.latitude_deg == 0.0);
    SONDE_CHECK(t.longitude_deg == 0.0);
    SONDE_CHECK(t.altitude_meters == 0.0);
    SONDE_CHECK(t.speed_mps == 0.0);
    SONDE_CHECK(t.climb_rate_mps == 0.0);
    SONDE_CHECK(!t.position_epoch_complete);
    // GPS1 is a different packet and still validates: time is present (GPS
    // time as-is, no leap correction — see rs41_gps_to_unix... above).
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1646784000) * 1000);
    SONDE_CHECK(t.gps_week == in.gps_week);
    return true;
}

SONDE_TEST(rs41_gps1_crc_failure_withholds_time_not_position) {
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    sonde::rs41::applyWhitening(frame, sonde::rs41::kNDataLen); // de-whiten
    frame[sonde::rs41::kPosGPSiTOW + 2] ^= 0xFF; // burst inside GPS1 payload

    RS41Decoder dec;
    Telemetry t;
    SONDE_CHECK(dec.parseCorrected(frame, sizeof(frame), t));
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK(t.serial == in.serial);
    // Time absent (0 = unknown; the uploader substitutes receive time)
    // instead of a corrupt iTOW stamped as genuine.
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.gps_week == 0);
    SONDE_CHECK(!t.position_epoch_complete);
    // GPS3 still validates: the position is present and correct.
    SONDE_CHECK_NEAR(t.latitude_deg, in.lat_deg, 1e-5);
    SONDE_CHECK_NEAR(t.longitude_deg, in.lon_deg, 1e-5);
    SONDE_CHECK_NEAR(t.altitude_meters, in.alt_meters, 0.5);
    return true;
}

SONDE_TEST(rs41_ecef_roundtrip_is_accurate) {
    // Verify the geodetic<->ECEF pair is consistent (builder uses inverse).
    for (double lat : {-60.0, 0.0, 45.0, 89.0}) {
        for (double lon : {-170.0, 0.0, 120.0}) {
            double X, Y, Z;
            geodeticToEcef(lat, lon, 10000.0, X, Y, Z);
            double la, lo, al;
            sonde::rs41::ecefToGeodetic(X, Y, Z, la, lo, al);
            SONDE_CHECK_NEAR(la, lat, 1e-7);
            SONDE_CHECK_NEAR(lo, lon, 1e-7);
            SONDE_CHECK_NEAR(al, 10000.0, 1e-3);
        }
    }
    return true;
}

int main() {
    return runAll();
}
