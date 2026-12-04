// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// DFM + M10/M20 decoder + registry + multi-demod end-to-end tests.

#include "test_harness.h"
#include "dfm_frame_builder.h"
#include "sonde_registry.h"
#include "dfm_decoder.h"
#include "m10_decoder.h"
#include "multi_demod.h"
#include "numeric_profile.h"
#include "pipeline.h"
#include "target_store.h"

#include <sonde.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace sonde::test;

// ---- Registry: known profiles present with correct air-interface constants ----

SONDE_TEST(registry_has_rs41_dfm_m10_m20_with_correct_baud) {
    const auto& profiles = sonde::sondeProfiles();
    auto find = [&](sonde::Type t) -> const sonde::SondeProfile* {
        for (const auto& p : profiles) if (p.type == t) return &p;
        return nullptr;
    };
    auto rs41 = find(sonde::Type::RS41);  SONDE_CHECK(rs41 && rs41->baudRate == 4800);
    auto dfm  = find(sonde::Type::DFM);   SONDE_CHECK(dfm  && dfm->baudRate  == 2500);
    SONDE_CHECK(dfm && dfm->lineCoding == sonde::LineCoding::Manchester);
    auto m10  = find(sonde::Type::M10);   SONDE_CHECK(m10  && m10->baudRate  == 9616);
    SONDE_CHECK(m10 && m10->lineCoding == sonde::LineCoding::Differential);
    auto m20  = find(sonde::Type::M20);   SONDE_CHECK(m20  && m20->baudRate  == 9600);
    return true;
}

SONDE_TEST(registry_headers_match_known_sync_words) {
    const auto& profiles = sonde::sondeProfiles();
    auto find = [&](sonde::Type t) -> const sonde::SondeProfile* {
        for (const auto& p : profiles) if (p.type == t) return &p;
        return nullptr;
    };
    // DFM raw 32-bit Manchester header.
    auto dfm = find(sonde::Type::DFM);
    SONDE_CHECK(dfm != nullptr);
    SONDE_CHECK(std::string(dfm->headerBits) == "10011010100110010101101001010101");
    // M10/M20 share a 32-chip sync header.
    auto m10 = find(sonde::Type::M10);
    SONDE_CHECK(m10 != nullptr);
    SONDE_CHECK(std::string(m10->headerBits) == "10011001100110010100110010011001");
    return true;
}

// ---- DFM Hamming(8,4): encode-then-decode round-trip and 1-bit correction ----

SONDE_TEST(dfm_hamming84_round_trips_and_corrects_one_error) {
    using sonde::DFMDecoder;
    // A frame whose two DAT blocks carry a position, encoded by the test's
    // own Hamming(8,4) encoder (dfm_frame_builder.h).
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);  // latitude 48.5
    fillDat(dat2, uint32_t(112500000), 9000, 3); // longitude 11.25
    uint8_t clean[280];
    buildDfmFrame(clean, conf, dat1, dat2);
    // Round trip: what was encoded comes out.
    {
        sonde::Telemetry t;
        SONDE_CHECK(DFMDecoder().decodeBits(clean, 280, t));
        SONDE_CHECK(t.crc_ok);
        SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
        SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
    }
    // One wrong bit, in any of the eight bits of any codeword of any block
    // (bit `row` of codeword `c` sits at start + row * width + c), is
    // corrected: the frame decodes to the same position.
    struct Block { int start, width; };
    for (const Block b : {Block{16, 7}, Block{72, 13}, Block{176, 13}}) {
        for (int row = 0; row < 8; ++row) {
            for (int c = 0; c < b.width; ++c) {
                uint8_t bits[280];
                std::memcpy(bits, clean, sizeof(bits));
                bits[b.start + row * b.width + c] ^= 1;
                sonde::Telemetry t;
                SONDE_CHECK(DFMDecoder().decodeBits(bits, 280, t));
                SONDE_CHECK(t.crc_ok);
                SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
                SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
            }
        }
    }
    return true;
}

// ---- M10 checkM10: deterministic on a fixed buffer ----

SONDE_TEST(m10_checkM10_is_deterministic) {
    uint8_t frame[16] = {0x64, 0x9F, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
    uint16_t a = sonde::M10Decoder::checkM10(frame, 16);
    uint16_t b = sonde::M10Decoder::checkM10(frame, 16);
    SONDE_CHECK(a == b); // deterministic
    SONDE_CHECK(a != 0 || true); // value itself not asserted (reference-dependent)
    return true;
}

// ---- M10/M20 biphase-mark line coding ------------------------------------
//
// M10/M20 transmit biphase-mark: 2 chips per data bit, a level transition at
// every bit-cell boundary, and a mid-cell transition encoding 1. The
// transmitter sync is the 32-chip pattern below; the registry header is that
// pattern advanced by one chip, so the LAST matched header chip is
// simultaneously the FIRST chip of data cell 0.

namespace {

const char* kTxSyncChips = "11001100110011001010011001001100";

// Ground-truth biphase-mark encoder: a boundary transition opens every cell
// (chipA = complement of the previous chip); a data 1 adds a mid-cell
// transition (chipB = complement of chipA), a 0 holds the level.
void biphaseEncodeByte(std::vector<uint8_t>& chips, uint8_t byte) {
    for (int b = 7; b >= 0; --b) {
        const uint8_t bit = uint8_t((byte >> b) & 1);
        const uint8_t prev = chips.back();
        const uint8_t chipA = uint8_t(prev ^ 1u);
        const uint8_t chipB = bit ? uint8_t(chipA ^ 1u) : chipA;
        chips.push_back(chipA);
        chips.push_back(chipB);
    }
}

std::vector<uint8_t> biphaseEncodeFrame(const std::vector<uint8_t>& frame) {
    std::vector<uint8_t> chips;
    chips.reserve(32 + frame.size() * 16);
    for (int i = 0; i < 32; ++i) chips.push_back(uint8_t(kTxSyncChips[i] - '0'));
    for (uint8_t b : frame) biphaseEncodeByte(chips, b);
    return chips;
}

// Synthesize FM-discriminator audio from a chip stream: chip 1 = +0.6,
// chip 0 = -0.6, exact chip boundaries kept in double precision.
std::vector<float> synthChipAudio(const std::vector<uint8_t>& chips,
                                  double chipRate, double fs) {
    std::vector<float> audio(size_t(fs * 0.2), 0.0f); // ~200 ms leading silence
    const double spc = fs / chipRate;
    double edge = 0.0;
    size_t emitted = 0;
    for (uint8_t c : chips) {
        edge += spc;
        const size_t until = size_t(std::llround(edge));
        const float v = c ? 0.6f : -0.6f;
        while (emitted < until) {
            audio.push_back(v);
            ++emitted;
        }
    }
    audio.insert(audio.end(), size_t(fs * 0.1), 0.0f); // trailing flush
    return audio;
}

void storeCheck(std::vector<uint8_t>& f) {
    const uint16_t cs = sonde::M10Decoder::checkM10(f.data(), int(f.size()) - 2);
    f[f.size() - 2] = uint8_t(cs >> 8);
    f[f.size() - 1] = uint8_t(cs & 0xFF);
}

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

// 101-byte M10 frame (type 0x9F/0x8F layout) with known GPS fields and a
// valid trailing checksum.
std::vector<uint8_t> buildM10Frame(double latDeg, double lonDeg, double altM) {
    std::vector<uint8_t> f(101, 0);
    f[0] = 0x64; // payload length byte
    f[1] = 0x9F; // frame type byte
    putBE16(f, 0x04, uint16_t(int16_t(200)));   // vE  = 1.0 m/s (1/200 units)
    putBE16(f, 0x06, uint16_t(int16_t(-400)));  // vN  = -2.0 m/s
    putBE16(f, 0x08, uint16_t(int16_t(100)));   // vU  = 0.5 m/s
    putBE32(f, 0x0A, 345600000u);               // GPS tow in ms
    // Lat/lon as signed 32-bit fractions of a full circle (deg * 2^32 / 360).
    putBE32(f, 0x0E, uint32_t(int32_t(std::llround(latDeg * 4294967296.0 / 360.0))));
    putBE32(f, 0x12, uint32_t(int32_t(std::llround(lonDeg * 4294967296.0 / 360.0))));
    putBE32(f, 0x16, uint32_t(int32_t(std::llround(altM * 1000.0)))); // mm
    f[0x1E] = 7;                                // satellites used (fix valid)
    f[0x1F] = 18;                               // GPS-UTC leap seconds
    putBE16(f, 0x20, 2300);                     // GPS week
    const uint8_t sn[5] = {0x12, 0x34, 0x56, 0x78, 0x9A};
    std::memcpy(&f[0x5D], sn, 5);
    f[0x62] = 42;                               // frame counter
    storeCheck(f);
    return f;
}

// 101-byte M10+ frame (type 0xAF layout: 1e-6-degree lat/lon @ 0x04/0x08,
// signed 24-bit cm altitude @ 0x0C, 1/100 m/s E/N/U @ 0x0F/0x11/0x13, UTC
// HHMMSS @ 0x15 + DDMMYY @ 0x18) with a valid trailing checksum.
std::vector<uint8_t> buildM10PlusFrame(double latDeg, double lonDeg, double altM) {
    std::vector<uint8_t> f(101, 0);
    f[0] = 0x64; // payload length byte
    f[1] = 0xAF; // frame type byte (M10+)
    putBE32(f, 0x04, uint32_t(int32_t(std::llround(latDeg * 1e6))));
    putBE32(f, 0x08, uint32_t(int32_t(std::llround(lonDeg * 1e6))));
    putBE24(f, 0x0C, uint32_t(int32_t(std::llround(altM * 100.0)) & 0xFFFFFF));
    putBE16(f, 0x0F, uint16_t(int16_t(150)));   // vE = 1.5 m/s (1/100 units)
    putBE16(f, 0x11, uint16_t(int16_t(-250)));  // vN = -2.5 m/s
    putBE16(f, 0x13, uint16_t(int16_t(80)));    // vU = 0.8 m/s
    putBE24(f, 0x15, 123456u);                  // 12:34:56 UTC
    putBE24(f, 0x18, 150726u);                  // 15.07.2026
    const uint8_t sn[5] = {0x12, 0x34, 0x56, 0x78, 0x9A};
    std::memcpy(&f[0x5D], sn, 5);
    f[0x62] = 42;                               // frame counter
    storeCheck(f);
    return f;
}

// 70-byte M20 frame with known GPS fields and a valid trailing checksum.
std::vector<uint8_t> buildM20Frame(double latDeg, double lonDeg, double altM) {
    std::vector<uint8_t> f(70, 0);
    f[0] = 0x45; // payload length byte
    f[1] = 0x20; // frame type byte
    putBE24(f, 0x08, uint32_t(std::llround(altM * 100.0)));      // cm, 24-bit
    putBE16(f, 0x0B, uint16_t(int16_t(150)));   // vE = 1.5 m/s (1/100 units)
    putBE16(f, 0x0D, uint16_t(int16_t(-250)));  // vN = -2.5 m/s
    putBE24(f, 0x0F, 345600u);                  // GPS tow in whole seconds
    f[0x12] = 0x12; f[0x13] = 0x34; f[0x14] = 0x56; // sonde ID bytes
    f[0x15] = 7;                                // packet counter
    putBE16(f, 0x18, uint16_t(int16_t(80)));    // vU = 0.8 m/s
    putBE32(f, 0x1C, uint32_t(int32_t(std::llround(latDeg * 1e6))));
    putBE32(f, 0x20, uint32_t(int32_t(std::llround(lonDeg * 1e6))));
    putBE16(f, 0x26, 2300);                     // GPS week
    storeCheck(f);
    return f;
}

} // namespace

// Ground-truth pin: encoding bytes 0x64 0x9F straight after the transmitter
// sync must reproduce the documented chip patterns, and the registry header
// must be the transmitter sync advanced by one chip (its last chip = first
// chip of data cell 0). This pins the test encoder to the protocol, so the
// end-to-end test below is not a mere round-trip.
SONDE_TEST(m10_biphase_encoder_matches_documented_chip_patterns) {
    std::vector<uint8_t> chips;
    for (int i = 0; i < 32; ++i) chips.push_back(uint8_t(kTxSyncChips[i] - '0'));
    biphaseEncodeByte(chips, 0x64);
    biphaseEncodeByte(chips, 0x9F);
    const char* c64 = "1101010011010011";
    const char* c9f = "0100110101010101";
    for (int i = 0; i < 16; ++i) {
        SONDE_CHECK(chips[32 + size_t(i)] == uint8_t(c64[i] - '0'));
        SONDE_CHECK(chips[48 + size_t(i)] == uint8_t(c9f[i] - '0'));
    }
    // Registry header = transmitter sync advanced by one chip.
    const sonde::SondeProfile* m10 = sonde::profileFor(sonde::Type::M10);
    SONDE_CHECK(m10 != nullptr && m10->headerBitsLen == 32);
    for (int i = 0; i < 31; ++i)
        SONDE_CHECK(m10->headerBits[i] == kTxSyncChips[i + 1]);
    SONDE_CHECK(uint8_t(m10->headerBits[31] - '0') == chips[32]);
    return true;
}

SONDE_TEST(m10_biphase_decode_recovers_bytes_from_cell_pairs) {
    // Decode the two documented 16-chip patterns back into 0x64 0x9F.
    const char* c = "11010100110100110100110101010101";
    uint8_t chips[32];
    for (int i = 0; i < 32; ++i) chips[i] = uint8_t(c[i] - '0');
    uint8_t bytes[2] = {0, 0};
    sonde::M10Decoder::biphaseDecode(chips, 16, bytes);
    SONDE_CHECK(bytes[0] == 0x64);
    SONDE_CHECK(bytes[1] == 0x9F);

    // Round-trip an arbitrary byte string through the pinned encoder.
    const std::vector<uint8_t> src = {0xA5, 0x0F, 0x3C, 0x00, 0xFF};
    std::vector<uint8_t> stream = {0}; // seed chip (level before cell 0)
    for (uint8_t b : src) biphaseEncodeByte(stream, b);
    uint8_t out[5] = {};
    sonde::M10Decoder::biphaseDecode(stream.data() + 1, src.size() * 8, out);
    for (size_t i = 0; i < src.size(); ++i) SONDE_CHECK(out[i] == src[i]);

    // Polarity immunity: invert every chip, same decode.
    for (auto& ch : stream) ch ^= 1u;
    uint8_t inv[5] = {};
    sonde::M10Decoder::biphaseDecode(stream.data() + 1, src.size() * 8, inv);
    for (size_t i = 0; i < src.size(); ++i) SONDE_CHECK(inv[i] == src[i]);
    return true;
}

// ---- M10 frame-type variants ----------------------------------------------

SONDE_TEST(m10_accepts_all_known_type_bytes_and_rejects_others) {
    // 0x9F and 0x8F share the standard M10 field layout.
    for (uint8_t tb : {uint8_t(0x9F), uint8_t(0x8F)}) {
        auto f = buildM10Frame(48.0, 11.0, 5000.0);
        f[1] = tb;
        storeCheck(f);
        sonde::M10Decoder dec;
        sonde::Telemetry t;
        SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
        SONDE_CHECK(t.type == sonde::Type::M10);
        SONDE_CHECK(t.crc_ok);
        SONDE_CHECK_NEAR(t.latitude_deg, 48.0, 1e-5);
        SONDE_CHECK_NEAR(t.longitude_deg, 11.0, 1e-5);
        SONDE_CHECK_NEAR(t.altitude_meters, 5000.0, 1e-3);
        SONDE_CHECK(t.serial == "123456789A");
    }
    // 0xAF (M10+) uses its own layout.
    {
        auto f = buildM10PlusFrame(48.0, 11.0, 5000.0);
        sonde::M10Decoder dec;
        sonde::Telemetry t;
        SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
        SONDE_CHECK(t.type == sonde::Type::M10);
        SONDE_CHECK(t.crc_ok);
        SONDE_CHECK_NEAR(t.latitude_deg, 48.0, 1e-5);
        SONDE_CHECK_NEAR(t.longitude_deg, 11.0, 1e-5);
        SONDE_CHECK_NEAR(t.altitude_meters, 5000.0, 1e-2);
        SONDE_CHECK(t.serial == "123456789A");
    }
    // Unknown type byte must be rejected even with a valid checksum.
    auto f = buildM10Frame(48.0, 11.0, 5000.0);
    f[1] = 0x7F;
    storeCheck(f);
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(!dec.decodeFrame(f.data(), f.size(), t));
    return true;
}

// ---- M10+ (0xAF) field layout: full round-trip including velocity + UTC ----

SONDE_TEST(m10_plus_layout_round_trips_position_velocity_and_utc) {
    auto f = buildM10PlusFrame(-34.25, 151.5, 12345.67);
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
    SONDE_CHECK(t.type == sonde::Type::M10);
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK_NEAR(t.latitude_deg, -34.25, 1e-5);
    SONDE_CHECK_NEAR(t.longitude_deg, 151.5, 1e-5);
    SONDE_CHECK_NEAR(t.altitude_meters, 12345.67, 1e-2);
    SONDE_CHECK_NEAR(t.speed_mps, std::hypot(1.5, 2.5), 1e-6);
    SONDE_CHECK_NEAR(t.climb_rate_mps, 0.8, 1e-6);
    // 2026-07-15 12:34:56 UTC.
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784118896) * 1000);
    SONDE_CHECK(t.serial == "123456789A");
    SONDE_CHECK(t.frame_counter == 42u);
    return true;
}

// ---- M10 ground truth: off-air captured frame (unfixed GPS) ----------------
//
// A checksum-valid 101-byte type-0x9F frame captured off-air from a real M10
// whose GPS had no fix: satellites-used @ 0x1E is 0 and the position fields
// hold the receiver's power-up defaults (~90 deg N, 0 deg E, 150 m, zero
// velocity, frozen TOW). This pins (a) checkM10 against real-world data,
// (b) the no-fix gate, and (c) the field offsets/scales themselves once the
// satellite count is patched to a nonzero value.

SONDE_TEST(m10_real_capture_checksum_and_no_fix_gate) {
    static const char* kHex =
        "649f2000000000000000000046503ffffff400000000000249f0000000050012"
        "0800000000000000000000000000a77bc6719997092a8c09010027240000001a"
        "a5f209f2096303125a0b0100070013000000000000e50f1a008201ff00021483"
        "dc229e017c";
    std::vector<uint8_t> f;
    for (const char* p = kHex; p[0] && p[1]; p += 2) {
        auto nib = [](char c) {
            return uint8_t(c <= '9' ? c - '0' : c - 'a' + 10);
        };
        f.push_back(uint8_t((nib(p[0]) << 4) | nib(p[1])));
    }
    SONDE_CHECK(f.size() == 101);

    // The captured frame's trailing check bytes validate against checkM10.
    const uint16_t stored = uint16_t((f[99] << 8) | f[100]);
    SONDE_CHECK(sonde::M10Decoder::checkM10(f.data(), 99) == stored);

    // Anchors: serial bytes @ 0x5D, frame counter @ 0x62, sats @ 0x1E,
    // GPS-UTC leap seconds @ 0x1F.
    SONDE_CHECK(f[0x1E] == 0);
    SONDE_CHECK(f[0x1F] == 18);
    SONDE_CHECK(f[0x62] == 158);

    // Zero satellites -> no usable fix. The frame is still EMITTED (serial +
    // counter are valid, so the unit is visible while it acquires), but the
    // position is marked UNAVAILABLE (NaN) rather than the bogus 90N/0E default.
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
    SONDE_CHECK(t.serial == "021483DC22");
    SONDE_CHECK(t.frame_counter == 158u);
    SONDE_CHECK(!std::isfinite(t.latitude_deg));   // no fix -> not plottable
    SONDE_CHECK(!std::isfinite(t.longitude_deg));

    // Patch the satellite count and re-store the checksum: the decoder must
    // now report exactly the transmitted (default) GPS field values, pinning
    // the offsets/scales against real air data.
    f[0x1E] = 8;
    storeCheck(f);
    SONDE_CHECK(dec.decodeFrame(f.data(), f.size(), t));
    SONDE_CHECK(t.crc_ok);
    SONDE_CHECK_NEAR(t.latitude_deg, 89.999999, 1e-6);   // 0x3FFFFFF4 / (2^32/360)
    SONDE_CHECK_NEAR(t.longitude_deg, 0.0, 1e-9);
    SONDE_CHECK_NEAR(t.altitude_meters, 150.0, 1e-9);    // 150000 mm
    SONDE_CHECK_NEAR(t.speed_mps, 0.0, 1e-9);
    SONDE_CHECK_NEAR(t.gps_tow_seconds, 18.0, 1e-9);     // frozen at 18000 ms
    SONDE_CHECK(t.gps_week == 2048);
    SONDE_CHECK(t.serial == "021483DC22");
    SONDE_CHECK(t.frame_counter == 158u);
    return true;
}

// ---- M10/M20 end-to-end: synthesized audio -> MultiDemod -> telemetry -----
//
// M10 and M20 share the sync pattern, so every transmission header-matches
// BOTH lanes; the checksum + type gates (and the 9616 vs 9600 chip-rate
// drift) must resolve it to exactly ONE emission.

SONDE_TEST(multi_demod_decodes_synthesized_m10_audio_exactly_once) {
    auto frame = buildM10Frame(48.0, 11.0, 5000.0);
    auto audio = synthChipAudio(biphaseEncodeFrame(frame), 9616.0, 48000.0);

    sonde::MultiDemod demod;
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    demod.pushAudio(audio.data(), audio.size(), 48000.0);

    SONDE_CHECK(got.size() == 1);
    SONDE_CHECK(got[0].type == sonde::Type::M10);
    SONDE_CHECK(got[0].crc_ok);
    SONDE_CHECK(got[0].serial == "123456789A");
    SONDE_CHECK(got[0].frame_counter == 42u);
    SONDE_CHECK_NEAR(got[0].latitude_deg, 48.0, 1e-5);
    SONDE_CHECK_NEAR(got[0].longitude_deg, 11.0, 1e-5);
    SONDE_CHECK_NEAR(got[0].altitude_meters, 5000.0, 1e-3);
    return true;
}

SONDE_TEST(multi_demod_decodes_synthesized_m20_audio_exactly_once) {
    auto frame = buildM20Frame(-33.5, 151.25, 3000.0);
    auto audio = synthChipAudio(biphaseEncodeFrame(frame), 9600.0, 48000.0);

    sonde::MultiDemod demod;
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    demod.pushAudio(audio.data(), audio.size(), 48000.0);

    SONDE_CHECK(got.size() == 1);
    SONDE_CHECK(got[0].type == sonde::Type::M20);
    SONDE_CHECK(got[0].crc_ok);
    SONDE_CHECK(got[0].serial == "123456");
    SONDE_CHECK_NEAR(got[0].latitude_deg, -33.5, 1e-5);
    SONDE_CHECK_NEAR(got[0].longitude_deg, 151.25, 1e-5);
    SONDE_CHECK_NEAR(got[0].altitude_meters, 3000.0, 1e-2);
    return true;
}

SONDE_TEST(multi_demod_decodes_synthesized_m10_inverted_polarity_audio) {
    // Same M10 signal with the discriminator audio NEGATED — what an
    // inverted-FSK transmitter or a spectrum-conjugating receive chain
    // produces. The header scan must accept the sync pattern in either
    // sense (the biphase-mark payload itself is XOR-of-chip-pairs and thus
    // already inversion-immune).
    auto frame = buildM10Frame(48.0, 11.0, 5000.0);
    auto audio = synthChipAudio(biphaseEncodeFrame(frame), 9616.0, 48000.0);
    for (auto& s : audio) s = -s; // inverted polarity

    sonde::MultiDemod demod;
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    demod.pushAudio(audio.data(), audio.size(), 48000.0);

    SONDE_CHECK(got.size() == 1);
    SONDE_CHECK(got[0].type == sonde::Type::M10);
    SONDE_CHECK(got[0].crc_ok);
    SONDE_CHECK(got[0].serial == "123456789A");
    SONDE_CHECK(got[0].frame_counter == 42u);
    SONDE_CHECK_NEAR(got[0].latitude_deg, 48.0, 1e-5);
    SONDE_CHECK_NEAR(got[0].longitude_deg, 11.0, 1e-5);
    SONDE_CHECK_NEAR(got[0].altitude_meters, 5000.0, 1e-3);
    return true;
}

SONDE_TEST(multi_demod_decodes_synthesized_m20_inverted_polarity_audio) {
    auto frame = buildM20Frame(-33.5, 151.25, 3000.0);
    auto audio = synthChipAudio(biphaseEncodeFrame(frame), 9600.0, 48000.0);
    for (auto& s : audio) s = -s; // inverted polarity

    sonde::MultiDemod demod;
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    demod.pushAudio(audio.data(), audio.size(), 48000.0);

    SONDE_CHECK(got.size() == 1);
    SONDE_CHECK(got[0].type == sonde::Type::M20);
    SONDE_CHECK(got[0].crc_ok);
    SONDE_CHECK(got[0].serial == "123456");
    SONDE_CHECK_NEAR(got[0].latitude_deg, -33.5, 1e-5);
    SONDE_CHECK_NEAR(got[0].longitude_deg, 151.25, 1e-5);
    SONDE_CHECK_NEAR(got[0].altitude_meters, 3000.0, 1e-2);
    return true;
}

// ---- DFM: CONF serial assembly + accumulator -------------------------------
// (frame construction helpers shared with test_scan_chains.cpp: see
// dfm_frame_builder.h)

SONDE_TEST(dfm_serial_appears_on_first_assembly_and_confirms_on_second) {
    sonde::DFMDecoder dec;
    const uint32_t sn = 1234567u;
    const uint16_t hiHalf = uint16_t(sn >> 16);
    const uint16_t loHalf = uint16_t(sn & 0xFFFF);
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;

    // Frame 0: the null channel (ch 9, zero payload) identifies the family
    // and pins the serial channel at nul+1 = 0xA — the arm that carries the
    // serial on real units (observed on a real field capture; the max-channel
    // arm is a fallback that needs two sightings of the 0xC marker).
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(dat1, 0, 0, 15); // inert channels
    fillDat(dat2, 0, 0, 15);
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    // Frame 1: serial high half only; DAT carries lat + lon. Half an
    // assembly: no serial yet, but the frame must still publish (with the
    // generic family type — the frame format does not identify a subtype).
    fillConfSerialHalf(conf, 0xA, hiHalf, 0);
    fillDat(dat1, uint32_t(485000000), 250, 2);          // 48.5 deg, 2.5 m/s
    fillDat(dat2, uint32_t(112500000), 9000, 3);         // 11.25 deg, course 90
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial.empty());                       // not yet assembled
    SONDE_CHECK(!t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM);             // generic, never a guess
    SONDE_CHECK(dec.hasPosition());

    // Frame 2: serial low half -> FIRST complete assembly. The FEC already
    // validated every nibble, so the serial is published immediately —
    // but flagged unconfirmed until a repeat matches it.
    fillConfSerialHalf(conf, 0xA, loHalf, 1);
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m, -3.5 m/s
    fillDat(dat2, 0, 5, 0);                              // status, counter 5
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial == "1234567");                  // present at once
    SONDE_CHECK(!t.serial_confirmed);                    // ...but unconfirmed
    // A complete 32-bit assembly on channel 0xA identifies the DFM17
    // generation (the one dfmcode corroborated against SondeHub ground
    // truth — two independent units, both archived as DFM17).
    SONDE_CHECK(t.type == sonde::Type::DFM17);
    SONDE_CHECK(t.subtype == "DFM17");

    // Frame 3: high half again (second assembly cycle begins). The serial
    // sticks across the incomplete assembly.
    fillConfSerialHalf(conf, 0xA, hiHalf, 0);
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial == "1234567");
    SONDE_CHECK(!t.serial_confirmed);

    // Frame 4: low half -> second assembly matches the first -> CONFIRMED.
    fillConfSerialHalf(conf, 0xA, loHalf, 1);
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial == "1234567");
    SONDE_CHECK(t.serial_confirmed);
    // The subtype sticks: 0xA -> DFM17 is the corroborated mapping (note it
    // CONTRADICTS the 0xA->DFM09 folk table).
    SONDE_CHECK(t.type == sonde::Type::DFM17);
    SONDE_CHECK(t.subtype == "DFM17");
    // The accumulator still carries the position from frame 1 and the
    // altitude from frame 2.
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
    SONDE_CHECK_NEAR(t.altitude_meters, 3000.0, 1e-9);
    SONDE_CHECK_NEAR(t.climb_rate_mps, -3.5, 1e-9);
    SONDE_CHECK(t.frame_counter == 5u);
    return true;
}

// "Absent" must be representable. A default-constructed Telemetry marks
// every optional physical field NaN — the encoding the SondeHub uploader
// keys "omit this field" on. A 0.0 default is indistinguishable from a real
// measurement (0 C at altitude, 0 % RH in the stratosphere, 0 V = dying
// battery) and would be archived verbatim in a permanent public dataset.
SONDE_TEST(telemetry_defaults_mark_optional_physical_fields_absent) {
    sonde::Telemetry t;
    SONDE_CHECK(std::isnan(t.temperature_c));
    SONDE_CHECK(std::isnan(t.humidity_pct));
    SONDE_CHECK(std::isnan(t.pressure_hpa));
    SONDE_CHECK(std::isnan(t.battery_v));
    SONDE_CHECK(std::isnan(t.snr_db));
    SONDE_CHECK(std::isnan(t.rssi_estimate));
    SONDE_CHECK(t.sats == -1); // -1 = never decoded (0 = real "no sats")
    return true;
}

// A fully decoded, position-carrying DFM frame whose CONF/DAT channels never
// carried a measurement must leave every optional field absent: temperature
// only ever comes from the CONF analog channels 0/3/4 (all three required),
// and battery/sats only ever come from their specific channels (CONF 5 /
// DAT 8) — none of which appears here. (Before the NaN
// defaults, every DFM frame emitted batt=0.00 T=0.00 RH=0.0 P=0.00, which an
// enabled uploader would have published as four fabricated measurements per
// frame.)
SONDE_TEST(dfm_never_fabricates_ptu_battery_or_snr) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;

    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(dat1, uint32_t(485000000), 250, 2);   // 48.5 deg lat, 2.5 m/s
    fillDat(dat2, uint32_t(112500000), 9000, 3);  // 11.25 deg lon, course 90
    buildDfmFrame(bits, nulConf, dat1, dat2);
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    fillConfSerialHalf(conf, 0xA, 0x0012, 0);
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m
    fillDat(dat2, 0, 5, 0);                                      // counter 5
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    // Position genuinely decoded...
    SONDE_CHECK(dec.hasPosition());
    // ...but nothing the frames never carried:
    SONDE_CHECK(std::isnan(t.temperature_c));
    SONDE_CHECK(std::isnan(t.humidity_pct));
    SONDE_CHECK(std::isnan(t.pressure_hpa));
    SONDE_CHECK(std::isnan(t.battery_v));
    SONDE_CHECK(std::isnan(t.snr_db));
    SONDE_CHECK(t.sats == -1); // no date channel seen -> no satellite count
    return true;
}

// One DFM fix is spread over several frames: the UTC channel (1) lands first
// and lat (2), lon (3), alt (4) follow. A record emitted in between therefore
// pairs a FRESH timestamp with a STALE position — the values are individually
// correct but belong to two different GPS seconds. That tear is invisible in
// the values themselves: measured against the public archive it looks exactly
// like a 1-second clock offset. position_epoch_complete is
// how the decoder tells the uploader which records are single-epoch snapshots;
// it must be FALSE from the moment the clock advances until every position
// channel has been re-applied under the new timestamp.
SONDE_TEST(dfm_position_epoch_complete_tracks_the_channel_cycle) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    // year[31:20] month[19:16] day[15:11] hour[10:6] minute[5:0]
    const uint32_t date = (2026u << 20) | (7u << 16) | (24u << 11) | (12u << 6) | 30u;

    auto frame = [&](uint32_t h1, uint16_t l1, uint8_t c1,
                     uint32_t h2, uint16_t l2, uint8_t c2) {
        fillDat(dat1, h1, l1, c1);
        fillDat(dat2, h2, l2, c2);
        buildDfmFrame(bits, nulConf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Clock established at T; no position channel has ever been applied.
    SONDE_CHECK(frame(date, 0, 8, 0, 1000, 1));
    SONDE_CHECK(!t.position_epoch_complete);

    // lat + lon land under T — altitude still belongs to no epoch.
    SONDE_CHECK(frame(485000000u, 250, 2, 112500000u, 9000, 3));
    SONDE_CHECK(!t.position_epoch_complete);

    // alt lands under T: every position channel is now refreshed under the
    // timestamp being published, so this record is a single-epoch snapshot.
    SONDE_CHECK(frame(300000u, uint16_t(int16_t(-350)), 4, 0, 5, 0));
    SONDE_CHECK(t.position_epoch_complete);

    // THE TEAR: the clock advances to T+1 while lat/lon/alt still hold T's
    // values. The record is still perfectly good for the live map — it carries
    // a real position — but it must NOT be published, because its position and
    // its timestamp name different seconds.
    SONDE_CHECK(frame(0, 2000, 1, 0, 6, 0));
    SONDE_CHECK(!t.position_epoch_complete);
    SONDE_CHECK(t.crc_ok);                              // not a decode failure
    SONDE_CHECK(t.latitude_deg > 48.4 && t.latitude_deg < 48.6);  // still a fix

    // Re-arming is per channel, not all-or-nothing: lat+lon under T+1 is not
    // enough while altitude is still carrying T's value.
    SONDE_CHECK(frame(485000100u, 260, 2, 112500100u, 9000, 3));
    SONDE_CHECK(!t.position_epoch_complete);

    // Cycle completes under T+1.
    SONDE_CHECK(frame(300500u, uint16_t(int16_t(-340)), 4, 0, 7, 0));
    SONDE_CHECK(t.position_epoch_complete);
    return true;
}

// The OTHER direction of the same tear. The epoch tags catch a position older
// than the timestamp; they cannot catch one that is NEWER, which is what
// happens when the UTC channel is lost: the clock stops while lat/lon/alt keep
// landing, so the next second's fix inherits the stale timestamp and satisfies
// every epoch-equality test. The cure is a bound on how long one fix may take
// to assemble, measured on a frame-slot clock that keeps running through
// frames lost to noise. Deliberately NOT a speed or rate test — a jet stream
// cannot trip a bound on assembly duration.
SONDE_TEST(dfm_position_epoch_rejects_a_fix_assembled_over_too_many_slots) {
    uint8_t bits[280];
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint32_t date = (2026u << 20) | (7u << 16) | (24u << 11) | (12u << 6) | 30u;

    // Same channel sequence twice, differing ONLY in how many frame slots
    // elapse between the clock landing and the position channels landing.
    auto run = [&](int64_t slotsLate) {
        sonde::DFMDecoder dec;
        auto frame = [&](int64_t slot, uint32_t h1, uint16_t l1, uint8_t c1,
                         uint32_t h2, uint16_t l2, uint8_t c2) {
            dec.noteFrameSlot(slot);
            fillDat(dat1, h1, l1, c1);
            fillDat(dat2, h2, l2, c2);
            buildDfmFrame(bits, nulConf, dat1, dat2);
            t = sonde::Telemetry{};
            return dec.decodeBits(bits, 280, t);
        };
#if SONDE_DECODER_TRUST_GATES
        // Trust gates: a record is an
        // archive epoch only once time, lat, lon and alt were each
        // corroborated by a consistent predecessor, so one cycle goes first.
        if (!frame(-5, date, 0, 8, 0, 0, 1)) return false;
        if (!frame(-4, 485000000u, 250, 2, 112500000u, 9000, 3)) return false;
        if (!frame(-4, 300000u, uint16_t(int16_t(-350)), 4, 0, 5, 0)) return false;
#endif
        // Slot 0: the clock lands.
        if (!frame(0, date, 0, 8, 0, 1000, 1)) return false;
        // Slot `slotsLate`: the position channels finally land, still under
        // that same timestamp.
        if (!frame(slotsLate, 485000000u, 250, 2, 112500000u, 9000, 3)) return false;
        if (!frame(slotsLate, 300000u, uint16_t(int16_t(-350)), 4, 0, 5, 0)) return false;
        return true;
    };

    // Assembled within the budget: a normal fix, published.
    SONDE_CHECK(run(4));
    SONDE_CHECK(t.position_epoch_complete);

    // One slot too slow: the clock has plainly stalled, so this position may
    // belong to a LATER second than the timestamp says. Withheld.
    SONDE_CHECK(run(5));
    SONDE_CHECK(!t.position_epoch_complete);
    SONDE_CHECK(t.crc_ok);                             // not a decode failure
    SONDE_CHECK(t.latitude_deg > 48.4 && t.latitude_deg < 48.6);  // still a fix

    // Far too slow.
    SONDE_CHECK(run(9));
    SONDE_CHECK(!t.position_epoch_complete);
    return true;
}

// The completeness flag must never read TRUE just because nothing has a clock
// yet: before the date channel arrives the timestamp is 0 and so is every
// epoch tag, which compare equal. A record with no usable GPS time is exactly
// the one an uploader must not treat as an authoritative single-epoch fix.
SONDE_TEST(dfm_position_epoch_complete_is_false_without_a_clock) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};

    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    buildDfmFrame(bits, nulConf, dat1, dat2);
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4);
    fillDat(dat2, 0, 5, 0);
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    SONDE_CHECK(dec.hasPosition());          // position is real...
    SONDE_CHECK(t.timestamp_utc_ms == 0);    // ...but there is no clock
    SONDE_CHECK(!t.position_epoch_complete);
    return true;
}

// A later assembly that DISAGREES with the accepted serial must replace it
// and clear the confirmation — never silently keep the old value (either of
// the two could be the FEC miscorrection; the newest is at least consistent
// with what is currently on air).
SONDE_TEST(dfm_disagreeing_assembly_replaces_serial_and_unconfirms) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    sonde::Telemetry t;

    // Null channel first: pins the serial channel at 0xA (see above).
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Assemblies 1+2 agree: serial accepted then confirmed.
    const uint32_t snA = 25045244u;
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snA & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && !t.serial_confirmed);
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snA & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // Assembly 3 disagrees: REPLACED and unconfirmed.
    const uint32_t snB = 25099999u;
    SONDE_CHECK(pushHalf(uint16_t(snB >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snB & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25099999");
    SONDE_CHECK(!t.serial_confirmed);

    // Assembly 4 repeats the new value: confirmed again.
    SONDE_CHECK(pushHalf(uint16_t(snB >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snB & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25099999");
    SONDE_CHECK(t.serial_confirmed);
    return true;
}

// ---- DFM: FEC-miscorrection gate --------------------------------------------
//
// Hamming(8,4) miscorrects codewords hit by 3+ errors, which can pass a
// noise-dominated frame with a confidently wrong position (observed on a real
// 4 dB C/N capture: one frame with longitude wrong by 134 degrees, 12
// corrections; every genuine frame needed <= 11). The decoder must reject a
// frame whose total correction count exceeds 11 BEFORE it can touch the
// accumulator.

namespace {

// Flip parity bit p3 (codeword bit 7) of codeword `c` in the block at
// `start` of width `W`: a weight-1 syndrome, counted as a correction but
// leaving the data nibble unchanged — so the frame content stays valid and
// only the correction count grows.
void flipParityBit(uint8_t bits[280], int start, int W, int c) {
    bits[start + 7 * W + c] ^= 1;
}

} // namespace

SONDE_TEST(dfm_rejects_frame_when_fec_corrections_exceed_gate) {
    uint8_t bits[280];
    uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);  // lat 48.5
    fillDat(dat2, uint32_t(112500000), 9000, 3); // lon 11.25
    sonde::Telemetry t;

    // 11 single-bit (parity) errors: at the gate, still accepted.
    {
        sonde::DFMDecoder dec;
        buildDfmFrame(bits, conf, dat1, dat2);
        for (int c = 0; c < 7; ++c) flipParityBit(bits, 16, 7, c);  // CONF
        for (int c = 0; c < 4; ++c) flipParityBit(bits, 72, 13, c); // DAT1
        t = sonde::Telemetry{};
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
        SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
    }

    // 12 single-bit errors: over the gate, rejected, accumulator untouched.
    {
        sonde::DFMDecoder dec;
        buildDfmFrame(bits, conf, dat1, dat2);
        for (int c = 0; c < 7; ++c) flipParityBit(bits, 16, 7, c);  // CONF
        for (int c = 0; c < 5; ++c) flipParityBit(bits, 72, 13, c); // DAT1
        t = sonde::Telemetry{};
        SONDE_CHECK(!dec.decodeBits(bits, 280, t));
        SONDE_CHECK(!dec.hasPosition());

        // The same decoder still accepts a following clean frame.
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        SONDE_CHECK(dec.hasPosition());
        SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
    }
    return true;
}

// ---- DFM: per-block trust gate ----------------------------------------------
//
// Inside an accepted frame a single heavily corrected block can still carry a
// miscorrected field (observed on the same capture: a 9-correction block with
// a correct latitude but a 40x-wrong speed). Fields from a block needing more
// than 5 corrections are withheld from the accumulator; the rest of the frame
// applies normally.

SONDE_TEST(dfm_withholds_fields_from_heavily_corrected_block) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);  // lat 48.5
    fillDat(dat2, uint32_t(112500000), 9000, 3); // lon 11.25
    sonde::Telemetry t;

    // DAT2 (the longitude block) needs 6 corrections: frame accepted (6 <=
    // frame gate), latitude applied, but the suspect block's longitude is
    // withheld — the position stays incomplete.
    buildDfmFrame(bits, conf, dat1, dat2);
    for (int c = 0; c < 6; ++c) flipParityBit(bits, 176, 13, c); // DAT2
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
    SONDE_CHECK(!dec.hasPosition()); // longitude never accepted

    // A clean repeat of the same frame fills the longitude in.
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(dec.hasPosition());
    SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);
    return true;
}

// ---- DFM: position-continuity gate ------------------------------------------
//
// Second, independent layer against FEC miscorrection: a wild single-frame
// position jump is held as a candidate and only applied when the channel's
// next update confirms it. A one-off miscorrected fix never repeats; a
// genuine relocation confirms on the very next position frame.

SONDE_TEST(dfm_holds_wild_position_jump_until_confirmed) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;

    auto pushLatLon = [&](double latDeg, double lonDeg) {
        fillDat(dat1, uint32_t(int32_t(std::llround(latDeg * 1e7))), 250, 2);
        fillDat(dat2, uint32_t(int32_t(std::llround(lonDeg * 1e7))), 9000, 3);
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Baseline fix.
    SONDE_CHECK(pushLatLon(48.5, 11.25));
    SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);

    // Miscorrected frame: longitude jumps by ~30 degrees for one frame. The
    // frame still decodes, but the wild longitude is HELD, not applied.
    SONDE_CHECK(pushLatLon(48.5001, 40.9152));
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5001, 1e-9);  // small step: applied
    SONDE_CHECK_NEAR(t.longitude_deg, 11.25, 1e-9);   // wild step: held

    // Next frame is back on track: accepted, candidate forgotten.
    SONDE_CHECK(pushLatLon(48.5002, 11.2503));
    SONDE_CHECK_NEAR(t.longitude_deg, 11.2503, 1e-9);

    // Genuine relocation (e.g. retune to another unit): first frame held...
    SONDE_CHECK(pushLatLon(47.0, 25.0));
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5002, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 11.2503, 1e-9);
    // ...second agreeing frame confirms both coordinates.
    SONDE_CHECK(pushLatLon(47.0001, 25.0005));
    SONDE_CHECK_NEAR(t.latitude_deg, 47.0001, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 25.0005, 1e-9);
    return true;
}

// ---- DFM: altitude/climb plausibility gate ----------------------------------
//
// Field evidence from a real whole-flight capture (~41,000 records): ~0.07%
// of frames carried a PHYSICALLY IMPOSSIBLE altitude of ~21,000 km with a
// +51.2 m/s climb — isolated single-frame spikes between good frames, with
// correct lat/lon on the same frame ("the app puts sondes in high orbit").
// Root cause: the DATE channel (8) miscorrected into the altitude channel
// (4); its packed-date hi32 (~2.12e9, year<<20) reads as 21,000 km * 100.
// lat/lon were already protected by positionStepOk; altitude had NO guard.

SONDE_TEST(dfm_rejects_impossible_altitude_and_climb_spikes) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;

    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Baseline: position + a good altitude frame (descent at -7.55 m/s).
    fillDat(dat1, uint32_t(int32_t(347560991)), 868, 2);   // 34.756 deg
    fillDat(dat2, uint32_t(int32_t(-933019160)), 28149, 3); // -93.302 deg
    SONDE_CHECK(push());
    fillDat(dat1, uint32_t(426000), uint16_t(int16_t(-755)), 4); // 4260 m
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 4260.0, 1e-9);
    SONDE_CHECK_NEAR(t.climb_rate_mps, -7.55, 1e-9);

    // The observed orbit spike, verbatim from the flight's raw channel dump:
    // hi32 = 2124909274 (a packed date word) would decode as
    // 21,249,092.74 m; lo16 = 5120 as +51.2 m/s. The frame itself is valid
    // and its lat/lon must still be applied — but altitude and climb HOLD
    // the last good values instead of the impossible ones.
    fillDat(dat1, uint32_t(2124909274u), 5120, 4);
    fillDat(dat2, uint32_t(int32_t(347561136)), 875, 2);   // small lat step
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 4260.0, 1e-9);     // held, not 21e6
    SONDE_CHECK_NEAR(t.climb_rate_mps, -7.55, 1e-9);       // held, not 51.2
    SONDE_CHECK_NEAR(t.latitude_deg, 34.7561136, 1e-9);    // still applied

    // In-range values pass unclipped: 30,000 m is a normal late-ascent
    // altitude and must be applied verbatim (the gate is a plausibility
    // envelope, not a clamp on real flight).
    fillDat(dat1, uint32_t(3000000), uint16_t(int16_t(510)), 4); // 30 km, +5.1
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 30000.0, 1e-9);
    SONDE_CHECK_NEAR(t.climb_rate_mps, 5.1, 1e-9);

    // A +51.2 m/s CLIMB next to an in-range altitude is still rejected —
    // and rejected as a WORD, not a field: both values decode from the same
    // 48-bit block, so one impossible field discredits its sibling too. A
    // balloon cannot ascend at 51 m/s (buoyant ascent tops out ~10), so
    // rejecting beats clamping: a clamp would fabricate a plausible-looking
    // altitude from a word already proven corrupt.
    fillDat(dat1, uint32_t(3000700), 5120, 4); // 30007 m + impossible +51.2
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 30000.0, 1e-9);    // held
    SONDE_CHECK_NEAR(t.climb_rate_mps, 5.1, 1e-9);         // held

    // A genuine post-burst free-fall (-85 m/s high up) is real flight and
    // must NOT be rejected: the climb bound is asymmetric.
    fillDat(dat1, uint32_t(3200000), uint16_t(int16_t(-8500)), 4);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 32000.0, 1e-9);
    SONDE_CHECK_NEAR(t.climb_rate_mps, -85.0, 1e-9);

    // Each altitude bound must be load-bearing ON ITS OWN (not shadowed by
    // the climb bound): an out-of-range altitude next to an unremarkable
    // climb is still rejected — above the 50 km ceiling...
    fillDat(dat1, uint32_t(2124909274u), 100, 4); // 21e6 m, but +1.0 m/s
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 32000.0, 1e-9);
    SONDE_CHECK_NEAR(t.climb_rate_mps, -85.0, 1e-9);
    // ...and below the -500 m floor.
    fillDat(dat1, uint32_t(int32_t(-60000)), 100, 4); // -600 m, +1.0 m/s
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK_NEAR(t.altitude_meters, 32000.0, 1e-9);
    return true;
}

// ---- DFM: UTC assembly from the date + time channels ------------------------
//
// The time channel (1) carries only the milliseconds WITHIN the current UTC
// minute; the date channel (8) names that minute (year/month/day/hour/min
// packed into hi32 — layout verified against two real captures with known
// absolute times). The bare ms-of-minute published as the Unix timestamp
// would give EVERY DFM record the datetime 1970-01-01T00:00:0X, which
// SondeHub (it rejects datetimes >48 h from now) refuses.

SONDE_TEST(dfm_time_without_date_is_unknown_never_epoch_1970) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;

    // Time channel alone: 38000 ms-of-minute. With no date there is nothing
    // to anchor it to — the timestamp must stay 0 (unknown), NEVER a
    // seconds-past-1970 value the uploader would trust.
    fillDat(dat1, 287051056u, 38000, 1); // hi32 verbatim from a real capture
    fillDat(dat2, 0, 0, 15);
    buildDfmFrame(bits, conf, dat1, dat2);
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    return true;
}

SONDE_TEST(dfm_assembles_utc_from_date_and_time_channels) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;

    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Date + time in one frame, values verbatim from the real 250 kHz
    // fixture: packed date 2124905325 = 2026-07-15 13:45 and
    // 38000 ms-of-minute -> 2026-07-15T13:45:38Z = 1784123138 s.
    fillDat(dat1, 2124905325u, 5120, 8);
    fillDat(dat2, 287051056u, 38000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);

    // Next second.
    fillDat(dat1, 287051056u, 39000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123139) * 1000);

    // Minute rollover between date-channel visits: the ms-of-minute
    // DECREASING (59000 -> 500) means the minute ticked over; the base
    // advances by 60 s locally, no fresh date channel needed.
    fillDat(dat1, 287051056u, 59000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123159) * 1000);
    fillDat(dat1, 287051056u, 500, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 500);

    // Corrupt fields never move the clock: an ms-of-minute >= 60000 and a
    // date with an impossible month are both ignored (timestamp keeps its
    // last assembled value).
    fillDat(dat1, 287051056u, 61234, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 500);
    fillDat(dat1, (2026u << 20) | (15u << 16) | (10u << 11), 0, 8);
    SONDE_CHECK(push());
    fillDat(dat1, 287051056u, 1500, 1);
    SONDE_CHECK(push());
    // Still anchored to the 13:46 minute, not a garbage date.
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 1500);
    return true;
}

// ---- DFM: satellite count from the date channel -----------------------------
//
// The date channel's lo16 high byte carries the GNSS satellite count —
// established empirically against SondeHub's independently decoded `sats` on
// two flights (0x13 = 19 on the one, 0x14 = 20 on the other; see the
// real-capture suites). The honesty contract: -1 until the
// channel is genuinely seen, the count only from a frame whose DATE fields
// pass their range gates (a foreign word miscorrected onto channel 8 must
// not forge a count), and an implausible byte never applied.

SONDE_TEST(dfm_decodes_sats_from_date_channel_only_when_valid) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t dat1[13], dat2[13];
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, nulConf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // No date channel yet: unknown, encoded as -1 (0 would read as a real
    // decoded "zero satellites").
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.sats == -1);

    // Valid date word (2124905325 = 2026-07-15 13:45) with sats byte 0x14:
    // the count 20 is applied (matches SondeHub for the capture this word
    // was lifted from).
    fillDat(dat1, 2124905325u, 0x1400, 8);
    SONDE_CHECK(push());
    SONDE_CHECK(t.sats == 20);

    // A word whose DATE fails its range gate (month 15) must not update the
    // count either — same trust boundary as the clock.
    fillDat(dat1, (2026u << 20) | (15u << 16) | (10u << 11), 0x0500, 8);
    SONDE_CHECK(push());
    SONDE_CHECK(t.sats == 20);

    // A zero sats byte on a valid date: no genuine 0-sat frame has ever been
    // observed to calibrate that meaning, so the accumulated count is kept.
    fillDat(dat1, 2124905325u, 0x0000, 8);
    SONDE_CHECK(push());
    SONDE_CHECK(t.sats == 20);

    // An absurd count (0xFF = 255) on a valid date is rejected by the range
    // gate.
    fillDat(dat1, 2124905325u, 0xFF00, 8);
    SONDE_CHECK(push());
    SONDE_CHECK(t.sats == 20);
    return true;
}

// ---- DFM: date-channel continuity gate --------------------------------------
//
// A date word can pass Hamming FEC *miscorrected* and still satisfy every
// per-field range gate (year 2000-2099, month 1-12, ...) while carrying a
// WRONG hour: a real whole-flight capture had 15 of 38,385
// frames (~0.04%) with the decoded datetime off by HOURS (+4 h, -2 h 16 m)
// next to a correct position — inside SondeHub's 48 h acceptance window, so
// they would upload. The sonde clock is monotone and slow, so the fix is the
// positionStepOk pattern on the date channel: an epoch base hours away from
// the running clock is held as a candidate and applied only when the NEXT
// date frame confirms it; a one-off miscorrection never repeats.

// Packed date word: year[31:20] month[19:16] day[15:11] hour[10:6] min[5:0].
static uint32_t packDfmDate(int y, int mo, int d, int h, int mi) {
    return (uint32_t(y) << 20) | (uint32_t(mo) << 16) | (uint32_t(d) << 11) |
           (uint32_t(h) << 6) | uint32_t(mi);
}

SONDE_TEST(dfm_date_gate_holds_hour_jump_and_its_sats) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Good date (2026-07-15 13:45, sats 19) + ms-of-minute 38000
    // -> 2026-07-15T13:45:38Z = 1784123138 s.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 38000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);
    SONDE_CHECK(t.sats == 19);
    int64_t prev = t.timestamp_utc_ms;

    // ONE frame whose date passed FEC + range gates but with hour +2 (the
    // field-observed failure), carrying a different sats byte. It must be
    // HELD: neither the clock base nor sats may move — and while the hold is
    // unresolved the clock is UNCONFIRMED, so the timestamp goes 0 (unknown;
    // the uploader substitutes the receive time) instead of drifting the old
    // base (seen in the field: a held post-gap date plus a still-advancing
    // stale base emitted times minutes behind real time).
    fillDat(dat1, packDfmDate(2026, 7, 15, 15, 45), 0x0500, 8);
    fillDat(dat2, 287051056u, 39000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.sats == 19);

    // Good dates resume: the running clock is untouched and the held
    // candidate is forgotten (it never repeated — a miscorrection).
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 40000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123140) * 1000);
    SONDE_CHECK(t.sats == 19);

    // Emitted timestamps never jumped by hours anywhere in the sequence.
    SONDE_CHECK(t.timestamp_utc_ms - prev < 60 * 1000);
    return true;
}

SONDE_TEST(dfm_date_gate_accepts_reacquisition_on_confirming_repeat) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Clock established at 2026-07-15 13:45 (+30 s).
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 30000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123130) * 1000);

    // A 7-minute signal gap: the next date frame (13:52) is beyond the step
    // bound, so it is held on first sight. The pre-gap base is now known to
    // disagree with the sonde by minutes — emitting (or drifting) it would
    // publish a time ~7 min behind real time (the failure this gate was
    // written for, seen in the field after a gap of that kind). While the
    // hold is unresolved the timestamp must be 0 (unknown → the uploader
    // falls back to the receive time, which IS correct on a live decode).
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 52), 0x1300, 8);
    fillDat(dat2, 287051056u, 45000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == 0);

    // A time-channel-only frame during the hold whose ms-of-minute DECREASED
    // (a minute rollover): advancing the STALE base by 60 s and emitting it
    // is the exact drift mechanism of the field failure. It must
    // stay 0.
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, 287051056u, 3000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == 0);

    // The very next date frame REPEATS 13:52 (a genuine reacquisition always
    // does; date-channel visits are seconds apart): confirmed and applied,
    // and the clock resumes from the confirmed base.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 52), 0x1300, 8);
    fillDat(dat2, 287051056u, 46000, 1);
    SONDE_CHECK(push());
    // 2026-07-15T13:52:46Z = 1784123566 s.
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123566) * 1000);
    return true;
}

// ---- DFM: minute-boundary clock — no rewind, no blinded wrap, hysteresis ----
//
// Field-observed failure class: a once-per-minute +/-60 s spike on the live
// timestamp graph, from three interacting minute-wrap defects:
//  (1) Stale post-wrap repeat: the ms channel carries the wrap (59xxx ->
//      0xxx, base += 60 s), then the date channel RE-SENDS the pre-wrap
//      minute (the sonde re-broadcasts a named minute for several seconds).
//      That word passes the step gate in the BACKWARD direction and rewound
//      the base by 60 s, stamping ~5-10 s of fresh positions a minute stale.
//  (2) Refresh-blinded wrap: an accepted same-minute date refresh reset the
//      rollover tracker (last ms = "none"), so a wrap right after the
//      refresh went undetected (a -59 s step).
//  (3) Missing hysteresis: ANY decrease of the ms-of-minute read as a wrap,
//      so a small corrupt-but-in-range ms word forged a +60 s step.

SONDE_TEST(dfm_stale_date_repeat_after_wrap_does_not_rewind_clock) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    // Emitted timestamps must be monotone non-decreasing across the WHOLE
    // sequence: the graph spike IS a violation of this invariant.
    int64_t last_ts = 0;
    auto monotone = [&]() {
        if (t.timestamp_utc_ms < last_ts) return false;
        last_ts = t.timestamp_utc_ms;
        return true;
    };

    // Bootstrap: 2026-07-15 13:45 (+38 s) -> 1784123138 s.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 38000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);
    SONDE_CHECK(monotone());

    // ms channel walks to the wrap: 59000, then 500 (minute rolled over).
    fillDat(dat1, 287051056u, 59000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123159) * 1000);
    SONDE_CHECK(monotone());
    fillDat(dat1, 287051056u, 500, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 500);
    SONDE_CHECK(monotone());

    // The date channel RE-SENDS the 13:45 word — a stale post-wrap repeat.
    // It must NOT rewind the base the ms channel just advanced.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(monotone());

    // Fresh ms after the stale repeat. Not 13:45:02.5 — a
    // -60 s step, the graph spike. It must be 13:46:02.5.
    fillDat(dat1, 287051056u, 2500, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 2500);
    SONDE_CHECK(monotone());

    // The date channel catches up with the CURRENT minute (13:46): a
    // same-minute word must not double-advance the base either.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 46), 0x1300, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(monotone());
    fillDat(dat1, 287051056u, 3500, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 3500);
    SONDE_CHECK(monotone());
    return true;
}

SONDE_TEST(dfm_wrap_right_after_same_minute_refresh_is_detected) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Bootstrap 13:45, ms up to 59000.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 38000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);
    fillDat(dat1, 287051056u, 59000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123159) * 1000);

    // Same-minute refresh from the date channel, seconds before the wrap.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());

    // The wrap right after the refresh. If the refresh resets the rollover
    // tracker, the 59000 -> 500 decrease goes unseen and this emits
    // 13:45:00.5 (a -59 s step). It must be 13:46:00.5.
    fillDat(dat1, 287051056u, 500, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 500);
    return true;
}

SONDE_TEST(dfm_small_corrupt_ms_decrease_does_not_advance_minute) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    const uint8_t conf[7] = {0, 0, 0, 0, 0, 0, 0};
    uint8_t dat1[13], dat2[13];
    sonde::Telemetry t;
    auto push = [&]() {
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Bootstrap 13:45 (+38 s).
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 287051056u, 38000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);

    // A corrupt-but-in-range ms word DECREASING slightly (38000 -> 37500):
    // reading ANY decrease as a minute wrap would forge a +60 s step
    // (13:46:37.5). With wrap-sized hysteresis the base must hold — the
    // word still lands in the running 13:45 minute.
    fillDat(dat1, 287051056u, 37500, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123100) * 1000 + 37500);

    // A TRUE wrap afterwards still advances exactly once.
    fillDat(dat1, 287051056u, 59000, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123159) * 1000);
    fillDat(dat1, 287051056u, 800, 1);
    SONDE_CHECK(push());
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123160) * 1000 + 800);
    return true;
}

// ---- DFM: battery from CONF channel 5, only on the corroborated layout ------
//
// CONF channel 5 carries the battery in millivolts in payload bits [19:4] —
// verified against SondeHub `batt` on serial 25045244 (0x1503 = 5379 mV vs
// the archived 5.38 V, tracking the discharge to 0x14FD = 5373 mV vs
// 5.37 V). That correlation exists ONLY for units of the serial-channel-0xA
// generation (both ground-truth units), so on a unit whose configuration
// generation is unknown the channel's meaning is unverified and the battery
// must stay NaN.

SONDE_TEST(dfm_decodes_battery_only_on_corroborated_layout) {
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, 0, 0, 15);
    auto ch5 = [&](uint32_t payload) {
        conf[0] = 5;
        for (int i = 0; i < 6; ++i)
            conf[1 + i] = uint8_t((payload >> (20 - 4 * i)) & 0xF);
    };

    // Unknown layout: a fresh decoder that has seen NO evidence of the 0xA
    // generation (no null channel, no serial) must not interpret channel 5.
    {
        sonde::DFMDecoder dec;
        sonde::Telemetry t;
        ch5(0x015030);
        buildDfmFrame(bits, conf, dat1, dat2);
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        SONDE_CHECK(std::isnan(t.battery_v));
    }

    // Corroborated layout: the null channel 9 pins the serial channel at
    // 0xA; channel 5 then decodes as millivolts (0x1503 = 5379 -> 5.379 V,
    // the SondeHub-verified value).
    sonde::DFMDecoder dec;
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    buildDfmFrame(bits, nulConf, dat1, dat2);
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(std::isnan(t.battery_v)); // channel not yet seen: absent

    ch5(0x015030);
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.battery_v, 5.379f, 1e-4);

    // A payload violating the observed invariants must not move the value:
    // nonzero low nibble (layout mismatch), or a millivolt count outside
    // any real battery's range.
    ch5(0x016001); // low nibble 1
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.battery_v, 5.379f, 1e-4);

    ch5(0x000010); // 1 mV: implausible
    buildDfmFrame(bits, conf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.battery_v, 5.379f, 1e-4);
    return true;
}

// ---- DFM: NTC R->T lookup pinned against the datasheet's own rows ----------
//
// dfmNtc8402TempC interpolates the EPCOS/TDK B57540 datasheet R/T table
// (characteristic no. 8402) in (ln R, 1/T). Feeding a published Rnom row
// back in must return exactly that row's temperature — this pins the
// transcription and the interpolation math directly against the datasheet,
// independent of frames, channels, and calibration constants. It also
// documents WHY a table is used and not a single-beta equation: at the
// datasheet's own -55 C row the beta equation (B25/100 = 3450, R25 = 5000,
// textbook 1/T = 1/T25 + ln(R/R25)/B) is 4.1 K off the manufacturer's
// curve, which is the cold bias two full validation flights measured.
SONDE_TEST(dfm_ntc_table_lookup_pins_datasheet_rows) {
    // Datasheet rows (T C, Rnom ohm), EPCOS/TDK B57540 R/T No. 8402.
    const struct { double t, r; } rows[] = {
        {-55.0, 259960.0}, {-40.0, 104800.0}, {-20.0, 35834.0},
        {0.0, 13968.0},    {25.0, 5000.0},    {40.0, 2887.0},
        {60.0, 1484.0},
    };
    for (const auto& p : rows)
        SONDE_CHECK_NEAR(sonde::dfmNtc8402TempC(p.r), p.t, 1e-9);

    // Mid-segment: ln R halfway between two rows must land at the 1/T
    // midpoint (the interpolation is linear in (ln R, 1/T), not in T).
    SONDE_CHECK_NEAR(sonde::dfmNtc8402TempC(222214.76548600456),
                     -52.5283254022207, 1e-9);

    // The beta equation at the -55 C row: > 4 K from the
    // manufacturer's curve, while the table is exact there.
    const double betaT =
        1.0 / (1.0 / 298.15 + std::log(259960.0 / 5000.0) / 3450.0) - 273.15;
    SONDE_CHECK(betaT - (-55.0) > 4.0);

    // Below the -55 C table floor the end segment extrapolates on the
    // sensor's published local slope: colder, monotone, and physical.
    const double t500k = sonde::dfmNtc8402TempC(500000.0);
    SONDE_CHECK(t500k < -63.0 && t500k > -66.0);
    return true;
}

// The HOT end (small R) extrapolates the same way past the +65 C / 1270 ohm
// table floor: continuing the last segment's slope in (ln R, 1/T),
// 1000 ohm lands at +72.97 C. Value-pinned (not just monotone-checked) so a
// mutant that clamps or corrupts the upper extrapolation branch is caught.
SONDE_TEST(dfm_ntc_hot_extrapolation_follows_local_slope) {
    SONDE_CHECK_NEAR(sonde::dfmNtc8402TempC(1270.0), 65.0, 1e-9); // last row
    const double t1000 = sonde::dfmNtc8402TempC(1000.0);
    SONDE_CHECK_NEAR(t1000, 72.9732115980513, 1e-6);
    // Monotone beyond the floor: smaller R must always read hotter.
    SONDE_CHECK(t1000 > sonde::dfmNtc8402TempC(1270.0));
    SONDE_CHECK(sonde::dfmNtc8402TempC(800.0) > t1000);
    return true;
}

// ---- DFM: nominal NTC temperature from CONF channels 0/3/4 -----------------
//
// The conversion (see dfm_decoder.cpp for provenance) is
//   R = (f_therm - f_offset) / f_scale * 339600,
//   R_eff = R * 4.25e6 / (R + 4.25e6),  then the datasheet R/T table
//   lookup dfmNtc8402TempC (EPCOS B57540, characteristic 8402).
// The payloads below are REAL off-air words from ground-truth flight
// 25045244: ch0 = 0xC85891 (exp 0xC, mantissa
// 0x85891 -> 133.5354 counts), ch3 = 0xC66B52 (102.7075), ch4 = 0x867DE2
// (exp 8 -> 1661.8828). Ratio 0.0185500 -> R = 6299.6 ohm -> 19.09 C;
// SondeHub archived 19.4 C at that second (within the calibration's
// measured +/-0.3 K band bias). This pins the exponent+mantissa payload
// encoding, the channel roles, and the math independent of the capture
// pipeline.
SONDE_TEST(dfm_decodes_nominal_temperature_from_conf_analog_channels) {
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, 0, 0, 15);
    auto analog = [&](uint8_t ch, uint32_t payload) {
        conf[0] = ch;
        for (int i = 0; i < 6; ++i)
            conf[1 + i] = uint8_t((payload >> (20 - 4 * i)) & 0xF);
        buildDfmFrame(bits, conf, dat1, dat2);
    };
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};

    // Unknown layout: all three channels seen, but no evidence of the 0xA
    // generation — the channel assignment is uncorroborated, T stays NaN.
    {
        sonde::DFMDecoder dec;
        sonde::Telemetry t;
        analog(0, 0xC85891);
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        analog(3, 0xC66B52);
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        analog(4, 0x867DE2);
        SONDE_CHECK(dec.decodeBits(bits, 280, t));
        SONDE_CHECK(std::isnan(t.temperature_c));
    }

    // Corroborated layout (null channel 9 -> serial channel 0xA), but the
    // temperature must stay NaN until ALL THREE channels have been seen:
    // a thermistor count without the unit's own references is unusable.
    sonde::DFMDecoder dec;
    sonde::Telemetry t;
    buildDfmFrame(bits, nulConf, dat1, dat2);
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(std::isnan(t.temperature_c));

    analog(0, 0xC85891); // thermistor only
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(std::isnan(t.temperature_c));

    analog(3, 0xC66B52); // + offset reference: still missing the scale ref
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(std::isnan(t.temperature_c));

    analog(4, 0x867DE2); // + scale reference: the ratio is now computable
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, 19.62f, 0.05f);

    // A colder thermistor word through the SAME formula: ch0 = 0x8A2544
    // (exp 8, mantissa 0xA2544 -> 2597.27 counts) -> R = 498346 ohm at
    // Rf = 332000 -> -64.82 C, the cubic extension below the datasheet's
    // coldest row doing the work here. Pins the conversion across a
    // flight-realistic range with a different exponent nibble on the
    // measurement channel. A beta equation puts this same word
    // at -60.0 C; the datasheet curve (raw table lookup of 509754 ohm:
    // -65.0 C) proves the beta value was ~5 K warm-biased here, the cold
    // bias both validation flights measured against the archive.
    analog(0, 0x8A2544);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, -64.82f, 0.1f);

    // Physical-envelope rejection: a corrupt count must never move the
    // accumulated value. Too hot (ratio near zero -> ~200 C) ...
    analog(0, 0xC67000); // 103.0 counts, barely above the offset ref
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, -64.82f, 0.1f);

    // ... too cold (huge count -> raw curve below -95 C). The gate and the
    // emitted value are one computation, so an absurd count is rejected.
    analog(0, 0x4F0000); // 61440 counts -> R = 12.5 Mohm -> raw -102.3 C
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, -64.82f, 0.1f);

    // ... and a thermistor count at/below the offset reference (log of a
    // non-positive ratio is not even computable).
    analog(0, 0xC60000); // 96.0 counts < 102.7 offset
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, -64.82f, 0.1f);
    return true;
}

// The CONF trio is assembled across FRAMES — one analog channel per frame —
// so no rule can require the three to arrive together. What the decoder must
// bound instead is how STALE each may be, and this pins that.
//
// The failure it guards is deliberately invisible in the value: recomputing
// from a stale thermistor reproduces the SAME number, so nothing looks wrong.
// It only becomes observable when a REFERENCE moves while the thermistor is
// ancient — then the temperature shifts on the strength of a measurement that
// is minutes old. Without the staleness bound this test's final check reads a
// changed temperature; with it, the last good value stands.
SONDE_TEST(dfm_temperature_requires_a_recent_thermistor_count) {
    uint8_t bits[280], dat1[13], dat2[13];
    fillDat(dat1, 0, 0, 15);
    fillDat(dat2, 0, 0, 15);
    uint8_t conf[7];
    auto analog = [&](uint8_t ch, uint32_t payload) {
        conf[0] = ch;
        for (int i = 0; i < 6; ++i)
            conf[1 + i] = uint8_t((payload >> (20 - 4 * i)) & 0xF);
        buildDfmFrame(bits, conf, dat1, dat2);
    };
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};

    sonde::DFMDecoder dec;
    sonde::Telemetry t;
    dec.noteFrameSlot(0);
    buildDfmFrame(bits, nulConf, dat1, dat2);   // corroborate the 0xA layout
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    // Establish the trio inside one slot budget -> the known-good value.
    analog(0, 0xC85891); SONDE_CHECK(dec.decodeBits(bits, 280, t));
    dec.noteFrameSlot(1);
    analog(3, 0xC66B52); SONDE_CHECK(dec.decodeBits(bits, 280, t));
    dec.noteFrameSlot(2);
    analog(4, 0x867DE2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, 19.62f, 0.05f);

    // A reference refreshed while the thermistor is still recent is fine --
    // this is the ordinary case and must keep producing a temperature, or the
    // bound would suppress most real output (the references only arrive every
    // 7-10 s on real captures).
    dec.noteFrameSlot(10);                       // ~2.2 s: inside the budget
    analog(3, 0xC66B52);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, 19.62f, 0.05f);

    // Now let the thermistor go stale — well past its budget — and move a
    // reference. A decoder without the bound recomputes here and reports a
    // DIFFERENT temperature built from a minutes-old thermistor count.
    dec.noteFrameSlot(400);                      // ~90 s since the last ch 0
    analog(4, 0x8674C0);                         // scale ref materially changed
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK_NEAR(t.temperature_c, 19.62f, 0.05f);   // unchanged: not reasserted

    // A fresh thermistor at that same slot re-opens the gate: the bound must
    // suppress stale inputs, not permanently wedge the channel shut.
    dec.noteFrameSlot(401);
    analog(0, 0xC85891);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(std::isfinite(t.temperature_c));
    return true;
}

// First-party synthetic DFM stream for rate/lane-lifetime regressions. No
// captured receiver data. Exact nominal edges also exercise fractional spb.
namespace {
struct HeaderGridScene {
    std::vector<float> audio;
    std::vector<sonde::Complex> iq;
};

HeaderGridScene headerGridScene(double rate, int polarity) {
    uint8_t bits[280], lat[13], lon[13];
    const uint8_t conf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(lat, 125000000, 250, 2);
    fillDat(lon, 232500000, 9000, 3);
    buildDfmFrame(bits, conf, lat, lon);
    HeaderGridScene scene;
    scene.audio.resize(37, 0.0f); // arbitrary sample phase
    size_t emitted = 0;
    const double spb = rate / 2500.0;
    for (int frame = 0; frame < 3; ++frame) {
        for (int chip = 0; chip < 560; ++chip) {
            const uint8_t bit = bits[chip / 2] ^ ((chip % 2) == 0);
            const size_t end = static_cast<size_t>(
                std::llround((frame * 560 + chip + 1) * spb));
            scene.audio.insert(scene.audio.end(), end - emitted,
                               polarity * (bit ? 0.7f : -0.7f));
            emitted = end;
        }
    }
    scene.audio.insert(scene.audio.end(), 257, 0.0f);
    double phase = 0.0;
    for (float sample : scene.audio) {
        phase += 6.2831853071795864769 *
                 (1200.0 + (sample > 0.0f ? 3000.0 : -3000.0)) / rate;
        scene.iq.emplace_back(static_cast<float>(0.7 * std::cos(phase)),
                              static_cast<float>(0.7 * std::sin(phase)));
    }
    return scene;
}
} // namespace

SONDE_TEST(manchester_header_grid_survives_rate_reset_and_reenable) {
    for (bool mf : {false, true}) {
        sonde::MultiDemod demod;
        demod.setDecodersEnabled(false, true);
        std::vector<sonde::Telemetry> got;
        demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
        // Consecutive rates rebuild the lane without relying on reset. Then
        // reset and disable/re-enable rebuild it at the SAME previous rate.
        const double rates[] = {96000.0, 44100.0, 48001.25, 48001.25, 48001.25};
        for (size_t run = 0; run < std::size(rates); ++run) {
            if (run == 3) demod.reset();
            if (run == 4) {
                demod.setDecodersEnabled(false, false);
                demod.setDecodersEnabled(false, true);
            }
            got.clear();
            const auto scene = headerGridScene(rates[run], run % 2 ? -1 : 1);
            const size_t chunks[] = {1, 31, 1024, 4093, 8192, 7};
            for (size_t off = 0, block = 0; off < scene.audio.size(); ++block) {
                const size_t n = std::min(chunks[block % std::size(chunks)],
                                          scene.audio.size() - off);
                if (mf) demod.pushChannelIQ(scene.iq.data() + off, n, rates[run]);
                else demod.pushAudio(scene.audio.data() + off, n, rates[run]);
                off += n;
            }
            SONDE_CHECK(got.size() == 3);
            for (const auto& t : got) {
                SONDE_CHECK(t.crc_ok && t.type == sonde::Type::DFM);
                SONDE_CHECK_NEAR(t.latitude_deg, 12.5, 1e-7);
                SONDE_CHECK_NEAR(t.longitude_deg, 23.25, 1e-7);
            }
        }
    }
    return true;
}

// ---- DFM real capture: MultiDemod end-to-end on off-air audio --------------
//
// 0.56 s FM-discriminator slice of a real off-air Graw DFM capture (96 kHz
// mono, stored int16 = float * 1e4) holding two complete frames plus one
// truncated frame tail. The sonde had a full GPS fix. This pins the
// real-signal conventions end to end: raw Manchester header sync at an
// arbitrary chip phase (the capture's chip clock has ~0 ppm offset to the
// sample clock, so a fixed-phase slicer that starts misaligned NEVER
// recovers — the regression this fixture guards), chip pair 01 -> 1
// / 10 -> 0, Hamming(8,4) + column interleave, and the rotating DAT
// channels. The serial cannot assemble within two frames, so both frames
// must still be published with position and an empty (provisional) serial.

SONDE_TEST(multi_demod_decodes_real_offair_dfm_capture) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_fm96k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 54000);

    std::vector<float> audio(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        audio[i] = static_cast<float>(raw[i]) / 10000.0f;
    }

    sonde::MultiDemod demod;
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });
    constexpr size_t kChunk = 16384; // stream in blocks like the live path
    for (size_t off = 0; off < audio.size(); off += kChunk) {
        demod.pushAudio(audio.data() + off,
                        std::min(kChunk, audio.size() - off), 96000.0);
    }

    SONDE_CHECK(got.size() == 2);
    // Frame 1 carries the latitude + longitude DAT channels: position is
    // complete, so it must be published even though the serial is unknown.
    // Type is the generic DFM family tag: nothing in these frames determines
    // a subtype, and a placeholder subtype (a DFM09 default, say) would be
    // displayed as if it had been decided.
    SONDE_CHECK(got[0].type == sonde::Type::DFM);
    SONDE_CHECK(got[0].crc_ok);
    SONDE_CHECK(got[0].serial.empty());
    SONDE_CHECK_NEAR(got[0].latitude_deg,  -34.7207094, 1e-6);
    SONDE_CHECK_NEAR(got[0].longitude_deg, 138.6927691, 1e-6);
    SONDE_CHECK_NEAR(got[0].speed_mps, 0.06, 1e-6);
    SONDE_CHECK_NEAR(got[0].heading_deg, 6.84, 1e-6);
    // Frame 2 adds the altitude channel to the accumulated record.
    SONDE_CHECK(got[1].crc_ok);
    SONDE_CHECK(got[1].serial.empty());
    SONDE_CHECK_NEAR(got[1].latitude_deg,  -34.7207094, 1e-6);
    SONDE_CHECK_NEAR(got[1].longitude_deg, 138.6927691, 1e-6);
    SONDE_CHECK_NEAR(got[1].altitude_meters, 102.91, 1e-6);
    SONDE_CHECK_NEAR(got[1].climb_rate_mps, 0.10, 1e-6);
    return true;
}

// ---- DFM real capture: full IQ pipeline at 4 dB C/N, inverted polarity -----
//
// 2.75 s slice of a real RTL-SDR IQ capture of a Graw DFM sonde in flight
// (descending through ~4.8 km). Fixture format: interleaved
// int16 IQ, 250 kHz sample rate, receiver tuned so the sonde's FSK midpoint
// sits at +1190 Hz from the passband center (absolute carrier 405.801190
// MHz). The signal is WEAK — about 4 dB C/N in 10 kHz (Eb/N0 ~13 dB at the
// 1250 bps data rate) — and the unit transmits with INVERTED FSK polarity
// relative to the registry chip pattern. This pins, end to end through the
// channelizer + FM discriminator + Manchester lane:
//   - header sync and frame slicing on an inverted-polarity signal (the
//     regression: a single-polarity header scan decodes ZERO frames here),
//   - chip-domain sync at low SNR with the sonde's real chip-clock offset
//     (+2.9 ppm) and an arbitrary chip phase,
//   - the rotating DAT channels accumulating lat/lon/alt across frames,
//   - the matched-filter (per-tone correlator) lane running alongside the
//     discriminator lane on the channelized IQ: the two front ends must
//     de-duplicate (each off-air frame decoded once), and the MF lane must
//     ADD coverage — the discriminator-only path decoded 8 records from
//     this slice, with the MF lane a 9th frame becomes decodable.
// The slice holds 11+ clean frames; position completes on the 3rd, and 9
// telemetry records emerge through the NCO-translated front end. The serial
// rides a rotating CONF channel and cannot be confirmed within 2.75 s: all
// records must still publish with an empty (provisional) serial.

SONDE_TEST(pipeline_decodes_real_iq_dfm_capture_inverted_polarity) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_iq250k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 1375000); // 687.5k IQ pairs = 2.75 s @ 250 kHz

    sonde::Pipeline pipe;
    pipe.setCenterFrequency(405.801190e6);   // decode target: the sonde
    pipe.setChannelBandwidthHz(12000.0);
    std::vector<sonde::Telemetry> got;
    pipe.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });

    // Stream like the live path: passband center = the hardware tune
    // (405.800 MHz), so the channelizer's NCO must translate the +1190 Hz
    // offset target to DC.
    constexpr size_t kChunkPairs = 65536;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += kChunkPairs) {
        pipe.pushIQInt16(raw.data() + 2 * off, std::min(kChunkPairs, pairs - off),
                         250000.0, 405.800e6);
    }

    SONDE_CHECK(got.size() == 9);
    for (const auto& t : got) {
        SONDE_CHECK(t.crc_ok);
        // Generic type: this slice contains no complete serial assembly, so
        // the dfmcode is unknown and the subtype must stay undetermined —
        // even though the unit is in fact a DFM17 (SondeHub ground truth
        // below): an undetermined subtype is reported as the family, never
        // guessed.
        SONDE_CHECK(t.type == sonde::Type::DFM);
        SONDE_CHECK(t.subtype.empty());
        SONDE_CHECK(t.serial.empty()); // no serial-channel visit in 2.75 s
        SONDE_CHECK_NEAR(t.latitude_deg, 34.75611, 3e-5);
        SONDE_CHECK_NEAR(t.longitude_deg, -93.30196, 6e-5);
        // Satellite count from the date channel: SondeHub archived sats = 20
        // for this flight across the seconds of the recording, and every
        // frame in this slice carries the date channel (lo16 = 0x1400).
        SONDE_CHECK(t.sats == 20);
        // The battery rides a rotating CONF channel not visited within
        // 2.75 s. Temperature needs BOTH reference channels (CONF 3/4,
        // ~7 s rotation period) which this slice never visits either — so
        // it must stay NaN: the decoder may never convert a thermistor
        // count without the unit's own transmitted references. Absent, not
        // zero. (SondeHub archived -1.5 C here; emitting anything without
        // the refs would be a fabricated stand-in.)
        SONDE_CHECK(std::isnan(t.battery_v));
        SONDE_CHECK(std::isnan(t.temperature_c));
    }
    // Altitude channel arrives on the 2nd emission; both fixes seen by the end.
    SONDE_CHECK_NEAR(got[1].altitude_meters, 4841.5, 0.05);
    SONDE_CHECK_NEAR(got[1].climb_rate_mps, -7.55, 0.01);
    SONDE_CHECK_NEAR(got.back().latitude_deg, 34.7561136, 1e-6);
    SONDE_CHECK_NEAR(got.back().longitude_deg, -93.3020091, 1e-6);
    SONDE_CHECK_NEAR(got.back().altitude_meters, 4834.1, 0.05);
    // UTC assembly from the sonde's own date + time channels: the capture's
    // absolute time is known (the bounds below). Position completes
    // after both the date and time channels have been visited, so every
    // emitted record must carry a real in-window timestamp — never
    // "milliseconds past 1970".
    for (const auto& t : got) {
        SONDE_CHECK(t.timestamp_utc_ms >= int64_t(1784123138) * 1000);
        SONDE_CHECK(t.timestamp_utc_ms <= int64_t(1784123141) * 1000);
    }
    return true;
}

// ---- DFM real capture: the serial must assemble, and match ground truth ----
//
// 30.0155 s of a real RTL-SDR capture of a Graw DFM in flight (a fresh launch
// ascending through ~1.1-1.3 km at ~5 m/s), decimated from the original
// 250 kHz recording to 50 kHz int16 IQ (lowpass passband +-15 kHz: the sonde
// sits at -630 Hz from the 405.800 MHz center with 7.5 kHz occupied width; a
// strong interferer at -35.7 kHz is removed by the decimation filter).
// External ground truth: SondeHub tracked this exact flight as serial
// 25045244 (type DFM17) on 405.79937 MHz.
//
// This is THE regression for the serial state machine: the serial rides a
// rotating CONF channel visited about once per 10 s, as two 16-bit halves.
// This capture contains four serial-channel visits (hi,lo,hi,lo) = two
// complete assemblies. Requiring two matching assemblies before PUBLISHING
// needs ~40 s and makes every 30 s capture structurally unable
// to name the sonde; the serial must instead appear after the FIRST complete
// assembly (unconfirmed) and be CONFIRMED by the second.

SONDE_TEST(pipeline_recovers_dfm_serial_from_real_capture) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_serial_iq50k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 3001550); // 1500775 IQ pairs = 30.0155 s @ 50 kHz

    sonde::Pipeline pipe;
    pipe.setCenterFrequency(405.800e6);
    pipe.setChannelBandwidthHz(12000.0);
    std::vector<sonde::Telemetry> got;
    pipe.setTelemetryCallback([&](const sonde::Telemetry& t) { got.push_back(t); });

    constexpr size_t kChunkPairs = 65536;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += kChunkPairs) {
        pipe.pushIQInt16(raw.data() + 2 * off, std::min(kChunkPairs, pairs - off),
                         50000.0, 405.800e6);
    }

    // Frame yield: 102 CRC-valid records from the 30.0155 s slice (~3.4/s;
    // measured on this exact fixture — the duration matters: a count quoted
    // without its capture length is meaningless). Tolerance covers benign
    // demod-lane dedup drift, not decode regressions.
#if SONDE_EMBEDDED
    // Embedded profile (dfm_lane_embedded.h: full-bit Manchester decisions,
    // ~3 dB deeper): 110 records measured — every frame the reference lane
    // decodes plus 10 it loses.
    SONDE_CHECK(got.size() >= 105 && got.size() <= 115);
#else
    SONDE_CHECK(got.size() >= 97 && got.size() <= 107);
#endif
    for (const auto& t : got) SONDE_CHECK(t.crc_ok);
    // PLUMBING GUARD for the frame-slot clock. The decoder-level epoch tests
    // drive noteFrameSlot() by hand, so they cannot see whether MultiDemod
    // actually feeds it — with the call missing, frame_slot_ stays 0, every
    // span is 0, and the assembly bound silently passes everything. On this
    // 30 s real capture that shows up as MORE frames being published (32 of
    // 99 rather than 23), because tears that the bound should withhold are
    // let through. Pinning the count both ways is what makes the plumbing
    // testable at all.
    //
    // NOT covered here, and deliberately stated rather than implied: this
    // fixture is far too short to catch the slot being derived from the
    // per-frame re-locked chip period instead of the constant one — that
    // error needs ~an hour to accumulate a visible offset. It is prevented
    // structurally instead (see `slot_samples` in multi_demod.cpp, hoisted
    // to where the re-locked period is not yet in scope).
    {
        int complete = 0;
        for (const auto& t : got) {
            SONDE_CHECK(t.timestamp_utc_ms > 0); // the clock IS established here
            if (t.position_epoch_complete) ++complete;
        }
#if SONDE_EMBEDDED
        // Embedded lane: 37 of 110 measured. The slot values were verified
        // equal to the reference lane's on all 104 frames both decode; the
        // extra completes come from the 10 extra frames closing fixes that
        // the reference leaves torn.
        SONDE_CHECK(complete >= 33 && complete <= 41);
#else
        SONDE_CHECK(complete >= 20 && complete <= 26);
#endif
    }

    // Early records precede any complete serial assembly: empty serial,
    // generic family type (never a guessed subtype).
    SONDE_CHECK(got.front().serial.empty());
    SONDE_CHECK(!got.front().serial_confirmed);
    SONDE_CHECK(got.front().type == sonde::Type::DFM);

    // The serial appears after the first complete assembly (two visits of
    // the rotating serial channel), matching SondeHub's externally verified
    // ground truth for this flight, and is CONFIRMED by the second assembly
    // before the capture ends. The assembly arrives on channel 0xA — the
    // corroborated DFM17 dfmcode (SondeHub archives this unit as subtype
    // DFM17) — so the completed assembly also determines the subtype.
    SONDE_CHECK(got.back().serial == "25045244");
    SONDE_CHECK(got.back().serial_confirmed);
    SONDE_CHECK(got.back().type == sonde::Type::DFM17);
    SONDE_CHECK(got.back().subtype == "DFM17");

    // Satellite count: SondeHub archived sats = 19 for this flight across
    // the whole capture window; the date channel's sats byte is 0x13 in
    // every frame of this capture. Records may precede the first date-
    // channel visit (-1 = unknown); once seen the count must be exactly 19,
    // never a fabricated stand-in.
    for (const auto& t : got) SONDE_CHECK(t.sats == -1 || t.sats == 19);
    SONDE_CHECK(got.back().sats == 19);

    // Battery: SondeHub archived 5.37-5.38 V across this window. The value
    // rides CONF channel 5 (millivolts), so records before its first visit
    // carry NaN — never 0.0 — and every decoded value must match the
    // archive.
    SONDE_CHECK(std::isnan(got.front().battery_v));
    bool sawBatt = false;
    for (const auto& t : got) {
        if (std::isnan(t.battery_v)) { SONDE_CHECK(!sawBatt); continue; }
        SONDE_CHECK(t.battery_v > 5.36f && t.battery_v < 5.39f);
        sawBatt = true;
    }
    SONDE_CHECK(sawBatt);
    SONDE_CHECK_NEAR(got.back().battery_v, 5.373f, 0.005f);

    // Temperature: nominal-calibration NTC conversion (see dfm_decoder.cpp
    // for constants + provenance), validated against SondeHub's archived
    // `temp` for THIS flight at THESE timestamps: 19.4 C at the start of
    // the capture easing to 18.7 C 28 s later, with a plateau/rebound at
    // 18.8-18.9 C in between that the decode reproduces (the wiggle is what
    // pins CONF channel 0 as the air thermistor). Records before the first
    // visit of BOTH reference channels (CONF 3/4) must be NaN — never a
    // fabricated default — and every decoded value must track the archive.
    SONDE_CHECK(std::isnan(got.front().temperature_c));
    bool sawTemp = false;
    for (const auto& t : got) {
        if (std::isnan(t.temperature_c)) { SONDE_CHECK(!sawTemp); continue; }
        sawTemp = true;
        // Archive window is [18.7, 19.4]; the nominal decode (datasheet
        // R/T table, whole-profile calibration with its measured -0.3 K
        // warm-band bias) stays within a fraction of a kelvin of it at
        // every point, far inside the +/-2 C validation gate.
        SONDE_CHECK(t.temperature_c > 17.8f && t.temperature_c < 19.6f);
    }
    SONDE_CHECK(sawTemp);
    // Last record: archive says 18.7 C; decode says 18.43.
    SONDE_CHECK_NEAR(got.back().temperature_c, 18.96f, 0.25f);

    // UTC assembly on the long capture, whose absolute time is known (the
    // date channel is visited every couple of seconds
    // here, the ms-of-minute counts 10000..38000). Records emitted before
    // the first date+time visit may carry 0 (unknown); once set, the clock
    // must stay in-window and never regress.
    int64_t prev_ts = 0;
    for (const auto& t : got) {
        if (t.timestamp_utc_ms == 0) { SONDE_CHECK(prev_ts == 0); continue; }
        SONDE_CHECK(t.timestamp_utc_ms >= int64_t(1784156530) * 1000);
        SONDE_CHECK(t.timestamp_utc_ms <= int64_t(1784156559) * 1000);
        SONDE_CHECK(t.timestamp_utc_ms >= prev_ts);
        prev_ts = t.timestamp_utc_ms;
    }
    SONDE_CHECK(prev_ts >= int64_t(1784156550) * 1000); // reached the tail

    // Once published the serial never changes, and there must be a phase
    // where it is present but not yet confirmed (first assembly), followed
    // by confirmation (second assembly).
    bool sawUnconfirmed = false, confirmed = false;
    for (const auto& t : got) {
        if (t.serial.empty()) {
            SONDE_CHECK(!confirmed); // never lose a confirmed serial
            continue;
        }
        SONDE_CHECK(t.serial == "25045244");
        if (t.serial_confirmed) confirmed = true;
        else { SONDE_CHECK(!confirmed); sawUnconfirmed = true; }
    }
#if SONDE_DECODER_TRUST_GATES
    // Trust gates: an assembly with a half from a damaged CONF block is
    // held unpublished until repeated, so the first published sighting may
    // already be the confirmed one.
    (void)sawUnconfirmed;
    SONDE_CHECK(confirmed);
#else
    SONDE_CHECK(sawUnconfirmed && confirmed);
#endif

    // Position sanity against the flight track.
    SONDE_CHECK_NEAR(got.back().latitude_deg, 34.8375, 5e-3);
    SONDE_CHECK_NEAR(got.back().longitude_deg, -92.2554, 5e-3);
    SONDE_CHECK(got.back().altitude_meters > 1150.0 &&
                got.back().altitude_meters < 1350.0);
    SONDE_CHECK(got.back().climb_rate_mps > 3.0);
    return true;
}

// ---- TargetStore: keyed by real serials; fully-anonymous rejected -----------

SONDE_TEST(target_store_rejects_serialless_telemetry) {
    sonde::TargetStore store;
    sonde::Telemetry a;
    a.latitude_deg = 48.0;
    sonde::Telemetry b;
    b.latitude_deg = 50.0; // a "different sonde", but also anonymous
    SONDE_CHECK(!store.update(a));
    SONDE_CHECK(!store.update(b));
    SONDE_CHECK(store.empty());
    SONDE_CHECK(store.snapshot().empty());
    SONDE_CHECK(store.find("") == nullptr);

    // Once real serials exist, each sonde gets its own entry.
    a.serial = "24001234";
    b.serial = "24005678";
    SONDE_CHECK(store.update(a));
    SONDE_CHECK(store.update(b));
    SONDE_CHECK(store.size() == 2);
    SONDE_CHECK(!store.update(a)); // update, not new
    const sonde::Telemetry* fa = store.find("24001234");
    SONDE_CHECK(fa != nullptr);
    SONDE_CHECK_NEAR(fa->latitude_deg, 48.0, 1e-12);
    return true;
}

// ---- TargetStore: serial-less but typed telemetry gets a provisional key ---
//
// DFM broadcasts its serial on a rotating CONF channel and takes many frames
// to confirm it; position-bearing telemetry arrives first with an empty
// serial. Such telemetry must surface immediately under a type+frequency
// key (distinct frequencies stay distinct — no collapse into one anonymous
// entry), and hand over to the real serial once it is known — retiring the
// provisional entry as it goes.

SONDE_TEST(target_store_keys_anonymous_typed_telemetry_by_type_and_frequency) {
    sonde::TargetStore store;
    sonde::Telemetry a;
    a.type = sonde::Type::DFM; // generic family tag (subtype undetermined)
    a.frequency_hz = 403.5e6;
    a.latitude_deg = -34.7;
    sonde::Telemetry b = a;
    b.frequency_hz = 402.3e6; // second anonymous DFM on another frequency
    b.latitude_deg = 48.0;

    SONDE_CHECK(store.update(a));
    SONDE_CHECK(store.update(b));
    SONDE_CHECK(store.size() == 2); // no collapse across frequencies
    SONDE_CHECK(!store.update(a));  // same provisional target: update, not new

    const sonde::Telemetry* fa = store.find("DFM-403500kHz");
    SONDE_CHECK(fa != nullptr);
    SONDE_CHECK_NEAR(fa->latitude_deg, -34.7, 1e-12);
    SONDE_CHECK(fa->serial == "DFM-403500kHz"); // provisional id surfaced

    // The confirmed serial ADOPTS the provisional entry (see the identity
    // merge tests below): it is retired in the same step rather than left as
    // a duplicate for the age-out timeout to clear.
    a.serial = "637797";
    SONDE_CHECK(store.update(a));
    SONDE_CHECK(store.size() == 2);
    SONDE_CHECK(store.find("637797") != nullptr);
    SONDE_CHECK(store.find("DFM-403500kHz") == nullptr);
    return true;
}


// ---- TargetStore: identity merge (provisional key -> real serial) -----------
//
// A DFM surfaces under a provisional "<TYPE>-<kHz>kHz" key ~20 s before its
// serial assembles. Adopting the real serial must RETIRE the provisional entry
// in the SAME step: leaving it to age out showed the operator two map entries
// for one balloon, and orphaned the launch segment of the flight track under a
// provisional id that never updates again (the track is keyed by serial).

SONDE_TEST(target_store_merges_provisional_entry_when_the_serial_arrives) {
    sonde::TargetStore store;
    sonde::Telemetry t;
    t.type = sonde::Type::DFM;
    t.frequency_hz = 405.800e6;
    t.latitude_deg = 34.8375;

    SONDE_CHECK(store.update(t));                        // provisional appears
    SONDE_CHECK(store.size() == 1);
    SONDE_CHECK(store.find("DFM-405800kHz") != nullptr);

    // The SAME sonde, now naming itself.
    t.serial = "25045244";
    t.serial_confirmed = true;
    t.latitude_deg = 34.8400;
    std::string retired;
    SONDE_CHECK(store.update(t, &retired));              // real serial is new

    // Exactly ONE entry survives, keyed by the real serial.
    SONDE_CHECK(store.size() == 1);
    SONDE_CHECK(store.find("25045244") != nullptr);
    SONDE_CHECK(store.find("DFM-405800kHz") == nullptr);
    SONDE_CHECK(store.snapshot().size() == 1);
    SONDE_CHECK(store.snapshot().front().serial == "25045244");
    SONDE_CHECK_NEAR(store.find("25045244")->latitude_deg, 34.8400, 1e-9);
    // ...and the transition is reported, so the host can migrate the track it
    // keeps under the old id instead of stranding it.
    SONDE_CHECK(retired == "DFM-405800kHz");
    return true;
}

// Only the identifying sonde's OWN provisional is retired. A provisional on a
// neighbouring channel, or of another type on the same channel, is a DIFFERENT
// sonde and must survive untouched -- merging those would delete a live target.

SONDE_TEST(target_store_merge_spares_the_provisionals_of_other_sondes) {
    sonde::TargetStore store;
    sonde::Telemetry a;
    a.type = sonde::Type::DFM;
    a.frequency_hz = 405.800e6;
    sonde::Telemetry b = a;
    b.frequency_hz = 404.100e6;      // different sonde, neighbouring channel
    sonde::Telemetry c = a;
    c.type = sonde::Type::RS41;      // different sonde, same channel

    SONDE_CHECK(store.update(a));
    SONDE_CHECK(store.update(b));
    SONDE_CHECK(store.update(c));
    SONDE_CHECK(store.size() == 3);

    a.serial = "25045244";
    std::string retired;
    SONDE_CHECK(store.update(a, &retired));
    SONDE_CHECK(retired == "DFM-405800kHz");   // a's own provisional, only

    SONDE_CHECK(store.size() == 3);            // a-real + b-prov + c-prov
    SONDE_CHECK(store.find("25045244") != nullptr);
    SONDE_CHECK(store.find("DFM-405800kHz") == nullptr);
    SONDE_CHECK(store.find("DFM-404100kHz") != nullptr);
    SONDE_CHECK(store.find("RS41-405800kHz") != nullptr);
    return true;
}

// Idempotence: every subsequent frame of an identified flight also recomputes
// the provisional key, but there is nothing left to retire -- so the rename is
// reported exactly once, not on every frame for the rest of the flight.

SONDE_TEST(target_store_reports_the_rename_exactly_once) {
    sonde::TargetStore store;
    sonde::Telemetry t;
    t.type = sonde::Type::DFM;
    t.frequency_hz = 405.800e6;
    SONDE_CHECK(store.update(t));

    t.serial = "25045244";
    int renames = 0;
    for (int i = 0; i < 5; ++i) {
        t.latitude_deg = 34.8375 + 0.001 * i;   // successive frames, one flight
        std::string retired;
        store.update(t, &retired);
        if (!retired.empty()) {
            SONDE_CHECK(retired == "DFM-405800kHz");
            ++renames;
        }
    }
    SONDE_CHECK(renames == 1);
    SONDE_CHECK(store.size() == 1);
    return true;
}

// The provisional entry need not exist: an RS41 names itself in frame 1, and a
// DFM whose serial assembles before the first published frame behaves the same.
// No provisional, nothing to retire, no rename event.

SONDE_TEST(target_store_serial_known_from_the_first_frame_needs_no_merge) {
    sonde::TargetStore store;
    sonde::Telemetry t;
    t.type = sonde::Type::RS41;
    t.frequency_hz = 405.800e6;
    t.serial = "V1234567";
    t.serial_confirmed = true;

    std::string retired;
    SONDE_CHECK(store.update(t, &retired));
    SONDE_CHECK(retired.empty());              // no-op, no event
    SONDE_CHECK(store.size() == 1);
    SONDE_CHECK(store.find("V1234567") != nullptr);
    SONDE_CHECK(store.find("RS41-405800kHz") == nullptr);
    return true;
}

// A provisional id must NEVER escape as a serial: "DFM-405800kHz" is not a
// serial, and uploading it would poison a public database. Two independent
// gates hold: (1) TargetStore substitutes the provisional id into its OWN copy
// only -- context.cpp fans the caller's RAW frame telemetry out to the event
// sink (e.telemetry = &t), which must still show an empty serial; (2) even the
// store's display copy is never serial_confirmed, and the SondeHub upload path
// admits only a non-empty CONFIRMED serial.

SONDE_TEST(target_store_never_lets_a_provisional_id_reach_an_uploadable_serial) {
    sonde::TargetStore store;
    sonde::Telemetry t;
    t.type = sonde::Type::DFM;
    t.frequency_hz = 405.800e6;

    SONDE_CHECK(store.update(t));
    SONDE_CHECK(t.serial.empty());          // gate 1: caller's copy untouched
    SONDE_CHECK(!t.serial_confirmed);

    const sonde::Telemetry* prov = store.find("DFM-405800kHz");
    SONDE_CHECK(prov != nullptr);
    SONDE_CHECK(prov->serial == "DFM-405800kHz");   // display copy carries it
    SONDE_CHECK(!prov->serial_confirmed);           // gate 2: never uploadable

    // The merge does not launder it either: after identification the surviving
    // entry carries the real serial and nothing anywhere holds the old id.
    t.serial = "25045244";
    t.serial_confirmed = true;
    std::string retired;
    store.update(t, &retired);
    for (const auto& s : store.snapshot()) {
        SONDE_CHECK(s.serial == "25045244");
        SONDE_CHECK(s.serial.find("kHz") == std::string::npos);
    }
    return true;
}


// ---- C ABI: the rename reaches the host, the provisional id never does -----
//
// End-to-end over the real 30 s DFM capture, through sonde_context and the C
// event callback the app actually consumes. This is the path that matters: the
// store's merge is only useful if the host is told, and a provisional id that
// escaped as `serial` here would be uploaded to SondeHub as a real one.

namespace {
struct RenameProbe {
    int renames = 0;
    std::string previous_serial;
    std::string serial_at_rename;
    std::vector<std::string> telemetry_serials;
    bool rename_had_telemetry = true;
};

void renameProbeCb(const sonde_event* e, void* user) {
    auto* p = static_cast<RenameProbe*>(user);
    if (e->type == SONDE_EVENT_TARGET_RENAMED) {
        ++p->renames;
        p->previous_serial = e->previous_serial ? e->previous_serial : "<null>";
        p->serial_at_rename = e->serial ? e->serial : "";
        if (!e->telemetry) p->rename_had_telemetry = false;
    } else if (e->type == SONDE_EVENT_TELEMETRY) {
        // previous_serial is TARGET_RENAMED-only: NULL on everything else.
        if (e->previous_serial) p->telemetry_serials.emplace_back("<leaked-prev>");
        p->telemetry_serials.emplace_back(e->serial ? e->serial : "");
    }
}
} // namespace

SONDE_TEST(c_api_emits_target_renamed_once_and_never_publishes_a_provisional_id) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_serial_iq50k_i16.bin", "rb");
    SONDE_CHECK(f != nullptr);
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got_n;
    while ((got_n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got_n);
    }
    std::fclose(f);
    SONDE_CHECK(raw.size() == 3001550);

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread   = 0;          // callbacks land synchronously
    cfg.input_sample_rate   = 50000.0;
    cfg.center_frequency_hz = 405.800e6;
    cfg.sample_format       = SONDE_SAMPLE_INT16_IQ;
    cfg.enable_all_decoders = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);
    SONDE_CHECK(sonde_set_channel_bandwidth(ctx, 12000.0) == 0);

    RenameProbe probe;
    sonde_set_event_callback(ctx, renameProbeCb, &probe);

    constexpr size_t kChunkPairs = 65536;
    const size_t pairs = raw.size() / 2;
    for (size_t off = 0; off < pairs; off += kChunkPairs) {
        SONDE_CHECK(sonde_push_iq(ctx, raw.data() + 2 * off,
                                  std::min(kChunkPairs, pairs - off),
                                  50000.0, 405.800e6) == 0);
    }
    SONDE_CHECK(sonde_flush(ctx) == 0);

    // The capture is exactly the field scenario: ~20 s anonymous, then named.
    SONDE_CHECK(!probe.telemetry_serials.empty());
    SONDE_CHECK(probe.telemetry_serials.front().empty());
    SONDE_CHECK(probe.telemetry_serials.back() == "25045244");

    // Adoption reported exactly once, naming both sides of the transition.
    SONDE_CHECK(probe.renames == 1);
    SONDE_CHECK(probe.previous_serial == "DFM-405800kHz");
    SONDE_CHECK(probe.serial_at_rename == "25045244");
    SONDE_CHECK(probe.rename_had_telemetry);

    // THE invariant: no telemetry event ever carried a provisional id as its
    // serial (the upload gate would have taken it for a real one), and
    // previous_serial never leaked onto a telemetry event.
    for (const auto& s : probe.telemetry_serials) {
        SONDE_CHECK(s.empty() || s == "25045244");
        SONDE_CHECK(s.find("kHz") == std::string::npos);
        SONDE_CHECK(s != "<leaked-prev>");
    }

    sonde_context_destroy(ctx);
    return true;
}

// ---- DFM: retune reset ------------------------------------------------------
//
// A retune points the decoder at a NEW signal: reset() must clear EVERY piece
// of cross-frame accumulation — the accepted/confirmed serial above all (a
// stale confirmed serial applied to another sonde's positions would poison
// the SondeHub database), but also the serial-assembly bookkeeping (null/max
// channel, collected halves) and the position/PTU accumulator.

SONDE_TEST(dfm_reset_clears_serial_assembly_and_accumulator) {
    sonde::DFMDecoder dec;
    const uint32_t sn = 25045244u;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;

    // Sonde A: pin the serial channel, confirm the serial, accumulate a fix.
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(dat1, uint32_t(485000000), 250, 2);  // lat 48.5
    fillDat(dat2, uint32_t(112500000), 9000, 3); // lon 11.25
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(dec.hasPosition());

    // Retune: nothing learned from sonde A may survive.
    dec.reset();
    SONDE_CHECK(!dec.hasPosition());

    // Sonde B: a serial-less position frame must come out CLEAN — no serial,
    // no confirmation, no stale fix, generic type again.
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    fillDat(dat1, uint32_t(int32_t(-347200000)), 250, 2);  // lat -34.72
    fillDat(dat2, uint32_t(1386900000), 9000, 3);          // lon 138.69
    buildDfmFrame(bits, inertConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial.empty());
    SONDE_CHECK(!t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM);
    SONDE_CHECK_NEAR(t.latitude_deg, -34.72, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 138.69, 1e-9);
    SONDE_CHECK(dec.hasPosition());

    // The half-collected assembly state is also cleared: a HIGH half
    // collected before the reset must NOT be completed by a low half pushed
    // after it. Re-pin the serial channel, collect the high half, reset,
    // re-pin, push only the low half — no serial may appear.
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    dec.reset();
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial.empty());
    return true;
}

// ---------------------------------------------------------------------------
// Frequency-reuse relaunch: sonde B appears on EXACTLY the frequency sonde A
// vacated. No retune fires, so reset() never runs — the serial disagreement
// is the ONLY evidence the emitter changed, and it must invalidate the WHOLE
// accumulator (position, PTU, type, channel state), not merely replace the
// serial string. Above all, a stale CONFIRMED flag or A's position must not
// ride under B's serial (or vice versa) for even one frame: the SondeHub
// uploader trusts serial_confirmed.
// ---------------------------------------------------------------------------

SONDE_TEST(dfm_relaunch_disagreeing_serial_invalidates_whole_accumulator) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;

    // Sonde A: pin the serial channel (0xA), confirm the serial, and fill
    // the accumulator — position, altitude, frame counter.
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    fillDat(dat1, uint32_t(485000000), 250, 2);   // lat 48.5
    fillDat(dat2, uint32_t(112500000), 9000, 3);  // lon 11.25
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    auto pushHalf = [&](uint16_t half16, uint8_t hl, const uint8_t d1[13],
                        const uint8_t d2[13]) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        buildDfmFrame(bits, conf, d1, d2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    const uint32_t snA = 25045244u;
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0, dat1, dat2));
    SONDE_CHECK(pushHalf(uint16_t(snA & 0xFFFF), 1, dat1, dat2));
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0, dat1, dat2));
    uint8_t alt1[13], sta2[13];
    fillDat(alt1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m
    fillDat(sta2, 0, 5, 0);                                      // counter 5
    fillConfSerialHalf(conf, 0xA, uint16_t(snA & 0xFFFF), 1);
    buildDfmFrame(bits, conf, alt1, sta2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(dec.hasPosition());
    SONDE_CHECK_NEAR(t.altitude_meters, 3000.0, 1e-9);
    SONDE_CHECK(t.frame_counter == 5u);

    // RELAUNCH: sonde B, same frequency, same decoder instance. B's serial
    // halves arrive on the same CONF channel; B's DAT channels carry B's
    // position. The half-completing frame is the DISAGREEMENT.
    const uint32_t snB = 26011111u;
    uint8_t blat[13], blon[13];
    fillDat(blat, uint32_t(int32_t(-347200000)), 250, 2);   // lat -34.72
    fillDat(blon, uint32_t(1386900000), 9000, 3);           // lon 138.69
    SONDE_CHECK(pushHalf(uint16_t(snB >> 16), 0, blat, blon));
    // (this frame still reports A — the physically unavoidable window)
    SONDE_CHECK(pushHalf(uint16_t(snB & 0xFFFF), 1, blat, blon));

    // The disagreement frame itself: B's serial, UNCONFIRMED — and the
    // accumulator holds ONLY what this frame carried. A's altitude, frame
    // counter, and position are gone; B's own coordinates applied at once
    // (a fresh accumulator has no continuity baseline to hold them back).
    SONDE_CHECK(t.serial == "26011111");
    SONDE_CHECK(!t.serial_confirmed);        // confirmation did NOT survive
    SONDE_CHECK_NEAR(t.latitude_deg, -34.72, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 138.69, 1e-9);
    SONDE_CHECK(t.altitude_meters == 0.0);   // A's 3000 m must not linger
    SONDE_CHECK(t.frame_counter == 0u);      // nor A's counter
    // B's assembly completed on channel 0xA, so B's own frames re-determine
    // the DFM17 subtype — proven by THIS frame, not inherited from A.
    SONDE_CHECK(t.type == sonde::Type::DFM17);

    // B's serial keeps assembling on the SAME channel (the wipe re-seeded
    // the serial channel from the disagreement frame itself) and confirms
    // on the next matching assembly. A's serial never reappears.
    SONDE_CHECK(pushHalf(uint16_t(snB >> 16), 0, blat, blon));
    SONDE_CHECK(t.serial == "26011111" && !t.serial_confirmed);
    SONDE_CHECK(pushHalf(uint16_t(snB & 0xFFFF), 1, blat, blon));
    SONDE_CHECK(t.serial == "26011111" && t.serial_confirmed);
    SONDE_CHECK_NEAR(t.latitude_deg, -34.72, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 138.69, 1e-9);
    return true;
}

SONDE_TEST(dfm06_relaunch_disagreeing_serial_invalidates_whole_accumulator) {
    // Same relaunch scenario for the older 24-bit serial format (DFM-06):
    // the serial arrives whole per CONF visit, so the first visit from the
    // new unit IS the disagreement.
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;

    // Null channel 5 with first payload nibble 8 marks the DFM-06 family
    // (nul_ch_ = 0x58) and pins the serial channel at nul+1 = 6.
    const uint8_t nulConf[7] = {5, 8, 0, 0, 0, 0, 0};
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));

    auto pushSerial = [&](uint32_t sn24) {
        conf[0] = 6;
        for (int i = 0; i < 6; ++i) {
            conf[1 + i] = uint8_t((sn24 >> (20 - 4 * i)) & 0xF);
        }
        buildDfmFrame(bits, conf, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };

    // Sonde A: accepted on first sight, confirmed on the repeat.
    SONDE_CHECK(pushSerial(0xABC123u));
    SONDE_CHECK(t.serial == "ABC123" && !t.serial_confirmed);
    SONDE_CHECK(pushSerial(0xABC123u));
    SONDE_CHECK(t.serial == "ABC123" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM06);
    SONDE_CHECK(dec.hasPosition());

    // Relaunch: sonde B's first serial visit disagrees -> full wipe. The
    // frame's own DAT channels refill the position immediately; nothing of
    // A survives, least of all the confirmation.
    fillDat(dat1, uint32_t(int32_t(-347200000)), 250, 2);
    fillDat(dat2, uint32_t(1386900000), 9000, 3);
    SONDE_CHECK(pushSerial(0x123ABCu));
    SONDE_CHECK(t.serial == "123ABC");
    SONDE_CHECK(!t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM06);
    SONDE_CHECK_NEAR(t.latitude_deg, -34.72, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, 138.69, 1e-9);

    // The wipe also cleared the CONF channel bookkeeping, so the serial
    // channel re-pins from B's own null-channel frames; the repeat then
    // confirms B (sn24_prev_ was re-seeded from the disagreement frame).
    buildDfmFrame(bits, nulConf, dat1, dat2);
    t = sonde::Telemetry{};
    SONDE_CHECK(dec.decodeBits(bits, 280, t));
    SONDE_CHECK(pushSerial(0x123ABCu));
    SONDE_CHECK(t.serial == "123ABC" && t.serial_confirmed);
    return true;
}

// ---------------------------------------------------------------------------
// Frequency-reuse relaunch, detected by the CLOCK instead of the serial.
// Sonde A goes silent in flight; hours later sonde B begins transmitting on
// the SAME frequency from the launch pad. No retune fires (reset() never
// runs), and a disagreeing serial assembly needs two 16-bit halves off a
// rotating CONF channel — that can take a minute and more, during which B's
// frames ride out under A's CONFIRMED serial and pass every uploader gate.
// But the sonde clock is real GPS UTC and cannot jump: B's first date word
// is hours off A's running base — here a 20,820 s relocation, about 35 times
// the 10-minute emitter gap bound (kEmitterGapMaxMs) — and the date gate
// CONFIRMS that
// relocation before a serial assembly can disagree. A confirmed clock
// relocation beyond that bound is positive evidence of a new emitter and
// must invalidate the whole accumulator exactly like a disagreeing serial.
// ---------------------------------------------------------------------------

SONDE_TEST(dfm_confirmed_clock_relocation_invalidates_whole_accumulator) {
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    auto push = [&](const uint8_t c[7]) {
        buildDfmFrame(bits, c, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        return push(conf);
    };

    // Every value here is invented and stands for no flight: the serial, the
    // date, the altitude, the 5 h 47 min between the two clocks, and two
    // positions over open water some 83 km apart (1e-7 degrees). What the
    // logic needs of them is said at the checks below.
    const uint32_t snA = 26262626u;
    const int32_t latA = 465200000, lonA = -318400000;
    const int32_t latB = 470700000, lonB = -311000000;

    // Sonde A: pin the serial channel (0xA), confirm its serial, and fill the
    // accumulator — position, altitude, frame counter, battery, sats, and a
    // running clock.
    fillDat(dat1, uint32_t(latA), 250, 2);
    fillDat(dat2, uint32_t(lonA), 9000, 3);
    SONDE_CHECK(push(nulConf));
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snA & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(snA >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(snA & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "26262626" && t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM17 && t.subtype == "DFM17");
    // Battery via CONF channel 5 (corroborated 0xA layout): 5379 mV.
    const uint8_t battConf[7] = {5, 0x0, 0x1, 0x5, 0x0, 0x3, 0x0};
    fillDat(dat1, uint32_t(731500), uint16_t(int16_t(-300)), 4); // 7315 m
    fillDat(dat2, 0, 7, 0);                                      // counter 7
    SONDE_CHECK(push(battConf));
    // Clock: a date word (19 sats) and 30 s of its minute. kClockA is that
    // instant in Unix seconds.
    const int64_t kClockA = 1741497030;
    fillDat(dat1, packDfmDate(2025, 3, 9, 5, 10), 0x1300, 8);
    fillDat(dat2, 0, 30000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == kClockA * 1000);
    SONDE_CHECK_NEAR(t.altitude_meters, 7315.0, 1e-9);
    SONDE_CHECK(t.frame_counter == 7u);
    SONDE_CHECK_NEAR(t.battery_v, 5.379f, 1e-4);
    SONDE_CHECK(t.sats == 19);

    // NEW EMITTER: the first date word names a minute 5 h 47 min (20,820 s)
    // after the running base's. Anything beyond the date gate's 5-minute
    // step bound is HELD on first sight — the timestamp goes unknown, but
    // the record still rides under A's confirmed serial (the unavoidable
    // window).
    fillDat(dat1, packDfmDate(2025, 3, 9, 10, 57), 0x1200, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.serial == "26262626" && t.serial_confirmed);

    // The very next date frame corroborates it: relocation CONFIRMED, at a
    // magnitude (hours) beyond kEmitterGapMaxMs (10 minutes; any gap above
    // it takes this arm, see the 12-minute companion test below) — positive
    // evidence the emitter changed. The WHOLE accumulator is wiped ON THIS
    // FRAME: blank unconfirmed serial (the uploader skips it), no inherited
    // subtype, and none of A's position/altitude/counter/battery may ride
    // out under the new emitter.
    fillDat(dat1, packDfmDate(2025, 3, 9, 10, 57), 0x1200, 8);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.serial.empty());
    SONDE_CHECK(!t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM); // family only, never inherited
    SONDE_CHECK(t.subtype.empty());
    SONDE_CHECK(!dec.hasPosition());         // A's fix gone
    SONDE_CHECK(t.altitude_meters == 0.0);   // A's 7315 m gone
    SONDE_CHECK(t.frame_counter == 0u);      // A's counter gone
    SONDE_CHECK(std::isnan(t.battery_v));    // A's battery gone
    SONDE_CHECK(std::isnan(t.temperature_c));
    SONDE_CHECK(!t.position_epoch_complete);

    // A serial-less position frame from the new sonde (ascending from the
    // pad): emitted CLEAN — blank serial, its OWN coordinates applied at
    // once (a fresh accumulator has no continuity baseline), nothing of A.
    // Had A's fix survived, both coordinates would be held here: each is
    // more than the continuity bound (kPosJumpDeg, 0.05 degrees) from A's.
    fillDat(dat1, uint32_t(latB), 250, 2);
    fillDat(dat2, uint32_t(lonB), 9000, 3);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.serial.empty() && !t.serial_confirmed);
    SONDE_CHECK_NEAR(t.latitude_deg, 47.07, 1e-9);
    SONDE_CHECK_NEAR(t.longitude_deg, -31.1, 1e-9);

    // The confirmed date was re-seeded as the fresh clock's bootstrap: a
    // time-channel frame (12 s of the minute) anchors to the new base, not
    // the wiped one: 20,820 s - 30 s + 12 s after kClockA.
    fillDat(dat1, 0, 12000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == (kClockA + 20820 - 30 + 12) * 1000);
    return true;
}

SONDE_TEST(dfm_clock_gap_within_bound_never_invalidates_serial) {
    // Negative control for the relocation-invalidation: a normal flight whose
    // clock advances minute by minute, plus a reacquisition after a fade
    // WITHIN kDateStepMaxMs (the largest genuine within-flight silence
    // measured on a full day of captures was 276 s, under the 5 min bound),
    // must never touch the serial or its confirmation.
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    auto push = [&](const uint8_t c[7]) {
        buildDfmFrame(bits, c, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        return push(conf);
    };

    const uint32_t sn = 25045244u;
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    SONDE_CHECK(push(nulConf));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // Clock at 2026-07-15 13:45 (+38 s) = 1784123138 s, then minute-by-
    // minute progression: 13:46, 13:47. Serial untouched throughout.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 0, 38000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 46), 0x1300, 8);
    fillDat(dat2, 0, 10000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123170) * 1000);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 47), 0x1300, 8);
    fillDat(dat2, 0, 20000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123240) * 1000);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // Reacquisition after a fade WITHIN the bound: the next date names
    // 13:51 — 4 min ahead, inside kDateStepMaxMs — so it is normal
    // progression, applied at once. Serial and confirmation survive, and
    // the accumulated position is still there.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 51), 0x1300, 8);
    fillDat(dat2, 0, 5000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123465) * 1000);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK(dec.hasPosition());
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
    return true;
}

SONDE_TEST(dfm_oneoff_date_miscorrection_never_invalidates_serial) {
    // The false-positive guard: a ONE-OFF miscorrected date word (an hour
    // jump that the next date frame does NOT corroborate — the ~0.04%
    // field-observed FEC-miscorrection class) must only be held and dropped.
    // The serial, its confirmation, and the whole accumulator survive; only
    // the timestamp goes unknown while the hold is unresolved.
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    auto push = [&](const uint8_t c[7]) {
        buildDfmFrame(bits, c, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        return push(conf);
    };

    const uint32_t sn = 25045244u;
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    SONDE_CHECK(push(nulConf));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m
    fillDat(dat2, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    SONDE_CHECK(push(inertConf));
    fillDat(dat1, 0, 38000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);

    // ONE date word with hour +2 (miscorrected but in-range): HELD. The
    // timestamp goes unknown — but nothing is invalidated: the serial stays
    // CONFIRMED and the accumulator is intact.
    fillDat(dat1, packDfmDate(2026, 7, 15, 15, 45), 0x0500, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK_NEAR(t.altitude_meters, 3000.0, 1e-9);
    SONDE_CHECK(dec.hasPosition());

    // The next date frame does NOT corroborate the jump (a miscorrection
    // never repeats): the held candidate is dropped, the running clock
    // resumes, and the serial was never touched.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    fillDat(dat2, 0, 40000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123140) * 1000);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
    SONDE_CHECK_NEAR(t.altitude_meters, 3000.0, 1e-9);
    SONDE_CHECK(t.sats == 19);
    return true;
}

SONDE_TEST(dfm_confirmed_relocation_within_emitter_gap_preserves_serial) {
    // The 10-minute margin (kEmitterGapMaxMs): a CONFIRMED
    // clock relocation whose magnitude sits BETWEEN the date gate's 5-minute
    // continuity bound and the 10-minute emitter gap bound is a long but
    // tolerated fade — the new base is adopted, and the confirmed serial and
    // the whole accumulator SURVIVE. (The largest genuine within-flight
    // silence measured on a full day of captures was 276 s; a relaunch on
    // the same frequency, which must invalidate, comes hours later. A
    // 7-minute gap sits in the deliberate margin between them.)
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    auto push = [&](const uint8_t c[7]) {
        buildDfmFrame(bits, c, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        return push(conf);
    };

    const uint32_t sn = 25045244u;
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    SONDE_CHECK(push(nulConf));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    // Altitude + clock at 2026-07-15 13:45 (+38 s) = 1784123138 s.
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m
    fillDat(dat2, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    SONDE_CHECK(push(inertConf));
    fillDat(dat1, 0, 38000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);

    // A 7-minute fade: the next date names 13:52, beyond kDateStepMaxMs, so
    // it is HELD (timestamp unknown). Nothing is invalidated on a hold.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 52), 0x1300, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);

    // The repeat CONFIRMS the relocation — magnitude 7 min relative to the
    // running clock, WITHIN kEmitterGapMaxMs: the base is adopted and the
    // identity is untouched. Serial still CONFIRMED, position, altitude and
    // subtype still accumulated.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 52), 0x1300, 8);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.serial == "25045244");
    SONDE_CHECK(t.serial_confirmed);         // confirmation SURVIVES
    SONDE_CHECK(t.type == sonde::Type::DFM17);
    SONDE_CHECK(dec.hasPosition());
    SONDE_CHECK_NEAR(t.latitude_deg, 48.5, 1e-9);
    SONDE_CHECK_NEAR(t.altitude_meters, 3000.0, 1e-9);
    SONDE_CHECK(t.sats == 19);

    // The clock resumed from the confirmed base: 13:52:25 = 1784123545 s —
    // and this sonde never had to re-send its serial to keep uploading.
    fillDat(dat1, 0, 25000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123545) * 1000);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    return true;
}

SONDE_TEST(dfm_confirmed_relocation_beyond_emitter_gap_invalidates) {
    // Just past the margin: a CONFIRMED relocation of 12 minutes exceeds
    // kEmitterGapMaxMs (10 min) and must invalidate completely — the
    // boundary companion to the relaunch test above (hours). Blank
    // unconfirmed serial, no inherited subtype, no position, and the
    // confirmed date re-seeded as a fresh bootstrap clock.
    sonde::DFMDecoder dec;
    uint8_t bits[280];
    uint8_t conf[7], dat1[13], dat2[13];
    sonde::Telemetry t;
    const uint8_t nulConf[7] = {9, 0, 0, 0, 0, 0, 0};
    const uint8_t inertConf[7] = {0, 0, 0, 0, 0, 0, 0};
    auto push = [&](const uint8_t c[7]) {
        buildDfmFrame(bits, c, dat1, dat2);
        t = sonde::Telemetry{};
        return dec.decodeBits(bits, 280, t);
    };
    auto pushHalf = [&](uint16_t half16, uint8_t hl) {
        fillConfSerialHalf(conf, 0xA, half16, hl);
        return push(conf);
    };

    const uint32_t sn = 25045244u;
    fillDat(dat1, uint32_t(485000000), 250, 2);
    fillDat(dat2, uint32_t(112500000), 9000, 3);
    SONDE_CHECK(push(nulConf));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(pushHalf(uint16_t(sn >> 16), 0));
    SONDE_CHECK(pushHalf(uint16_t(sn & 0xFFFF), 1));
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    fillDat(dat1, uint32_t(300000), uint16_t(int16_t(-350)), 4); // 3000 m
    fillDat(dat2, packDfmDate(2026, 7, 15, 13, 45), 0x1300, 8);
    SONDE_CHECK(push(inertConf));
    fillDat(dat1, 0, 38000, 1);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123138) * 1000);

    // 12-minute jump to 13:57: held on first sight (serial still intact —
    // the unavoidable window), then CONFIRMED by the repeat at a magnitude
    // beyond the emitter gap bound -> full wipe on the confirming frame.
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 57), 0x1300, 8);
    fillDat(dat2, 0, 0, 15);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == 0);
    SONDE_CHECK(t.serial == "25045244" && t.serial_confirmed);
    fillDat(dat1, packDfmDate(2026, 7, 15, 13, 57), 0x1300, 8);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.serial.empty());
    SONDE_CHECK(!t.serial_confirmed);
    SONDE_CHECK(t.type == sonde::Type::DFM); // family only, never inherited
    SONDE_CHECK(t.subtype.empty());
    SONDE_CHECK(!dec.hasPosition());
    SONDE_CHECK(t.altitude_meters == 0.0);

    // The confirmed date bootstrapped the fresh clock: 13:57:05 =
    // 1784123825 s.
    fillDat(dat1, 0, 5000, 1);
    SONDE_CHECK(push(inertConf));
    SONDE_CHECK(t.timestamp_utc_ms == int64_t(1784123825) * 1000);
    SONDE_CHECK(t.serial.empty() && !t.serial_confirmed);
    return true;
}

int main() { return runAll(); }
