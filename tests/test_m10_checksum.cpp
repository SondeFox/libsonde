// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// M10/M20 frame-check function and single-byte error corrector.
//
// What anchors the check function's correctness here, in order of strength:
//  1. A REAL off-air captured M10 frame whose stored check bytes came from an
//     actual Meteomodem transmitter — an oracle independent of every software
//     implementation ever written.
//  2. Recorded golden vectors over deterministic pseudo-random frames of
//     every supported length.
//  3. Black-box algebraic properties any correct implementation must have
//     (GF(2) linearity, zero fixed point), checked directly.
//
// The corrector tests below use SYNTHETIC frames with INJECTED errors only.
// The project has no real M10/M20 captures containing transmission errors,
// so nothing here validates the corrector against real-world corruption —
// see the honesty note in m10_decoder.cpp for what a real capture would add.

#include "m10_decoder.h"
#include "multi_demod.h"
#include "target_store.h"
#include "test_harness.h"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {

// Deterministic frame filler (xorshift32, high byte taken per output byte).
void fillRandomFrame(uint8_t* f, int len, uint32_t seed) {
    uint32_t s = seed ? seed : 1u;
    for (int i = 0; i < len; ++i) {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        f[i] = uint8_t(s >> 24);
    }
}

// The frame helpers take a std::vector (the M20 frame, the capture) or the
// fixed-size M10Frame below.
template <class Frame>
void putBE16(Frame& f, size_t off, uint16_t v) {
    f[off] = uint8_t(v >> 8);
    f[off + 1] = uint8_t(v & 0xFF);
}
template <class Frame>
void putBE32(Frame& f, size_t off, uint32_t v) {
    f[off] = uint8_t(v >> 24);
    f[off + 1] = uint8_t((v >> 16) & 0xFF);
    f[off + 2] = uint8_t((v >> 8) & 0xFF);
    f[off + 3] = uint8_t(v & 0xFF);
}

// Store the trailing big-endian check value over the preceding bytes.
template <class Frame>
void storeCheck(Frame& f) {
    const uint16_t cs =
        sonde::M10Decoder::checkM10(f.data(), int(f.size()) - 2);
    f[f.size() - 2] = uint8_t(cs >> 8);
    f[f.size() - 1] = uint8_t(cs & 0xFF);
}

// Valid M10 (type 0x9F) frame at a chosen fix: position, altitude, TOW (ms)
// and serial are parameters so continuity-gate tests can build track steps.
//
// The frame is a fixed-size array, not a std::vector, because the tests copy
// it and flip a byte at a constant offset: with an array the compiler sees
// that the offset is inside the copy. With a vector GCC 13 at -O3 cannot rule
// out a copy of length zero and warns of a write past it
// (-Wstringop-overflow).
using M10Frame = std::array<uint8_t, 101>;

M10Frame buildM10FrameAt(double latDeg, double lonDeg, double altM,
                         uint32_t towMs, uint16_t week = 2300,
                         uint8_t snLast = 0x9A) {
    M10Frame f{};
    f[0] = 0x64;
    f[1] = 0x9F;
    putBE16(f, 0x04, uint16_t(int16_t(200)));  // vE 1.0 m/s
    putBE16(f, 0x06, uint16_t(int16_t(-400))); // vN -2.0 m/s
    putBE16(f, 0x08, uint16_t(int16_t(100)));  // vU 0.5 m/s
    putBE32(f, 0x0A, towMs);                   // TOW ms
    putBE32(f, 0x0E, uint32_t(int32_t(std::llround(latDeg * 4294967296.0 / 360.0))));
    putBE32(f, 0x12, uint32_t(int32_t(std::llround(lonDeg * 4294967296.0 / 360.0))));
    putBE32(f, 0x16, uint32_t(int32_t(std::llround(altM * 1000.0)))); // mm
    f[0x1E] = 7;                                  // sats: fix valid
    f[0x1F] = 18;
    putBE16(f, 0x20, week); // GPS week
    const uint8_t sn[5] = {0x12, 0x34, 0x56, 0x78, snLast};
    std::memcpy(&f[0x5D], sn, 5);
    f[0x62] = 42;
    storeCheck(f);
    return f;
}

// Minimal valid M10 frame: plausible fix, serial, counter (canonical values).
M10Frame buildM10Frame() {
    return buildM10FrameAt(48.0, 11.0, 5000.0, 345600000u);
}

// Find a (data) offset whose 0x41 corruption the bare corrector repairs
// uniquely on this frame, at or after `fromOff`. Correctability depends only
// on (offset, pattern), not on frame content, so the result is stable for a
// given geometry. Returns 0 when none exists (callers assert against that).
size_t findCorrectableOffset(const M10Frame& clean,
                             size_t fromOff = 2) {
    uint8_t repaired[101];
    for (size_t off = fromOff; off + 2 < clean.size(); ++off) {
        auto hit = clean;
        hit[off] ^= 0x41;
        if (sonde::M10Decoder::correctSingleByteError(hit.data(), hit.size(),
                                                      repaired) == int(off))
            return off;
    }
    return 0;
}

template <class Frame>
std::string hexOf(const Frame& f) {
    static const char kHex[] = "0123456789ABCDEF";
    std::string s;
    for (uint8_t b : f) {
        s.push_back(kHex[b >> 4]);
        s.push_back(kHex[b & 0xF]);
    }
    return s;
}

// Minimal valid M20 frame.
std::vector<uint8_t> buildM20Frame() {
    std::vector<uint8_t> f(70, 0);
    f[0] = 0x45;
    f[1] = 0x20;
    f[0x08] = 0x04; f[0x09] = 0x93; f[0x0A] = 0xE0; // alt 300000 cm = 3000 m
    putBE16(f, 0x0B, uint16_t(int16_t(150)));
    putBE16(f, 0x0D, uint16_t(int16_t(-250)));
    f[0x0F] = 0x05; f[0x10] = 0x46; f[0x11] = 0x00; // TOW seconds (24-bit BE)
    f[0x12] = 0x12; f[0x13] = 0x34; f[0x14] = 0x56; // sonde ID
    f[0x15] = 7;
    putBE16(f, 0x18, uint16_t(int16_t(80)));
    putBE32(f, 0x1C, uint32_t(int32_t(std::llround(-33.5 * 1e6))));
    putBE32(f, 0x20, uint32_t(int32_t(std::llround(151.25 * 1e6))));
    putBE16(f, 0x26, 2300);
    storeCheck(f);
    return f;
}

// The real off-air captured type-0x9F frame (same capture pinned in
// test_other_sondes.cpp): unfixed GPS, stored check value 0x017C.
std::vector<uint8_t> realCaptureFrame() {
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
    return f;
}

} // namespace

// ---- Check function: real-world anchor -------------------------------------

SONDE_TEST(checksum_matches_real_offair_transmitter) {
    auto f = realCaptureFrame();
    SONDE_CHECK(f.size() == 101);
    const uint16_t stored = uint16_t((f[99] << 8) | f[100]);
    SONDE_CHECK(stored == 0x017C);
    SONDE_CHECK(sonde::M10Decoder::checkM10(f.data(), 99) == stored);
    return true;
}

// ---- Check function: golden vectors ----------------------------------------

SONDE_TEST(checksum_matches_golden_vectors) {
    // Recorded values; frames regenerate deterministically from {len, seed}.
    struct Vec { int len; uint32_t seed; uint16_t expect; };
    static const Vec kGolden[] = {
        {1, 4097, 0x0029}, {1, 8193, 0x0052}, {1, 12289, 0x007B}, {1, 16385, 0x0005}, {1, 20481, 0x002C}, {1, 24577, 0x0057}, {1, 28673, 0x007E}, {1, 32769, 0x000A},
        {2, 4098, 0x293C}, {2, 8194, 0x52D7}, {2, 12290, 0x7BEE}, {2, 16386, 0x05A0}, {2, 20482, 0x2C99}, {2, 24578, 0x5772}, {2, 28674, 0x7E4B}, {2, 32770, 0x0AAE},
        {3, 4099, 0x3E9D}, {3, 8195, 0xD5C7}, {3, 12291, 0xEC91}, {3, 16387, 0xA262}, {3, 20483, 0x9B34}, {3, 24579, 0x706E}, {3, 28675, 0x4938}, {3, 32771, 0xAC3A},
        {8, 4104, 0xEA88}, {8, 8200, 0x2EAF}, {8, 12296, 0x2D1B}, {8, 16392, 0x480E}, {8, 20488, 0x4BBA}, {8, 24584, 0x8F9D}, {8, 28680, 0x8C29}, {8, 32776, 0xE2EC},
        {16, 4112, 0x68E5}, {16, 8208, 0x967F}, {16, 12304, 0x50C0}, {16, 16400, 0xB760}, {16, 20496, 0x71DF}, {16, 24592, 0x8F45}, {16, 28688, 0x49FA}, {16, 32784, 0xE872},
        {32, 4128, 0xDDB3}, {32, 8224, 0xFC9D}, {32, 12320, 0xDCD1}, {32, 16416, 0xF723}, {32, 20512, 0xD76F}, {32, 24608, 0xF641}, {32, 28704, 0xD60D}, {32, 32800, 0x0506},
        {68, 4164, 0xAF5B}, {68, 8260, 0xB558}, {68, 12356, 0x3491}, {68, 16452, 0x2050}, {68, 20548, 0xA199}, {68, 24644, 0xBB9A}, {68, 28740, 0x3A53}, {68, 32836, 0x84CF},
        {70, 4166, 0xCB75}, {70, 8262, 0xFF05}, {70, 12358, 0xA148}, {70, 16454, 0x3C56}, {70, 20550, 0x621B}, {70, 24646, 0x566B}, {70, 28742, 0x0826}, {70, 32838, 0xA11D},
        {99, 4195, 0x7196}, {99, 8291, 0x2ECC}, {99, 12387, 0xAE9D}, {99, 16483, 0x1557}, {99, 20579, 0x9506}, {99, 24675, 0xCA5C}, {99, 28771, 0x4A0D}, {99, 32867, 0xE2A4},
        {101, 4197, 0x2514}, {101, 8293, 0xDF88}, {101, 12389, 0x384B}, {101, 16485, 0x3D90}, {101, 20581, 0xDA53}, {101, 24677, 0x20CF}, {101, 28773, 0xC70C}, {101, 32869, 0xFE3F},
    };
    uint8_t f[101];
    for (const Vec& v : kGolden) {
        fillRandomFrame(f, v.len, v.seed);
        SONDE_CHECK(sonde::M10Decoder::checkM10(f, v.len) == v.expect);
    }
    return true;
}

// ---- Check function: algebraic properties any correct form must have -------

SONDE_TEST(checksum_is_gf2_linear_with_zero_fixed_point) {
    uint8_t a[101], b[101], x[101], zero[101];
    std::memset(zero, 0, sizeof(zero));
    for (int len : {1, 5, 68, 99, 101}) {
        // All-zero input of any length maps to 0 (linear, not affine).
        SONDE_CHECK(sonde::M10Decoder::checkM10(zero, len) == 0);
        // Superposition: check(a ^ b) == check(a) ^ check(b).
        for (uint32_t t = 0; t < 200; ++t) {
            fillRandomFrame(a, len, 0xA0000000u + uint32_t(len) * 512u + t);
            fillRandomFrame(b, len, 0xB0000000u + uint32_t(len) * 512u + t);
            for (int i = 0; i < len; ++i) x[i] = uint8_t(a[i] ^ b[i]);
            SONDE_CHECK(sonde::M10Decoder::checkM10(x, len) ==
                        (sonde::M10Decoder::checkM10(a, len) ^
                         sonde::M10Decoder::checkM10(b, len)));
        }
    }
    return true;
}

// ---- Corrector: measured syndrome-map collision numbers --------------------

SONDE_TEST(syndrome_map_collision_rate_is_measured_not_assumed) {
    const auto s = sonde::M10Decoder::correctionStats();
    std::printf("    syndrome map: %u candidates, %u unique (correctable), "
                "%u ambiguous syndromes covering %u candidates, "
                "%u undetectable\n",
                s.candidates, s.unique_syndromes, s.ambiguous_syndromes,
                s.ambiguous_candidates, s.undetectable);
    // 99 data positions + 2 stored-check bytes, 255 patterns each.
    SONDE_CHECK(s.candidates == 101u * 255u);
    // Every single-byte error is at least DETECTED.
    SONDE_CHECK(s.undetectable == 0u);
    // Measured (deterministic) collision structure of this checksum:
    // 48.8% of candidates are uniquely correctable, the rest refused.
    SONDE_CHECK(s.unique_syndromes == 12578u);
    SONDE_CHECK(s.ambiguous_syndromes == 5793u);
    SONDE_CHECK(s.ambiguous_candidates == 13177u);
    SONDE_CHECK(s.unique_syndromes + s.ambiguous_candidates == s.candidates);
    return true;
}

// ---- Corrector: exhaustive single-byte errors, M10 geometry ----------------

SONDE_TEST(corrector_exhaustive_single_byte_errors_m10) {
    // Every (offset, pattern) on a valid 101-byte frame: the corrector must
    // either restore the frame EXACTLY or refuse — never mis-repair. The
    // number of successes must equal the number of uniquely mapped
    // syndromes: for the full-length span this enumeration IS the syndrome
    // map, one candidate per (offset, pattern).
    const auto clean = buildM10Frame();
    auto hit = clean;
    uint8_t repaired[101];
    uint32_t corrected = 0, refused = 0;
    for (size_t off = 0; off < clean.size(); ++off) {
        for (int pat = 1; pat < 256; ++pat) {
            hit = clean;
            hit[off] ^= uint8_t(pat);
            const int got = sonde::M10Decoder::correctSingleByteError(
                hit.data(), hit.size(), repaired);
            if (got < 0) {
                ++refused;
                continue;
            }
            SONDE_CHECK(size_t(got) == off);
            SONDE_CHECK(std::memcmp(repaired, clean.data(), clean.size()) == 0);
            ++corrected;
        }
    }
    std::printf("    M10 exhaustive: %u corrected, %u refused of %zu\n",
                corrected, refused, clean.size() * 255);
    SONDE_CHECK(corrected == 12578u); // == unique_syndromes, see stats test
    SONDE_CHECK(corrected + refused == clean.size() * 255);
    return true;
}

// ---- Corrector: exhaustive single-byte errors, M20 geometry ----------------

SONDE_TEST(corrector_exhaustive_single_byte_errors_m20) {
    // The syndrome table is built once for the LONGEST span; for the shorter
    // M20 span it is conservative (candidates that only exist at M10 depths
    // still count as ambiguity), so the corrected count here is what the
    // shared table achieves, measured — not the M20-only optimum.
    const auto clean = buildM20Frame();
    auto hit = clean;
    uint8_t repaired[101];
    uint32_t corrected = 0, refused = 0;
    for (size_t off = 0; off < clean.size(); ++off) {
        for (int pat = 1; pat < 256; ++pat) {
            hit = clean;
            hit[off] ^= uint8_t(pat);
            const int got = sonde::M10Decoder::correctSingleByteError(
                hit.data(), hit.size(), repaired);
            if (got < 0) {
                ++refused;
                continue;
            }
            SONDE_CHECK(size_t(got) == off);
            SONDE_CHECK(std::memcmp(repaired, clean.data(), clean.size()) == 0);
            ++corrected;
        }
    }
    std::printf("    M20 exhaustive: %u corrected, %u refused of %zu\n",
                corrected, refused, clean.size() * 255);
    SONDE_CHECK(corrected + refused == clean.size() * 255);
    // Measured with the shared (M10-depth) table: 48.1% of M20 single-byte
    // errors are corrected. Content-independent, hence pinnable.
    SONDE_CHECK(corrected == 8577u);
    return true;
}

// ---- Decoder path: a repaired frame yields the clean frame's telemetry -----

SONDE_TEST(decode_corrects_single_byte_error_and_demotes_serial_trust) {
    const auto clean = buildM10Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry ref;
    // The clean decode also establishes the continuity reference the
    // repaired frames below are checked against (same fix, dt = 0).
    SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), ref));
    SONDE_CHECK(!dec.lastFrameCorrected());
    SONDE_CHECK(dec.lastCorrectionOffset() == -1);
    SONDE_CHECK(ref.serial_confirmed); // clean frame: confirmed by the check
    // Clean-frame emission: repair status negative, raw bytes populated.
    SONDE_CHECK(!ref.frame_corrected);
    SONDE_CHECK(ref.correction_offset == -1);
    SONDE_CHECK(ref.raw_frame_hex.size() == 202); // 101 bytes
    SONDE_CHECK(ref.raw_frame_hex == hexOf(clean));

    uint32_t corrected = 0, refused = 0;
    for (size_t off = 2; off < 99; ++off) { // data bytes past the geometry pair
        auto hit = clean;
        hit[off] ^= 0x41;
        sonde::Telemetry t;
        const bool ok = dec.decodeFrame(hit.data(), hit.size(), t);
        if (!ok) {
            ++refused;
            SONDE_CHECK(!dec.lastFrameCorrected());
            continue;
        }
        ++corrected;
        SONDE_CHECK(dec.lastFrameCorrected());
        SONDE_CHECK(dec.lastCorrectionOffset() == int(off));
        // The repair status must ride on the emitted telemetry itself...
        SONDE_CHECK(t.frame_corrected);
        SONDE_CHECK(t.correction_offset == int(off));
        // ...with the raw bytes AS RECEIVED (pre-repair), so the capture can
        // replay the repair decision offline.
        SONDE_CHECK(t.raw_frame_hex.size() == 202);
        SONDE_CHECK(t.raw_frame_hex == hexOf(hit));
        SONDE_CHECK(t.raw_frame_hex != ref.raw_frame_hex);
        // The repaired frame must reproduce the clean frame's telemetry...
        SONDE_CHECK(t.serial == ref.serial);
        SONDE_CHECK(t.frame_counter == ref.frame_counter);
        SONDE_CHECK(t.latitude_deg == ref.latitude_deg);
        SONDE_CHECK(t.longitude_deg == ref.longitude_deg);
        SONDE_CHECK(t.altitude_meters == ref.altitude_meters);
        SONDE_CHECK(t.crc_ok);
        SONDE_CHECK(t.position_epoch_complete);
        // ...but must NOT claim a confirmed serial: the repair rests on the
        // single-byte-error model, which a multi-byte error can alias.
        SONDE_CHECK(!t.serial_confirmed);
    }
    std::printf("    decode-level (pattern 0x41): %u corrected, %u refused "
                "of 97 data offsets\n",
                corrected, refused);
    // Correctability depends only on (offset, pattern), not frame content;
    // the measured split is deterministic and pinned.
    SONDE_CHECK(corrected == 82);
    SONDE_CHECK(corrected + refused == 97);
    return true;
}

// ---- Decoder path: structural refusals -------------------------------------

SONDE_TEST(decode_refuses_ambiguous_and_gated_repairs) {
    const auto clean = buildM10Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry t;

    // A corrupted LAST data byte (d = 0) is structurally ambiguous with a
    // corrupted check low byte — refused for every pattern.
    for (int pat = 1; pat < 256; ++pat) {
        auto hit = clean;
        hit[98] ^= uint8_t(pat);
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
    }
    // Same ambiguity seen from the other side: corrupted check LOW byte.
    for (int pat = 1; pat < 256; ++pat) {
        auto hit = clean;
        hit[100] ^= uint8_t(pat);
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
    }
    // Geometry gate: a frame whose TYPE byte took the hit reads as unknown
    // geometry — no repair attempt is made even though the syndrome may be
    // uniquely mapped (a repair must never invent the frame's identity).
    {
        auto hit = clean;
        hit[1] ^= 0x02; // 0x9F -> 0x9D: not a known type byte
        SONDE_CHECK(hit[1] != 0x9F && hit[1] != 0x8F && hit[1] != 0xAF);
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
        SONDE_CHECK(!dec.lastFrameCorrected());
    }
    // Length byte likewise.
    {
        auto hit = clean;
        hit[0] ^= 0x01;
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
        SONDE_CHECK(!dec.lastFrameCorrected());
    }
    return true;
}

// ---- Decoder path: cross-lane slices must never be "repaired" --------------

SONDE_TEST(decode_never_repairs_cross_lane_slice_of_m20_transmission) {
    // M10 and M20 share the sync pattern, so the M10 lane hands the decoder
    // 101-byte slices of M20 transmissions: a REAL 70-byte M20 frame (whose
    // geometry bytes 0x45/0x20 are genuinely valid) followed by 31 bytes of
    // whatever the demod sliced next. The checksum over 99 bytes fails, and
    // for ~19% of garbage tails the syndrome aliases a unique single-byte
    // candidate — without the exact-length geometry gate the corrector would
    // launder such slices into checksum-valid buffers and DOUBLE-EMIT the
    // frame. Exercise many tails: none may decode.
    const auto m20 = buildM20Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    // Give the decoder a fully-established continuity reference for this
    // very sonde first, so the refusals below are provably the GEOMETRY
    // gate's doing — the strongest version of the claim.
    SONDE_CHECK(dec.decodeFrame(m20.data(), m20.size(), t));
    for (uint32_t k = 0; k < 500; ++k) {
        std::vector<uint8_t> slice(101);
        std::memcpy(slice.data(), m20.data(), m20.size());
        fillRandomFrame(slice.data() + 70, 31, 0x511CE000u + k);
        SONDE_CHECK(!dec.decodeFrame(slice.data(), slice.size(), t));
        SONDE_CHECK(!dec.lastFrameCorrected());
        // The slice is still retained for capture, classified as a frame no
        // repair was even attempted on (not an exact-length known geometry).
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 101);
        SONDE_CHECK(dec.lastFailedFrame().repair ==
                    sonde::M10Decoder::RepairOutcome::NotAttempted);
    }
    return true;
}

// ---- Decoder path: repaired check-high byte --------------------------------

SONDE_TEST(decode_repairs_corrupted_check_high_byte_when_unique) {
    // A corrupted stored-check HIGH byte leaves the data span intact; when
    // its syndrome (pattern << 8) is uniquely mapped the frame is accepted
    // with the check byte repaired. Count what the table actually delivers.
    // The clean decode first establishes the continuity reference the
    // repaired frames must match (they do: identical data span, dt = 0).
    const auto clean = buildM10Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), t));
    uint32_t corrected = 0;
    for (int pat = 1; pat < 256; ++pat) {
        auto hit = clean;
        hit[99] ^= uint8_t(pat);
        if (dec.decodeFrame(hit.data(), hit.size(), t)) {
            SONDE_CHECK(dec.lastFrameCorrected());
            SONDE_CHECK(dec.lastCorrectionOffset() == 99);
            SONDE_CHECK(t.frame_corrected);
            SONDE_CHECK(t.correction_offset == 99);
            SONDE_CHECK(t.serial == "123456789A");
            ++corrected;
        }
    }
    std::printf("    check-high-byte repairs accepted: %u / 255\n", corrected);
    SONDE_CHECK(corrected == 192); // measured, deterministic
    return true;
}

// ---- Decoder path: M20 geometry --------------------------------------------

SONDE_TEST(decode_corrects_m20_frame) {
    const auto clean = buildM20Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry ref;
    // Clean decode: emission fields + continuity reference for the repairs.
    SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), ref));
    SONDE_CHECK(!dec.lastFrameCorrected());
    SONDE_CHECK(!ref.frame_corrected);
    SONDE_CHECK(ref.raw_frame_hex.size() == 140); // 70 bytes
    SONDE_CHECK(ref.raw_frame_hex == hexOf(clean));

    uint32_t corrected = 0;
    for (size_t off = 2; off < 68; ++off) {
        auto hit = clean;
        hit[off] ^= 0x08;
        sonde::Telemetry t;
        if (dec.decodeFrame(hit.data(), hit.size(), t)) {
            SONDE_CHECK(dec.lastFrameCorrected());
            SONDE_CHECK(dec.lastCorrectionOffset() == int(off));
            SONDE_CHECK(t.frame_corrected);
            SONDE_CHECK(t.correction_offset == int(off));
            SONDE_CHECK(t.raw_frame_hex == hexOf(hit)); // as received
            SONDE_CHECK(t.serial == ref.serial);
            SONDE_CHECK(t.latitude_deg == ref.latitude_deg);
            SONDE_CHECK(t.longitude_deg == ref.longitude_deg);
            SONDE_CHECK(!t.serial_confirmed);
            ++corrected;
        }
    }
    std::printf("    M20 decode-level (pattern 0x08): %u corrected of 66 "
                "data offsets\n",
                corrected);
    SONDE_CHECK(corrected > 0);
    return true;
}

// ---- Decoder path: the real captured frame, corrector vs continuity gate ---

SONDE_TEST(real_capture_repairable_by_corrector_but_gated_at_decode) {
    // Real off-air frame, SYNTHETIC injected error (the capture itself is
    // error-free; no real corrupted capture exists to test against). This
    // frame is UNFIXED (zero satellites -> no position), so its repairs can
    // never be corroborated by the continuity gate: the BARE corrector must
    // restore it exactly, and decodeFrame must nevertheless REFUSE it — a
    // repair without a corroborating track may be a miscorrection that
    // merely satisfies the check, and a no-position frame contributes
    // nothing the refusal could cost beyond liveness.
    const auto clean = realCaptureFrame();
    sonde::M10Decoder dec;
    sonde::Telemetry t;
    uint8_t repaired[101];
    uint32_t bareCorrected = 0;
    for (size_t off = 2; off < 99; ++off) {
        auto hit = clean;
        hit[off] ^= 0x80;
        const int got = sonde::M10Decoder::correctSingleByteError(
            hit.data(), hit.size(), repaired);
        if (got < 0) continue;
        // Bare mechanism: exact restoration of the real transmitted bytes.
        SONDE_CHECK(size_t(got) == off);
        SONDE_CHECK(std::memcmp(repaired, clean.data(), clean.size()) == 0);
        ++bareCorrected;
        // Decode level: refused (no continuity reference can ever exist for
        // a no-fix track), and retained for capture as a refused repair.
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
        SONDE_CHECK(!dec.lastFrameCorrected());
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 101);
        SONDE_CHECK(dec.lastFailedFrame().repair ==
                    sonde::M10Decoder::RepairOutcome::RepairRefused);
        SONDE_CHECK(dec.lastFailedFrame().refused_repair_offset == int(off));
    }
    std::printf("    real-capture 0x80 errors: %u bare-corrector repairs, "
                "all refused by the continuity gate (no-fix frame)\n",
                bareCorrected);
    SONDE_CHECK(bareCorrected > 0);
    // The CLEAN capture still decodes (serial/liveness, NaN position kept)...
    SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), t));
    SONDE_CHECK(t.serial == "021483DC22");
    SONDE_CHECK(t.frame_counter == 158u);
    SONDE_CHECK(!std::isfinite(t.latitude_deg));
    SONDE_CHECK(!t.frame_corrected);
    SONDE_CHECK(t.raw_frame_hex.size() == 202);
    // ...and repairs stay refused even after it: a no-position frame can
    // never establish the reference a repair needs.
    auto hit = clean;
    hit[4] ^= 0x80;
    SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
    return true;
}

// ---- Continuity gate: repaired frames must be a plausible track step -------

SONDE_TEST(continuity_gate_refuses_implausible_repaired_positions) {
    // A repaired frame's position must be a physically plausible step from
    // the last CLEAN accepted fix; otherwise the repair is discarded. The
    // injected error here is a TRUE single-byte error, so the repair itself
    // is always exact — what changes between cases is only where the frame
    // CLAIMS the sonde is relative to the established track.
    const uint32_t t0 = 345600000u; // TOW ms of the reference fix
    const auto refFrame = buildM10FrameAt(48.0, 11.0, 5000.0, t0);
    const size_t off = findCorrectableOffset(refFrame);
    SONDE_CHECK(off >= 2);

    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(refFrame.data(), refFrame.size(), t));

    // Implausible: ~111 km north one second later. Refused, retained.
    {
        auto far = buildM10FrameAt(49.0, 11.0, 5000.0, t0 + 1000);
        far[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(far.data(), far.size(), t));
        SONDE_CHECK(!dec.lastFrameCorrected());
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 101);
        SONDE_CHECK(dec.lastFailedFrame().repair ==
                    sonde::M10Decoder::RepairOutcome::RepairRefused);
        SONDE_CHECK(dec.lastFailedFrame().refused_repair_offset == int(off));
    }
    // Plausible: ~130 m one second later. Accepted, marked corrected.
    {
        auto near = buildM10FrameAt(48.001, 11.0005, 5010.0, t0 + 1000);
        near[off] ^= 0x41;
        SONDE_CHECK(dec.decodeFrame(near.data(), near.size(), t));
        SONDE_CHECK(t.frame_corrected);
        SONDE_CHECK(t.correction_offset == int(off));
        SONDE_CHECK(!t.serial_confirmed);
        SONDE_CHECK_NEAR(t.latitude_deg, 48.001, 1e-6);
    }
    // CLEAN frames are NOT gated (the checksum alone vouches for them, as
    // ever): the same 111-km jump decodes fine when uncorrupted, and it
    // moves the reference — after which repairs near the NEW fix pass.
    {
        auto farClean = buildM10FrameAt(49.0, 11.0, 5000.0, t0 + 2000);
        SONDE_CHECK(dec.decodeFrame(farClean.data(), farClean.size(), t));
        SONDE_CHECK(!t.frame_corrected);
        SONDE_CHECK(t.serial_confirmed);
        auto nearNew = buildM10FrameAt(49.0005, 11.0, 5000.0, t0 + 3000);
        nearNew[off] ^= 0x41;
        SONDE_CHECK(dec.decodeFrame(nearNew.data(), nearNew.size(), t));
        SONDE_CHECK(t.frame_corrected);
    }
    return true;
}

SONDE_TEST(continuity_gate_requires_reference_identity_and_forward_time) {
    const uint32_t t0 = 345600000u;
    const auto refFrame = buildM10FrameAt(48.0, 11.0, 5000.0, t0);
    const size_t off = findCorrectableOffset(refFrame);
    SONDE_CHECK(off >= 2);

    // No reference yet (fresh decoder / start of track): repairs refused.
    {
        sonde::M10Decoder fresh;
        sonde::Telemetry t;
        auto hit = refFrame;
        hit[off] ^= 0x41;
        SONDE_CHECK(!fresh.decodeFrame(hit.data(), hit.size(), t));
        SONDE_CHECK(fresh.lastFailedFrame().repair ==
                    sonde::M10Decoder::RepairOutcome::RepairRefused);
    }

    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(refFrame.data(), refFrame.size(), t));

    // Same position, but a DIFFERENT serial: a repair may never introduce a
    // new sonde identity. Refused.
    {
        auto other =
            buildM10FrameAt(48.0, 11.0, 5000.0, t0 + 1000, 2300, 0x9B);
        other[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(other.data(), other.size(), t));
    }
    // Time running backwards: refused.
    {
        auto back = buildM10FrameAt(48.0, 11.0, 5000.0, t0 - 5000);
        back[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(back.data(), back.size(), t));
    }
    // Reference older than the age cap (400 s > 300 s), even with an
    // identical position: refused.
    {
        auto late = buildM10FrameAt(48.0, 11.0, 5000.0, t0 + 400000);
        late[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(late.data(), late.size(), t));
    }
    // No frame-borne timestamp (GPS week 0): refused.
    {
        auto noTime = buildM10FrameAt(48.0, 11.0, 5000.0, t0 + 1000, 0);
        noTime[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(noTime.data(), noTime.size(), t));
    }
    // Zero-satellite frame (no position to corroborate): refused.
    {
        auto noFix = buildM10FrameAt(48.0, 11.0, 5000.0, t0 + 1000);
        noFix[0x1E] = 0;
        storeCheck(noFix);
        noFix[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(noFix.data(), noFix.size(), t));
    }
    // Control: the un-tampered near-in-time frame with the reference serial
    // still repairs fine after all those refusals.
    {
        auto goodStep = buildM10FrameAt(48.0001, 11.0, 5001.0, t0 + 1000);
        goodStep[off] ^= 0x41;
        SONDE_CHECK(dec.decodeFrame(goodStep.data(), goodStep.size(), t));
        SONDE_CHECK(t.frame_corrected);
    }
    return true;
}

SONDE_TEST(repaired_frames_never_become_the_continuity_reference) {
    // If repaired frames could update the reference, a chain of individually
    // plausible miscorrections could random-walk the track. Pin the anchor:
    // every repair is checked against the last CLEAN fix.
    const uint32_t t0 = 345600000u;
    const auto refFrame = buildM10FrameAt(48.0, 11.0, 5000.0, t0);
    const size_t off = findCorrectableOffset(refFrame);
    SONDE_CHECK(off >= 2);

    sonde::M10Decoder dec;
    sonde::Telemetry t;
    SONDE_CHECK(dec.decodeFrame(refFrame.data(), refFrame.size(), t));

    // R1: 600 m north at +1 s — inside the ball (500 + 150*1 = 650 m).
    const double degPer600m = 600.0 / 111320.0;
    auto r1 = buildM10FrameAt(48.0 + degPer600m, 11.0, 5000.0, t0 + 1000);
    r1[off] ^= 0x41;
    SONDE_CHECK(dec.decodeFrame(r1.data(), r1.size(), t));
    SONDE_CHECK(t.frame_corrected);

    // R2: 1200 m north of the CLEAN reference at +2 s. Against the clean
    // reference the ball is 500 + 150*2 = 800 m -> refused. Had R1 (600 m,
    // accepted just above) become the reference, R2 would sit only 600 m
    // from it at dt = 1 s (ball 650 m) and would be ACCEPTED — so this
    // refusal proves the reference did not move.
    auto r2 = buildM10FrameAt(48.0 + 2 * degPer600m, 11.0, 5000.0, t0 + 2000);
    r2[off] ^= 0x41;
    SONDE_CHECK(!dec.decodeFrame(r2.data(), r2.size(), t));
    SONDE_CHECK(!dec.lastFrameCorrected());
    return true;
}

// ---- Failed-frame surfacing for the development capture --------------------

SONDE_TEST(failed_frame_api_surfaces_unrepairable_frames) {
    sonde::M10Decoder dec;
    sonde::Telemetry t;

    // (a) A checksum-failed buffer that is not a known frame geometry: no
    // repair attempted, but the bytes and both check values are retained.
    {
        std::vector<uint8_t> junk(101);
        fillRandomFrame(junk.data(), 101, 0xBADF00Du);
        junk[0] = 0x00; // definitely not 0x64/0x45
        // (astronomically unlikely to be checksum-valid; assert anyway)
        SONDE_CHECK(sonde::M10Decoder::checkM10(junk.data(), 99) !=
                    uint16_t((junk[99] << 8) | junk[100]));
        SONDE_CHECK(!dec.decodeFrame(junk.data(), junk.size(), t));
        const auto& ff = dec.lastFailedFrame();
        SONDE_CHECK(ff.frame_len == 101);
        SONDE_CHECK(std::memcmp(ff.frame, junk.data(), 101) == 0);
        SONDE_CHECK(ff.computed_check ==
                    sonde::M10Decoder::checkM10(junk.data(), 99));
        SONDE_CHECK(ff.stored_check == uint16_t((junk[99] << 8) | junk[100]));
        SONDE_CHECK(ff.repair ==
                    sonde::M10Decoder::RepairOutcome::NotAttempted);
        SONDE_CHECK(ff.refused_repair_offset == -1);
    }
    // (b) Structurally ambiguous error (last data byte, d = 0 class): a
    // repair was attempted but no unique explanation exists.
    {
        auto hit = buildM10Frame();
        hit[98] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
        const auto& ff = dec.lastFailedFrame();
        SONDE_CHECK(ff.frame_len == 101);
        SONDE_CHECK(std::memcmp(ff.frame, hit.data(), 101) == 0);
        SONDE_CHECK(ff.repair ==
                    sonde::M10Decoder::RepairOutcome::NoUniqueRepair);
        SONDE_CHECK(ff.refused_repair_offset == -1);
    }
    // (c) A unique repair refused by the continuity gate (no reference yet):
    // the record names the offset the refused repair pointed at.
    {
        const auto clean = buildM10Frame();
        const size_t off = findCorrectableOffset(clean);
        SONDE_CHECK(off >= 2);
        auto hit = clean;
        hit[off] ^= 0x41;
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t));
        const auto& ff = dec.lastFailedFrame();
        SONDE_CHECK(ff.frame_len == 101);
        SONDE_CHECK(std::memcmp(ff.frame, hit.data(), 101) == 0); // as received
        SONDE_CHECK(ff.repair ==
                    sonde::M10Decoder::RepairOutcome::RepairRefused);
        SONDE_CHECK(ff.refused_repair_offset == int(off));
    }
    // (d) A successful decode clears the retained record.
    {
        const auto clean = buildM10Frame();
        SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), t));
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 0);
    }
    // (e) A checksum-VALID frame whose fields fail plausibility (latitude
    // 95 deg) is NOT corruption evidence: not retained.
    {
        auto bad = buildM10FrameAt(95.0, 11.0, 5000.0, 345600000u);
        SONDE_CHECK(!dec.decodeFrame(bad.data(), bad.size(), t));
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 0);
    }
    // (f) reset() clears both the retained frame and the continuity
    // reference: the plausible repair from (d)'s track is refused again.
    {
        const auto clean = buildM10Frame();
        SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), t)); // ref ok
        const size_t off = findCorrectableOffset(clean);
        auto hit = clean;
        hit[off] ^= 0x41;
        SONDE_CHECK(dec.decodeFrame(hit.data(), hit.size(), t)); // repairs
        dec.reset();
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 0);
        SONDE_CHECK(!dec.decodeFrame(hit.data(), hit.size(), t)); // refused
        SONDE_CHECK(dec.lastFailedFrame().repair ==
                    sonde::M10Decoder::RepairOutcome::RepairRefused);
    }
    return true;
}

// ---- Honesty: measured aliasing exposure under the WRONG error model -------

SONDE_TEST(measure_two_byte_error_miscorrection_exposure) {
    // The corrector assumes a single corrupted byte. A TWO-byte error can
    // alias a uniquely mapped single-byte syndrome, producing a checksum-
    // valid but WRONG frame ("miscorrection"). This is inherent to any
    // corrector without added redundancy; measure it so it is a number, not
    // a hope. Two levels are measured here:
    //  - CORRECTOR level (bare mechanism): how often a random two-byte error
    //    aliases a unique single-byte syndrome at all (~35%; higher than the
    //    naive unique/65536 ~= 19% because a two-byte-error syndrome is the
    //    XOR of two single-byte syndromes and concentrates in the same
    //    low-rank A^d images the unique entries occupy).
    //  - DECODE level (after the cross-frame continuity gate): how many of
    //    those aliased repairs are still ACCEPTED. The reference is re-pinned
    //    to the clean fix before every trial (an undetected syndrome-0 error
    //    accepted as "clean" would otherwise poison it mid-measurement), so
    //    this is the gate's residual exposure under the most favorable
    //    conditions the field could offer it.
    // On every accepted miscorrection the CONTAINMENT property is asserted:
    // the frame keeps the reference serial and stays inside the dt-scaled
    // plausibility ball — the residual failure mode is "slightly wrong
    // nearby fix", never a teleport or an identity forgery.
    // The bounds are regression tripwires only — nothing about these rates
    // is validated against real-world error statistics.
    const auto clean = buildM10Frame();
    sonde::M10Decoder dec;
    sonde::Telemetry ref;
    SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), ref));
    sonde::Telemetry t;
    uint8_t repaired[101];
    uint32_t trials = 0, aliased = 0, accepted = 0, refused = 0,
             undetected = 0;
    uint8_t rnd[6];
    for (uint32_t k = 0; k < 20000; ++k) {
        fillRandomFrame(rnd, 6, 0xC0FFEE00u + k);
        const size_t offA = 2 + (uint32_t(rnd[0] | (rnd[1] << 8)) % 97);
        const size_t offB = 2 + (uint32_t(rnd[2] | (rnd[3] << 8)) % 97);
        if (offA == offB) continue;
        const uint8_t patA = rnd[4] ? rnd[4] : 1;
        const uint8_t patB = rnd[5] ? rnd[5] : 1;
        auto hit = clean;
        hit[offA] ^= patA;
        hit[offB] ^= patB;
        ++trials;
        // Corrector level: does the wrong-model repair alias at all?
        if (sonde::M10Decoder::correctSingleByteError(hit.data(), hit.size(),
                                                      repaired) >= 0)
            ++aliased;
        // Decode level, with the reference freshly pinned to the clean fix.
        SONDE_CHECK(dec.decodeFrame(clean.data(), clean.size(), ref));
        if (dec.decodeFrame(hit.data(), hit.size(), t)) {
            if (dec.lastFrameCorrected()) {
                ++accepted; // a wrong repair survived every gate
                // Containment: identity, time and position stay inside the
                // gate's ball around the clean reference.
                SONDE_CHECK(t.serial == ref.serial);
                SONDE_CHECK(t.timestamp_utc_ms >= ref.timestamp_utc_ms);
                const double dtS =
                    double(t.timestamp_utc_ms - ref.timestamp_utc_ms) * 1e-3;
                SONDE_CHECK(dtS <= 300.0);
                const double dLatM =
                    (t.latitude_deg - ref.latitude_deg) * 111320.0;
                const double dLonM = (t.longitude_deg - ref.longitude_deg) *
                                     111320.0 *
                                     std::cos(ref.latitude_deg *
                                              3.14159265358979323846 / 180.0);
                SONDE_CHECK(std::hypot(dLatM, dLonM) <= 500.0 + 150.0 * dtS);
                SONDE_CHECK(std::fabs(t.altitude_meters - ref.altitude_meters) <=
                            300.0 + 120.0 * dtS);
            } else {
                ++undetected; // 2-byte error with syndrome 0
            }
        } else {
            ++refused;
        }
    }
    std::printf("    two-byte errors: %u trials, %u aliased at the corrector "
                "(%.1f%%), %u accepted after the continuity gate (%.1f%%), "
                "%u refused, %u undetected-by-checksum\n",
                trials, aliased, 100.0 * double(aliased) / double(trials),
                accepted, 100.0 * double(accepted) / double(trials), refused,
                undetected);
    SONDE_CHECK(trials > 15000);
    // Corrector-level aliasing: ~35%, tripwire only.
    SONDE_CHECK(double(aliased) / double(trials) > 0.20);
    SONDE_CHECK(double(aliased) / double(trials) < 0.45);
    // The continuity gate must strictly reduce the accepted rate below the
    // aliasing rate (measured: it removes the position/time/serial-damaging
    // majority; what remains is corruption in bytes the parsers ignore or
    // sub-slack field noise).
    SONDE_CHECK(accepted < aliased);
    SONDE_CHECK(double(accepted) / double(trials) < 0.30);
    return true;
}

// ---- MultiDemod failed-frame EMISSION (the development-capture gate) -------
//
// The tests above pin the decoder-level FailedFrame API; these pin the demod
// layer that turns a retained failure into a Telemetry emission
// (multi_demod.cpp, tryLaneFrameAt: gate check + takeFailedFrameToken +
// emitFailedFrame). tryLaneFrameAt is private, so the branch is driven the
// way the app drives it: synthesized biphase-mark audio through pushAudio.
// The encoder/synth helpers mirror the ground-truth-pinned ones in
// test_other_sondes.cpp (m10_biphase_encoder_matches_documented_chip_patterns
// anchors that encoder to the protocol).

namespace {

// Transmitter 32-chip sync; the registry header is this advanced by one chip.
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

// One complete transmission: sync chips + the biphase-encoded frame. Each
// transmission is self-contained (the header correlator re-anchors on every
// sync), so concatenating the returned blocks yields a valid burst stream.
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

// The canonical checksum-FAILING M10 frame every gate test below transmits:
// the last data byte corrupted — the structurally ambiguous class
// (NoUniqueRepair, see decode_refuses_ambiguous_and_gated_repairs), so the
// decode fails deterministically for every decoder state and the frame is
// retained for capture.
std::vector<uint8_t> buildFailingM10Frame() {
    auto f = buildM10Frame();
    f[98] ^= 0x41;
    return std::vector<uint8_t>(f.begin(), f.end());
}

bool findRawChannel(const sonde::Telemetry& t, const char* name, double& out) {
    for (int i = 0; i < t.raw_channel_count; ++i) {
        if (std::strcmp(t.raw_channels[i].name, name) == 0) {
            out = t.raw_channels[i].value;
            return true;
        }
    }
    return false;
}

} // namespace

// The process-global capture gate (C linkage, deliberately not part of the
// versioned sonde.h ABI): consumers declare it locally, exactly as the JNI
// bridge does — see the block comment in multi_demod.cpp.
extern "C" void sonde_set_failed_frame_capture(int enabled);
extern "C" int sonde_get_failed_frame_capture(void);

// NOTE ON ORDER: the gate and its token bucket are process-global, so these
// tests are order-aware. This one must run before any test flips the gate
// (it reads the power-on default), and the rate-limiter test accounts for
// the handful of tokens the gate-ON test spends just before it.

SONDE_TEST(failed_frame_capture_gate_defaults_off_and_round_trips) {
    // No earlier test in this binary touches the gate, so this reads the
    // process-wide power-on default. It MUST be off: every normal user runs
    // with the capture disabled.
    SONDE_CHECK(sonde_get_failed_frame_capture() == 0);
    sonde_set_failed_frame_capture(1);
    SONDE_CHECK(sonde_get_failed_frame_capture() == 1);
    sonde_set_failed_frame_capture(0);
    SONDE_CHECK(sonde_get_failed_frame_capture() == 0);
    return true;
}

SONDE_TEST(multi_demod_gate_off_emits_nothing_for_checksum_failing_m10) {
    const auto bad = buildFailingM10Frame();
    // Prove the transmitted frame is exactly the retained-for-capture class:
    // checksum fails and the decoder keeps it for the demod layer.
    {
        sonde::M10Decoder dec;
        sonde::Telemetry t;
        SONDE_CHECK(!dec.decodeFrame(bad.data(), bad.size(), t));
        SONDE_CHECK(dec.lastFailedFrame().frame_len == 101);
    }
    SONDE_CHECK(sonde_get_failed_frame_capture() == 0); // the default: OFF
    auto audio = synthChipAudio(biphaseEncodeFrame(bad), 9616.0, 48000.0);

    sonde::MultiDemod demod;
    demod.setDecodersEnabled(false, true); // non-RS41 lanes only
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback(
        [&](const sonde::Telemetry& t) { got.push_back(t); });
    demod.pushAudio(audio.data(), audio.size(), 48000.0);

    // ZERO emissions of any kind: with the gate off a checksum-failing frame
    // must be completely inert — no capture telemetry AND nothing on the
    // normal telemetry path. (The gate-ON test below pushes the IDENTICAL
    // audio and DOES observe emissions, so this emptiness is a live
    // assertion about the gate, not about the signal never reaching the
    // decoder.)
    SONDE_CHECK(got.empty());
    return true;
}

SONDE_TEST(multi_demod_gate_on_emits_failed_frame_marked_undecoded) {
    const auto bad = buildFailingM10Frame();
    auto audio = synthChipAudio(biphaseEncodeFrame(bad), 9616.0, 48000.0);

    sonde::MultiDemod demod;
    demod.setDecodersEnabled(false, true);
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback(
        [&](const sonde::Telemetry& t) { got.push_back(t); });
    sonde_set_failed_frame_capture(1);
    demod.pushAudio(audio.data(), audio.size(), 48000.0);
    sonde_set_failed_frame_capture(0);

    // M10 and M20 lanes share the sync header, so ONE transmission may be
    // checksum-refused (and captured) by both lanes: a small bound, not an
    // exact pin — the M20 lane's chip-rate-drifted slice is content-shaped.
    SONDE_CHECK(!got.empty());
    SONDE_CHECK(got.size() <= 4);

    bool sawExactBytes = false;
    sonde::TargetStore store;
    for (const auto& t : got) {
        // Unmistakably "not decoded" — never the normal telemetry shape.
        SONDE_CHECK(!t.crc_ok);
        SONDE_CHECK(t.type == sonde::Type::Unknown);
        SONDE_CHECK(t.serial.empty());
        SONDE_CHECK(!t.serial_confirmed);
        SONDE_CHECK(!t.position_epoch_complete);
        SONDE_CHECK(t.frequency_hz == 0.0); // pipeline stamps it downstream
        // Raw received bytes present: 202 hex chars = the 101-byte M10 lane
        // slice, 140 = the 70-byte M20 lane slice.
        SONDE_CHECK(t.raw_frame_hex.size() == 202 ||
                    t.raw_frame_hex.size() == 140);
        double v = 0.0;
        SONDE_CHECK(findRawChannel(t, "failed_frame_len", v));
        SONDE_CHECK(v * 2.0 == double(t.raw_frame_hex.size()));
        SONDE_CHECK(findRawChannel(t, "failed_computed_check", v));
        SONDE_CHECK(findRawChannel(t, "failed_stored_check", v));
        SONDE_CHECK(findRawChannel(t, "failed_repair", v));
        if (t.raw_frame_hex == hexOf(bad)) {
            sawExactBytes = true;
            // The decoder's verdict rides along for offline replay.
            double cc = 0.0, sc = 0.0, rep = -1.0;
            SONDE_CHECK(findRawChannel(t, "failed_computed_check", cc));
            SONDE_CHECK(uint16_t(cc) ==
                        sonde::M10Decoder::checkM10(bad.data(), 99));
            SONDE_CHECK(findRawChannel(t, "failed_stored_check", sc));
            SONDE_CHECK(uint16_t(sc) == uint16_t((bad[99] << 8) | bad[100]));
            SONDE_CHECK(findRawChannel(t, "failed_repair", rep));
            SONDE_CHECK(int(rep) ==
                        int(sonde::M10Decoder::RepairOutcome::NoUniqueRepair));
        }
        // The normal telemetry path must stay closed: the target store
        // rejects the emission both as emitted (no frequency)...
        SONDE_CHECK(!store.update(t));
        // ...and after the pipeline stamps the listen frequency onto it —
        // Type::Unknown alone must keep it out of the store (the
        // load-bearing property named in multi_demod.cpp).
        sonde::Telemetry stamped = t;
        stamped.frequency_hz = 402500000.0;
        SONDE_CHECK(!store.update(stamped));
    }
    SONDE_CHECK(store.empty());
    // The M10 lane's slice reproduces the transmitted bytes EXACTLY, so the
    // capture record can replay the checksum failure offline.
    SONDE_CHECK(sawExactBytes);
    return true;
}

SONDE_TEST(multi_demod_failed_frame_emission_is_rate_limited) {
    // Token bucket in multi_demod.cpp: 10 emissions/s sustained
    // (kFailedFrameRatePerSec) with a burst of 20 (kFailedFrameBurst),
    // refilled on WALL-CLOCK time and shared process-wide. Mirrored here —
    // if the implementation's sizing changes, this test must be revisited
    // deliberately, not silently.
    constexpr double kRate = 10.0;
    constexpr double kBurst = 20.0;
    constexpr int kTransmissions = 80;

    const auto bad = buildFailingM10Frame();
    const auto oneTx = biphaseEncodeFrame(bad);
    std::vector<uint8_t> chips;
    chips.reserve(oneTx.size() * size_t(kTransmissions));
    for (int i = 0; i < kTransmissions; ++i)
        chips.insert(chips.end(), oneTx.begin(), oneTx.end());
    auto audio = synthChipAudio(chips, 9616.0, 48000.0);

    sonde::MultiDemod demod;
    demod.setDecodersEnabled(false, true);
    std::vector<sonde::Telemetry> got;
    demod.setTelemetryCallback(
        [&](const sonde::Telemetry& t) { got.push_back(t); });

    // 80 back-to-back failing transmissions (~13.7 s of air time) replayed
    // faster than real time — the sustained-failure storm the limiter
    // exists to bound. Every failing decode (at least one per transmission,
    // two when the sibling lane also slices it) requests a token.
    sonde_set_failed_frame_capture(1);
    const auto t0 = std::chrono::steady_clock::now();
    demod.pushAudio(audio.data(), audio.size(), 48000.0);
    const auto t1 = std::chrono::steady_clock::now();
    sonde_set_failed_frame_capture(0);
    const double elapsed = std::chrono::duration<double>(t1 - t0).count();

    std::printf("    rate limiter: %zu emissions from %d failing "
                "transmissions replayed in %.3f s\n",
                got.size(), kTransmissions, elapsed);
    // Still emitting (the limiter thins the stream, it does not silence it):
    // the bucket held at least kBurst minus the handful the gate-ON test
    // above spent moments ago.
    SONDE_CHECK(got.size() >= 10);
    // The >= kTransmissions token requests were NOT passed through 1:1.
    SONDE_CHECK(got.size() < size_t(kTransmissions));
    // And the count obeys the token-bucket bound: at most one full bucket
    // plus wall-clock refill across the push (+2 slack because the timing
    // window measured here starts before the first request).
    SONDE_CHECK(double(got.size()) <= kBurst + kRate * elapsed + 2.0);
    // Rate-limited survivors keep the not-decoded marking.
    for (const auto& t : got) {
        SONDE_CHECK(!t.crc_ok);
        SONDE_CHECK(t.type == sonde::Type::Unknown);
    }
    return true;
}

int main() { return sonde::test::runAll(); }
