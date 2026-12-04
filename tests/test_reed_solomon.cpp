// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Reed-Solomon RS(255,231) codec tests. Verifies GF tables, encoder, and
// decoder (no-error, within-t, and beyond-t cases) before the RS41 framer
// relies on it. The erasure suite below exercises the errors-and-erasures
// overload across the full 2e + f <= 2t frontier, its failure guards, and
// property-based random round-trips (many random codewords and patterns serve
// as the oracle instead of a second implementation).

#include "test_harness.h"

#include "reed_solomon.h"

#include <cstring>

using namespace sonde::test;
using sonde::ReedSolomon;

static bool roundtrip(const uint8_t* msg, int msg_len, int t,
                      const std::vector<int>& errors_to_inject) {
    ReedSolomon rs(t, /*fcr=*/0);
    const int k = rs.k();
    const int r = rs.parity();
    if (msg_len > k) return false;

    // Codeword layout (decoder convention, low-degree-first):
    //   cw[0..r-1]   = parity (coeffs of x^0..x^(r-1))
    //   cw[r..r+pad-1] = zero padding (shortened codeword, low-order zeros)
    //   cw[r+pad..254] = message
    // The encoder treats the full message as occupying the high-order coeffs;
    // for a shortened message we left-justify it against x^254.
    uint8_t cw[255];
    std::memset(cw, 0, sizeof(cw));
    int pad = k - msg_len;
    for (int i = 0; i < msg_len; ++i) cw[r + pad + i] = msg[i];

    // Compute parity for (msg placed high) and write into cw[0..r-1].
    // encode() expects msg as the high-order coeffs of m(x); we pass it the
    // full-size buffer slice that already contains the message high-aligned.
    uint8_t fullpoly[255] = {};
    for (int i = 0; i < msg_len; ++i) fullpoly[r + pad + i] = msg[i];
    (void)fullpoly; // the layout, for the reader; the encode below takes kblock
    uint8_t parity[32];
    // Re-encode by feeding the message block (the high k positions) — encode()
    // computes parity = (m(x)*x^r) mod g; since m is already at positions
    // [pad..pad+msg_len-1] within the high block, we just pass msg + pad info.
    // Simpler: encode the (k-length, zero-padded-left) message directly.
    uint8_t kblock[255] = {};
    for (int i = 0; i < msg_len; ++i) kblock[pad + i] = msg[i]; // kblock = m(x), low-degree-first
    rs.encode(kblock, k, parity); // m(x) over full k symbols
    for (int i = 0; i < r; ++i) cw[i] = parity[i];

    // Inject errors.
    for (int pos : errors_to_inject) {
        if (pos < 0 || pos >= 255) return false;
        cw[pos] ^= 0xAB; // arbitrary corruption
    }

    int fixed = rs.decode(cw);
    if (fixed < 0) return false;

    // Re-extract and compare message.
    for (int i = 0; i < msg_len; ++i) {
        if (cw[r + pad + i] != msg[i]) return false;
    }
    return static_cast<int>(errors_to_inject.size()) <= t; // expect success within t
}

SONDE_TEST(rs_gf_tables_are_consistent) {
    ReedSolomon rs(12, 0);
    // a^255 == a^0 == 1
    SONDE_CHECK(rs.gfPow(2, 255) == 1);
    // a * a^-1 == 1 for nonzero a
    for (int a = 1; a < 256; ++a) {
        uint8_t x = static_cast<uint8_t>(a);
        SONDE_CHECK(rs.gfMul(x, rs.gfInv(x)) == 1);
    }
    return true;
}

SONDE_TEST(rs_no_error_returns_zero) {
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(i * 7 + 3);
    bool ok = roundtrip(msg, 231, 12, {});
    // No errors: decode should report 0 corrections and match.
    SONDE_CHECK(ok);
    return true;
}

SONDE_TEST(rs_corrects_up_to_t_errors) {
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>((i * 131) & 0xFF);
    // 12 errors at distinct positions (within t=12).
    std::vector<int> errs;
    for (int i = 0; i < 12; ++i) errs.push_back(5 + i * 13);
    SONDE_CHECK(roundtrip(msg, 231, 12, errs));
    return true;
}

SONDE_TEST(rs_detects_beyond_t_errors) {
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>((i * 53) & 0xFF);
    // 13 errors (> t=12) should not be corrected (roundtrip returns false).
    std::vector<int> errs;
    for (int i = 0; i < 13; ++i) errs.push_back(10 + i * 9);
    SONDE_CHECK(!roundtrip(msg, 231, 12, errs));
    return true;
}

SONDE_TEST(rs_encodes_and_decodes_short_message) {
    // Shortened message (e.g. RS41 uses effectively-full messages, but the
    // codec must handle short ones via zero padding).
    uint8_t msg[100];
    for (int i = 0; i < 100; ++i) msg[i] = static_cast<uint8_t>(0x40 + (i % 50));
    SONDE_CHECK(roundtrip(msg, 100, 12, {3, 200, 150, 60}));
    return true;
}

// ---------------------------------------------------------------------------
// Errors-and-erasures suite
// ---------------------------------------------------------------------------

// Build a full 255-symbol codeword: parity at cw[0..r-1], shortened message
// right-aligned at cw[r+pad..254], zeros between (decoder layout convention).
static void buildCodeword(const sonde::ReedSolomon& rs, const uint8_t* msg,
                          int msg_len, uint8_t cw[255]) {
    const int k = rs.k();
    const int r = rs.parity();
    const int pad = k - msg_len;
    uint8_t kblock[255] = {};
    for (int i = 0; i < msg_len; ++i) kblock[pad + i] = msg[i];
    std::memset(cw, 0, 255);
    for (int i = 0; i < msg_len; ++i) cw[r + pad + i] = msg[i];
    uint8_t parity[64] = {};
    rs.encode(kblock, k, parity);
    for (int i = 0; i < r; ++i) cw[i] = parity[i];
}

// Small deterministic xorshift32 PRNG so the property tests are repeatable.
struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed ? seed : 0xBADC0FFEu) {}
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    int below(int n) { return static_cast<int>(next() % static_cast<uint32_t>(n)); }
};

// Draw `count` positions in [0,255) not yet marked in `used`.
static void pickDistinct(Rng& rng, int count, bool used[255], int* out) {
    for (int i = 0; i < count; ++i) {
        int p;
        do {
            p = rng.below(255);
        } while (used[p]);
        used[p] = true;
        out[i] = p;
    }
}

SONDE_TEST(rs_erasures_only_up_to_2t) {
    // Erasures alone: the code corrects up to 2t = 24 of them -- double the
    // unknown-error capacity. Sweep several counts including the 2t boundary.
    sonde::ReedSolomon rs(12, 0);
    for (int f : {1, 5, 12, 23, 24}) {
        Rng rng(0x5EED0000u + static_cast<uint32_t>(f));
        uint8_t msg[231];
        for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
        uint8_t cw[255];
        buildCodeword(rs, msg, 231, cw);

        bool used[255] = {};
        int era[24];
        pickDistinct(rng, f, used, era);
        for (int l = 0; l < f; ++l) {
            cw[era[l]] ^= static_cast<uint8_t>(1 + rng.below(255)); // nonzero
        }

        const int ret = rs.decode(cw, era, f);
        SONDE_CHECK(ret == f); // every declared position was really corrupted
        for (int i = 0; i < 231; ++i) SONDE_CHECK(cw[24 + i] == msg[i]);
    }
    return true;
}

SONDE_TEST(rs_mixed_frontier_boundary_sweep) {
    // For every erasure count f = 0..2t, correct the LARGEST admissible
    // number of unknown errors e = floor((2t - f) / 2): the exact frontier
    // 2e + f = 2t (f even) or 2t - 1 (f odd). f = 0 exercises the delegation
    // to the classic errors-only path.
    sonde::ReedSolomon rs(12, 0);
    for (int f = 0; f <= 24; ++f) {
        const int e = (24 - f) / 2;
        Rng rng(0xF00D0000u + static_cast<uint32_t>(f));
        uint8_t msg[231];
        for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
        uint8_t cw[255];
        buildCodeword(rs, msg, 231, cw);

        bool used[255] = {};
        int errs[12], era[24];
        pickDistinct(rng, e, used, errs);
        pickDistinct(rng, f, used, era);
        for (int i = 0; i < e; ++i) {
            cw[errs[i]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }
        for (int l = 0; l < f; ++l) {
            cw[era[l]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }

        const int ret = rs.decode(cw, era, f);
        SONDE_CHECK(ret == e + f);
        for (int i = 0; i < 231; ++i) SONDE_CHECK(cw[24 + i] == msg[i]);
    }
    return true;
}

SONDE_TEST(rs_one_past_frontier_fails) {
    // Minimally past the frontier at every erasure count: 2e + f = 2t+1
    // (f odd) or 2t+2 (f even), f = 0..2t-1. What bounded-distance decoding
    // can promise here -- and what this test pins down, deterministically for
    // these seeds -- is:
    //   * the guards fire and the decoder fails CLEANLY (-1..-4) wherever the
    //     residual distance leaves detection margin (every f but 22 here);
    //   * where the margin is nearly gone it may land in ANOTHER codeword's
    //     decoding sphere (f = 22: the 22 erasures leave residual distance
    //     25 - 22 = 3, so a 2-error pattern miscorrects with high
    //     probability -- for ANY RS decoder; this is sphere geometry, not an
    //     implementation defect). Even then the -4 backstop guarantees the
    //     output is a valid codeword, never inconsistent garbage, and the
    //     original message is never falsely "recovered". Outer packet CRCs
    //     are the guard for that regime.
    // f = 2t (zero margin, ALWAYS miscorrects) has its own test below.
    sonde::ReedSolomon rs(12, 0);
    for (int f = 0; f <= 23; ++f) {
        const int e = (24 - f) / 2 + 1;
        Rng rng(0xBAD00000u + static_cast<uint32_t>(f));
        uint8_t msg[231];
        for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
        uint8_t cw[255];
        buildCodeword(rs, msg, 231, cw);

        bool used[255] = {};
        int errs[14], era[24];
        pickDistinct(rng, e, used, errs);
        pickDistinct(rng, f, used, era);
        for (int i = 0; i < e; ++i) {
            cw[errs[i]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }
        for (int l = 0; l < f; ++l) {
            cw[era[l]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }

        const int ret = rs.decode(cw, era, f);
        if (f != 22) {
            SONDE_CHECK(ret < 0 && ret >= -4); // clean failure, guarded codes
        } else {
            // Known bounded-distance miscorrection for this seed: success
            // claimed, but onto a DIFFERENT valid codeword.
            SONDE_CHECK(ret >= 0);
            bool differs = false;
            for (int i = 0; i < 231; ++i) differs |= (cw[24 + i] != msg[i]);
            SONDE_CHECK(differs);
            uint8_t chk[255];
            std::memcpy(chk, cw, 255);
            SONDE_CHECK(rs.decode(chk) == 0); // output is a codeword (-4 held)
        }
    }
    return true;
}

SONDE_TEST(rs_misdeclared_erasures_are_harmless_within_budget) {
    sonde::ReedSolomon rs(12, 0);
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(i * 37 + 11);
    uint8_t clean[255];
    buildCodeword(rs, msg, 231, clean);

    // (a) Clean codeword with 6 erasures declared: their resolved magnitudes
    // are zero -- nothing changes, 0 corrections reported.
    {
        uint8_t cw[255];
        std::memcpy(cw, clean, 255);
        const int era[6] = {2, 30, 77, 130, 200, 254};
        SONDE_CHECK(rs.decode(cw, era, 6) == 0);
        SONDE_CHECK(std::memcmp(cw, clean, 255) == 0);
    }

    // (b) 3 real errors elsewhere plus the same 6 innocent erasures
    // (2*3 + 6 = 12 <= 24): recovers, reporting only the 3 real changes.
    {
        uint8_t cw[255];
        std::memcpy(cw, clean, 255);
        cw[10] ^= 0x5A;
        cw[100] ^= 0x01;
        cw[220] ^= 0xFF;
        const int era[6] = {2, 30, 77, 130, 200, 254};
        SONDE_CHECK(rs.decode(cw, era, 6) == 3);
        SONDE_CHECK(std::memcmp(cw, clean, 255) == 0);
    }

    // (c) Misdeclared erasures still consume redundancy: 12 innocent erasures
    // leave 2t - f = 12 Forney syndromes, enough for at most 6 unknown
    // errors; 7 real errors elsewhere are beyond that reduced budget and are
    // rejected cleanly. (The residual distance 25 - 12 = 13 keeps detection
    // margin comfortable here; as f approaches 2t that margin shrinks -- see
    // the beyond-frontier and full-2t tests.)
    {
        uint8_t cw[255];
        std::memcpy(cw, clean, 255);
        bool used[255] = {};
        Rng rng(0xC0FFEEu);
        int errs[7], era[12];
        pickDistinct(rng, 7, used, errs);
        pickDistinct(rng, 12, used, era);
        for (int i = 0; i < 7; ++i) {
            cw[errs[i]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }
        const int ret = rs.decode(cw, era, 12);
        SONDE_CHECK(ret < 0 && ret >= -4);
    }
    return true;
}

SONDE_TEST(rs_invalid_erasure_lists_rejected) {
    sonde::ReedSolomon rs(12, 0);
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(i ^ 0xA5);
    uint8_t clean[255];
    buildCodeword(rs, msg, 231, clean);
    uint8_t cw[255];

    // Corrupt one symbol so a would-be decode has real work; every malformed
    // list below must return -5 and leave cw untouched.
    std::memcpy(cw, clean, 255);
    cw[50] ^= 0x33;
    uint8_t before[255];
    std::memcpy(before, cw, 255);

    int era25[25];
    for (int i = 0; i < 25; ++i) era25[i] = i;
    SONDE_CHECK(rs.decode(cw, era25, 25) == -5); // more erasures than 2t
    SONDE_CHECK(std::memcmp(cw, before, 255) == 0);

    const int dup[3] = {7, 12, 7};
    SONDE_CHECK(rs.decode(cw, dup, 3) == -5); // duplicate position
    SONDE_CHECK(std::memcmp(cw, before, 255) == 0);

    const int oob_hi[2] = {3, 255};
    SONDE_CHECK(rs.decode(cw, oob_hi, 2) == -5); // out of range (high)
    const int oob_lo[2] = {-1, 9};
    SONDE_CHECK(rs.decode(cw, oob_lo, 2) == -5); // out of range (low)
    SONDE_CHECK(rs.decode(cw, nullptr, 1) == -5); // null list, nonzero count
    SONDE_CHECK(rs.decode(cw, era25, -1) == -5);  // negative count
    SONDE_CHECK(std::memcmp(cw, before, 255) == 0);

    // Zero erasures must be EXACTLY the classic path: same result as the
    // one-argument decode on an identically corrupted word.
    uint8_t cw2[255];
    std::memcpy(cw2, before, 255);
    const int r1 = rs.decode(cw, nullptr, 0);
    const int r2 = rs.decode(cw2);
    SONDE_CHECK(r1 == 1 && r2 == 1);
    SONDE_CHECK(std::memcmp(cw, clean, 255) == 0);
    SONDE_CHECK(std::memcmp(cw2, clean, 255) == 0);
    return true;
}

SONDE_TEST(rs_full_2t_erasures_have_no_detection_margin) {
    // Honest documentation of an INHERENT limit, not an implementation bug:
    // declaring f = 2t erasures consumes the code's entire redundancy (the
    // punctured code has minimum distance 1). Decoding then always lands on
    // some codeword, and ONE additional error at a non-erased position
    // miscorrects with no way for any RS decoder to notice. The RS41 packet
    // CRCs are the outer guard for this case; callers wanting RS-level
    // detection margin must declare fewer than 2t erasures.
    sonde::ReedSolomon rs(12, 0);
    Rng rng(0xD00Du);
    uint8_t msg[231];
    for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
    uint8_t cw[255];
    buildCodeword(rs, msg, 231, cw);

    bool used[255] = {};
    int era[24];
    pickDistinct(rng, 24, used, era);
    for (int l = 0; l < 24; ++l) {
        cw[era[l]] ^= static_cast<uint8_t>(1 + rng.below(255));
    }
    int extra[1];
    pickDistinct(rng, 1, used, extra); // one error OUTSIDE the erasure set
    cw[extra[0]] ^= 0x40;

    const int ret = rs.decode(cw, era, 24);
    SONDE_CHECK(ret >= 0); // "succeeds" -- silently, as the math dictates
    // ...but onto the WRONG codeword: the message no longer matches.
    bool differs = false;
    for (int i = 0; i < 231; ++i) differs |= (cw[24 + i] != msg[i]);
    SONDE_CHECK(differs);
    // The output is nonetheless a valid codeword (re-syndrome verified), so
    // only an outer integrity check (packet CRC) can catch this.
    SONDE_CHECK(rs.decode(cw) == 0);
    return true;
}

SONDE_TEST(rs_property_random_mixed_within_frontier) {
    // Property-based oracle: many random codewords, random admissible
    // (e, f) mixes, random positions and magnitudes -- including erasures
    // whose delta is zero (declared-unsure but actually correct). Every one
    // must round-trip, reporting exactly the number of truly changed symbols.
    sonde::ReedSolomon rs(12, 0);
    Rng rng(0x1234ABCDu);
    for (int trial = 0; trial < 1500; ++trial) {
        uint8_t msg[231];
        for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
        uint8_t cw[255];
        buildCodeword(rs, msg, 231, cw);

        const int f = rng.below(25);            // 0..24
        const int e = rng.below((24 - f) / 2 + 1); // 2e + f <= 24
        bool used[255] = {};
        int errs[12], era[24];
        pickDistinct(rng, e, used, errs);
        pickDistinct(rng, f, used, era);

        int truly_changed = 0;
        for (int i = 0; i < e; ++i) {
            cw[errs[i]] ^= static_cast<uint8_t>(1 + rng.below(255));
            ++truly_changed;
        }
        for (int l = 0; l < f; ++l) {
            const uint8_t delta = static_cast<uint8_t>(rng.below(256));
            cw[era[l]] ^= delta;
            truly_changed += (delta != 0);
        }

        const int ret = rs.decode(cw, era, f);
        SONDE_CHECK(ret == truly_changed);
        for (int i = 0; i < 231; ++i) SONDE_CHECK(cw[24 + i] == msg[i]);
    }
    return true;
}

SONDE_TEST(rs_property_random_beyond_frontier_fails_cleanly) {
    // Beyond the frontier (2e + f = 2t+1 or 2t+2) the decoder must never
    // emit inconsistent output: every trial either fails cleanly (-1..-4) or
    // -- rarely, by sphere geometry -- lands on a DIFFERENT valid codeword,
    // which the -4 backstop guarantees revalidates. f is capped at 16 so the
    // residual distance keeps the miscorrection rate at the percent level
    // (the near-zero-margin regimes f = 22 and f = 2t are pinned down by the
    // deterministic tests above). With this fixed seed the sweep is exact:
    // 399 clean failures and one bounded-distance collision (at f = 16).
    sonde::ReedSolomon rs(12, 0);
    Rng rng(0xFEEDFACEu);
    int clean_fail = 0, miscorrect = 0;
    for (int trial = 0; trial < 400; ++trial) {
        uint8_t msg[231];
        for (int i = 0; i < 231; ++i) msg[i] = static_cast<uint8_t>(rng.next());
        uint8_t cw[255];
        buildCodeword(rs, msg, 231, cw);

        const int f = rng.below(17);      // 0..16
        const int e = (24 - f) / 2 + 1;   // minimally past the frontier
        bool used[255] = {};
        int errs[14], era[24];
        pickDistinct(rng, e, used, errs);
        pickDistinct(rng, f, used, era);
        for (int i = 0; i < e; ++i) {
            cw[errs[i]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }
        for (int l = 0; l < f; ++l) {
            cw[era[l]] ^= static_cast<uint8_t>(1 + rng.below(255));
        }

        const int ret = rs.decode(cw, era, f);
        if (ret < 0) {
            SONDE_CHECK(ret >= -4); // no -5: the list was valid
            ++clean_fail;
        } else {
            // Claimed success beyond the frontier: must be a real codeword
            // and must not fabricate the original message.
            uint8_t chk[255];
            std::memcpy(chk, cw, 255);
            SONDE_CHECK(rs.decode(chk) == 0);
            bool differs = false;
            for (int i = 0; i < 231; ++i) differs |= (cw[24 + i] != msg[i]);
            SONDE_CHECK(differs);
            ++miscorrect;
        }
    }
    SONDE_CHECK(clean_fail == 399);
    SONDE_CHECK(miscorrect == 1);
    return true;
}

int main() {
    return runAll();
}
