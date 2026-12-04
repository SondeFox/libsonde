// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Reed-Solomon codec over GF(2^8), field polynomial 0x11D
// (x^8 + x^4 + x^3 + x^2 + 1), primitive element alpha = 2. Configurable
// RS(255, 255-2t) with first-consecutive-root index fcr. Decoding uses the
// standard Berlekamp-Massey / Chien search / Forney algorithm chain, with
// optional erasure (known-position) decoding via the erasure-locator /
// Forney-syndrome construction: any pattern of e unknown errors plus f
// declared erasures with 2e + f <= 2t is corrected.
// Defaults match the Vaisala RS41 channel code: RS(255,231), t=12, fcr=0.

#ifndef SONDE_REED_SOLOMON_H
#define SONDE_REED_SOLOMON_H

#include <cstdint>
#include <vector>

namespace sonde {

// A Reed-Solomon codec over GF(2^8) with configurable block/parity length.
// Defaults match the RS41 channel code: RS(255,231), t=12.
class ReedSolomon {
public:
    // Build RS(255, 255-2t) with first-consecutive-root index fcr.
    // RS41 uses fcr=0 (roots alpha^0 .. alpha^(2t-1)).
    explicit ReedSolomon(int t = 12, int fcr = 0);

    int n() const { return 255; }   // codeword length
    int k() const { return 255 - 2 * t_; } // message length
    int t() const { return t_; }
    int parity() const { return 2 * t_; }

    // Encode: append 2t parity symbols to the k-byte message `msg` (length
    // must be <= k). Shortened messages are zero-padded on the left. Writes
    // 2t parity bytes to `parity_out`.
    void encode(const uint8_t* msg, int msg_len, uint8_t* parity_out) const;

    // Decode a full 255-symbol codeword in place. Returns the number of
    // corrected symbols (>=0) on success, or a negative value if the error
    // pattern is uncorrectable. `cw` is [parity(2t) ... message(k)] order when
    // indexed from 0; this class treats codeword positions abstractly so the
    // caller controls the layout.
    //
    // Negative return taxonomy (shared by both overloads):
    //   -1  error count exceeds the available redundancy
    //   -2  the locator polynomial does not split over GF(2^8)
    //   -3  Forney denominator vanished (inconsistent locator)
    //   -4  the corrected word failed re-syndrome verification (miscorrection
    //       backstop -- authoritative: never emitted as a success)
    //   -5  invalid erasure list (erasure overload only, see below)
    int decode(uint8_t cw[255]) const;

    // Decode with declared erasures: `erasure_pos[0..num_erasures-1]` are
    // codeword positions (0..254, same indexing as `cw`) whose symbol values
    // the caller does not trust. Corrects any combination of e unknown errors
    // and f = num_erasures declared erasures with 2e + f <= 2t; with
    // num_erasures == 0 this is exactly decode(cw) above (same code path).
    //
    // Returns >= 0 on success: the number of symbol positions whose value was
    // actually changed. Declared erasures that turn out to hold the correct
    // symbol are resolved (their computed correction is zero) but not counted.
    // Returns -5 without touching `cw` if the erasure list itself is invalid:
    // num_erasures < 0 or > 2t, a duplicate position, or a position outside
    // [0, 255). Other failures use the -1..-4 taxonomy above; as with the
    // errors-only overload, `cw` may be left partially modified on -3/-4.
    //
    // CAVEAT (inherent to the code, not this implementation): declaring the
    // full f = 2t erasures consumes ALL redundancy -- decoding then always
    // "succeeds" onto some codeword, and one additional error at a
    // non-erased position miscorrects undetectably. Callers relying on
    // detection margin should keep f < 2t or verify with an outer check
    // (the RS41 packet CRCs serve that role).
    int decode(uint8_t cw[255], const int* erasure_pos, int num_erasures) const;

    // Galois-field helpers (exposed for testing / syndrome math).
    uint8_t gfMul(uint8_t a, uint8_t b) const;
    uint8_t gfInv(uint8_t a) const;
    uint8_t gfPow(uint8_t a, int e) const;

private:
    void buildTables();
    void buildGenerator();

    int t_;
    int fcr_;
    uint8_t exp_[256]; // exp[i] = alpha^i
    uint8_t log_[256]; // log[v] = i such that alpha^i = v (log[0] undefined)
    std::vector<uint8_t> generator_; // length 2t+1
};

} // namespace sonde

#endif // SONDE_REED_SOLOMON_H
