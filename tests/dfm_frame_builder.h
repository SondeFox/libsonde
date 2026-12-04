// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// DFM test-frame builder shared by the decoder unit tests
// (test_other_sondes.cpp) and the retune tests (test_scan_chains.cpp).
// Builds a full 280-bit DFM frame exactly as transmitted after Manchester
// decode: 0x45CF header + Hamming(8,4)-encoded, column-interleaved CONF /
// DAT1 / DAT2 blocks. The encoder is pinned against the decoder's protocol
// facts by test_other_sondes.cpp (Hamming round-trip + real-capture suites),
// so tests built on it are not mere round-trips of a private convention.

#ifndef SONDE_TESTS_DFM_FRAME_BUILDER_H
#define SONDE_TESTS_DFM_FRAME_BUILDER_H

#include <cstdint>

namespace sonde::test {

// Hamming(8,4)-encode nibbles and bit-interleave them into a DFM block:
// bit b of codeword c lands at blockStart + b*W + c.
inline void putDfmBlock(uint8_t* frameBits, int start, const uint8_t* nibbles,
                        int W) {
    for (int c = 0; c < W; ++c) {
        const uint8_t n = nibbles[c] & 0xF;
        const uint8_t d0 = uint8_t((n >> 3) & 1), d1 = uint8_t((n >> 2) & 1);
        const uint8_t d2 = uint8_t((n >> 1) & 1), d3 = uint8_t(n & 1);
        const uint8_t code[8] = {
            d0, d1, d2, d3,
            uint8_t(d1 ^ d2 ^ d3), uint8_t(d0 ^ d2 ^ d3),
            uint8_t(d0 ^ d1 ^ d3), uint8_t(d0 ^ d1 ^ d2)};
        for (int b = 0; b < 8; ++b) frameBits[start + b * W + c] = code[b];
    }
}

// Build a full 280-bit DFM frame (0x45CF header + CONF + DAT1 + DAT2).
inline void buildDfmFrame(uint8_t bits[280], const uint8_t conf[7],
                          const uint8_t dat1[13], const uint8_t dat2[13]) {
    const char* hdr = "0100010111001111"; // 0x45CF
    for (int i = 0; i < 16; ++i) bits[i] = uint8_t(hdr[i] - '0');
    putDfmBlock(bits, 16, conf, 7);
    putDfmBlock(bits, 72, dat1, 13);
    putDfmBlock(bits, 176, dat2, 13);
}

// Fill a DAT block: 48 data bits = (hi32 << 16) | lo16, then channel nibble.
inline void fillDat(uint8_t nib[13], uint32_t hi32, uint16_t lo16,
                    uint8_t channel) {
    const uint64_t w = (uint64_t(hi32) << 16) | lo16;
    for (int i = 0; i < 12; ++i) nib[i] = uint8_t((w >> (44 - 4 * i)) & 0xF);
    nib[12] = channel;
}

// CONF block carrying one 16-bit serial half on channel `ch` (marker 0xC):
// payload = 0xC | half16 | halfIndex, one nibble each position.
inline void fillConfSerialHalf(uint8_t nib[7], uint8_t ch, uint16_t half16,
                               uint8_t hl) {
    nib[0] = ch;
    nib[1] = 0xC;
    nib[2] = uint8_t((half16 >> 12) & 0xF);
    nib[3] = uint8_t((half16 >> 8) & 0xF);
    nib[4] = uint8_t((half16 >> 4) & 0xF);
    nib[5] = uint8_t(half16 & 0xF);
    nib[6] = hl;
}

} // namespace sonde::test

#endif // SONDE_TESTS_DFM_FRAME_BUILDER_H
