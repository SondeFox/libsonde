// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party test support.
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Gaussian noise for the tests that is the same numbers on every platform.
// The engine std::mt19937 is specified to the last bit, std::normal_distribution
// is not (libc++ and libstdc++ hand out different values for one seed, and
// libstdc++ changed its own between versions), so the noise is built on the
// raw engine output: the sum of twelve 16-bit uniforms (six 32-bit outputs),
// centred. That is an Irwin-Hall variate with mean 0 and standard deviation 1
// (65536 counts, exact to 1e-10), bounded at six sigma, and every step up to
// the one multiplication by sigma is exact in single precision.

#ifndef SONDE_TESTS_PORTABLE_GAUSS_H
#define SONDE_TESTS_PORTABLE_GAUSS_H

#include <cstdint>
#include <random>

namespace sonde::test {

class PortableGauss {
public:
    PortableGauss(uint32_t seed, float sigma) : rng_(seed), sigma_(sigma) {}
    float operator()() {
        uint32_t sum = 0;
        for (int i = 0; i < 6; ++i) {
            const uint32_t v = static_cast<uint32_t>(rng_());
            sum += (v & 0xFFFFu) + (v >> 16);
        }
        return sigma_ * ((static_cast<float>(sum) - 393210.0f) / 65536.0f);
    }

private:
    std::mt19937 rng_;
    float sigma_;
};

} // namespace sonde::test

#endif // SONDE_TESTS_PORTABLE_GAUSS_H
