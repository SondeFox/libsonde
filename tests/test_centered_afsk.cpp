// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "sonde.h"
#include <algorithm>
#include <array>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::abort(); } } while (0)

#ifdef SONDE_CENTERED_AFSK_REFERENCE_TEST
// A second build of the kernel can be linked under this distinct symbol for
// comparison. The ordinary tests do not use it.
extern "C" int sonde_centered_afsk_reference(
    sonde_centered_afsk_state*, const sonde_centered_afsk_config*, const float*,
    size_t, size_t, float*, size_t, float*, size_t);

static float from_bits(uint32_t bits) {
    float value;
    std::memcpy(&value, &bits, sizeof value);
    return value;
}

static void reference_checks() {
    const std::array<uint32_t, 24> bits{{
        0x7fc00001, 0xffc00123, 0x7fa00017, 0xff800019,
        0x7f800000, 0xff800000, 0, 0x80000000, 1, 0x80000001,
        0x007fffff, 0x807fffff, 0x00800000, 0x80800000,
        0x7f7fffff, 0xff7fffff, 0x60ad78ec, 0xe0ad78ec,
        0x3f800000, 0xbf800000, 0x3dcccccd, 0xbe99999a,
        0x7fc05678, 0xffc0abcd}};
    const std::array<sonde_centered_afsk_config, 12> configs{{
        {417, 1, 208, 1}, {20, 5, 10, 5}, {1, 1, 1, 1}, {2, 5, 3, 1},
        {1, 5, 417, 2}, {417, 5, 208, 5}, {19, 3, 7, 4},
        {INT_MAX, 1, INT_MAX, 1}, {254, 1, 127, 1}, {256, 1, 128, 1},
        {258, 1, 129, 1}, {417, 1, 1, 1}}};
    size_t calls = 0, rejections = 0;
    for (const auto& config : configs) {
        const size_t first = static_cast<size_t>(std::max(config.imet_first, config.c50_first));
        const size_t boundary = first <= 417 ? 5 * first : 2090;
        const std::array<size_t, 12> chunks{{0, 1, boundary - 1, boundary,
            boundary + 1, 2 * boundary + 3, 19, 0, 417, 208, 1, 16384}};
        for (int pattern = 0; pattern < 6; ++pattern) for (size_t phase = 0; phase < bits.size(); ++phase) {
            sonde_centered_afsk_state actual{};
            float* sums[] = {&actual.imet_re, &actual.imet_im, &actual.c50_re, &actual.c50_im,
                &actual.imet_second_re, &actual.imet_second_im, &actual.c50_second_re, &actual.c50_second_im};
            for (size_t k = 0; k < 8; ++k) *sums[k] = from_bits(bits[(phase + k) % bits.size()]);
            // phase 0 explicitly pairs zero counts with distinct nonzero/NaN sums.
            const auto count = [phase](int factor) {
                return phase % 3 == 0 ? 0 : phase % 3 == 1 ? factor - 1 : std::min(1, factor - 1);
            };
            actual.imet_count = count(config.imet_first); actual.c50_count = count(config.c50_first);
            actual.imet_second_count = count(config.imet_second); actual.c50_second_count = count(config.c50_second);
            auto expected = actual;
            size_t input_position = 0;
            for (size_t n : chunks) {
                std::vector<float> input(2 * n + 3);
                for (size_t j = 0; j < input.size(); ++j) {
                    const size_t index = input_position + j;
                    uint32_t sample = bits[(index + phase) % bits.size()];
                    if (pattern == 1) sample = index % 2 ? 0x80000000 : 0;
                    if (pattern == 2) sample = index % 2 ? 0x80000001 : 1;
                    if (pattern == 3) sample = index % 4 == 0 ? 0x60ad78ec : index % 4 == 2 ? 0xe0ad78ec : 0x3f800000;
                    if (pattern == 4) sample = index % 2 ? 0xff7fffff : 0x7f7fffff;
                    if (pattern == 5) sample = 0x3f000000 + uint32_t((index * 1664525 + phase) & 0x007fffff);
                    input[j] = from_bits(sample);
                }
                const auto original = input;
                const auto capacity = [n](int count, int second_count, int first, int second) {
                    return size_t(2 * ((uint64_t(n) + count + uint64_t(second_count) * first) /
                        (uint64_t(first) * second)));
                };
                const size_t ni = capacity(actual.imet_count, actual.imet_second_count, config.imet_first, config.imet_second);
                const size_t nc = capacity(actual.c50_count, actual.c50_second_count, config.c50_first, config.c50_second);
                std::vector<float> ai(ni + 4, 123.0f), ac(nc + 4, 456.0f), ei = ai, ec = ac;
                for (int rejected = 0; rejected < 3; ++rejected) {
                    if ((rejected == 0 && !ni) || (rejected == 1 && !nc) || (rejected == 2 && !n)) continue;
                    const size_t floats = rejected == 2 ? 2 * n - 1 : input.size();
                    const size_t icap = rejected == 0 ? ni - 1 : ni;
                    const size_t ccap = rejected == 1 ? nc - 1 : nc;
                    const auto before = actual;
                    CHECK(sonde_centered_afsk_process(&actual, &config, input.data(), floats, n,
                        ai.data() + 2, icap, ac.data() + 2, ccap) == -1);
                    CHECK(sonde_centered_afsk_reference(&expected, &config, input.data(), floats, n,
                        ei.data() + 2, icap, ec.data() + 2, ccap) == -1);
                    CHECK(std::memcmp(&actual, &before, sizeof actual) == 0);
                    CHECK(std::memcmp(&expected, &before, sizeof expected) == 0);
                    for (float value : ai) CHECK(value == 123.0f);
                    for (float value : ac) CHECK(value == 456.0f);
                    CHECK(std::memcmp(ai.data(), ei.data(), ai.size() * sizeof(float)) == 0);
                    CHECK(std::memcmp(ac.data(), ec.data(), ac.size() * sizeof(float)) == 0);
                    ++rejections;
                }
                CHECK(sonde_centered_afsk_process(&actual, &config, input.data(), input.size(), n,
                    ni ? ai.data() + 2 : nullptr, ni, nc ? ac.data() + 2 : nullptr, nc) == 0);
                CHECK(sonde_centered_afsk_reference(&expected, &config, input.data(), input.size(), n,
                    ni ? ei.data() + 2 : nullptr, ni, nc ? ec.data() + 2 : nullptr, nc) == 0);
                CHECK(std::memcmp(&actual, &expected, sizeof actual) == 0);
                if (std::memcmp(ai.data(), ei.data(), ai.size() * sizeof(float)) ||
                    std::memcmp(ac.data(), ec.data(), ac.size() * sizeof(float))) {
                    std::fprintf(stderr, "config %d/%d %d/%d pattern %d phase %zu n %zu input %zu\n",
                        config.imet_first, config.imet_second, config.c50_first, config.c50_second,
                        pattern, phase, n, input_position);
                    for (size_t k = 0; k < ac.size(); ++k) if (std::memcmp(&ac[k], &ec[k], sizeof(float))) {
                        uint32_t a, e; std::memcpy(&a, &ac[k], 4); std::memcpy(&e, &ec[k], 4);
                        std::fprintf(stderr, "C50 output %zu actual %08x expected %08x\n", k, a, e); break;
                    }
                }
                CHECK(std::memcmp(ai.data(), ei.data(), ai.size() * sizeof(float)) == 0);
                CHECK(std::memcmp(ac.data(), ec.data(), ac.size() * sizeof(float)) == 0);
                CHECK(std::memcmp(input.data(), original.data(), input.size() * sizeof(float)) == 0);
                input_position += 2 * n;
                ++calls;
            }
        }
    }
    std::printf("pinned451 native raw output/full-state/input/canary comparisons passed: %zu calls\n", calls);
    std::printf("pinned451 native rejected capacity/extent and unchanged-state/output comparisons passed: %zu calls\n", rejections);
}
#endif

int main() {
    sonde_centered_afsk_state state{};
    sonde_centered_afsk_config config{2, 5, 3, 1};
    std::array<float, 22> input{};
    input.fill(1.0f);
    std::array<float, 10> imet{}, c50{};
    imet.fill(123.0f); c50.fill(456.0f);
    const auto initial = state;
    auto call = [&](size_t floats, size_t count, size_t i_cap, size_t c_cap) {
        return sonde_centered_afsk_process(&state, &config, input.data(), floats, count,
            imet.data() + 1, i_cap, c50.data() + 1, c_cap);
    };
    CHECK(call(22, 11, 1, 8) == -1);
    CHECK(call(22, 11, 8, 5) == -1);
    CHECK(call(21, 11, 8, 8) == -1);
    CHECK(call(SIZE_MAX, size_t(INT_MAX) / 2 + 1, 8, 8) == -1);
    CHECK(std::memcmp(&state, &initial, sizeof state) == 0);
    for (float sample : imet) CHECK(sample == 123.0f);
    for (float sample : c50) CHECK(sample == 456.0f);
    CHECK(sonde_centered_afsk_process(nullptr, &config, nullptr, 0, 0, nullptr, 0, nullptr, 0) == -1);
    CHECK(sonde_centered_afsk_process(&state, nullptr, nullptr, 0, 0, nullptr, 0, nullptr, 0) == -1);
    CHECK(sonde_centered_afsk_process(&state, &config, nullptr, 2, 1, nullptr, 0, nullptr, 0) == -1);
    CHECK(sonde_centered_afsk_process(&state, &config, input.data(), 22, 11,
        nullptr, 2, c50.data(), 6) == -1);
    CHECK(sonde_centered_afsk_process(&state, &config, input.data(), 22, 11,
        imet.data(), 2, nullptr, 6) == -1);
    CHECK(std::memcmp(&state, &initial, sizeof state) == 0);
    config.imet_first = 0; CHECK(call(22, 11, 8, 8) == -1);
    config.imet_first = INT_MAX; CHECK(call(22, 11, 8, 8) == -1);
    config.imet_first = 2;
    for (int* count : {&state.imet_count, &state.c50_count, &state.imet_second_count, &state.c50_second_count}) {
        *count = -1; CHECK(call(22, 11, 8, 8) == -1); *count = INT_MAX;
        CHECK(call(22, 11, 8, 8) == -1); *count = 0;
    }
    CHECK(sonde_centered_afsk_process(&state, &config, nullptr, 0, 0, nullptr, 0, nullptr, 0) == 0);
    CHECK(std::memcmp(&state, &initial, sizeof state) == 0);
    CHECK(call(22, 11, 2, 6) == 0);
    CHECK(imet[0] == 123.0f && imet[1] == 1.0f && imet[2] == 1.0f && imet[3] == 123.0f);
    CHECK(c50[0] == 456.0f && c50[7] == 456.0f);
    for (int i = 1; i <= 6; ++i) CHECK(c50[i] == 1.0f);
    CHECK(state.imet_count == 1 && state.imet_second_count == 0 && state.imet_re == 1.0f);
    CHECK(state.c50_count == 2 && state.c50_second_count == 0 && state.c50_re == 2.0f);
    for (float sample : input) CHECK(sample == 1.0f);
    // A short block may have no output at all; null output pointers are valid.
    state = {}; config = {417, 1, 208, 1};
    CHECK(sonde_centered_afsk_process(&state, &config, input.data(), input.size(), 1, nullptr, 0, nullptr, 0) == 0);
    CHECK(state.imet_count == 1 && state.c50_count == 1);
    // Exercise the large-block path with a zero-count nonzero carried window.
    std::vector<float> large(2 * 5003 + 1, 1.0f), large_i(26, 123.0f), large_c(52, 456.0f);
    state = {}; state.imet_re = 417.0f; state.imet_im = -417.0f;
    state.c50_re = 208.0f; state.c50_im = -208.0f;
    CHECK(sonde_centered_afsk_process(&state, &config, large.data(), large.size(), 5003,
        large_i.data() + 1, 22, large_c.data() + 1, 48) == 0);
    CHECK(large_i[1] == 2.0f && large_i[2] == 0.0f && large_i[3] == 1.0f);
    CHECK(large_c[1] == 2.0f && large_c[2] == 0.0f && large_c[3] == 1.0f);
    CHECK(large_i[0] == 123.0f && large_i[23] == 123.0f);
    CHECK(large_c[0] == 456.0f && large_c[49] == 456.0f);
    CHECK(state.imet_count == 416 && state.c50_count == 11);
#ifdef SONDE_CENTERED_AFSK_REFERENCE_TEST
    reference_checks();
#endif
    std::puts("centered AFSK C ABI bounds, state, canaries and no-output checks passed");
}
