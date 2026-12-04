// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "sonde.h"

#include <algorithm>
#include <climits>
#include <cstdint>
#if defined(__APPLE__) && defined(__aarch64__)
#include <arm_neon.h>
#endif

// Preserve the Kotlin Float32 evaluation, including division and NaN operand
// order. This TU also receives explicit strict arithmetic flags in CMake.
#if defined(__clang__)
#pragma clang fp reassociate(off)
#pragma clang fp contract(off)
#endif

namespace {

// Each accumulator follows one complete window in original input order. The
// independent windows expose parallel adds without reassociating any sum.
void process_windows(const float* iq, size_t n, int first, int second,
    float& state_re, float& state_im, int& state_count, float& state_second_re, float& state_second_im,
    int& state_second_count, float* output) {
    float re = state_re, im = state_im;
    float second_re = state_second_re, second_im = state_second_im;
    int count = state_count, second_count = state_second_count;
    size_t position = 0, out = 0;
    const auto emit = [&](float window_re, float window_im) {
#if defined(__clang__)
        // Constrain these operations: otherwise Clang can commute the later
        // unrolled stage-two additions and select a different NaN payload.
#pragma clang fp exceptions(strict)
#endif
        second_re += window_re / first;
        second_im += window_im / first;
        if (++second_count == second) {
            output[out++] = second_re / second;
            output[out++] = second_im / second;
            second_re = 0.0f; second_im = 0.0f; second_count = 0;
        }
    };

    // Always consume the carried window, including count == 0: valid C callers
    // may have nonzero, signed-zero or nonfinite sums at that count.
    const size_t prefix = std::min(n, size_t(first - count));
    while (position < prefix) {
        re += iq[2 * position]; im += iq[2 * position + 1];
        ++position;
    }
    count += static_cast<int>(prefix);
    if (count == first) {
        emit(re, im);
        re = 0.0f; im = 0.0f; count = 0;
    }

    const size_t window = static_cast<size_t>(first);
    while (n - position >= uint64_t(first) * 4) {
        const float* p0 = iq + 2 * position;
        const float* p1 = p0 + 2 * window;
        const float* p2 = p1 + 2 * window;
        const float* p3 = p2 + 2 * window;
#if defined(__APPLE__) && defined(__aarch64__)
        // Each two-lane vector contains only I/Q from ONE window. There is no
        // horizontal reduction, lane shuffle or addition across windows.
        float32x2_t a0 = vdup_n_f32(0.0f), a1 = vdup_n_f32(0.0f);
        float32x2_t a2 = vdup_n_f32(0.0f), a3 = vdup_n_f32(0.0f);
        for (size_t j = 0; j < window; ++j) {
            a0 = vadd_f32(a0, vld1_f32(p0 + 2 * j));
            a1 = vadd_f32(a1, vld1_f32(p1 + 2 * j));
            a2 = vadd_f32(a2, vld1_f32(p2 + 2 * j));
            a3 = vadd_f32(a3, vld1_f32(p3 + 2 * j));
        }
        emit(vget_lane_f32(a0, 0), vget_lane_f32(a0, 1));
        emit(vget_lane_f32(a1, 0), vget_lane_f32(a1, 1));
        emit(vget_lane_f32(a2, 0), vget_lane_f32(a2, 1));
        emit(vget_lane_f32(a3, 0), vget_lane_f32(a3, 1));
#else
        float r0 = 0.0f, i0 = 0.0f, r1 = 0.0f, i1 = 0.0f;
        float r2 = 0.0f, i2 = 0.0f, r3 = 0.0f, i3 = 0.0f;
        for (size_t j = 0; j < window; ++j) {
            r0 += p0[2 * j]; i0 += p0[2 * j + 1];
            r1 += p1[2 * j]; i1 += p1[2 * j + 1];
            r2 += p2[2 * j]; i2 += p2[2 * j + 1];
            r3 += p3[2 * j]; i3 += p3[2 * j + 1];
        }
        emit(r0, i0); emit(r1, i1); emit(r2, i2); emit(r3, i3);
#endif
        position += 4 * window;
    }

    while (position < n) {
        re += iq[2 * position]; im += iq[2 * position + 1];
        ++position;
        if (++count == first) {
            emit(re, im);
            re = 0.0f; im = 0.0f; count = 0;
        }
    }
    state_re = re; state_im = im; state_count = count;
    state_second_re = second_re; state_second_im = second_im; state_second_count = second_count;
}

} // namespace

extern "C" int sonde_centered_afsk_process(
    sonde_centered_afsk_state* state, const sonde_centered_afsk_config* config,
    const float* iq, size_t input_float_count, size_t n_complex,
    float* imet, size_t imet_float_capacity,
    float* c50, size_t c50_float_capacity) {
    if (!state || !config || n_complex > static_cast<size_t>(INT_MAX / 2) ||
        n_complex > input_float_count / 2 || (n_complex && !iq)) return -1;
    const int i_first = config->imet_first, i_second = config->imet_second;
    const int c_first = config->c50_first, c_second = config->c50_second;
    if (i_first < 1 || i_second < 1 || c_first < 1 || c_second < 1 ||
        int64_t(i_first) * i_second > INT_MAX || int64_t(c_first) * c_second > INT_MAX ||
        state->imet_count < 0 || state->imet_count >= i_first ||
        state->c50_count < 0 || state->c50_count >= c_first ||
        state->imet_second_count < 0 || state->imet_second_count >= i_second ||
        state->c50_second_count < 0 || state->c50_second_count >= c_second) return -1;
    const size_t i_size = 2 * ((uint64_t(n_complex) + state->imet_count +
        uint64_t(state->imet_second_count) * i_first) / (int64_t(i_first) * i_second));
    const size_t c_size = 2 * ((uint64_t(n_complex) + state->c50_count +
        uint64_t(state->c50_second_count) * c_first) / (int64_t(c_first) * c_second));
    if (i_size > imet_float_capacity || c_size > c50_float_capacity ||
        (i_size && !imet) || (c_size && !c50)) return -1;
    if (!n_complex) return 0;

    // Small or asymmetric factors do not amortize separate passes and ordered
    // emission; retain the original shared-input loop for both channels.
    // Five windows leave four full windows after either carried prefix.
    if (std::min(i_first, c_first) >= 128 &&
        uint64_t(n_complex) >= uint64_t(std::max(i_first, c_first)) * 5) {
        process_windows(iq, n_complex, i_first, i_second,
            state->imet_re, state->imet_im, state->imet_count,
            state->imet_second_re, state->imet_second_im, state->imet_second_count, imet);
        process_windows(iq, n_complex, c_first, c_second,
            state->c50_re, state->c50_im, state->c50_count,
            state->c50_second_re, state->c50_second_im, state->c50_second_count, c50);
        return 0;
    }

    float ir = state->imet_re, ii = state->imet_im;
    float cr = state->c50_re, ci = state->c50_im;
    float isr = state->imet_second_re, isi = state->imet_second_im;
    float csr = state->c50_second_re, csi = state->c50_second_im;
    int ic = state->imet_count, cc = state->c50_count;
    int isc = state->imet_second_count, csc = state->c50_second_count;
    size_t position = 0, i_out = 0, c_out = 0;
    while (position < n_complex) {
        const int take = std::min({static_cast<int>(n_complex - position), i_first - ic, c_first - cc});
        const size_t end = position + take;
        while (position < end) {
            const float re = iq[2 * position], im = iq[2 * position + 1];
            ir += re; ii += im;
            cr += re; ci += im;
            ++position;
        }
        ic += take; cc += take;
        if (ic == i_first) {
            isr += ir / i_first; isi += ii / i_first;
            ir = 0.0f; ii = 0.0f; ic = 0;
            if (++isc == i_second) {
                imet[i_out++] = isr / i_second;
                imet[i_out++] = isi / i_second;
                isr = 0.0f; isi = 0.0f; isc = 0;
            }
        }
        if (cc == c_first) {
            csr += cr / c_first; csi += ci / c_first;
            cr = 0.0f; ci = 0.0f; cc = 0;
            if (++csc == c_second) {
                c50[c_out++] = csr / c_second;
                c50[c_out++] = csi / c_second;
                csr = 0.0f; csi = 0.0f; csc = 0;
            }
        }
    }
    state->imet_re = ir; state->imet_im = ii; state->imet_count = ic;
    state->c50_re = cr; state->c50_im = ci; state->c50_count = cc;
    state->imet_second_re = isr; state->imet_second_im = isi; state->imet_second_count = isc;
    state->c50_second_re = csr; state->c50_second_im = csi; state->c50_second_count = csc;
    return 0;
}
