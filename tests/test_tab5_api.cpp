// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// The additive C API calls sonde_set_decoders (the RS41 + DFM decoder set of a
// constrained receiver) and sonde_set_demod_rate (lock mode). Runs in both
// profiles.

#include "test_harness.h"
#include "rs41_scene.h"

#include <sonde.h>

#include <cstdio>
#include <vector>

using namespace sonde::test;

namespace {

struct Counts {
    int rs41 = 0;
    int dfm = 0;
};

void onEvent(const sonde_event* e, void* user) {
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry || !e->telemetry->crc_ok) return;
    auto* c = static_cast<Counts*>(user);
    if (e->telemetry->type == SONDE_TYPE_RS41) ++c->rs41;
    if (e->telemetry->type == SONDE_TYPE_DFM || e->telemetry->type == SONDE_TYPE_DFM06 ||
        e->telemetry->type == SONDE_TYPE_DFM09 || e->telemetry->type == SONDE_TYPE_DFM17)
        ++c->dfm;
}

sonde_context makeCtx(int all, Counts* c, double freq) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.enable_all_decoders = all;
    cfg.enable_rs41 = 1;
    cfg.center_frequency_hz = freq;
    sonde_context ctx = sonde_context_create(&cfg);
    sonde_set_event_callback(ctx, onEvent, c);
    return ctx;
}

void pushDfmFixture(sonde_context ctx) {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/dfm_real_iq250k_i16.bin", "rb");
    if (!f) return;
    std::vector<int16_t> raw(16384 * 2);
    std::vector<float> fl(16384 * 2);
    for (;;) {
        const size_t got = std::fread(raw.data(), sizeof(int16_t), raw.size(), f);
        if (got < 2) break;
        for (size_t i = 0; i < got; ++i) fl[i] = static_cast<float>(raw[i]) / 32768.0f;
        sonde_push_iq(ctx, fl.data(), got / 2, 250000.0, 403e6);
    }
    std::fclose(f);
}

void pushRs41Scene(sonde_context ctx, double rate) {
    SceneParams p;
    p.rate = rate;
    p.offset_hz = 50000.0;
    p.cn_db = 25.0;
    p.seconds = 3.5;
    Rs41Scene scene(p);
    std::vector<float> buf(16384 * 2);
    for (;;) {
        const size_t n = scene.fill(buf.data(), 16384);
        if (n == 0) break;
        sonde_push_iq(ctx, buf.data(), n, rate, 403e6);
    }
}

} // namespace

SONDE_TEST(set_decoders_enables_dfm_on_an_rs41_only_context) {
    Counts off, on;
    sonde_context a = makeCtx(0, &off, 403e6);
    pushDfmFixture(a);
    sonde_context_destroy(a);

    sonde_context b = makeCtx(0, &on, 403e6);
    SONDE_CHECK(sonde_set_decoders(b, 1, 1) == 0);
    pushDfmFixture(b);
    sonde_context_destroy(b);
    std::printf("  DFM fixture: rs41-only %d frames, rs41+others %d frames\n",
                off.dfm, on.dfm);
    SONDE_CHECK(off.dfm == 0);
    SONDE_CHECK(on.dfm > 0);
    return true;
}

SONDE_TEST(set_decoders_can_disable_rs41) {
    Counts rs, none;
    sonde_context a = makeCtx(0, &rs, 403.05e6);
    pushRs41Scene(a, 288000.0);
    sonde_context_destroy(a);
    sonde_context b = makeCtx(0, &none, 403.05e6);
    SONDE_CHECK(sonde_set_decoders(b, 0, 1) == 0);
    pushRs41Scene(b, 288000.0);
    sonde_context_destroy(b);
    std::printf("  RS41 @288k: enabled %d frames, disabled %d frames\n", rs.rs41, none.rs41);
    SONDE_CHECK(rs.rs41 == 3);
    SONDE_CHECK(none.rs41 == 0);
    SONDE_CHECK(sonde_set_decoders(nullptr, 1, 1) == -1);
    return true;
}

SONDE_TEST(set_demod_rate_validates_and_keeps_decoding) {
    SONDE_CHECK(sonde_set_demod_rate(nullptr, 48000.0) == -1);
    for (double hint : {0.0, 48000.0, 96000.0}) {
        Counts c;
        sonde_context ctx = makeCtx(0, &c, 403.05e6);
        SONDE_CHECK(sonde_set_demod_rate(ctx, -1.0) == -1);
        SONDE_CHECK(sonde_set_channel_bandwidth(ctx, 25000.0) == 0);
        SONDE_CHECK(sonde_set_demod_rate(ctx, hint) == 0);
        pushRs41Scene(ctx, 960000.0);
        sonde_context_destroy(ctx);
        std::printf("  demod hint %.0f: %d RS41 frames\n", hint, c.rs41);
        SONDE_CHECK(c.rs41 == 3);
    }
    return true;
}

int main() { return runAll(); }
