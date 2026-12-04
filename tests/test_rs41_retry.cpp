// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// The RS41 demodulator compares up to 65 symbol-timing candidates per sync.
// Without a bound, a header whose frame fails CRC (the marginal regime) is
// re-sliced and re-inspected at every candidate on every push until the
// frame is abandoned: inspectFrame then runs ~30x more often than on a
// strong scene, and ~4x more again with 4k pushes. These tests pin the
// bound.

#include "test_harness.h"
#include "rs41_scene.h"
#include "pipeline.h"
#include "rs41_demod.h"
#include "types.h"

#include <cstdio>
#include <string>
#include <vector>

using namespace sonde::test;
using sonde::Pipeline;
using sonde::Telemetry;

namespace {

struct RunResult {
    uint64_t inspects = 0;   // RS41Decoder::inspectFrame calls
    uint64_t attempts = 0;   // header-synced frame attempts
    size_t crc_ok = 0;       // CRC-valid frames emitted
    size_t frames_placed = 0;
    std::vector<std::string> frames;   // raw_frame_hex of every emission
};

RunResult runScene(const SceneParams& p, size_t push, bool early_stop = true) {
    sonde::rs41SetCandidateEarlyStop(early_stop);
    Rs41Scene scene(p);
    Pipeline pl;
    pl.setDecodersEnabled(true, false);
    pl.setChannelBandwidthHz(25000.0);
    pl.setCenterFrequency(403e6 + p.offset_hz);
    RunResult r;
    pl.setTelemetryCallback([&](const Telemetry& t) {
        r.crc_ok += t.crc_ok ? 1 : 0;
        r.frames.push_back(t.raw_frame_hex);
    });
    pl.setStatsCallback([&](const sonde::DecoderStats& s) { r.attempts = s.frames_decoded; });
    const uint64_t before = sonde::rs41InspectCallsTotal();
    std::vector<float> buf(push * 2);
    for (;;) {
        const size_t n = scene.fill(buf.data(), push);
        if (n == 0) break;
        pl.pushIQFloat(reinterpret_cast<const sonde::Complex*>(buf.data()), n,
                       p.rate, 403e6);
    }
    r.inspects = sonde::rs41InspectCallsTotal() - before;
    r.frames_placed = scene.frames().size();
    sonde::rs41SetCandidateEarlyStop(true);
    return r;
}

SceneParams strongScene() {
    SceneParams p;
    p.rate = 960000.0;
    p.offset_hz = 300000.0;
    p.cn_db = 25.0;
    p.seconds = 12.5;
    p.seed = 3;
    return p;
}

SceneParams marginalScene() {
    SceneParams p = strongScene();
    p.cn_db = 6.0;   // headers sync, frames fail RS/CRC (see the checks)
    p.seed = 4;
    return p;
}

void report(const char* name, size_t push, const RunResult& r) {
    std::printf("  %-8s push %5zu: frames %zu attempts %llu crc_ok %zu inspectFrame %llu\n",
                name, push, r.frames_placed,
                static_cast<unsigned long long>(r.attempts), r.crc_ok,
                static_cast<unsigned long long>(r.inspects));
}

} // namespace

SONDE_TEST(retry_scene_regimes_are_strong_and_marginal) {
    const RunResult s = runScene(strongScene(), 16384);
    const RunResult m = runScene(marginalScene(), 16384);
    report("strong", 16384, s);
    report("marginal", 16384, m);
    // Strong: every placed frame decodes.
    SONDE_CHECK(s.crc_ok == s.frames_placed);
    // Marginal: headers found, CRC fails.
    SONDE_CHECK(m.attempts * 10 >= m.frames_placed * 8);
    SONDE_CHECK(m.crc_ok * 4 <= m.frames_placed);
    return true;
}

// The bound compares the marginal scene with the strong scene's
// exhaustive candidate budget (every sliceable timing candidate inspected
// once). The early stop (on by default) then cuts the strong scene further;
// it never applies on a marginal scene (no candidate reaches the top rank).
SONDE_TEST(retry_marginal_inspections_bounded_16k_pushes) {
    const RunResult s = runScene(strongScene(), 16384, /*early_stop=*/false);
    const RunResult m = runScene(marginalScene(), 16384);
    report("strong*", 16384, s);
    report("marginal", 16384, m);
    SONDE_CHECK(s.inspects > 0);
    SONDE_CHECK(m.inspects <= 2 * s.inspects);
    return true;
}

SONDE_TEST(retry_marginal_inspections_bounded_4k_pushes) {
    const RunResult s = runScene(strongScene(), 4096, /*early_stop=*/false);
    const RunResult m = runScene(marginalScene(), 4096);
    report("strong*", 4096, s);
    report("marginal", 4096, m);
    SONDE_CHECK(s.inspects > 0);
    SONDE_CHECK(m.inspects <= 3 * s.inspects);
    return true;
}

SONDE_TEST(retry_early_stop_is_output_identical_and_cheap) {
    for (size_t push : {16384u, 4096u}) {
        const RunResult full = runScene(strongScene(), push, false);
        const RunResult fast = runScene(strongScene(), push, true);
        report("exhaust", push, full);
        report("early", push, fast);
        SONDE_CHECK(full.frames == fast.frames);
        SONDE_CHECK(fast.crc_ok == fast.frames_placed);
        // About one inspection per frame once the clock is learned.
        SONDE_CHECK(fast.inspects * 4 <= full.inspects);
    }
    return true;
}

int main() { return runAll(); }
