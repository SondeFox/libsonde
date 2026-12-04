// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Worker-queue overrun policy tests.
//
// When the worker can't keep up, Context::enqueueBounded must shed HALF the
// backlog as ONE contiguous gap — not one oldest block per push. A per-push
// policy spreads a small gap into every frame period (an RS41 frame spans
// ~25 input blocks), so a steady few-percent CPU deficit corrupts
// essentially every frame and decode collapses to zero while the waterfall
// stays perfect. These tests pin:
//   1. the shed math itself (deterministically, via a test peer on an inert
//      queue — no worker thread racing the assertions),
//   2. the C-ABI surface of the overrun counter,
//   3. the decode-level rationale: the SAME total sample loss kills nearly
//      every frame when scattered, but only the overlapped frames when
//      taken as one bulk gap.

#include "test_harness.h"
#include "context.h"
#include "rs41_frame_builder.h"
#include "rs41_demod.h"

#include <sonde.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <set>
#include <vector>

namespace sonde {

// Test-only peer (befriended by Context): reaches the private bounded queue
// so the shed policy is assertable deterministically. With use_worker_thread
// off, nothing drains work_ — the queue is inert storage.
struct ContextTestPeer {
    static void enqueue(Context& c, std::function<void()> job) {
        c.enqueueBounded(std::move(job));
    }
    static size_t queueSize(Context& c) {
        std::lock_guard<std::mutex> lk(c.queue_mu_);
        return c.work_.size();
    }
    static constexpr size_t maxQueue() { return Context::kMaxQueue; }
};

} // namespace sonde

using namespace sonde::test;
using sonde::RS41Demod;
using sonde::Telemetry;

SONDE_TEST(queue_overrun_sheds_half_backlog_as_one_gap) {
    sonde::Config cfg;
    cfg.use_worker_thread = false; // no worker: the queue is inert storage
    sonde::Context ctx(cfg);
    using Peer = sonde::ContextTestPeer;
    const size_t cap = Peer::maxQueue();

    for (size_t i = 0; i < cap; ++i) Peer::enqueue(ctx, [] {});
    SONDE_CHECK(Peer::queueSize(ctx) == cap);
    SONDE_CHECK(ctx.queueOverruns() == 0);

    // The overflowing push sheds HALF the backlog in one contiguous drop,
    // then appends the new job: cap -> cap/2 dropped -> cap/2 + 1 queued.
    Peer::enqueue(ctx, [] {});
    SONDE_CHECK(Peer::queueSize(ctx) == cap - cap / 2 + 1);
    SONDE_CHECK(ctx.queueOverruns() == cap / 2);

    // With headroom restored, subsequent pushes must NOT drop again (a
    // per-push policy drops one per push from here on — a gap in every frame).
    for (size_t i = 0; i < cap / 4; ++i) Peer::enqueue(ctx, [] {});
    SONDE_CHECK(ctx.queueOverruns() == cap / 2);
    SONDE_CHECK(Peer::queueSize(ctx) == cap - cap / 2 + 1 + cap / 4);

    // Refill to the cap: the next overflow sheds another half, and the
    // counter is cumulative (monotonic).
    while (Peer::queueSize(ctx) < cap) Peer::enqueue(ctx, [] {});
    SONDE_CHECK(ctx.queueOverruns() == cap / 2);
    Peer::enqueue(ctx, [] {});
    SONDE_CHECK(ctx.queueOverruns() == 2 * (cap / 2));
    return true;
}

SONDE_TEST(queue_overruns_surface_through_c_abi) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);
    SONDE_CHECK(sonde_get_queue_overruns(ctx) == 0);     // starts clean
    SONDE_CHECK(sonde_get_queue_overruns(nullptr) == 0); // NULL-safe

    // Synchronous pushes never enqueue: the counter reports real overruns
    // only, not traffic.
    const float iq[64] = {};
    SONDE_CHECK(sonde_push_iq(ctx, iq, 32, 96000.0, 403e6) == 0);
    SONDE_CHECK(sonde_get_queue_overruns(ctx) == 0);
    sonde_context_destroy(ctx);
    return true;
}

// Decode-level proof of the policy: build a long synthetic RS41 stream
// (distinct frame counters), chop it into live-path-sized blocks, and drop
// the SAME total fraction of blocks two ways. Scattered single-block drops
// (a per-push policy under a steady deficit) put a splice in nearly
// every frame — a dropped block time-shifts every later bit of that frame,
// far beyond RS repair — so decode collapses. One contiguous bulk gap (the
// new policy) costs only the frames it overlaps.
namespace {

std::vector<float> buildRs41Stream(int n_frames) {
    std::vector<float> audio;
    for (int i = 0; i < n_frames; ++i) {
        RS41Input in;
        in.frame_counter = static_cast<uint16_t>(1000 + i);
        uint8_t frame[sonde::rs41::kNDataLen];
        buildRS41Frame(in, frame);
        const auto a = modulateRS41ToAudio(frame); // 48 kHz, 10 samp/bit
        audio.insert(audio.end(), a.begin(), a.end());
    }
    return audio;
}

// Push `audio` through a fresh demod in `block` -sized chunks, skipping any
// block whose index `drop(i)` says to drop. Returns the set of FULLY decoded
// frame counters: FRAME packet CRC-valid AND the position present (the GPS3
// packet sits near the frame's tail, so it is the part a mid-frame splice
// destroys — and a frame without its position is useless to the chase).
std::set<uint32_t> decodeWithLoss(const std::vector<float>& audio, size_t block,
                                  const std::function<bool(size_t)>& drop) {
    RS41Demod demod;
    demod.setSampleRate(48000.0);
    std::set<uint32_t> counters;
    demod.setTelemetryCallback([&](const Telemetry& t) {
        // Builder default position is lat 50.0 — a decoded fix must match it.
        if (t.crc_ok && std::abs(t.latitude_deg - 50.0) < 1e-3) {
            counters.insert(t.frame_counter);
        }
    });
    size_t idx = 0;
    for (size_t off = 0; off < audio.size(); off += block, ++idx) {
        if (drop(idx)) continue; // this block never reaches the decoder
        demod.pushAudio(audio.data() + off,
                        std::min(block, audio.size() - off));
    }
    return counters;
}

} // namespace

SONDE_TEST(queue_policy_bulk_gap_beats_scattered_drops_at_equal_loss) {
    constexpr int kFrames = 20;
    constexpr size_t kBlock = 2048; // ~43 ms at 48 kHz, like the live path
    const std::vector<float> audio = buildRs41Stream(kFrames);
    const size_t n_blocks = (audio.size() + kBlock - 1) / kBlock;

    // Baseline: lossless, every frame decodes.
    const auto clean = decodeWithLoss(audio, kBlock, [](size_t) {
        return false;
    });
    SONDE_CHECK(clean.size() == kFrames);

    // (a) Scatter: drop every 10th block (10% loss, one small gap per ~0.4 s
    // — what per-push oldest-drop does under a steady deficit). A frame
    // spans ~12 blocks, so every frame overlaps a splice: decode collapses.
    const auto scattered = decodeWithLoss(audio, kBlock, [](size_t i) {
        return i % 10 == 9;
    });

    // (b) Bulk: the SAME number of blocks dropped as ONE contiguous gap
    // (what the half-backlog shed does). Only the overlapped frames die.
    const size_t n_drop = n_blocks / 10;
    const size_t gap_start = n_blocks / 2;
    const auto bulk = decodeWithLoss(audio, kBlock, [&](size_t i) {
        return i >= gap_start && i < gap_start + n_drop;
    });

    // Measured on this fixture: clean=20, scattered=0, bulk=18. Thresholds
    // leave margin for demod timing sensitivity, not for policy regressions.
    SONDE_CHECK(scattered.size() <= 4);          // essentially nothing left
    SONDE_CHECK(bulk.size() >= kFrames - 6);     // most frames survive
    SONDE_CHECK(bulk.size() > scattered.size()); // the policy's whole point
    return true;
}

int main() {
    return runAll();
}
