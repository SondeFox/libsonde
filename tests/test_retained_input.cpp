// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
// First-party authored lifetime/failure tests over the existing input contract.
#include "test_harness.h"
#include "context.h"
#include "rs41_frame_builder.h"
#include <sonde.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <thread>
#include <vector>

// Fail exactly one allocation after the context and test inputs exist. This
// exercises shared_ptr's allocation-failure ownership guarantee at the C ABI.
static std::atomic<bool> fail_next_allocation{false};
// The same for the n-th allocation of the calling thread from now on (0 is
// the next one; negative means none). Per thread: a worker thread is never
// the one that fails, because nothing catches there.
static thread_local long fail_after = -1;
static thread_local bool fail_fired = false;
// Blocks handed out and not yet given back, over all threads: a call that
// fails part-way must not leave any behind once its context is destroyed.
static std::atomic<long> live_blocks{0};
// Memory for every form below, counted. `align` 0 means the default. The
// aligned case uses posix_memalign: this test is for POSIX systems, like the
// rest of the suite, which is not built on Windows.
static void* countedAlloc(std::size_t n, std::size_t align) noexcept {
    void* p = nullptr;
    if (align <= alignof(std::max_align_t)) {
        p = std::malloc(n ? n : 1);
    } else if (posix_memalign(&p, align, n ? n : 1) != 0) {
        p = nullptr;
    }
    if (p) live_blocks.fetch_add(1, std::memory_order_relaxed);
    return p;
}
// The injected failure. It belongs to the throwing forms only: a nothrow
// allocation that fails is one the caller copes with (std::stable_sort asks
// for its buffer that way), so failing it would not end the push with -1.
static void failIfArmed() {
    if (fail_next_allocation.exchange(false)) throw std::bad_alloc();
    if (fail_after >= 0 && fail_after-- == 0) {
        fail_fired = true;
        throw std::bad_alloc();
    }
}
// The whole family is replaced, so that no block comes from one allocator
// and goes back to another, and none is left out of the count: the plain,
// array, sized, nothrow and aligned forms. (A standard library may call any
// of them: libstdc++ calls the sized delete, std::stable_sort the nothrow
// new, and a sanitizer run-time would otherwise serve the forms left out.)
void* operator new(std::size_t n) {
    failIfArmed();
    if (void* p = countedAlloc(n, 0)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void* operator new(std::size_t n, std::align_val_t a) {
    failIfArmed();
    if (void* p = countedAlloc(n, static_cast<std::size_t>(a))) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n, std::align_val_t a) { return operator new(n, a); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return countedAlloc(n, 0); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return countedAlloc(n, 0); }
void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return countedAlloc(n, static_cast<std::size_t>(a));
}
void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
    return countedAlloc(n, static_cast<std::size_t>(a));
}
void operator delete(void* p) noexcept {
    if (p) live_blocks.fetch_sub(1, std::memory_order_relaxed);
    std::free(p);       // malloc and posix_memalign blocks alike
}
void operator delete[](void* p) noexcept { operator delete(p); }
void operator delete(void* p, std::size_t) noexcept { operator delete(p); }
void operator delete[](void* p, std::size_t) noexcept { operator delete(p); }
void operator delete(void* p, std::align_val_t) noexcept { operator delete(p); }
void operator delete[](void* p, std::align_val_t) noexcept { operator delete(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { operator delete(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { operator delete(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { operator delete(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { operator delete(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { operator delete(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { operator delete(p); }

namespace sonde {
struct ContextTestPeer {
    static void makeInertQueue(Context& ctx) { ctx.use_worker_ = true; }
    static size_t cap() { return Context::kMaxQueue; }
    static bool queueUnlocked(Context& ctx) {
        if (!ctx.queue_mu_.try_lock()) return false;
        ctx.queue_mu_.unlock();
        return true;
    }
    static void drain(Context& ctx) {
        while (!ctx.work_.empty()) {
            auto job = std::move(ctx.work_.front());
            ctx.work_.pop();
            job();
        }
    }
    static void enqueue(Context& ctx, std::function<void()> job) {
        ctx.enqueueBounded(std::move(job));
    }
    static std::mutex& queueMutex(Context& ctx) { return ctx.queue_mu_; }
    static bool stopRequested(Context& ctx) { return ctx.stop_.load(); }
    static int flushWaiters(Context& ctx) {
        std::lock_guard<std::mutex> lk(ctx.queue_mu_);
        return ctx.flush_waiters_;
    }
};
}
using namespace sonde::test;

namespace {
void released(void* user) { ++*static_cast<int*>(user); }
sonde_context context(bool worker = false) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = worker ? 1 : 0;
    cfg.input_sample_rate = 48000;
    return sonde_context_create(&cfg);
}
}

SONDE_TEST(retained_c_api_releases_sync_async_and_shutdown_inputs_once) {
    const float iq[8] = {0.0f, -0.0f, 0.25f, -0.25f};
    for (bool worker : {false, true}) {
        auto ctx = context(worker);
        int releases = 0;
        SONDE_CHECK(sonde_push_iq_retained(ctx, iq, 4, 48000, 403e6, released, &releases) == 0);
        if (!worker) SONDE_CHECK(releases == 1);
        SONDE_CHECK(sonde_flush(ctx) == 0);
        SONDE_CHECK(releases == 1);
        SONDE_CHECK(sonde_push_iq_retained(ctx, iq, 4, 48000, 403e6, released, &releases) == 0);
        sonde_context_destroy(ctx); // drains, including the final ownership reference
        SONDE_CHECK(releases == 2);
    }
    return true;
}

SONDE_TEST(retained_c_api_invalid_arguments_have_unambiguous_ownership) {
    const float iq[8] = {};
    auto ctx = context();
    int releases = 0;
    SONDE_CHECK(sonde_push_iq_retained(nullptr, iq, 4, 48000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 1);
    SONDE_CHECK(sonde_push_iq_retained(ctx, nullptr, 4, 48000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 2);
    SONDE_CHECK(sonde_push_iq_retained(ctx, iq, 0, 48000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 3);
    SONDE_CHECK(sonde_push_iq_retained(ctx, iq, std::numeric_limits<size_t>::max(), 48000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 4);
    SONDE_CHECK(sonde_push_iq_retained(ctx, iq, 4, 48000, 403e6, nullptr, &releases) == -1);
    SONDE_CHECK(releases == 4); // NULL callback means caller still owns its input
    sonde_context_destroy(ctx);
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
    ctx = sonde_context_create(&cfg);
    SONDE_CHECK(sonde_push_iq_retained(ctx, iq, 4, 48000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 5);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(retained_allocation_failure_returns_error_and_releases_once) {
    const float iq[8] = {};
    auto ctx = context();
    int releases = 0;
    fail_next_allocation.store(true);
    const int result = sonde_push_iq_retained(ctx, iq, 4, 48000, 403e6, released, &releases);
    const bool consumed = !fail_next_allocation.exchange(false);
    SONDE_CHECK(consumed);
    SONDE_CHECK(result == -1);
    SONDE_CHECK(releases == 1);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(retained_queue_shedding_releases_half_outside_lock_and_drains_rest) {
    sonde::Config cfg;
    cfg.use_worker_thread = false;
    sonde::Context ctx(cfg);
    SONDE_CHECK(ctx.setScanTargets(nullptr, 0) == 0); // input path with no DSP chains
    sonde::ContextTestPeer::makeInertQueue(ctx);      // deterministic, no worker races
    constexpr size_t cap = 64;
    SONDE_CHECK(sonde::ContextTestPeer::cap() == cap);
    std::array<std::array<float, 8>, cap + 1> inputs{};
    std::array<int, cap + 1> releases{};
    bool callback_lock_free = true;
    for (size_t i = 0; i <= cap; ++i) {
        auto retained = std::shared_ptr<const float>(inputs[i].data(), [&, i](const float*) {
            callback_lock_free &= sonde::ContextTestPeer::queueUnlocked(ctx);
            ++releases[i];
        });
        ctx.pushIQRetained(std::move(retained), 4, 48000, 403e6);
    }
    SONDE_CHECK(ctx.queueOverruns() == cap / 2);
    for (size_t i = 0; i <= cap; ++i) SONDE_CHECK(releases[i] == (i < cap / 2 ? 1 : 0));
    SONDE_CHECK(callback_lock_free);
    sonde::ContextTestPeer::drain(ctx);
    for (auto n : releases) SONDE_CHECK(n == 1);
    SONDE_CHECK(callback_lock_free);
    return true;
}

SONDE_TEST(retained_pending_queue_destruction_releases_without_processing) {
    sonde::Config cfg;
    cfg.use_worker_thread = false;
    const float iq[8] = {};
    int releases = 0;
    {
        sonde::Context ctx(cfg);
        sonde::ContextTestPeer::makeInertQueue(ctx);
        for (int i = 0; i < 8; ++i) {
            auto input = std::shared_ptr<const float>(iq, [&](const float*) { ++releases; });
            ctx.pushIQRetained(std::move(input), 4, 48000, 403e6);
        }
        SONDE_CHECK(releases == 0);
    }
    SONDE_CHECK(releases == 8);
    return true;
}

namespace {

// Arms the failure of this thread's k-th allocation from now on, for one call.
struct FailAt {
    explicit FailAt(long k) {
        fail_fired = false;
        fail_after = k;
    }
    // True when the armed allocation was reached; disarms either way.
    bool fired() {
        fail_after = -1;
        return fail_fired;
    }
    ~FailAt() { fail_after = -1; }
};

// A stream nothing decodes: what matters here is that every lane sets itself
// up on its first block and grows its buffers with a larger one.
std::vector<float> noiseFloats(size_t n, uint32_t seed) {
    std::vector<float> v(n);
    uint32_t x = seed;
    for (float& f : v) {
        x = x * 1664525u + 1013904223u;
        f = (static_cast<float>(x >> 8) / 8388608.0f - 1.0f) * 0.5f;
    }
    return v;
}

enum class Kind { FloatIq, Int16Iq, FmAudio };

sonde_context everyLane(Kind kind, bool worker = false) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = worker ? 1 : 0;
    cfg.input_sample_rate = 250000;
    cfg.enable_all_decoders = 1;
    cfg.sample_format = kind == Kind::Int16Iq ? SONDE_SAMPLE_INT16_IQ : SONDE_SAMPLE_FLOAT32_IQ;
    sonde_context ctx = sonde_context_create(&cfg);
    if (ctx) {
        sonde_set_decoders(ctx, 1, SONDE_DECODERS_FSK | SONDE_DECODERS_AFSK |
                                       SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY);
    }
    return ctx;
}

struct Stream {
    std::vector<float> f;      // interleaved IQ, or audio
    std::vector<int16_t> i16;  // the same IQ as int16
};

Stream makeStream(size_t complex_samples) {
    Stream s;
    s.f = noiseFloats(complex_samples * 2, 0x1234567u);
    s.i16.resize(s.f.size());
    for (size_t i = 0; i < s.f.size(); ++i) s.i16[i] = static_cast<int16_t>(s.f[i] * 32767.0f);
    return s;
}

int push(sonde_context ctx, Kind kind, const Stream& s, size_t complex_samples) {
    switch (kind) {
        case Kind::FloatIq: return sonde_push_iq(ctx, s.f.data(), complex_samples, 250000, 403e6);
        case Kind::Int16Iq: return sonde_push_iq(ctx, s.i16.data(), complex_samples, 250000, 403e6);
        case Kind::FmAudio: return sonde_push_fm_audio(ctx, s.f.data(), complex_samples, 96000);
    }
    return -2;
}

// One RS41 frame as packet-radio symbols: the cheapest way to a target.
int pushOneRs41Frame(sonde_context ctx) {
    RS41Input in;
    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);
    std::vector<uint8_t> packed((sizeof frame - 8) + 1, 0);
    size_t nbits = 0;
    for (size_t n = 8; n < sizeof frame; ++n) {
        for (int j = 0; j < 8; ++j, ++nbits) {
            if ((frame[n] >> j) & 1u) {
                packed[nbits / 8] = static_cast<uint8_t>(packed[nbits / 8] | (0x80u >> (nbits % 8)));
            }
        }
    }
    sonde_radio_symbols sym;
    std::memset(&sym, 0, sizeof sym);
    sym.struct_size = sizeof sym;
    sym.type = SONDE_TYPE_RS41;
    sym.data = packed.data();
    sym.nbits = nbits;
    return sonde_push_radio_symbols(ctx, &sym);
}

// What sonde.h promises of a context that has failed: every call that takes
// input or changes a setting returns -1, the snapshot calls answer, and
// nothing in here reaches the decoders (a sanitizer build would say so).
bool refusesEverything(sonde_context ctx, const Stream& s) {
    for (int round = 0; round < 3; ++round) {
        SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == -1);
        SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 0, 0) == -1);
        SONDE_CHECK(sonde_push_fm_audio(ctx, s.f.data(), 4096, 96000) == -1);
    }
    int releases = 0;
    SONDE_CHECK(sonde_push_iq_retained(ctx, s.f.data(), 4096, 250000, 403e6, released, &releases) == -1);
    SONDE_CHECK(releases == 1);
    SONDE_CHECK(pushOneRs41Frame(ctx) == -1);
    sonde_scan_plan plan;
    std::memset(&plan, 0, sizeof plan);
    plan.mode = SONDE_SCAN_MANUAL;
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
    SONDE_CHECK(sonde_set_frequency(ctx, 404e6) == -1);
    SONDE_CHECK(sonde_set_channel_bandwidth(ctx, 20000) == -1);
    const double freqs[2] = {403e6, 403.05e6};
    SONDE_CHECK(sonde_set_scan_targets(ctx, freqs, 2) == -1);
    SONDE_CHECK(sonde_set_decoders(ctx, 1, 0) == -1);
    SONDE_CHECK(sonde_set_horus_payload_ids(ctx, "1,A", 3) == -1);
    SONDE_CHECK(sonde_set_demod_rate(ctx, 48000) == -1);
    SONDE_CHECK(sonde_set_iq_dc_notch(ctx, 0) == -1);
    sonde_scan_chain chains[SONDE_MAX_SCAN_CHAINS];
    SONDE_CHECK(sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS) == 1);
    sonde_target_info targets[4];
    SONDE_CHECK(sonde_get_active_targets(ctx, targets, 4) <= 4);
    SONDE_CHECK(sonde_flush(ctx) == 0);
    return true;
}

// Fails each allocation of one push in turn, each time on a fresh context
// without a worker thread; `warm` blocks of 4096 are pushed first, the armed
// one has `armed` samples. Returns the number of allocations the armed push
// makes, or -1 when a check failed.
long failEachAllocationOfAPush(Kind kind, int warm, size_t armed) {
    const Stream s = makeStream(armed > 4096 ? armed : 4096);
    {
        // Once without a failure: tables the library builds on first use and
        // keeps for the life of the program exist from here on, so the count
        // of live blocks below compares like with like.
        sonde_context ctx = everyLane(kind);
        if (!ctx) return -1;
        for (int w = 0; w < warm; ++w) push(ctx, kind, s, 4096);
        push(ctx, kind, s, armed);
        sonde_context_destroy(ctx);
    }
    for (long k = 0; k < 100000; ++k) {
        const long live_before = live_blocks.load();
        sonde_context ctx = everyLane(kind);
        if (!ctx) return -1;
        for (int w = 0; w < warm; ++w) {
            if (push(ctx, kind, s, 4096) != 0) return -1;
        }
        FailAt fail(k);
        const int result = push(ctx, kind, s, armed);
        const bool fired = fail.fired();
        if (!fired) {
            // The push made fewer than k + 1 allocations: it went through,
            // and the context carries on.
            const bool ok = result == 0 && push(ctx, kind, s, armed) == 0;
            sonde_context_destroy(ctx);
            return ok ? k : -1;
        }
        const bool ok = result == -1 && refusesEverything(ctx, s);
        sonde_context_destroy(ctx);
        // Nothing the interrupted push had allocated outlives the context.
        const long left = live_blocks.load() - live_before;
        if (!ok || left != 0) {
            std::fprintf(stderr, "  allocation %ld of the push: %ld block(s) left behind\n", k, left);
            return -1;
        }
    }
    return -1;
}

} // namespace

// sonde.h, "When memory runs out": without a worker thread the decoders run
// inside the push, and one that runs out of memory part-way leaves lanes that
// have noted their set-up as done without the memory for it. Such a context
// has failed and is not entered again. Before it was marked, the push after
// such a -1 read through a null pointer or past the end of a buffer.
SONDE_TEST(a_push_that_runs_out_of_memory_fails_a_context_without_a_worker) {
    for (Kind kind : {Kind::FloatIq, Kind::Int16Iq, Kind::FmAudio}) {
        // The first push of a context: every lane sets itself up in it.
        const long first = failEachAllocationOfAPush(kind, 0, 4096);
        SONDE_CHECK(first > 10);
        // A push larger than the ones before it: the buffers grow.
        const long larger = failEachAllocationOfAPush(kind, 2, 65536);
        SONDE_CHECK(larger > 0);
        std::printf("  %s: %ld allocations failed in turn in a first push, %ld in a larger one\n",
                    kind == Kind::FloatIq ? "float IQ" : kind == Kind::Int16Iq ? "int16 IQ" : "FM audio",
                    first, larger);
    }
    return true;
}

// With a worker thread the only allocation on the caller's thread is the copy
// for the queue: -1, and the context is as it was.
SONDE_TEST(a_push_that_runs_out_of_memory_leaves_a_worker_context_usable) {
    const Stream s = makeStream(4096);
    for (Kind kind : {Kind::FloatIq, Kind::Int16Iq, Kind::FmAudio}) {
        sonde_context ctx = everyLane(kind, true);
        SONDE_CHECK(ctx != nullptr);
        long k = 0;
        for (;; ++k) {
            SONDE_CHECK(k < 1000);
            FailAt fail(k);
            const int result = push(ctx, kind, s, 4096);
            if (!fail.fired()) {
                SONDE_CHECK(result == 0);
                break;
            }
            SONDE_CHECK(result == -1);
            SONDE_CHECK(push(ctx, kind, s, 4096) == 0);
            SONDE_CHECK(sonde_set_frequency(ctx, 403e6) == 0);
        }
        SONDE_CHECK(k >= 1);
        SONDE_CHECK(sonde_flush(ctx) == 0);
        sonde_context_destroy(ctx);
    }
    return true;
}

SONDE_TEST(context_create_gives_null_for_every_allocation_that_fails) {
    for (int worker = 0; worker < 2; ++worker) {
        sonde_config cfg;
        sonde_config_defaults(&cfg);
        cfg.use_worker_thread = worker;
        cfg.enable_all_decoders = 1;
        long k = 0;
        for (;; ++k) {
            SONDE_CHECK(k < 1000);
            FailAt fail(k);
            sonde_context ctx = sonde_context_create(&cfg);
            if (!fail.fired()) {
                SONDE_CHECK(ctx != nullptr);
                sonde_context_destroy(ctx);
                break;
            }
            SONDE_CHECK(ctx == nullptr);
        }
        SONDE_CHECK(k >= 3);
    }
    return true;
}

// The calls that allocate without taking input: each returns its error value
// and has changed nothing, and the context carries on.
SONDE_TEST(setters_and_snapshots_that_run_out_of_memory_change_nothing) {
    const Stream s = makeStream(4096);
    sonde_context ctx = everyLane(Kind::FloatIq);
    SONDE_CHECK(ctx != nullptr);
    SONDE_CHECK(pushOneRs41Frame(ctx) == 0);
    sonde_target_info targets[4];
    SONDE_CHECK(sonde_get_active_targets(ctx, targets, 4) == 1);

    long k = 0;
    for (;; ++k) {
        SONDE_CHECK(k < 1000);
        std::memset(targets, 0x5a, sizeof targets);
        FailAt fail(k);
        const size_t n = sonde_get_active_targets(ctx, targets, 4);
        if (!fail.fired()) {
            SONDE_CHECK(n == 1);
            break;
        }
        SONDE_CHECK(n == 0);
    }
    SONDE_CHECK(k >= 1);   // the snapshot is a copy

    // Three targets, of which the first has a chain already.
    const double first[1] = {403.0e6};
    SONDE_CHECK(sonde_set_scan_targets(ctx, first, 1) == 0);
    const double three[3] = {403.0e6, 403.05e6, 402.95e6};
    sonde_scan_chain chains[SONDE_MAX_SCAN_CHAINS];
    for (k = 0;; ++k) {
        SONDE_CHECK(k < 1000);
        FailAt fail(k);
        const int result = sonde_set_scan_targets(ctx, three, 3);
        if (!fail.fired()) {
            SONDE_CHECK(result == 0);
            break;
        }
        SONDE_CHECK(result == -1);
        // The old set, whole: one chain, on its frequency, and it takes input.
        SONDE_CHECK(sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS) == 1);
        SONDE_CHECK(chains[0].frequency_hz == 403.0e6);
        SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);
    }
    SONDE_CHECK(k >= 2);   // two chains to build
    SONDE_CHECK(sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS) == 3);
    SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);

    for (k = 0;; ++k) {
        SONDE_CHECK(k < 1000);
        FailAt fail(k);
        const size_t n = sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS);
        if (!fail.fired()) {
            SONDE_CHECK(n == 3);
            break;
        }
        SONDE_CHECK(n == 0);
    }
    SONDE_CHECK(k >= 1);

    // sonde_set_frequency builds a chain when there is none.
    SONDE_CHECK(sonde_set_scan_targets(ctx, nullptr, 0) == 0);
    for (k = 0;; ++k) {
        SONDE_CHECK(k < 1000);
        FailAt fail(k);
        const int result = sonde_set_frequency(ctx, 403.0e6);
        if (!fail.fired()) {
            SONDE_CHECK(result == 0);
            break;
        }
        SONDE_CHECK(result == -1);
        SONDE_CHECK(sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS) == 0);
    }
    SONDE_CHECK(k >= 1);
    SONDE_CHECK(sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS) == 1);

    static const char ids[] = "300,FIRST\n301,SECOND\n";
    for (k = 0;; ++k) {
        SONDE_CHECK(k < 1000);
        FailAt fail(k);
        const int result = sonde_set_horus_payload_ids(ctx, ids, sizeof ids - 1);
        if (!fail.fired()) {
            SONDE_CHECK(result == 2);
            break;
        }
        SONDE_CHECK(result == -1);
    }
    SONDE_CHECK(k >= 1);

    SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);
    sonde_context_destroy(ctx);
    return true;
}

// sonde_flush waits for a count of jobs, not for a job of its own. When it
// had one in the queue, a push from another thread that overran the queue
// shed it with the backlog, and the caller waited for ever. Here the worker
// is held inside a job, 63 more are queued, a flush starts to wait, and 34
// further pushes shed 64 jobs: every job the flush waits for but the one
// that is running.
SONDE_TEST(flush_returns_when_the_backlog_it_waits_for_is_shed) {
    using Peer = sonde::ContextTestPeer;
    sonde::Config cfg;
    cfg.use_worker_thread = true;
    // On the heap: when the flush does not return, its thread is left behind
    // waiting on this object, which is then never destroyed.
    auto* ctx = new sonde::Context(cfg);
    SONDE_CHECK(ctx->setScanTargets(nullptr, 0) == 0);   // no DSP chains
    const size_t cap = Peer::cap();
    SONDE_CHECK(cap == 64);

    std::promise<void> started;
    std::promise<void> release;
    const std::shared_future<void> gate = release.get_future().share();
    Peer::enqueue(*ctx, [&started, gate] {
        started.set_value();
        gate.wait();
    });
    started.get_future().wait();   // the worker is inside that job

    // Counted by the jobs, which may outlive this function when it fails.
    auto ran = std::make_shared<std::atomic<int>>(0);
    for (size_t i = 0; i + 1 < cap; ++i) Peer::enqueue(*ctx, [ran] { ++*ran; });

    auto returned = std::make_shared<std::atomic<bool>>(false);
    std::thread waiter([ctx, returned] {
        ctx->flush();
        returned->store(true);
    });
    while (Peer::flushWaiters(*ctx) == 0) std::this_thread::yield();

    for (size_t i = 0; i < cap / 2 + 2; ++i) Peer::enqueue(*ctx, [ran] { ++*ran; });
    const uint64_t shed = ctx->queueOverruns();

    // Everything queued before the flush has left the queue, but the job the
    // worker is in was queued before it too: the flush still waits.
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool early = returned->load();

    release.set_value();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (!returned->load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!returned->load()) {
        waiter.detach();
        SONDE_CHECK(!"flush did not return");
    }
    waiter.join();
    delete ctx;   // runs what is still queued
    SONDE_CHECK(shed == cap);
    SONDE_CHECK(!early);
    SONDE_CHECK(ran->load() == static_cast<int>(cap / 2 + 1));
    return true;
}

// The other setters behind the same guard. What this shows is that none of
// them allocates inside the call (their work is done at the next push): with
// the very next allocation armed to fail, each returns 0, nothing fires, and
// the context still takes input. Should one of them come to allocate, the
// loop demands -1 for every allocation that fails and a usable context
// after it.
SONDE_TEST(the_remaining_setters_allocate_nothing_and_leave_the_context_usable) {
    const Stream s = makeStream(4096);
    sonde_context ctx = everyLane(Kind::FloatIq);
    SONDE_CHECK(ctx != nullptr);
    SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);
    sonde_scan_plan plan;
    std::memset(&plan, 0, sizeof plan);
    plan.mode = SONDE_SCAN_BAND;
    plan.start_hz = 402.0e6;
    plan.stop_hz = 404.0e6;
    plan.step_hz = 10000.0;
    plan.dwell_ms = 500.0;
    struct Setter { const char* name; std::function<int()> call; };
    const Setter setters[] = {
        {"sonde_set_scan_plan", [&] { return sonde_set_scan_plan(ctx, &plan); }},
        {"sonde_set_channel_bandwidth", [&] { return sonde_set_channel_bandwidth(ctx, 20000.0); }},
        {"sonde_set_decoders", [&] { return sonde_set_decoders(ctx, 1, SONDE_DECODERS_FSK); }},
        {"sonde_set_demod_rate", [&] { return sonde_set_demod_rate(ctx, 48000.0); }},
        {"sonde_set_iq_dc_notch", [&] { return sonde_set_iq_dc_notch(ctx, 0); }},
    };
    for (const Setter& setter : setters) {
        long k = 0;
        for (;; ++k) {
            SONDE_CHECK(k < 1000);
            int result;
            bool fired;
            {
                FailAt fail(k);
                result = setter.call();
                fired = fail.fired();
            }
            if (!fired) {
                SONDE_CHECK(result == 0);
                break;
            }
            SONDE_CHECK(result == -1);
            // Not a failed context: input is still taken.
            SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);
        }
        std::printf("    %s: %ld allocation(s) failed in turn\n", setter.name, k);
        SONDE_CHECK(sonde_push_iq(ctx, s.f.data(), 4096, 250000, 403e6) == 0);
    }
    sonde_context_destroy(ctx);
    return true;
}

// sonde.h: "An exception thrown out of the event callback during such a push
// has the same effect." A context without a worker runs the callback inside
// the push; what the callback throws must not leave the library, the push
// returns -1, and the context has failed.
SONDE_TEST(an_exception_from_the_event_callback_fails_a_context_without_a_worker) {
    const Stream s = makeStream(4096);
    sonde_context ctx = everyLane(Kind::FloatIq);
    SONDE_CHECK(ctx != nullptr);
    int calls = 0;
    sonde_set_event_callback(ctx, [](const sonde_event*, void* user) {
        ++*static_cast<int*>(user);
        throw 42;
    }, &calls);
    SONDE_CHECK(pushOneRs41Frame(ctx) == -1);
    SONDE_CHECK(calls == 1);
    SONDE_CHECK(refusesEverything(ctx, s));
    SONDE_CHECK(calls == 1);            // nothing decoded after it
    sonde_context_destroy(ctx);
    return true;
}

// A flush is the barrier a host puts before it frees its buffers: when it
// returns, every retained input pushed before it has been released, also one
// the overrun policy shed while ANOTHER thread's push overran the queue. (The
// shed jobs are destroyed by the thread that shed them, after it has left the
// queue lock; a flush that counted them as past before that returned with a
// release still to come, in a few of every hundred flushes of this test.)
SONDE_TEST(flush_returns_after_shed_retained_inputs_are_released) {
    sonde_context ctx = context(true);
    SONDE_CHECK(ctx != nullptr);
    std::atomic<int> releases{0};
    std::atomic<bool> stop{false};
    std::thread overrunner([&] {
        const std::vector<float> iq(2 * 512, 0.01f);
        while (!stop.load(std::memory_order_relaxed)) sonde_push_iq(ctx, iq.data(), 512, 48000.0, 403e6);
    });
    const std::vector<float> block(2 * 64, 0.0f);
    int pushes = 0, behind = 0;
    for (int round = 0; round < 1200; ++round) {
        for (int i = 0; i <= round % 5; ++i) {
            // Accepted or refused, a retained push releases exactly once.
            sonde_push_iq_retained(ctx, block.data(), 64, 48000.0, 403e6,
                                   [](void* user) { ++*static_cast<std::atomic<int>*>(user); }, &releases);
            ++pushes;
        }
        sonde_flush(ctx);
        if (releases.load() != pushes) ++behind;
    }
    stop.store(true);
    overrunner.join();
    sonde_flush(ctx);
    const uint64_t shed = sonde_get_queue_overruns(ctx);
    sonde_context_destroy(ctx);
    std::printf("    1200 flushes beside an overrunning thread: %d returned with a release still to come "
                "(%llu jobs shed)\n", behind, static_cast<unsigned long long>(shed));
    SONDE_CHECK(shed > 0);          // otherwise the test has not met its case
    SONDE_CHECK(behind == 0);
    SONDE_CHECK(releases.load() == pushes);
    return true;
}

// A flush waits for the batches of shed jobs that start below its target,
// and for no other: input that another thread pushes after the flush call
// is not waited for, as sonde.h says, also not while that thread is still
// releasing what its own push shed. Every step is gated:
//   job 0 holds the worker; jobs 1..32 are queued; the flush starts (its
//   target is 33); thread A queues 33..65, the last of which sheds 1..32,
//   and stops inside the release of job 1; the worker moves on to job 33
//   and is held there; thread B queues 66..98, the last of which sheds
//   34..65 (all queued after the flush call), and stops inside the release
//   of job 34; then A's release is let go.
// Now everything queued before the flush is run or shed and released, and
// the flush must return although B is still releasing. (With one number for
// "the oldest batch being shed" it waited for B.)
SONDE_TEST(flush_does_not_wait_for_a_batch_shed_after_it_was_called) {
    using Peer = sonde::ContextTestPeer;
    sonde::Config cfg;
    cfg.use_worker_thread = true;
    auto* ctx = new sonde::Context(cfg);    // on the heap, as above
    SONDE_CHECK(ctx->setScanTargets(nullptr, 0) == 0);
    const size_t cap = Peer::cap();
    const size_t half = cap / 2;
    struct Gate {
        std::promise<void> open;
        std::shared_future<void> opened{open.get_future().share()};
        std::atomic<bool> entered{false};
    };
    // What a job owns and gives up when it is destroyed: stands for a
    // retained input whose release callback takes its time.
    const auto held = [](std::shared_ptr<Gate> g) {
        return std::shared_ptr<void>(nullptr, [g](void*) {
            g->entered.store(true);
            g->opened.wait();
        });
    };
    const auto wait_for = [](const std::atomic<bool>& flag) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (!flag.load() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return flag.load();
    };
    auto worker0 = std::make_shared<Gate>(), worker33 = std::make_shared<Gate>();
    auto release_a = std::make_shared<Gate>(), release_b = std::make_shared<Gate>();
    const auto holding = [](std::shared_ptr<Gate> g) {
        return [g] { g->entered.store(true); g->opened.wait(); };
    };
    Peer::enqueue(*ctx, holding(worker0));                                  // job 0
    bool ok = wait_for(worker0->entered);
    {
        std::shared_ptr<void> owned = held(release_a);
        Peer::enqueue(*ctx, [owned] {});                                    // job 1
    }
    for (size_t i = 1; i < half; ++i) Peer::enqueue(*ctx, [] {});           // jobs 2..32
    auto returned = std::make_shared<std::atomic<bool>>(false);
    std::thread flusher([ctx, returned] {
        ctx->flush();
        returned->store(true);
    });
    while (Peer::flushWaiters(*ctx) == 0) std::this_thread::yield();
    std::thread a([&] {
        Peer::enqueue(*ctx, holding(worker33));                             // job 33
        {
            std::shared_ptr<void> owned = held(release_b);
            Peer::enqueue(*ctx, [owned] {});                                // job 34
        }
        for (size_t i = 2; i < half + 1; ++i) Peer::enqueue(*ctx, [] {});   // jobs 35..65
    });
    ok = ok && wait_for(release_a->entered);        // A sheds 1..32 and waits in a release
    worker0->open.set_value();
    ok = ok && wait_for(worker33->entered);         // the worker is in job 33
    std::thread b([&] {
        for (size_t i = 0; i < half + 1; ++i) Peer::enqueue(*ctx, [] {});   // jobs 66..98
    });
    ok = ok && wait_for(release_b->entered);        // B sheds 34..65 and waits in a release
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool early = returned->load();            // A's batch starts below the target
    release_a->open.set_value();
    const bool in_time = wait_for(*returned);       // B's batch does not
    release_b->open.set_value();
    worker33->open.set_value();
    a.join();
    b.join();
    if (!returned->load()) {
        flusher.detach();
        SONDE_CHECK(!"flush did not return");
    }
    flusher.join();
    delete ctx;
    SONDE_CHECK(ok);
    SONDE_CHECK(cap == 64);
    SONDE_CHECK(!early);
    SONDE_CHECK(in_time);
    return true;
}

// The destructor stores its stop request under the queue lock. The worker
// tests the request under that lock before it waits; a store between the
// test and the wait is missed, and the join in the destructor then never
// returns (seen as a hang of about one destroy in 100,000). While this test
// holds the lock, a destructor that takes it cannot have stored anything.
SONDE_TEST(destroy_stores_its_stop_request_under_the_queue_lock) {
    using Peer = sonde::ContextTestPeer;
    for (int round = 0; round < 3; ++round) {
        sonde::Config cfg;
        cfg.use_worker_thread = true;
        auto* ctx = new sonde::Context(cfg);
        bool stopped = false;
        std::thread destroyer;
        {
            std::lock_guard<std::mutex> hold(Peer::queueMutex(*ctx));
            destroyer = std::thread([ctx] { delete ctx; });
            std::this_thread::sleep_for(std::chrono::milliseconds(60));
            // The object is still whole: its worker cannot leave its wait, or
            // reach it, without the lock held here, so the join has not
            // returned.
            stopped = Peer::stopRequested(*ctx);
        }
        destroyer.join();
        SONDE_CHECK(!stopped);
    }
    return true;
}

SONDE_TEST(native_clip_count_matches_ieee_float_predicate) {
    const float samples[] = {0.f, -0.f, 0.98999995f, -0.98999995f, 0.99f, -0.99f,
        1.f, -1.f, std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    SONDE_CHECK(sonde_count_clipped_floats(samples, 11) == 6);
    SONDE_CHECK(sonde_count_clipped_floats(samples, 0) == 0);
    SONDE_CHECK(sonde_count_clipped_floats(nullptr, 11) == 0);
    return true;
}

int main() { return runAll(); }
