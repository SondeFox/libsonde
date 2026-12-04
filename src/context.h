// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// libsonde context: owns the DSP pipeline, the worker thread, the target
// store, and the event callback. Exposed to the C ABI via sonde_context.

#ifndef SONDE_CONTEXT_H
#define SONDE_CONTEXT_H

#include "amateur_lanes.h"
#include "types.h"
#include "target_store.h"

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

namespace sonde {

struct Config {
    bool   use_worker_thread = true;
    double input_sample_rate = 0.0;
    double center_frequency_hz = 403e6;
    bool   enable_all_decoders = false;
    bool   enable_rs41 = true;
};

// Lightweight internal event wrapper for the C++ -> C boundary. Mirrors the
// SONDE_EVENT_* kinds in sonde.h.
struct CEvent {
    int type = 0;                 // sonde_event_type
    const Telemetry* telemetry = nullptr;
    const ChaseState* chase = nullptr;
    DecoderStats stats{};
    // TARGET_RENAMED only: the retired provisional id. Held by value -- events
    // are per-frame (a few per second), so the allocation is free next to the
    // decode, and it cannot dangle the way a borrowed pointer could.
    std::string previous_serial;
};
typedef std::function<void(const CEvent&)> EventSink;

class Pipeline;       // forward (DSP chain)

class Context {
public:
    // Hard cap on simultaneous decode chains (== SONDE_MAX_SCAN_CHAINS).
    // Each chain pays the full channelizer front-end cost at the input rate:
    // ~13% of one phone core per chain at 6 MSPS, so 6 is already heavy.
    static constexpr size_t kMaxScanChains = 6;

    // Per-chain state snapshot for the policy layer (see scanChains()).
    struct ChainState {
        double   target_hz = 0.0;
        bool     ever_locked = false;      // >= 1 CRC-valid frame ever
        uint64_t frames_decoded = 0;       // CRC-valid frames from this chain
        uint64_t samples_since_valid = 0;  // signal time since last valid
                                           // (counts out-of-passband blocks
                                           // too — see processIQFloat)
        double   seconds_since_valid = 0;  // same, in signal-time seconds
    };

    explicit Context(const Config& cfg);
    ~Context();

    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;

    // --- input (called from capture/replay thread) ---
    void pushIQFloat(const float* iq, size_t count, double sr, double cf);
    // Retains immutable interleaved samples until processing or queue shedding.
    void pushIQRetained(std::shared_ptr<const float> iq, size_t count, double sr, double cf);
    void pushIQInt16(const int16_t* iq, size_t count, double sr, double cf);
    void pushFMAudio(const float* samples, size_t count, double sr);
    // Packet-radio frame (sonde_push_radio_symbols; additive): primary chain
    // only, like the FM audio replay path.
    void pushRadioSymbols(RadioSymbols&& in);

    // --- control ---
    void setFrequency(double hz);
    void setChannelBandwidth(double hz);   // channel-select filter total BW
    // Decoder families for every chain, current and future (thread-safe;
    // applied on each chain's next block).
    void setDecoders(bool rs41, bool others, bool afsk = false,
                     bool horus = false, bool rtty = false);
    // Horus V1 / V2 payload-ID assignments for every chain ("id,callsign"
    // lines). Returns the number of assignments, 0 after clearing, -1 for a
    // list that was refused (the previous one stays).
    int setHorusPayloadIds(const char* text, size_t len);
    // Embedded-profile demodulator rate hint (48000 / 96000; 0 = default).
    void setDemodRate(double hz);
    // In-channel IQ DC notch for every chain, current and future (honoured
    // by the embedded profile only).
    void setIqDcNotch(bool on);
    void setScanPlan(const ScanPlan& plan);
    void setEventCallback(EventSink cb);

    // Replace the active set of decode frequencies (n <= kMaxScanChains).
    // A frequency that already has a chain KEEPS that chain — its filter,
    // clock-recovery and frame state survive, so a locked chain is never
    // torn down by a retarget that leaves its frequency in the set. Dropped
    // frequencies destroy their chains; new ones get fresh chains. Returns
    // 0 on success, -1 on invalid input (n > cap, or NULL freqs with n > 0).
    int setScanTargets(const double* freqs_hz, size_t n);

    // Snapshot of every chain's state, in target order.
    std::vector<ChainState> scanChains() const;

    // Block until every job queued before this call has been run by the
    // worker or shed by the overrun policy. Jobs queued by other threads
    // while it waits are not waited for, and cannot make it wait for ever.
    void flush();

    // Build a C event snapshot (for the ABI to copy out). TargetStore is not
    // internally synchronized: every access to targets_ must hold targets_mu_
    // (the worker's telemetry callback mutates it concurrently). targets_mu_
    // is a leaf lock — never call sink_ or take queue_mu_ while holding it.
    // snapshot() returns deep copies, so nothing escapes the lock scope.
    std::vector<Telemetry> snapshotTargets() const {
        std::lock_guard<std::mutex> lk(targets_mu_);
        return targets_.snapshot();
    }

    const DecoderStats& stats() const { return stats_; }

    // Total jobs shed by the worker-queue overrun backpressure since this
    // context was created (monotonic; see enqueueBounded). Surfaced through
    // the C ABI so the host can tell "decode fell silent because the CPU
    // can't keep up" apart from "no signal".
    uint64_t queueOverruns() const;

private:
    struct Chain;  // one decode chain: Pipeline + per-chain lock bookkeeping
    // Test-only seam (tests/test_queue_policy.cpp): grants the queue-policy
    // unit test direct access to enqueueBounded/work_ so the shed math is
    // verifiable deterministically, without a live worker racing the check.
    friend struct ContextTestPeer;

    void workerLoop();
    void emitStats();
    // Push a job onto [work_] but keep the queue <= kMaxQueue by shedding
    // HALF the backlog as one contiguous gap when full (backpressure; see
    // the policy note in enqueueBounded). Caller must NOT hold queue_mu_.
    void enqueueBounded(std::function<void()> job);

    // Build a fresh chain tuned to `hz`, wired into targets_/sink_.
    std::shared_ptr<Chain> makeChain(double hz);
    // Fan one float-IQ block out to every chain (worker thread, or the caller
    // thread when use_worker_ is off). Chains whose target is outside the
    // pushed passband are skipped (no CPU spent, no state disturbed).
    // One of iq / iq16 is non-null (iq16: embedded profile's int16 path).
    void processIQ(const float* iq, const int16_t* iq16, size_t count, double sr, double cf);
    void processIQFloat(const float* iq, size_t count, double sr, double cf) {
        processIQ(iq, nullptr, count, sr, cf);
    }
    // Snapshot the chain list (chains_mu_ held only for the copy, so a
    // concurrent retarget never blocks behind a block's worth of DSP).
    std::vector<std::shared_ptr<Chain>> chainSnapshot() const;

    Config config_;

    // --- worker thread ---
    std::thread worker_;
    std::mutex  queue_mu_;
    std::condition_variable queue_cv_;
    std::queue<std::function<void()>> work_;
    std::atomic<bool> stop_{false};
    bool use_worker_;

    // flush() bookkeeping, all under queue_mu_. Jobs are numbered in the
    // order they are queued: queued_ is the number the next one gets, taken_
    // counts those that have left the front of the queue (handed to the
    // worker, or shed by enqueueBounded), and running_ is the number of the
    // job the worker is running now. A flush waits for a count, not for a
    // job of its own in the queue: a job can be shed, a count cannot.
    static constexpr uint64_t kNoJob = ~uint64_t{0};
    uint64_t queued_ = 0;
    uint64_t taken_ = 0;
    uint64_t running_ = kNoJob;
    int flush_waiters_ = 0;
    // The batches of shed jobs that the threads which shed them have not
    // destroyed yet: one node per batch, on the stack of the pushing thread
    // (enqueueBounded), linked here for as long as the batch lives. `first`
    // is the number of the batch's first job. A flush waits while any of
    // them starts below its target, and for no other.
    struct ShedBatch {
        uint64_t first = 0;
        ShedBatch* prev = nullptr;
        ShedBatch* next = nullptr;
    };
    ShedBatch* shed_batches_ = nullptr;
    std::condition_variable flush_cv_;

    // Bounded queue: when the worker can't keep up (decode slower than ingest,
    // app backgrounded/throttled, or the SDR unplugged while the loop still
    // feeds stale buffers), we shed HALF the backlog as ONE contiguous gap
    // rather than grow without bound (std::bad_alloc -> SIGABRT). Shedding
    // one oldest block per push spreads a small gap into every frame period
    // under a steady CPU deficit, corrupting essentially every frame; one
    // bulk gap every few seconds costs only the frames it overlaps.
    static constexpr size_t kMaxQueue = 64;
    std::atomic<size_t> dropped_overrun_{0};

    // --- decode chains ---
    // chains_mu_ guards only the VECTOR (replace/copy). The DSP runs on a
    // snapshot outside the lock; a chain dropped mid-block finishes that
    // block on the worker's shared_ptr and is then freed. Per-chain counters
    // are atomics so scanChains() can read them from any thread.
    mutable std::mutex chains_mu_;
    std::vector<std::shared_ptr<Chain>> chains_;
    double channel_bw_hz_ = 48000.0;       // applied to newly created chains
    double demod_rate_hz_ = 0.0;           // applied to newly created chains
    bool iq_dc_notch_ = true;              // applied to newly created chains
    bool decoders_set_ = false;            // sonde_set_decoders() was called
    bool decoders_rs41_ = true;
    bool decoders_others_ = false;
    bool decoders_afsk_ = false;           // AFSK lanes: sonde_set_decoders only
    bool decoders_horus_ = false;          // Amateur lanes: sonde_set_decoders only
    bool decoders_rtty_ = false;
    std::shared_ptr<HorusPayloadIdTable> horus_ids_ =
        std::make_shared<HorusPayloadIdTable>();
    // Until setScanTargets is first called, the single legacy chain keeps
    // today's behavior exactly: an out-of-passband target falls back to
    // decoding the passband center (Pipeline's clamp) instead of skipping.
    std::atomic<bool> scan_mode_{false};

    TargetStore targets_;
    mutable std::mutex targets_mu_;
    DecoderStats stats_{};

    // --- event sink ---
    EventSink sink_;
};

} // namespace sonde

#endif // SONDE_CONTEXT_H
