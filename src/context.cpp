// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "context.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <sonde.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <utility>

namespace sonde {

namespace {
// Two targets closer than this are "the same frequency" for chain reuse.
// Matches the pipeline's kMinMixOffsetHz: below it a retune is a no-op anyway.
constexpr double kSameTargetHz = 1.0;
} // namespace

// One parallel decode chain: an independent Pipeline (channelizer NCO-tuned
// to its own target within the shared pushed passband) plus the lock
// bookkeeping the policy layer reads. Counters are atomics because the
// worker thread writes them while scanChains() reads from the app thread.
struct Context::Chain {
    std::unique_ptr<Pipeline> pipeline;
    std::atomic<double>   target_hz{0.0};
    std::atomic<bool>     ever_locked{false};
    std::atomic<uint64_t> frames_decoded{0};
    std::atomic<uint64_t> samples_since_valid{0};
    std::atomic<double>   last_rate{0.0};   // input rate last offered (for s)
};

std::shared_ptr<Context::Chain> Context::makeChain(double hz) {
    auto ch = std::make_shared<Chain>();
    ch->target_hz.store(hz, std::memory_order_relaxed);
    ch->pipeline = std::make_unique<Pipeline>();
    ch->pipeline->setCenterFrequency(hz);
    ch->pipeline->setChannelBandwidthHz(channel_bw_hz_);
    ch->pipeline->setDemodRateHz(demod_rate_hz_);
    ch->pipeline->setIqDcNotch(iq_dc_notch_);
    // Honor the config decoder gates: enable_all turns everything on;
    // otherwise only individually-enabled types (currently RS41) may emit.
    // An explicit sonde_set_decoders() choice overrides both.
    if (decoders_set_) {
        ch->pipeline->setDecodersEnabled(decoders_rs41_, decoders_others_,
                                         decoders_afsk_);
        ch->pipeline->setAmateurEnabled(decoders_horus_, decoders_rtty_);
    } else {
        ch->pipeline->setDecodersEnabled(config_.enable_rs41 || config_.enable_all_decoders,
                                         config_.enable_all_decoders);
    }

    ch->pipeline->setHorusPayloadIds(horus_ids_);

    // Wire pipeline callbacks into the chain bookkeeping + target store +
    // event sink. `raw` stays valid for the callback's lifetime: the callback
    // only fires inside raw->pipeline->push*(), and whoever pushes holds a
    // shared_ptr to the chain for the duration of the call.
    Chain* raw = ch.get();
    ch->pipeline->setTelemetryCallback([this, raw](const Telemetry& t) {
        if (t.crc_ok) {
            raw->ever_locked.store(true, std::memory_order_relaxed);
            raw->frames_decoded.fetch_add(1, std::memory_order_relaxed);
            raw->samples_since_valid.store(0, std::memory_order_relaxed);
        }
        bool is_new;
        std::string retired;   // provisional id adopted by this frame's serial
        {
            std::lock_guard<std::mutex> lk(targets_mu_);
            is_new = targets_.update(t, &retired);
        }
        (void)is_new;
        stats_.frames_crc_ok += t.crc_ok ? 1 : 0;
        // targets_mu_ is a leaf lock: both emissions below happen OUTSIDE it.
        if (sink_) {
            // Report an identity adoption BEFORE the telemetry that caused it,
            // so a host keying state by serial migrates the old id first and
            // then extends it with this frame -- never briefly holding two
            // tracks for one balloon.
            if (!retired.empty()) {
                CEvent r{};
                r.type = static_cast<int>(SONDE_EVENT_TARGET_RENAMED);
                r.telemetry = &t;              // carries the REAL serial
                r.previous_serial = retired;
                sink_(r);
            }
            // Fan the telemetry out to the C event callback. This is the RAW
            // frame telemetry: TargetStore substitutes the provisional id into
            // its own copy only, so a not-yet-named sonde reaches the sink with
            // an empty serial and the upload path correctly drops it.
            CEvent e{};
            e.type = static_cast<int>(SONDE_EVENT_TELEMETRY);
            e.telemetry = &t;
            sink_(e);
        }
    });
    ch->pipeline->setStatsCallback([this](const DecoderStats& s) {
        stats_.dropped_samples += s.dropped_samples;
        stats_.frequency_error_hz = s.frequency_error_hz;
        // s.snr_db is vestigial — nothing computes it, so this copies its
        // 0.0 default between structs (see types.h). Kept so the stats
        // event's shape stays stable; do not read meaning into it.
        stats_.snr_db = s.snr_db;
    });
    return ch;
}

std::vector<std::shared_ptr<Context::Chain>> Context::chainSnapshot() const {
    std::lock_guard<std::mutex> lk(chains_mu_);
    return chains_;
}

Context::Context(const Config& cfg)
    : config_(cfg), use_worker_(cfg.use_worker_thread) {
    // Single legacy chain on the configured center frequency: with exactly
    // one target the behavior matches a one-pipeline context.
    chains_.push_back(makeChain(config_.center_frequency_hz));

    if (use_worker_) {
        worker_ = std::thread([this] { workerLoop(); });
    }
}

Context::~Context() {
    {
        // Under the queue mutex: the worker tests stop_ under it before it
        // waits, so a store between that test and the wait would be missed
        // and the join below would never return.
        std::lock_guard<std::mutex> lk(queue_mu_);
        stop_.store(true);
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}

void Context::workerLoop() {
    while (true) {
        std::function<void()> job;
        {
            std::unique_lock<std::mutex> lk(queue_mu_);
            // The job of the last round is over, and destroyed (with what it
            // owned: a retained input the worker ran has been released by
            // now). Jobs the overrun policy shed are destroyed by the thread
            // whose push shed them, in enqueueBounded; a flush waits for
            // that separately (shed_batches_).
            if (running_ != kNoJob) {
                running_ = kNoJob;
                if (flush_waiters_ > 0) flush_cv_.notify_all();
            }
            queue_cv_.wait(lk, [this] { return stop_.load() || !work_.empty(); });
            if (stop_.load() && work_.empty()) return;
            job = std::move(work_.front());
            work_.pop();
            running_ = taken_++;
        }
        job();
    }
}

void Context::enqueueBounded(std::function<void()> job) {
    // Deferred input may own foreign-runtime pins. Release shed jobs only
    // after queue_mu_ is unlocked, so release callbacks cannot run under it.
    std::vector<std::function<void()>> shed_jobs;
    // Runs last, with queue_mu_ released: destroys the shed jobs (the release
    // callbacks of retained inputs run here, on the pushing thread) and only
    // then counts the batch as over for a waiting flush. Until then the
    // batch is "being shed": its jobs have left the queue, but a retained
    // input among them may still be held, and a flush that returned now
    // would let its caller free a buffer whose release has yet to come.
    struct ShedDone {
        Context* self;
        std::vector<std::function<void()>>* jobs;
        ShedBatch batch;
        bool pending = false;
        // Under queue_mu_: this batch starts at job `first` and is listed.
        void begin(uint64_t first) {
            batch.first = first;
            batch.next = self->shed_batches_;
            if (batch.next) batch.next->prev = &batch;
            self->shed_batches_ = &batch;
            pending = true;
        }
        ~ShedDone() {
            if (!pending) return;
            jobs->clear();
            bool wake = false;
            {
                std::lock_guard<std::mutex> lk(self->queue_mu_);
                if (batch.prev) batch.prev->next = batch.next;
                else self->shed_batches_ = batch.next;
                if (batch.next) batch.next->prev = batch.prev;
                wake = self->flush_waiters_ > 0;
            }
            if (wake) self->flush_cv_.notify_all();
        }
    } shed_done{this, &shed_jobs, {}, false};
    {
        std::lock_guard<std::mutex> lk(queue_mu_);
        // Backpressure: if the worker is behind, shed instead of letting
        // work_ grow unbounded (which OOM-crashed the app).
        if (work_.size() >= kMaxQueue) {
            // Shed HALF the backlog as ONE contiguous gap. Dropping one oldest
            // block per push spreads a gap into every frame period (an RS41
            // frame spans ~25 blocks), so a steady few-percent CPU deficit
            // corrupts essentially every frame and decode collapses to zero
            // while the waterfall stays perfect. One bulk gap every few seconds
            // costs only the frames it overlaps.
            const size_t shed = work_.size() / 2;
            shed_jobs.reserve(shed);
            for (size_t i = 0; i < shed; ++i) {
                shed_jobs.push_back(std::move(work_.front()));
                work_.pop();
            }
            dropped_overrun_.fetch_add(shed, std::memory_order_relaxed);
            // The shed jobs have left the queue; they are past for a
            // waiting flush once ShedDone has destroyed them. Until then
            // the batch is listed with the number of its first job.
            shed_done.begin(taken_);
            taken_ += shed;
        }
        work_.emplace(std::move(job));
        ++queued_;
    }
    queue_cv_.notify_one();
}

uint64_t Context::queueOverruns() const {
    return dropped_overrun_.load(std::memory_order_relaxed);
}

void Context::processIQ(const float* iq, const int16_t* iq16, size_t count,
                        double sr, double cf) {
    const bool scan_mode = scan_mode_.load(std::memory_order_relaxed);
    for (const auto& ch : chainSnapshot()) {
        // Staleness clock FIRST, unconditionally: samples_since_valid is the
        // scheduler's only timeout signal (ScanPolicy releases a tracker once
        // seconds_since_valid crosses its quiet threshold). Signal time
        // passes for a chain whether or not this block covers its target —
        // a chain whose target is outside the pushed passband is hearing
        // NOTHING, which is exactly what "stale" means. Counting only
        // samples actually offered (the previous behavior) froze the clock
        // while a chain was parked out of band, so it reported stale-fresh
        // seconds_since_valid and looked recently-heard forever.
        ch->samples_since_valid.fetch_add(count, std::memory_order_relaxed);
        ch->last_rate.store(sr, std::memory_order_relaxed);
        if (scan_mode && cf > 0.0 && sr > 0.0) {
            // A target beyond the pushed passband's Nyquist cannot be
            // synthesized from this block: skip the DSP entirely — no CPU
            // spent, no demod state disturbed. Legacy (non-scan) mode keeps
            // the pipeline's own fallback of decoding the passband center
            // instead.
            const double target = ch->target_hz.load(std::memory_order_relaxed);
            if (std::abs(target - cf) > sr * 0.5) continue;
        }
        if (iq16 != nullptr) {
            ch->pipeline->pushIQInt16(iq16, count, sr, cf);
        } else {
            ch->pipeline->pushIQFloat(reinterpret_cast<const Complex*>(iq),
                                      count, sr, cf);
        }
    }
}

void Context::pushIQFloat(const float* iq, size_t count, double sr, double cf) {
    if (use_worker_) {
        // Copy the IQ block onto the worker queue (capture thread is free to
        // return immediately; the worker owns the buffer from here on).
        auto buf = std::make_shared<std::vector<float>>(iq, iq + count * 2);
        enqueueBounded([this, buf, count, sr, cf]() {
            processIQFloat(buf->data(), count, sr, cf);
        });
    } else {
        processIQFloat(iq, count, sr, cf);
    }
}

void Context::pushIQRetained(std::shared_ptr<const float> iq, size_t count, double sr, double cf) {
    if (use_worker_) {
        enqueueBounded([this, iq = std::move(iq), count, sr, cf]() {
            processIQFloat(iq.get(), count, sr, cf);
        });
    } else {
        processIQFloat(iq.get(), count, sr, cf);
    }
}

void Context::pushIQInt16(const int16_t* iq, size_t count, double sr, double cf) {
#if SONDE_EMBEDDED
    // Embedded profile: every chain's channelizer reads the int16 block
    // itself (integer front end), so nothing is converted or copied here on
    // the synchronous path.
    if (!use_worker_) {
        processIQ(nullptr, iq, count, sr, cf);
        return;
    }
    {
        auto raw = std::make_shared<std::vector<int16_t>>(iq, iq + count * 2);
        enqueueBounded([this, raw, count, sr, cf]() {
            processIQ(nullptr, raw->data(), count, sr, cf);
        });
        return;
    }
#endif
    // Convert to float ONCE here — with N chains, converting inside each
    // pipeline would multiply the int16 -> float pass by N.
    auto buf = std::make_shared<std::vector<float>>(count * 2);
    const float scale = 1.0f / 32768.0f;
    for (size_t i = 0; i < count * 2; ++i) {
        (*buf)[i] = static_cast<float>(iq[i]) * scale;
    }
    if (use_worker_) {
        enqueueBounded([this, buf, count, sr, cf]() {
            processIQFloat(buf->data(), count, sr, cf);
        });
    } else {
        processIQFloat(buf->data(), count, sr, cf);
    }
}

void Context::pushFMAudio(const float* samples, size_t count, double sr) {
    if (use_worker_) {
        auto buf = std::make_shared<std::vector<float>>(samples, samples + count);
        enqueueBounded([this, buf, sr]() {
            auto chains = chainSnapshot();
            if (chains.empty()) return;
            // Replay path: one demodulated channel, one (primary) chain.
            chains.front()->pipeline->pushFMAudio(buf->data(), buf->size(), sr);
        });
    } else {
        auto chains = chainSnapshot();
        if (chains.empty()) return;
        chains.front()->pipeline->pushFMAudio(samples, count, sr);
    }
}

void Context::pushRadioSymbols(RadioSymbols&& in) {
    if (use_worker_) {
        auto job = std::make_shared<RadioSymbols>(std::move(in));
        enqueueBounded([this, job]() {
            auto chains = chainSnapshot();
            if (chains.empty()) return;
            chains.front()->pipeline->pushRadioSymbols(*job);
        });
    } else {
        auto chains = chainSnapshot();
        if (chains.empty()) return;
        chains.front()->pipeline->pushRadioSymbols(in);
    }
}

void Context::setFrequency(double hz) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    if (chains_.empty()) {
        chains_.push_back(makeChain(hz));
        return;
    }
    // Legacy single-target control: retune the primary chain in place. The
    // pipeline detects the listen-frequency change on its next block and
    // resets both its demod state AND the decoders' cross-frame state (DFM
    // serial accumulator, RS41 calibration) — see Pipeline::pushIQFloat. The
    // lock-counter reset below uses the same 1 Hz threshold as that decode
    // reset (kSameTargetHz == the pipeline's kMinMixOffsetHz), so a chain
    // can never keep a serial while reporting itself retuned/unlocked.
    auto& ch = chains_.front();
    if (std::abs(ch->target_hz.load(std::memory_order_relaxed) - hz) >= kSameTargetHz) {
        ch->ever_locked.store(false, std::memory_order_relaxed);
        ch->frames_decoded.store(0, std::memory_order_relaxed);
        ch->samples_since_valid.store(0, std::memory_order_relaxed);
    }
    ch->target_hz.store(hz, std::memory_order_relaxed);
    ch->pipeline->setCenterFrequency(hz);
}

void Context::setChannelBandwidth(double hz) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    channel_bw_hz_ = hz;                    // inherited by future chains
    for (auto& ch : chains_) ch->pipeline->setChannelBandwidthHz(hz);
}

int Context::setHorusPayloadIds(const char* text, size_t len) {
    // The table object lives as long as the context and is shared by every
    // chain; only its contents change (under its own lock).
    return horus_ids_->set(text, len);
}

void Context::setDecoders(bool rs41, bool others, bool afsk, bool horus, bool rtty) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    // Future chains (makeChain) use the same explicit gates.
    decoders_set_ = true;
    decoders_rs41_ = rs41;
    decoders_others_ = others;
    decoders_afsk_ = afsk;
    decoders_horus_ = horus;
    decoders_rtty_ = rtty;
    for (auto& ch : chains_) {
        ch->pipeline->requestDecoders(rs41, others, afsk, horus, rtty);
    }
}

void Context::setDemodRate(double hz) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    demod_rate_hz_ = hz;
    for (auto& ch : chains_) ch->pipeline->setDemodRateHz(hz);
}

void Context::setIqDcNotch(bool on) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    iq_dc_notch_ = on;
    for (auto& ch : chains_) ch->pipeline->setIqDcNotch(on);
}

void Context::setScanPlan(const ScanPlan& plan) {
    std::lock_guard<std::mutex> lk(chains_mu_);
    if (chains_.empty()) return;
    // Band sweeps are a single-chain (legacy) feature: the sweep retunes one
    // pipeline. Multi-chain hosts drive setScanTargets instead.
    chains_.front()->pipeline->setScanPlan(plan); // internally synchronized
}

int Context::setScanTargets(const double* freqs_hz, size_t n) {
    if (n > kMaxScanChains) return -1;
    if (n > 0 && freqs_hz == nullptr) return -1;

    std::lock_guard<std::mutex> lk(chains_mu_);
    // chains_ is not touched until the new list is complete: building a
    // chain allocates, and a failure there must leave the old set as it was
    // (this function then changes nothing; the C boundary reports -1).
    std::vector<std::shared_ptr<Chain>> next;
    next.reserve(n);
    std::vector<char> claimed(chains_.size(), 0);
    for (size_t i = 0; i < n; ++i) {
        const double f = freqs_hz[i];
        std::shared_ptr<Chain> ch;
        // Reuse the existing chain for an unchanged target: its channelizer,
        // clock-recovery and frame state carry over, so a locked chain is
        // never reset by a retarget that keeps its frequency.
        for (size_t k = 0; k < chains_.size(); ++k) {
            const auto& old = chains_[k];
            if (!claimed[k] && std::abs(old->target_hz.load(std::memory_order_relaxed) - f)
                                   < kSameTargetHz) {
                ch = old;              // claim it (a duplicate f gets a fresh one)
                claimed[k] = 1;
                break;
            }
        }
        if (!ch) ch = makeChain(f);
        next.push_back(std::move(ch));
    }
    // Dropped chains: any still referenced by an in-flight block finish that
    // block on the worker's snapshot, then free. New pushes never see them.
    chains_ = std::move(next);
    scan_mode_.store(true, std::memory_order_relaxed);
    return 0;
}

std::vector<Context::ChainState> Context::scanChains() const {
    std::lock_guard<std::mutex> lk(chains_mu_);
    std::vector<ChainState> out;
    out.reserve(chains_.size());
    for (const auto& ch : chains_) {
        ChainState s;
        s.target_hz           = ch->target_hz.load(std::memory_order_relaxed);
        s.ever_locked         = ch->ever_locked.load(std::memory_order_relaxed);
        s.frames_decoded      = ch->frames_decoded.load(std::memory_order_relaxed);
        s.samples_since_valid = ch->samples_since_valid.load(std::memory_order_relaxed);
        const double rate     = ch->last_rate.load(std::memory_order_relaxed);
        s.seconds_since_valid = (rate > 0.0)
            ? static_cast<double>(s.samples_since_valid) / rate : 0.0;
        out.push_back(s);
    }
    return out;
}

void Context::setEventCallback(EventSink cb) { sink_ = std::move(cb); }

void Context::flush() {
    if (!use_worker_) return;
    // Everything queued before this moment has a number below `target`. It is
    // past when the front of the queue has moved beyond it, the worker is
    // not still running one of those jobs, and no pushing thread is still
    // destroying a batch it shed that starts below `target`. A batch that
    // starts at or above it holds only input pushed after this call, and is
    // not waited for. Nothing is put into the queue for
    // this: a marker job could be shed with the backlog when another thread
    // overruns the queue, and the caller would then wait for ever.
    std::unique_lock<std::mutex> lk(queue_mu_);
    const uint64_t target = queued_;
    ++flush_waiters_;
    flush_cv_.wait(lk, [&] {
        if (taken_ < target || (running_ != kNoJob && running_ < target)) return false;
        for (const ShedBatch* b = shed_batches_; b; b = b->next) {
            if (b->first < target) return false;
        }
        return true;
    });
    --flush_waiters_;
}

} // namespace sonde
