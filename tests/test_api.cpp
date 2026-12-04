// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// libsonde API smoke tests. Verifies the C ABI lifecycle:
// create/destroy, defaults, push IQ + FM audio without crashing, and the
// synchronous-worker flush returns. Decoder-correctness tests land in
// test_rs41.cpp.

#include "test_harness.h"
#include "rs41_frame_builder.h"

#include <sonde.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace sonde::test;

SONDE_TEST(api_defaults_set_sensible_values) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    SONDE_CHECK(cfg.use_worker_thread == 1);
    SONDE_CHECK(cfg.enable_rs41 == 1);
    SONDE_CHECK(cfg.sample_format == SONDE_SAMPLE_FLOAT32_IQ);
    SONDE_CHECK_NEAR(cfg.input_sample_rate, 3.0e6, 1.0);
    return true;
}

SONDE_TEST(api_create_destroy_roundtrip) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(api_push_iq_does_not_crash_synchronous) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);

    // Push a small block of zeros; should be a no-op but must not crash.
    std::vector<float> iq(2 * 1024, 0.0f);
    int rc = sonde_push_iq(ctx, iq.data(), 1024, 48000.0, 403.5e6);
    SONDE_CHECK(rc == 0);

    // Reject null/empty.
    SONDE_CHECK(sonde_push_iq(ctx, nullptr, 0, 48000.0, 403.5e6) == -1);

    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(api_push_fm_audio_does_not_crash) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);

    std::vector<float> audio(4096, 0.0f);
    SONDE_CHECK(sonde_push_fm_audio(ctx, audio.data(), audio.size(), 48000.0) == 0);
    SONDE_CHECK(sonde_push_fm_audio(ctx, nullptr, 0, 48000.0) == -1);

    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(api_worker_flush_returns) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);

    std::vector<float> iq(2 * 512, 0.0f);
    SONDE_CHECK(sonde_push_iq(ctx, iq.data(), 512, 3.0e6, 403.5e6) == 0);
    SONDE_CHECK(sonde_flush(ctx) == 0);

    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(api_destroy_waits_for_in_flight_callback) {
    struct CallbackGate {
        std::mutex mutex;
        std::condition_variable changed;
        bool entered = false;
        bool release = false;
        int callbacks = 0;
    } gate;

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);
    sonde_set_event_callback(
        ctx,
        [](const sonde_event* event, void* user) {
            if (!event || event->type != SONDE_EVENT_TELEMETRY) return;
            auto* callback_gate = static_cast<CallbackGate*>(user);
            std::unique_lock<std::mutex> lock(callback_gate->mutex);
            ++callback_gate->callbacks;
            callback_gate->entered = true;
            callback_gate->changed.notify_all();
            if (callback_gate->callbacks == 1) {
                callback_gate->changed.wait(lock, [&] { return callback_gate->release; });
            }
        },
        &gate);

    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(RS41Input{}, frame);
    const auto audio = modulateRS41ToAudio(frame);
    SONDE_CHECK(sonde_push_fm_audio(ctx, audio.data(), audio.size(), 48000.0) == 0);
    bool callback_entered = false;
    {
        std::unique_lock<std::mutex> lock(gate.mutex);
        callback_entered = gate.changed.wait_for(
            lock, std::chrono::seconds(5), [&] { return gate.entered; });
        if (!callback_entered) gate.release = true;
    }
    if (!callback_entered) {
        gate.changed.notify_all();
        sonde_context_destroy(ctx);
        SONDE_CHECK(callback_entered);
    }

    // The worker is still inside the first callback, so this second frame is
    // queued. Destruction must drain both the in-flight and queued callbacks.
    SONDE_CHECK(sonde_push_fm_audio(ctx, audio.data(), audio.size(), 48000.0) == 0);

    std::atomic<bool> destroy_finished{false};
    std::thread destroyer([&] {
        sonde_context_destroy(ctx);
        destroy_finished.store(true);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const bool destroy_waited = !destroy_finished.load();
    {
        std::lock_guard<std::mutex> lock(gate.mutex);
        gate.release = true;
    }
    gate.changed.notify_all();
    destroyer.join();
    int callback_count = 0;
    {
        std::lock_guard<std::mutex> lock(gate.mutex);
        callback_count = gate.callbacks;
    }
    SONDE_CHECK(destroy_waited);
    SONDE_CHECK(destroy_finished.load());
    SONDE_CHECK(callback_count >= 2);
    return true;
}

SONDE_TEST(api_set_frequency_and_targets_empty) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(sonde_set_frequency(ctx, 401.0e6) == 0);

    sonde_target_info info[4];
    SONDE_CHECK(sonde_get_active_targets(ctx, info, 4) == 0);

    sonde_scan_plan plan{};
    plan.mode = SONDE_SCAN_BAND;
    plan.start_hz = 400e6; plan.stop_hz = 406e6; plan.step_hz = 0.5e6; plan.dwell_ms = 200;
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == 0);

    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(api_scan_plan_rejects_invalid_input) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    sonde_context ctx = sonde_context_create(&cfg);
    SONDE_CHECK(ctx != nullptr);

    SONDE_CHECK(sonde_set_scan_plan(ctx, nullptr) == -1);

    sonde_scan_plan plan{};
    plan.mode = SONDE_SCAN_BAND;
    plan.start_hz = 406e6; plan.stop_hz = 400e6;   // stop < start
    plan.step_hz = 0.5e6;  plan.dwell_ms = 200;
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);

    plan.start_hz = 400e6; plan.stop_hz = 406e6;
    plan.step_hz = 0.0;                            // no step
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);

    plan.step_hz = 0.5e6; plan.dwell_ms = 0.0;     // no dwell
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);

    plan.dwell_ms = 200;                           // now valid
    SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == 0);

    sonde_scan_plan manual{};
    manual.mode = SONDE_SCAN_MANUAL;               // MANUAL needs no band
    SONDE_CHECK(sonde_set_scan_plan(ctx, &manual) == 0);

    sonde_context_destroy(ctx);
    return true;
}

int main() {
    return runAll();
}
