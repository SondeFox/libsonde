// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// End-to-end pipeline test: build a synthetic RS41 frame, modulate it to FM
// audio, push it through Pipeline::pushFMAudio, and verify telemetry is
// emitted via the callback.

#include "test_harness.h"
#include "rs41_frame_builder.h"
#include "pipeline.h"

#include <atomic>

using namespace sonde::test;
using sonde::Pipeline;
using sonde::Telemetry;

SONDE_TEST(pipeline_decodes_modulated_rs41_frame_from_fm_audio) {
    RS41Input in;
    in.serial = "E2900042";
    in.frame_counter = 1234;
    in.lat_deg = 48.137;
    in.lon_deg = 11.575;
    in.alt_meters = 31200.0;

    uint8_t frame[sonde::rs41::kNDataLen];
    buildRS41Frame(in, frame);

    auto audio = modulateRS41ToAudio(frame, /*sr=*/48000.0, /*baud=*/4800.0);

    Pipeline pipe;
    std::atomic<int> received{0};
    Telemetry got{};
    pipe.setTelemetryCallback([&](const Telemetry& t) {
        got = t;
        received.fetch_add(1);
    });

    pipe.pushFMAudio(audio.data(), audio.size(), 48000.0);

    // Exactly one emission per frame: catches both a decode regression (0)
    // and a duplicate-demod-path regression (2).
    SONDE_CHECK(received.load() == 1);
    SONDE_CHECK(got.type == sonde::Type::RS41);
    SONDE_CHECK(got.serial == in.serial);
    SONDE_CHECK_NEAR(got.latitude_deg, in.lat_deg, 1e-4);
    SONDE_CHECK_NEAR(got.longitude_deg, in.lon_deg, 1e-4);
    SONDE_CHECK_NEAR(got.altitude_meters, in.alt_meters, 1.0);
    return true;
}

int main() {
    return runAll();
}
