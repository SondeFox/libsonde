// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// IQ-path regression test: modulate a synthetic RS41 frame to complex float IQ
// (the Airspy-style input), push it through Pipeline::pushIQFloat, and verify
// telemetry is recovered. Exercises the FM-demod -> RS41 demod path that the
// Airspy stream feeds.

#include "test_harness.h"
#include "rs41_frame_builder.h"
#include "pipeline.h"

#include <complex>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

using namespace sonde::test;
using sonde::Pipeline;
using sonde::Telemetry;
using sonde::Complex;

// Modulate a whitened frame into complex float IQ at the given sample rate.
// Each bit is a constant-frequency tone at +/- dev; phase-continuous (the FM
// demod recovers the bit sign from the instantaneous frequency).
static std::vector<float> modulateToIQ(const uint8_t frame[sonde::rs41::kNDataLen],
                                       double sampleRate = 48000.0,
                                       double baud = 4800.0,
                                       double devHz = 2400.0) {
    const double dt = 1.0 / sampleRate;
    const int spb = std::max(1, static_cast<int>(std::round(sampleRate / baud)));
    std::vector<float> out;
    out.reserve(static_cast<size_t>(sonde::rs41::kNDataLen) * 8u * spb * 2u);
    double phase = 0.0;
    double w = 0.0;
    for (int i = 0; i < sonde::rs41::kNDataLen * 8; ++i) {
        uint8_t bit = (frame[i / 8] >> (i % 8)) & 1;
        double f = bit ? devHz : -devHz; // radians/sec equivalent via 2*pi*f
        w = 2.0 * M_PI * f;
        for (int s = 0; s < spb; ++s) {
            phase += w * dt;
            out.push_back(static_cast<float>(std::cos(phase)));
            out.push_back(static_cast<float>(std::sin(phase)));
        }
    }
    // Short carrier tail so the demod's final symbol window closes inside the
    // buffer (a real transmitter keeps radiating past the frame end).
    for (int s = 0; s < 4 * spb; ++s) {
        phase += w * dt;
        out.push_back(static_cast<float>(std::cos(phase)));
        out.push_back(static_cast<float>(std::sin(phase)));
    }
    return out;
}

SONDE_TEST(iq_path_decodes_modulated_rs41_frame) {
    sonde::test::RS41Input in;
    in.serial = "I9876543";
    in.frame_counter = 1234;
    in.lat_deg = 40.4;
    in.lon_deg = -3.7;
    in.alt_meters = 22000.0;

    uint8_t frame[sonde::rs41::kNDataLen];
    sonde::test::buildRS41Frame(in, frame);
    auto iq = modulateToIQ(frame, 48000.0, 4800.0, /*devHz=*/2400.0);

    Pipeline pipe;
    std::atomic<int> received{0};
    Telemetry got{};
    pipe.setTelemetryCallback([&](const Telemetry& t) { got = t; received.fetch_add(1); });

    pipe.pushIQFloat(reinterpret_cast<const Complex*>(iq.data()), iq.size() / 2, 48000.0, 403.5e6);

    // Exactly one emission per frame: catches both a decode regression (0)
    // and a duplicate-demod-path regression (2).
    SONDE_CHECK(received.load() == 1);
    SONDE_CHECK(got.serial == in.serial);
    SONDE_CHECK_NEAR(got.latitude_deg, in.lat_deg, 1e-4);
    SONDE_CHECK_NEAR(got.longitude_deg, in.lon_deg, 1e-4);
    return true;
}

int main() { return runAll(); }
