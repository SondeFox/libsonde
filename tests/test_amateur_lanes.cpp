// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Unit tests of the Horus
// Binary and openSTRATOkit RTTY lanes through the interfaces a host uses: the
// gate bits of sonde_set_decoders, the appended sonde_telemetry fields, the
// payload-ID table, the target store and hostile input. Frame-for-frame
// equivalence with the Kotlin decoders is test_amateur_equivalence.cpp; the
// signals here are that file's scenarios (testdata/golden/amateur).

#include "test_harness.h"
#include "amateur_signal.h"

#include "amateur_demod.h"
#include "amateur_lanes.h"
#include "numeric_profile.h"

#include <sonde.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

using namespace sonde::test;
using amateur_signal::Scenario;
using Complex = std::complex<float>;

namespace {

const amateur_signal::Vectors& vectors() {
    static const amateur_signal::Vectors all = [] {
        amateur_signal::Vectors v;
        if (!amateur_signal::load(
                std::string(SONDE_GOLDEN_DIR) + "/amateur/amateur_equivalence.tsv", v)) {
            v = amateur_signal::Vectors();
        }
        return v;
    }();
    return all;
}

const Scenario* scenario(const char* name) {
    for (const Scenario& s : vectors().scenarios) {
        if (s.name == name) return &s;
    }
    return nullptr;
}

// A scenario's payloads keyed at 96 kS/s without noise.
std::vector<Complex> signal96k(const Scenario& s) {
    return amateur_signal::generate(96000, s.baud_milli, s.tones_milli_hz,
                                    amateur_signal::levels(s), s.amp_milli, 0, s.seed);
}

struct ApiEvents {
    std::vector<sonde_telemetry> amateur;
    int other = 0, renamed = 0;
    std::string previous;
};

void onApiEvent(const sonde_event* e, void* user) {
    auto* ev = static_cast<ApiEvents*>(user);
    if (e->type == SONDE_EVENT_TARGET_RENAMED) {
        ++ev->renamed;
        if (e->previous_serial) ev->previous = e->previous_serial;
        return;
    }
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry& t = *e->telemetry;
    if (t.type == SONDE_TYPE_HORUS_V1 || t.type == SONDE_TYPE_HORUS_V2 ||
        t.type == SONDE_TYPE_HORUS_V3 || t.type == SONDE_TYPE_OPENSTRATOKIT) {
        ev->amateur.push_back(t);
    } else {
        ++ev->other;
    }
}

sonde_context openContext(ApiEvents& ev) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = 0;
    cfg.center_frequency_hz = 434.2e6;
    cfg.enable_all_decoders = 1;
    sonde_context ctx = sonde_context_create(&cfg);
    sonde_set_event_callback(ctx, onApiEvent, &ev);
    return ctx;
}

void push(sonde_context ctx, const std::vector<Complex>& iq, double rate = 96000.0) {
    for (size_t off = 0; off < iq.size(); off += 8192) {
        const size_t n = std::min<size_t>(8192, iq.size() - off);
        sonde_push_iq(ctx, reinterpret_cast<const float*>(iq.data() + off), n, rate, 434.2e6);
    }
}

} // namespace

// The C ABI grew at its end only.
SONDE_TEST(abi_additions_are_appended) {
    SONDE_CHECK(SONDE_TYPE_DFM == 14 && SONDE_TYPE_SRSC50 == 17);
    SONDE_CHECK(SONDE_TYPE_HORUS_V1 == 18 && SONDE_TYPE_HORUS_V2 == 19 &&
                SONDE_TYPE_HORUS_V3 == 20 && SONDE_TYPE_OPENSTRATOKIT == 21);
    SONDE_CHECK(SONDE_DECODERS_FSK == 1 && SONDE_DECODERS_AFSK == 2 &&
                SONDE_DECODERS_HORUS == 4 && SONDE_DECODERS_RTTY == 8);
    SONDE_CHECK(offsetof(sonde_telemetry, payload_callsign) >
                offsetof(sonde_telemetry, raw_channel_count));
    SONDE_CHECK(offsetof(sonde_telemetry, payload_id) > offsetof(sonde_telemetry, payload_callsign));
    SONDE_CHECK(offsetof(sonde_telemetry, time_of_day_seconds) >
                offsetof(sonde_telemetry, baud_rate));
    SONDE_CHECK(sizeof(static_cast<sonde_telemetry*>(nullptr)->payload_callsign) == 65);
    SONDE_CHECK(sonde_set_horus_payload_ids(nullptr, "1,A", 3) == -1);
    return true;
}

// Off by default, off under enable_all_decoders, off under the FSK and AFSK
// bits; each lane answers to its own bit only.
SONDE_TEST(lanes_answer_only_to_their_own_bit) {
    const Scenario* h = scenario("horus_v1_8k");
    const Scenario* r = scenario("rtty_clean_24k");
    SONDE_CHECK(h != nullptr && r != nullptr);
    const std::vector<Complex> horus = signal96k(*h), rtty = signal96k(*r);
    struct Case { bool set; int others; size_t want_horus, want_rtty; };
    const Case cases[] = {
        {false, 0, 0, 0},
        {true, SONDE_DECODERS_FSK | SONDE_DECODERS_AFSK, 0, 0},
        {true, SONDE_DECODERS_HORUS, h->telemetry.size(), 0},
        {true, SONDE_DECODERS_RTTY, 0, r->telemetry.size()},
        {true, SONDE_DECODERS_FSK | SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY,
         h->telemetry.size(), r->telemetry.size()},
    };
    for (const Case& c : cases) {
        ApiEvents on_horus, on_rtty;
        sonde_context a = openContext(on_horus);
        if (c.set) sonde_set_decoders(a, 1, c.others);
        push(a, horus);
        sonde_context_destroy(a);
        sonde_context b = openContext(on_rtty);
        if (c.set) sonde_set_decoders(b, 1, c.others);
        push(b, rtty);
        sonde_context_destroy(b);
        if (on_horus.amateur.size() != c.want_horus || on_rtty.amateur.size() != c.want_rtty) {
            std::fprintf(stderr, "  others=%d set=%d: %zu Horus, %zu RTTY frames\n", c.others,
                         c.set, on_horus.amateur.size(), on_rtty.amateur.size());
            return false;
        }
        SONDE_CHECK(on_horus.other == 0 && on_rtty.other == 0);
    }
    // Switching a lane off again on a running context stops it.
    ApiEvents ev;
    sonde_context ctx = openContext(ev);
    sonde_set_decoders(ctx, 1, SONDE_DECODERS_HORUS);
    push(ctx, horus);
    const size_t before = ev.amateur.size();
    sonde_set_decoders(ctx, 1, SONDE_DECODERS_FSK);
    push(ctx, horus);
    sonde_context_destroy(ctx);
    SONDE_CHECK(before == h->telemetry.size() && ev.amateur.size() == before);
    return true;
}

// What an uploader reads: the appended fields, for every identity shape.
SONDE_TEST(c_api_carries_the_amateur_fields) {
    const Scenario* h = scenario("horus_mixed_24k");
    const Scenario* r = scenario("rtty_clean_24k");
    SONDE_CHECK(h != nullptr && r != nullptr);
    ApiEvents ev;
    sonde_context ctx = openContext(ev);
    sonde_set_decoders(ctx, 0, SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY);
    const std::string& ids = vectors().registry;
    SONDE_CHECK(sonde_set_horus_payload_ids(ctx, ids.data(), ids.size()) == 2);
    // A refused list changes nothing.
    SONDE_CHECK(sonde_set_horus_payload_ids(ctx, "300,OTHER\n300,TWICE", 19) == -1);
    push(ctx, signal96k(*h));
    SONDE_CHECK(ev.amateur.size() == 7);
    const sonde_telemetry& v1 = ev.amateur[0];
    SONDE_CHECK(v1.type == SONDE_TYPE_HORUS_V1 && std::string(v1.serial) == "9A4AM-4FSK");
    SONDE_CHECK(std::string(v1.payload_callsign) == "9A4AM-4FSK" && v1.payload_id == 58);
    SONDE_CHECK(v1.baud_rate == 100 && v1.time_of_day_seconds == 18 * 3600 + 58 * 60 + 28);
    SONDE_CHECK(std::string(v1.subtype) == "V1" && v1.serial_confirmed == 1 && v1.crc_ok == 1);
    SONDE_CHECK(std::string(v1.raw_frame_hex).size() == 44 && v1.position_epoch_complete == 1);
    SONDE_CHECK(std::isnan(v1.heading_deg) && std::isnan(v1.climb_rate_mps) &&
                std::isnan(v1.humidity_pct));
    SONDE_CHECK_NEAR(v1.frequency_hz, 434.2e6, 1.0);
    const sonde_telemetry& named = ev.amateur[1];
    SONDE_CHECK(named.type == SONDE_TYPE_HORUS_V2 && named.payload_id == 300);
    SONDE_CHECK(std::string(named.payload_callsign) == "TEST-V2" &&
                std::string(named.serial) == "TEST-V2");
    // An unassigned ID stays numeric and has no payload callsign.
    const sonde_telemetry& numeric = ev.amateur[2];
    SONDE_CHECK(numeric.type == SONDE_TYPE_HORUS_V2 && numeric.payload_id == 777);
    SONDE_CHECK(std::string(numeric.serial) == "HORUSV2-777" && numeric.payload_callsign[0] == '\0');
    // A callsign longer than the serial field: whole in payload_callsign.
    const sonde_telemetry& longer = ev.amateur[3];
    SONDE_CHECK(std::string(longer.payload_callsign) == "LONG-CALLSIGN/EXAMPLE_0001");
    SONDE_CHECK(std::string(longer.serial) == "LONG-CALLSIGN/E" && longer.payload_id == 61);
    const sonde_telemetry& v3 = ev.amateur[4];
    SONDE_CHECK(v3.type == SONDE_TYPE_HORUS_V3 && v3.payload_id == -1);
    SONDE_CHECK(std::string(v3.payload_callsign) == "H3-TEST/1" && v3.baud_rate == 100);
    SONDE_CHECK(std::string(v3.raw_frame_hex).size() == 64);

    // Clearing the table leaves only the built-in assignment.
    SONDE_CHECK(sonde_set_horus_payload_ids(ctx, nullptr, 0) == 0);
    ev.amateur.clear();
    push(ctx, signal96k(*h));
    SONDE_CHECK(ev.amateur.size() == 7);
    SONDE_CHECK(std::string(ev.amateur[0].payload_callsign) == "9A4AM-4FSK");
    SONDE_CHECK(std::string(ev.amateur[1].serial) == "HORUSV2-300" &&
                ev.amateur[1].payload_callsign[0] == '\0');

    sonde_context_destroy(ctx);

    // A fresh context for the RTTY signal: on this one the tone-pair search
    // is still holding two of the Horus tones (540 Hz apart, inside its
    // +-90 Hz shift tolerance) and keeps them for four seconds, exactly as
    // the Kotlin receiver would.
    ev.amateur.clear();
    ctx = openContext(ev);
    sonde_set_decoders(ctx, 0, SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY);
    push(ctx, signal96k(*r));
    SONDE_CHECK(ev.amateur.size() == 3);
    const sonde_telemetry& kit = ev.amateur[0];
    SONDE_CHECK(kit.type == SONDE_TYPE_OPENSTRATOKIT && std::string(kit.serial) == "TEST1");
    SONDE_CHECK(std::string(kit.payload_callsign) == "TEST1" && kit.payload_id == -1);
    SONDE_CHECK(kit.baud_rate == 300 && kit.time_of_day_seconds == 18 * 3600 + 58 * 60 + 29);
    SONDE_CHECK(kit.frame_counter == 42 && kit.sats == 9 && std::isnan(kit.speed_mps));
    std::string sentence;
    for (const uint8_t b : amateur_signal::unhex(kit.raw_frame_hex)) sentence.push_back(static_cast<char>(b));
    SONDE_CHECK(sentence == r->payloads[0]);
    sonde_context_destroy(ctx);
    return true;
}

// HorusLane drops the numeric placeholder once the table names the ID.
SONDE_TEST(naming_a_payload_id_retires_its_placeholder_target) {
    const Scenario* h = scenario("horus_mixed_24k");
    SONDE_CHECK(h != nullptr);
    Scenario one = *h;
    one.payloads = {h->payloads[2]};   // V2, ID 777
    const std::vector<Complex> iq = signal96k(one);
    ApiEvents ev;
    sonde_context ctx = openContext(ev);
    sonde_set_decoders(ctx, 0, SONDE_DECODERS_HORUS);
    push(ctx, iq);
    SONDE_CHECK(ev.amateur.size() == 1 && std::string(ev.amateur[0].serial) == "HORUSV2-777");
    SONDE_CHECK(sonde_set_horus_payload_ids(ctx, "777,NAMED-7\n", 12) == 1);
    push(ctx, iq);
    SONDE_CHECK(ev.amateur.size() == 2 && std::string(ev.amateur[1].serial) == "NAMED-7");
    SONDE_CHECK(ev.renamed == 1 && ev.previous == "HORUSV2-777");
    sonde_target_info targets[8];
    const int n = sonde_get_active_targets(ctx, targets, 8);
    SONDE_CHECK(n == 1 && std::string(targets[0].serial) == "NAMED-7");
    sonde_context_destroy(ctx);
    return true;
}

SONDE_TEST(time_of_day_is_dated_from_the_nearest_day) {
    const int64_t noon = 1785153600000LL;   // 2026-07-27T12:00:00Z
    const int64_t day = 86400000LL;
    int64_t utc = 0;
    SONDE_CHECK(sonde::nearestHorusUtcDay(12, 0, 5, noon, &utc) && utc == noon + 5000);
    // Just after midnight, a time of day just before it belongs to yesterday.
    const int64_t midnight = noon + day / 2;
    SONDE_CHECK(sonde::nearestHorusUtcDay(23, 59, 58, midnight + 3000, &utc) &&
                utc == midnight - 2000);
    SONDE_CHECK(sonde::nearestHorusUtcDay(0, 0, 2, midnight - 3000, &utc) && utc == midnight + 2000);
    // Exactly twelve hours either way: the earlier day (minBy keeps the first).
    SONDE_CHECK(sonde::nearestHorusUtcDay(0, 0, 0, noon, &utc) && utc == noon - day / 2);
    SONDE_CHECK(!sonde::nearestHorusUtcDay(-1, 0, 0, noon, &utc));
    SONDE_CHECK(!sonde::nearestHorusUtcDay(24, 0, 0, noon, &utc));
    SONDE_CHECK(!sonde::nearestHorusUtcDay(12, 60, 0, noon, &utc));
    // An unset embedded clock (1970) dates nothing.
    SONDE_CHECK(!sonde::nearestHorusUtcDay(12, 0, 0, 946684799999LL, &utc));
    SONDE_CHECK(sonde::nearestHorusUtcDay(12, 0, 0, 946684800000LL, &utc));

    // Through the lane: with a clock before 2000 the frame is still emitted,
    // undated, and keeps its transmitted time of day.
    const Scenario* h = scenario("horus_v1_8k");
    SONDE_CHECK(h != nullptr);
    std::vector<sonde::Telemetry> got;
    sonde::AmateurLanes lanes(true, false);
    lanes.setWallClock([] { return int64_t{5000}; });
    lanes.setTelemetryCallback([&got](const sonde::Telemetry& t) { got.push_back(t); });
    const std::vector<Complex> iq = amateur_signal::generate(*h);
    lanes.pushChannelIq(iq.data(), iq.size(), h->rate);
    SONDE_CHECK(got.size() == 4 && got[0].timestamp_utc_ms == 0);
    SONDE_CHECK(got[0].time_of_day_seconds == 18 * 3600 + 58 * 60 + 28);
    return true;
}

// Nothing a receiver can be handed may crash it or produce a frame, and a
// real signal still decodes afterwards.
SONDE_TEST(receivers_survive_hostile_input) {
    const Scenario* h = scenario("horus_v1_8k");
    const Scenario* r = scenario("rtty_clean_24k");
    SONDE_CHECK(h != nullptr && r != nullptr);
    size_t frames = 0;
    sonde::AmateurLanes lanes(true, true);
    lanes.setTelemetryCallback([&frames](const sonde::Telemetry&) { ++frames; });
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const float big = std::numeric_limits<float>::max();
    uint32_t lcg = 12345;
    auto next = [&lcg] { lcg = lcg * 1664525u + 1013904223u; return lcg; };
    // Rates too: outside the Kotlin pipelines' own range (finite, 2 kHz to
    // Int.MAX_VALUE) a push is ignored, and nothing is derived from the rate.
    const double no_rate = std::numeric_limits<double>::quiet_NaN();
    const double any_rate = std::numeric_limits<double>::infinity();
    for (double rate : {24000.0, 8000.0, 50000.0, 96000.0, 2000.0, 1999.0, 0.0, -1.0, 1e9,
                        2147483647.0, 2147483648.0, 1e300, any_rate, -any_rate, no_rate}) {
        std::vector<Complex> junk(30000);
        for (size_t i = 0; i < junk.size(); ++i) {
            const uint32_t v = next();
            float re = static_cast<float>(static_cast<int32_t>(v)) / 2147483648.0f;
            float im = static_cast<float>(static_cast<int32_t>(next())) / 2147483648.0f;
            switch ((v >> 8) % 61) {
                case 0: re = nan; break;
                case 1: im = inf; break;
                case 2: re = -inf; im = nan; break;
                case 3: re = big; im = -big; break;
                case 4: re = im = 0.0f; break;
                default: break;
            }
            junk[i] = Complex(re, im);
        }
        lanes.pushChannelIq(junk.data(), junk.size(), rate);
        lanes.pushChannelIq(junk.data(), 0, rate);
        lanes.pushChannelIq(nullptr, 100, rate);
    }
    SONDE_CHECK(frames == 0);
    const std::vector<Complex> horus = amateur_signal::generate(*h);
    lanes.pushChannelIq(horus.data(), horus.size(), h->rate);
    SONDE_CHECK(frames == h->telemetry.size());
    const std::vector<Complex> rtty = amateur_signal::generate(*r);
    lanes.pushChannelIq(rtty.data(), rtty.size(), r->rate);
    SONDE_CHECK(frames == h->telemetry.size() + r->telemetry.size());
    return true;
}

// RttyPipeline's own robustness case: a crossing in the first samples and
// arbitrary soft input never index outside the framer's history.
SONDE_TEST(uart_framer_takes_arbitrary_soft_input) {
    sonde::amateur::RttyReceiver::UartFramer framer;
    framer.configure(80.0, 7);
    uint32_t lcg = 99;
    int characters = 0, value = 0;
    for (int i = 0; i < 400000; ++i) {
        lcg = lcg * 1664525u + 1013904223u;
        sonde::amateur::Real soft =
            static_cast<sonde::amateur::Real>(static_cast<int32_t>(lcg)) / 2147483648.0f;
        if (i < 3) soft = i == 0 ? 1 : -1;
        if (i % 50000 == 49999) framer.reset();
        if (framer.push(soft, &value)) {
            ++characters;
            SONDE_CHECK(value == sonde::amateur::RttyReceiver::kFramingError ||
                        (value >= 0 && value < 128));
        }
    }
    SONDE_CHECK(characters > 0);
    // A clean character: idle mark, start, 'U' (1010101, LSB first), stops.
    framer.reset();
    std::vector<int> bits(40, 1);
    bits.push_back(0);
    for (int b = 0; b < 7; ++b) bits.push_back(('U' >> b) & 1);
    bits.insert(bits.end(), 30, 1);
    int got = -2;
    // The soft bit of a one-bit integrator: a ramp between levels.
    double level = 1.0;
    for (int bit : bits) {
        for (int k = 0; k < 80; ++k) {
            level += ((bit ? 1.0 : -1.0) - level) > 0 ? 2.0 / 80 : -2.0 / 80;
            level = level > 1.0 ? 1.0 : (level < -1.0 ? -1.0 : level);
            if (framer.push(static_cast<sonde::amateur::Real>(level), &value)) got = value;
        }
    }
    SONDE_CHECK(got == 'U');
    return true;
}

// The boxcars' group mean is the IEEE quotient sum / count whichever way it
// is taken: by the exact reciprocal for a power of two, by a product and two
// fused corrections for the embedded profile's float sums at small counts
// (amateur_demod.h, correctedQuotient), by a division otherwise. For every
// count the receivers can use that takes the correction, every float
// significand; then every exponent, both signs, and the values the range test
// sends to the division.
SONDE_TEST(group_mean_is_the_quotient) {
    using Mean = sonde::amateur::GroupMean<float>;
    auto same = [](float a, float b) {
        if (a != a || b != b) return (a != a) && (b != b);
        return std::memcmp(&a, &b, sizeof a) == 0;        // the zeros' signs too
    };
    auto fromBits = [](uint32_t bits) { float v; std::memcpy(&v, &bits, sizeof v); return v; };
    int corrected = 0;
    for (int count = 1; count <= 100; ++count) {
        Mean mean;
        mean.configure(count);
        const bool power_of_two = (count & (count - 1)) == 0;
        SONDE_CHECK((mean.by == Mean::By::Reciprocal) == power_of_two);
#if SONDE_EMBEDDED
        SONDE_CHECK((mean.by == Mean::By::Correction) ==
                    (!power_of_two && count <= sonde::amateur::kMaxCorrectedDivisor));
#else
        SONDE_CHECK(mean.by != Mean::By::Correction);
#endif
        // volatile: the quotient the compiler would otherwise fold or
        // strength-reduce is the one being compared against.
        volatile float divisor = static_cast<float>(count);
        if (mean.by == Mean::By::Correction) {
            ++corrected;
            for (uint32_t significand = 0; significand < (1u << 23); ++significand) {
                const float sum = fromBits(0x3F800000u | significand);       // [1, 2)
                if (!same(mean.mean(sum), sum / divisor)) {
                    std::fprintf(stderr, "  count %d, significand %x\n", count,
                                 static_cast<unsigned>(significand));
                    SONDE_CHECK(false);
                }
            }
        }
        uint32_t lcg = 12345u + static_cast<uint32_t>(count);
        for (uint32_t exponent = 0; exponent < 256; ++exponent) {
            for (int k = 0; k < 600; ++k) {
                lcg = lcg * 1664525u + 1013904223u;
                uint32_t significand = lcg >> 9;
                if (k == 0) significand = 0;
                if (k == 1) significand = 0x7FFFFFu;
                if (k == 2) significand = 1;
                for (uint32_t sign : {0u, 0x80000000u}) {
                    const float sum = fromBits(sign | (exponent << 23) | significand);
                    SONDE_CHECK(same(mean.mean(sum), sum / divisor));
                }
            }
        }
    }
#if SONDE_EMBEDDED
    SONDE_CHECK(corrected == 57);       // 3..64 without its five powers of two
#else
    SONDE_CHECK(corrected == 0);
#endif
    // The double sums of the reference profile's Horus boxcar never take it.
    sonde::amateur::GroupMean<double> wide;
    wide.configure(6);
    SONDE_CHECK(wide.by == sonde::amateur::GroupMean<double>::By::Division);
    SONDE_CHECK(wide.mean(1.0) == 1.0 / 6.0);
    wide.configure(8);
    SONDE_CHECK(wide.by == sonde::amateur::GroupMean<double>::By::Reciprocal && wide.mean(3.0) == 0.375);
    return true;
}

// The locators' transform against the Kotlin's loops as they are written
// there (and were here): blocks outside, the twiddle stepped inside each,
// every product formed. The library steps the twiddle once per position,
// does two stages per pass and does not multiply by the unit twiddle
// (amateur_demod.cpp, butterflies), which may change the sign of a zero and
// nothing else: so the values compare equal and the power spectrum, which is
// all the locators take, is the same to the bit.
SONDE_TEST(transform_is_the_kotlin_transform) {
    using sonde::amateur::Real;
    const double kPi = 3.141592653589793;
    auto kotlin = [kPi](std::vector<Real>& re, std::vector<Real>& im) {
        const int size = static_cast<int>(re.size());
        int j = 0;
        for (int i = 1; i < size; ++i) {
            int bit = size / 2;
            while (j & bit) { j ^= bit; bit >>= 1; }
            j ^= bit;
            if (i < j) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
        }
        for (int length = 2; length <= size; length *= 2) {
            const Real sr = static_cast<Real>(std::cos(-2 * kPi / length));
            const Real si = static_cast<Real>(std::sin(-2 * kPi / length));
            for (int base = 0; base < size; base += length) {
                Real wr = 1, wi = 0;
                for (int k = 0; k < length / 2; ++k) {
                    const int a = base + k, b = a + length / 2;
                    const Real tr = wr * re[b] - wi * im[b];
                    const Real ti = wr * im[b] + wi * re[b];
                    re[b] = re[a] - tr; im[b] = im[a] - ti;
                    re[a] += tr; im[a] += ti;
                    const Real next = wr * sr - wi * si;
                    wi = wr * si + wi * sr;
                    wr = next;
                }
            }
        }
    };
    uint32_t lcg = 2024;
    auto next = [&lcg]() {
        lcg = lcg * 1664525u + 1013904223u;
        return static_cast<Real>(static_cast<int32_t>(lcg)) / static_cast<Real>(2147483648.0);
    };
    for (int size : {2, 4, 8, 256, 512, 1024, 2048, 4096, 8192}) {
        for (int kind = 0; kind < 6; ++kind) {
            std::vector<Real> re(static_cast<size_t>(size)), im(re.size());
            for (size_t i = 0; i < re.size(); ++i) {
                switch (kind) {
                    case 0: re[i] = next(); im[i] = next(); break;
                    case 1: re[i] = next() * static_cast<Real>(1e-18); im[i] = next() * static_cast<Real>(1e18); break;
                    case 2: re[i] = (i % 7 == 0) ? next() : 0; im[i] = (i % 5 == 0) ? -next() : 0; break;
                    case 3: re[i] = 0; im[i] = static_cast<Real>(-0.0); break;     // silence, both zeros
                    case 4: re[i] = static_cast<Real>(0.25); im[i] = static_cast<Real>(-0.25); break;   // DC only
                    default: re[i] = next() * static_cast<Real>(SONDE_EMBEDDED ? 1e37 : 1e306);     // overflows
                             im[i] = next() * static_cast<Real>(SONDE_EMBEDDED ? 1e37 : 1e306); break;
                }
            }
            std::vector<Real> want_re = re, want_im = im;
            kotlin(want_re, want_im);
            sonde::amateur::detail::transformForTest(re.data(), im.data(), size);
            Real total = 0, want_total = 0;
            for (size_t i = 0; i < re.size(); ++i) {
                const Real power = re[i] * re[i] + im[i] * im[i];
                const Real want = want_re[i] * want_re[i] + want_im[i] * want_im[i];
                total += power;
                want_total += want;
                if (kind == 5) continue;       // not finite: only that both are rejected
                SONDE_CHECK(re[i] == want_re[i] && im[i] == want_im[i]);
                SONDE_CHECK(std::memcmp(&power, &want, sizeof power) == 0);
            }
            // What the locators test before they use a spectrum.
            SONDE_CHECK(std::isfinite(total) == std::isfinite(want_total));
            if (kind == 5) SONDE_CHECK(!std::isfinite(total));
        }
    }
    return true;
}

// A crossing that follows an infinite soft bit has no time (inf / inf). The
// Kotlin framer's comparisons with that NaN are all false, so it decides at
// the next sample, where its probes are all NaN and read as the character 0.
// Both profiles do the same, and convert no number that has no value (the
// sanitizer build is what shows that). The receiver's own soft bits are
// within -1..1 or NaN, never infinite: this is a caller's input.
SONDE_TEST(uart_framer_takes_infinite_soft_bits) {
    using sonde::amateur::Real;
    using Framer = sonde::amateur::RttyReceiver::UartFramer;
    const Real inf = std::numeric_limits<Real>::infinity();
    {
        Framer framer;
        framer.configure(80.0, 7);
        const Real soft[] = {0.5f, 0.5f, inf, -0.5f, 0.25f, 0.9f, inf, -inf, 0.9f, 0.9f};
        int at = 0;
        for (Real value : soft) {
            int character = -9;
            const bool got = framer.push(value, &character);
            // The sample after each of the two crossings.
            SONDE_CHECK(got == (at == 4 || at == 8));
            if (got) SONDE_CHECK(character == 0);
            ++at;
        }
    }
    // Noise with an infinity or a NaN every third sample or so.
    Framer framer;
    framer.configure(80.0, 7);
    uint32_t lcg = 80;
    uint64_t hash = 1469598103934665603ULL;     // FNV-1a over (sample, character + 1)
    int characters = 0, zeros = 0;
    for (int i = 0; i < 300000; ++i) {
        lcg = lcg * 1664525u + 1013904223u;
        double soft = static_cast<double>(static_cast<int32_t>(lcg)) / 2147483648.0;
        switch ((lcg >> 8) % 9u) {
            case 0: soft = std::numeric_limits<double>::infinity(); break;
            case 1: soft = -std::numeric_limits<double>::infinity(); break;
            case 2: soft = std::numeric_limits<double>::quiet_NaN(); break;
            default: break;
        }
        if (i % 40009 == 40008) framer.reset();
        int character = -9;
        if (!framer.push(static_cast<Real>(soft), &character)) continue;
        SONDE_CHECK(character == sonde::amateur::RttyReceiver::kFramingError ||
                    (character >= 0 && character < 128));
        ++characters;
        if (character == 0) ++zeros;
        hash = (hash ^ static_cast<uint64_t>(i)) * 1099511628211ULL;
        hash = (hash ^ static_cast<uint64_t>(character + 1)) * 1099511628211ULL;
    }
    // 190 characters are 0 in both profiles: 179 decided at the sample after
    // such a crossing, 11 at an ordinary one whose probes met an infinity.
    SONDE_CHECK(zeros == 190);
#if !SONDE_EMBEDDED
    // What the Kotlin UartFramer (RttyPipeline) gives for this sequence:
    // 431 characters at the same samples. Pinned from a run of the Kotlin.
    SONDE_CHECK(characters == 431);
    SONDE_CHECK(hash == 0xba7b22da1cb3fdefULL);
#else
    // Single precision: two characters more, none missing, and the same
    // character at every such crossing.
    SONDE_CHECK(characters == 433);
    SONDE_CHECK(hash == 0x38dbf9e2dcd34d57ULL);
#endif
    return true;
}

#if SONDE_EMBEDDED
// The embedded framer's decision search probes the soft bits inline; the
// general routine it replaced is still there for input the inline probe does
// not take (not finite). Both give the same characters at the same samples,
// on noise, on bit-like input and on hostile input.
SONDE_TEST(uart_framer_inline_probes_change_nothing) {
    for (double samples_per_bit : {83.33333333333333, 80.0, 16.666666666666668, 120.0, 4.0}) {
        for (int kind = 0; kind < 4; ++kind) {
            sonde::amateur::RttyReceiver::UartFramer inline_probes, general;
            inline_probes.configure(samples_per_bit, 7);
            general.configure(samples_per_bit, 7);
            general.setInlineProbes(false);
            uint32_t lcg = 77u + static_cast<uint32_t>(kind);
            float walk = 0.5f;
            int characters = 0;
            for (int i = 0; i < 300000; ++i) {
                lcg = lcg * 1664525u + 1013904223u;
                const float uniform = static_cast<float>(static_cast<int32_t>(lcg)) / 2147483648.0f;
                float soft = uniform;
                if (kind == 1) {            // a random walk: runs of one sign
                    walk += uniform * 0.1f;
                    walk = walk > 1.0f ? 1.0f : (walk < -1.0f ? -1.0f : walk);
                    soft = walk;
                } else if (kind == 2) {     // keyed bits a little off the nominal rate, and noise
                    const long long bit = static_cast<long long>(i / samples_per_bit * 1.004);
                    soft = (((bit * 2654435761LL) >> 7) & 1 ? 0.8f : -0.8f) + uniform * 0.3f;
                } else if (kind == 3) {     // hostile values now and then
                    switch ((lcg >> 8) % 499) {
                        case 0: soft = std::numeric_limits<float>::infinity(); break;
                        case 1: soft = -std::numeric_limits<float>::infinity(); break;
                        case 2: soft = std::numeric_limits<float>::quiet_NaN(); break;
                        case 3: soft = 3.0e38f; break;
                        case 4: soft = -3.0e38f; break;
                        case 5: soft = 1.0e-42f; break;
                        default: break;
                    }
                    if (i % 40009 == 40008) { inline_probes.reset(); general.reset(); }
                }
                int a = -9, b = -9;
                const bool got_a = inline_probes.push(soft, &a);
                const bool got_b = general.push(soft, &b);
                SONDE_CHECK(got_a == got_b);
                if (got_a) {
                    ++characters;
                    SONDE_CHECK(a == b);
                }
            }
            SONDE_CHECK(characters > 0);
        }
    }
    return true;
}
#endif

int main() { return sonde::test::runAll(); }
