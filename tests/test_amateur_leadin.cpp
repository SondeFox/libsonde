// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party. Regression tests for a
// defect found on the ESP32-S3 node: a clean, strong Horus Binary signal
// decoded completely or not at all depending only on how many samples came
// before it. The signals are synthetic (tests/amateur_signal.h, invented
// payload IDs).
//
// The cause. The tone locator works on blocks of 512 samples at about 8 kHz
// (61 ms, six symbols). The block in which a transmission begins holds only
// its first few milliseconds: one or two of the four tones and the splatter
// of their onset. Against a quiet channel that splatter is far above five
// times the median, so the block passes for "four tones present", and the
// comb with the most power is then often one that sits one tone spacing
// (270 Hz) off. Three of its four tones are real, so the lock was held for
// as long as the signal lasted, and every symbol was read on the wrong
// tones. Where the transmission begins inside a block is a matter of how
// many samples precede it, nothing else.
//
// The sweeps below move the start of the signal through two locator blocks
// in steps that are no multiple of anything in the receiver.
//
// The openSTRATOkit RTTY receiver had a relative of it, rarer on the node.
// Its acquisition thresholds assume a spectrum averaged over several frames.
// In the first block after silence (exact zeros, or a DC level: a receiver
// not yet delivering) the average is one frame old, single noise bins pass
// for a tone pair, and that pair was held for as long as there was noise:
// until four seconds went by with neither bin "strong", or for good when
// one bin sat on the real mark tone. Both receivers now go on searching
// while locked and move to a clearly better comb or pair.

#include "test_harness.h"
#include "amateur_signal.h"

#include "amateur_demod.h"
#include "numeric_profile.h"
#include "pipeline.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

using namespace sonde::test;
using sonde::Telemetry;
using Complex = std::complex<float>;

namespace {

// Horus V1 (payload ID 123), V2 (4567) and V1 (124): three different frames.
const std::vector<std::string> kPackets = {
    "7B6400152D0A000028410000A24139302408ECA8F87F",
    "D7116500152D0C000028410000A24143302408ECA80000000000000000001F85",
    "7C6600152D0F000028410000A24152302408ECA80AF2",
};
const std::vector<int64_t> kTones = {-405000, -135000, 135000, 405000};
const int kAmpMilli = 300;

// SilenceThenNoise: zeros before a signal that has noise from its first
// sample; Silence and Dc precede a signal without noise.
enum class Before { Silence, Dc, Noise, SilenceThenNoise };

const char* name(Before b) {
    switch (b) {
        case Before::Silence: return "silence";
        case Before::Dc: return "a DC level";
        case Before::Noise: return "noise";
        default: return "silence, then noise";
    }
}

bool noisy(Before b) { return b == Before::Noise || b == Before::SilenceThenNoise; }

// One transmission that never pauses: a long preamble, the packets with
// preamble between them, a tail.
std::vector<int> continuousLevels() { return amateur_signal::horusLevels(kPackets, 220, 40, 60); }

// A tracker as it is on the air: per packet a short preamble, the sync and
// the frame, then the carrier off.
std::vector<int> burstLevels(int preamble_symbols, int off_symbols) {
    std::vector<int> levels;
    for (const std::string& packet : kPackets) {
        const std::vector<int> one = amateur_signal::horusLevels({packet}, preamble_symbols, 0, 2);
        levels.insert(levels.end(), one.begin(), one.end());
        levels.insert(levels.end(), static_cast<size_t>(off_symbols), -1);
    }
    return levels;
}

// `count` samples of what the receiver hears before the signal.
std::vector<Complex> leadIn(Before what, int rate, int count, int sigma_micro) {
    std::vector<Complex> iq;
    switch (what) {
        case Before::Silence:
        case Before::SilenceThenNoise:
            iq.assign(static_cast<size_t>(count), Complex(0.0f, 0.0f));
            break;
        case Before::Dc:
            // What a cu8 recording's rest level (127) is after conversion.
            iq.assign(static_cast<size_t>(count), Complex(-0.003125f, -0.003125f));
            break;
        case Before::Noise: {
            const std::vector<int> off(static_cast<size_t>(count * 100LL / rate + 1), -1);
            iq = amateur_signal::generate(rate, 100000, kTones, off, kAmpMilli, sigma_micro, 77);
            iq.resize(static_cast<size_t>(count));
            break;
        }
    }
    return iq;
}

struct Count final : sonde::amateur::HorusReceiver::Sink {
    int packets = 0;
    void onHorusTelemetry(const sonde::horus::Packet&) override { ++packets; }
};

struct Sweep {
    int cases = 0;
    int packets = 0;        // decoded, of 3 per case
    int lost_all = 0;       // cases with no packet at all
    int incomplete = 0;     // cases with fewer than 3
    double worst_tone_error_hz = 0.0;   // at the end of a case, where still locked
};

// The receiver alone, on channel IQ at `rate`, for every lead-in length from
// 0 to two locator blocks and three symbols.
Sweep sweep(int rate, const std::vector<int>& levels, int64_t offset_milli_hz, Before before,
            int sigma_micro, int step, bool follow_lock) {
    const std::vector<Complex> signal = amateur_signal::generate(
        rate, 100000, kTones, levels, kAmpMilli, noisy(before) ? sigma_micro : 0, 1,
        offset_milli_hz);
    const int decimation = static_cast<int>(std::max(1LL, sonde::amateur::roundHalfUp(rate / 8000.0)));
    const int span = 2 * sonde::amateur::HorusReceiver::kFftSize * decimation + 3 * rate / 100;
    Sweep result;
    for (int k = 0; k <= span; k += step) {
        std::vector<Complex> iq = leadIn(before, rate, k, sigma_micro);
        iq.insert(iq.end(), signal.begin(), signal.end());
        sonde::amateur::HorusReceiver receiver;
        receiver.setLockFollowing(follow_lock);
        Count count;
        for (size_t at = 0; at < iq.size(); at += 1024) {
            receiver.push(iq.data() + at, std::min<size_t>(1024, iq.size() - at), rate, count);
        }
        ++result.cases;
        result.packets += count.packets;
        if (count.packets == 0) ++result.lost_all;
        if (count.packets < 3) ++result.incomplete;
        double tone = 0.0;
        if (receiver.firstTone(&tone)) {
            const double error = std::fabs(tone - (kTones[0] + offset_milli_hz) / 1000.0);
            result.worst_tone_error_hz = std::max(result.worst_tone_error_hz, error);
        }
    }
    return result;
}

// The tone error is that of the lock a case ends with, so it is printed only
// for the transmission that never pauses.
void report(const char* what, int rate, Before before, const Sweep& s, bool tone = false) {
    std::printf("  %-30s %6d S/s after %-19s: %3d of %3d packets, %2d of %2d lead-ins "
                "incomplete",
                what, rate, name(before), s.packets, 3 * s.cases, s.incomplete, s.cases);
    if (tone) std::printf(", tone within %.1f Hz", s.worst_tone_error_hz);
    std::printf("\n");
}

} // namespace

// The reported case: one long transmission, and every packet of it.
SONDE_TEST(horus_decodes_whatever_precedes_the_signal) {
    bool ok = true;
    for (Before before :
         {Before::Silence, Before::Dc, Before::Noise, Before::SilenceThenNoise}) {
        const Sweep s = sweep(50000, continuousLevels(), 0, before, 25000, 97, true);
        report("continuous, long preamble", 50000, before, s, true);
        // 20 Hz is where an estimate is corrected; the estimates themselves
        // scatter by a few hertz more.
        ok = ok && s.cases > 70 && s.incomplete == 0 && s.worst_tone_error_hz < 30.0;
    }
    SONDE_CHECK(ok);
    return true;
}

// The same with a tracker's bursts: a 16-symbol preamble (the shortest in
// use: 0x1B four times), three seconds of nothing between packets, so the
// lock is taken afresh for each packet; other channel rates, the tones away
// from the channel centre, and a noise level some 20 dB up.
SONDE_TEST(horus_bursts_decode_whatever_precedes_them) {
    struct Case { int rate; int preamble; int64_t offset_milli_hz; int sigma_micro; int step; };
    const Case cases[] = {
        {50000, 16, 0, 25000, 97},
        {48000, 16, 700000, 25000, 89},
        {96000, 16, 1234000, 35000, 211},
        {25000, 16, -2500000, 18000, 53},
        {50000, 12, -3100000, 25000, 97},
        {50000, 32, 2500000, 250000, 97},
    };
    bool ok = true;
    for (const Case& c : cases) {
        for (Before before : {Before::Silence, Before::Noise}) {
            const Sweep s = sweep(c.rate, burstLevels(c.preamble, 300), c.offset_milli_hz, before,
                                  c.sigma_micro, c.step, true);
            const std::string what = "bursts, " + std::to_string(c.preamble) + "-symbol preamble";
            report(what.c_str(), c.rate, before, s);
            ok = ok && s.cases > 60 && s.incomplete == 0;
        }
    }
    SONDE_CHECK(ok);
    return true;
}

// That the sweeps above can fail at all: with the first lock held, as both
// this receiver and the Kotlin one first worked, the same signals lose every
// packet for a large share of the lead-ins, and lose bursts one by one.
SONDE_TEST(holding_the_first_lock_loses_these_signals) {
    const Sweep continuous = sweep(50000, continuousLevels(), 0, Before::Silence, 25000, 97, false);
    report("continuous, first lock held", 50000, Before::Silence, continuous);
    SONDE_CHECK(continuous.lost_all * 4 > continuous.cases);
    SONDE_CHECK(continuous.incomplete == continuous.lost_all);   // all or nothing
    const Sweep noisy = sweep(50000, continuousLevels(), 0, Before::Noise, 25000, 97, false);
    report("continuous, first lock held", 50000, Before::Noise, noisy);
    SONDE_CHECK(noisy.lost_all * 4 > noisy.cases);
    const Sweep bursts = sweep(50000, burstLevels(16, 300), 0, Before::Silence, 25000, 97, false);
    report("bursts, first lock held", 50000, Before::Silence, bursts);
    SONDE_CHECK(bursts.packets * 4 < 3 * 3 * bursts.cases);
    return true;
}

// Through the whole Pipeline, as a host uses it: 250 kS/s, the tones 1.5 kHz
// off the listened frequency, and the lead-ins (in input samples) with which
// the defect was first seen on the node, among others.
SONDE_TEST(pipeline_decodes_horus_whatever_precedes_the_signal) {
    const int rate = 250000;
    const std::vector<Complex> signal = amateur_signal::generate(
        rate, 100000, kTones, continuousLevels(), kAmpMilli, 50000, 1, 1500000);
    bool ok = true;
    int cases = 0;
    for (Before before : {Before::Silence, Before::Dc, Before::Noise}) {
        for (int k : {0, 999, 7001, 12345, 21876, 33333, 52357, 87351, 164628, 254572}) {
            std::vector<Complex> iq = leadIn(before, rate, k, 50000);
            iq.insert(iq.end(), signal.begin(), signal.end());
            int frames = 0;
            sonde::Pipeline pipe;
            pipe.setCenterFrequency(434000000.0);
            pipe.setChannelBandwidthHz(25000.0);
            pipe.setDecodersEnabled(false, false);
            pipe.setAmateurEnabled(true, false);
            pipe.setWallClock([] { return static_cast<int64_t>(1785153600000LL); });
            pipe.setTelemetryCallback([&frames](const Telemetry&) { ++frames; });
            for (size_t at = 0; at < iq.size(); at += 2048) {
                pipe.pushIQFloat(iq.data() + at, std::min<size_t>(2048, iq.size() - at), rate, 0.0);
            }
            ++cases;
            if (frames != 3) {
                std::fprintf(stderr, "  pipeline: %d of 3 frames after %d samples of %s\n", frames,
                             k, name(before));
                ok = false;
            }
        }
    }
    std::printf("  pipeline at %d S/s: %d lead-ins, each with all 3 frames: %s\n", rate, cases,
                ok ? "yes" : "NO");
    SONDE_CHECK(ok);
    return true;
}

// ---------------------------------------------------------------- RTTY --

namespace {

const std::vector<std::string> kSentences = {
    "$$AMGEN-1,31,06:08:50,10.500000,20.250000,12345,3.30,-20.5,40,9*133A",
    "$$AMGEN-1,32,06:08:54,10.500000,20.250000,12365,3.30,-20.5,40,9*D4B0",
};
const std::vector<int64_t> kRttyTones = {-305000, 305000};

// Carrier off (noise only), a second of idle mark, a sentence; twice.
std::vector<Complex> rttySignal(int rate, int sigma_micro, int64_t offset_milli_hz) {
    return amateur_signal::generate(rate, 300000, kRttyTones,
                                    amateur_signal::rttyLevels(kSentences, 300, 210, 90),
                                    kAmpMilli, sigma_micro, 1, offset_milli_hz);
}

struct CountSentences final : sonde::amateur::RttyReceiver::Sink {
    int sentences = 0;
    void onRttySentence(const sonde_amateur::OpenStratoKit&, const char*, size_t) override {
        ++sentences;
    }
};

struct RttySweep {
    int cases = 0;
    int sentences = 0;      // decoded, of 2 per case
    int incomplete = 0;     // cases with fewer than 2
};

// The receiver alone after `first + n * step` samples of `before`.
RttySweep rttySweep(int rate, int64_t offset_milli_hz, Before before, int sigma_micro, int first,
                    int step, int cases, bool follow_lock) {
    const std::vector<Complex> signal = rttySignal(rate, sigma_micro, offset_milli_hz);
    RttySweep result;
    for (int c = 0; c < cases; ++c) {
        std::vector<Complex> iq = leadIn(before, rate, first + c * step, sigma_micro);
        iq.insert(iq.end(), signal.begin(), signal.end());
        sonde::amateur::RttyReceiver receiver;
        receiver.setLockFollowing(follow_lock);
        CountSentences count;
        for (size_t at = 0; at < iq.size(); at += 1024) {
            receiver.push(iq.data() + at, std::min<size_t>(1024, iq.size() - at), rate, count);
        }
        ++result.cases;
        result.sentences += count.sentences;
        if (count.sentences < 2) ++result.incomplete;
    }
    return result;
}

void report(const char* what, int rate, Before before, const RttySweep& s) {
    std::printf("  %-30s %6d S/s after %-19s: %3d of %3d sentences, %2d of %3d lead-ins "
                "incomplete\n",
                what, rate, name(before), s.sentences, 2 * s.cases, s.incomplete, s.cases);
}

} // namespace

// Silence, then the noise and the transmission: the receiver's first block
// of noise meets an average of nothing. 25 kS/s is a rate the receiver runs
// at as it is; 50, 48 and 96 kS/s go through its boxcar first.
SONDE_TEST(rtty_decodes_whatever_precedes_the_signal) {
    struct Case { int rate; int64_t offset_milli_hz; int sigma_micro; int first; int step; int cases; };
    const Case cases[] = {
        {25000, 0, 25000, 20000, 499, 200},
        {50000, 0, 25000, 40000, 997, 120},
        {48000, 500000, 25000, 40000, 211, 120},
        {96000, -1500000, 35000, 80000, 517, 100},
    };
    bool ok = true;
    for (const Case& c : cases) {
        for (Before before : {Before::SilenceThenNoise, Before::Dc, Before::Noise}) {
            if (before != Before::SilenceThenNoise && c.rate != 25000) continue;
            const RttySweep s = rttySweep(c.rate, c.offset_milli_hz, before, c.sigma_micro, c.first,
                                          c.step, c.cases, true);
            report("two sentences", c.rate, before, s);
            ok = ok && s.cases >= 100 && s.incomplete == 0;
        }
    }
    SONDE_CHECK(ok);
    return true;
}

// That the sweep can fail: with the first lock held, as both this receiver
// and the Kotlin one first worked, a good share of the same lead-ins lose a
// sentence.
SONDE_TEST(rtty_holding_the_first_lock_loses_sentences) {
    const RttySweep s = rttySweep(25000, 0, Before::SilenceThenNoise, 25000, 20000, 499, 200, false);
    report("two sentences, first lock held", 25000, Before::SilenceThenNoise, s);
    SONDE_CHECK(s.incomplete * 10 > s.cases);
    return true;
}

// Through the whole Pipeline at 250 kS/s, with the lead-ins (in input
// samples) after which the node lost every sentence, among others.
SONDE_TEST(pipeline_decodes_rtty_whatever_precedes_the_signal) {
    const int rate = 250000;
    const std::vector<Complex> signal = rttySignal(rate, 50000, 1500000);
    bool ok = true;
    int cases = 0;
    for (Before before : {Before::SilenceThenNoise, Before::Dc, Before::Noise}) {
        for (int k : {0, 999, 123457, 300000, 368217, 500000, 899259}) {
            std::vector<Complex> iq = leadIn(before, rate, k, 50000);
            iq.insert(iq.end(), signal.begin(), signal.end());
            int frames = 0;
            sonde::Pipeline pipe;
            pipe.setCenterFrequency(434000000.0);
            pipe.setChannelBandwidthHz(25000.0);
            pipe.setDecodersEnabled(false, false);
            pipe.setAmateurEnabled(false, true);
            pipe.setWallClock([] { return static_cast<int64_t>(1785153600000LL); });
            pipe.setTelemetryCallback([&frames](const Telemetry&) { ++frames; });
            for (size_t at = 0; at < iq.size(); at += 2048) {
                pipe.pushIQFloat(iq.data() + at, std::min<size_t>(2048, iq.size() - at), rate, 0.0);
            }
            ++cases;
            if (frames != 2) {
                std::fprintf(stderr, "  pipeline: %d of 2 sentences after %d samples of %s\n",
                             frames, k, name(before));
                ok = false;
            }
        }
    }
    std::printf("  pipeline at %d S/s: %d lead-ins, each with both sentences: %s\n", rate, cases,
                ok ? "yes" : "NO");
    SONDE_CHECK(ok);
    return true;
}

int main() { return sonde::test::runAll(); }
