// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Channelizer regression tests.
//
// Unit level: the channel-select front end (NCO shift + two-stage decimating
// low-pass) passes an in-channel tone at unity gain, rejects out-of-channel
// energy, translates the configured offset to DC, and produces bit-identical
// output regardless of how the input stream is chopped into blocks.
//
// System level: a realistic wideband scenario built from the real off-air
// RS41 capture. The 96 kHz FM-discriminator audio is FM-remodulated to
// complex baseband, upsampled to 2.4 MHz at a +300 kHz offset, and buried
// under a 3x stronger off-channel CW carrier plus wideband noise. The fixed
// pipeline must channel-filter its way to the same frames the clean audio
// yields; a control that replays the unfiltered signal flow (differential FM
// demod over the whole passband, no channel filter) on the SAME wideband IQ
// must decode nothing — proving the channel filter is what saves the sonde.

#include "test_harness.h"
#include "channelizer.h"
#include "pipeline.h"
#include "portable_gauss.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <cstdio>
#include <random>
#include <vector>

#ifndef M_PI    // not ISO C++: absent where strict mode is honoured
#define M_PI 3.14159265358979323846
#endif

using namespace sonde::test;
using sonde::Channelizer;
using sonde::Complex;
using sonde::Pipeline;
using sonde::Telemetry;

namespace {

constexpr double kWideRate = 2.4e6;    // RTL-SDR-style passband
constexpr double kAudioRate = 96000.0; // capture rate of the fixture
constexpr int    kUpsample = 25;       // kWideRate / kAudioRate

// The noise of the two wideband scenes (PortableGauss): one seed, and the
// per-component standard deviation of each scene. The scenes are about the
// channel filter and the DC notch, not about sensitivity, so the level is
// set with margin: 6 dB under the one at which the capture's second frame
// is sometimes lost (0.2: 7 of 25 seeds in the reference profile). At 0.1,
// and 3 dB above it, 25 of 25 seeds decode both frames in both profiles.
constexpr uint32_t kNoiseSeed = 0xC0FFEEu;
constexpr float kWideSceneSigma = 0.1f;
constexpr float kDcSceneSigma = 0.1f;

// Complex tone generator (double phase accumulator, no drift).
std::vector<Complex> makeTone(double freqHz, double rate, size_t n,
                              float amp = 1.0f) {
    std::vector<Complex> out(n);
    const double dphi = 2.0 * M_PI * freqHz / rate;
    double phi = 0.0;
    for (size_t i = 0; i < n; ++i) {
        out[i] = Complex(amp * static_cast<float>(std::cos(phi)),
                         amp * static_cast<float>(std::sin(phi)));
        phi += dphi;
        if (phi > M_PI) phi -= 2.0 * M_PI;
    }
    return out;
}

double meanMagnitude(const std::vector<Complex>& v, size_t skip) {
    if (v.size() <= skip) return 0.0;
    double acc = 0.0;
    for (size_t i = skip; i < v.size(); ++i) acc += std::abs(v[i]);
    return acc / static_cast<double>(v.size() - skip);
}

// Load the real off-air RS41 capture (96 kHz FM-discriminator audio, int16
// stored as float * 1e4).
std::vector<float> loadRs41Capture() {
    FILE* f = std::fopen(SONDE_TESTDATA_DIR "/rs41_real_fm96k_i16.bin", "rb");
    if (f == nullptr) return {};
    std::vector<int16_t> raw;
    int16_t buf[8192];
    size_t got;
    while ((got = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) {
        raw.insert(raw.end(), buf, buf + got);
    }
    std::fclose(f);
    std::vector<float> audio(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        audio[i] = static_cast<float>(raw[i]) / 10000.0f;
    }
    return audio;
}

struct DecodeResult {
    int crc_ok = 0;
    std::vector<std::string> serials;
};

// Count CRC-valid frames a pipeline emits for FM audio pushed in one shot.
DecodeResult decodeFMAudio(const std::vector<float>& audio, double rate) {
    Pipeline pipe;
    pipe.setDecodersEnabled(true, false); // RS41 focus for this regression
    DecodeResult r;
    pipe.setTelemetryCallback([&](const Telemetry& t) {
        if (t.crc_ok) {
            ++r.crc_ok;
            r.serials.push_back(t.serial);
        }
    });
    pipe.pushFMAudio(audio.data(), audio.size(), rate);
    return r;
}

// Build the wideband scene: the capture FM-remodulated onto a +300 kHz
// carrier in a 2.4 MHz passband, plus a 3x stronger CW interferer at
// -500 kHz and white Gaussian noise across the whole passband. Deterministic
// (fixed RNG seed).
std::vector<Complex> buildWidebandScene(const std::vector<float>& audio) {
    // The capture's largest sample maps to 3 kHz. That sample is full-scale
    // discriminator noise between the frames (pi radians per sample); the
    // frames themselves are about 20 times smaller, so the sonde of this
    // scene deviates by roughly 150 Hz, far less than a real RS41. The noise
    // levels the scenes pass at say nothing about what the decoder needs
    // off the air.
    float maxabs = 0.0f;
    for (float a : audio) maxabs = std::max(maxabs, std::abs(a));
    const double kf = 3000.0 / static_cast<double>(maxabs);

    const double sonde_off = 300e3;   // sonde is NOT at passband DC
    const double intf_off = -500e3;   // strong carrier elsewhere in the band
    const float intf_amp = 3.0f;      // 3x the sonde's amplitude
    // Per-I/Q-component noise across the full 2.4 MHz passband: decodable
    // with margin through the channel filter (kWideSceneSigma above),
    // hopeless without one (the full-band C/(N+I) is ~-10 dB, set by the
    // interferer).
    const float noise_sigma = kWideSceneSigma;

    PortableGauss gauss(kNoiseSeed, noise_sigma);

    std::vector<Complex> iq;
    iq.reserve((audio.size() + 1) * static_cast<size_t>(kUpsample));
    double ph_s = 0.0, ph_i = 0.0;
    const double dphi_i = 2.0 * M_PI * intf_off / kWideRate;
    auto push = [&](double inst_audio) {
        ph_s += 2.0 * M_PI * (sonde_off + kf * inst_audio) / kWideRate;
        if (ph_s > M_PI) ph_s -= 2.0 * M_PI;
        ph_i += dphi_i;
        if (ph_i < -M_PI) ph_i += 2.0 * M_PI;
        // I before Q, in separate statements: the order in which the two
        // arguments of one call are evaluated is the compiler's choice.
        const float ni = gauss();
        const float nq = gauss();
        iq.emplace_back(
            static_cast<float>(std::cos(ph_s)) +
                intf_amp * static_cast<float>(std::cos(ph_i)) + ni,
            static_cast<float>(std::sin(ph_s)) +
                intf_amp * static_cast<float>(std::sin(ph_i)) + nq);
    };
    // Linear-interpolate the modulating audio between 96 kHz samples so the
    // instantaneous frequency is smooth at the wideband rate.
    for (size_t n = 0; n + 1 < audio.size(); ++n) {
        for (int l = 0; l < kUpsample; ++l) {
            const double a =
                audio[n] + (audio[n + 1] - audio[n]) *
                               (static_cast<double>(l) / kUpsample);
            push(a);
        }
    }
    // Carrier tail: flush the channelizer group delay and let the demod's
    // final symbol windows close (a real transmitter keeps radiating).
    for (int i = 0; i < 8 * kUpsample; ++i) push(audio.back());
    return iq;
}

} // namespace

// Immutable modulo-indexed FIR: the oracle for the tests below.
namespace {
class ModuloReferenceFir {
public:
    // `taps` is the impulse response (applied newest-sample-first internally);
    // `decimation` >= 1 is the keep-one-in-D factor.
    void init(std::vector<float> taps, size_t decimation);
    void reset();

    size_t decimation() const { return decim_; }
    size_t tapCount() const { return taps_.size(); }

    // Consume `n` samples, appending one filtered output per D inputs to
    // `out` (append -- the caller owns clearing).
    void process(const Complex* in, size_t n, std::vector<Complex>& out);

private:
    std::vector<float> taps_;    // stored reversed: taps_[0] hits the oldest
    std::vector<Complex> hist_;  // 2x tap length; each sample written twice so
                                 // every dot product reads one contiguous run
    size_t pos_ = 0;             // next write slot in the first half
    size_t decim_ = 1;
    size_t countdown_ = 1;       // inputs remaining until the next output
};

void ModuloReferenceFir::init(std::vector<float> taps, size_t decimation) {
    // Store reversed so the dot product walks oldest -> newest with the
    // convolution index already applied.
    std::reverse(taps.begin(), taps.end());
    taps_ = std::move(taps);
    decim_ = std::max<size_t>(1, decimation);
    reset();
}

void ModuloReferenceFir::reset() {
    hist_.assign(2 * taps_.size(), Complex(0.0f, 0.0f));
    pos_ = 0;
    countdown_ = decim_;
}

// Kept out of line: inlined into the comparison
// helpers, AppleClang 21 (clang-2100.3.34.2, -O3) compiled this reference
// accumulation differently from the identical library loop, failing three
// raw-bit parity cases (11/14). -ffp-contract=off on this test TU alone does
// not help (9/14); out of line it matches bit for bit (14/14). channelizer.cpp
// numerics are untouched.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void ModuloReferenceFir::process(const Complex* in, size_t n,
                           std::vector<Complex>& out) {
    const size_t N = taps_.size();
    if (N == 0) return;
    for (size_t i = 0; i < n; ++i) {
        // Mirror-write: hist_[pos_ .. pos_+N-1] is always the last N samples
        // in oldest-to-newest order, contiguous in memory.
        hist_[pos_] = in[i];
        hist_[pos_ + N] = in[i];
        pos_ = (pos_ + 1) % N;
        if (--countdown_ != 0) continue;
        countdown_ = decim_;
        const Complex* w = hist_.data() + pos_;
        float re = 0.0f, im = 0.0f;
        for (size_t k = 0; k < N; ++k) {
            re += taps_[k] * w[k].real();
            im += taps_[k] * w[k].imag();
        }
        out.emplace_back(re, im);
    }
}


uint32_t floatBits(float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

bool sameSampleBits(const std::vector<Complex>& a, const std::vector<Complex>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (floatBits(a[i].real()) != floatBits(b[i].real()) ||
            floatBits(a[i].imag()) != floatBits(b[i].imag())) return false;
    }
    return true;
}

// The same, except that where one side is "not a number" the other only has
// to be one too. Which of two NaN operands an addition hands on, and with
// which sign, is the processor's choice and depends on the order the compiler
// gives the operands (GCC at -O2 vectorises the reference loop above with the
// other order): the payload of a NaN says nothing about the filter.
bool sameSampleBitsOrBothNaN(const std::vector<Complex>& a, const std::vector<Complex>& b) {
    if (a.size() != b.size()) return false;
    const auto same = [](float x, float y) {
        return (x != x && y != y) || floatBits(x) == floatBits(y);
    };
    for (size_t i = 0; i < a.size(); ++i) {
        if (!same(a[i].real(), b[i].real()) || !same(a[i].imag(), b[i].imag())) return false;
    }
    return true;
}

// First-party synthetic data only: fixed integer recurrence, exact cancellation,
// signed zero, and normal/subnormal boundaries. No capture or external fixture.
std::vector<Complex> firParityInput(size_t count) {
    std::vector<Complex> input;
    input.reserve(count);
    uint32_t state = 0x27ab531du;
    const float tiny = std::numeric_limits<float>::denorm_min();
    const float edge[] = {0.0f, -0.0f, tiny, -tiny,
        std::numeric_limits<float>::min(), -std::numeric_limits<float>::min(),
        1.0e20f, 1.0f, -1.0e20f, -1.0f};
    for (size_t i = 0; i < count; ++i) {
        state = state * 1664525u + 1013904223u;
        const float re = static_cast<float>(static_cast<int32_t>(state >> 8) - 0x800000) / 8388608.0f;
        state = state * 1664525u + 1013904223u;
        const float im = static_cast<float>(static_cast<int32_t>(state >> 8) - 0x800000) / 8388608.0f;
        input.emplace_back(i % 3 == 0 ? edge[i % 10] : re,
                           i % 3 == 0 ? edge[(i + 3) % 10] : im);
    }
    return input;
}

std::vector<float> firParityTaps(size_t count) {
    std::vector<float> taps(count);
    for (size_t i = 0; i < count; ++i)
        taps[i] = static_cast<float>(static_cast<int>(i % 17) - 8) / 27.0f;
    if (count == 1) taps[0] = 1.0f;
    return taps;
}

bool compareFirCase(size_t tapCount, size_t decimation, size_t inputCount) {
    const auto input = firParityInput(inputCount);
    const auto unchanged = input;
    const auto taps = firParityTaps(tapCount);
    ModuloReferenceFir reference;
    sonde::FirDecimator whole, chunked;
    reference.init(taps, decimation);
    whole.init(taps, decimation);
    chunked.init(taps, decimation);
    const Complex prefix(-0.0f, 17.0f);
    std::vector<Complex> expected{prefix}, actual{prefix}, pieces{prefix};
    reference.process(input.data(), input.size(), expected);
    whole.process(input.data(), input.size(), actual);
    SONDE_CHECK(sameSampleBits(expected, actual));
    SONDE_CHECK(expected.size() == 1 + (tapCount == 0 ? 0 : inputCount / std::max<size_t>(1, decimation)));
    const size_t chunks[] = {0, 1, std::max<size_t>(1, tapCount), 0,
        std::max<size_t>(1, decimation), tapCount + 1, 17, 104, 4093};
    size_t offset = 0, index = 0;
    while (offset < input.size()) {
        const size_t count = std::min(chunks[index++ % 9], input.size() - offset);
        chunked.process(count == 0 ? nullptr : input.data() + offset, count, pieces);
        offset += count;
    }
    chunked.process(nullptr, 0, pieces);
    SONDE_CHECK(sameSampleBits(expected, pieces));
    SONDE_CHECK(sameSampleBits(input, unchanged));
    return true;
}
} // namespace

SONDE_TEST(fir_wrap_matches_immutable_modulo_reference_raw_bits) {
    for (size_t n : {0u, 1u, 2u, 3u, 4u, 5u, 7u, 16u, 17u, 31u, 32u, 51u, 89u})
        for (size_t d : {0u, 1u, 2u, 3u, 4u, 7u, 26u, 104u})
            SONDE_CHECK(compareFirCase(n, d, 4099));
    // Long capped-filter histories and a prime decimation outside the usual split.
    SONDE_CHECK(compareFirCase(2047, 104, 8207));
    SONDE_CHECK(compareFirCase(353, 31, 8191));
    return true;
}

SONDE_TEST(fir_wrap_reset_reinit_and_emission_boundaries_match_reference) {
    const auto input = firParityInput(8197);
    ModuloReferenceFir reference;
    sonde::FirDecimator actual;
    for (size_t n : {51u, 1u, 89u, 0u, 32u}) {
        for (size_t d : {1u, 4u, 26u}) {
            reference.init(firParityTaps(n), d);
            actual.init(firParityTaps(n), d);
            std::vector<Complex> expected, output;
            for (size_t count : {d - 1, size_t{1}, n + 1, size_t{0}, size_t{4093}}) {
                reference.process(input.data(), count, expected);
                actual.process(input.data(), count, output);
                SONDE_CHECK(sameSampleBits(expected, output));
            }
            reference.reset();
            actual.reset();
            ModuloReferenceFir fresh;
            fresh.init(firParityTaps(n), d);
            expected.clear(); output.clear();
            std::vector<Complex> fromFresh;
            reference.process(input.data(), input.size(), expected);
            actual.process(input.data(), input.size(), output);
            fresh.process(input.data(), input.size(), fromFresh);
            SONDE_CHECK(sameSampleBits(expected, output));
            SONDE_CHECK(sameSampleBits(fromFresh, output));
        }
    }
    return true;
}

SONDE_TEST(fir_block_history_transitions_preserve_every_emission) {
    // Exercise both directions between direct block windows and short-call
    // ring updates, including calls that replace history without emitting.
    // Each boundary is checked immediately against the immutable oracle.
    const std::pair<size_t, size_t> configurations[] = {
        {1, 1}, {1, 4}, {2, 1}, {3, 2}, {4, 3}, {17, 4099},
        {17, 7}, {51, 26}, {89, 4}, {353, 31}, {2047, 104},
    };
    for (const auto& config : configurations) {
        const size_t n = config.first, d = config.second;
        const auto input = firParityInput(2 * n + 1049);
        const auto unchanged = input;
        for (size_t lead : {size_t{0}, size_t{1}, n - 1, n, n + 1, d - 1}) {
            const auto prefix = firParityInput(lead);
            ModuloReferenceFir reference;
            sonde::FirDecimator actual;
            reference.init(firParityTaps(n), d);
            actual.init(firParityTaps(n), d);
            std::vector<Complex> expected{Complex(-0.0f, 13.0f)}, output = expected;
            reference.process(prefix.data(), prefix.size(), expected);
            actual.process(prefix.data(), prefix.size(), output);
            for (size_t repeat = 0; repeat < 3; ++repeat) {
                for (size_t count : {size_t{0}, size_t{1}, n - 1, n, n + 1,
                                     size_t{1}, 2 * n + 3, size_t{0}, n - 1}) {
                    const Complex* samples = count == 0 ? nullptr : input.data();
                    reference.process(samples, count, expected);
                    actual.process(samples, count, output);
                    SONDE_CHECK(sameSampleBits(expected, output));
                }
            }
            SONDE_CHECK(sameSampleBits(input, unchanged));
        }
    }
    return true;
}

SONDE_TEST(fir_four_output_boundaries_match_reference_raw_bits) {
    // Force each residue and three/four/five complete interior output windows.
    // First fill partial history, then alternate large and tiny calls. These
    // coefficients are deliberately not powers of two so accidental FMA changes
    // cannot hide behind exactly representable multiplication.
    for (size_t n : {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 50u, 51u, 52u, 53u,
                     88u, 89u, 90u, 91u})
        for (size_t d : {1u, 4u, 26u, 4099u})
            for (size_t groups : {3u, 4u, 5u})
                SONDE_CHECK(compareFirCase(n, d, n + groups * d));
    return true;
}

// Infinities and NaN, with several payloads and both signs, as samples and as
// a coefficient: the filter gives what the reference gives, bit for bit for
// every number and "not a number" wherever the reference has it.
SONDE_TEST(fir_nonfinite_samples_and_coefficients_match_reference) {
    const uint32_t exceptional[] = {0x7f800000u, 0xff800000u,
        0x7fc12345u, 0xffc54321u, 0x7f812345u, 0xff854321u};
    const auto fromBits = [](uint32_t bits) {
        float value;
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    };
    auto input = firParityInput(4099);
    for (size_t at = 0; at < input.size(); at += 31)
        input[at] = Complex(fromBits(exceptional[at % 6]), fromBits(exceptional[(at + 3) % 6]));
    for (size_t n : {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u, 51u, 89u})
        for (size_t d : {1u, 4u, 26u})
            for (size_t variant = 0; variant <= 6; ++variant) {
                auto taps = firParityTaps(n);
                if (variant < 6) taps[n / 2] = fromBits(exceptional[variant]);
                ModuloReferenceFir reference;
                sonde::FirDecimator actual;
                reference.init(taps, d); actual.init(taps, d);
                std::vector<Complex> expected, output;
                reference.process(input.data(), input.size(), expected);
                actual.process(input.data(), input.size(), output);
                SONDE_CHECK(sameSampleBitsOrBothNaN(expected, output));
            }
    return true;
}

// ---------------------------------------------------------------------------
// Component tests
// ---------------------------------------------------------------------------

SONDE_TEST(channelizer_rate_and_decimation_selection) {
    SONDE_CHECK(Channelizer::decimationFor(2.4e6) == 25);
    // 3 MSPS: the ideal factor is 31 (PRIME) — no [4,16] divisor, so the whole
    // decimation would collapse onto one long FIR, measured at 1.6x the cost of
    // 6 MSPS for HALF the data. decimationFor nudges to the nearest SPLITTABLE
    // factor instead; the output rate (100 kHz here) only has to be near the
    // channel rate, since MultiDemod derives samples-per-bit from it.
    SONDE_CHECK(Channelizer::decimationFor(3.0e6) == 30);
    SONDE_CHECK(Channelizer::decimationFor(96000.0) == 1);
    SONDE_CHECK(Channelizer::decimationFor(48000.0) == 1);

    Channelizer ch;
    ch.configure(2.4e6, 0.0);
#if SONDE_EMBEDDED
    // P4 split: CIC /13 -> 184.6 kS/s, half-band /2 ->
    // 92.3 kS/s, sharp FIR at the default 96 kS/s-class demod rate.
    SONDE_CHECK(ch.cicDecimation() == 13);
    SONDE_CHECK(ch.hasHalfband());
    SONDE_CHECK(ch.decimation() == 26);
    SONDE_CHECK_NEAR(ch.outputRate(), 2.4e6 / 26.0, 1e-9);
#else
    SONDE_CHECK(ch.decimation() == 25);
    SONDE_CHECK_NEAR(ch.outputRate(), 96000.0, 1e-9);
#endif
    SONDE_CHECK(!ch.bypass());

    Channelizer low;
    low.configure(48000.0, 0.0);
    SONDE_CHECK(low.decimation() == 1);
    SONDE_CHECK(low.bypass());
    return true;
}

SONDE_TEST(channelizer_passes_in_channel_and_rejects_out_of_channel) {
    // In-channel tone (+5 kHz) survives at unity gain.
    Channelizer ch;
    ch.configure(kWideRate, 0.0);
    auto in = makeTone(5e3, kWideRate, 240000);
    std::vector<Complex> out;
    ch.process(in.data(), in.size(), out);
    SONDE_CHECK(out.size() == in.size() / ch.decimation());
    const double pass = meanMagnitude(out, 500); // skip filter warmup
    SONDE_CHECK_NEAR(pass, 1.0, 0.03);

    // Out-of-channel tone (+300 kHz) is crushed (>= 60 dB down).
    Channelizer ch2;
    ch2.configure(kWideRate, 0.0);
    auto far = makeTone(300e3, kWideRate, 240000);
    std::vector<Complex> out2;
    ch2.process(far.data(), far.size(), out2);
    const double reject = meanMagnitude(out2, 500);
    SONDE_CHECK(reject < 1e-3);
    return true;
}

SONDE_TEST(channelizer_nco_translates_offset_to_dc) {
    // A tone AT the configured +300 kHz offset must land at DC: full
    // magnitude and near-zero residual rotation per output sample.
    Channelizer ch;
    ch.configure(kWideRate, 300e3);
    auto in = makeTone(300e3, kWideRate, 240000);
    std::vector<Complex> out;
    ch.process(in.data(), in.size(), out);
    SONDE_CHECK(out.size() == in.size() / ch.decimation());
    SONDE_CHECK_NEAR(meanMagnitude(out, 500), 1.0, 0.03);
    double drift = 0.0;
    for (size_t i = 501; i < out.size(); ++i) {
        const Complex g = out[i] * std::conj(out[i - 1]);
        drift += std::abs(std::atan2(g.imag(), g.real()));
    }
    drift /= static_cast<double>(out.size() - 501);
    // < 0.01 rad/sample at 96 kHz is < ~160 Hz residual.
    SONDE_CHECK(drift < 0.01);
    return true;
}

SONDE_TEST(channelizer_output_is_block_size_invariant) {
    // Same stream, one-shot vs ragged blocks (never multiples of D=25):
    // identical outputs, so filter history and decimation phase carry
    // correctly across process() calls.
    auto in = makeTone(12e3, kWideRate, 100000);

    Channelizer a;
    a.configure(kWideRate, 40e3);
    std::vector<Complex> one;
    a.process(in.data(), in.size(), one);

    Channelizer b;
    b.configure(kWideRate, 40e3);
    std::vector<Complex> chunked;
    const size_t sizes[] = {997, 64, 3001, 1, 1499};
    size_t off = 0, si = 0;
    while (off < in.size()) {
        const size_t n = std::min(sizes[si++ % 5], in.size() - off);
        b.process(in.data() + off, n, chunked);
        off += n;
    }

    SONDE_CHECK(one.size() == in.size() / a.decimation());
    SONDE_CHECK(chunked.size() == one.size());
    float maxdiff = 0.0f;
    for (size_t i = 0; i < one.size(); ++i) {
        maxdiff = std::max(maxdiff, std::abs(one[i] - chunked[i]));
    }
    SONDE_CHECK(maxdiff < 1e-5f);
    return true;
}

// ---------------------------------------------------------------------------
// Wideband system regression on the real off-air RS41 capture
// ---------------------------------------------------------------------------

SONDE_TEST(wideband_iq_decodes_real_rs41_through_channel_filter) {
    const auto audio = loadRs41Capture();
    SONDE_CHECK(audio.size() > 100000);

    // Ground truth: the clean 96 kHz discriminator audio through the replay
    // path. The fixture holds two complete frames of N3920808.
    const DecodeResult baseline = decodeFMAudio(audio, kAudioRate);
    SONDE_CHECK(baseline.crc_ok == 2);
    for (const auto& s : baseline.serials) SONDE_CHECK(s == "N3920808");

    const auto iq = buildWidebandScene(audio);

    // Fixed pipeline: passband centered 300 kHz below the sonde, so the
    // pipeline must NCO-translate +300 kHz to DC and channel-filter before
    // the discriminator. Pushed in blocks that are never a multiple of the
    // decimation factor.
    Pipeline pipe;
    pipe.setDecodersEnabled(true, false);
    pipe.setCenterFrequency(403.0e6);          // sonde
    const double passband_cf = 403.0e6 - 300e3; // hardware tune
    DecodeResult wide;
    pipe.setTelemetryCallback([&](const Telemetry& t) {
        if (t.crc_ok) {
            ++wide.crc_ok;
            wide.serials.push_back(t.serial);
        }
    });
    constexpr size_t kChunk = 65536; // not a multiple of 25
    for (size_t off = 0; off < iq.size(); off += kChunk) {
        pipe.pushIQFloat(iq.data() + off, std::min(kChunk, iq.size() - off),
                         kWideRate, passband_cf);
    }

    // The channelized wideband decode must recover the full baseline: both
    // frames, correct serial, despite the 3x stronger off-channel carrier
    // and full-band noise.
    SONDE_CHECK(wide.crc_ok == baseline.crc_ok);
    for (const auto& s : wide.serials) SONDE_CHECK(s == "N3920808");
    return true;
}

SONDE_TEST(wideband_iq_without_channel_filter_decodes_nothing) {
    // CONTROL: the unfiltered signal flow — NCO shift to DC, then a
    // differential FM discriminator over the ENTIRE 2.4 MHz passband with no
    // channel filter and no decimation. The discriminator's noise bandwidth
    // is the whole passband and the 3x stronger off-channel carrier captures
    // it outright, so the very same wideband IQ that decodes cleanly through
    // the channel filter must yield zero valid frames here.
    const auto audio = loadRs41Capture();
    SONDE_CHECK(audio.size() > 100000);
    const auto iq = buildWidebandScene(audio);

    const double dphi = -2.0 * M_PI * 300e3 / kWideRate;
    const std::complex<double> step(std::cos(dphi), std::sin(dphi));
    std::complex<double> phasor(1.0, 0.0);
    Complex prev(1.0f, 0.0f);
    Complex dc_iq(0.0f, 0.0f);
    double dc_audio = 0.0;
    std::vector<float> demod;
    demod.reserve(iq.size());
    int renorm = 1024;
    for (const Complex& s : iq) {
        phasor *= step;
        if (--renorm == 0) {
            renorm = 1024;
            phasor /= std::abs(phasor);
        }
        Complex x = s * Complex(static_cast<float>(phasor.real()),
                                static_cast<float>(phasor.imag()));
        dc_iq = Complex(dc_iq.real() + (x.real() - dc_iq.real()) * 1e-3f,
                        dc_iq.imag() + (x.imag() - dc_iq.imag()) * 1e-3f);
        x -= dc_iq;
        const Complex g = x * std::conj(prev);
        const float phase = std::atan2(g.imag(), g.real());
        prev = x;
        dc_audio += (static_cast<double>(phase) - dc_audio) * 1e-3;
        demod.push_back(static_cast<float>(static_cast<double>(phase) - dc_audio));
    }

    const DecodeResult ctrl = decodeFMAudio(demod, kWideRate);
    SONDE_CHECK(ctrl.crc_ok == 0);
    return true;
}

SONDE_TEST(wideband_iq_survives_in_channel_dc_spike) {
    // Regression: an RTL-SDR center DC spike lands IN the channel when the
    // sonde is tuned to passband DC (the app's normal config). The channel
    // filter passes DC at unity gain, so without an in-channel DC notch the
    // spike captures the discriminator. Build an on-center scene (sonde at
    // passband DC, no NCO shift) with an additive complex DC equal to the
    // carrier amplitude, and require the pipeline to still decode both frames.
    const auto audio = loadRs41Capture();
    SONDE_CHECK(audio.size() > 100000);

    float maxabs = 0.0f;
    for (float a : audio) maxabs = std::max(maxabs, std::abs(a));
    const double kf = 3000.0 / static_cast<double>(maxabs);
    const float kDc = 1.0f; // DC offset == carrier amplitude

    PortableGauss gauss(kNoiseSeed, kDcSceneSigma);
    std::vector<Complex> iq;
    iq.reserve((audio.size() + 1) * static_cast<size_t>(kUpsample));
    double ph = 0.0;
#if SONDE_EMBEDDED
    // The embedded front end's input contract is ADC full scale (|I|,|Q|
    // <= 1, as the CU8 convention delivers); this scene's carrier + DC
    // spike peaks at 2.0, so scale it into range (ratios unchanged).
    const float kScale = 0.4f;
#else
    const float kScale = 1.0f;
#endif
    auto push = [&](double a) {
        ph += 2.0 * M_PI * (kf * a) / kWideRate;
        if (ph > M_PI) ph -= 2.0 * M_PI;
        const float ni = gauss();   // I before Q, as above
        const float nq = gauss();
        iq.emplace_back(kScale * (static_cast<float>(std::cos(ph)) + kDc + ni),
                        kScale * (static_cast<float>(std::sin(ph)) + nq));
    };
    for (size_t n = 0; n + 1 < audio.size(); ++n)
        for (int l = 0; l < kUpsample; ++l)
            push(audio[n] + (audio[n + 1] - audio[n]) *
                                (static_cast<double>(l) / kUpsample));
    for (int i = 0; i < 8 * kUpsample; ++i) push(audio.back());

    Pipeline pipe;
    pipe.setDecodersEnabled(true, false);
    pipe.setCenterFrequency(403.0e6);            // sonde AT passband center
    DecodeResult r;
    pipe.setTelemetryCallback([&](const Telemetry& t) {
        if (t.crc_ok) { ++r.crc_ok; r.serials.push_back(t.serial); }
    });
    constexpr size_t kChunk = 65536;
    for (size_t off = 0; off < iq.size(); off += kChunk)
        pipe.pushIQFloat(iq.data() + off, std::min(kChunk, iq.size() - off),
                         kWideRate, 403.0e6);     // passband_cf == center

    SONDE_CHECK(r.crc_ok == 2);
    for (const auto& s : r.serials) SONDE_CHECK(s == "N3920808");
    return true;
}

SONDE_TEST(channelizer_narrow_cutoff_tightens_the_channel) {
    // An 8 kHz channel (cutoff 4 kHz): an in-channel tone (+2 kHz) survives at
    // unity, while a +10 kHz tone — which the WIDE 48 kHz channel passes — is
    // now crushed. Proves the runtime cutoff genuinely narrows the passband.
    auto near = makeTone(2e3, kWideRate, 240000);
    auto far  = makeTone(10e3, kWideRate, 240000);

    Channelizer narrow; narrow.configure(kWideRate, 0.0, 4000.0);
    std::vector<Complex> on, off;
    narrow.process(near.data(), near.size(), on);
    narrow.process(far.data(),  far.size(),  off);
    SONDE_CHECK_NEAR(meanMagnitude(on, 800), 1.0, 0.05);
    SONDE_CHECK(meanMagnitude(off, 800) < 1e-2);

    Channelizer wide; wide.configure(kWideRate, 0.0);   // default 24 kHz cutoff
    std::vector<Complex> wide_far;
    wide.process(far.data(), far.size(), wide_far);
    SONDE_CHECK_NEAR(meanMagnitude(wide_far, 800), 1.0, 0.05);  // +10 kHz passes wide
    return true;
}

SONDE_TEST(wideband_rs41_decodes_at_narrowed_bandwidth) {
    const auto audio = loadRs41Capture();
    SONDE_CHECK(audio.size() > 100000);
    const auto iq = buildWidebandScene(audio);   // real RS41 remodulated at +300 kHz

    auto decodeAtBw = [&](double bwHz) {
        Pipeline pipe;
        pipe.setDecodersEnabled(true, false);
        pipe.setCenterFrequency(403.0e6);
        pipe.setChannelBandwidthHz(bwHz);
        int ok = 0;
        pipe.setTelemetryCallback([&](const Telemetry& t) {
            if (t.crc_ok && t.serial == "N3920808") ++ok;
        });
        constexpr size_t kChunk = 65536;
        for (size_t off = 0; off < iq.size(); off += kChunk)
            pipe.pushIQFloat(iq.data() + off, std::min(kChunk, iq.size() - off),
                             kWideRate, 403.0e6 - 300e3);
        return ok;
    };

    // Narrowing the shared channel from the 48 kHz default down to the RS41
    // matched bandwidths still recovers BOTH frames — the tighter filter cuts
    // noise (see channelizer_narrow_cutoff_tightens_the_channel) without
    // clipping the signal. This is the SNR win the per-type "span" exposes.
    SONDE_CHECK(decodeAtBw(48000.0) == 2);   // wide default
    SONDE_CHECK(decodeAtBw(12000.0) == 2);   // DFM17-class
    SONDE_CHECK(decodeAtBw(8000.0) == 2);    // RS41 matched
    SONDE_CHECK(decodeAtBw(6300.0) == 2);    // RS41 aggressive (user's figure)
    return true;
}

int main() { return runAll(); }
