// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// Channel-select front end for the wideband IQ path.
//
// SDR hardware delivers the whole tuned passband (0.25-6 MSPS of complex
// IQ). A differential FM discriminator applied to that passband directly is
// useless in practice: its noise bandwidth is the full passband instead of
// the sonde's ~20-30 kHz occupied bandwidth (17-22 dB of excess noise at
// 2.4-6 MHz), and the discriminator locks onto whichever carrier is
// strongest anywhere in the passband, not the one at DC.
//
// The Channelizer isolates the wanted channel first:
//
//   wideband IQ -> complex NCO (listen offset -> DC) -> decimating low-pass
//   (stopband reached by the decimated Nyquist) -> ~96 kHz complex channel
//
// The NCO is a recursive phasor: one complex multiply per input sample by a
// fixed increment e^{-j*2*pi*offset/fs}, with a magnitude renormalization
// every kRenormInterval samples to stop drift. No per-sample trig calls --
// this stage runs at the full input rate on a phone.
//
// The low-pass is a two-stage decimator when the total factor D allows it:
//   stage 1: triangular-tap FIR (two cascaded length-D1 moving averages)
//            decimating by D1 -- ~2 MACs per input sample, with deep nulls
//            at the multiples of its output rate where aliases would fold
//            onto DC, and >= ~45 dB rejection of anything folding into the
//            +/-24 kHz channel;
//   stage 2: Blackman-windowed-sinc FIR decimating by D2 = D/D1 -- the sharp
//            cutoff (~24 kHz) whose stopband is reached by outputRate()/2 so
//            nothing aliases into the decimated channel.
// When D has no convenient split (small or prime D) a single windowed-sinc
// stage carries the whole factor.
//
// All state (phasor, FIR histories, decimation phase) is continuous across
// process() calls; input blocks need not be multiples of D.

#ifndef SONDE_CHANNELIZER_H
#define SONDE_CHANNELIZER_H

#include "numeric_profile.h"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sonde {

using Complex = std::complex<float>;

#if SONDE_EMBEDDED
// ---------------------------------------------------------------------------
// Embedded profile front end (ESP32-P4).
//
//   IQ -> [float phasor NCO fused into] integer CIC (order 5) /D1 -> ~192 kS/s
//      -> half-band FIR /2 -> ~96 kS/s -> sharp windowed-sinc FIR /D2
//      -> 96 kS/s or 48 kS/s channel
//
// Input contract: ADC full scale, |I|,|Q| <= 1 per component (the CU8
// convention (x - 127.4) / 128 gives <= 0.997). The integer CIC is scaled
// for that range after mixing (<= 1.42 per component); an in-channel signal
// beyond it wraps the integrators instead of clipping.
//
// No per-sample double arithmetic and no libm calls in steady state. Every
// floating-point operation is a single IEEE float op or an explicit fused
// multiply-add, in a fixed order, and filter coefficients come from the
// deterministic double helpers below (no libm), so a host build of this
// profile reproduces the device output bit for bit.
// ---------------------------------------------------------------------------
namespace emb {

// sin/cos of a double using only + - * / and floor: identical on every IEEE
// target (no libm variance between the host and newlib).
void detSinCos(double x, double& s, double& c);

// Float phasor NCO: one complex multiply per sample, magnitude renormalised
// with one Newton step every kRenormSamples-ish samples. Output magnitude
// `gain`.
struct FloatNco {
    static constexpr uint32_t kRenormSamples = 256;
    float re = 1.0f, im = 0.0f;
    float step_re = 1.0f, step_im = 0.0f;
    float gain = 1.0f;
    float inv_gain2 = 1.0f;     // 1 / gain^2
    uint32_t since_renorm = 0;  // samples since the last renormalisation
    void configure(double dphi, float gain);
    void reset();
    void renormalize();
};

// Order-5 CIC decimator on wrap-around int32 (Hogenauer), with the NCO mix
// and the float->fixed conversion fused into the integrator loop.
//
// Hot paths never call memmove (this target's newlib memmove is byte-wise,
// ~60 instructions per complex sample): stages
// write through raw pointers and copy history with memcpy.
class CicDecimator {
public:
    static constexpr int kOrder = 5;
    static constexpr size_t kMaxDecimation = 16;
    void init(size_t decimation);
    void reset();
    size_t decimation() const { return d_; }
    // Mix by `nco` (nullptr = no shift), integrate, decimate. Writes one
    // output per D inputs to `out` (room for n / D + 1) and returns the count.
    size_t run(const Complex* in, size_t n, FloatNco* nco, Complex* out);
    // Convenience (tests): append to a vector.
    void process(const Complex* in, size_t n, FloatNco* nco,
                 std::vector<Complex>& out);
    float inputScale() const { return in_scale_; }

private:
    size_t d_ = 1;
    size_t phase_ = 0;               // inputs integrated toward the next output
    float in_scale_ = 1.0f;          // float -> fixed scale (power of two)
    float out_scale_ = 1.0f;         // 1 / (in_scale * D^5)
    // Samples enter as the bits of (1.5 * 2^23 + round(x * in_scale)): the
    // float add rounds to nearest, the bit pattern is the integer plus a
    // constant K, and K * D^5 (mod 2^32) is removed once per output.
    uint32_t bias_out_ = 0;
    uint32_t int_i_[kOrder] = {}, int_q_[kOrder] = {};
    uint32_t comb_i_[kOrder] = {}, comb_q_[kOrder] = {};
};

// Integer front end for int16 IQ (what LR2021-class radios and CS16 files
// deliver): the NCO mix and the order-5 CIC of CicDecimator as ONE complex
// band-pass FIR, evaluated only at the kept instants.
//
//   y[m] = sum_k h[k] x[n_m - k] e^{j dphi (n_m - k)}        (mix, then CIC)
//        = e^{j dphi n_m} * sum_k (h[k] e^{-j dphi k}) x[n_m - k]
//
// h is the CIC's impulse response (five length-D boxcars convolved), so the
// channel response is CicDecimator's exactly; the taps carry the rotation,
// rounded to int16, and one float rotation per OUTPUT replaces the phasor
// that ran per input. Per input sample that leaves two int16 multiply-adds
// per tap of the window instead of ~25 float operations, which is what makes
// the difference on cores whose FPU is slow (ESP32-S3: this stage fell from
// 183 to ~10 cycles per input sample).
//
// The sums are exact integer arithmetic with a fixed rounding, identical in
// the portable loop and in the ESP32-S3 vector kernel (s3_dsp.S), so a host
// build of this profile still reproduces the device bit for bit.
// Decimations up to kMaxDecimation (taps 5 (D - 1) + 1 <= 24 pairs).
class Int16CicMixer {
public:
    static constexpr size_t kMaxDecimation = 5;
    static constexpr size_t kWindowPairs = 24;       // 48 int16 = 6 vectors
    // dphi: mix phase step per INPUT sample, radians (FloatNco's convention:
    // -2 pi offset / rate).
    void init(size_t decimation, double dphi);
    void reset();
    size_t decimation() const { return d_; }
    // Consumes n interleaved I/Q pairs; writes one output per D inputs to
    // `out` (room for n / D + 1) and returns the count.
    size_t run(const int16_t* iq, size_t n, Complex* out);

private:
    size_t d_ = 1;
    size_t hist_ = 0;                // pairs of history kept: taps - 1
    size_t phase_ = 0;               // inputs consumed toward the next output
    int shift_ = 1;                  // right shift of the 40-bit sums (>= 1)
    float out_scale_ = 1.0f;
    FloatNco rot_;                   // e^{j dphi D m}, one step per output
    int16_t* coef_ = nullptr;        // 16-byte aligned: A[48] then B[48]
    std::vector<int16_t> coef_store_;
    std::vector<int16_t> work_;      // history | block | read-ahead padding
    std::vector<int32_t> sums_;      // re, im per output
};

// Odd-length linear-phase FIR decimator exploiting coefficient symmetry.
// Taps at even offsets from the center that are exactly zero (half-band)
// are skipped. Outputs are evaluated only at kept instants, reading their
// windows straight from the input block; only the first ntaps-1 outputs of
// a block use a small boundary buffer (history + block prefix).
class SymFirDecimator {
public:
    void init(const std::vector<float>& taps, size_t decimation);
    void reset();
    size_t decimation() const { return decim_; }
    size_t tapCount() const { return ntaps_; }
    // Writes outputs to `out` (room for n / decimation + 1); returns count.
    size_t run(const Complex* in, size_t n, Complex* out);
    // Convenience (tests): append to a vector.
    void process(const Complex* in, size_t n, std::vector<Complex>& out);

private:
    size_t ntaps_ = 0;               // odd
    size_t half_ = 0;                // (ntaps - 1) / 2
    size_t stride_ = 1;              // 2 for a half-band (odd offsets only)
    size_t decim_ = 1;
    size_t countdown_ = 1;           // inputs until the next output
    float center_ = 0.0f;
    std::vector<float> pair_;        // pair coefficient k at offset 1 + stride*k
    std::vector<Complex> hist_;      // the last ntaps-1 inputs, oldest first
    std::vector<Complex> bnd_;       // boundary: hist_ + first ntaps-1 inputs
};

// Windowed-sinc designs (deterministic double arithmetic, float taps).
std::vector<float> blackmanLowpass(double fs, double fc, size_t ntaps);
// Same, with the passband (up to pass_hz) pre-emphasised by the inverse
// droop of an order-5 CIC decimating by cic_d at cic_rate (flat channel
// after the CIC); above pass_hz the emphasis is held constant.
std::vector<float> blackmanLowpassCicComp(double fs, double fc, size_t ntaps,
                                          double cic_rate, size_t cic_d,
                                          double pass_hz);
std::vector<float> kaiserHalfband(size_t ntaps, double beta);

} // namespace emb
#endif // SONDE_EMBEDDED

// FIR low-pass + keep-one-in-D decimator. The dot product is evaluated only
// for the samples that are kept, so per-output cost is tapCount() complex
// MACs regardless of block framing. History and decimation phase persist
// across process() calls.
class FirDecimator {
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
    bool finite_taps_ = true;   // nonfinite coefficient payloads use the scalar path
    std::vector<float> taps_;    // stored reversed: taps_[0] hits the oldest
    std::vector<Complex> hist_;  // mirrored latest N samples: short calls update
                                 // the ring; full blocks replace only their tail
    std::vector<Complex> boundary_; // history + prefix for windows crossing a block
    size_t pos_ = 0;             // next write slot in the first half
    size_t decim_ = 1;
    size_t countdown_ = 1;       // inputs remaining until the next output
};

class Channelizer {
public:
    // Default channel half-bandwidth (passband edge): +/-24 kHz total = 48 kHz,
    // wide enough for every supported FSK sonde. A narrower cutoff trades
    // multi-type coverage for a tighter noise bandwidth (higher SNR).
    static constexpr double kDefaultCutoffHz = 24000.0;

    // (Re)configure for an input rate, NCO offset, and channel half-bandwidth
    // (passband edge, Hz — total channel BW is 2*cutoffHz). No-op when all
    // three are unchanged. A rate OR cutoff change rebuilds the filters; an
    // offset change retunes the NCO. Any change resets stream state so the
    // previous channel does not smear into the new one.
    void configure(double inputRateHz, double offsetHz,
                   double cutoffHz = kDefaultCutoffHz);

    // Clear stream state (phasor, filter histories, decimation phase) while
    // keeping the configuration.
    void reset();

    double inputRate() const { return input_rate_; }
    double outputRate() const { return output_rate_; }
    size_t decimation() const { return decim_; }
    // True when D == 1: the input is already at (or below) channel rate and
    // passes through untouched apart from the NCO shift.
    bool bypass() const { return bypass_; }

    // Shift + filter + decimate `n` input samples, appending the channelized
    // output to `out` (append -- the caller owns clearing).
    void process(const Complex* in, size_t n, std::vector<Complex>& out);

#if SONDE_EMBEDDED
    // Same for interleaved int16 I/Q (full scale 32768). Where the plan
    // starts with a CIC the integer front end (emb::Int16CicMixer) replaces
    // the float mix + CIC; otherwise the block is converted and takes the
    // float path. One stream uses one of the two entry points throughout.
    void processInt16(const int16_t* iq, size_t n, std::vector<Complex>& out);
#endif

    // Total decimation factor used for a given input rate:
    // max(1, lround(rate / 96 kHz)).
    static size_t decimationFor(double inputRateHz);

    // Preferred demodulator (output) rate. The embedded profile honours 48000
    // (lock mode, 25 kHz channels) or 96000; 0 restores its default. The
    // reference profile always targets ~96 kHz and ignores the hint. A change
    // rebuilds the filters on the next configure().
    void setDemodRateHint(double hz);
    double demodRateHint() const { return demod_rate_hint_; }

#if SONDE_EMBEDDED
    // Stage plan, for tests and the cost harness.
    size_t cicDecimation() const { return d1_; }
    bool hasHalfband() const { return have_hb_; }
    size_t sharpTaps() const { return sharp_.tapCount(); }
    size_t sharpDecimation() const { return sharp_.decimation(); }
#endif

private:
    double input_rate_ = 0.0;
    double offset_hz_ = 0.0;
    double cutoff_hz_ = kDefaultCutoffHz;  // passband edge (half-bandwidth)
    double output_rate_ = 0.0;
    double demod_rate_hint_ = 0.0;
    size_t decim_ = 1;
    bool configured_ = false;
    bool bypass_ = true;
    bool mixing_ = false;
    bool hint_changed_ = false;

#if SONDE_EMBEDDED
    void planEmbedded(double inputRateHz, double cutoffHz);
    size_t d1_ = 1;
    bool have_cic_ = false;
    bool have_hb_ = false;
    emb::FloatNco nco_;
    emb::CicDecimator cic_;
    bool have_icic_ = false;      // int16 input can use icic_ for this plan
    emb::Int16CicMixer icic_;
    std::vector<Complex> conv_;   // scratch: int16 block as float (no CIC)
    // Half-band and sharp stages, shared by both entry points.
    void finish(const Complex* stream, size_t count, std::vector<Complex>& out);
    emb::SymFirDecimator hb_;
    emb::SymFirDecimator sharp_;
    std::vector<Complex> mixed_;  // scratch: NCO-shifted input (no CIC)
    std::vector<Complex> mid_;    // scratch: CIC output block
    std::vector<Complex> mid2_;   // scratch: half-band output block
#else
    // Recursive NCO. Double precision keeps the tuned frequency exact; the
    // periodic renormalization bounds the magnitude drift.
    std::complex<double> phasor_{1.0, 0.0};
    std::complex<double> step_{1.0, 0.0};
    int renorm_countdown_ = 0;

    bool have_stage1_ = false;
    FirDecimator stage1_;  // cheap wideband pre-decimation (triangular taps)
    FirDecimator stage2_;  // sharp channel cutoff (windowed sinc)

    std::vector<Complex> mixed_;  // scratch: NCO-shifted input block
    std::vector<Complex> mid_;    // scratch: stage-1 output block
#endif
};

} // namespace sonde

#endif // SONDE_CHANNELIZER_H
