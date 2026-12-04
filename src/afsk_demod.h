// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin decoders (first-party, not
// part of this repository): AfskDemodulator, the centred path of IqChannelizer
// and ImetUartDecoder. The integer audio front end is new, written from the
// same textbook structure (CIC decimator, non-coherent tone correlators).
// See PROVENANCE.md.
//
// Two-tone AFSK bit recovery for the async-serial sondes (iMet-1/iMet-4 at
// 1200 baud, Meteolabor SRS-C50 at 2400 baud), with two front ends that feed
// one bit clock:
//
//  - Channel IQ (reference numeric profile). The Kotlin chain, operation for
//    operation: boxcar the channel to about 24 kHz (48 kHz for 2400 baud) in
//    float, quadrature discriminator in double, correlate one bit period of
//    audio against quadrature references at both tones in double.
//
//  - Discriminator audio (embedded numeric profile, and FM-audio replay in
//    either profile). Integer after one float multiply per input sample: an
//    order-2 CIC brings the audio to about ten samples per bit, and two
//    sliding non-coherent correlators (a 256-entry Q14 cosine table and a
//    ring of products per tone) give the tone energies in O(1) per audio
//    sample. No double arithmetic and no libm call on the sample path, 32-bit
//    arithmetic except for the two energy sums, and the same integers on
//    every platform.
//
// The bit clock is the Kotlin one in both cases: a 16-bit phase accumulator,
// one bit per wrap, nudged 1/nudge_divisor of a bit toward mid-bit on every
// comparator transition.

#ifndef SONDE_AFSK_DEMOD_H
#define SONDE_AFSK_DEMOD_H

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sonde {
namespace afsk {

// One recovered bit per baud interval (true = mark = logical 1).
class BitSink {
public:
    virtual ~BitSink() = default;
    virtual void onBit(bool mark) = 0;
};

struct Params {
    double baud;
    double mark_hz;
    double space_hz;
    int    nudge_divisor;      // bit-clock correction: 1/N bit per transition
    double channel_target_hz;  // IQ front end: rate the discriminator runs at
    double audio_target_hz;    // audio front end: rate the correlators run at
};

// Bell 202 as the iMet sondes use it: mark 1200 Hz, space 2200 Hz.
constexpr Params kImetParams{1200.0, 1200.0, 2200.0, 8, 24000.0, 12000.0};
// SRS-C50: tones measured off a real sonde (2907 / 4710 Hz), and the 1/16
// bit correction its off-nominal baud needs (AfskDemodulator).
constexpr Params kC50Params{2400.0, 2900.0, 4700.0, 16, 48000.0, 24000.0};

class Demod {
public:
    explicit Demod(const Params& params) : p_(params) {}

    // Forget all stream state (filters, correlators, bit clock). The
    // configuration for the last-seen rate is rebuilt on the next push.
    void reset();

    // Channel IQ at `rate` (complex samples per second).
    void pushIq(const std::complex<float>* iq, size_t count, double rate,
                BitSink& sink);
    // Discriminator audio (radians per sample) at `rate`.
    void pushAudio(const float* audio, size_t count, double rate, BitSink& sink);
    // The same, split so several lanes can share one conversion of a block:
    // quantize() turns radians into the front end's integer units (anything
    // outside +/-4 rad, NaN included, becomes 0), pushAudioQ() consumes them.
    static void quantize(const float* audio, size_t count, int32_t* out);
    void pushAudioQ(const int32_t* audio, size_t count, double rate, BitSink& sink);

    // The input rates a front end takes (1 Hz to Int.MAX_VALUE, finite). Its
    // configuration is integer conversions of ratios of the rate, which are
    // defined only for such a rate; a push at any other rate is ignored. So
    // is one at a rate that leaves the correlators less than one sample per
    // bit: there is nothing to demodulate, and the bit clock's phase would
    // run away.
    static bool usableRate(double rate) { return rate >= 1.0 && rate <= 2147483647.0; }

    // Rate the tone correlators currently run at (0 before the first push).
    double correlatorRateHz() const { return corr_rate_; }
    int correlatorLength() const { return corr_len_; }
    uint64_t bitsEmitted() const { return bits_; }

private:
    enum class Mode { None, Iq, Audio };

    void configure(Mode mode, double rate);
    inline void clock(bool comparator, BitSink& sink);
    void iqSample(float re, float im, BitSink& sink);

    Params p_;
    Mode   mode_ = Mode::None;
    double in_rate_ = 0.0;
    double corr_rate_ = 0.0;
    int    corr_len_ = 0;
    uint64_t bits_ = 0;

    // Bit clock (both front ends).
    int  phase_ = 0;
    int  phase_inc_ = 0;
    int  phase_nudge_ = 0;
    bool last_comparator_ = false;

    // --- IQ front end (Kotlin IqChannelizer centred path + AfskDemodulator)
    int   decim1_ = 1, decim2_ = 1;
    float acc1_re_ = 0.0f, acc1_im_ = 0.0f;
    int   acc1_n_ = 0;
    float acc2_re_ = 0.0f, acc2_im_ = 0.0f;
    int   acc2_n_ = 0;
    double prev_re_ = 0.0, prev_im_ = 0.0;
    std::vector<double> ref_;    // mark cos, mark sin, space cos, space sin
    std::vector<double> ring_;   // one bit period of discriminator audio
    int ring_idx_ = 0;

    // --- Audio front end (integer)
    int      cic_d_ = 1;
    int      cic_shift_ = 0;
    int      cic_left_ = 1;
    uint32_t cic_i1_ = 0, cic_i2_ = 0, cic_z1_ = 0, cic_z2_ = 0;
    uint32_t nco_m_ = 0, nco_s_ = 0, nco_m_step_ = 0, nco_s_step_ = 0;
    std::vector<int32_t> prod_;  // corr_len_ x 4 products, oldest at prod_pos_
    int      prod_pos_ = 0;
    int32_t  acc_[4] = {0, 0, 0, 0};
    int32_t  weight_m_ = 1024, weight_s_ = 1024;  // Q10 CIC droop equalizer
};

// Soft 8N1 UART, LSB first: start(0), eight data bits, stop(1). Hunts for an
// idle mark followed by a start-bit space, so it cannot lock mid-byte; a stop
// bit that reads 0 is a framing error and the byte is dropped.
class SoftUart {
public:
    // Returns the received byte (0..255) when this bit completed one, else -1.
    int pushBit(bool bit) {
        switch (state_) {
            case State::Hunt:
                if (bit) {
                    seen_idle_ = true;
                } else if (seen_idle_) {
                    acc_ = 0;
                    n_bits_ = 0;
                    state_ = State::Data;
                }
                return -1;
            case State::Data:
                if (bit) acc_ |= 1 << n_bits_;
                if (++n_bits_ == 8) state_ = State::Stop;
                return -1;
            case State::Stop:
                state_ = State::Hunt;
                // The stop bit is itself a mark: an immediate next start bit
                // is acceptable. After a framing error a fresh idle mark is
                // required first.
                seen_idle_ = bit;
                return bit ? acc_ : -1;
        }
        return -1;
    }
    void reset() { *this = SoftUart(); }

private:
    enum class State { Hunt, Data, Stop };
    State state_ = State::Hunt;
    bool  seen_idle_ = false;
    int   acc_ = 0;
    int   n_bits_ = 0;
};

} // namespace afsk
} // namespace sonde

#endif // SONDE_AFSK_DEMOD_H
