// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Provenance: ported from the SondeFox app's Kotlin receivers (first-party, not
// part of this repository): HorusPipeline and RttyPipeline (their `forChannel`
// path: a centred complex channel at an exact rate).
// See PROVENANCE.md.
//
// The two Amateur receivers, each fed the channel IQ of one chain:
//
//   HorusReceiver  100 baud 4FSK, 270 Hz spacing. Boxcar to ~8 kHz, an FFT
//                  comb finds the four tones anywhere in that channel, four
//                  one-symbol sliding correlators give a hard symbol at
//                  eight clock phases, each phase has its own FrameCollector.
//   RttyReceiver   openSTRATOkit: 300 baud 2FSK, 610 Hz shift, 7N2. Boxcar
//                  to ~24 kHz, an averaged-spectrum search finds the tone
//                  pair, two one-bit correlators give a soft bit, a start /
//                  stop framer per polarity re-times every character.
//
// Numeric profiles. `Real` is double in the reference profile, where every
// operation follows the Kotlin (same constants, same order, no contraction:
// the file is built with -ffp-contract=off), and float in the embedded
// profile (a single-precision FPU; a double there is software). The embedded
// build therefore adds what float needs and double does not: the tone
// oscillators are renormalised, the sliding sums are recomputed from their
// rings from time to time, and the UART framer keeps its times relative to
// the start-bit crossing instead of the stream start.

#ifndef SONDE_AMATEUR_DEMOD_H
#define SONDE_AMATEUR_DEMOD_H

#include "amateur_packets.h"
#include "horus_decoder.h"
#include "numeric_profile.h"

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace sonde {
namespace amateur {

#if SONDE_EMBEDDED
using Real = float;
#else
using Real = double;
#endif

// Math.round(double): nearest, ties towards positive infinity.
long long roundHalfUp(double v);

#if SONDE_EMBEDDED
// sum / divisor, correctly rounded, without a division: a float division is
// a library call on a target with no divide instruction (the ESP32-S3), and
// the boxcars divide twice per output sample. With reciprocal = 1 / divisor
// rounded, the product sum * reciprocal is within a unit in the last place
// of the quotient, its exact error comes out of one fused multiply-add, and
// a second one applies it. For every divisor from 3 to kMaxCorrectedDivisor
// this is the IEEE quotient for every float significand (shown exhaustively
// by tests/test_amateur_lanes.cpp, "group_mean_is_the_quotient"; scaling by a
// power of two is exact while nothing underflows or overflows, which the
// range test ensures). Zero, values outside 2^-90 .. 2^91 and non-finite
// values divide.
constexpr int kMaxCorrectedDivisor = 64;
inline float correctedQuotient(float sum, float divisor, float reciprocal) {
    // In range: 2^-90 <= |sum| < 2^91 (false for a NaN).
    const float magnitude = std::fabs(sum);
    if (!(magnitude >= 0x1p-90f && magnitude < 0x1p91f)) return sum / divisor;
    const float estimate = sum * reciprocal;
    const float error = std::fma(-estimate, divisor, sum);
    return std::fma(error, reciprocal, estimate);
}
#endif

// The mean of a boxcar group of `count` samples from their sum. The Kotlin
// divides, and the result here is that quotient, bit for bit, by whichever
// way is cheapest: a power of two multiplies by its exact reciprocal (the
// same IEEE operation on the same value), the embedded profile's float sums
// take correctedQuotient() for the small counts it is proven for, and
// everything else divides.
template <class T>
struct GroupMean {
    enum class By : uint8_t { Reciprocal, Correction, Division };
    T  divisor = 1, reciprocal = 1;
    By by = By::Reciprocal;

    void configure(int count) {
        divisor = static_cast<T>(count);
        reciprocal = static_cast<T>(1) / divisor;
        if (count > 0 && (count & (count - 1)) == 0) {
            by = By::Reciprocal;
#if SONDE_EMBEDDED
        } else if (sizeof(T) == sizeof(float) && count >= 3 && count <= kMaxCorrectedDivisor) {
            by = By::Correction;
#endif
        } else {
            by = By::Division;
        }
    }
    T mean(T sum) const {
        if (by == By::Reciprocal) return sum * reciprocal;
#if SONDE_EMBEDDED
        if (by == By::Correction) {
            return static_cast<T>(correctedQuotient(static_cast<float>(sum),
                                                    static_cast<float>(divisor),
                                                    static_cast<float>(reciprocal)));
        }
#endif
        return sum / divisor;
    }
};

// --------------------------------------------------------------- Horus --

class HorusReceiver final : private horus::PacketSink {
public:
    class Sink {
    public:
        virtual void onHorusTelemetry(const horus::Packet& packet) = 0;

    protected:
        ~Sink() = default;
    };

    static constexpr int kBaud = 100;
    static constexpr double kSpacingHz = 270.0;
    static constexpr int kPhases = 8;
    static constexpr int kFftSize = 512;
    static constexpr double kTargetRateHz = 8000.0;

    HorusReceiver();
    ~HorusReceiver();

    void setPayloadIdLookup(horus::PayloadIdLookup lookup) { lookup_ = std::move(lookup); }
    // Whether the tone search goes on while locked (the default): a better
    // comb replaces the locked one and a drifting one is followed. Off is
    // how both this receiver and the Kotlin one first worked, kept only so
    // that the regression tests can show what they guard against
    // (tests/test_amateur_leadin.cpp): the first lock is held until the
    // signal is gone, and a lock taken on the first milliseconds of a
    // transmission can be one tone spacing off for good. Takes effect at the
    // next reset or rate change.
    void setLockFollowing(bool on) { lock_following_ = on; }
    // New signal: everything is forgotten (the next push reconfigures).
    void reset();
    // Channel IQ centred on the listen frequency, at `rate` complex samples
    // per second (>= 2000). A rate change is a reset.
    void push(const std::complex<float>* iq, size_t count, double rate, Sink& sink);

    // Rate the tone correlators run at (0 before the first push).
    double coreRateHz() const { return core_rate_; }
    uint64_t packetsOk() const { return packets_ok_; }
    // Failed length / sync hypotheses, not a count of transmitted packets.
    uint64_t rejectedFrames() const { return rejected_; }
    uint64_t toneAcquisitions() const { return acquisitions_; }
    // The lowest of the four locked tones, in Hz from the channel centre
    // (false while unlocked).
    bool firstTone(double* hz) const;

private:
    struct Locator;
    struct Correlator;

    void configure(double rate);
    void consume(Real re, Real im);
    void blockComplete();
    void resetFramers();
    void onHorusPacket(const horus::Packet& packet) override;
    void onHorusRejected() override { ++rejected_; }

    horus::PayloadIdLookup lookup_;
    bool    lock_following_ = true;
    Sink*   sink_ = nullptr;
    double  in_rate_ = 0.0;
    double  core_rate_ = 0.0;
    int     decimation_ = 1;
    int     window_ = 0;
    // Front-end boxcar (double sums of float samples, as the Kotlin).
    Real    acc_re_ = 0, acc_im_ = 0;
    int     acc_n_ = 0;
    GroupMean<Real> scale_;
    std::unique_ptr<Locator>    locator_;
    std::unique_ptr<Correlator> correlator_;
    int64_t sample_index_ = 0;
    Real    symbol_clock_ = 0;
    Real    clock_step_ = 0;
    int     tick_index_ = 0;
    horus::FrameCollector framers_[kPhases];
    bool    have_last_ = false;
    uint8_t last_raw_[horus::kMaxRawBytes] = {0};
    size_t  last_len_ = 0;
    int64_t last_sample_ = 0;
    uint64_t packets_ok_ = 0, rejected_ = 0, acquisitions_ = 0;
};

// ---------------------------------------------------------------- RTTY --

class RttyReceiver {
public:
    class Sink {
    public:
        // `sentence` is the complete checksum-valid text without its line
        // ending; `fields` its parsed openSTRATOkit layout.
        virtual void onRttySentence(const sonde_amateur::OpenStratoKit& fields,
                                    const char* sentence, size_t len) = 0;

    protected:
        ~Sink() = default;
    };

    // ~24 kHz keeps a +-10 kHz acquisition window for uncorrected tuner and
    // crystal offsets.
    static constexpr double kTargetRateHz = 24000.0;
    static constexpr double kHistorySeconds = 1.0;
    static constexpr int kFramingError = -1;

    RttyReceiver();
    ~RttyReceiver();

    // As HorusReceiver::setLockFollowing. On (the default): a tone pair
    // elsewhere that is clearly better than the locked one replaces it. Off
    // is the earlier behaviour, for the regression tests only: a lock taken
    // on noise bins in the first block after silence is then held for as
    // long as noise lasts. Takes effect at the next reset or rate change.
    void setLockFollowing(bool on) { lock_following_ = on; }
    void reset();
    void push(const std::complex<float>* iq, size_t count, double rate, Sink& sink);

    double coreRateHz() const { return core_rate_; }
    uint64_t sentencesOk() const { return sentences_ok_; }
    // Framed `$$` candidates that failed the checksum or the tracker's layout.
    uint64_t rejectedSentences() const { return rejected_; }
    uint64_t toneAcquisitions() const { return acquisitions_; }
    // Locked tone pair (false while unlocked).
    bool tones(double* low_hz, double* high_hz) const;

    // Asynchronous start / stop framing on the soft bit (positive = mark).
    // Public for the unit tests.
    class UartFramer {
    public:
        void configure(double samples_per_bit, int data_bits);
        void reset();
        // Returns true when a character completed; *character is its value
        // or kFramingError.
        bool push(Real soft, int* character);
#if SONDE_EMBEDDED
        // The decision search probes the soft bits inline (the default) or
        // through the general routine it replaced. Both give the same
        // characters; off exists so that a test can show it
        // (tests/test_amateur_lanes.cpp).
        void setInlineProbes(bool on) { inline_probes_ = on; }
#endif

    private:
        Real at(double time) const;
#if SONDE_EMBEDDED
        Real atRel(float rel) const;
#endif
        void abandon(Real soft) { crossing_active_ = false; previous_ = soft; }

        double samples_per_bit_ = 0.0;
        int    data_bits_ = 7;
        int    last_bit_ = 8;
        double span_ = 0.0;
        std::vector<Real> history_;
        size_t  mask_ = 0;              // history_.size() - 1 (a power of two)
        int64_t position_ = 0;
        Real    previous_ = 0;
        bool    crossing_active_ = false;
        double  crossing_ = -1.0;       // reference: absolute sample time
        bool    start_checked_ = false;
#if SONDE_EMBEDDED
        int64_t cross_n_ = 0;           // sample the crossing is measured from
        float   cross_f_ = 0.0f;        // crossing - cross_n_
        int64_t check_at_ = 0, decide_at_ = 0;
        // Set by configure(): samples per bit, half of it and the span in
        // single precision, and the bit periods and offsets the decision
        // search tries.
        static constexpr int kPeriods = 7, kOffsets = 17;
        float   spb_f_ = 0.0f, half_bit_f_ = 0.0f, span_f_ = 0.0f;
        float   periods_[kPeriods] = {0}, offsets_[kOffsets] = {0};
        bool    tables_bounded_ = false;   // every probe time is small enough to probe inline
        bool    inline_probes_ = true;
#endif
    };

private:
    struct Locator;
    struct TonePair;
    struct Assembler {
        char   buf[sonde_amateur::kUkhasMaxLength + 2];
        size_t len = 0;
        void reset() { len = 0; }
    };

    void configure(double rate);
    void consume(Real re, Real im);
    bool frameComplete();
    void demodulate(Real re, Real im);
    void startDemodulation();
    void resetFraming();
    void character(int polarity, int value);
    void flush(Assembler& a);
    void candidate(const char* text, size_t len);

    bool    lock_following_ = true;
    Sink*   sink_ = nullptr;
    double  in_rate_ = 0.0;
    double  core_rate_ = 0.0;
    int     decimation_ = 1;
    float   acc_re_ = 0.0f, acc_im_ = 0.0f;
    int     acc_n_ = 0;
    GroupMean<float> scale_;
    double  samples_per_bit_ = 0.0;
    std::unique_ptr<Locator>  locator_;
    std::unique_ptr<TonePair> tones_;
    UartFramer framers_[2];
    Assembler  assemblers_[2];
    // Recent channel samples, replayed once at acquisition: lock lands a few
    // characters into keying.
    std::vector<Real> history_re_, history_im_;
    size_t  history_next_ = 0, history_count_ = 0;
    int64_t sample_index_ = 0;
    bool    have_last_ = false;
    std::string last_sentence_;
    int64_t last_sample_ = 0;
    uint64_t sentences_ok_ = 0, rejected_ = 0, acquisitions_ = 0;
};

namespace detail {
// For the unit tests: the transform both locators run on a block (the plan
// for `size`, a power of two up to 8192, the bit reversal and the butterfly
// stages), in place.
void transformForTest(Real* re, Real* im, int size);
} // namespace detail

} // namespace amateur
} // namespace sonde

#endif // SONDE_AMATEUR_DEMOD_H
