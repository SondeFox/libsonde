// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Multi-type sonde demodulator.
//
// RS41 keeps its dedicated demodulator (4800 baud GFSK, scrambled 64-bit
// sync, 320/518-byte frames). Every other registered profile gets a generic
// lane keyed by the registry sync pattern and line coding:
//
//  - Manchester (DFM, 2500 chips/s, 01 -> 1, 10 -> 0): a real sonde's chip
//    clock sits at an arbitrary phase (and up to a few hundred ppm) relative
//    to the receiver's sample clock, so bits pre-sliced on a fixed grid can
//    straddle every chip transition and never yield a single frame. This
//    lane therefore syncs in the SAMPLE domain, like the RS41 demod: the
//    32-chip registry header is correlated with integrate-and-dump windows
//    at every sample offset (O(1) per window via a prefix sum), the
//    agreement plateau's midpoint gives the chip phase, and the 560-chip
//    frame is then sliced with a small phase/chip-clock candidate search.
//    The decoded frame's own structure (exact 0x45CF header + every
//    Hamming(8,4) codeword correctable) is the arbiter.
//
//  - Biphase-mark (M10/M20, 2 chips per data bit): integrate-and-dump bit
//    recovery at the profile's chip rate, header correlation on the sliced
//    chips (accepted in either FSK polarity — the payload's XOR-of-chip-pairs
//    decode is inversion-immune), then biphase decode before the frame goes
//    to the M10 decoder.
//
//  - Matched-filter lanes (pushChannelIQ): a second, independent front end
//    for the Manchester 2FSK types that works on the CHANNELIZED COMPLEX IQ
//    instead of the discriminator audio. A differential FM discriminator has
//    a capture threshold near 10 dB CNR below which its output is dominated
//    by click noise; a pair of non-coherent per-tone correlators has no such
//    threshold and buys ~3 dB of sensitivity. The two FSK tone frequencies
//    are estimated from the channel PSD (Welch-averaged FFT, peak pick), the
//    channel is mixed down by each tone (recursive phasor, one complex
//    multiply per sample per tone), and complex prefix sums make every
//    one-chip correlation window |Σ e^{-jω_hi t} x| vs |Σ e^{-jω_lo t} x| an
//    O(1) lookup. The soft chip sign feeds the SAME sample-domain header
//    sync / plateau / slicing machinery as the FM Manchester lane. Frames
//    the discriminator lane also finds are de-duplicated by stream position.

#include "multi_demod.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <mutex>

namespace sonde {

namespace {

// Maximum sync bit errors tolerated on the short (32-bit) registry headers.
constexpr int kMaxLaneHeaderBitErrors = 2;

// ---------------------------------------------------------------------------
// Failed-frame capture (development tap).
//
// The M10/M20 syndrome corrector is validation-blocked on real-world
// checksum-FAILING frames, and without this tap a decodeFrame() that returns
// false is the end of the road: the frame dies here and never crosses the C
// ABI. When
// this gate is ON, a checksum-failed frame retained by
// M10Decoder::lastFailedFrame() is emitted as a Telemetry with
//   - crc_ok = false            (the unmistakable "not decoded" marker),
//   - type   = Type::Unknown    (LOAD-BEARING, see below),
//   - raw_frame_hex             = the bytes AS RECEIVED, and
//   - raw channels "failed_*"   = the decoder's verdict (computed vs stored
//                                 check, repair outcome, refused offset),
// so the existing telemetry plumbing (pipeline frequency stamp -> context
// event sink -> C ABI -> JNI -> the app's development capture) carries it
// with no new event machinery.
//
// WHY type MUST stay Type::Unknown: Context's telemetry callback feeds every
// emission into TargetStore::update(), and for a serial-less telemetry that
// store mints a provisional "<TYPE>-<kHz>kHz" target — which would surface a
// checksum-FAILED noise burst as a live target (chase display, active-target
// snapshots, and a later real serial would "adopt" it and fire a rename).
// TargetStore::provisionalKey() rejects Type::Unknown, so an Unknown-typed,
// serial-less emission is provably ignored by the store. The lane identity is
// still fully recoverable offline: raw_frame_hex length (202 hex chars = the
// 101-byte M10 lane, 140 = the 70-byte M20 lane) plus the "failed_frame_len"
// raw channel.
//
// THE GATE is a process-global atomic, default OFF, flipped only by
// sonde_set_failed_frame_capture() below. Deliberately process-global rather
// than per-context: it mirrors ONE Android development setting
// (devSondeCaptureEnabled) that is itself app-global, and a per-context knob
// would have to be plumbed through Pipeline/Context/sonde.h — four layers of
// per-context state for a dev tap that every context should agree on anyway.
// When OFF the entire feature is one relaxed atomic load on the (rare)
// failed-decode path: no Telemetry is constructed, nothing is emitted,
// nothing crosses the ABI — decode behavior and the scan cursor are
// byte-identical to the pre-capture code.
//
// RATE LIMIT (applies only when ON): token bucket, kFailedFrameRatePerSec
// sustained with kFailedFrameBurst burst, shared across all lanes/contexts.
// Sizing: a real M10/M20 transmission that fails its checksum produces up to
// TWO retained frames (the M10 and M20 lanes share the 32-chip sync header,
// so each real frame is also sliced — and checksum-refused — by the sibling
// lane) at the ~1.1 frame/s air rate, i.e. ~2.2/s on a single chain; 10/s
// sustained never thins that, a 2 s burst (20) absorbs multi-chain
// coincidences, and a pathological storm (interference matching the header
// at high rate) is bounded to ~10 capture records/s — the same order as
// DFM's normal ~3 records/s and far below what the capture tap already
// handles. Wall-clock time is the right denominator: the limit exists to
// bound the LIVE record/upcall rate on a phone (faster-than-real-time file
// replay is bounded per wall second too, which is the honest bound on
// downstream cost).
std::atomic<bool> g_failed_frame_capture{false};

constexpr double kFailedFrameRatePerSec = 10.0;
constexpr double kFailedFrameBurst = 20.0;

std::mutex g_failed_limiter_mu;
double g_failed_tokens = kFailedFrameBurst;                    // guarded by mu
std::chrono::steady_clock::time_point g_failed_last{};         // guarded by mu
bool g_failed_last_valid = false;                              // guarded by mu

// Take one emission token; false = rate limit reached, drop this one.
bool takeFailedFrameToken() {
    std::lock_guard<std::mutex> lk(g_failed_limiter_mu);
    const auto now = std::chrono::steady_clock::now();
    if (g_failed_last_valid) {
        const double dt =
            std::chrono::duration<double>(now - g_failed_last).count();
        if (dt > 0.0) {
            g_failed_tokens = std::min(
                kFailedFrameBurst,
                g_failed_tokens + dt * kFailedFrameRatePerSec);
        }
    }
    g_failed_last = now;
    g_failed_last_valid = true;
    if (g_failed_tokens < 1.0) return false;
    g_failed_tokens -= 1.0;
    return true;
}

void hexEncode(const uint8_t* bytes, size_t len, std::string& out) {
    static const char kHex[] = "0123456789ABCDEF";
    out.clear();
    out.reserve(len * 2);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(kHex[bytes[i] >> 4]);
        out.push_back(kHex[bytes[i] & 0x0F]);
    }
}

// Build + emit the failed-frame Telemetry (see the block comment above for
// every field decision). `emit` is MultiDemod's telemetry callback.
void emitFailedFrame(const M10Decoder::FailedFrame& ff,
                     const MultiDemod::TelemetryCb& emit) {
    Telemetry t;
    t.type = Type::Unknown;   // LOAD-BEARING: keeps this out of TargetStore
    t.crc_ok = false;         // the unmistakable "not decoded" marker
    t.serial_confirmed = false;
    t.position_epoch_complete = false;
    // frequency_hz stays 0.0 so the pipeline stamps the listen frequency —
    // the capture then knows which channel heard the frame.
    hexEncode(ff.frame, ff.frame_len, t.raw_frame_hex);
    t.addRawChannel("failed_frame_len",
                    static_cast<double>(ff.frame_len));
    t.addRawChannel("failed_computed_check",
                    static_cast<double>(ff.computed_check));
    t.addRawChannel("failed_stored_check",
                    static_cast<double>(ff.stored_check));
    t.addRawChannel("failed_repair",
                    static_cast<double>(static_cast<int>(ff.repair)));
    if (ff.refused_repair_offset >= 0) {
        t.addRawChannel("failed_refused_offset",
                        static_cast<double>(ff.refused_repair_offset));
    }
    emit(t);
}

// DFM frame: 280 bits after Manchester decode, so 560 raw channel bits.
constexpr size_t kDfmDecodedBits = 280;
constexpr size_t kDfmRawBits = kDfmDecodedBits * 2;

// Manchester-lane timing search around the header sync: sampling-phase
// offsets (samples) and chip-clock offsets (fraction of nominal). At 200 ppm
// granularity the residual drift across a 560-chip DFM frame stays well
// under a tenth of a chip.
constexpr int kManchesterPhaseSearch[] = {0, 1, -1, 2, -2};
constexpr double kManchesterClockRels[] = {0.0, 2e-4, -2e-4, 4e-4, -4e-4};

// Matched-filter tone estimation: Welch-averaged periodogram over
// kToneFftSize x kToneFftSegments channel samples (~0.17 s at 96 kHz), peaks
// re-estimated every kToneHoldSeconds so a drifting transmitter stays
// tracked. A few hundred Hz of tone error is immaterial: the correlation
// window is one chip (~0.4 ms), so a 300 Hz error rotates the window sum by
// only ~sinc(0.12) — a fraction of a dB.
constexpr size_t kToneFftSize = 1024;
constexpr size_t kToneFftSegments = 16;
constexpr size_t kToneBlockSamples = kToneFftSize * kToneFftSegments;
constexpr double kToneHoldSeconds = 1.5;
constexpr double kToneSearchHz = 8000.0;  // tones searched within +/- this
constexpr double kToneMinSepHz = 1500.0;  // plausible 2FSK shift bounds
constexpr double kToneMaxSepHz = 12000.0;
constexpr double kPi = 3.14159265358979323846;

// In-place iterative radix-2 FFT (n must be a power of two). Textbook
// Cooley–Tukey: bit-reversal permutation then log2(n) butterfly passes.
void fftRadix2(std::complex<double>* a, size_t n) {
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2.0 * kPi / static_cast<double>(len);
        const std::complex<double> wstep(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t k = 0; k < len / 2; ++k) {
                const std::complex<double> u = a[i + k];
                const std::complex<double> v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wstep;
            }
        }
    }
}

} // namespace

MultiDemod::MultiDemod() {
    rs41_.setTelemetryCallback([this](const Telemetry& t) {
        if (on_telemetry_) on_telemetry_(t);
    });
}

void MultiDemod::setDecodersEnabled(bool rs41Enabled, bool otherDecodersEnabled,
                                    bool afskEnabled) {
    rs41_enabled_ = rs41Enabled;
    if (afskEnabled && !afsk_) {
        afsk_ = std::make_unique<AfskLanes>();
        afsk_->setTelemetryCallback([this](const Telemetry& t) {
            if (on_telemetry_) on_telemetry_(t);
        });
        if (wall_clock_) afsk_->setWallClock(wall_clock_);
        afsk_->setListenFrequency(listen_hz_);
    } else if (!afskEnabled) {
        afsk_.reset();      // a later re-enable starts clean
    }
    if (other_enabled_ && !otherDecodersEnabled) {
        // Drop buffered lane state so a later re-enable starts clean.
        lanes_.clear();
        lanes_rate_ = 0.0;
        mf_lanes_.clear();
        mf_rate_ = 0.0;
        claim_end_.clear();
#if SONDE_EMBEDDED
        emb_fm_.clear();
        emb_mf_.clear();
        emb_claims_.clear();
#endif
    }
    other_enabled_ = otherDecodersEnabled;
}

void MultiDemod::setAmateurEnabled(bool horusEnabled, bool rttyEnabled) {
    if (!horusEnabled && !rttyEnabled) {
        amateur_.reset();   // a later re-enable starts clean
        return;
    }
    if (amateur_ && amateur_->horusEnabled() == horusEnabled &&
        amateur_->rttyEnabled() == rttyEnabled) {
        return;
    }
    amateur_ = std::make_unique<AmateurLanes>(horusEnabled, rttyEnabled);
    amateur_->setTelemetryCallback([this](const Telemetry& t) {
        if (on_telemetry_) on_telemetry_(t);
    });
    if (wall_clock_) amateur_->setWallClock(wall_clock_);
    amateur_->setPayloadIds(horus_ids_);
}

void MultiDemod::setHorusPayloadIds(std::shared_ptr<const HorusPayloadIdTable> table) {
    horus_ids_ = std::move(table);
    if (amateur_) amateur_->setPayloadIds(horus_ids_);
}

void MultiDemod::pushAmateurIQ(const Complex* samples, size_t count, double sampleRate) {
    if (amateur_) amateur_->pushChannelIq(samples, count, sampleRate);
}

void MultiDemod::setListenFrequency(double hz) {
    listen_hz_ = hz;
    if (afsk_) afsk_->setListenFrequency(hz);
}

void MultiDemod::setWallClock(std::function<int64_t()> nowMs) {
    wall_clock_ = std::move(nowMs);
    if (afsk_) afsk_->setWallClock(wall_clock_);
    if (amateur_) amateur_->setWallClock(wall_clock_);
}

void MultiDemod::reset() {
    rs41_.reset();          // buffered audio + clock offset + calibration
    if (afsk_) afsk_->reset();  // filters, framers, iMet identity, C50 snapshot
    if (amateur_) amateur_->reset();  // tone lock, framers, duplicate suppression
    dfm_.reset();           // serial assembly + accumulator (the upload poison)
    // m10_ keeps no cross-frame state (each frame is checksum-validated and
    // parsed in isolation) — audited, nothing to clear.
    lanes_.clear();         // buffered bits/audio + chip-clock locks
    lanes_rate_ = 0.0;      // forces setupLanes() on the next push
    mf_lanes_.clear();      // buffered IQ + prefix sums + tone estimates
    mf_rate_ = 0.0;
    claim_end_.clear();
#if SONDE_EMBEDDED
    // Lanes keep their configuration; the next push (lanes_rate_/mf_rate_
    // are 0) re-runs setup, which clears every lane's stream state.
    emb_claims_.clear();
#endif
}

void MultiDemod::pushRadioSymbols(const RadioSymbols& in) {
    const auto stamp_emit = [&](Telemetry& t) {
        t.frequency_error_hz = in.freq_error_hz;
        t.rssi_estimate = in.rssi_dbm;
        if (on_telemetry_) on_telemetry_(t);
    };
    if (in.type == Type::RS41) {
        if (!rs41_enabled_ || in.sym.size() < static_cast<size_t>(kRadioRs41MinBits)) return;
        // Header in clear, then each received byte LSB first (RS41 sends
        // every byte LSB first; rs41::kHeaderBits is that serialisation).
        std::array<uint8_t, rs41::kFrameLenMax> frame{};
        std::copy(rs41::kHeaderBytes, rs41::kHeaderBytes + rs41::kHeaderLen, frame.begin());
        const size_t nbytes = std::min(in.sym.size() / 8,
                                       static_cast<size_t>(rs41::kFrameLenMax - rs41::kHeaderLen));
        for (size_t k = 0; k < nbytes; ++k) {
            uint8_t b = 0;
            for (int j = 0; j < 8; ++j) b = static_cast<uint8_t>(b | ((in.sym[8 * k + j] & 1u) << j));
            frame[rs41::kHeaderLen + k] = b;
        }
        Telemetry t;
        if (rs41_.decodeRawFrame(frame.data(), rs41::kHeaderLen + nbytes, t)) stamp_emit(t);
        return;
    }
    if (in.type == Type::DFM) {
        if (!other_enabled_ || in.sym.size() < static_cast<size_t>(kRadioDfmChips)) return;
        // 280 post-Manchester bits: the 16-bit header (0x45CF, the registry
        // chips' second halves), then every second chip (01 -> 1, 10 -> 0).
        static constexpr char kHdr[] = "0100010111001111";
        uint8_t bits[280];
        for (int i = 0; i < 16; ++i) bits[i] = static_cast<uint8_t>(kHdr[i] - '0');
        for (int i = 0; i < 264; ++i) bits[16 + i] = in.sym[2 * i + 1] & 1u;
        dfm_.noteFrameSlot(static_cast<int64_t>(std::llround(static_cast<double>(in.time_us) / 224000.0)));
        Telemetry t;
        if (!dfm_.decodeBits(bits, 280, t)) return;
        if (dfm_.hasPosition()) stamp_emit(t);
    }
}

void MultiDemod::pushAudio(const float* samples, size_t count, double sampleRate) {
    if (samples == nullptr || count == 0 || !(sampleRate > 0.0)) return;
#if !SONDE_EMBEDDED
    // What the lanes of this profile are given is a number within
    // -32768 <= x < 32768 (sonde.h, sonde_push_fm_audio). They keep running
    // sums of the audio in double precision: one sample that is not a
    // number, or one far too large, would blank every window after it until
    // the sums are rebuilt. A sample beyond the range is clipped to the bound
    // on its side, an infinity included, so that audio handed over at some
    // large scale (sample counts in place of radians) still decodes; a
    // sample that is not a number has no side and counts as silence.
    // Discriminator audio is within +/-pi, so a block of real audio is passed
    // on as it is, untouched and uncopied. The embedded lanes quantise each
    // sample themselves.
    {
        constexpr float kLow = -32768.0f;
        constexpr float kHigh = 32767.998046875f;   // the float below 32768
        // One pass over the block with no early exit: nothing in it depends
        // on the sample before, so a compiler can do it several at a time.
        unsigned outside = 0;
        for (size_t i = 0; i < count; ++i) {
            outside |= static_cast<unsigned>(!(samples[i] >= kLow && samples[i] <= kHigh));
        }
        if (outside != 0) {
            audio_clean_.resize(count);
            for (size_t i = 0; i < count; ++i) {
                const float x = samples[i];
                audio_clean_[i] = x != x ? 0.0f : x < kLow ? kLow : x > kHigh ? kHigh : x;
            }
            samples = audio_clean_.data();
        }
    }
#endif
    if (sampleRate != rate_) {
        rate_ = sampleRate;
        rs41_.setSampleRate(sampleRate);
        lanes_.clear();
        lanes_rate_ = 0.0;
    }
    if (rs41_enabled_) rs41_.pushAudio(samples, count);
    // AFSK lanes: the embedded profile runs them from this audio; the
    // reference profile only when no channel IQ is pushed (FM-audio replay).
    if (afsk_) afsk_->pushAudio(samples, count, sampleRate);
    if (other_enabled_) {
        if (lanes_rate_ != rate_) setupLanes(rate_);
#if SONDE_EMBEDDED
        for (auto& e : emb_fm_) {
            e.lane.pushAudio(samples, count, dfm_sink_,
                             emb_claims_[static_cast<int>(e.profile->type)]);
        }
        for (auto& lane : lanes_) pushLaneEmbedded(lane, samples, count);
        return;
#endif
        for (auto& lane : lanes_) {
            if (lane.profile->lineCoding == LineCoding::Manchester) {
                pushManchesterLane(lane, samples, count);
            } else {
                pushLane(lane, samples, count);
            }
        }
    }
}

void MultiDemod::setupLanes(double sampleRate) {
    lanes_.clear();
    lanes_rate_ = sampleRate;
    claim_end_.clear();
#if SONDE_EMBEDDED
    setupEmbeddedManchester(emb_fm_, EmbeddedManchesterLane::Mode::Audio,
                            sampleRate);
    emb_claims_.clear();
#endif
    for (const auto& p : sondeProfiles()) {
        if (p.type == Type::RS41) continue; // dedicated path
        if (p.baudRate <= 0 || p.headerBits == nullptr || p.headerBitsLen <= 0)
            continue;
        const double spb = sampleRate / static_cast<double>(p.baudRate);
        if (spb < 2.0) continue; // undersampled for reliable slicing
        // Only line codings with a wired decoder below.
        if (p.lineCoding != LineCoding::Manchester &&
            p.lineCoding != LineCoding::Differential)
            continue;
        if (p.lineCoding == LineCoding::Differential && p.frameBytes <= 0)
            continue;
#if SONDE_EMBEDDED
        if (p.lineCoding == LineCoding::Manchester) continue; // emb_fm_
#endif
        Lane lane;
        lane.profile = &p;
        lane.spb = spb;
        if (p.lineCoding == LineCoding::Manchester) setupManchesterHeader(lane);
#if SONDE_EMBEDDED
        lane.e_step_q = static_cast<uint64_t>(std::llround(spb * 16777216.0));
        lane.e_end_q = lane.e_step_q;
        lane.e_left = static_cast<uint32_t>(lane.e_end_q >> 24);
#endif
        lanes_.push_back(std::move(lane));
    }
}

void MultiDemod::setupManchesterHeader(Lane& lane) {
    const SondeProfile& p = *lane.profile;
    lane.header_ends.resize(p.headerBitsLen);
    lane.header_bits.resize(p.headerBitsLen);
    for (int i = 0; i < p.headerBitsLen; ++i) {
        lane.header_ends[i] =
            static_cast<size_t>(std::llround((i + 1) * lane.spb));
        lane.header_bits[i] = (p.headerBits[i] == '1');
    }
}

// Same integrate-and-dump slicer as the RS41 path, at the lane's baud rate:
// sum one symbol period, slice on the sign (+deviation = 1).
void MultiDemod::pushLane(Lane& lane, const float* samples, size_t count) {
    lane.audio.insert(lane.audio.end(), samples, samples + count);
    const size_t avail = lane.audio.size();
    for (;;) {
        const size_t s0 = static_cast<size_t>(lane.bit_pos);
        const size_t s1 = static_cast<size_t>(lane.bit_pos + lane.spb);
        if (s1 > avail || s1 <= s0) break;
        double acc = 0.0;
        for (size_t k = s0; k < s1; ++k) acc += lane.audio[k];
        lane.bits.push_back(acc > 0.0 ? 1u : 0u);
        lane.bit_pos += lane.spb;
    }
    const size_t consumed = static_cast<size_t>(lane.bit_pos);
    if (consumed > 0) {
        lane.audio.erase(lane.audio.begin(),
                         lane.audio.begin() + static_cast<ptrdiff_t>(consumed));
        lane.bit_pos -= static_cast<double>(consumed);
    }
    processLane(lane);
}

void MultiDemod::processLane(Lane& lane) {
    const SondeProfile& p = *lane.profile;
    const size_t hlen = static_cast<size_t>(p.headerBitsLen);
    const size_t total = lane.bits.size();

    while (lane.scanned + hlen <= total) {
        // Header agreement counted in the normal FSK sense; the inverted
        // sense's agreement is its complement. Accept EITHER: units transmit
        // in both senses, and a spectrum-conjugating receive chain flips the
        // sense again. Bail early only once neither polarity can still match.
        // No polarity is forwarded downstream — the biphase-mark payload is
        // decoded as the XOR of each cell's two chips, which is unchanged
        // under inversion, and the frame checksum stays the validity gate.
        int agree = 0;
        bool candidate = true;
        for (size_t i = 0; i < hlen; ++i) {
            agree += (lane.bits[lane.scanned + i] ==
                      static_cast<uint8_t>(p.headerBits[i] - '0'));
            if (static_cast<int>(i + 1) - agree > kMaxLaneHeaderBitErrors &&
                agree > kMaxLaneHeaderBitErrors) {
                candidate = false;
                break;
            }
        }
        if (!candidate) {
            ++lane.scanned;
            continue;
        }
        size_t advance = 1;
        if (!tryLaneFrameAt(lane, lane.scanned, advance)) break; // need bits
        lane.scanned += advance;
    }

    if (lane.scanned > 0) {
        lane.bits.erase(lane.bits.begin(),
                        lane.bits.begin() + static_cast<ptrdiff_t>(lane.scanned));
        lane.scanned = 0;
    }
}

bool MultiDemod::tryLaneFrameAt(Lane& lane, size_t pos, size_t& advance) {
    const SondeProfile& p = *lane.profile;
    const uint8_t* raw = lane.bits.data() + pos;
    const size_t avail = lane.bits.size() - pos;
    advance = 1;

    // Biphase-mark (2 chips per data bit): M10/M20. The registry baud is the
    // CHIP rate; every data-bit cell opens with a level transition and a
    // mid-cell transition encodes 1, so data bit = XOR of the cell's two
    // chips (polarity-inversion immune). The 32-chip registry header is the
    // transmitter's sync pattern advanced by one chip, which makes the LAST
    // matched header chip simultaneously the FIRST chip of data cell 0.
    const size_t hlen = static_cast<size_t>(p.headerBitsLen);
    const size_t frame_bits = static_cast<size_t>(p.frameBytes) * 8u;
    const size_t need_chips = (hlen - 1) + 2 * frame_bits; // shared anchor chip
    if (avail < need_chips) return false;
    std::vector<uint8_t> frame(static_cast<size_t>(p.frameBytes), 0);
    M10Decoder::biphaseDecode(raw + hlen - 1, frame_bits, frame.data());
    Telemetry t;
    if (m10_.decodeFrame(frame.data(), frame.size(), t)) {
        t.type = p.type;
        if (on_telemetry_) on_telemetry_(t);
        advance = need_chips;
    } else if (on_telemetry_ &&
               g_failed_frame_capture.load(std::memory_order_relaxed)) {
        // Development capture of checksum-FAILING frames (the data the
        // syndrome corrector's validation is blocked on). Emitted ONLY when
        // the process-global capture gate is on, rate-limited, and marked
        // crc_ok=false / Type::Unknown so it can never enter the target
        // store, the chase display, or an upload path — see the
        // "Failed-frame capture" block at the top of this file. The scan
        // cursor behavior is unchanged either way (advance stays 1 on a
        // failed decode, exactly as before).
        const M10Decoder::FailedFrame& ff = m10_.lastFailedFrame();
        if (ff.frame_len != 0 && takeFailedFrameToken()) {
            emitFailedFrame(ff, on_telemetry_);
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Manchester (DFM) lane: sample-accurate sync + timing search. Shared by the
// FM-audio lane and the matched-filter (channel-IQ) lane — only the soft chip
// metric differs.
// ---------------------------------------------------------------------------

void MultiDemod::pushManchesterLane(Lane& lane, const float* samples,
                                    size_t count) {
    if (lane.spb < 1.0) return; // sample rate below the chip rate
    lane.audio.insert(lane.audio.end(), samples, samples + count);
    processManchesterLane(lane);
}

// Soft decision for the chip window [c0, c1): positive = a '1' chip in
// normal polarity. Only the sign is meaningful to the callers.
//  - FM lane: integrate-and-dump of the discriminator audio (prefix sums).
//  - MF lane: difference of the squared magnitudes of the two per-tone
//    correlation window sums (norms compare identically to magnitudes and
//    skip the square roots).
double MultiDemod::softChip(const Lane& lane, size_t c0, size_t c1) const {
    if (!lane.mf) return lane.csum[c1] - lane.csum[c0];
    const std::complex<double> hi = lane.mfsum[0][c1] - lane.mfsum[0][c0];
    const std::complex<double> lo = lane.mfsum[1][c1] - lane.mfsum[1][c0];
    return std::norm(hi) - std::norm(lo);
}

// Slice `nchips` chips from the lane's prefix sums, starting at fractional
// sample `start` with `spc` samples per chip. `pol` (+1/-1) selects the FSK
// polarity: real units are found in both senses (the deviation sign relative
// to the tuned center differs by model/board), so the caller passes the
// polarity the header matched with. Returns false when the buffered samples
// do not reach the last window.
bool MultiDemod::sliceManchesterChips(const Lane& lane, double start,
                                      double spc, size_t nchips, int pol,
                                      uint8_t* chips) const {
    if (start < 0.0) return false;
    const size_t last = static_cast<size_t>(std::llround(start + nchips * spc));
    if (last > laneSamples(lane)) return false;
    size_t c0 = static_cast<size_t>(std::llround(start));
    for (size_t i = 0; i < nchips; ++i) {
        const size_t c1 =
            static_cast<size_t>(std::llround(start + (i + 1) * spc));
        chips[i] = (softChip(lane, c0, c1) * pol > 0.0) ? 1u : 0u;
        c0 = c1;
    }
    return true;
}

// Chip-domain header agreement at sample offset `t`. Returns the number of
// header chips (0..hlen) whose integrate-and-dump sign matches the registry
// pattern, or -1 once NEITHER polarity can still match: a near-hlen count is
// a normal-polarity header, a near-zero count an inverted one. Both must be
// detected — deployed units transmit in either FSK sense.
int MultiDemod::manchesterHeaderAgreementAt(const Lane& lane, size_t t) const {
    const SondeProfile& p = *lane.profile;
    const int hlen = p.headerBitsLen;
    int agree = 0;
    size_t c0 = t;
    for (int i = 0; i < hlen; ++i) {
        const size_t c1 = t + lane.header_ends[i];
        const double s = softChip(lane, c0, c1);
        agree += ((s > 0.0) == (lane.header_bits[i] != 0));
        // Early out once both polarities have accumulated too many chip
        // mismatches (inverted-sense mismatches are the agreements).
        if (i + 1 - agree > kMaxLaneHeaderBitErrors &&
            agree > kMaxLaneHeaderBitErrors)
            return -1;
        c0 = c1;
    }
    return agree;
}

void MultiDemod::processManchesterLane(Lane& lane) {
    // Prefix sums make every chip window an O(1) subtraction, for the sync
    // scan and the frame slicing alike.
    if (lane.mf) {
        updateMfSums(lane);
    } else {
        lane.csum.resize(lane.audio.size() + 1);
        lane.csum[0] = 0.0;
        for (size_t i = 0; i < lane.audio.size(); ++i) {
            lane.csum[i + 1] = lane.csum[i] + static_cast<double>(lane.audio[i]);
        }
    }
    const size_t nsamp = laneSamples(lane);

    const double spc = lane.spb; // samples per chip (registry baud = chips/s)
    // Samples per DFM frame slot, for the frame-grid clock the DFM decoder
    // uses to bound how long one fix may take to assemble
    // (DFMDecoder::noteFrameSlot). Hoisted here ON PURPOSE: it must be built
    // from the CONSTANT nominal chip period, and at this point the per-frame
    // re-locked `spc_c` does not exist yet, so it cannot be used by mistake.
    // Using the re-locked period would walk the slot index by tens of slots
    // across a flight and black out uploads at weak signal.
    const double slot_samples = static_cast<double>(kDfmRawBits) * spc;
    const size_t hdr_span = static_cast<size_t>(
        std::llround(lane.profile->headerBitsLen * spc)) + 1;
    const size_t chip = std::max<size_t>(1, static_cast<size_t>(spc));

    // Chip-clock candidates nearest-first around the last locked offset.
    double rels[std::size(kManchesterClockRels)];
    std::copy(std::begin(kManchesterClockRels), std::end(kManchesterClockRels),
              rels);
    std::sort(std::begin(rels), std::end(rels),
              [&lane](double a, double b) {
                  return std::abs(a - lane.clock_rel) <
                         std::abs(b - lane.clock_rel);
              });

    // Stream position just past the last frame decoded for this profile by
    // ANY lane (FM or MF): both see the same stream — one discriminator
    // sample per channel sample — so a frame the sibling front end already
    // decoded is skipped instead of being decoded and emitted twice.
    uint64_t& claimed =
        claim_end_[static_cast<int>(lane.profile->type)];
    const uint64_t half_frame =
        static_cast<uint64_t>(kDfmRawBits * spc * 0.5);

    const int hlen = lane.profile->headerBitsLen;
    while (lane.scan + hdr_span <= nsamp) {
        const uint64_t g = lane.base + lane.scan;
        if (g + half_frame < claimed) {
            // Inside a frame the sibling lane already decoded: resume just
            // ahead of its end so the NEXT header (frames are back-to-back)
            // is still caught by the plateau search.
            lane.scan = static_cast<size_t>(claimed - lane.base) -
                        std::min<size_t>(static_cast<size_t>(claimed - g), chip);
            continue;
        }
        const int trig = manchesterHeaderAgreementAt(lane, lane.scan);
        if (trig < 0) {
            ++lane.scan;
            continue;
        }
        // FSK polarity of this candidate: near-full agreement is a
        // normal-sense header, near-zero agreement an inverted-sense one.
        const int pol = (2 * trig >= hlen) ? 1 : -1;

        // Sync candidate: the agreement stays at its maximum over a plateau
        // of sampling phases; anchor on the plateau midpoint within one chip.
        int best_agree = -1;
        size_t first_best = lane.scan, last_best = lane.scan;
        bool incomplete = false;
        for (size_t t = lane.scan; t <= lane.scan + chip; ++t) {
            if (t + hdr_span > nsamp) {
                incomplete = true;
                break;
            }
            const int raw = manchesterHeaderAgreementAt(lane, t);
            const int a = (raw < 0) ? -1 : (pol > 0 ? raw : hlen - raw);
            if (a > best_agree) {
                best_agree = a;
                first_best = last_best = t;
            } else if (a == best_agree) {
                last_best = t;
            }
        }
        if (incomplete) break; // wait for more audio to finish the search
        const size_t sync = (first_best + last_best) / 2;

        uint8_t chips[kDfmRawBits];
        uint8_t bits[kDfmDecodedBits];
        bool need_audio = false;
        bool decoded = false;
        double frame_end = 0.0;
        for (double rel : rels) {
            const double spc_c = spc * (1.0 + rel);
            for (int dph : kManchesterPhaseSearch) {
                const double s = static_cast<double>(sync) + dph;
                if (s < 0.0) continue;
                if (!sliceManchesterChips(lane, s, spc_c, kDfmRawBits,
                                          pol, chips)) {
                    need_audio = true;
                    continue;
                }
                // Manchester decode (01 -> 1, 10 -> 0): the second chip of
                // each pair carries the data-bit value.
                for (size_t k = 0; k < kDfmDecodedBits; ++k) {
                    bits[k] = chips[2 * k + 1];
                }
                // Where this frame sits on the DFM frame grid, as a clock that
                // keeps running through frames LOST to noise (see
                // DFMDecoder::noteFrameSlot). Divide by the CONSTANT nominal
                // chip period `spc`, never the per-frame re-locked `spc_c`:
                // the re-lock walks by up to 4e-4 per frame, which integrates
                // to tens of slots across a flight — many times the decoder's
                // span budget — and would black out uploads at weak signal,
                // precisely where the defect it guards against lives.
                dfm_.noteFrameSlot(static_cast<int64_t>(std::llround(
                    (static_cast<double>(lane.base) + s) / slot_samples)));
                Telemetry t;
                if (!dfm_.decodeBits(bits, kDfmDecodedBits, t)) continue;
                lane.clock_rel = rel; // lock the chip-clock offset that worked
                // DFM spreads its fields over multiple frames; the serial is
                // broadcast on a rotating CONF channel and takes several
                // seconds to confirm. Publish as soon as both position
                // channels have been seen — the serial may still be empty
                // (downstream keys such telemetry by type + frequency until
                // the confirmed serial takes over). hasPosition() keeps
                // partial (0,0) fixes from leaking out.
                if (dfm_.hasPosition() && on_telemetry_) on_telemetry_(t);
                decoded = true;
                frame_end = s + kDfmRawBits * spc_c;
                break;
            }
            if (decoded) break;
        }

        if (decoded) {
            lane.scan = static_cast<size_t>(std::ceil(frame_end));
            claimed = std::max<uint64_t>(claimed, lane.base + lane.scan);
        } else if (need_audio) {
            break; // retry at this sync once more audio arrives
        } else {
            // False sync or uncorrectable frame: resume one chip later so a
            // real header just past this trigger is still found.
            lane.scan = sync + chip;
        }
    }

    // Reclaim samples behind the scan cursor (keep a small guard for the
    // negative phase offsets of the fine search).
    const size_t guard = 4;
    if (lane.scan > guard) {
        const size_t drop = std::min(lane.scan - guard, laneSamples(lane));
        if (lane.mf) {
            lane.iq.erase(lane.iq.begin(),
                          lane.iq.begin() + static_cast<ptrdiff_t>(drop));
            for (auto& s : lane.mfsum) {
                s.erase(s.begin(), s.begin() + static_cast<ptrdiff_t>(drop));
            }
            // The prefix sums keep an absolute offset after trimming (all
            // uses are differences); rebase before it can cost precision.
            if (std::abs(lane.mfsum[0].empty() ? 0.0
                                               : lane.mfsum[0][0].real()) > 1e9 ||
                std::abs(lane.mfsum[0].empty() ? 0.0
                                               : lane.mfsum[0][0].imag()) > 1e9) {
                for (auto& s : lane.mfsum) {
                    if (s.empty()) continue;
                    const std::complex<double> off = s[0];
                    for (auto& v : s) v -= off;
                }
            }
        } else {
            lane.audio.erase(lane.audio.begin(),
                             lane.audio.begin() + static_cast<ptrdiff_t>(drop));
        }
        lane.scan -= drop;
        lane.base += drop;
    }
}

// ---------------------------------------------------------------------------
// Matched-filter lanes: non-coherent per-tone correlation on the channel IQ.
// ---------------------------------------------------------------------------

void MultiDemod::pushChannelIQ(const Complex* samples, size_t count,
                               double sampleRate) {
    if (samples == nullptr || count == 0 || !(sampleRate > 0.0)) return;
#if !SONDE_EMBEDDED
    // Reference profile: the AFSK lanes take the channel itself (their own
    // boxcar and double-precision discriminator, as the Kotlin chain does).
    if (afsk_) afsk_->pushChannelIq(samples, count, sampleRate);
#endif
    if (!other_enabled_) return;
    if (mf_rate_ != sampleRate) setupMfLanes(sampleRate);
#if SONDE_EMBEDDED
    for (auto& e : emb_mf_) {
        e.lane.pushIq(samples, count, dfm_sink_,
                      emb_claims_[static_cast<int>(e.profile->type)]);
    }
    return;
#endif
    for (auto& lane : mf_lanes_) pushMfLane(lane, samples, count);
}

void MultiDemod::setupMfLanes(double sampleRate) {
    mf_lanes_.clear();
    mf_rate_ = sampleRate;
    claim_end_.clear();
#if SONDE_EMBEDDED
    setupEmbeddedManchester(emb_mf_, EmbeddedManchesterLane::Mode::ChannelIq,
                            sampleRate);
    emb_claims_.clear();
    return;
#endif
    for (const auto& p : sondeProfiles()) {
        if (p.lineCoding != LineCoding::Manchester) continue; // 2FSK chips
        if (p.baudRate <= 0 || p.headerBits == nullptr || p.headerBitsLen <= 0)
            continue;
        const double spb = sampleRate / static_cast<double>(p.baudRate);
        if (spb < 2.0) continue; // undersampled for reliable slicing
        Lane lane;
        lane.profile = &p;
        lane.spb = spb;
        lane.mf = true;
        setupManchesterHeader(lane);
        mf_lanes_.push_back(std::move(lane));
    }
}

void MultiDemod::pushMfLane(Lane& lane, const Complex* samples, size_t count) {
    if (lane.spb < 2.0) return;
    // Tone tracking: fill one PSD block, estimate, then hold for a while so
    // the estimator's cost stays amortized to noise level. tone_buf only ever
    // holds a COPY — the same samples still flow into the lane below.
    if (lane.tone_refresh > 0.0) {
        lane.tone_refresh -= static_cast<double>(count);
    } else {
        const size_t take =
            std::min(kToneBlockSamples - lane.tone_buf.size(), count);
        lane.tone_buf.insert(lane.tone_buf.end(), samples, samples + take);
        if (lane.tone_buf.size() >= kToneBlockSamples) {
            estimateMfTones(lane);
            lane.tone_buf.clear();
            lane.tone_refresh = kToneHoldSeconds * mf_rate_;
        }
    }

    lane.iq.insert(lane.iq.end(), samples, samples + count);
    if (!lane.tones_valid) {
        // No tone estimate yet: keep just enough history that the block the
        // first estimate is made from is still decodable, and stay aligned
        // with the sibling FM lane's stream position.
        if (lane.iq.size() > kToneBlockSamples) {
            const size_t drop = lane.iq.size() - kToneBlockSamples;
            lane.iq.erase(lane.iq.begin(),
                          lane.iq.begin() + static_cast<ptrdiff_t>(drop));
            lane.base += drop;
        }
        return;
    }
    processManchesterLane(lane);
}

// Extend the per-tone complex prefix sums over newly arrived IQ. The mixers
// are recursive phasors — one complex multiply per sample per tone, phase-
// continuous across blocks and across tone re-estimates (only the step
// changes). Correlation is non-coherent (window magnitudes), so absolute
// mixer phase is immaterial.
void MultiDemod::updateMfSums(Lane& lane) {
    for (int t = 0; t < 2; ++t) {
        auto& s = lane.mfsum[t];
        if (s.empty()) s.emplace_back(0.0, 0.0);
        s.reserve(lane.iq.size() + 1);
        for (size_t i = s.size() - 1; i < lane.iq.size(); ++i) {
            lane.mfphase[t] *= lane.mfstep[t];
            const std::complex<double> x(lane.iq[i].real(), lane.iq[i].imag());
            s.push_back(s.back() + x * lane.mfphase[t]);
        }
        // Bound the recursive phasor's magnitude drift.
        const double m = std::abs(lane.mfphase[t]);
        if (m > 0.0) lane.mfphase[t] /= m;
    }
}

// Estimate the two FSK tone frequencies from the channel PSD: Hann-windowed
// Welch periodogram, strongest bin plus the strongest bin at a plausible
// 2FSK shift from it, each refined by parabolic interpolation. Keeps the
// previous estimate when no plausible pair is found.
bool MultiDemod::estimateMfTones(Lane& lane) {
    constexpr size_t n = kToneFftSize;
    const size_t segs = lane.tone_buf.size() / n;
    if (segs == 0 || !(mf_rate_ > 0.0)) return false;
    const double binHz = mf_rate_ / static_cast<double>(n);

    static thread_local std::vector<double> win;
    if (win.size() != n) {
        win.resize(n);
        for (size_t i = 0; i < n; ++i) {
            win[i] = 0.5 - 0.5 * std::cos(2.0 * kPi * static_cast<double>(i) /
                                          static_cast<double>(n - 1));
        }
    }
    std::vector<double> psd(n, 0.0);
    std::vector<std::complex<double>> work(n);
    for (size_t seg = 0; seg < segs; ++seg) {
        const Complex* src = lane.tone_buf.data() + seg * n;
        for (size_t i = 0; i < n; ++i) {
            work[i] = std::complex<double>(src[i].real(), src[i].imag()) * win[i];
        }
        fftRadix2(work.data(), n);
        for (size_t k = 0; k < n; ++k) psd[k] += std::norm(work[k]);
    }

    // FFT bin k -> baseband frequency (bins above n/2 are negative freqs).
    auto binFreq = [&](size_t k) {
        const double kf = (k < n / 2) ? static_cast<double>(k)
                                      : static_cast<double>(k) -
                                            static_cast<double>(n);
        return kf * binHz;
    };
    const double searchHz = std::min(kToneSearchHz, 0.45 * mf_rate_);
    auto pickPeak = [&](double excludeHz, bool haveExclude) {
        ptrdiff_t best = -1;
        for (size_t k = 0; k < n; ++k) {
            const double f = binFreq(k);
            if (std::abs(f) > searchHz) continue;
            if (haveExclude && std::abs(f - excludeHz) < kToneMinSepHz) continue;
            if (best < 0 || psd[k] > psd[static_cast<size_t>(best)]) {
                best = static_cast<ptrdiff_t>(k);
            }
        }
        return best;
    };
    auto refine = [&](size_t k) {
        // Parabolic interpolation over the peak bin and its neighbours.
        const double p0 = psd[(k + n - 1) % n];
        const double p1 = psd[k];
        const double p2 = psd[(k + 1) % n];
        const double denom = p0 - 2.0 * p1 + p2;
        double d = (denom != 0.0) ? 0.5 * (p0 - p2) / denom : 0.0;
        if (d > 0.5) d = 0.5;
        if (d < -0.5) d = -0.5;
        return binFreq(k) + d * binHz;
    };

    const ptrdiff_t b1 = pickPeak(0.0, false);
    if (b1 < 0) return false;
    const double f1 = refine(static_cast<size_t>(b1));
    const ptrdiff_t b2 = pickPeak(f1, true);
    if (b2 < 0) return false;
    const double f2 = refine(static_cast<size_t>(b2));
    if (std::abs(f1 - f2) > kToneMaxSepHz) return false;

    lane.tone_hi_hz = std::max(f1, f2);
    lane.tone_lo_hz = std::min(f1, f2);
    const double wh = -2.0 * kPi * lane.tone_hi_hz / mf_rate_;
    const double wl = -2.0 * kPi * lane.tone_lo_hz / mf_rate_;
    lane.mfstep[0] = std::complex<double>(std::cos(wh), std::sin(wh));
    lane.mfstep[1] = std::complex<double>(std::cos(wl), std::sin(wl));
    lane.tones_valid = true;
    return true;
}

#if SONDE_EMBEDDED
// ---------------------------------------------------------------------------
// Embedded profile lanes.
// ---------------------------------------------------------------------------

// Header-search grid density (sub-slots per chip) of the two DFM lanes.
#ifndef SONDE_DFM_FM_PHASES
#define SONDE_DFM_FM_PHASES 4
#endif
#ifndef SONDE_DFM_IQ_PHASES
#define SONDE_DFM_IQ_PHASES 4
#endif

void MultiDemod::setupEmbeddedManchester(std::vector<EmbeddedManchester>& lanes,
                                         EmbeddedManchesterLane::Mode mode,
                                         double sampleRate) {
    // Same rate (a reset/retune or a re-enable): keep the configured lanes
    // and only clear their stream state -- rebuilding them redesigns the
    // FFT tables in double (~2.6 M RV32 instructions per IQ lane).
    if (!lanes.empty() && lanes.front().lane.sampleRate() == sampleRate) {
        for (auto& e : lanes) e.lane.reset();
        return;
    }
    lanes.clear();
    for (const auto& p : sondeProfiles()) {
        if (p.lineCoding != LineCoding::Manchester) continue;
        if (p.baudRate <= 0 || p.headerBits == nullptr || p.headerBitsLen <= 0)
            continue;
        EmbeddedManchester e;
        e.profile = &p;
        const int phases = (mode == EmbeddedManchesterLane::Mode::Audio)
                               ? SONDE_DFM_FM_PHASES
                               : SONDE_DFM_IQ_PHASES;
        if (!e.lane.configure(mode, sampleRate, p.baudRate, p.headerBits,
                              p.headerBitsLen, phases)) {
            continue; // undersampled or unusable header: no lane (reference rule)
        }
        lanes.push_back(std::move(e));
    }
}

// Same decode/publish rule as the reference Manchester lane: stamp the frame
// slot, decode, publish once both position channels have been seen.
bool MultiDemod::DfmFrameSink::tryManchesterFrame(const uint8_t* bits,
                                                  size_t nbits, int64_t slot) {
    owner_.dfm_.noteFrameSlot(slot);
    Telemetry t;
    if (!owner_.dfm_.decodeBits(bits, nbits, t)) return false;
    if (owner_.dfm_.hasPosition() && owner_.on_telemetry_) owner_.on_telemetry_(t);
    return true;
}

// Streaming integrate-and-dump at the lane's chip rate: chip k integrates
// samples [floor(k*spb), floor((k+1)*spb)) of the stream (the reference
// lane's windows), summed in float, sliced on the sign (+deviation = 1).
void MultiDemod::pushLaneEmbedded(Lane& lane, const float* samples,
                                  size_t count) {
    // Per sample: one float add and a countdown; per chip: the decision,
    // the packed register, and the next chip length from the Q24 clock.
    float acc = lane.e_acc;
    uint32_t left = lane.e_left;
    uint32_t reg = lane.e_reg;
    for (size_t i = 0; i < count; ++i) {
        acc += samples[i];
        if (--left != 0) continue;
        const uint8_t bit = acc > 0.0f ? 1u : 0u;
        lane.bits.push_back(bit);
        reg = (reg << 1) | bit;
        lane.e_regs.push_back(reg);
        acc = 0.0f;
        const uint64_t endPrev = lane.e_end_q >> 24;
        lane.e_end_q += lane.e_step_q;
        left = static_cast<uint32_t>((lane.e_end_q >> 24) - endPrev);
    }
    lane.e_acc = acc;
    lane.e_left = left;
    lane.e_reg = reg;
    processLaneEmbedded(lane);
}

// processLane with the 32-chip header test as XOR + popcount: the reference
// early-out loop accepts exactly when mismatches <= 2 or agreements <= 2
// (both counts are monotone in the prefix length), i.e. Hamming distance to
// the header <= 2 in either polarity.
void MultiDemod::processLaneEmbedded(Lane& lane) {
    const SondeProfile& p = *lane.profile;
    const size_t hlen = static_cast<size_t>(p.headerBitsLen);
    if (hlen != 32) {
        processLane(lane);
        return;
    }
    uint32_t hdr = 0;
    for (size_t i = 0; i < hlen; ++i) hdr = (hdr << 1) | (p.headerBits[i] == '1');
    const size_t total = lane.bits.size();
    while (lane.scanned + hlen <= total) {
        const uint32_t x = lane.e_regs[lane.scanned + hlen - 1] ^ hdr;
        uint32_t y = x & (x - 1u);
        const bool fewMismatch = (y & (y - 1u)) == 0u;  // popcount(x) <= 2
        const uint32_t xi = ~x;
        y = xi & (xi - 1u);
        const bool fewAgree = (y & (y - 1u)) == 0u;     // popcount(~x) <= 2
        if (!fewMismatch && !fewAgree) {
            ++lane.scanned;
            continue;
        }
        size_t advance = 1;
        if (!tryLaneFrameAt(lane, lane.scanned, advance)) break; // need bits
        lane.scanned += advance;
    }
    if (lane.scanned > 0) {
        const auto drop = static_cast<ptrdiff_t>(
            std::min(lane.scanned, lane.bits.size()));
        lane.bits.erase(lane.bits.begin(), lane.bits.begin() + drop);
        lane.e_regs.erase(lane.e_regs.begin(), lane.e_regs.begin() + drop);
        lane.scanned = 0;
    }
}
#endif // SONDE_EMBEDDED

// ---------------------------------------------------------------------------
// Failed-frame capture control (C linkage).
//
// Process-global development toggle for the checksum-failed M10/M20 frame
// emission above; default OFF. A process-wide development-tap control, not
// per-context decode configuration. sonde.h declares the setter,
// sonde_set_failed_frame_capture(); the getter is not in the header, and a
// consumer that wants it declares it itself:
//
//     extern "C" int  sonde_get_failed_frame_capture(void);
//
// Thread-safe (relaxed atomic); may be called at any time, from any thread,
// with or without a live sonde_context. Turning it off takes effect on the
// next failed decode — a frame already being emitted completes normally.
// ---------------------------------------------------------------------------
extern "C" void sonde_set_failed_frame_capture(int enabled) {
    g_failed_frame_capture.store(enabled != 0, std::memory_order_relaxed);
}

extern "C" int sonde_get_failed_frame_capture(void) {
    return g_failed_frame_capture.load(std::memory_order_relaxed) ? 1 : 0;
}

} // namespace sonde
