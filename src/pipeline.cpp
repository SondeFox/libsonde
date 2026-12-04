// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "pipeline.h"
#include "amateur_lanes.h"
#include "channelizer.h"
#include "multi_demod.h"
#include "numeric_profile.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>

#if SONDE_EMBEDDED
// Embedded profile: explicit fused multiply-adds only (see channelizer.cpp).
#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif
#endif

namespace sonde {

namespace {

#if SONDE_EMBEDDED
// Fast atan2 for the embedded discriminator: octant
// reduction plus an odd degree-9 polynomial for atan on [0, 1], fitted on
// a minimax sweep; max error 1.2e-5 rad (budget 0.01 rad).
// Single-precision IEEE ops and explicit fmas only: deterministic.
//
// Always inlined into the discriminator loop, its only caller. Left to
// itself GCC kept it a function on the ESP32-S3: a call per channel sample
// in every chain, with the arguments moved through integer registers, seven
// live values spilled around it and the five coefficients loaded again each
// time. Inlining changes none of the operations.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((always_inline))
#endif
inline float fastAtan2(float y, float x) {
    constexpr float kPi = 3.14159265358979f;
    constexpr float kPiOver2 = 1.57079632679490f;
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = std::max(ax, ay), mn = std::min(ax, ay);
    if (!(mx > 0.0f)) return 0.0f;
    const float z = mn / mx;
    const float s = z * z;
    float p = 0.0208449587225914f;
    p = std::fma(p, s, -0.0851560533046722f);
    p = std::fma(p, s, 0.180159121751785f);
    p = std::fma(p, s, -0.330304741859436f);
    p = std::fma(p, s, 0.999866306781769f);
    float a = p * z;
    if (ay > ax) a = kPiOver2 - a;
    if (x < 0.0f) a = kPi - a;
    return (y < 0.0f) ? -a : a;
}
#endif
// Offsets below this are treated as zero: the fast path skips the per-sample
// NCO multiply, so the tuned-to-target configuration (hardware tune ==
// target == pushed cf) stays bit-identical to the untranslated chain.
constexpr double kMinMixOffsetHz = 1.0;
// After a CRC-valid frame pins a band sweep, resume sweeping once this much
// signal time (sample-clock, not wall-clock, so file replay stays
// deterministic) passes with no further valid frame.
constexpr double kLockLossSeconds = 12.0;
} // namespace

// ---------------------------------------------------------------------------
// Pipeline::Impl — the actual DSP chain state.
//
// Float IQ input -> Channelizer (complex-NCO translate of the target to DC +
// decimating channel-select low-pass, ~96 kHz complex channel out) ->
// differential FM demod -> leaky audio-DC removal -> MultiDemod (the single
// demod/dispatch layer: clock recovery + header correlation + frame decode
// for RS41/DFM/M10/M20). Telemetry flows out via the telemetry callback.
//
// The channel filter ahead of the discriminator is load-bearing: a
// differential FM demod fed the raw passband locks onto the strongest
// carrier anywhere in it and integrates the full passband's noise, so weak
// sondes are never decodable without it.
// ---------------------------------------------------------------------------
struct Pipeline::Impl {
    // FM demod state (runs at the channelizer's output rate).
    Complex prev = {1.0f, 0.0f};
    double  dc_audio = 0.0;          // leaky DC estimate of demod output
#if SONDE_EMBEDDED
    float   dc_audio_f = 0.0f;       // embedded: float DC tracker
#endif
    bool    other_decoders = true;   // non-RS41 lanes want the channel IQ
    static constexpr double dc_alpha = 1e-3;
    Complex dc_iq = {0.0f, 0.0f};    // narrow IQ DC notch on the 96 kHz channel
    // ~4.6 Hz notch at 96 kHz: removes an in-channel DC offset (e.g. an
    // RTL-SDR center spike when the sonde is tuned to DC) up to ~2x the
    // carrier, while sitting far below the sonde's baseband energy so it
    // costs no measurable decode margin (a wider notch, e.g. 1e-3 / ~15 Hz,
    // clips the GFSK's low-frequency runs and loses ~6 dB — measured).
    static constexpr float chan_dc_alpha = 3e-4f;
    double  input_rate = 48000.0;

    // Channel-select front end (NCO + decimating low-pass) and its output
    // scratch buffer.
    Channelizer chan;
    std::vector<Complex> chan_out;
    std::vector<Complex> chan_notched; // DC-notched channel (per-block scratch)
    // Per-chain scratch reused across pushes (no per-push heap traffic once
    // the first block has sized them).
    std::vector<float> audio;          // discriminator output block
    std::vector<Complex> int16_iq;     // pushIQInt16 conversion block
    double nco_offset_hz = 0.0;      // offset the channelizer NCO applies

    // Frequency sitting at DC of the demod chain for the current block.
    // Stamped into outgoing telemetry that carries no frequency of its own.
    double listen_hz = 0.0;

    // Scan plan: written from the app thread, copied per block on the worker.
    std::mutex plan_mu;
    ScanPlan plan;
    bool plan_changed = false;

    // Band-sweep runtime state (worker thread only).
    int    scan_step = -1;             // current step index; -1 = not started
    double dwell_remaining = 0.0;      // samples left at the current step
    bool   locked = false;             // holding on a CRC-valid frequency
    double held_hz = 0.0;              // frequency held while locked
    double samples_since_frame = 0.0;  // samples since the last valid frame

    // Multi-type demodulator: the sole demod path. Detects and decodes
    // RS41/DFM/M10/M20 behind one clock-recovery/header-detection layer.
    MultiDemod multi;

    // Advance the band sweep by one block and return the frequency to listen
    // on. Dwell is counted in samples so replay is deterministic.
    double scanListen(const ScanPlan& p, double sr, size_t count,
                      double passband_cf);
};

double Pipeline::Impl::scanListen(const ScanPlan& p, double sr, size_t count,
                                  double passband_cf) {
    if (locked) {
        samples_since_frame += static_cast<double>(count);
        if (samples_since_frame < kLockLossSeconds * sr) return held_hz;
        locked = false;               // lock lost: resume the sweep
        dwell_remaining = 0.0;
    }
    const int nsteps =
        static_cast<int>(std::floor((p.stop_hz - p.start_hz) / p.step_hz)) + 1;
    if (nsteps < 1) return p.start_hz;
    if (scan_step < 0 || dwell_remaining <= 0.0) {
        // Advance to the next step that falls inside the pushed passband
        // (|f - cf| <= sr/2); steps beyond Nyquist cannot be reached by a
        // digital retune. If no step qualifies, the caller's offset clamp
        // falls back to the passband center.
        int k = scan_step;
        for (int tries = 0; tries < nsteps; ++tries) {
            k = (k + 1) % nsteps;
            if (std::abs(p.start_hz + k * p.step_hz - passband_cf) <= sr * 0.5)
                break;
        }
        scan_step = (k < 0) ? 0 : k;
        dwell_remaining = p.dwell_ms * 1e-3 * sr;
    }
    dwell_remaining -= static_cast<double>(count);
    return p.start_hz + scan_step * p.step_hz;
}

Pipeline::Pipeline() : impl_(std::make_unique<Impl>()) {
    // MultiDemod handles RS41/DFM/M10/M20; forward any telemetry it emits.
    impl_->multi.setTelemetryCallback([this](const Telemetry& t) {
        if (t.crc_ok) {
            // A valid frame pins an active band sweep to this frequency.
            impl_->locked = true;
            impl_->held_hz = impl_->listen_hz;
            impl_->samples_since_frame = 0.0;
        }
        if (t.frequency_hz == 0.0 && impl_->listen_hz > 0.0) {
            // Decoder did not measure a frequency: stamp the frequency the
            // pipeline is listening on so consumers see a real value.
            Telemetry stamped = t;
            stamped.frequency_hz = impl_->listen_hz;
            if (on_telemetry_) on_telemetry_(stamped);
            return;
        }
        if (on_telemetry_) on_telemetry_(t);
    });
}
Pipeline::~Pipeline() = default;

void Pipeline::setDecodersEnabled(bool rs41Enabled, bool otherDecodersEnabled,
                                  bool afskEnabled) {
    impl_->multi.setDecodersEnabled(rs41Enabled, otherDecodersEnabled,
                                    afskEnabled);
    // The channel copy feeds the matched-filter lanes and, in the reference
    // profile, the AFSK lanes' own channel boxcar and discriminator (the
    // embedded AFSK lanes run from the discriminator audio alone).
#if SONDE_EMBEDDED
    impl_->other_decoders = otherDecodersEnabled;
#else
    impl_->other_decoders = otherDecodersEnabled || afskEnabled;
#endif
}

void Pipeline::setAmateurEnabled(bool horusEnabled, bool rttyEnabled) {
    impl_->multi.setAmateurEnabled(horusEnabled, rttyEnabled);
}

void Pipeline::setHorusPayloadIds(std::shared_ptr<const HorusPayloadIdTable> table) {
    impl_->multi.setHorusPayloadIds(std::move(table));
}

const AmateurLanes* Pipeline::amateurLanes() const {
    return impl_->multi.amateurLanes();
}

void Pipeline::setWallClock(std::function<int64_t()> nowMs) {
    impl_->multi.setWallClock(std::move(nowMs));
}

const AfskLanes* Pipeline::afskLanes() const {
    return impl_->multi.afskLanes();
}

void Pipeline::applyDecoderRequest() {
    const int req = decoders_req_.exchange(-1, std::memory_order_relaxed);
    if (req < 0) return;
    setDecodersEnabled((req & 1) != 0, (req & 2) != 0, (req & 4) != 0);
    setAmateurEnabled((req & 8) != 0, (req & 16) != 0);
}

double Pipeline::channelRateHz() const {
    return impl_->chan.outputRate();
}

void Pipeline::setScanPlan(const ScanPlan& plan) {
    std::lock_guard<std::mutex> lk(impl_->plan_mu);
    impl_->plan = plan;
    impl_->plan_changed = true;
}

void Pipeline::pushIQInt16(const int16_t* iq, size_t count, double sr, double cf) {
    if (count == 0) return;
#if SONDE_EMBEDDED
    // Embedded profile: the channelizer takes int16 directly (integer mix +
    // CIC, Int16CicMixer) instead of a float copy of the block.
    pushIQ(nullptr, iq, count, sr, cf);
    return;
#endif
    std::vector<Complex>& cplx = impl_->int16_iq;
    cplx.resize(count);
    const float scale = 1.0f / 32768.0f;
    for (size_t i = 0; i < count; ++i) {
        cplx[i] = Complex(static_cast<float>(iq[2 * i])     * scale,
                          static_cast<float>(iq[2 * i + 1]) * scale);
    }
    pushIQFloat(cplx.data(), count, sr, cf);
}

void Pipeline::pushIQFloat(const Complex* samples, size_t count, double sr, double cf) {
    pushIQ(samples, nullptr, count, sr, cf);
}

void Pipeline::pushIQ(const Complex* samples, const int16_t* iq16, size_t count,
                      double sr, double cf) {
    if (count == 0) return;
    applyDecoderRequest();
    impl_->input_rate = sr;

    const double target = center_hz_.load(std::memory_order_relaxed);
    // Center of the incoming IQ passband; a push cf > 0 overrides, otherwise
    // assume the passband is centered on the target.
    const double passband_cf = (cf > 0.0) ? cf : target;

    ScanPlan plan;
    {
        std::lock_guard<std::mutex> lk(impl_->plan_mu);
        plan = impl_->plan;
        if (impl_->plan_changed) {
            impl_->plan_changed = false;
            impl_->scan_step = -1;
            impl_->dwell_remaining = 0.0;
            impl_->locked = false;
        }
    }

    double listen = target;
    if (plan.mode == ScanMode::Band && plan.stop_hz > plan.start_hz &&
        plan.step_hz > 0.0 && plan.dwell_ms > 0.0) {
        listen = impl_->scanListen(plan, sr, count, passband_cf);
    }

    // Digital translation: bring `listen` to DC when it differs from the
    // pushed passband center. An offset beyond Nyquist cannot be synthesized
    // from this passband — fall back to decoding at the passband center
    // (matches hosts that hardware-tune so the target already sits at DC).
    double offset = listen - passband_cf;
    if (std::abs(offset) > sr * 0.5) {
        offset = 0.0;
        listen = passband_cf;
    }
    // A materially different listen frequency is a NEW signal: nothing the
    // decoders accumulated from the previous one may survive onto it. The
    // DFM decoder keeps a cross-frame accumulator (accepted/CONFIRMED serial,
    // position), the RS41 decoder its calibration store — carried across a
    // retune they would stamp the OLD sonde's confirmed serial (or convert
    // the new sonde's PTU with the old calibration) onto the NEW sonde's
    // telemetry, and the SondeHub uploader trusts the confirmed flag. The
    // 1 Hz threshold matches the context's kSameTargetHz, so a chain can
    // never keep decoder state while its lock counters report a retune; a
    // same-frequency (no-op) retune resets nothing. This runs on the push
    // thread — the only thread that touches `multi` — so it cannot race the
    // demod below. Distinct from the NCO-offset reset underneath: a hardware
    // retune that KEEPS the target (passband moved, listen unchanged) must
    // reset the channel/demod state but NOT the decoders (same sonde).
    if (impl_->listen_hz > 0.0 &&
        std::abs(listen - impl_->listen_hz) >= kMinMixOffsetHz) {
        impl_->multi.reset();
    }
    if (std::abs(offset - impl_->nco_offset_hz) >= kMinMixOffsetHz) {
        // Retune: restart the demod state so the previous channel's phase/DC
        // estimates don't smear into the new one. The channelizer resets its
        // own NCO/filter/decimation state when configure() below sees the
        // new offset.
        impl_->nco_offset_hz = offset;
        impl_->prev = Complex(1.0f, 0.0f);
        impl_->dc_iq = Complex(0.0f, 0.0f);
        impl_->dc_audio = 0.0;
#if SONDE_EMBEDDED
        impl_->dc_audio_f = 0.0f;
#endif
    }
    impl_->listen_hz = listen;
    impl_->multi.setListenFrequency(listen);

    // Channel selection first: NCO-shift the listen frequency to DC and
    // decimate through the channel-select low-pass to ~96 kHz, so the
    // discriminator below only ever sees the isolated channel (never the
    // whole passband). At input rates already at or below the channel rate
    // this is a pass-through.
    // Channel half-bandwidth = requested total BW / 2, clamped to a sane range
    // (the FM demod needs some channel; the widest sonde is ~48 kHz).
    const double cutoff = std::min(std::max(
        channel_bw_hz_.load(std::memory_order_relaxed) * 0.5, 2000.0), 48000.0);
    impl_->chan.setDemodRateHint(demod_rate_hz_.load(std::memory_order_relaxed));
    impl_->chan.configure(sr, impl_->nco_offset_hz, cutoff);
    impl_->chan_out.clear();
#if SONDE_EMBEDDED
    if (iq16 != nullptr) {
        impl_->chan.processInt16(iq16, count, impl_->chan_out);
    } else {
        impl_->chan.process(samples, count, impl_->chan_out);
    }
#else
    (void)iq16;
    impl_->chan.process(samples, count, impl_->chan_out);
#endif
    const double out_rate = impl_->chan.outputRate();

    // The Amateur lanes (Horus 4FSK, RTTY) are narrow tone receivers: they
    // take the channel itself, before the DC notch (one of their tones may
    // sit on DC) and never the discriminator audio. Both numeric profiles.
    // Stage counters 5 (Horus) and 6 (RTTY) are taken inside
    // AmateurLanes::pushChannelIq, one per receiver.
    if (impl_->multi.amateurEnabled()) {
        impl_->multi.pushAmateurIQ(impl_->chan_out.data(), impl_->chan_out.size(), out_rate);
    }

    // FM-demodulate the decimated channel; MultiDemod derives per-type
    // samples-per-bit from whatever rate it sees. A NARROW (~4.6 Hz) IQ DC
    // notch runs on the channel first: off-channel LO leakage is already gone
    // (the channel filter removed it), but an *in-channel* DC offset — an
    // RTL-SDR center spike when the sonde is tuned to DC — survives the filter
    // at unity gain and would capture the discriminator. The notch is kept far
    // below the sonde's baseband energy so it does not cost decode margin (see
    // chan_dc_alpha). The leaky post-discriminator DC removal below still
    // absorbs the audio bias of an off-tune sonde.
    std::vector<float>& audio = impl_->audio;
    const size_t nchan = impl_->chan_out.size();
    // The channel copy only feeds the non-RS41 matched-filter lanes; an
    // RS41-only chain skips it (output-identical: MultiDemod ignores it).
    const bool keep_channel = impl_->other_decoders;
    impl_->chan_notched.clear();
#if SONDE_EMBEDDED
    // Embedded discriminator: float DC trackers, fast
    // atan2, explicit fmas. Both trackers keep the time constants (seconds)
    // the reference chain has for this input rate: the per-sample alphas
    // apply at the reference channel rate, so a lower embedded demod rate
    // (e.g. 48 kS/s) scales them up by the rate ratio.
    audio.resize(nchan);
    if (keep_channel) impl_->chan_notched.resize(nchan);
    SONDE_PROF_BEGIN
    {
        const double ref_rate =
            sr / static_cast<double>(Channelizer::decimationFor(sr));
        const float rate_scale = static_cast<float>(ref_rate / out_rate);
        // A host that
        // pushes a channel it translated to DC from an offset tune has no
        // receiver DC at the target, and the notch would only subtract the
        // signal's own carrier line: a GFSK sonde within ~1 Hz of the target
        // that sends a long alternating run puts ~0.8 of its amplitude into
        // that line, the notch learns it, and the frame after the run
        // (header first) is discriminated against that offset until the
        // tracker decays (0.14 s at 24 kS/s). Off: the tracker stays at
        // exactly 0, so y == x.
        const bool notch = iq_dc_notch_.load(std::memory_order_relaxed);
        const float a_iq = notch ? Impl::chan_dc_alpha * rate_scale : 0.0f;
        const float a_au = static_cast<float>(Impl::dc_alpha) * rate_scale;
        float dcr = notch ? impl_->dc_iq.real() : 0.0f, dci = notch ? impl_->dc_iq.imag() : 0.0f;
        float pr = impl_->prev.real(), pi = impl_->prev.imag();
        float dca = impl_->dc_audio_f;
        const Complex* in = impl_->chan_out.data();
        Complex* notched = impl_->chan_notched.data();
        float* out = audio.data();
        // Per sample: the notch, g = y * conj(prev), its angle, the audio DC
        // tracker. The angle needs a float division, which is a library call
        // on a target without a divide instruction (the ESP32-S3), and every
        // value a loop keeps in a float register has to be saved and
        // restored around such a call. So the samples go through in short
        // runs, each in two loops: the first does everything up to g and
        // calls nothing, the second takes the angles with only the audio
        // tracker to carry. Each sample sees the same operations on the same
        // values in the same order as in one loop.
        constexpr size_t kRun = 32;
        float g_re[kRun], g_im[kRun];
        for (size_t at = 0; at < nchan; at += kRun) {
            const size_t run = std::min(kRun, nchan - at);
            for (size_t j = 0; j < run; ++j) {
                const float xr = in[at + j].real(), xi = in[at + j].imag();
                dcr = std::fma(xr - dcr, a_iq, dcr);
                dci = std::fma(xi - dci, a_iq, dci);
                const float yr = xr - dcr, yi = xi - dci;
                if (keep_channel) notched[at + j] = Complex(yr, yi);
                // g = y * conj(prev)
                g_re[j] = std::fma(yr, pr, yi * pi);
                g_im[j] = std::fma(yi, pr, -(yr * pi));
                pr = yr;
                pi = yi;
            }
            for (size_t j = 0; j < run; ++j) {
                const float phase = fastAtan2(g_im[j], g_re[j]);
                dca = std::fma(phase - dca, a_au, dca);
                out[at + j] = phase - dca;
            }
        }
        impl_->dc_iq = Complex(dcr, dci);
        impl_->prev = Complex(pr, pi);
        impl_->dc_audio_f = dca;
    }
#else
    audio.clear();
    audio.reserve(nchan);
    if (keep_channel) impl_->chan_notched.reserve(nchan);
    for (Complex x : impl_->chan_out) {
        impl_->dc_iq = Complex(
            impl_->dc_iq.real() + (x.real() - impl_->dc_iq.real()) * Impl::chan_dc_alpha,
            impl_->dc_iq.imag() + (x.imag() - impl_->dc_iq.imag()) * Impl::chan_dc_alpha);
        x -= impl_->dc_iq;
        if (keep_channel) impl_->chan_notched.push_back(x);
        Complex g = x * std::conj(impl_->prev);
        float phase = std::atan2(g.imag(), g.real());
        impl_->prev = x;
        impl_->dc_audio += (static_cast<double>(phase) - impl_->dc_audio) * Impl::dc_alpha;
        audio.push_back(static_cast<float>(static_cast<double>(phase) - impl_->dc_audio));
    }
#endif
    // A channel sample that is not a number, or an infinity, leaves the
    // leaky trackers above not finite, and they would stay so: every later
    // sample of every later block would come out as "not a number" and the
    // chain would never decode again, while each push still reported
    // success. The trackers are looked at once per block (five isfinite
    // calls), not once per sample. When one of them is not finite: start the
    // trackers and the channel filter afresh, as after a retune (the
    // filter's history still holds the sample and would hand it to the next
    // block), and give the lanes silence in place of what could not be
    // computed. What the signal loses is everything from the sample to the
    // end of this block, so the loss grows with the size of the push. A
    // sample in the last decimation step of a block has reached no output of
    // that block: the trackers are still finite here, and it is the block
    // after it that is lost in this way. A finite sample so large that the
    // discriminator's product of two channel samples overflows a float
    // (beyond about 1e19 times full scale) is the same as an infinity here.
    // Blocks of samples anywhere near full scale never get here, so nothing
    // changes for them.
    {
        const auto finite = [](float re, float im) {
            return std::isfinite(re) && std::isfinite(im);
        };
#if SONDE_EMBEDDED
        const bool audio_dc_ok = std::isfinite(impl_->dc_audio_f);
#else
        const bool audio_dc_ok = std::isfinite(impl_->dc_audio);
#endif
        if (!audio_dc_ok || !finite(impl_->prev.real(), impl_->prev.imag()) ||
            !finite(impl_->dc_iq.real(), impl_->dc_iq.imag())) {
            impl_->prev = Complex(1.0f, 0.0f);
            impl_->dc_iq = Complex(0.0f, 0.0f);
            impl_->dc_audio = 0.0;
#if SONDE_EMBEDDED
            impl_->dc_audio_f = 0.0f;
#endif
            impl_->chan.reset();
            for (float& a : audio) {
                if (!std::isfinite(a)) a = 0.0f;
            }
            for (Complex& c : impl_->chan_notched) {
                if (!finite(c.real(), c.imag())) c = Complex(0.0f, 0.0f);
            }
        }
    }
    // The matched-filter lanes see the DC-notched channel BEFORE the audio is
    // pushed: the per-tone correlator front end decodes 2FSK a few dB deeper
    // than the discriminator, so it gets first claim on each frame and the
    // discriminator lane picks up whatever it misses (see MultiDemod).
#if SONDE_EMBEDDED
    SONDE_PROF(2); // discriminator
#endif
    if (keep_channel) {
        impl_->multi.pushChannelIQ(impl_->chan_notched.data(),
                                   impl_->chan_notched.size(), out_rate);
    }
#if SONDE_EMBEDDED
    SONDE_PROF(3); // matched-filter lanes (DFM, M10/M20)
#endif
    impl_->multi.pushAudio(audio.data(), audio.size(), out_rate);
#if SONDE_EMBEDDED
    SONDE_PROF(4); // audio lanes (RS41, and the others' discriminator lanes)
#endif

    if (on_stats_) {
        DecoderStats s{};
        s.frames_decoded = impl_->multi.framesEmitted();
        on_stats_(s);
    }
}

void Pipeline::pushFMAudio(const float* samples, size_t count, double sr) {
    // Replay path: no passband, no sweep. Telemetry is stamped with the
    // configured target frequency.
    applyDecoderRequest();
    const double listen = center_hz_.load(std::memory_order_relaxed);
    // Same retune rule as the IQ path: a new listen frequency is a new
    // signal, so the decoders' cross-frame state must not survive onto it.
    if (impl_->listen_hz > 0.0 &&
        std::abs(listen - impl_->listen_hz) >= kMinMixOffsetHz) {
        impl_->multi.reset();
    }
    impl_->listen_hz = listen;
    impl_->multi.setListenFrequency(listen);
    impl_->multi.pushAudio(samples, count, sr);
    if (on_stats_) {
        DecoderStats s{};
        s.frames_decoded = impl_->multi.framesEmitted();
        on_stats_(s);
    }
}

void Pipeline::pushRadioSymbols(const RadioSymbols& in) {
    applyDecoderRequest();
    const double listen = center_hz_.load(std::memory_order_relaxed);
    // The retune rule of the FM audio path: a new listen frequency is a new
    // signal, so no cross-frame decoder state survives onto it. An AFC trim
    // of the radio arrives in in.freq_error_hz and never moves `listen`.
    if (impl_->listen_hz > 0.0 &&
        std::abs(listen - impl_->listen_hz) >= kMinMixOffsetHz) {
        impl_->multi.reset();
    }
    impl_->listen_hz = listen;
    impl_->multi.pushRadioSymbols(in);
    if (on_stats_) {
        DecoderStats s{};
        s.frames_decoded = impl_->multi.framesEmitted();
        on_stats_(s);
    }
}

} // namespace sonde
