// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// C ABI for libsonde. Maps the opaque sonde_context (defined in sonde.h) onto
// the C++ sonde::Context and copies POD structs across the boundary.

#include <sonde.h>

#include "context.h"
#include "types.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <limits>
#include <string>
#include <type_traits>

struct sonde_context_s {
    sonde::Config  cfg;
    sonde_sample_format cfg_sample_format = SONDE_SAMPLE_FLOAT32_IQ;
    // Storage for the most recently emitted telemetry/chase so the C event
    // pointers stay valid for the duration of a callback.
    sonde_telemetry   last_telemetry{};
    sonde_chase_state last_chase{};
    std::string       last_previous_serial;  // backs sonde_event::previous_serial
    sonde_event_cb    cb = nullptr;
    void*             user = nullptr;
    // Set when something was thrown out of the decoders of a context without
    // a worker thread (sonde.h, "When memory runs out"): they stopped in the
    // middle of a block and are not to be entered again. Never cleared.
    std::atomic<bool> failed{false};
    // Members are destroyed in reverse declaration order. Keep Context LAST
    // so its destructor drains/joins the worker while every callback backing
    // field above is still alive; only then may strings/POD storage disappear.
    std::unique_ptr<sonde::Context> impl;

    // Keep the safety order explicit as well as structural: destructor-body
    // code runs before member destruction, so future member reordering cannot
    // make callback storage disappear before the worker is joined.
    ~sonde_context_s() { impl.reset(); }
};

static_assert(sonde::Context::kMaxScanChains == SONDE_MAX_SCAN_CHAINS,
              "C ABI chain cap must match the internal cap");

static sonde_type toC(sonde::Type t) {
    switch (t) {
        case sonde::Type::RS41:    return SONDE_TYPE_RS41;
        case sonde::Type::RS92:    return SONDE_TYPE_RS92;
        case sonde::Type::DFM:     return SONDE_TYPE_DFM;
        case sonde::Type::DFM06:   return SONDE_TYPE_DFM06;
        case sonde::Type::DFM09:   return SONDE_TYPE_DFM09;
        case sonde::Type::DFM17:   return SONDE_TYPE_DFM17;
        case sonde::Type::M10:     return SONDE_TYPE_M10;
        case sonde::Type::M20:     return SONDE_TYPE_M20;
        case sonde::Type::iMet4:   return SONDE_TYPE_IMET4;
        case sonde::Type::iMet54:  return SONDE_TYPE_IMET54;
        case sonde::Type::LMS6:    return SONDE_TYPE_LMS6;
        case sonde::Type::Meisei:  return SONDE_TYPE_MEISEI;
        case sonde::Type::MRZ:     return SONDE_TYPE_MRZ;
        case sonde::Type::MTS01:   return SONDE_TYPE_MTS01;
        case sonde::Type::iMet:    return SONDE_TYPE_IMET;
        case sonde::Type::iMet1:   return SONDE_TYPE_IMET1;
        case sonde::Type::C50:     return SONDE_TYPE_SRSC50;
        case sonde::Type::HorusV1: return SONDE_TYPE_HORUS_V1;
        case sonde::Type::HorusV2: return SONDE_TYPE_HORUS_V2;
        case sonde::Type::HorusV3: return SONDE_TYPE_HORUS_V3;
        case sonde::Type::OpenStratoKit: return SONDE_TYPE_OPENSTRATOKIT;
        case sonde::Type::Unknown: return SONDE_TYPE_UNKNOWN;
    }
    return SONDE_TYPE_UNKNOWN;
}

static void copyTelemetry(sonde_telemetry& out, const sonde::Telemetry& t) {
    std::memset(&out, 0, sizeof(out));
    out.type             = toC(t.type);
    std::strncpy(out.serial, t.serial.c_str(), sizeof(out.serial) - 1);
    out.serial_confirmed = t.serial_confirmed ? 1 : 0;
    std::strncpy(out.subtype, t.subtype.c_str(), sizeof(out.subtype) - 1);
    out.frequency_hz     = t.frequency_hz;
    out.timestamp_utc_ms = t.timestamp_utc_ms;
    out.gps_week         = t.gps_week;
    out.gps_tow_seconds  = t.gps_tow_seconds;
    out.latitude_deg     = t.latitude_deg;
    out.longitude_deg    = t.longitude_deg;
    out.altitude_meters  = t.altitude_meters;
    out.speed_mps        = t.speed_mps;
    out.heading_deg      = t.heading_deg;
    out.climb_rate_mps   = t.climb_rate_mps;
    out.temperature_c    = t.temperature_c;
    out.humidity_pct     = t.humidity_pct;
    out.pressure_hpa     = t.pressure_hpa;
    out.battery_v        = t.battery_v;
    out.dew_point_c      = t.dew_point_c;
    out.sats             = t.sats;
    out.frame_counter    = t.frame_counter;
    out.snr_db           = t.snr_db;
    out.rssi_estimate    = t.rssi_estimate;
    out.frequency_error_hz = t.frequency_error_hz;
    out.crc_ok           = t.crc_ok ? 1 : 0;
    out.frame_corrected  = t.frame_corrected ? 1 : 0;
    out.correction_offset = t.correction_offset;
    out.position_epoch_complete = t.position_epoch_complete ? 1 : 0;
    std::strncpy(out.raw_frame_hex, t.raw_frame_hex.c_str(),
                 sizeof(out.raw_frame_hex) - 1);
    std::strncpy(out.payload_callsign, t.payload_callsign.c_str(),
                 sizeof(out.payload_callsign) - 1);
    out.payload_id = t.payload_id;
    out.baud_rate = t.baud_rate;
    out.time_of_day_seconds = t.time_of_day_seconds;
    // Raw measurement channels: same fixed-array shape on both sides. The
    // memset above already zeroed the array and count for frames without any.
    static_assert(sonde::Telemetry::kMaxRawChannels == SONDE_MAX_RAW_CHANNELS,
                  "raw-channel caps must match across the C ABI");
    int nraw = std::min(t.raw_channel_count, SONDE_MAX_RAW_CHANNELS);
    for (int i = 0; i < nraw; ++i) {
        std::strncpy(out.raw_channels[i].name, t.raw_channels[i].name,
                     sizeof(out.raw_channels[i].name) - 1);
        out.raw_channels[i].value = t.raw_channels[i].value;
    }
    // BRIDGED KEYS (documented at sonde_raw_channel in sonde.h): mirror the
    // first-class fields above into the generic name/value array, which is
    // the one extensible channel the Android JNI upcall already forwards.
    // This is what lets the app's development capture record them today
    // without a JNI signature change; drop once the upcall carries the
    // fields first-class. Appended only when genuinely set, per the raw-
    // channel honesty rule; silently capped at SONDE_MAX_RAW_CHANNELS like
    // Telemetry::addRawChannel (RS41's worst case today uses 8 of 12).
    const auto appendBridged = [&out, &nraw](const char* name, double value) {
        if (nraw >= SONDE_MAX_RAW_CHANNELS) return;
        std::strncpy(out.raw_channels[nraw].name, name,
                     sizeof(out.raw_channels[nraw].name) - 1);
        out.raw_channels[nraw].value = value;
        ++nraw;
    };
    if (std::isfinite(t.dew_point_c)) {
        appendBridged("dew_point_c", static_cast<double>(t.dew_point_c));
    }
    if (t.frame_corrected) {
        appendBridged("frame_corrected", 1.0);
        appendBridged("correction_offset",
                      static_cast<double>(t.correction_offset));
    }
    // Bridged once the timer subframe is known. A confirmed inactive timer is
    // 65535 (the common RS41 uploader representation); -1 remains strictly
    // unavailable/untrusted and therefore produces no key.
    if (t.burst_timer_seconds >= 0) {
        appendBridged("burst_timer",
                      static_cast<double>(t.burst_timer_seconds));
    }
    out.raw_channel_count = nraw;
}

namespace {

// The one place a caller's sample rate is checked (sonde.h, "Sample input").
// NaN fails both comparisons.
bool usableSampleRate(double rate) {
    return rate >= SONDE_MIN_SAMPLE_RATE_HZ && rate <= SONDE_MAX_SAMPLE_RATE_HZ;
}

// A frequency a caller hands over: 0 .. SONDE_MAX_FREQUENCY_HZ. NaN and the
// infinities fail.
bool usableFrequency(double hz) { return hz >= 0.0 && hz <= SONDE_MAX_FREQUENCY_HZ; }

// The centre frequency of an IQ push: "none" for anything not above 0, as
// the header says, but it has to be a number, and not beyond the range.
bool usablePushCenter(double hz) { return hz <= SONDE_MAX_FREQUENCY_HZ && hz >= -SONDE_MAX_FREQUENCY_HZ; }

// An enum field of a caller's struct, as the integer it holds. A C caller can
// store any integer there, and reading one that is no enumerator through the
// enum type is not defined in C++; the bytes are read as they are, in the
// width this ABI gives the enum.
template <typename E>
long long storedEnum(const E& field) {
    typename std::underlying_type<E>::type value{};
    std::memcpy(&value, &field, sizeof(value));
    return static_cast<long long>(value);
}

// The rate of an IQ push: the caller's, or for exactly 0 the context's
// configured one. False when that is not a usable rate.
bool iqSampleRate(const sonde_context_s* ctx, double sample_rate, double* rate) {
    *rate = sample_rate == 0.0 ? ctx->cfg.input_sample_rate : sample_rate;
    return usableSampleRate(*rate);
}

// A context a call may work with: there is one, and it has not failed.
bool usable(const sonde_context_s* ctx) {
    return ctx != nullptr && !ctx->failed.load(std::memory_order_relaxed);
}

// No C++ exception may cross the C ABI. In a build with exceptions, what
// `body` throws (in practice std::bad_alloc) ends here and the call returns
// `refused`; in a build without them there is nothing to catch, and a failed
// allocation ends the program as it does everywhere else in the library.
template <typename R, typename Body>
R guarded(R refused, Body&& body) {
#if defined(__cpp_exceptions)
    try {
        return body();
    } catch (...) {
        return refused;
    }
#else
    (void)refused;
    return body();
#endif
}

// The same for a call that hands input to the decoders. With a worker thread
// the only thing that can throw on the caller's thread is the copy for the
// queue, and the context is as it was. Without one the decoders themselves
// ran inside `body` and stopped part-way through a block: a lane may have
// noted its set-up as done before the memory for it existed. Such a context
// is marked failed, so that no later call enters them again.
template <typename Body>
int guardedInput(sonde_context_s* ctx, Body&& body) {
#if defined(__cpp_exceptions)
    try {
        body();
        return 0;
    } catch (...) {
        if (!ctx->cfg.use_worker_thread) {
            ctx->failed.store(true, std::memory_order_relaxed);
        }
        return -1;
    }
#else
    (void)ctx;
    body();
    return 0;
#endif
}

} // namespace

extern "C" {

void sonde_config_defaults(sonde_config* cfg) {
    if (!cfg) return;
    std::memset(cfg, 0, sizeof(*cfg));
    cfg->use_worker_thread    = 1;
    cfg->input_sample_rate    = 3e6;
    cfg->center_frequency_hz  = 403.0e6;
    cfg->sample_format        = SONDE_SAMPLE_FLOAT32_IQ;
    cfg->enable_all_decoders  = 0;
    cfg->enable_rs41          = 1;
}

sonde_context sonde_context_create(const sonde_config* cfg) {
    sonde_config c;
    // The bytes, not a member-wise copy: sample_format may hold any integer.
    if (cfg) std::memcpy(&c, cfg, sizeof(c)); else sonde_config_defaults(&c);

    // A configuration the context could not work with gives no context.
    sonde_sample_format format = SONDE_SAMPLE_FLOAT32_IQ;
    switch (storedEnum(c.sample_format)) {
        case SONDE_SAMPLE_FLOAT32_IQ: break;
        case SONDE_SAMPLE_INT16_IQ:   format = SONDE_SAMPLE_INT16_IQ; break;
        default: return nullptr;
    }
    if (!usableSampleRate(c.input_sample_rate) ||
        !usableFrequency(c.center_frequency_hz)) {
        return nullptr;
    }

    return guarded(static_cast<sonde_context>(nullptr), [&]() -> sonde_context {
        auto ctx = std::make_unique<sonde_context_s>();
        ctx->cfg.use_worker_thread   = c.use_worker_thread != 0;
        ctx->cfg.input_sample_rate   = c.input_sample_rate;
        ctx->cfg.center_frequency_hz = c.center_frequency_hz;
        ctx->cfg.enable_all_decoders = c.enable_all_decoders != 0;
        ctx->cfg.enable_rs41         = c.enable_rs41 != 0;
        ctx->cfg_sample_format       = format;

        ctx->impl = std::make_unique<sonde::Context>(ctx->cfg);
        return ctx.release();
    });
}

void sonde_context_destroy(sonde_context ctx) {
    delete ctx; // Context (last member) drains first; callback storage follows
}

void sonde_set_event_callback(sonde_context ctx, sonde_event_cb cb, void* user) {
    if (!ctx) return;
    ctx->cb = cb;
    ctx->user = user;
    // Forward internal events to the C callback.
    ctx->impl->setEventCallback([ctx](const sonde::CEvent& e) {
        if (!ctx->cb) return;
        sonde_event out{};
        out.type = static_cast<sonde_event_type>(e.type);
        if (e.telemetry) {
            copyTelemetry(ctx->last_telemetry, *e.telemetry);
            out.sonde_type = ctx->last_telemetry.type;
            out.serial     = ctx->last_telemetry.serial;
            out.telemetry  = &ctx->last_telemetry;
        }
        if (e.chase) out.chase = &ctx->last_chase;
        // TARGET_RENAMED carries the retired provisional id alongside the real
        // serial. Stash it in the context so the pointer outlives the callback
        // frame; NULL on every other event.
        if (!e.previous_serial.empty()) {
            ctx->last_previous_serial = e.previous_serial;
            out.previous_serial = ctx->last_previous_serial.c_str();
        }
        out.snr_db           = static_cast<double>(e.stats.snr_db);
        out.frequency_error_hz = e.stats.frequency_error_hz;
        out.dropped_samples  = e.stats.dropped_samples;
        out.frames_decoded   = e.stats.frames_decoded;
        ctx->cb(&out, ctx->user);
    });
}

int sonde_push_iq(sonde_context ctx, const void* complex_samples, size_t count,
                  double sample_rate, double center_frequency_hz) {
    if (!usable(ctx) || !complex_samples || count == 0 ||
        count > std::numeric_limits<size_t>::max() / (2 * sizeof(float))) {
        return -1;
    }
    if (!iqSampleRate(ctx, sample_rate, &sample_rate) ||
        !usablePushCenter(center_frequency_hz)) {
        return -1;
    }
    return guardedInput(ctx, [&] {
        // The caller's sample_format is part of the context config. The
        // Android capture path always produces float32 IQ; the CLI replay
        // may push int16. We dispatch by the format stored at create() time;
        // callers that need the other format should create a matching
        // context.
        if (ctx->cfg_sample_format == SONDE_SAMPLE_INT16_IQ) {
            ctx->impl->pushIQInt16(static_cast<const int16_t*>(complex_samples), count,
                                  sample_rate, center_frequency_hz);
        } else {
            ctx->impl->pushIQFloat(static_cast<const float*>(complex_samples), count,
                                  sample_rate, center_frequency_hz);
        }
    });
}

int sonde_push_iq_retained(sonde_context ctx, const float* complex_samples,
                            size_t count, double sample_rate,
                            double center_frequency_hz,
                            sonde_iq_release_cb release, void* user) {
    if (!release) return -1;
    if (!usable(ctx) || !complex_samples || count == 0 ||
        count > std::numeric_limits<size_t>::max() / (2 * sizeof(float)) ||
        ctx->cfg_sample_format != SONDE_SAMPLE_FLOAT32_IQ ||
        !iqSampleRate(ctx, sample_rate, &sample_rate) ||
        !usablePushCenter(center_frequency_hz)) {
        release(user);
        return -1;
    }
    return guardedInput(ctx, [&] {
        // shared_ptr invokes its deleter even if control-block allocation
        // fails. Every later exception also destroys the sole queued/local
        // ownership chain: release is never called again after a throw.
        auto input = std::shared_ptr<const float>(complex_samples,
            [release, user](const float*) noexcept { release(user); });
        ctx->impl->pushIQRetained(std::move(input), count, sample_rate, center_frequency_hz);
    });
}

size_t sonde_count_clipped_floats(const float* samples, size_t float_count) {
    if (!samples) return 0;
    size_t clips = 0;
    for (size_t i = 0; i < float_count; ++i) {
        clips += std::abs(samples[i]) >= 0.99f;
    }
    return clips;
}

int sonde_push_fm_audio(sonde_context ctx, const float* samples, size_t count,
                        double sample_rate) {
    if (!usable(ctx) || !samples || count == 0 || !usableSampleRate(sample_rate)) return -1;
    return guardedInput(ctx, [&] { ctx->impl->pushFMAudio(samples, count, sample_rate); });
}

int sonde_set_scan_plan(sonde_context ctx, const sonde_scan_plan* plan) {
    if (!usable(ctx) || !plan) return -1;
    sonde::ScanPlan p;
    switch (storedEnum(plan->mode)) {
        case SONDE_SCAN_MANUAL: p.mode = sonde::ScanMode::Manual; break;
        case SONDE_SCAN_BAND:   p.mode = sonde::ScanMode::Band;   break;
        default: return -1;
    }
    if (p.mode == sonde::ScanMode::Band) {
        // Numbers, in range, and a sweep of a countable number of steps
        // (the step count is an integer the scanner works with). The step
        // has the upper bound of a frequency: an infinite one would pass the
        // ratio test and make the scanner listen at "not a number".
        if (!(plan->stop_hz > plan->start_hz) ||
            !(plan->step_hz > 0.0) || !(plan->step_hz <= SONDE_MAX_FREQUENCY_HZ) ||
            !(plan->dwell_ms > 0.0) ||
            !usableFrequency(plan->start_hz) || !usableFrequency(plan->stop_hz) ||
            !(plan->dwell_ms <= SONDE_MAX_SCAN_DWELL_MS) ||
            !((plan->stop_hz - plan->start_hz) / plan->step_hz <= SONDE_MAX_SCAN_STEPS)) {
            return -1;
        }
    }
    p.start_hz = plan->start_hz;
    p.stop_hz  = plan->stop_hz;
    p.step_hz  = plan->step_hz;
    p.dwell_ms = plan->dwell_ms;
    return guarded(-1, [&] { ctx->impl->setScanPlan(p); return 0; });
}

int sonde_set_frequency(sonde_context ctx, double frequency_hz) {
    if (!usable(ctx) || !usableFrequency(frequency_hz)) return -1;
    // Allocates when there is no chain to retune (after a scan-target set of
    // none): a failure there leaves the context without a chain, as it was.
    return guarded(-1, [&] { ctx->impl->setFrequency(frequency_hz); return 0; });
}

int sonde_set_channel_bandwidth(sonde_context ctx, double bandwidth_hz) {
    // Any number will do (the pipeline clamps the bandwidth to what a
    // channel can be); NaN is not one.
    if (!usable(ctx) || std::isnan(bandwidth_hz)) return -1;
    return guarded(-1, [&] { ctx->impl->setChannelBandwidth(bandwidth_hz); return 0; });
}

size_t sonde_get_active_targets(sonde_context ctx, sonde_target_info* out, size_t cap) {
    if (!ctx || !out) return 0;
    // The snapshot is a copy made under the store's lock, and the copy
    // allocates: nothing is written to `out` when it cannot be made.
    return guarded(size_t{0}, [&]() -> size_t {
        auto snap = ctx->impl->snapshotTargets();
        size_t n = std::min(cap, snap.size());
        for (size_t i = 0; i < n; ++i) {
            const auto& t = snap[i];
            sonde_target_info& info = out[i];
            std::memset(&info, 0, sizeof(info));
            info.type = toC(t.type);
            std::strncpy(info.serial, t.serial.c_str(), sizeof(info.serial) - 1);
            info.frequency_hz    = t.frequency_hz;
            info.latitude_deg    = t.latitude_deg;
            info.longitude_deg   = t.longitude_deg;
            info.altitude_meters = t.altitude_meters;
            info.snr_db          = t.snr_db;
            info.last_updated_utc_ms = t.timestamp_utc_ms;
        }
        return n;
    });
}

int sonde_set_scan_targets(sonde_context ctx, const double* freqs_hz, size_t n) {
    if (!usable(ctx)) return -1;
    if (freqs_hz != nullptr) {
        for (size_t i = 0; i < n && i < SONDE_MAX_SCAN_CHAINS; ++i) {
            if (!usableFrequency(freqs_hz[i])) return -1;
        }
    }
    // Builds a chain per new frequency; when one cannot be built the old set
    // stays as it was (Context::setScanTargets).
    return guarded(-1, [&] { return ctx->impl->setScanTargets(freqs_hz, n); });
}

size_t sonde_get_scan_chains(sonde_context ctx, sonde_scan_chain* out, size_t cap) {
    if (!ctx || !out) return 0;
    return guarded(size_t{0}, [&]() -> size_t {
        const auto chains = ctx->impl->scanChains();
        const size_t n = std::min(cap, chains.size());
        for (size_t i = 0; i < n; ++i) {
            const auto& c = chains[i];
            sonde_scan_chain& s = out[i];
            std::memset(&s, 0, sizeof(s));
            s.frequency_hz        = c.target_hz;
            s.ever_locked         = c.ever_locked ? 1 : 0;
            s.frames_decoded      = c.frames_decoded;
            s.samples_since_valid = c.samples_since_valid;
            s.seconds_since_valid = c.seconds_since_valid;
        }
        return n;
    });
}

int sonde_flush(sonde_context ctx) {
    if (!ctx) return -1;
    // Allocates nothing and puts nothing into the queue (Context::flush).
    return guarded(-1, [&] { ctx->impl->flush(); return 0; });
}

uint64_t sonde_get_queue_overruns(sonde_context ctx) {
    return ctx ? ctx->impl->queueOverruns() : 0;
}

// Receiver controls (sonde.h): the decoder set, the Horus payload table, the
// demodulator rate and the DC notch.
int sonde_set_decoders(sonde_context ctx, int rs41, int others) {
    if (!usable(ctx)) return -1;
    // `others` is a bit set (sonde.h): FSK lanes, AFSK lanes, Amateur lanes.
    return guarded(-1, [&] {
        ctx->impl->setDecoders(rs41 != 0, (others & SONDE_DECODERS_FSK) != 0,
                               (others & SONDE_DECODERS_AFSK) != 0,
                               (others & SONDE_DECODERS_HORUS) != 0,
                               (others & SONDE_DECODERS_RTTY) != 0);
        return 0;
    });
}

int sonde_set_horus_payload_ids(sonde_context ctx, const char* text, size_t length) {
    if (!usable(ctx)) return -1;
    // The list is parsed into a table of its own and swapped in at the end,
    // so a failure while parsing leaves the previous list in use.
    return guarded(-1, [&] { return ctx->impl->setHorusPayloadIds(text, length); });
}

int sonde_set_demod_rate(sonde_context ctx, double hz) {
    // 0 (the profile's default) or a rate a demodulator can run at.
    if (!usable(ctx) ||
        !(hz == 0.0 || (hz >= SONDE_MIN_DEMOD_RATE_HZ && hz <= SONDE_MAX_DEMOD_RATE_HZ))) {
        return -1;
    }
    return guarded(-1, [&] { ctx->impl->setDemodRate(hz); return 0; });
}

// The IQ DC notch switch for input that is already translated to DC;
// honoured by the embedded profile only (pipeline.cpp).
int sonde_set_iq_dc_notch(sonde_context ctx, int enabled) {
    if (!usable(ctx)) return -1;
    return guarded(-1, [&] { ctx->impl->setIqDcNotch(enabled != 0); return 0; });
}

// Packet-radio input (a CC1101 or the like). Validates the struct,
// unpacks the MSB-first symbols one per byte with the polarity applied, and
// queues the frame like the other pushes.
int sonde_push_radio_symbols(sonde_context ctx, const sonde_radio_symbols* in) {
    if (!usable(ctx) || !in || in->struct_size < sizeof(sonde_radio_symbols) || !in->data) return -1;
    sonde::RadioSymbols r;
    size_t need = 0;
    switch (storedEnum(in->type)) {
        case SONDE_TYPE_RS41:
            r.type = sonde::Type::RS41;
            need = static_cast<size_t>(sonde::kRadioRs41MinBits);
            break;
        case SONDE_TYPE_DFM:
        case SONDE_TYPE_DFM06:
        case SONDE_TYPE_DFM09:
        case SONDE_TYPE_DFM17:
            r.type = sonde::Type::DFM;
            need = static_cast<size_t>(sonde::kRadioDfmChips);
            break;
        default:
            return -1;
    }
    if (in->nbits < need) return -1;
    // One frame per call: cap the copy at the longest frame of the type.
    const size_t cap = r.type == sonde::Type::RS41
                           ? static_cast<size_t>(sonde::kRadioRs41MaxBits)
                           : static_cast<size_t>(sonde::kRadioDfmChips);
    const size_t n = std::min(in->nbits, cap);
    return guardedInput(ctx, [&] {
        r.sym.resize(n);
        const uint8_t flip = in->inverted ? 1u : 0u;
        for (size_t i = 0; i < n; ++i) {
            r.sym[i] = static_cast<uint8_t>(((in->data[i >> 3] >> (7 - (i & 7))) & 1u) ^ flip);
        }
        r.freq_error_hz = std::isfinite(in->freq_error_hz) ? in->freq_error_hz : 0.0;
        r.rssi_dbm = std::isfinite(in->rssi_dbm) ? static_cast<float>(in->rssi_dbm)
                                                 : std::numeric_limits<float>::quiet_NaN();
        r.time_us = in->time_us;
        ctx->impl->pushRadioSymbols(std::move(r));
    });
}

} // extern "C"
