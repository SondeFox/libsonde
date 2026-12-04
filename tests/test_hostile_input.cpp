// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2026 Clive Blackledge
//
// Provenance: first-party test.
//
// Not derived from any GPL-licensed source. See LICENSE and PROVENANCE.md.
//
// Hostile arguments at the C API: every entry point that takes samples, a
// sample rate, a frequency or an enum field is called with numbers no radio
// and no sane caller produces (NaN, infinities, the largest floats, absurd
// rates, integers that are no enumerator), with every decoder lane enabled, an
// event callback installed and the two snapshot calls made after every block.
//
// What is asserted in any build: the return values sonde.h gives, that a
// retained buffer is released exactly once, that a rate of 0 really means the
// configured rate, and that a context decodes the recordings of testdata/
// after it has taken samples that are not numbers.
//
// What only the sanitizer build (-DSONDE_SANITIZE=ON) shows: that no value is
// converted to an integer it does not fit, and no arithmetic overflows. A
// plain build passes this file with such a defect in the library, because the
// result of such a conversion is whatever the processor makes of it.
//
// `test_hostile_input N` runs case N alone, with the same samples it gets in
// the full run, and `test_hostile_input --count` prints how many there are, so
// that a build that still has such a defect can be surveyed case by case (one
// report, an abort or a hang per case).

#include "test_harness.h"

#include <sonde.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_only = -1;        // run this case alone (-1: all)
int g_case = 0;         // cases counted so far

uint32_t g_lcg = 20261203u;
uint32_t lcg() { g_lcg = g_lcg * 1664525u + 1013904223u; return g_lcg; }

// True when the next case is to run; names it when run alone. Every case
// starts its own sample sequence, so that it sees the same samples alone as
// in the full run.
// A case that keeps its number but runs nothing in this build.
void skippedCase(const char* why) {
    if (g_only >= 0) std::printf("  skipped: %s\n", why);
}

bool nextCase(const char* what, double value) {
    const int id = g_case++;
    if (g_only >= 0 && id != g_only) return false;
    g_lcg = 20261203u + 2654435761u * static_cast<uint32_t>(id);
    if (g_only >= 0) std::printf("case %d: %s %g\n", id, what, value);
    return true;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();
const float kNaNf = std::numeric_limits<float>::quiet_NaN();
const float kInff = std::numeric_limits<float>::infinity();
const float kBigf = std::numeric_limits<float>::max();

// Outside SONDE_MIN_SAMPLE_RATE_HZ .. SONDE_MAX_SAMPLE_RATE_HZ, or not a number.
const double kRefusedRates[] = {kNaN, kInf, -kInf, -250000.0, -1.0, 1e-300, 0.001, 1.0, 999.999,
                                100000000.5, 2147483648.0, 1e18, 1e300};
// Inside it, bounds included.
const double kTakenRates[] = {SONDE_MIN_SAMPLE_RATE_HZ, 4800.0, 37500.0, 48000.0, 96000.0,
                              250000.0, 2400000.0, SONDE_MAX_SAMPLE_RATE_HZ};

// What the hostile buffers hold. A value that is not a number spreads through
// a filter within a few samples and hides every other value behind it, so the
// kinds without one matter as much as the mix:
//   Mix         noise with NaN, infinities and huge values sprinkled in
//   HugeFinite  finite values only, far beyond any scale (three patterns)
//   Infinities  noise with infinities, no NaN
//   Spikes      a clean signal with a single hostile value now and then
enum class Samples { Mix, HugeFinite, Infinities, Spikes };
const Samples kSampleKinds[] = {Samples::Mix, Samples::HugeFinite, Samples::Infinities,
                                Samples::Spikes};

float noise(uint32_t r) { return static_cast<float>(static_cast<int32_t>(r)) / 2147483648.0f; }

// Floats a caller could hand over (interleaved I, Q or audio).
std::vector<float> hostileFloats(size_t n, Samples kind = Samples::Mix) {
    std::vector<float> v(n);
    switch (kind) {
        case Samples::Mix:
            for (float& x : v) {
                const uint32_t r = lcg();
                x = noise(r);
                switch ((r >> 8) % 23u) {
                    case 0: x = kNaNf; break;
                    case 1: x = kInff; break;
                    case 2: x = -kInff; break;
                    case 3: x = kBigf; break;
                    case 4: x = -kBigf; break;
                    case 5: x = 1e30f; break;
                    case 6: x = -40000.0f; break;
                    case 7: x = 32768.0f; break;
                    case 8: x = 1e-42f; break;
                    case 9: x = 0.0f; break;
                    default: break;
                }
            }
            break;
        case Samples::HugeFinite: {
            static const float huge[] = {kBigf, -kBigf, 1e30f, -1e30f, 1e38f, 3e9f, -3e9f,
                                         40000.0f, -40000.0f, 32768.0f, -32768.0f, 32767.998f};
            const uint32_t pattern = lcg() % 3u;
            for (size_t i = 0; i < n; ++i) {
                const uint32_t r = lcg();
                if (pattern == 0) {
                    v[i] = (r & 3u) == 0 ? noise(r) : huge[(r >> 8) % (sizeof(huge) / sizeof(huge[0]))];
                } else if (pattern == 1) {
                    v[i] = kBigf;
                } else {
                    v[i] = ((i / 2) & 1u) ? kBigf : -kBigf;
                }
            }
            break;
        }
        case Samples::Infinities:
            for (float& x : v) {
                const uint32_t r = lcg();
                x = noise(r);
                if (((r >> 8) & 15u) == 0) x = (r & 1u) ? kInff : -kInff;
            }
            break;
        case Samples::Spikes: {
            static const float spike[] = {kNaNf, kInff, -kInff, kBigf, 1e30f, -32768.0f, 32768.0f};
            for (size_t i = 0; i < n; ++i) {
                const double phase = 0.05 * static_cast<double>(i / 2);
                v[i] = 0.5f * static_cast<float>((i & 1u) ? std::sin(phase) : std::cos(phase));
                if (i % 3001u == 1500u) v[i] = spike[lcg() % (sizeof(spike) / sizeof(spike[0]))];
            }
            break;
        }
    }
    return v;
}

// The same idea for int16, where every value is a number: the rails.
std::vector<int16_t> hostileInt16(size_t n, Samples kind = Samples::Mix) {
    const int16_t lo = std::numeric_limits<int16_t>::min();
    const int16_t hi = std::numeric_limits<int16_t>::max();
    std::vector<int16_t> v(n);
    for (size_t i = 0; i < n; ++i) {
        const uint32_t r = lcg();
        switch (kind) {
            case Samples::Mix:
                v[i] = static_cast<int16_t>(r >> 16);
                if ((r >> 8) % 7u == 0) v[i] = lo;
                if ((r >> 8) % 7u == 1) v[i] = hi;
                break;
            case Samples::HugeFinite: v[i] = ((i / 2) & 1u) ? hi : lo; break;
            case Samples::Infinities: v[i] = lo; break;
            case Samples::Spikes:
                v[i] = static_cast<int16_t>(8000.0 * std::cos(0.05 * static_cast<double>(i / 2)));
                if (i % 3001u == 1500u) v[i] = (r & 1u) ? hi : lo;
                break;
        }
    }
    return v;
}

struct Released { int count = 0; };
void onRelease(void* user) { ++static_cast<Released*>(user)->count; }

// What the event callback saw. Every field of every event is read, so that the
// sanitizer covers the conversion of an event for a context in any state.
struct Seen {
    int events = 0;
    std::vector<std::string> records;   // one line per CRC-valid telemetry record
    double sum = 0.0;                   // only so that the reads are used
};

void onEvent(const sonde_event* e, void* user) {
    Seen* seen = static_cast<Seen*>(user);
    ++seen->events;
    seen->sum += static_cast<double>(e->type) + static_cast<double>(e->sonde_type) + e->snr_db +
                 e->frequency_error_hz + static_cast<double>(e->dropped_samples) +
                 static_cast<double>(e->frames_decoded);
    if (e->serial != nullptr) seen->sum += static_cast<double>(std::strlen(e->serial));
    if (e->previous_serial != nullptr) {
        seen->sum += static_cast<double>(std::strlen(e->previous_serial));
    }
    const sonde_telemetry* t = e->telemetry;
    if (e->type != SONDE_EVENT_TELEMETRY || t == nullptr) return;
    seen->sum += t->frequency_hz + t->speed_mps + t->heading_deg + t->climb_rate_mps +
                 static_cast<double>(t->timestamp_utc_ms) + static_cast<double>(t->sats) +
                 static_cast<double>(t->raw_channel_count);
    for (int i = 0; i < t->raw_channel_count && i < SONDE_MAX_RAW_CHANNELS; ++i) {
        seen->sum += t->raw_channels[i].value +
                     static_cast<double>(std::strlen(t->raw_channels[i].name));
    }
    if (!t->crc_ok) return;
    char line[1400];
    std::snprintf(line, sizeof(line), "%d|%s|%u|%a|%a|%a|%s", static_cast<int>(t->type),
                  t->serial, static_cast<unsigned>(t->frame_counter), t->latitude_deg,
                  t->longitude_deg, t->altitude_meters, t->raw_frame_hex);
    seen->records.emplace_back(line);
}

double g_probed = 0.0;   // only so that what probe() reads is used

// The two snapshot calls and the counter, on a context in whatever state.
void probe(sonde_context ctx) {
    sonde_target_info targets[4];
    sonde_scan_chain chains[SONDE_MAX_SCAN_CHAINS];
    const size_t nt = sonde_get_active_targets(ctx, targets, 4);
    const size_t nc = sonde_get_scan_chains(ctx, chains, SONDE_MAX_SCAN_CHAINS);
    double sum = static_cast<double>(sonde_get_queue_overruns(ctx));
    for (size_t i = 0; i < nt; ++i) {
        sum += targets[i].frequency_hz + targets[i].latitude_deg + targets[i].longitude_deg +
               targets[i].altitude_meters + targets[i].snr_db +
               static_cast<double>(std::strlen(targets[i].serial));
    }
    for (size_t i = 0; i < nc; ++i) {
        sum += chains[i].frequency_hz + chains[i].seconds_since_valid +
               static_cast<double>(chains[i].frames_decoded);
    }
    g_probed += sum;
}

struct Context {
    sonde_context ctx = nullptr;
    Seen seen;
    Context() = default;
    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;
    ~Context() { if (ctx != nullptr) sonde_context_destroy(ctx); }
};

// A context with every lane on and the callback installed. False when the
// library gave none.
bool makeContext(Context& c, sonde_sample_format format, int worker,
                 double configured_rate = 250000.0, double frequency_hz = 403.0e6) {
    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread = worker;
    cfg.sample_format = format;
    cfg.input_sample_rate = configured_rate;
    cfg.center_frequency_hz = frequency_hz;
    cfg.enable_all_decoders = 1;
    c.ctx = sonde_context_create(&cfg);
    if (c.ctx == nullptr) return false;
    sonde_set_event_callback(c.ctx, onEvent, &c.seen);
    sonde_set_decoders(c.ctx, 1, SONDE_DECODERS_FSK | SONDE_DECODERS_AFSK |
                                     SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY);
    return true;
}

constexpr size_t kComplex = 12000;

enum class Entry { IqFloat, IqInt16, IqRetained, FmAudio };
const Entry kEntries[] = {Entry::IqFloat, Entry::IqInt16, Entry::IqRetained, Entry::FmAudio};
const char* name(Entry e) {
    switch (e) {
        case Entry::IqFloat: return "sonde_push_iq float32";
        case Entry::IqInt16: return "sonde_push_iq int16";
        case Entry::IqRetained: return "sonde_push_iq_retained";
        case Entry::FmAudio: return "sonde_push_fm_audio";
    }
    return "";
}

sonde_sample_format formatOf(Entry e) {
    return e == Entry::IqInt16 ? SONDE_SAMPLE_INT16_IQ : SONDE_SAMPLE_FLOAT32_IQ;
}

// `count` samples (complex pairs for the IQ entries) through `entry`; the
// return value. *released is the number of release calls of a retained push.
int pushBuffer(sonde_context ctx, Entry entry, const float* f, const int16_t* i16, size_t count,
               double rate, double centre, int* released) {
    *released = 0;
    int rc = -2;
    switch (entry) {
        case Entry::IqFloat: rc = sonde_push_iq(ctx, f, count, rate, centre); break;
        case Entry::IqInt16: rc = sonde_push_iq(ctx, i16, count, rate, centre); break;
        case Entry::IqRetained: {
            Released r;
            rc = sonde_push_iq_retained(ctx, f, count, rate, centre, onRelease, &r);
            sonde_flush(ctx);       // the buffer is the caller's: released before it goes
            *released = r.count;
            break;
        }
        case Entry::FmAudio: rc = sonde_push_fm_audio(ctx, f, count, rate); break;
    }
    return rc;
}

// One push of hostile samples of `kind` at `rate` through `entry`, then the
// snapshot calls.
int push(sonde_context ctx, Entry entry, double rate, int* released,
         Samples kind = Samples::Mix, double centre = 0.0) {
    std::vector<float> f;
    std::vector<int16_t> i16;
    if (entry == Entry::IqInt16) {
        i16 = hostileInt16(2 * kComplex, kind);
    } else {
        f = hostileFloats(entry == Entry::FmAudio ? kComplex : 2 * kComplex, kind);
    }
    const int rc = pushBuffer(ctx, entry, f.data(), i16.data(), kComplex, rate, centre, released);
    if (ctx != nullptr) {
        sonde_flush(ctx);
        probe(ctx);
    }
    return rc;
}

// --- the recordings of testdata/ -----------------------------------------

std::vector<int16_t> loadI16(const char* file) {
    std::vector<int16_t> raw;
    const std::string path = std::string(SONDE_TESTDATA_DIR) + "/" + file;
    FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) return raw;
    int16_t buf[8192];
    size_t n;
    while ((n = std::fread(buf, sizeof(int16_t), 8192, f)) > 0) raw.insert(raw.end(), buf, buf + n);
    std::fclose(f);
    return raw;
}

// The 2.75 s DFM IQ recording: 250 kS/s, the sonde 1190 Hz above the centre.
constexpr double kDfmIqRate = 250000.0;
constexpr double kDfmIqCentre = 405.800e6;
constexpr double kDfmIqTarget = 405.801190e6;
constexpr size_t kDfmIqRecords = 9;

// FM audio as the two FM recordings hold it: radians per sample times 10000.
constexpr float kAudioCounts = 10000.0f;
constexpr double kAudioRate = 96000.0;
constexpr size_t kAudioRecords = 2;

std::vector<float> toFloat(const std::vector<int16_t>& raw, float scale) {
    std::vector<float> f(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) f[i] = static_cast<float>(raw[i]) / scale;
    return f;
}

// An FM recording as the IQ of the transmitter it came from: a carrier whose
// phase advances by each audio sample.
std::vector<float> audioToIq(const std::vector<float>& audio) {
    std::vector<float> iq(2 * audio.size());
    double phase = 0.0;
    for (size_t i = 0; i < audio.size(); ++i) {
        phase += static_cast<double>(audio[i]);
        iq[2 * i] = 0.5f * static_cast<float>(std::cos(phase));
        iq[2 * i + 1] = 0.5f * static_cast<float>(std::sin(phase));
    }
    return iq;
}

// A whole recording through `entry` in blocks of `block` samples. False when
// a push was refused.
bool replay(sonde_context ctx, Entry entry, const std::vector<float>& f,
            const std::vector<int16_t>& i16, double rate, double centre, size_t block) {
    const size_t per = entry == Entry::FmAudio ? 1 : 2;
    const size_t total = (entry == Entry::IqInt16 ? i16.size() : f.size()) / per;
    for (size_t at = 0; at < total; at += block) {
        const size_t n = std::min(block, total - at);
        int released = 0;
        const float* fp = entry == Entry::IqInt16 ? nullptr : f.data() + per * at;
        const int16_t* ip = entry == Entry::IqInt16 ? i16.data() + per * at : nullptr;
        if (pushBuffer(ctx, entry, fp, ip, n, rate, centre, &released) != 0) {
            return false;
        }
        if (entry == Entry::IqRetained && released != 1) return false;
    }
    sonde_flush(ctx);
    probe(ctx);
    return true;
}

// The DFM IQ recording through `entry` on a context configured for
// `configured` Hz, each push naming `rate`. The records, or one line "refused".
std::vector<std::string> replayDfmIq(Entry entry, double configured, double rate, int worker) {
    const std::vector<int16_t> raw = loadI16("dfm_real_iq250k_i16.bin");
    const std::vector<float> f = toFloat(raw, 32768.0f);
    Context c;
    if (raw.empty() || !makeContext(c, formatOf(entry), worker, configured, kDfmIqTarget)) {
        return {"no context"};
    }
    sonde_set_channel_bandwidth(c.ctx, 12000.0);
    if (!replay(c.ctx, entry, f, raw, rate, kDfmIqCentre, 65536)) return {"refused"};
    return c.seen.records;
}

} // namespace

// A rate that is not a number or outside the documented range is refused at
// the API, for every entry point, and a retained buffer is still released
// exactly once.
SONDE_TEST(unusable_sample_rates_are_refused) {
    for (Entry entry : kEntries) {
        for (double rate : kRefusedRates) {
            if (!nextCase(name(entry), rate)) continue;
            Context c;
            SONDE_CHECK(makeContext(c, formatOf(entry), 0));
            int released = 0;
            SONDE_CHECK(push(c.ctx, entry, rate, &released) == -1);
            if (entry == Entry::IqRetained) SONDE_CHECK(released == 1);
            SONDE_CHECK(c.seen.events == 0);            // nothing was processed
        }
    }
    return true;
}

// A configuration the context could not work with gives no context: a rate or
// a frequency outside its range, or a sample format that is no
// sonde_sample_format at all (a C caller can store any integer there).
SONDE_TEST(a_configuration_that_cannot_work_gives_no_context) {
    for (double rate : {0.0, kNaN, kInf, -kInf, -3e6, 1.0, 999.0, 1.0e8 + 1.0, 1e300}) {
        if (!nextCase("configured rate", rate)) continue;
        sonde_config cfg;
        sonde_config_defaults(&cfg);
        cfg.input_sample_rate = rate;
        SONDE_CHECK(sonde_context_create(&cfg) == nullptr);
    }
    for (double hz : {kNaN, kInf, -kInf, -1.0, -1e-300, SONDE_MAX_FREQUENCY_HZ * 1.0001,
                      1e19, 1e300, -1e300}) {
        if (!nextCase("configured frequency", hz)) continue;
        sonde_config cfg;
        sonde_config_defaults(&cfg);
        cfg.center_frequency_hz = hz;
        SONDE_CHECK(sonde_context_create(&cfg) == nullptr);
    }
    for (int value : {2, 7, -1, 0x7fffffff}) {
        if (!nextCase("configured sample format", value)) continue;
        sonde_config cfg;
        sonde_config_defaults(&cfg);
        std::memcpy(&cfg.sample_format, &value, sizeof(cfg.sample_format));  // no enumerator
        SONDE_CHECK(sonde_context_create(&cfg) == nullptr);
    }
    if (nextCase("zeroed configuration", 0)) {
        sonde_config cfg;
        std::memset(&cfg, 0, sizeof(cfg));              // rate 0: no context
        SONDE_CHECK(sonde_context_create(&cfg) == nullptr);
    }
    // The bounds themselves are usable, and so is no configuration at all.
    for (double rate : {SONDE_MIN_SAMPLE_RATE_HZ, SONDE_MAX_SAMPLE_RATE_HZ}) {
        for (double hz : {0.0, SONDE_MAX_FREQUENCY_HZ}) {
            if (!nextCase("configured bounds", rate)) continue;
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, rate, hz));
            int released = 0;
            for (Samples kind : kSampleKinds) {
                SONDE_CHECK(push(c.ctx, Entry::IqFloat, 0.0, &released, kind) == 0);
                SONDE_CHECK(push(c.ctx, Entry::IqFloat, 0.0, &released, kind, 403.0e6) == 0);
                SONDE_CHECK(push(c.ctx, Entry::FmAudio, 48000.0, &released, kind) == 0);
            }
        }
    }
    if (nextCase("no configuration", 0)) {
        sonde_context ctx = sonde_context_create(nullptr);
        SONDE_CHECK(ctx != nullptr);
        const std::vector<float> iq = hostileFloats(2 * kComplex);
        SONDE_CHECK(sonde_push_iq(ctx, iq.data(), kComplex, 0.0, 0.0) == 0);    // the default rate
        sonde_flush(ctx);
        sonde_context_destroy(ctx);
    }
    return true;
}

// A rate of 0 on an IQ push is accepted and means the context's configured
// rate; FM audio has no configured rate.
SONDE_TEST(zero_rate_is_taken_for_iq_only) {
    for (Entry entry : kEntries) {
        if (!nextCase(name(entry), 0.0)) continue;
        Context c;
        SONDE_CHECK(makeContext(c, formatOf(entry), 0));
        int released = 0;
        SONDE_CHECK(push(c.ctx, entry, 0.0, &released) == (entry == Entry::FmAudio ? -1 : 0));
        if (entry == Entry::IqRetained) SONDE_CHECK(released == 1);
    }
    return true;
}

// ... and it is the configured rate that is used, not just some rate: the DFM
// recording gives the records of a push that names its rate, field for field,
// and none on a context configured for another rate.
SONDE_TEST(zero_rate_decodes_at_the_configured_rate) {
    for (Entry entry : {Entry::IqFloat, Entry::IqInt16, Entry::IqRetained}) {
        for (int worker = 0; worker < 2; ++worker) {
            if (!nextCase(name(entry), worker)) continue;
            const std::vector<std::string> named = replayDfmIq(entry, 48000.0, kDfmIqRate, worker);
            const std::vector<std::string> zero = replayDfmIq(entry, kDfmIqRate, 0.0, worker);
            const std::vector<std::string> other = replayDfmIq(entry, 2.0e6, 0.0, worker);
            SONDE_CHECK(named.size() == kDfmIqRecords);
            SONDE_CHECK(zero == named);
            SONDE_CHECK(other.empty());
        }
    }
    return true;
}

// Inside the range, bounds included, any sample values are taken: with and
// without the worker thread, every lane enabled, every kind of sample.
SONDE_TEST(hostile_samples_are_taken_at_every_usable_rate) {
    for (Entry entry : kEntries) {
        for (double rate : kTakenRates) {
            for (Samples kind : kSampleKinds) {
                for (int worker = 0; worker < 2; ++worker) {
                    // The worker only moves the same blocks to another
                    // thread: once per rate is enough for it.
                    if (worker == 1 && kind != Samples::Mix) continue;
                    if (!nextCase(name(entry), rate)) continue;
                    Context c;
                    SONDE_CHECK(makeContext(c, formatOf(entry), worker));
                    for (int block = 0; block < 3; ++block) {
                        int released = 0;
                        SONDE_CHECK(push(c.ctx, entry, rate, &released, kind) == 0);
                        if (entry == Entry::IqRetained) SONDE_CHECK(released == 1);
                    }
                }
            }
        }
    }
    return true;
}

// The control calls that take a frequency, a bandwidth or a rate, with the
// same kind of number, followed by samples so that whatever they stored is
// used. A value outside the documented range is refused (the next test says
// which); here only that nothing is converted that has no value, whatever was
// accepted.
SONDE_TEST(hostile_control_values_do_not_reach_a_conversion) {
    const double values[] = {kNaN, kInf, -kInf, 0.0, -1.0, 1e-300, 1.0, 1e18, 1e300};
    for (double v : values) {
        for (Entry entry : {Entry::IqFloat, Entry::IqInt16, Entry::FmAudio}) {
            if (!nextCase("control value", v)) continue;
            Context c;
            SONDE_CHECK(makeContext(c, formatOf(entry), 0));
            sonde_context ctx = c.ctx;
            int released = 0;
            sonde_set_frequency(ctx, v);
            SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            sonde_set_channel_bandwidth(ctx, v);
            SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            sonde_set_demod_rate(ctx, v);
            SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            // The bounds of what a demodulator rate may be, too.
            for (double hint : {SONDE_MIN_DEMOD_RATE_HZ, SONDE_MAX_DEMOD_RATE_HZ}) {
                SONDE_CHECK(sonde_set_demod_rate(ctx, hint) == 0);
                SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            }
            SONDE_CHECK(sonde_set_demod_rate(ctx, 0.0) == 0);
            const double targets[] = {v, 403.0e6, -v};
            sonde_set_scan_targets(ctx, targets, 3);
            SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            sonde_scan_plan plan;
            std::memset(&plan, 0, sizeof(plan));
            plan.mode = SONDE_SCAN_BAND;
            plan.start_hz = v; plan.stop_hz = 406.0e6; plan.step_hz = v; plan.dwell_ms = v;
            sonde_set_scan_plan(ctx, &plan);
            plan.start_hz = 400.0e6; plan.stop_hz = v;
            sonde_set_scan_plan(ctx, &plan);
            SONDE_CHECK(push(ctx, entry, 250000.0, &released) == 0);
            // A centre frequency per push, too, through both IQ calls.
            if (entry == Entry::IqFloat) {
                const int expected = (v == v && v <= SONDE_MAX_FREQUENCY_HZ &&
                                      v >= -SONDE_MAX_FREQUENCY_HZ) ? 0 : -1;
                SONDE_CHECK(push(ctx, Entry::IqFloat, 250000.0, &released, Samples::Mix, v) ==
                            expected);
                SONDE_CHECK(push(ctx, Entry::IqRetained, 250000.0, &released, Samples::Mix, v) ==
                            expected);
                SONDE_CHECK(released == 1);
            }
        }
    }
    return true;
}

// What each control call refuses: a value that is not a number or outside
// the range sonde.h gives for it.
SONDE_TEST(control_values_outside_their_range_are_refused) {
    if (!nextCase("control ranges", 0)) return true;
    Context c;
    SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
    sonde_context ctx = c.ctx;
    for (double f : {kNaN, kInf, -kInf, -1.0, SONDE_MAX_FREQUENCY_HZ * 2, 1e300}) {
        SONDE_CHECK(sonde_set_frequency(ctx, f) == -1);
        const double targets[] = {403.0e6, f};
        SONDE_CHECK(sonde_set_scan_targets(ctx, targets, 2) == -1);
    }
    for (double f : {0.0, 403.0e6, SONDE_MAX_FREQUENCY_HZ}) SONDE_CHECK(sonde_set_frequency(ctx, f) == 0);
    SONDE_CHECK(sonde_set_channel_bandwidth(ctx, kNaN) == -1);
    for (double bw : {kInf, -kInf, 0.0, 1e-300, 1e300, 12000.0}) {
        SONDE_CHECK(sonde_set_channel_bandwidth(ctx, bw) == 0);     // clamped
    }
    for (double r : {kNaN, kInf, -1.0, 1e-300, 1.0, SONDE_MIN_DEMOD_RATE_HZ - 1,
                     SONDE_MAX_DEMOD_RATE_HZ + 1, 1e300}) {
        SONDE_CHECK(sonde_set_demod_rate(ctx, r) == -1);
    }
    for (double r : {0.0, SONDE_MIN_DEMOD_RATE_HZ, 48000.0, 96000.0, SONDE_MAX_DEMOD_RATE_HZ}) {
        SONDE_CHECK(sonde_set_demod_rate(ctx, r) == 0);
    }
    // The centre of a push: any number up to the maximum in magnitude, where
    // one not above 0 means "none".
    const std::vector<float> iq = hostileFloats(2 * kComplex);
    for (double centre : {0.0, -5.0, -SONDE_MAX_FREQUENCY_HZ, SONDE_MAX_FREQUENCY_HZ, 403.0e6}) {
        SONDE_CHECK(sonde_push_iq(ctx, iq.data(), kComplex, 250000.0, centre) == 0);
    }
    for (double centre : {kNaN, kInf, -kInf, SONDE_MAX_FREQUENCY_HZ * 1.0001,
                          -SONDE_MAX_FREQUENCY_HZ * 1.0001}) {
        Released r;
        SONDE_CHECK(sonde_push_iq(ctx, iq.data(), kComplex, 250000.0, centre) == -1);
        SONDE_CHECK(sonde_push_iq_retained(ctx, iq.data(), kComplex, 250000.0, centre, onRelease,
                                           &r) == -1);
        SONDE_CHECK(r.count == 1);
    }
    return true;
}

// A band scan plan: each of its refusals on its own (every other field of the
// plan is in range), and the largest plans that are accepted, followed by
// samples so that the scanner works with them.
SONDE_TEST(scan_plans_are_checked_field_by_field) {
    sonde_scan_plan good;
    std::memset(&good, 0, sizeof(good));
    good.mode = SONDE_SCAN_BAND;
    good.start_hz = 400.0e6; good.stop_hz = 406.0e6; good.step_hz = 10.0e3; good.dwell_ms = 500.0;
    if (nextCase("scan plan refusals", 0)) {
        Context c;
        SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
        sonde_context ctx = c.ctx;
        SONDE_CHECK(sonde_set_scan_plan(ctx, nullptr) == -1);
        SONDE_CHECK(sonde_set_scan_plan(ctx, &good) == 0);
        for (double v : {kNaN, kInf, -kInf, 1e300}) {
            sonde_scan_plan plan = good; plan.start_hz = v;
            SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
            plan = good; plan.stop_hz = v;
            SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
            plan = good; plan.step_hz = v;
            SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
            plan = good; plan.dwell_ms = v;
            SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        }
        sonde_scan_plan plan = good;
        // Only the lower bound of a frequency refuses this one ...
        plan.start_hz = -1.0;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        // ... and only the upper bound this one (about 2 steps, stop above start).
        plan = good; plan.stop_hz = SONDE_MAX_FREQUENCY_HZ * 2; plan.step_hz = SONDE_MAX_FREQUENCY_HZ;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.stop_hz = plan.start_hz;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.step_hz = 0.0;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.step_hz = SONDE_MAX_FREQUENCY_HZ * 1.0001;    // only the step's bound
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.step_hz = 1e-300;                             // steps beyond counting
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.step_hz = 5.999;                              // just above the count
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.dwell_ms = 0.0;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        plan = good; plan.dwell_ms = SONDE_MAX_SCAN_DWELL_MS * 1.0001;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        // A mode that is no sonde_scan_mode at all.
        for (int value : {2, 7, -1, 0x7fffffff}) {
            plan = good;
            std::memcpy(&plan.mode, &value, sizeof(plan.mode));
            SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == -1);
        }
        // The numbers of a manual plan are not used and not checked.
        plan = good; plan.mode = SONDE_SCAN_MANUAL;
        plan.start_hz = kNaN; plan.stop_hz = kInf; plan.step_hz = -1.0; plan.dwell_ms = kNaN;
        SONDE_CHECK(sonde_set_scan_plan(ctx, &plan) == 0);
        int released = 0;
        SONDE_CHECK(push(ctx, Entry::IqFloat, 250000.0, &released, Samples::Mix, 403.0e6) == 0);
    }
    // Accepted, at the edge of every bound, and then used.
    struct Edge { double start, stop, step, dwell; };
    const Edge edges[] = {
        {400.0e6, 406.0e6, 6.0, 500.0},                                     // SONDE_MAX_SCAN_STEPS
        {0.0, SONDE_MAX_FREQUENCY_HZ, 1.0e6, 1e-300},                       // the whole range
        {0.0, SONDE_MAX_FREQUENCY_HZ, SONDE_MAX_FREQUENCY_HZ, SONDE_MAX_SCAN_DWELL_MS},
        {402.9e6, 403.1e6, 1.0e3, 1e-3},                                    // inside the passband
        {402.9e6, 403.1e6, SONDE_MAX_FREQUENCY_HZ, 500.0},                  // one step
    };
    for (const Edge& e : edges) {
        for (Entry entry : {Entry::IqFloat, Entry::IqInt16}) {
            if (!nextCase("scan plan in use", e.step)) continue;
            Context c;
            SONDE_CHECK(makeContext(c, formatOf(entry), 0));
            sonde_scan_plan plan = good;
            plan.start_hz = e.start; plan.stop_hz = e.stop; plan.step_hz = e.step;
            plan.dwell_ms = e.dwell;
            SONDE_CHECK(sonde_set_scan_plan(c.ctx, &plan) == 0);
            int released = 0;
            for (double rate : {SONDE_MIN_SAMPLE_RATE_HZ, 250000.0, SONDE_MAX_SAMPLE_RATE_HZ}) {
                for (Samples kind : {Samples::Mix, Samples::Spikes}) {
                    SONDE_CHECK(push(c.ctx, entry, rate, &released, kind, 403.0e6) == 0);
                    SONDE_CHECK(push(c.ctx, entry, rate, &released, kind, 0.0) == 0);
                }
            }
        }
    }
    return true;
}

// Frequencies at the ends of their range that are nowhere near the pushed
// passband, as the frequency to decode and as scan targets, followed by
// samples.
SONDE_TEST(frequencies_far_from_the_passband_are_taken) {
    for (Entry entry : {Entry::IqFloat, Entry::IqInt16}) {
        if (!nextCase(name(entry), 0)) continue;
        Context c;
        SONDE_CHECK(makeContext(c, formatOf(entry), 0));
        int released = 0;
        for (double f : {0.0, 1.0, SONDE_MAX_FREQUENCY_HZ, 403.0e6 + 124999.0, 403.0e6 + 125001.0}) {
            SONDE_CHECK(sonde_set_frequency(c.ctx, f) == 0);
            SONDE_CHECK(push(c.ctx, entry, 250000.0, &released, Samples::Spikes, 403.0e6) == 0);
        }
        const double targets[] = {0.0, SONDE_MAX_FREQUENCY_HZ, 403.0e6, 403.05e6, 1.0, 402.9e6};
        SONDE_CHECK(sonde_set_scan_targets(c.ctx, targets, 6) == 0);
        for (Samples kind : kSampleKinds) {
            SONDE_CHECK(push(c.ctx, entry, 250000.0, &released, kind, 403.0e6) == 0);
            SONDE_CHECK(push(c.ctx, entry, 250000.0, &released, kind, SONDE_MAX_FREQUENCY_HZ) == 0);
        }
        SONDE_CHECK(sonde_set_scan_targets(c.ctx, targets, 7) == -1);       // one too many
        SONDE_CHECK(sonde_set_scan_targets(c.ctx, nullptr, 2) == -1);
        SONDE_CHECK(sonde_set_scan_targets(c.ctx, nullptr, 0) == 0);
        SONDE_CHECK(push(c.ctx, entry, 250000.0, &released, Samples::Mix, 403.0e6) == 0);
    }
    return true;
}

// A level that does not change, then a retune, then more samples: the DFM
// lanes of the embedded profile keep running sums across the retune, and the
// first differences after it are of sums that have nothing to do with each
// other. The audio scenes are at the rates and retune distances that made
// that difference too large for its integer: with the fix reverted the
// sanitized embedded build fails them. The IQ scenes put the same kind of
// input through the IQ side of that lane; they do NOT report its own
// modular-arithmetic fixes when those are reverted (measured), so they
// stand here as hostile input, not as a regression test for them.
//
// The scenes and their lengths belong to that claim, and the claim to the
// embedded profile, so only that profile runs them all, in full (this file
// is also built against the embedded twin in a reference tree). The
// reference profile has no integer sums of that kind: there the test shows
// only that a retune inside a constant level is taken, and one audio scene
// and one IQ scene of ten blocks, with a retune before every third, show
// that as well as fourteen long ones. The other twelve cases keep their
// numbers in that profile and run nothing. At full length this one test was
// close to half of what the whole file costs the reference profile under
// GCC's sanitizers, and the embedded profile runs the same scenes about four
// times faster.
SONDE_TEST(a_constant_level_survives_a_retune) {
#if defined(SONDE_NUMERIC_PROFILE) && SONDE_NUMERIC_PROFILE
    constexpr bool kFullLength = true;
#else
    constexpr bool kFullLength = false;
#endif
    struct Scene { double rate; float level; int every; int blocks; };
    const Scene full[] = {{48000.0, 3.0f, 4, 40}, {12000.0, 3.0f, 4, 40}, {96000.0, 0.5f, 24, 100},
                          {96000.0, 3.0f, 4, 40}, {96000.0, -3.1f, 3, 40}};
    constexpr size_t kBlock = 65536;
    constexpr int kIqBlocks = kFullLength ? 36 : 10;    // a retune before every third
    bool first_audio = true;
    for (Scene s : full) {
        const bool run_here = kFullLength || first_audio;
        first_audio = false;
        if (!kFullLength) {
            s.every = 3;
            s.blocks = 10;
        }
        if (!nextCase("constant audio level", s.rate)) continue;
        if (!run_here) {
            skippedCase("runs in the embedded profile only");
            continue;
        }
        Context c;
        SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
        const std::vector<float> audio(kBlock, s.level);
        for (int block = 0; block < s.blocks; ++block) {
            if (block % s.every == s.every - 1) {
                SONDE_CHECK(sonde_set_frequency(c.ctx, (block / s.every) % 2 ? 403.0e6 : 404.5e6) == 0);
            }
            SONDE_CHECK(sonde_push_fm_audio(c.ctx, audio.data(), kBlock, s.rate) == 0);
        }
        probe(c.ctx);
    }
    // IQ: a tone off the centre (a constant discriminator level) and a carrier
    // on it, at full scale, with the frequency to decode moved now and then.
    for (double rate : {48000.0, 96000.0, 250000.0}) {
        for (double tone_hz : {0.0, 2500.0, -11000.0}) {
            // In the reference profile: the tone off the centre at 96 kHz.
            const bool run_here = kFullLength || (rate == 96000.0 && tone_hz == 2500.0);
            if (!nextCase("constant iq tone", rate)) continue;
            if (!run_here) {
                skippedCase("runs in the embedded profile only");
                continue;
            }
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, rate));
            std::vector<float> iq(2 * kBlock);
            constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
            double phase = 0.0;
            const double step = kTwoPi * tone_hz / rate;
            for (int block = 0; block < kIqBlocks; ++block) {
                for (size_t i = 0; i < kBlock; ++i) {
                    iq[2 * i] = static_cast<float>(std::cos(phase));
                    iq[2 * i + 1] = static_cast<float>(std::sin(phase));
                    phase += step;
                    if (phase > kTwoPi) phase -= kTwoPi;
                    if (phase < -kTwoPi) phase += kTwoPi;
                }
                if (block % 3 == 2) {
                    SONDE_CHECK(sonde_set_frequency(c.ctx, 403.0e6 + 1000.0 * (block % 7)) == 0);
                }
                SONDE_CHECK(sonde_push_iq(c.ctx, iq.data(), kBlock, rate, 403.0e6) == 0);
            }
            probe(c.ctx);
        }
    }
    return true;
}

// Samples that are not numbers do not cost a context its hearing: after them
// the DFM IQ recording decodes as on a fresh context. (A finite value far
// beyond full scale is taken as a sample and disturbs the DC estimates for
// seconds, as sonde.h says; this recording is shorter than that. The integer
// front end of the embedded profile takes a sample that is not a number as
// such a value. Measured with other seeds of the noise lead-in: when the
// pushes name no centre, so that the sonde sits 1190 Hz off the frequency
// decoded, it gives 8 of the 9 records for about two seeds in three (31 of
// 40, 19 of 30 and 13 of 24 in three sweeps) and never fewer; when they name
// the centre it gives 9 for every seed. So 8 or 9 are accepted in the first
// case only, and that case cannot notice the loss of one record. The
// reference profile gave 9 in both cases for every seed.)
SONDE_TEST(a_context_decodes_iq_after_samples_that_are_not_numbers) {
    const std::vector<int16_t> raw = loadI16("dfm_real_iq250k_i16.bin");
    SONDE_CHECK(!raw.empty());
    const std::vector<float> recording = toFloat(raw, 32768.0f);
    enum class Lead { OneNaN, OneInf, Noise, AllNaN };
    for (Lead lead : {Lead::OneNaN, Lead::OneInf, Lead::Noise, Lead::AllNaN}) {
        for (double push_centre : {kDfmIqCentre, 0.0}) {
            if (!nextCase("iq after hostile samples", static_cast<double>(lead))) continue;
            Context c;
            // With no centre on the pushes the recording's centre is what is
            // decoded: the sonde is then 1190 Hz off, inside the channel.
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, kDfmIqRate,
                                    push_centre > 0.0 ? kDfmIqTarget : kDfmIqCentre));
            sonde_set_channel_bandwidth(c.ctx, 12000.0);
            std::vector<float> hostile(2 * 2048, 0.0f);
            switch (lead) {
                case Lead::OneNaN: hostile[777] = kNaNf; break;
                case Lead::OneInf: hostile[778] = -kInff; break;
                case Lead::Noise:
                    for (float& x : hostile) {
                        const uint32_t r = lcg();
                        x = 0.01f * noise(r);
                        if (((r >> 8) & 31u) == 0) x = (r & 1u) ? kNaNf : kInff;
                    }
                    break;
                case Lead::AllNaN: std::fill(hostile.begin(), hostile.end(), kNaNf); break;
            }
            for (int block = 0; block < 3; ++block) {
                SONDE_CHECK(sonde_push_iq(c.ctx, hostile.data(), hostile.size() / 2, kDfmIqRate,
                                          push_centre) == 0);
            }
            SONDE_CHECK(c.seen.records.empty());
            SONDE_CHECK(replay(c.ctx, Entry::IqFloat, recording, {}, kDfmIqRate, push_centre, 65536));
            const size_t records = c.seen.records.size();
#if defined(SONDE_NUMERIC_PROFILE) && SONDE_NUMERIC_PROFILE
            if (lead == Lead::Noise && !(push_centre > 0.0)) {
                SONDE_CHECK(records + 1 >= kDfmIqRecords && records <= kDfmIqRecords);
                continue;
            }
#endif
            SONDE_CHECK(records == kDfmIqRecords);
        }
    }
    return true;
}

// The same for the RS41 lane, with an FM recording turned back into the IQ of
// its transmitter, and the hostile samples inside the stream this time, in the
// noise the recording opens with. What such a sample costs is the rest of its
// block (sonde.h), so the blocks are short enough to end before the first
// frame.
SONDE_TEST(an_rs41_in_iq_is_decoded_around_samples_that_are_not_numbers) {
    const std::vector<int16_t> raw = loadI16("rs41_real_fm96k_i16.bin");
    SONDE_CHECK(!raw.empty());
    const std::vector<float> clean = audioToIq(toFloat(raw, kAudioCounts));
    for (float hostile : {0.5f, kNaNf, kInff, -kInff}) {
        for (size_t block : {size_t(1000), size_t(4096)}) {
            if (!nextCase("rs41 iq with hostile samples", hostile)) continue;
            std::vector<float> iq = clean;
            iq[2 * 500] = hostile;
            iq[2 * 501 + 1] = hostile;
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, kAudioRate));
            SONDE_CHECK(replay(c.ctx, Entry::IqFloat, iq, {}, kAudioRate, 0.0, block));
            SONDE_CHECK(c.seen.records.size() == kAudioRecords);
        }
    }
    return true;
}

// FM audio: a sample a decoder cannot use does not reach it as it is, also in
// the middle of a large block. 2000 such samples in front of each FM
// recording, pushed with it as one block, cost none of its frames. (What the
// decoders are given in their place, a clipped value or silence, is the
// subject of fm_audio_far_beyond_a_discriminator_is_clipped below.)
SONDE_TEST(unusable_fm_audio_costs_no_frame_after_it) {
    for (const char* file : {"rs41_real_fm96k_i16.bin", "dfm_real_fm96k_i16.bin"}) {
        const std::vector<float> recording = toFloat(loadI16(file), kAudioCounts);
        SONDE_CHECK(!recording.empty());
        for (float hostile : {0.0f, kNaNf, kInff, -kInff, 1e30f, -kBigf, 32768.0f, -40000.0f}) {
            if (!nextCase(file, hostile)) continue;
            std::vector<float> audio(2000, hostile);
            audio.insert(audio.end(), recording.begin(), recording.end());
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
            SONDE_CHECK(replay(c.ctx, Entry::FmAudio, audio, {}, kAudioRate, 0.0, audio.size()));
            SONDE_CHECK(c.seen.records.size() == kAudioRecords);
        }
    }
    return true;
}

// A type that is no sonde_type at all in the packet-radio struct (a C caller
// can store any integer there) is refused, not read as an enumerator.
SONDE_TEST(radio_symbols_with_an_unknown_type_are_refused) {
    if (!nextCase("radio symbols type", 999)) return true;
    Context c;
    SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
    std::vector<uint8_t> bits(1024, 0xA5);
    for (int value : {999, -1, 0x7fffffff}) {
        sonde_radio_symbols in;
        std::memset(&in, 0, sizeof(in));
        in.struct_size = sizeof(in);
        std::memcpy(&in.type, &value, sizeof(in.type));     // not an enumerator
        in.data = bits.data();
        in.nbits = bits.size() * 8;
        in.freq_error_hz = kNaN;
        in.rssi_dbm = kInf;
        in.time_us = std::numeric_limits<int64_t>::min();
        SONDE_CHECK(sonde_push_radio_symbols(c.ctx, &in) == -1);
    }
    return true;
}

// The snapshot calls take a NULL array.
SONDE_TEST(snapshot_calls_take_a_null_array) {
    if (!nextCase("null snapshot arrays", 0)) return true;
    const std::vector<int16_t> raw = loadI16("dfm_real_iq250k_i16.bin");
    SONDE_CHECK(!raw.empty());
    Context c;
    SONDE_CHECK(makeContext(c, SONDE_SAMPLE_INT16_IQ, 0, kDfmIqRate, kDfmIqTarget));
    sonde_set_channel_bandwidth(c.ctx, 12000.0);
    SONDE_CHECK(replay(c.ctx, Entry::IqInt16, {}, raw, kDfmIqRate, kDfmIqCentre, 65536));
    sonde_target_info one;
    SONDE_CHECK(sonde_get_active_targets(c.ctx, &one, 1) == 1);     // there is a target
    SONDE_CHECK(sonde_get_active_targets(c.ctx, nullptr, 4) == 0);
    SONDE_CHECK(sonde_get_scan_chains(c.ctx, nullptr, 4) == 0);
    SONDE_CHECK(sonde_get_active_targets(nullptr, &one, 1) == 0);
    return true;
}

// The centred AFSK channelizer of the C API only adds and divides its input.
SONDE_TEST(centered_afsk_takes_hostile_samples) {
    if (!nextCase("centered afsk", 0)) return true;
    sonde_centered_afsk_config config;
    std::memset(&config, 0, sizeof(config));
    config.imet_first = 5; config.imet_second = 2;
    config.c50_first = 5; config.c50_second = 1;
    sonde_centered_afsk_state state;
    std::memset(&state, 0, sizeof(state));
    const std::vector<float> iq = hostileFloats(2 * kComplex);
    std::vector<float> imet(2 * kComplex), c50(2 * kComplex);
    SONDE_CHECK(sonde_centered_afsk_process(&state, &config, iq.data(), iq.size(), kComplex,
                                            imet.data(), imet.size(), c50.data(),
                                            c50.size()) == 0);
    SONDE_CHECK(sonde_count_clipped_floats(iq.data(), iq.size()) > 0);
    return true;
}

// The tests from here on were added after the ones above; they come last so
// that the cases above keep their numbers, and with them their samples.

// The channel filter is restarted together with the trackers. One sample that
// is not a number sits a few samples before the end of a block of silence:
// far enough from the end for an output of that block to see it (so the
// trackers are found not finite at its end), close enough for it to be still
// in the filter's history then. The whole recording follows as ONE block.
// Without the restart the filter hands the sample on to that block, the
// trackers go again, and all of it is lost.
SONDE_TEST(the_channel_filter_is_restarted_with_the_trackers) {
    const std::vector<int16_t> raw = loadI16("dfm_real_iq250k_i16.bin");
    SONDE_CHECK(!raw.empty());
    const std::vector<float> recording = toFloat(raw, 32768.0f);
    for (float hostile : {kNaNf, kInff}) {
        for (size_t before_end : {size_t(24), size_t(48)}) {
            if (!nextCase("filter restart", static_cast<double>(before_end))) continue;
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, kDfmIqRate, kDfmIqTarget));
            sonde_set_channel_bandwidth(c.ctx, 12000.0);
            std::vector<float> lead(2 * 4096, 0.0f);
            lead[2 * (4096 - before_end)] = hostile;
            SONDE_CHECK(sonde_push_iq(c.ctx, lead.data(), 4096, kDfmIqRate, kDfmIqCentre) == 0);
            SONDE_CHECK(replay(c.ctx, Entry::IqFloat, recording, {}, kDfmIqRate, kDfmIqCentre,
                               recording.size() / 2));
            SONDE_CHECK(c.seen.records.size() == kDfmIqRecords);
        }
    }
    // The same at 96 kHz with the RS41 recording as IQ, in a 20 kHz channel.
    // At 250 kHz the embedded profile's integer front end comes first and
    // takes the sample as a large number, so its trackers never see one that
    // is not finite; at this rate and width its one filter (96 to 48 kHz) is
    // fed the float samples as they are.
    const std::vector<int16_t> fm = loadI16("rs41_real_fm96k_i16.bin");
    SONDE_CHECK(!fm.empty());
    const std::vector<float> rs41 = audioToIq(toFloat(fm, kAudioCounts));
    for (float hostile : {kNaNf, kInff}) {
        for (size_t before_end : {size_t(24), size_t(48)}) {
            if (!nextCase("filter restart at 96 kHz", static_cast<double>(before_end))) continue;
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0, kAudioRate));
            sonde_set_channel_bandwidth(c.ctx, 20000.0);
            std::vector<float> lead(2 * 4096, 0.0f);
            lead[2 * (4096 - before_end)] = hostile;
            SONDE_CHECK(sonde_push_iq(c.ctx, lead.data(), 4096, kAudioRate, 0.0) == 0);
            SONDE_CHECK(replay(c.ctx, Entry::IqFloat, rs41, {}, kAudioRate, 0.0, rs41.size() / 2));
            SONDE_CHECK(c.seen.records.size() == kAudioRecords);
        }
    }
    return true;
}

// FM audio far beyond the +/-pi of a discriminator. The reference profile
// clips a sample outside -32768 <= x < 32768 to the bound on its side, so
// audio handed over at any scale still decodes: sample counts in place of
// radians, or anything larger. (Silence in place of such samples, which is
// what a first version of the guard gave, decoded nothing from 256 times the
// recorded counts up.) A sample that is not a number has no side and counts
// as silence: one in every 97 samples, all through the recording, costs no
// frame, which a rail in its place would. The embedded profile's DFM lane
// clips as well; its RS41 lane is sized for radians and decodes nothing far
// above them, which is not asserted here.
SONDE_TEST(fm_audio_far_beyond_a_discriminator_is_clipped) {
    for (const char* file : {"rs41_real_fm96k_i16.bin", "dfm_real_fm96k_i16.bin"}) {
        const std::vector<int16_t> raw = loadI16(file);
        SONDE_CHECK(!raw.empty());
        const bool dfm = file[0] == 'd';
        // Times the recorded counts (10000 per radian): 1e-4 is radians.
        for (float scale : {1e-4f, 1.0f, 64.0f, 256.0f, 65536.0f, 1e6f, 1e30f}) {
            if (!nextCase(file, scale)) continue;
            const std::vector<float> audio = toFloat(raw, 1.0f / scale);
            Context c;
            SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
            SONDE_CHECK(replay(c.ctx, Entry::FmAudio, audio, {}, kAudioRate, 0.0, 4096));
#if defined(SONDE_NUMERIC_PROFILE) && SONDE_NUMERIC_PROFILE
            if (!dfm && scale != 1e-4f) {
                SONDE_CHECK(c.seen.records.size() <= kAudioRecords);
                continue;
            }
#endif
            (void)dfm;
            SONDE_CHECK(c.seen.records.size() == kAudioRecords);
        }
        if (!nextCase(file, kNaN)) continue;
        std::vector<float> audio = toFloat(raw, kAudioCounts);
        for (size_t i = 13; i < audio.size(); i += 97) audio[i] = kNaNf;
        Context c;
        SONDE_CHECK(makeContext(c, SONDE_SAMPLE_FLOAT32_IQ, 0));
        SONDE_CHECK(replay(c.ctx, Entry::FmAudio, audio, {}, kAudioRate, 0.0, 4096));
        SONDE_CHECK(c.seen.records.size() == kAudioRecords);
    }
    return true;
}

int main(int argc, char** argv) {
    const auto usage = [&] {
        std::fprintf(stderr, "usage: %s [case | --count | --part K/N]\n", argv[0]);
        return 2;
    };
    // The number of cases: every test is called with nothing allowed to run.
    const auto countCases = [] {
        g_only = 1 << 30;
        g_case = 0;
        for (auto& [n, fn] : sonde::test::registry()) { (void)n; fn(); }
        const int count = g_case;
        g_only = -1;
        g_case = 0;
        return count;
    };
    // One to six decimal digits and nothing else: no blank, no sign, no
    // number too large for an int (sscanf and strtol let all three pass).
    const auto digits = [](const char*& p, int* out) {
        int value = 0, n = 0;
        for (; *p >= '0' && *p <= '9' && n < 6; ++p, ++n) value = value * 10 + (*p - '0');
        *out = value;
        return n > 0 && !(*p >= '0' && *p <= '9');
    };
    if (argc > 1 && std::strcmp(argv[1], "--count") == 0) {
        if (argc != 2) return usage();
        std::printf("%d\n", countCases());
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "--part") == 0) {
        // "--part K/N": the tests whose place in this file is K modulo N
        // (K from 1), so that N CTest entries together run each test once
        // and can run side by side. Which tests share a part has no meaning.
        // Anything but exactly that is an error: a part that was not asked
        // for must not pass for one that ran.
        int k = 0, n = 0;
        const char* p = argc == 3 ? argv[2] : "";
        if (!digits(p, &k) || *p++ != '/' || !digits(p, &n) || *p != '\0' || n < 1 || k < 1 || k > n) {
            return usage();
        }
        auto& all = sonde::test::registry();
        std::vector<std::pair<std::string, bool (*)()>> mine;
        for (size_t i = 0; i < all.size(); ++i) {
            if (static_cast<int>(i % static_cast<size_t>(n)) == k - 1) mine.push_back(all[i]);
        }
        all = mine;
        return sonde::test::runAll();
    }
    if (argc > 2) return usage();
    if (argc > 1) {
        // A case number that exists, and nothing else: atoi would take
        // "--prat" for 0, and a number beyond the last case would run
        // nothing and pass.
        int id = 0;
        const char* p = argv[1];
        if (!digits(p, &id) || *p != '\0' || id >= countCases()) return usage();
        g_only = id;
    }
    return sonde::test::runAll();
}
