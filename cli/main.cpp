// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
//
// sonde_replay — host-side replay/test tool for libsonde.
//
// Feeds a recorded IQ (.cf32 interleaved float) or FM-audio (.f32 / .wav) file
// through libsonde and prints decoded telemetry + events. Used for decoder
// development without SDR hardware.
//
//   sonde_replay --input FILE --sample-rate HZ --center HZ [--fm-audio] [--int16]
//                [--audio-scale N]
//   sonde_replay --cu8 FILE --rate HZ --center HZ [--freq HZ] [--push N]
//                [--dump-frames] [--rs41-only] [--afsk] [--amateur]
//                [--bandwidth HZ] [--demod-rate HZ]
//
// --cu8 replays RTL-SDR style unsigned 8-bit interleaved IQ through the
// conversion (x - 127.4) / 128, and --dump-frames prints one deterministic
// line per emitted telemetry record, including the full frame hex, so two
// builds can be compared byte for byte.
//
// Examples:
//   sonde_replay --input capture.cf32 --sample-rate 48000 --center 403500000
//   sonde_replay --input audio.wav --fm-audio --sample-rate 48000
//   sonde_replay --input testdata/dfm_real_iq250k_i16.bin --int16 --sample-rate 250000

#include <sonde.h>

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>


namespace {

constexpr size_t kBlockSamples = 16384;
constexpr long   kMaxPush = 1L << 26;   // samples per push: the buffers are sized by it

struct Args {
    std::string input;
    double      sample_rate = 48000.0;
    double      center_hz   = 403.5e6;
    double      freq_hz     = 0.0;    // 0 = decode at the passband center
    double      bandwidth_hz = 0.0;   // 0 = leave the pipeline default
    double      demod_rate_hz = 0.0;  // 0 = profile default (embedded only)
    size_t      push        = kBlockSamples;
    bool        fm_audio    = false;
    bool        int16       = false;
    bool        cu8         = false;
    bool        dump_frames = false;
    bool        rs41_only   = false;
    bool        afsk        = false;  // also run the AFSK lanes (iMet, SRS-C50)
    bool        amateur     = false;  // also run the Amateur lanes (Horus, RTTY)
    double      audio_scale = 10000.0; // --fm-audio --int16: counts per unit of audio
};

// Deterministic per-frame dump state (--dump-frames).
struct DumpState {
    bool   enabled = false;
    size_t frames  = 0;
};
DumpState g_dump;

// Text made of the characters of a decimal number only: digits, a sign, a
// point, an exponent. strtod and strtol would also take leading white space,
// hexadecimal, "inf" and "nan", none of which is meant here.
bool decimalText(const char* text, bool integer) {
    if (*text == '\0') return false;
    for (const char* p = text; *p; ++p) {
        const char c = *p;
        const bool ok = (c >= '0' && c <= '9') || c == '+' || c == '-' ||
                        (!integer && (c == '.' || c == 'e' || c == 'E'));
        if (!ok) return false;
    }
    return true;
}

// The value of a numeric option. Text that is not a finite decimal number
// from its first character to its last is refused: read with atof it would
// be 0, which for most of these options is a valid value and so a silently
// ignored typo; and a value too large for a double ("1e999") would arrive as
// infinity.
double numberArg(const char* option, const char* text) {
    char* end = nullptr;
    const double v = decimalText(text, false) ? std::strtod(text, &end) : 0.0;
    if (end == nullptr || end == text || *end != '\0' || !std::isfinite(v)) {
        std::fprintf(stderr, "error: %s needs a finite decimal number, not '%s'\n", option, text);
        std::exit(2);
    }
    return v;
}

bool parseArgs(int argc, char** argv, Args& a) {
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        auto next = [&](const char* err) -> const char* {
            if (i + 1 >= argc) { std::fprintf(stderr, "error: %s\n", err); std::exit(2); }
            return argv[++i];
        };
        const auto number = [&](const char* err) { return numberArg(s.c_str(), next(err)); };
        if      (s == "--input")       a.input = next("missing path");
        else if (s == "--cu8")         { a.input = next("missing path"); a.cu8 = true; }
        else if (s == "--sample-rate" || s == "--rate")
                                       a.sample_rate = number("missing rate");
        else if (s == "--center")      a.center_hz   = number("missing center");
        else if (s == "--freq")        a.freq_hz     = number("missing freq");
        else if (s == "--push") {
            const char* text = next("missing push size");
            char* end = nullptr;
            errno = 0;
            const long n = decimalText(text, true) ? std::strtol(text, &end, 10) : 0;
            if (end == nullptr || end == text || *end != '\0' || errno == ERANGE || n <= 0 ||
                n > kMaxPush) {
                std::fprintf(stderr, "error: --push must be 1 to %ld\n", kMaxPush);
                std::exit(2);
            }
            a.push = static_cast<size_t>(n);
        }
        else if (s == "--fm-audio")    a.fm_audio = true;
        else if (s == "--int16")       a.int16 = true;
        else if (s == "--dump-frames") a.dump_frames = true;
        else if (s == "--rs41-only")   a.rs41_only = true;
        else if (s == "--afsk")        a.afsk = true;
        else if (s == "--amateur")     a.amateur = true;
        else if (s == "--bandwidth")   a.bandwidth_hz = number("missing bandwidth");
        else if (s == "--demod-rate")  a.demod_rate_hz = number("missing demod rate");
        else if (s == "--audio-scale") a.audio_scale = number("missing audio scale");
        else if (s == "-h" || s == "--help") {
            std::printf(
                "sonde_replay --input FILE --sample-rate HZ [--center HZ] [--fm-audio] [--int16]\n"
                "sonde_replay --cu8 FILE --rate HZ --center HZ [--freq HZ] [--push N] [--dump-frames]\n"
                "  --input FILE        .cf32 IQ (default); with --fm-audio raw audio or a .wav\n"
                "                      (RF64, BW64 and RIFX files are refused, exit status 2)\n"
                "  --cu8 FILE          unsigned 8-bit interleaved IQ, (x - 127.4) / 128\n"
                "  --sample-rate HZ    input sample rate (alias --rate)\n"
                "  --center HZ         passband center for IQ (default 403500000)\n"
                "  --freq HZ           decode frequency (default: the passband center)\n"
                "  --push N            complex samples per push (default 16384)\n"
                "  --fm-audio          input is mono FM audio: raw float32, raw int16 with\n"
                "                      --int16, or a .wav (16-bit PCM or 32-bit float)\n"
                "  --int16             IQ is interleaved int16 (cs16); with --fm-audio, mono\n"
                "                      int16 audio divided by --audio-scale\n"
                "  --audio-scale N     int16 counts per unit of FM audio, 1e-30 to 1e30 (default 10000, the\n"
                "                      scale of the *_fm96k_i16.bin recordings in testdata/)\n"
                "  --dump-frames       one deterministic line per telemetry record\n"
                "  --rs41-only         RS41 decoder only (Tab5 v1 configuration)\n"
                "  --afsk              also run the AFSK lanes (iMet-1/iMet-4, SRS-C50)\n"
                "  --amateur           also run the Amateur lanes (Horus Binary, openSTRATOkit RTTY)\n"
                "  --bandwidth HZ      channel-select filter total BW (default 48 kHz)\n"
                "  --demod-rate HZ     embedded profile demod rate (48000/96000)\n");
            std::exit(0);
        } else {
            std::fprintf(stderr, "unknown arg: %s\n", argv[i]);
            return false;
        }
    }
    if (a.input.empty()) { std::fprintf(stderr, "error: --input is required\n"); return false; }
    // The audio is multiplied by 1 / scale as a float: a scale so small or
    // so large that this is not a usable float would silence the audio or
    // make it infinite.
    if (!(a.audio_scale >= 1e-30 && a.audio_scale <= 1e30)) {
        std::fprintf(stderr, "error: --audio-scale must be 1e-30 to 1e30\n");
        return false;
    }
    if (a.cu8 && (a.fm_audio || a.int16)) {
        std::fprintf(stderr, "error: --cu8 excludes --fm-audio and --int16\n");
        return false;
    }
    // The ranges of sonde.h, each with its own message: the library refuses
    // such a value too, but cannot say which one it was. The sample rate is
    // checked whether or not the input turns out to be a WAV with a rate of
    // its own: a value given on the command line has to be one.
    if (!(a.sample_rate >= SONDE_MIN_SAMPLE_RATE_HZ && a.sample_rate <= SONDE_MAX_SAMPLE_RATE_HZ)) {
        std::fprintf(stderr, "error: --sample-rate must be %.0f to %.0f Hz\n",
                     SONDE_MIN_SAMPLE_RATE_HZ, SONDE_MAX_SAMPLE_RATE_HZ);
        return false;
    }
    const auto frequency = [](double hz) { return hz >= 0.0 && hz <= SONDE_MAX_FREQUENCY_HZ; };
    if (!frequency(a.center_hz)) {
        std::fprintf(stderr, "error: --center must be 0 to %.0f Hz\n", SONDE_MAX_FREQUENCY_HZ);
        return false;
    }
    if (!frequency(a.freq_hz)) {
        std::fprintf(stderr, "error: --freq must be 0 to %.0f Hz\n", SONDE_MAX_FREQUENCY_HZ);
        return false;
    }
    if (!(a.bandwidth_hz >= 0.0)) {
        std::fprintf(stderr, "error: --bandwidth must be a number of Hz, 0 for the default\n");
        return false;
    }
    if (!(a.demod_rate_hz == 0.0 || (a.demod_rate_hz >= SONDE_MIN_DEMOD_RATE_HZ &&
                                     a.demod_rate_hz <= SONDE_MAX_DEMOD_RATE_HZ))) {
        std::fprintf(stderr, "error: --demod-rate must be %.0f to %.0f Hz, or 0 for the default\n",
                     SONDE_MIN_DEMOD_RATE_HZ, SONDE_MAX_DEMOD_RATE_HZ);
        return false;
    }
    return true;
}

// One line per telemetry record, every field printed exactly (%.17g doubles,
// %.9g floats, full frame hex) so two builds can be compared with cmp(1).
void dumpTelemetry(const char* tag, const sonde_telemetry& t, const char* prev) {
    std::printf("%s n=%zu type=%d serial=%s conf=%d sub=%s fc=%u crc=%d pec=%d "
                "corr=%d/%d f=%.17g utc=%lld wk=%d tow=%.17g lat=%.17g lon=%.17g "
                "alt=%.17g spd=%.17g hdg=%.17g clb=%.17g T=%.9g RH=%.9g P=%.9g "
                "batt=%.9g dp=%.9g sats=%d snr=%.9g rssi=%.9g ferr=%.17g",
                tag, g_dump.frames, static_cast<int>(t.type), t.serial,
                t.serial_confirmed, t.subtype, static_cast<unsigned>(t.frame_counter), t.crc_ok,
                t.position_epoch_complete, t.frame_corrected,
                t.correction_offset, t.frequency_hz,
                static_cast<long long>(t.timestamp_utc_ms), t.gps_week,
                t.gps_tow_seconds, t.latitude_deg, t.longitude_deg,
                t.altitude_meters, t.speed_mps, t.heading_deg,
                t.climb_rate_mps, static_cast<double>(t.temperature_c),
                static_cast<double>(t.humidity_pct),
                static_cast<double>(t.pressure_hpa),
                static_cast<double>(t.battery_v),
                static_cast<double>(t.dew_point_c), t.sats,
                static_cast<double>(t.snr_db),
                static_cast<double>(t.rssi_estimate), t.frequency_error_hz);
    if (prev) std::printf(" prev=%s", prev);
    std::printf(" raw=");
    for (int i = 0; i < t.raw_channel_count; ++i) {
        std::printf("%s%s:%.17g", i ? "," : "", t.raw_channels[i].name,
                    t.raw_channels[i].value);
    }
    std::printf(" hex=%s\n", t.raw_frame_hex);
}

// The input stream, with the bytes that were read ahead to see what it is.
// They are handed back as the first bytes read, so nothing is lost when the
// input is a pipe, which cannot be rewound and must not be opened twice.
struct Input {
    FILE* f = nullptr;
    unsigned char head[12];
    size_t head_len = 0;    // bytes read ahead
    size_t head_used = 0;   // of which already handed back

    void sniff() { head_len = std::fread(head, 1, sizeof head, f); }
    // The twelve bytes of a RIFF/WAVE header.
    bool wavHeader() const {
        return head_len == 12 && std::memcmp(head, "RIFF", 4) == 0 &&
               std::memcmp(head + 8, "WAVE", 4) == 0;
    }
    size_t read(unsigned char* out, size_t want) {
        size_t got = 0;
        while (got < want && head_used < head_len) out[got++] = head[head_used++];
        if (got < want) got += std::fread(out + got, 1, want - got, f);
        return got;
    }
    // Everything from here to the end of the input.
    std::vector<unsigned char> rest() {
        std::vector<unsigned char> all;
        unsigned char block[65536];
        for (size_t got; (got = read(block, sizeof block)) != 0;) {
            all.insert(all.end(), block, block + got);
        }
        return all;
    }
};

// WAV reader for the FM-audio path: RIFF chunks in whatever order the file
// has them, 16-bit PCM or 32-bit float samples (plain or WAVE_FORMAT_EXTENSIBLE),
// 1 to 64 channels (averaged to mono). The first `fmt ` and the first `data`
// chunk count. `bytes` is the whole input, read from the one stream the tool
// has open: nothing is opened a second time and nothing is sought, so a WAV
// is read the same from a file, a redirect, a pipe and a FIFO. Fills `out`
// with float samples, PCM scaled to +/-1. Returns the sample rate, or 0 when
// the input is not such a WAV.
double readWavMono(const std::vector<unsigned char>& bytes, std::vector<float>& out) {
    const auto le16 = [](const unsigned char* p) {
        return static_cast<uint32_t>(p[0] | (p[1] << 8));
    };
    const auto le32 = [](const unsigned char* p) {
        return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    };
    const uint64_t file_size = bytes.size();
    if (file_size < 12 || std::memcmp(bytes.data(), "RIFF", 4) != 0 ||
        std::memcmp(bytes.data() + 8, "WAVE", 4) != 0) {
        return 0;
    }
    // An input whose writer never went back to fill in the sizes: the RIFF
    // size is a placeholder, or the input goes on past the end it declares.
    const uint32_t riff_size = le32(bytes.data() + 4);
    const bool unfinished = riff_size == 0 || riff_size == 0xFFFFFFFFu ||
                            file_size > 8u + static_cast<uint64_t>(riff_size);
    uint32_t format = 0, channels = 0, rate = 0, bits = 0;
    uint64_t data_len = 0, data_pos = 0, pos = 12;
    bool have_fmt = false, have_data = false;
    // A chunk is a four-character id, a 32-bit little-endian size and that
    // many bytes, padded to an even length.
    while (pos + 8 <= file_size) {
        const unsigned char* chunk = bytes.data() + pos;
        const uint32_t size = le32(chunk + 4);
        const uint64_t body = pos + 8;
        const uint64_t there = file_size - body;
        if (std::memcmp(chunk, "fmt ", 4) == 0 && size >= 16 && !have_fmt) {
            unsigned char fmt[40] = {0};
            const size_t want = size < sizeof(fmt) ? size : sizeof(fmt);
            if (want > there) break;
            std::memcpy(fmt, bytes.data() + body, want);
            format = le16(fmt);
            channels = le16(fmt + 2);
            rate = le32(fmt + 4);
            bits = le16(fmt + 14);
            // Extensible: the real format is the first field of the sub-format.
            if (format == 0xFFFEu && size >= 26) format = le16(fmt + 24);
            have_fmt = true;
        } else if (std::memcmp(chunk, "data", 4) == 0 && !have_data) {
            have_data = true;
            data_pos = body;
            // A streamed or unfinished file carries a size of all ones, or of
            // 0: the samples then run to the end of the input and no chunk
            // follows them. In a finished file a size of 0 is an empty chunk.
            if (size > there || (size == 0 && unfinished)) {
                data_len = there;
                break;
            }
            data_len = size;
        }
        // A chunk that claims more than the input holds ends the walk.
        if (size > there) break;
        pos = body + size + (size & 1u);
    }
    const bool pcm16 = format == 1 && bits == 16;
    const bool float32 = format == 3 && bits == 32;
    if (!have_fmt || !have_data || channels == 0 || channels > 64 || rate == 0 ||
        !(pcm16 || float32)) {
        return 0;
    }
    const size_t width = bits / 8;
    const size_t frames = static_cast<size_t>(data_len / (channels * width));
    out.clear();
    out.reserve(frames);
    const unsigned char* frame = bytes.data() + data_pos;
    for (size_t i = 0; i < frames; ++i, frame += channels * width) {
        float acc = 0.0f;
        for (uint32_t c = 0; c < channels; ++c) {
            const unsigned char* p = frame + c * width;
            if (pcm16) {
                acc += static_cast<float>(static_cast<int16_t>(le16(p))) / 32768.0f;
            } else {
                const uint32_t raw = le32(p);
                float v;
                std::memcpy(&v, &raw, sizeof(v));
                acc += v;
            }
        }
        out.push_back(acc / static_cast<float>(channels));
    }
    return static_cast<double>(rate);
}

void onEvent(const sonde_event* e, void*) {
    if (g_dump.enabled) {
        if (e->type == SONDE_EVENT_TELEMETRY && e->telemetry) {
            dumpTelemetry("FRAME", *e->telemetry, nullptr);
            ++g_dump.frames;
        } else if (e->type == SONDE_EVENT_TARGET_RENAMED && e->telemetry) {
            dumpTelemetry("RENAMED", *e->telemetry, e->previous_serial);
        }
        return;
    }
    if (e->type == SONDE_EVENT_TELEMETRY && e->telemetry) {
        const sonde_telemetry& t = *e->telemetry;
        // PTU is printed too: a field report of "the temperature is wild" is
        // undiagnosable from position alone, and the values are already here.
        // Optional fields are NaN when the decoder never produced them
        // (see sonde_telemetry docs); print those as "--" so a log line can
        // never be mistaken for a measured zero.
        char batt[16], snr[16], temp[16], rh[16], press[16];
        auto opt = [](char* buf, size_t n, const char* fmt, float v) {
            if (std::isnan(v)) std::snprintf(buf, n, "--");
            else               std::snprintf(buf, n, fmt, v);
        };
        opt(batt,  sizeof(batt),  "%.2f", t.battery_v);
        // sats uses -1 (not NaN) as its "never decoded" marker.
        char sats[16];
        if (t.sats < 0) std::snprintf(sats, sizeof(sats), "--");
        else            std::snprintf(sats, sizeof(sats), "%d", t.sats);
        opt(snr,   sizeof(snr),   "%.1f", t.snr_db);
        opt(temp,  sizeof(temp),  "%.2f", t.temperature_c);
        opt(rh,    sizeof(rh),    "%.1f", t.humidity_pct);
        opt(press, sizeof(press), "%.2f", t.pressure_hpa);
        // Sonde-reported UTC (0 = the decoder has not assembled a time yet;
        // printed as "--" so a missing clock can never read as 1970).
        char when[40];
        if (t.timestamp_utc_ms > 0) {
            const std::time_t s = static_cast<std::time_t>(t.timestamp_utc_ms / 1000);
            std::tm tm_utc{};
            gmtime_r(&s, &tm_utc);
            const size_t n = std::strftime(when, sizeof(when), "%Y-%m-%dT%H:%M:%S", &tm_utc);
            std::snprintf(when + n, sizeof(when) - n, ".%03dZ",
                          int(t.timestamp_utc_ms % 1000));
        } else {
            std::snprintf(when, sizeof(when), "--");
        }
        std::printf("[telemetry] serial=%s confirmed=%d subtype=%s frame=%u crc=%d time=%s lat=%.6f lon=%.6f alt=%.1f "
                    "speed=%.1f climb=%.2f batt=%s sats=%s snr=%s T=%s RH=%s P=%s\n",
                    t.serial, t.serial_confirmed,
                    t.subtype[0] ? t.subtype : "--",
                    static_cast<unsigned>(t.frame_counter), t.crc_ok, when,
                    t.latitude_deg, t.longitude_deg, t.altitude_meters,
                    t.speed_mps, t.climb_rate_mps, batt, sats, snr,
                    temp, rh, press);
        // Raw measurement channels, when the decoder emitted any. These are
        // the pre-conversion counts an offline curve fit actually needs, and
        // a channel rides ONLY with the frame whose block measured it -- so a
        // line with no channels is a frame that measured none, not a gap.
        if (t.raw_channel_count > 0) {
            std::printf("[raw] time=%s", when);
            for (int i = 0; i < t.raw_channel_count; ++i) {
                std::printf(" %s=%.9g", t.raw_channels[i].name,
                            t.raw_channels[i].value);
            }
            std::printf("\n");
        }
    } else if (e->type == SONDE_EVENT_STATS) {
        std::printf("[stats] frames=%llu dropped=%llu snr=%.1f\n",
                    static_cast<unsigned long long>(e->frames_decoded),
                    static_cast<unsigned long long>(e->dropped_samples), e->snr_db);
    }
}

} // namespace

int main(int argc, char** argv) {
    Args a;
    if (!parseArgs(argc, argv, a)) return 2;

    Input in;
    in.f = std::fopen(a.input.c_str(), "rb");
    FILE* const f = in.f;
    if (!f) { std::fprintf(stderr, "cannot open %s\n", a.input.c_str()); return 1; }
    in.sniff();

    g_dump.enabled = a.dump_frames;

    // A WAV for the FM-audio path: by its first bytes, however it arrives (a
    // file, a redirect, a pipe, a FIFO), or by its name (in any case). Read
    // before the context exists, because its rate is the file's. A WAV is
    // never replayed as raw samples: without --fm-audio it is refused.
    const auto lower = [](std::string s) {
        for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return s;
    };
    const bool wav_content = in.wavHeader();
    // The other containers of the family are told apart from raw samples
    // too, and refused: an RF64 or BW64 (64-bit sizes) or a RIFX (big-endian) file
    // replayed as raw samples would decode nothing and report success.
    if (in.head_len == 12 && std::memcmp(in.head + 8, "WAVE", 4) == 0 &&
        (std::memcmp(in.head, "RF64", 4) == 0 || std::memcmp(in.head, "BW64", 4) == 0 ||
         std::memcmp(in.head, "RIFX", 4) == 0)) {
        std::fprintf(stderr, "error: %s is an RF64, BW64 or RIFX file, which is not read (only "
                             "RIFF/WAVE with 16-bit PCM or 32-bit float samples)\n", a.input.c_str());
        std::fclose(f);
        return 2;
    }
    const bool wav = a.fm_audio &&
                     ((a.input.size() > 4 && lower(a.input.substr(a.input.size() - 4)) == ".wav") ||
                      wav_content);
    if (wav_content && !a.fm_audio) {
        // Replayed as IQ it would decode nothing and report success.
        if (a.cu8) {
            std::fprintf(stderr, "error: %s is a WAV file, which --cu8 does not read: give it with "
                                 "--input and --fm-audio to replay it as FM audio (IQ in a WAV "
                                 "is not read)\n", a.input.c_str());
        } else {
            std::fprintf(stderr, "error: %s is a WAV file: add --fm-audio to replay it as FM audio "
                                 "(IQ in a WAV is not read)\n", a.input.c_str());
        }
        std::fclose(f);
        return 2;
    }
    std::vector<float> wav_audio;
    double rate = a.sample_rate;
    if (wav) {
        const std::vector<unsigned char> bytes = in.rest();
        if (std::ferror(f)) {
            // A part of a WAV must not pass for the whole of it.
            std::fprintf(stderr, "error: reading %s failed\n", a.input.c_str());
            std::fclose(f);
            return 1;
        }
        rate = readWavMono(bytes, wav_audio);
        if (rate == 0) {
            std::fprintf(stderr, "failed to read WAV (RIFF/WAVE with 16-bit PCM or 32-bit float "
                                 "samples, 1 to 64 channels)\n");
            std::fclose(f);
            return 1;
        }
        // The file's own rate: a property of the input, not an option.
        if (!(rate >= SONDE_MIN_SAMPLE_RATE_HZ && rate <= SONDE_MAX_SAMPLE_RATE_HZ)) {
            std::fprintf(stderr, "error: the WAV's sample rate of %.17g Hz is not accepted "
                                 "(%.0f to %.0f Hz)\n",
                         rate, SONDE_MIN_SAMPLE_RATE_HZ, SONDE_MAX_SAMPLE_RATE_HZ);
            std::fclose(f);
            return 1;
        }
    }

    sonde_config cfg;
    sonde_config_defaults(&cfg);
    cfg.use_worker_thread   = 0; // synchronous for deterministic replay
    cfg.sample_format       = (a.int16 && !a.fm_audio) ? SONDE_SAMPLE_INT16_IQ : SONDE_SAMPLE_FLOAT32_IQ;
    cfg.input_sample_rate   = rate;
    cfg.center_frequency_hz = a.freq_hz > 0.0 ? a.freq_hz : a.center_hz;
    // The replay tool decodes every supported type unless --rs41-only asks
    // for the Tab5 v1 configuration.
    cfg.enable_all_decoders = a.rs41_only ? 0 : 1;
    cfg.enable_rs41         = 1;

    sonde_context ctx = sonde_context_create(&cfg);
    if (ctx == nullptr) {
        std::fprintf(stderr, "error: no decoder context for this configuration\n");
        std::fclose(f);
        return 1;
    }
    // Every way out from here on goes through this.
    const auto finish = [&](int code) {
        sonde_context_destroy(ctx);
        std::fclose(f);
        return code;
    };
    sonde_set_event_callback(ctx, onEvent, nullptr);
    // The AFSK lanes are off unless asked for.
    // So are the Amateur lanes.
    if (a.afsk || a.amateur) {
        sonde_set_decoders(ctx, 1,
                           (a.rs41_only ? 0 : SONDE_DECODERS_FSK) |
                               (a.afsk ? SONDE_DECODERS_AFSK : 0) |
                               (a.amateur ? SONDE_DECODERS_HORUS | SONDE_DECODERS_RTTY : 0));
    }
    // Optional channel-select bandwidth (matches the app's "decode bandwidth"
    // setting). Narrower = less noise into the discriminator, but it must stay
    // wider than the signal's occupied bandwidth or the sidebands are clipped.
    if (a.bandwidth_hz > 0.0 && sonde_set_channel_bandwidth(ctx, a.bandwidth_hz) != 0) {
        std::fprintf(stderr, "error: --bandwidth %.17g not accepted\n", a.bandwidth_hz);
        return finish(1);
    }
    if (a.demod_rate_hz > 0.0 && sonde_set_demod_rate(ctx, a.demod_rate_hz) != 0) {
        std::fprintf(stderr, "error: --demod-rate %.17g not accepted\n", a.demod_rate_hz);
        return finish(1);
    }

    if (wav) {
        if (!g_dump.enabled) {
            std::printf("replaying %zu mono samples @ %.0f Hz (FM audio)\n", wav_audio.size(), rate);
        }
        if (wav_audio.empty()) {
            std::fprintf(stderr, "error: no samples in %s\n", a.input.c_str());
            return finish(1);
        }
        if (sonde_push_fm_audio(ctx, wav_audio.data(), wav_audio.size(), rate) != 0) {
            std::fprintf(stderr, "error: the library refused the audio (sample rate %.17g Hz)\n", rate);
            return finish(1);
        }
        sonde_flush(ctx);
        if (g_dump.enabled) {
            std::printf("END pushed=%zu frames=%zu\n", wav_audio.size(), g_dump.frames);
        } else {
            std::printf("done: pushed %zu samples\n", wav_audio.size());
        }
        return finish(0);
    }

    if (!g_dump.enabled) {
        std::printf("replaying %s @ %.0f Hz, center %.0f Hz (%s)\n",
                    a.input.c_str(), a.sample_rate, a.center_hz,
                    a.fm_audio ? (a.int16 ? "FM audio, int16" : "FM audio")
                               : (a.cu8 ? "cu8 IQ"
                                        : (a.int16 ? "int16 IQ" : "float32 IQ")));
    }

    // CU8 -> float LUT with the app convention (x - 127.4) / 128.
    float cu8_lut[256];
    for (int v = 0; v < 256; ++v) {
        cu8_lut[v] = (static_cast<float>(v) - 127.4f) / 128.0f;
    }
    std::vector<float> cu8_float(a.cu8 ? a.push * 2 : 0);

    const bool audio_i16 = a.fm_audio && a.int16;
    const size_t per_sample_bytes =
        a.cu8 ? 2u : (audio_i16 ? 2u : (a.fm_audio ? 4u : (a.int16 ? 4u : 8u)));
    std::vector<float> audio_float(audio_i16 ? a.push : 0);
    const float audio_gain = static_cast<float>(1.0 / a.audio_scale);
    int refused = 0;
    std::vector<uint8_t> raw(a.push * per_sample_bytes);
    size_t total = 0;
    while (true) {
        size_t want = raw.size();
        size_t got = in.read(raw.data(), want);
        size_t samples = got / per_sample_bytes;
        if (samples == 0) break;
        int rc;
        if (audio_i16) {
            for (size_t i = 0; i < samples; ++i) {
                int16_t v;
                std::memcpy(&v, raw.data() + 2 * i, sizeof(v));
                audio_float[i] = static_cast<float>(v) * audio_gain;
            }
            rc = sonde_push_fm_audio(ctx, audio_float.data(), samples, a.sample_rate);
        } else if (a.fm_audio) {
            rc = sonde_push_fm_audio(ctx, reinterpret_cast<const float*>(raw.data()), samples, a.sample_rate);
        } else if (a.cu8) {
            for (size_t i = 0; i < samples * 2; ++i) cu8_float[i] = cu8_lut[raw[i]];
            rc = sonde_push_iq(ctx, cu8_float.data(), samples, a.sample_rate, a.center_hz);
        } else {
            rc = sonde_push_iq(ctx, raw.data(), samples, a.sample_rate, a.center_hz);
        }
        // A push the library refuses would otherwise read as "nothing
        // decoded". The rate and the centre were checked above, so this is
        // not expected; say what was pushed.
        if (rc != 0) { refused = 1; break; }
        total += samples;
    }
    const bool read_error = std::ferror(f) != 0;
    sonde_flush(ctx);
    if (refused) {
        std::fprintf(stderr, "error: the library refused the samples (sample rate %.17g Hz, "
                             "centre %.17g Hz)\n", a.sample_rate, a.center_hz);
        return finish(1);
    }
    if (read_error) {
        std::fprintf(stderr, "error: reading %s failed\n", a.input.c_str());
        return finish(1);
    }
    if (total == 0) {
        std::fprintf(stderr, "error: no samples in %s\n", a.input.c_str());
        return finish(1);
    }
    if (g_dump.enabled) {
        std::printf("END pushed=%zu frames=%zu\n", total, g_dump.frames);
    } else {
        std::printf("done: pushed %zu samples\n", total);
    }
    return finish(0);
}
