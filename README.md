# libsonde

[![ci](https://github.com/SondeFox/libsonde/actions/workflows/ci.yml/badge.svg?branch=main&event=push)](https://github.com/SondeFox/libsonde/actions/workflows/ci.yml)
[![esp-idf](https://github.com/SondeFox/libsonde/actions/workflows/esp-idf.yml/badge.svg)](https://github.com/SondeFox/libsonde/actions/workflows/esp-idf.yml)

A portable C++17 radiosonde decoder with a single C interface,
[`include/sonde.h`](include/sonde.h). It takes IQ samples, FM-demodulated
audio, or hard symbols from a packet radio, and reports decoded telemetry
through a callback. It drives no hardware and does no networking.

It is the decoder of the SondeFox apps and embedded receivers and of the
tracker mode of
[`sdr-fox-node`](https://github.com/SondeFox/sdr-fox-node/tree/tracker)
([who uses it](docs/consumers.md)); it needs none of them. Uploading to
SondeHub is a separate library on top of it:
[`libsonde_app`](https://github.com/SondeFox/libsonde_app).

## What it decodes

| Decoder | Air interface | In the API | What the tests use |
|---|---|---|---|
| Vaisala RS41 | 4800 baud GFSK, Reed–Solomon | on in the default configuration | synthetic frames; one 1.7 s recording; calibration blobs and measurement vectors of two flights |
| Graw DFM (reported as DFM, DFM06 or DFM17; never as DFM09) | 2500 chips/s 2FSK, Manchester | `SONDE_DECODERS_FSK` | synthetic frames; three recordings (two flights) |
| Meteomodem M10 / M20 | 9616 / 9600 chips/s GFSK, biphase-mark | `SONDE_DECODERS_FSK` | synthetic frames; for M10 also one real frame without a GPS fix |
| Intermet iMet-1 / iMet-4 | 1200 baud AFSK | `SONDE_DECODERS_AFSK` | synthetic signals only |
| Meteolabor SRS-C50 | 2400 baud AFSK | `SONDE_DECODERS_AFSK` | synthetic signals carrying 22 packets of one real flight |
| Horus Binary v1 / v2 / v3 | 100 baud 4FSK | `SONDE_DECODERS_HORUS` | synthetic signals; one real v1 packet |
| openSTRATOkit RTTY | 300 baud, 610 Hz shift | `SONDE_DECODERS_RTTY` | synthetic signals only |

Every decoder is built in both numeric profiles (the reference profile of
host builds and the embedded profile of ESP-IDF builds; see
[numeric profiles](docs/explanation/numeric-profiles.md)).

A context made with `sonde_config_defaults()` decodes **RS41 only**. Set
`enable_all_decoders` in the configuration, or call
`sonde_set_decoders(ctx, 1, SONDE_DECODERS_FSK)`, to add DFM and M10 / M20;
the AFSK and Amateur lanes are separate bits of the same call.

`sonde_type` in `sonde.h` also names DFM09, RS92, iMet-54, LMS6, Meisei, MRZ
and MTS01. Those values are never reported. No record is ever typed DFM09:
the frames carry nothing that tells a DFM09 from a DFM17, so such a sonde is
reported as DFM or as DFM17. For the others there is no decoder.

## Quick start

It needs CMake 3.16 or newer and a C++17 compiler (Clang or GCC), and has no
other dependency. Build it, run its tests, and decode a recording that is in
the repository:

<!-- verify: run -->
```sh
cmake -S . -B build
cmake --build build -j 4
ctest --test-dir build --output-on-failure -j 4
```

`ctest --test-dir` needs CMake 3.20; with an older CMake run `ctest` inside
`build/`.

<!-- verify: run; expect 9 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/dfm_real_iq250k_i16.bin --int16 --sample-rate 250000
```

`sonde_replay` prints one `[telemetry]` line per decoded frame, nine for
this 2.75 s recording of a DFM sonde, each with the fields of that frame
(`...` stands for values left out here):

```text
replaying testdata/dfm_real_iq250k_i16.bin @ 250000 Hz, center 403500000 Hz (int16 IQ)
[telemetry] serial= confirmed=0 subtype=-- frame=4 crc=1 time=... lat=... lon=... alt=4841.5 speed=8.7 climb=-7.55 batt=-- sats=20 snr=-- T=-- RH=-- P=--
```

The serial is still empty: a DFM sonde spreads it over many frames, and the
recording is too short for it. The first of the nine lines still has
`alt=0.0`, and `frame` stays at 4: a DFM sends its altitude and its counter
on slow channels. `center 403500000` is the tool's default, and the
frequency in each record is the one named with `--center` and `--freq`: the
file does not record where the radio was tuned.

## A minimal program

This is [`examples/decode_iq.c`](examples/decode_iq.c), complete. It is built
with the library and run by the test suite.

<!-- include: examples/decode_iq.c -->
```c
#include <sonde.h>

#include <stdio.h>
#include <stdlib.h>

static int records;

/* Runs on the thread that decodes: here, inside sonde_push_iq. */
static void on_event(const sonde_event* e, void* user) {
    (void)user;
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry* t = e->telemetry;    /* copy what you keep */
    printf("serial=%s frame=%u altitude=%.1f m satellites=%d\n",
           t->serial[0] ? t->serial : "(not yet known)",
           (unsigned)t->frame_counter, t->altitude_meters, t->sats);
    records++;
}

int main(int argc, char** argv) {
    if (argc != 3) {
        fprintf(stderr, "usage: %s FILE SAMPLE_RATE_HZ\n", argv[0]);
        return 2;
    }
    const double rate = atof(argv[2]);

    sonde_config cfg;
    sonde_config_defaults(&cfg);        /* RS41 only, worker thread on */
    cfg.use_worker_thread = 0;          /* decode inside sonde_push_iq */
    cfg.enable_all_decoders = 1;        /* add DFM and M10 / M20 */
    cfg.sample_format = SONDE_SAMPLE_INT16_IQ;
    cfg.input_sample_rate = rate;
    sonde_context ctx = sonde_context_create(&cfg);
    if (!ctx) {                         /* a configuration it refuses */
        fprintf(stderr, "sample rate %s is outside what libsonde takes\n", argv[2]);
        return 2;
    }
    sonde_set_event_callback(ctx, on_event, NULL);

    FILE* f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        sonde_context_destroy(ctx);
        return 1;
    }
    static int16_t iq[2 * 4096];        /* interleaved I, Q */
    size_t n;
    while ((n = fread(iq, 2 * sizeof iq[0], 4096, f)) > 0) {
        /* n complex samples. Rate 0: the configured one. Centre 0: the
         * buffer is centred on the frequency being decoded. */
        if (sonde_push_iq(ctx, iq, n, 0.0, 0.0) != 0) {
            fprintf(stderr, "push refused\n");
            break;
        }
    }
    fclose(f);
    sonde_flush(ctx);
    sonde_context_destroy(ctx);
    return records > 0 ? 0 : 1;
}
```

<!-- verify: run -->
```sh
build/examples/example_decode_iq testdata/dfm_real_iq250k_i16.bin 250000
```

<!-- verify: stdout -->
```text
serial=(not yet known) frame=4 altitude=0.0 m satellites=20
serial=(not yet known) frame=4 altitude=4841.5 m satellites=20
serial=(not yet known) frame=4 altitude=4841.5 m satellites=20
serial=(not yet known) frame=4 altitude=4841.5 m satellites=20
serial=(not yet known) frame=4 altitude=4841.5 m satellites=20
serial=(not yet known) frame=4 altitude=4834.1 m satellites=20
serial=(not yet known) frame=4 altitude=4834.1 m satellites=20
serial=(not yet known) frame=4 altitude=4834.1 m satellites=20
serial=(not yet known) frame=4 altitude=4834.1 m satellites=20
```

The first record has no altitude yet: a DFM sonde sends its position in
pieces, and `position_epoch_complete` in the record says when they belong
together ([telemetry fields](docs/reference/telemetry.md)).

## Documentation

| | |
|---|---|
| [Getting started](docs/getting-started.md) | build, replay a recording, write and build a first program |
| [Guides](docs/README.md#guides) | CMake, live IQ from an SDR, FM audio, scanning, amateur payloads, ESP-IDF, vendoring, [when it prints nothing](docs/guides/troubleshooting.md) |
| [Reference](docs/README.md#reference) | the C API, `sonde_replay`, build options, telemetry fields, file formats; the same API generated from the header (`mkdir -p build && doxygen docs/Doxyfile`) |
| [Explanation](docs/README.md#explanation) | architecture, the two numeric profiles, threading and memory, hostile input, how it is tested, limits |
| [Who uses it](docs/consumers.md) | how the SondeFox apps and `sdr-fox-node` take it in |

## Status and versioning

The interface is version 0.4.0 (`SONDE_API_VERSION_MAJOR`, `_MINOR` and
`_PATCH` in `sonde.h`); the notes at the top of that header and
[`CHANGELOG.md`](CHANGELOG.md) say what each version changed. Before 1.0 a
new minor version may change a struct layout or what a call does: recompile
every user of the header when it changes. Enumerators are only ever
appended, so their values stay.

Only `include/sonde.h` is the interface. Headers under `src/` are internal
and are not on the include path of a program that links `sonde::sonde`. One
other project is allowed to reach in: `libsonde_app` compiles against
`src/amateur_packets.h` and `tests/test_harness.h`, which is why its
versions are tied to this library's.

It is built and tested on Linux and macOS with GCC and Clang, and built for
ESP32 targets with ESP-IDF. Windows and MSVC are untested.
[Limits and known issues](docs/explanation/limits.md) lists what is missing.

## Questions, bugs, contributions

- Questions and bugs: the
  [issue tracker](https://github.com/SondeFox/libsonde/issues). A decoder bug
  needs the facts the issue form asks for.
- Security: [`SECURITY.md`](SECURITY.md) (private reporting, not a public
  issue).
- Changes: [`CONTRIBUTING.md`](CONTRIBUTING.md) and the
  [code of conduct](CODE_OF_CONDUCT.md).

## Licence

Apache-2.0: [`LICENSE`](LICENSE), [`NOTICE`](NOTICE). Where the protocol
facts and the test data come from: [`PROVENANCE.md`](PROVENANCE.md).
