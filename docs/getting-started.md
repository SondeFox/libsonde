# Getting started

A walk from a fresh checkout to a program of your own that decodes a
radiosonde recording. It takes a few minutes and needs no radio: the
recordings it uses are in the repository. You need CMake 3.16 or newer and a
C++17 compiler (Clang or GCC) on Linux or macOS.

## 1. Build the library and run its tests

From the root of the repository:

<!-- verify: run -->
```sh
cmake -S . -B build
cmake --build build -j 4
ctest --test-dir build --output-on-failure -j 4
```

This builds the static library `build/libsonde.a`, the replay tool
`build/cli/sonde_replay`, the example programs in `build/examples/`, and the
tests. Every test should pass. (`ctest --test-dir` needs CMake 3.20; with an
older one run `ctest` inside `build/`.) The tests are the slow part, a few
minutes on a laptop, most of it in two tests of the amateur lanes. To go on
at once, leave the `ctest` line for later: the tool and the examples are
built by the line before it.

## 2. Replay a recording

`sonde_replay` pushes a file through the library and prints what comes out.
`testdata/dfm_real_iq250k_i16.bin` is 2.75 seconds of a Graw DFM sonde,
recorded as interleaved 16-bit IQ at 250 000 samples per second:

<!-- verify: run; expect 9 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/dfm_real_iq250k_i16.bin --int16 --sample-rate 250000
```

Nine lines start with `[telemetry]`, one per decoded frame. The other kind
of input is audio from an FM receiver's discriminator.
`testdata/rs41_real_fm96k_i16.bin` is 1.7 seconds of a Vaisala RS41 recorded
that way:

<!-- verify: run; expect 2 lines /^\[telemetry\]/ -->
```sh
build/cli/sonde_replay --input testdata/rs41_real_fm96k_i16.bin --fm-audio --int16 --sample-rate 96000
```

Two frames this time, and these carry a serial with `confirmed=1`: an RS41
sends its serial in every frame, protected by a checksum.
[The `sonde_replay` reference](reference/sonde_replay.md) has every option.

## 3. Build a program of your own

[`examples/decode_iq.c`](../examples/decode_iq.c) is a complete program in
one file: it reads a file of 16-bit IQ and prints a line per telemetry
record. Its core is this:

<!-- include: examples/decode_iq.c -->
```c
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
```

A context holds one receiver's state. You describe the samples you will
push, create the context, and name a function to call when something is
decoded. Then you push samples, block after block:

<!-- include: examples/decode_iq.c -->
```c
    while ((n = fread(iq, 2 * sizeof iq[0], 4096, f)) > 0) {
        /* n complex samples. Rate 0: the configured one. Centre 0: the
         * buffer is centred on the frequency being decoded. */
        if (sonde_push_iq(ctx, iq, n, 0.0, 0.0) != 0) {
            fprintf(stderr, "push refused\n");
            break;
        }
    }
```

Compile that file against the library you built. The library is C++ inside,
so the link step uses the C++ compiler driver, which adds the C++ runtime:

<!-- verify: run -->
```sh
cc -std=c99 -Wall -Wextra -Iinclude -c examples/decode_iq.c -o build/first.o
c++ build/first.o build/libsonde.a -lpthread -o build/first
build/first testdata/dfm_real_iq250k_i16.bin 250000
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

Copy `examples/decode_iq.c` to a file of your own and change it from here. A
project that uses CMake links the target `sonde::sonde` instead of naming
the archive: see [Use it from CMake](guides/cmake.md).

## 4. Read the telemetry

The callback gets a `sonde_event`. For `SONDE_EVENT_TELEMETRY` its
`telemetry` member points at a `sonde_telemetry` record inside the library:
copy what you want to keep before the callback returns.

<!-- include: examples/decode_iq.c -->
```c
static void on_event(const sonde_event* e, void* user) {
    (void)user;
    if (e->type != SONDE_EVENT_TELEMETRY || !e->telemetry) return;
    const sonde_telemetry* t = e->telemetry;    /* copy what you keep */
    printf("serial=%s frame=%u altitude=%.1f m satellites=%d\n",
           t->serial[0] ? t->serial : "(not yet known)",
           (unsigned)t->frame_counter, t->altitude_meters, t->sats);
    records++;
}
```

Three rules save trouble later:

- **A missing measurement is not a zero.** Temperature, humidity, pressure,
  battery voltage and dew point are NaN when the frame carried none; `sats`
  is -1. Test with `isfinite()` before you show or send a value, as
  [`examples/decode_fm_audio.c`](../examples/decode_fm_audio.c) does:

  <!-- include: examples/decode_fm_audio.c -->
  ```c
      /* NaN means "not decoded": test before use. */
      if (isfinite(t->temperature_c)) printf(" temperature=%.1f C", t->temperature_c);
  ```

- **A serial can be present and still unconfirmed.** `serial_confirmed`
  says whether the decoder has verified it. Anything that publishes data
  must require it.
- **A position can be half new.** `position_epoch_complete` says that
  position and altitude belong to the timestamp of the record.

[Telemetry fields and units](reference/telemetry.md) lists every field.

## Where next

- Samples from a radio instead of a file: [live IQ](guides/live-iq.md).
- Nothing is decoded and no error is shown:
  [troubleshooting](guides/troubleshooting.md).
- From C++: [`examples/decode.cpp`](../examples/decode.cpp) holds the context
  in a smart pointer and bridges the callback to a member function.
- More than one sonde in the passband: [scanning](guides/scanning.md).
- A microcontroller: [ESP-IDF](guides/esp-idf.md).
- What happens between `sonde_push_iq` and your callback:
  [architecture](explanation/architecture.md).
