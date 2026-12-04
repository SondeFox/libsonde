# How it is tested, and what is not

What the test suite of this repository establishes, how it does it, and
where its knowledge ends. For anyone deciding how far to trust a decoder,
and for contributors deciding what a change needs.

## What the tests are made of

There is no test framework to install: `tests/test_harness.h` is a small
header, each `tests/test_<name>.cpp` is one executable, and CTest runs them.

| Kind of evidence | What it shows | Where |
|---|---|---|
| Synthetic frames and signals | a decoder recovers exactly the frame that a builder in the tests modulated, across rates, offsets and noise levels | `tests/*_frame_builder.h`, `tests/*_scene.h`, most tests |
| Recordings of real sondes | the whole chain decodes real transmissions; the tests assert the decoded serial, time, position and sensor values | four recordings under `testdata/`, read by `rs41`, `other_sondes`, `dfm_config`, `scan_chains` and others |
| Calibration data of two RS41 flights | the humidity conversion gives the same numbers as when the vectors were made | `testdata/rs41_humidity/`, `rs41_calibration` |
| Golden vectors from another implementation | the AFSK and amateur lanes decode the same frames, field for field, as the Kotlin decoders of the SondeFox apps on the same deterministic signals | `testdata/golden/`, `afsk_equivalence`, `amateur_equivalence` |
| Recorded checksum vectors | the M10 / M20 checksum and its single-byte corrector | `m10_checksum` |
| Hostile values | every entry point of the API is called with numbers no caller should send, and the library must refuse or survive them | `hostile_input_1of2`, `hostile_input_2of2`, `hostile_input_embedded` |
| Memory running out | every allocation of a push, of a create and of the allocating setters is made to fail in turn; the call must report it and the context must behave as `sonde.h` says | `retained_input` |
| The replay tool | raw samples give the same records from a file, a pipe, a redirect and a FIFO; option values it cannot use, and a WAV without `--fm-audio`, are refused | `cli/tests/test_replay_inputs.py` (CTest `cli_replay_inputs`; Python 3, Unix-like systems) |
| The examples | the programs the documents show compile and decode the recordings | `examples/`, CTest entries `example_*` |

[File formats](../reference/file-formats.md) describes the recordings and
vector files, and [`PROVENANCE.md`](../../PROVENANCE.md) says which values
in them are not synthetic.

## Two profiles, tested against each other

A reference-profile build also builds the same sources in the embedded
profile, as the library `sonde_embedded`, and runs the tests marked for it
a second time against that twin (`<name>_embedded` in CTest). A build
configured with `-DSONDE_NUMERIC_PROFILE=embedded` runs the suite on the
embedded profile alone. The two profiles are different arithmetic and are
not required to decode the same frames near the sensitivity limit; the
tests state per case what each must achieve
([numeric profiles](numeric-profiles.md)).

## Sanitizers are part of the suite

`-DSONDE_SANITIZE=ON` builds everything with AddressSanitizer and
UndefinedBehaviorSanitizer, including `float-cast-overflow`, which GCC's
`undefined` group leaves out. Some defects the tests exist to catch are
invisible without it: a number converted to an integer it does not fit
produces whatever the processor makes of it, and a plain build of
`tests/test_hostile_input.cpp` passes with such a defect in the library. A change to the
library is not tested until the sanitizer build has run in both profiles.

## What runs where

The repository's CI builds and tests on Linux (x86-64 and arm64, GCC and
Clang) and macOS (arm64), in both profiles, as a plain Release build with
warnings as errors, on every push to `main` and every pull request. The
sanitizer build runs there too, with GCC on Linux x86-64, with Clang on
Linux arm64 and with Apple Clang on macOS. GCC's does not run on arm64:
in an arm64 Linux container, the one place it was timed, its tests took
hours under GCC 13. The three builds that do run take minutes. The CI
builds the ESP-IDF example
for one RISC-V and one Xtensa target. It runs `tools/check_docs.py`, which
executes the commands these documents show, and builds a consumer project
that fetches the library with FetchContent.

One vector code path of the channel filter is compiled only by the exact
Apple Clang named in `CMakeLists.txt`. A CI row compiles and tests it only
when its macOS image has that compiler; every other build runs the portable
path.

## What is not tested

- **No radio.** Nothing here receives a signal off the air. The recordings
  are short (0.6 to 30 seconds) and few: four in all. Two are IQ of DFM
  sondes in flight (two flights); two are FM audio of an RS41 and a DFM that
  were not in flight.
- **M20: no real signal at all.** M10: one real frame, without a GPS fix.
  The single-byte corrector of both is validated against injected errors
  only.
- **iMet-1 / iMet-4, Horus Binary, openSTRATOkit RTTY: synthetic signals
  only**, generated by the tests. The SRS-C50 packets and one Horus Binary
  v1 packet are real ones, re-modulated by the tests.
- **RS41 pressure** (RS41-SGP) is not converted, and so not tested. The
  humidity vectors are the conversion's own output for two flights, not an
  outside measurement.
- **Sensitivity is not specified.** The tests pin behaviour at chosen noise
  levels for chosen noise seeds; they do not measure a sensitivity figure,
  and none is claimed.
- **Processor time and memory are not tested.** The programs under `bench/`
  measure them for development; nothing fails when they change.
- **The band scan plan** is tested for what it accepts and refuses, not by
  sweeping onto a signal.
- **ESP-IDF builds are compiled, not run.** No test executes on a
  microcontroller in this repository.
- **Windows and MSVC**: never built. **Big-endian machines**: never built.
  **A shared-library build**: never built.
- **No fuzzing campaign.** `tests/test_hostile_input.cpp` is a fixed, deterministic set of
  cases, not a fuzzer.
- **Long runs.** No test runs a context for hours; leaks and slow drifts
  over such times are not covered beyond what the sanitizers see in
  seconds.

[Limits and known issues](limits.md) lists what follows from this for a
user.
