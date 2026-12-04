# libsonde documentation

Each page has one job. Start with the tutorial; come back to the guides when
you have a task, to the reference when you need a fact, and to the
explanations when you want to know why.

## Tutorial

- [Getting started](getting-started.md): build the library, replay a
  recording, write and build a first program, read the telemetry.

## Guides

- [Use it from CMake](guides/cmake.md)
- [Feed live IQ from an SDR](guides/live-iq.md)
- [Decode FM audio and WAV files](guides/fm-audio.md)
- [Scan: several frequencies at once, or a band](guides/scanning.md)
- [Decode amateur payloads: Horus Binary and RTTY](guides/amateur-payloads.md)
- [Build for ESP32 with ESP-IDF](guides/esp-idf.md)
- [Vendor it into an application](guides/vendoring.md)
- [When it prints nothing](guides/troubleshooting.md)

## Reference

- [The C API, by task](reference/api.md)
- [Telemetry fields and units](reference/telemetry.md)
- [`sonde_replay`: options and exit status](reference/sonde_replay.md)
- [Build options](reference/cmake-options.md)
- [Recordings and vector files](reference/file-formats.md)
- The API generated from the comments of `include/sonde.h`:
  `mkdir -p build && doxygen docs/Doxyfile` writes it to `build/api/html`;
  the `docs` workflow builds it on every push to `main`.

## Explanation

- [Architecture: from samples to events](explanation/architecture.md)
- [The two numeric profiles](explanation/numeric-profiles.md)
- [Threading and memory](explanation/threading-and-memory.md)
- [Values a caller hands over](explanation/hostile-input.md)
- [How it is tested, and what is not](explanation/testing.md)
- [Limits and known issues](explanation/limits.md)

## Around the library

- [Who uses it](consumers.md): the SondeFox apps and the `sdr-fox-node`
  firmware.
- [`CHANGELOG.md`](../CHANGELOG.md), [`CONTRIBUTING.md`](../CONTRIBUTING.md),
  [`SECURITY.md`](../SECURITY.md), [`PROVENANCE.md`](../PROVENANCE.md).

## How these pages are kept true

`tools/check_docs.py` runs in the repository's CI. It executes the commands
the pages show, compares the output where a page prints it, checks that the
code blocks taken from `examples/` are those files, follows every relative
link, and compares the API reference with `include/sonde.h` name by name. A
command that needs a radio or a file of your own is marked as not run, with
the reason, in the page's source.
