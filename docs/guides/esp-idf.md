# Build for ESP32 with ESP-IDF

How to use libsonde as a component of an ESP-IDF project, and what is known
about its size there. For someone who has an ESP-IDF project that builds.

## Add the component

The repository root is an ESP-IDF component. Put a checkout or a copy next
to your project (or inside it) and name its directory in
`EXTRA_COMPONENT_DIRS` in your project's top-level `CMakeLists.txt`, before
`project.cmake` is included:

```cmake
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../libsonde")
```

ESP-IDF names a component after its directory. Keep the directory name
`libsonde` and require it from the component that calls it:

```cmake
idf_component_register(SRCS "main.c" REQUIRES libsonde)
```

[`examples/esp-idf`](../../examples/esp-idf) is a complete project of this
kind: one short C file that creates a context, pushes one block and destroys
it:

<!-- verify: skip (needs an ESP-IDF installation; the repository's CI builds it) -->
```sh
idf.py -C examples/esp-idf set-target esp32c3 build
```

The repository's CI builds that project for `esp32c3` (RISC-V) and
`esp32s3` (Xtensa) with ESP-IDF 5.5.5. It is built there, not run: no
hardware is attached to the CI.

## What the component build does

| | |
|---|---|
| Numeric profile | embedded, selected by `ESP_PLATFORM` ([numeric profiles](../explanation/numeric-profiles.md)) |
| Sources | every file of `LIBSONDE_SOURCES`; on `esp32s3` also `src/s3_dsp.S`, a vector kernel of the 16-bit front end. Other targets run the portable loop |
| Requires | `pthread` |
| Compiler flags | ESP-IDF's, plus `-Wall -Wextra`; three files are compiled with `-fno-fast-math -ffp-contract=off` |
| C++ exceptions | not needed. The example is built with ESP-IDF's default, exceptions off. Without them the library cannot turn an allocation failure into a return value: see [threading and memory](../explanation/threading-and-memory.md) |

The host options (`SONDE_BUILD_TESTS` and the rest) do not exist in a
component build.

## Choices that matter on a microcontroller

- **Push 16-bit IQ** (`SONDE_SAMPLE_INT16_IQ`) if your radio delivers
  integers: the embedded profile's front end is an integer one. Float IQ
  must stay within ±1.
- **Decode on your own task** (`use_worker_thread = 0`) or let the library
  start a thread; either way the decoding task needs far more stack than
  ESP-IDF's defaults. The example sets `CONFIG_ESP_MAIN_TASK_STACK_SIZE` to
  32768 as a starting point. That number is not a measured minimum: measure
  with `uxTaskGetStackHighWaterMark()` in your receiver.
- **Enable only the decoders you need** with `sonde_set_decoders`. Each
  family costs processor time for every sample, and the RTTY lane keeps one
  second of channel IQ, about 200 kB.
- **`sonde_set_demod_rate`** (48000 or 96000) and **`sonde_set_iq_dc_notch`**
  are honoured by this profile only; the
  [API reference](../reference/api.md#embedded-receiver-controls) says when
  each applies.

## Measured size

The library's share of the example application, taken from the linker map
(ESP-IDF 5.5.5, GCC 14.2.0, ESP-IDF's default optimisation `-Og`, all
decoders linked):

| Target | Code (`.text`) | Constants (`.rodata`) | Static RAM (`.data` + `.bss`) |
|---|---|---|---|
| `esp32s3` | 192 889 bytes | 9 733 bytes | 3 216 bytes |
| `esp32c3` | 239 926 bytes | 12 955 bytes | 3 216 bytes |

Static RAM is small because a context and its decode chains live on the
heap.

## Not measured here

Heap use per context, stack depth, and processor load per sample rate have
not been measured for this page, and no figure is given. They depend on the
target, the sample rate and the decoders enabled. The `sdr-fox-node`
firmware runs this library on ESP32-S3 boards and reports its own
measurements in its documentation ([who uses it](../consumers.md)).
