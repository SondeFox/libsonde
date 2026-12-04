# Build options

Reference for the CMake options of the host build and for the three ways
the one `CMakeLists.txt` is used. For how to use them see the
[CMake guide](../guides/cmake.md) and the [ESP-IDF guide](../guides/esp-idf.md).

## Three kinds of build

| Build | How it is selected | What is built |
|---|---|---|
| Top-level host build | `cmake -S . -B build` in this repository | the library, the tests, `sonde_replay`, the examples, the benchmarks |
| Part of another project | `add_subdirectory()` | the library only, unless an option below is set |
| ESP-IDF component | the directory is in `EXTRA_COMPONENT_DIRS` | the library in the embedded profile; none of the options below exist |

A top-level build sets C++17 without extensions, `Release` when no build
type is given, and position-independent code. As part of another project
the library leaves all three to that project and only requires C++17.

## Options

| Option | Default | Effect |
|---|---|---|
| `SONDE_NUMERIC_PROFILE` | `reference` | `embedded` builds the whole tree in the embedded numeric profile |
| `SONDE_BUILD_TESTS` | on when top-level | the tests under `tests/`, and the CTest entries of the examples |
| `SONDE_BUILD_EMBEDDED_TWIN` | the value of `SONDE_BUILD_TESTS` | in a reference build, also build `sonde_embedded`, the same sources in the embedded profile, and run the twin tests against it |
| `SONDE_BUILD_CLI` | on when top-level | `sonde_replay`, and `sonde_replay_embedded` when the twin is built |
| `SONDE_BUILD_EXAMPLES` | on when top-level | the programs under `examples/` |
| `SONDE_BUILD_BENCH` | on when top-level | the development benchmarks under `bench/` |
| `SONDE_SANITIZE` | `OFF` | AddressSanitizer and UndefinedBehaviorSanitizer, with `float-cast-overflow`, on the library and everything that links it; Clang or GCC only. With GCC the time limits the tests set are six times as long (`cmake/sanitizer_limits.cmake`) |
| `SONDE_TESTDATA_DIR` | `testdata` | where the tests look for the recordings. The benchmarks under `bench/` always read `testdata/` of the source tree |

## Targets

| Target | What it is |
|---|---|
| `sonde`, alias `sonde::sonde` | the library, static by default. Carries its include directories, C++17 and the thread library. A shared build (`BUILD_SHARED_LIBS`) is not built or tested by this repository |
| `sonde_embedded` | the embedded-profile twin, static, for the tests |
| `sonde_replay`, `sonde_replay_embedded` | the replay tool on each |
| `example_decode_iq`, `example_decode_fm_audio`, `example_scan_targets`, `example_decode_cpp` | the examples |
| `test_<name>` | one test executable per file in `tests/`; `test_<name>_embedded` where a test also runs against the twin |

There is no install target and no package configuration file.

## Compiler flags the build adds

- `-Wall -Wextra -Wpedantic` on the library, tests, tool and examples, with
  Clang and GCC. Warnings are not errors in a normal build; the
  repository's CI turns them into errors.
- `-Wno-mismatched-new-delete` on `test_retained_input` and its embedded
  twin, with GCC: that test replaces the global `operator new` and
  `operator delete` with `malloc` and `free` on purpose. No other warning is
  switched off.
- `-fno-fast-math -ffp-contract=off` on the three files of
  `LIBSONDE_STRICT_FP_SOURCES` and on the tests that regenerate another
  implementation's signal sample for sample.
- One vector code path of the channel filter is compiled only by one exact
  Apple Clang Release build; every other compiler runs the portable path
  ([limits](../explanation/limits.md)).

## Requirements

CMake 3.16 or newer; `ctest --test-dir` needs 3.20. A C++17 compiler: GCC
and Clang are built and tested, MSVC is untested. A C99 compiler for the C
examples. Threads. Python 3 for the replay tool's test (left out when no
interpreter is found, and on systems that are not Unix-like) and for
`tools/check_docs.py`.
