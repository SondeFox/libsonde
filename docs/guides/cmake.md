# Use it from CMake

How to make libsonde part of a CMake project, for someone who has built it
once ([Getting started](../getting-started.md)). There are two ways that
work, and one that does not exist.

## A copy or checkout inside your project: `add_subdirectory`

Put the libsonde tree somewhere under your project (a copy, a git submodule
or subtree; see [Vendoring](vendoring.md)) and add it. Link the target
`sonde::sonde`; it carries the include path of `sonde.h`, the C++17
requirement and the thread library.

The block below writes such a project into `build/consumer-src`, with the
example program as its only source, and builds and runs it:

<!-- verify: run -->
```sh
mkdir -p build/consumer-src
cat > build/consumer-src/CMakeLists.txt <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
# CXX is needed even for a C program: libsonde is C++ inside, and CMake
# links with the C++ driver when the language is enabled.
project(consumer LANGUAGES C CXX)

# Second argument: where libsonde's objects go in your build tree. It is
# required because the source directory is outside this project.
add_subdirectory("${LIBSONDE_SOURCE}" libsonde)

add_executable(consumer "${LIBSONDE_SOURCE}/examples/decode_iq.c")
target_link_libraries(consumer PRIVATE sonde::sonde)
CMAKE
cmake -S build/consumer-src -B build/consumer -DCMAKE_BUILD_TYPE=Release -DLIBSONDE_SOURCE="$PWD"
cmake --build build/consumer -j 4
build/consumer/consumer testdata/dfm_real_iq250k_i16.bin 250000
```

When libsonde is not the top-level project its tests, tools, examples and
benchmarks are off: the consumer above builds the library and nothing else.
Turn one on with its option before `add_subdirectory`, for example
`set(SONDE_BUILD_CLI ON)`. [Build options](../reference/cmake-options.md)
lists them. Your project decides the C++ standard (17 or newer) and the
build type. **Give it one.** Inside another project libsonde does not choose
a build type, and CMake's default is no optimisation at all, which makes a
signal-processing library many times slower: configure with
`-DCMAKE_BUILD_TYPE=Release` (or `RelWithDebInfo`).

## Fetched at configure time: `FetchContent`

`FetchContent` downloads the source and then does the same
`add_subdirectory`. Pin it to a release tag or, better, to a commit hash: a
branch name gives you a different library next week.

Start in a new, empty directory outside the libsonde checkout. Put your
program there as `main.c` (a copy of
[`examples/decode_iq.c`](../../examples/decode_iq.c) will do) and this
`CMakeLists.txt` beside it; `GIT_TAG` also takes a full commit hash:

```cmake
cmake_minimum_required(VERSION 3.16)
project(consumer LANGUAGES C CXX)

include(FetchContent)
FetchContent_Declare(libsonde
    GIT_REPOSITORY https://github.com/SondeFox/libsonde.git
    GIT_TAG        v0.4.0)
FetchContent_MakeAvailable(libsonde)

add_executable(consumer main.c)
target_link_libraries(consumer PRIVATE sonde::sonde)
```

Then, in that directory:

<!-- verify: skip (needs the published repository and network access) -->
```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
```

The repository's CI builds a consumer of this form in its `documents` job,
fetching from the checkout it is running on.

## Not available: `install` and `find_package`

libsonde has no install target and ships no package configuration file.
`find_package(sonde)` cannot find it, and there is no system-wide
installation to link against. It is meant to be built from source as part of
the program that uses it, at a version that program chose.

## Without CMake

Compile the files listed in `LIBSONDE_SOURCES` in
[`CMakeLists.txt`](../../CMakeLists.txt) as C++17 with `include/` and `src/`
on the include path, and link the thread library. Compile the files listed
in `LIBSONDE_STRICT_FP_SOURCES` with `-fno-fast-math -ffp-contract=off`:
they must keep exact IEEE arithmetic. Define `SONDE_NUMERIC_PROFILE=1` for
the whole library to select the embedded profile
([numeric profiles](../explanation/numeric-profiles.md)).
