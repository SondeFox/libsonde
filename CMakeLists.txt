# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# libsonde: portable radiosonde decoder core.
#
# This one file serves three kinds of build:
#   1. an ESP-IDF component: put this directory in EXTRA_COMPONENT_DIRS. The
#      component is named after the directory, so keep the name "libsonde";
#   2. a standalone host build:  cmake -S . -B build && cmake --build build;
#   3. add_subdirectory() from a parent project, which then owns the options
#      and the language standard.

set(LIBSONDE_SOURCES
    src/types.cpp
    src/target_store.cpp
    src/channelizer.cpp
    src/centered_afsk.cpp
    src/pipeline.cpp
    src/context.cpp
    src/c_api.cpp
    src/reed_solomon.cpp
    src/rs41_protocol.cpp
    src/rs41_decoder.cpp
    src/rs41_demod.cpp
    src/rs41_calibration.cpp
    src/sonde_registry.cpp
    src/dfm_decoder.cpp
    src/m10_decoder.cpp
    src/multi_demod.cpp
    # Embedded-profile DFM lane (used by MultiDemod only when SONDE_EMBEDDED;
    # always compiled so host tests can exercise it in both profiles).
    src/dfm_lane_embedded.cpp
    # AFSK lanes (iMet-1/iMet-4, SRS-C50).
    src/afsk_demod.cpp
    src/afsk_lanes.cpp
    src/imet_decoder.cpp
    src/c50_decoder.cpp
    # Amateur lanes: Horus Binary 4FSK and openSTRATOkit RTTY
    # (amateur_packets.h is a header-only codec an uploader can share).
    src/horus_decoder.cpp
    src/amateur_demod.cpp
    src/amateur_lanes.cpp
)

# Translation units that must keep exact IEEE arithmetic: they follow another
# implementation operation for operation (no reassociation, no fused
# multiply-add), including under custom global flags.
set(LIBSONDE_STRICT_FP_SOURCES
    src/centered_afsk.cpp
    src/afsk_demod.cpp
    src/amateur_demod.cpp
)

# ---------------------------------------------------------------------------
# 1. ESP-IDF component. The embedded numeric profile is selected by
#    ESP_PLATFORM in src/numeric_profile.h.
if(ESP_PLATFORM)
    # ESP32-S3: vector kernel of the int16 front end (channelizer.h,
    # Int16CicMixer); every other target runs the portable loop.
    set(LIBSONDE_TARGET_SOURCES)
    if(IDF_TARGET STREQUAL "esp32s3")
        list(APPEND LIBSONDE_TARGET_SOURCES src/s3_dsp.S)
    endif()
    # Only include/ is the interface; src/ is internal and not on a
    # consumer's include path.
    idf_component_register(SRCS ${LIBSONDE_SOURCES} ${LIBSONDE_TARGET_SOURCES}
                           INCLUDE_DIRS include
                           PRIV_INCLUDE_DIRS src
                           REQUIRES pthread)
    if(IDF_TARGET STREQUAL "esp32s3")
        target_compile_definitions(${COMPONENT_LIB} PRIVATE SONDE_S3_SIMD=1)
    endif()
    # Same warnings as the host minus -Wpedantic.
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
    set_source_files_properties(${LIBSONDE_STRICT_FP_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-fno-fast-math;-ffp-contract=off")
    return()
endif()

# ---------------------------------------------------------------------------
# 2. / 3. Host build.
cmake_minimum_required(VERSION 3.16)

set(LIBSONDE_VERSION 0.4.0)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(libsonde LANGUAGES C CXX VERSION ${LIBSONDE_VERSION})
    set(LIBSONDE_TOP_LEVEL ON)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
        set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
    endif()
    # Position-independent code, so the archive can go into a shared library.
    set(CMAKE_POSITION_INDEPENDENT_CODE ON)
else()
    set(LIBSONDE_TOP_LEVEL OFF)
endif()

option(SONDE_BUILD_TESTS "Build the libsonde unit tests" ${LIBSONDE_TOP_LEVEL})
option(SONDE_BUILD_BENCH "Build the development benchmarks in bench/" ${LIBSONDE_TOP_LEVEL})
option(SONDE_BUILD_CLI   "Build the sonde_replay command-line tool" ${LIBSONDE_TOP_LEVEL})
option(SONDE_BUILD_EXAMPLES "Build the example programs in examples/" ${LIBSONDE_TOP_LEVEL})

add_library(sonde ${LIBSONDE_SOURCES})
add_library(sonde::sonde ALIAS sonde)
target_compile_features(sonde PUBLIC cxx_std_17)

# Only include/ is the interface. src/ is internal: a consumer of
# sonde::sonde does not get it on its include path. The tests and benches of
# this tree, which reach into the internals on purpose, add it themselves.
target_include_directories(sonde
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)

# Threading for the DSP worker.
find_package(Threads REQUIRED)
target_link_libraries(sonde PUBLIC Threads::Threads)

# Tighten warnings on the host but never make them errors (toolchains differ).
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(sonde PRIVATE -Wall -Wextra -Wpedantic)
    set_source_files_properties(${LIBSONDE_STRICT_FP_SOURCES} PROPERTIES
        COMPILE_OPTIONS "-fno-fast-math;-ffp-contract=off")
endif()

# The exact FIR arithmetic split was verified only for this Mac Release compiler
# and its default -O3 flags. Unknown/direct/custom-flag builds retain the scalar
# path until their own code generation and raw-bit oracle have been reviewed.
# Sanitizer builds (SONDE_SANITIZE) add their flags as compile options, not via
# CMAKE_CXX_FLAGS, so they are excluded explicitly: ASan/UBSan instrumentation
# changes the FIR's code generation and broke test_channelizer's raw-bit check
# with AppleClang 21.0.0.21000101.
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin"
   AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm64|aarch64)$"
   AND CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"
   AND CMAKE_CXX_COMPILER_VERSION VERSION_EQUAL "21.0.0.21000101"
   AND CMAKE_CXX_FLAGS STREQUAL ""
   AND CMAKE_CXX_FLAGS_RELEASE STREQUAL "-O3 -DNDEBUG"
   AND NOT SONDE_SANITIZE)
    target_compile_definitions(sonde PRIVATE
        "$<$<CONFIG:Release>:SONDE_MACOS_FIR_SIMD_RELEASE=1>")
endif()

set_target_properties(sonde PROPERTIES
    OUTPUT_NAME sonde
    VERSION ${LIBSONDE_VERSION}
    SOVERSION 0)

# Numeric profile (src/numeric_profile.h). "reference" is what phones and
# desktops run and stays the default; "embedded" builds the embedded numerics
# (no per-sample double, integer decimation front end) on the host so both
# profiles can be tested there. ESP-IDF builds select embedded via ESP_PLATFORM.
set(SONDE_NUMERIC_PROFILE "reference" CACHE STRING
    "libsonde numeric profile: reference | embedded")
set_property(CACHE SONDE_NUMERIC_PROFILE PROPERTY STRINGS reference embedded)
if(SONDE_NUMERIC_PROFILE STREQUAL "embedded")
    # The embedded DSP code pins -ffp-contract=off itself (pragma) and writes
    # its fused operations as explicit std::fma; the shared decoder and
    # protocol code keeps the reference flags so per-frame double math
    # (positions, calibration) is identical in both profiles.
    target_compile_definitions(sonde PUBLIC SONDE_NUMERIC_PROFILE=1)
elseif(NOT SONDE_NUMERIC_PROFILE STREQUAL "reference")
    message(FATAL_ERROR "SONDE_NUMERIC_PROFILE must be reference or embedded")
endif()

# Embedded-profile twin of the library for host profile-equivalence tests:
# same sources, embedded numerics, separate archive. Only for host development
# builds.
option(SONDE_BUILD_EMBEDDED_TWIN
       "Also build sonde_embedded (embedded numeric profile) for equivalence tests"
       ${SONDE_BUILD_TESTS})
if(SONDE_BUILD_EMBEDDED_TWIN AND SONDE_NUMERIC_PROFILE STREQUAL "reference")
    add_library(sonde_embedded STATIC ${LIBSONDE_SOURCES})
    target_compile_features(sonde_embedded PUBLIC cxx_std_17)
    target_include_directories(sonde_embedded
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(sonde_embedded PUBLIC SONDE_NUMERIC_PROFILE=1)
    target_link_libraries(sonde_embedded PUBLIC Threads::Threads)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(sonde_embedded PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

# ASan/UBSan. PUBLIC, so every test and bench that links either library is
# instrumented too.
option(SONDE_SANITIZE "Build libsonde and everything linking it with ASan/UBSan" OFF)
if(SONDE_SANITIZE)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        message(FATAL_ERROR "SONDE_SANITIZE requires Clang or GCC")
    endif()
    # float-cast-overflow is named because GCC's "undefined" group leaves it
    # out (Clang's has it): a NaN converted to an integer must be reported.
    set(_sonde_san -fsanitize=address,undefined,float-cast-overflow
                   -fno-sanitize-recover=all -fno-omit-frame-pointer)
    foreach(_sonde_lib sonde sonde_embedded)
        if(TARGET ${_sonde_lib})
            target_compile_options(${_sonde_lib} PUBLIC ${_sonde_san})
            target_link_options(${_sonde_lib} PUBLIC ${_sonde_san})
        endif()
    endforeach()
endif()

# Development benchmarks and oracles (bench/): not installed, not tests.
if(SONDE_BUILD_BENCH)
    # sonde_bench(<name> [TWIN] [STRICT_FP] [TESTDATA]): bench/<name>.cpp against
    # this tree's profile and, with TWIN, against sonde_embedded as well.
    function(sonde_bench name)
        cmake_parse_arguments(B "TWIN;STRICT_FP;TESTDATA" "" "" ${ARGN})
        set(_targets ${name})
        add_executable(${name} bench/${name}.cpp)
        target_link_libraries(${name} PRIVATE sonde)
        if(B_TWIN AND TARGET sonde_embedded)
            add_executable(${name}_embedded bench/${name}.cpp)
            target_link_libraries(${name}_embedded PRIVATE sonde_embedded)
            list(APPEND _targets ${name}_embedded)
        endif()
        foreach(_t ${_targets})
            target_include_directories(${_t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests
                                                     ${CMAKE_CURRENT_SOURCE_DIR}/src)
            if(B_STRICT_FP)
                target_compile_options(${_t} PRIVATE -ffp-contract=off)
            endif()
            if(B_TESTDATA)
                target_compile_definitions(${_t} PRIVATE
                    SONDE_TESTDATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/testdata")
            endif()
        endforeach()
    endfunction()

    # What a multi-chain band scanner would cost.
    sonde_bench(scan_bench)
    # DFM lane equivalence/cost oracle (run in both numeric profiles, diff;
    # its "fixtures" mode replays the recordings under testdata/).
    sonde_bench(dfm_lane_bench TESTDATA)
    # False-decode / retention oracle.
    sonde_bench(decoder_quality_bench TWIN)
    # CW sweep across the input span, both profiles.
    sonde_bench(tab5_cw_sweep TWIN)
    # Host cost of the AFSK lanes per input sample, and packet yield against
    # noise (Kotlin arithmetic vs this build's pipeline).
    sonde_bench(afsk_cost_bench TWIN STRICT_FP)
    sonde_bench(afsk_yield_bench TWIN STRICT_FP)
    # Host cost and memory of the Amateur lanes.
    sonde_bench(amateur_cost_bench TWIN STRICT_FP)

    # The benches are compiled with the warning flags of the library and its
    # tests, so that "no warning" covers every unit a default build makes.
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        foreach(_bench scan_bench dfm_lane_bench tab5_cw_sweep tab5_cw_sweep_embedded
                       decoder_quality_bench decoder_quality_bench_embedded
                       afsk_cost_bench afsk_cost_bench_embedded
                       afsk_yield_bench afsk_yield_bench_embedded
                       amateur_cost_bench amateur_cost_bench_embedded)
            if(TARGET ${_bench})
                target_compile_options(${_bench} PRIVATE -Wall -Wextra -Wpedantic)
            endif()
        endforeach()
    endif()
endif()

# Before any subdirectory: a directory added earlier would not have its
# tests registered (cli/ has one).
if(SONDE_BUILD_TESTS)
    enable_testing()
endif()

if(SONDE_BUILD_CLI)
    add_subdirectory(cli)
endif()

if(SONDE_BUILD_TESTS)
    add_subdirectory(tests)
endif()

# After the tests: with them on, each example is also a CTest entry.
if(SONDE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
