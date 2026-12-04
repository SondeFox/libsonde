# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# libsonde unit tests (host). No external test framework: tests/test_harness.h.
#
# Tests that replay a recorded fixture read it from SONDE_TESTDATA_DIR
# (default: ../testdata; see testdata/README.md).

set(SONDE_TESTDATA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../testdata" CACHE PATH
    "Directory holding the recorded test fixtures")
set(SONDE_GOLDEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../testdata/golden")

# sonde_test(<name> [TWIN] [STRICT_FP] [TIMEOUT <seconds>])
#   test_<name>.cpp against this tree's library as CTest <name>; with TWIN
#   also against sonde_embedded as <name>_embedded when that twin is built
#   (embedded-only expectations are guarded by SONDE_EMBEDDED in the tests).
#   STRICT_FP: the test regenerates a signal another implementation produced
#   sample for sample, so it must not fuse multiply-adds.
#   TIMEOUT: CTest stops the test after that many seconds. A test without
#   one has no limit here: the tree calls enable_testing() and does not
#   include the CTest module, whose default of 1500 s therefore does not
#   apply.
function(sonde_test name)
    cmake_parse_arguments(T "TWIN;STRICT_FP" "TIMEOUT" "" ${ARGN})
    set(_targets test_${name})
    set(_tests ${name})
    add_executable(test_${name} test_${name}.cpp)
    target_link_libraries(test_${name} PRIVATE sonde::sonde)
    add_test(NAME ${name} COMMAND test_${name})
    if(T_TWIN AND TARGET sonde_embedded)
        add_executable(test_${name}_embedded test_${name}.cpp)
        target_link_libraries(test_${name}_embedded PRIVATE sonde_embedded)
        add_test(NAME ${name}_embedded COMMAND test_${name}_embedded)
        list(APPEND _targets test_${name}_embedded)
        list(APPEND _tests ${name}_embedded)
    endif()
    if(T_TIMEOUT)
        set_tests_properties(${_tests} PROPERTIES TIMEOUT ${T_TIMEOUT})
    endif()
    foreach(_t ${_targets})
        # The tests reach into the library's internals (src/) on purpose.
        target_include_directories(${_t} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../src")
        target_compile_definitions(${_t} PRIVATE
            SONDE_TESTDATA_DIR="${SONDE_TESTDATA_DIR}"
            SONDE_GOLDEN_DIR="${SONDE_GOLDEN_DIR}")
        if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
            target_compile_options(${_t} PRIVATE -Wall -Wextra -Wpedantic)
            if(T_STRICT_FP)
                target_compile_options(${_t} PRIVATE -fno-fast-math -ffp-contract=off)
            endif()
        endif()
    endforeach()
endfunction()

# C ABI, queueing and input ownership.
sonde_test(api)
sonde_test(queue_policy)
# Input lifetimes, the worker queue, and what a call does when memory runs
# out (every allocation of a push, of a create and of the allocating setters
# failed in turn). On the embedded twin too: the lanes that set themselves up
# inside a push differ between the two profiles. The time limit is there
# because two of its tests look for a hang.
sonde_test(retained_input TWIN TIMEOUT 600)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # The test replaces the global operator new and delete with malloc and
    # free. At -O1, -O2 and -Os GCC inlines its own replacement delete and
    # then warns that free() is called on a pointer from operator new, which
    # is the pair the file defines on purpose.
    target_compile_options(test_retained_input PRIVATE -Wno-mismatched-new-delete)
    if(TARGET test_retained_input_embedded)
        target_compile_options(test_retained_input_embedded PRIVATE -Wno-mismatched-new-delete)
    endif()
endif()
sonde_test(tab5_api TWIN)
sonde_test(radio_symbols TWIN)
# Hostile samples, rates, frequencies and enum fields at every C API entry
# point that takes them, in the tree's profile and on the embedded twin. The
# return values and the decodes after hostile samples are checked in any
# build; that no number is converted to an integer it does not fit is what the
# sanitizer build (SONDE_SANITIZE) adds. The time limit is there because what
# this test looks for can also be a hang.
#
# The tree's own profile runs as two entries, each half of the tests
# ("--part K/N" in the test's main), so that they run side by side. With every
# lane on, under GCC's address and undefined-behaviour sanitizers, the two
# parts of the reference profile need about 6 s and 7 s on an Apple M-series
# machine (GCC 16.2, in a run of the whole suite with ctest -j4) and 13 s
# and 16 s on an x86-64 Linux CI runner (GCC 13); in an arm64 Linux
# container given four cores the two together needed 438 s (GCC 13, run
# outside CTest). The embedded twin needs about 8 s on the first of these
# machines and 16 s on the second, and stays one entry.
add_executable(test_hostile_input test_hostile_input.cpp)
target_link_libraries(test_hostile_input PRIVATE sonde::sonde)
add_test(NAME hostile_input_1of2 COMMAND test_hostile_input --part 1/2)
add_test(NAME hostile_input_2of2 COMMAND test_hostile_input --part 2/2)
set_tests_properties(hostile_input_1of2 hostile_input_2of2 PROPERTIES TIMEOUT 600)
set(_hostile_targets test_hostile_input)
if(TARGET sonde_embedded)
    add_executable(test_hostile_input_embedded test_hostile_input.cpp)
    target_link_libraries(test_hostile_input_embedded PRIVATE sonde_embedded)
    add_test(NAME hostile_input_embedded COMMAND test_hostile_input_embedded)
    set_tests_properties(hostile_input_embedded PROPERTIES TIMEOUT 600)
    list(APPEND _hostile_targets test_hostile_input_embedded)
endif()
foreach(_t ${_hostile_targets})
    target_include_directories(${_t} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../src")
    target_compile_definitions(${_t} PRIVATE
        SONDE_TESTDATA_DIR="${SONDE_TESTDATA_DIR}"
        SONDE_GOLDEN_DIR="${SONDE_GOLDEN_DIR}")
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(${_t} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endforeach()

# Front end.
sonde_test(channelizer)
sonde_test(centered_afsk)
sonde_test(scan_chains)

# RS41.
sonde_test(reed_solomon)
sonde_test(rs41 TWIN)
sonde_test(rs41_calibration)
sonde_test(rs41_retry TWIN)
sonde_test(pipeline_e2e)
sonde_test(iq_path TWIN)
sonde_test(raw_channels)

# DFM, M10/M20 and the decoder trust gates.
sonde_test(other_sondes TWIN)
sonde_test(m10_checksum)
sonde_test(dfm_config TWIN)
sonde_test(dfm_embedded_lane)
sonde_test(decoder_trust TWIN)

# Embedded numeric profile DSP: against the twin on reference builds, against
# sonde itself on SONDE_NUMERIC_PROFILE=embedded builds.
add_executable(test_embedded_dsp test_embedded_dsp.cpp)
if(TARGET sonde_embedded)
    target_link_libraries(test_embedded_dsp PRIVATE sonde_embedded)
else()
    target_link_libraries(test_embedded_dsp PRIVATE sonde::sonde)
endif()
target_include_directories(test_embedded_dsp PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../src")
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(test_embedded_dsp PRIVATE -Wall -Wextra -Wpedantic)
endif()
add_test(NAME embedded_dsp COMMAND test_embedded_dsp)

# AFSK lanes (iMet-1/iMet-4, SRS-C50): unit vectors, and frame equivalence
# with the Kotlin decoders these lanes were ported from
# (testdata/golden/afsk).
sonde_test(afsk_lanes TWIN STRICT_FP)
sonde_test(afsk_equivalence TWIN STRICT_FP)

# Amateur lanes (Horus Binary 4FSK, openSTRATOkit RTTY): unit vectors, frame
# equivalence with the Kotlin decoders (testdata/golden/amateur), and the
# tone-lock regression (a signal decodes whatever precedes it).
sonde_test(amateur_lanes TWIN STRICT_FP)
sonde_test(amateur_equivalence TWIN STRICT_FP)
sonde_test(amateur_leadin TWIN STRICT_FP)

# Longer time limits in a GCC sanitizer build.
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/sanitizer_limits.cmake")
