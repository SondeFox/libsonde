# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# Example programs: each is one file that uses only include/sonde.h. They are
# built with SONDE_BUILD_EXAMPLES and, with the tests on, run as CTest entries
# against the recordings in testdata/, so the code the documents show is code
# that compiles and decodes.

# sonde_example(<name> <source>)
function(sonde_example name source)
    add_executable(example_${name} ${source})
    target_link_libraries(example_${name} PRIVATE sonde::sonde)
    set_target_properties(example_${name} PROPERTIES
        C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
    if(CMAKE_C_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(example_${name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

sonde_example(decode_iq decode_iq.c)
sonde_example(decode_fm_audio decode_fm_audio.c)
sonde_example(scan_targets scan_targets.c)
sonde_example(decode_cpp decode.cpp)
find_library(SONDE_LIBM m)
if(SONDE_LIBM)
    target_link_libraries(example_decode_fm_audio PRIVATE ${SONDE_LIBM})
endif()

if(SONDE_BUILD_TESTS)
    set(_rec "${SONDE_TESTDATA_DIR}")
    add_test(NAME example_decode_iq
             COMMAND example_decode_iq "${_rec}/dfm_real_iq250k_i16.bin" 250000)
    add_test(NAME example_decode_fm_audio
             COMMAND example_decode_fm_audio "${_rec}/rs41_real_fm96k_i16.bin" 96000 10000)
    # The sonde of this recording is 1190 Hz above the centre the receiver
    # was tuned to; the other two frequencies are empty.
    add_test(NAME example_scan_targets
             COMMAND example_scan_targets "${_rec}/dfm_real_iq250k_i16.bin" 250000 405800000
                     405750000 405801190 405860000)
    set_tests_properties(example_scan_targets PROPERTIES
        PASS_REGULAR_EXPRESSION "405801190 Hz: sonde")
    add_test(NAME example_decode_cpp
             COMMAND example_decode_cpp "${_rec}/dfm_real_iq250k_i16.bin" 250000)
endif()
