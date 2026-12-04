# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# sonde_replay: feeds a recorded IQ or FM-audio file through libsonde.

add_executable(sonde_replay main.cpp)
target_link_libraries(sonde_replay PRIVATE sonde::sonde)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    target_compile_options(sonde_replay PRIVATE -Wall -Wextra -Wpedantic)
endif()

# The same tool on the embedded-profile twin, so the two profiles can be
# compared on one input (--dump-frames).
if(TARGET sonde_embedded)
    add_executable(sonde_replay_embedded main.cpp)
    target_link_libraries(sonde_replay_embedded PRIVATE sonde_embedded)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(sonde_replay_embedded PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()

# What the tool makes of its input (tests/test_replay_inputs.py): raw samples
# and a WAV give the same records from a file, a pipe, a redirect and a FIFO;
# an option value it cannot use, and a WAV without --fm-audio, are refused.
# POSIX only (FIFOs, /dev/stdin), standard-library Python. Without a Python 3
# interpreter the test is left out, and the configure output says so.
if(SONDE_BUILD_TESTS AND UNIX)
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        set(_replay_tools sonde_replay)
        if(TARGET sonde_replay_embedded)
            list(APPEND _replay_tools sonde_replay_embedded)
        endif()
        foreach(_tool ${_replay_tools})
            string(REPLACE "sonde_replay" "cli_replay_inputs" _name ${_tool})
            add_test(NAME ${_name}
                     COMMAND ${Python3_EXECUTABLE}
                             ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_replay_inputs.py
                             $<TARGET_FILE:${_tool}>
                             ${CMAKE_CURRENT_SOURCE_DIR}/../testdata)
            # About 2 s with an optimised tool and 15 s with a sanitized one
            # on a desktop. The script kills a run of the tool that takes
            # more than 60 s and counts it as a failure, so one hanging case
            # is reported by the script; this limit ends a run in which
            # several hang, or a runner that is many times slower.
            set_tests_properties(${_name} PROPERTIES TIMEOUT 300)
        endforeach()
    else()
        message(STATUS "sonde_replay: no Python 3 interpreter found: cli_replay_inputs "
                       "(and cli_replay_inputs_embedded, where the embedded tool is built) is not registered")
    endif()
endif()

# Longer time limits in a GCC sanitizer build.
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/sanitizer_limits.cmake")
