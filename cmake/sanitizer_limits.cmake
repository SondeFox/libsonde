# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
#
# Included at the end of tests/CMakeLists.txt and cli/CMakeLists.txt.
#
# The time limits those files give a test are sized for an optimised build
# and for Clang's sanitizers. Under GCC's address and undefined-behaviour
# sanitizers the signal-heavy tests run many times slower (GCC 13 on a
# four-core arm64 Linux machine: 123 s for cli_replay_inputs against 4 s
# under Clang's), and a slow machine would then report a slow test as a
# hang. So in a GCC sanitizer build every limit set in the including
# directory is six times as long. A real hang is still ended, later.
if(SONDE_SANITIZE AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    get_property(_sonde_limited DIRECTORY PROPERTY TESTS)
    foreach(_sonde_test IN LISTS _sonde_limited)
        get_test_property(${_sonde_test} TIMEOUT _sonde_limit)
        if(_sonde_limit)
            math(EXPR _sonde_limit "${_sonde_limit} * 6")
            set_tests_properties(${_sonde_test} PROPERTIES TIMEOUT ${_sonde_limit})
        endif()
    endforeach()
endif()
