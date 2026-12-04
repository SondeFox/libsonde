# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# A minimal ESP-IDF project that uses libsonde as a component:
#
#   idf.py -C examples/esp-idf set-target esp32c3 build
#
# The component is the repository itself, two directories up. ESP-IDF names a
# component after its directory; main/CMakeLists.txt asks for it by that name.
cmake_minimum_required(VERSION 3.16)

get_filename_component(LIBSONDE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${LIBSONDE_ROOT}")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(libsonde_example)
