# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Clive Blackledge
# The name of the libsonde component is the name of its directory.
get_filename_component(libsonde_root "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
get_filename_component(libsonde_component "${libsonde_root}" NAME)

idf_component_register(SRCS "main.c"
                       REQUIRES ${libsonde_component})
