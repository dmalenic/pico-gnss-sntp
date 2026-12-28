# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
# Modified form of SparkFun Electronics code.
# Original copyright holder: SparkFun Electronics.
#

add_library(SparkFun_u-blox_GNSS_v4-port INTERFACE)

target_sources(SparkFun_u-blox_GNSS_v4-port INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/sfe_bus.cpp
    ${CMAKE_CURRENT_LIST_DIR}/sfe_debug.cpp
    ${CMAKE_CURRENT_LIST_DIR}/u-blox_GNSS.cpp
)

target_include_directories(SparkFun_u-blox_GNSS_v4-port INTERFACE ${CMAKE_CURRENT_LIST_DIR})

target_link_libraries(SparkFun_u-blox_GNSS_v4-port INTERFACE pico_stdlib hardware_uart hardware_gpio)

set_source_files_properties(
    ${CMAKE_CURRENT_LIST_DIR}/sfe_bus.cpp
    ${CMAKE_CURRENT_LIST_DIR}/sfe_debug.cpp
    ${CMAKE_CURRENT_LIST_DIR}/u-blox_GNSS.cpp
    PROPERTIES COMPILE_FLAGS
    "-Wno-narrowing"
)