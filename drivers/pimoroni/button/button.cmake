# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
# Modified fork of code originally by Pimoroni Ltd.
# Original copyright holder: Pimoroni Ltd.
#
set(DRIVER_NAME button)
add_library(${DRIVER_NAME} INTERFACE)

target_sources(${DRIVER_NAME} INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/button.cpp
    ${CMAKE_CURRENT_LIST_DIR}/debouncer.cpp
    ${CMAKE_CURRENT_LIST_DIR}/debouncer.pio
)

pico_generate_pio_header(${DRIVER_NAME} ${CMAKE_CURRENT_LIST_DIR}/debouncer.pio)

target_include_directories(${DRIVER_NAME} INTERFACE
    ${PROJECT_BINARY_DIR}
    ${CMAKE_CURRENT_LIST_DIR}
)

target_include_directories(button INTERFACE
    ${PROJECT_BINARY_DIR}
    ${CMAKE_CURRENT_LIST_DIR}
)

# Pull in pico libraries that we need
target_link_libraries(${DRIVER_NAME} INTERFACE pico_stdlib hardware_pio)