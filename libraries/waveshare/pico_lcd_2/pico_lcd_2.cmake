# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
add_library(pico_lcd_2 INTERFACE)

target_sources(pico_lcd_2 INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/pico_lcd_2.cpp
)

target_include_directories(pico_lcd_2 INTERFACE ${CMAKE_CURRENT_LIST_DIR})

# Pull in pico libraries that we need
target_link_libraries(pico_lcd_2 INTERFACE pico_stdlib)