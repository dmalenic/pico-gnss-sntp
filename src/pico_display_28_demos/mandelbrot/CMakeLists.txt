# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
# Modified fork of code originally by Pimoroni Ltd.
# Original copyright holder: Pimoroni Ltd.
#
set(OUTPUT_NAME display_28_mandelbrot)

add_executable(${OUTPUT_NAME} demo.cpp)

# Pull in pico libraries that we need
target_link_libraries(${OUTPUT_NAME} pico_stdlib pico_multicore hardware_spi hardware_pwm hardware_dma rgbled button pico_display_28 st7789 pico_graphics)

# set the fastest possible float/double option depending on the board
pico_set_math_option(${OUTPUT_NAME})

# create map/bin/hex file etc.
pico_add_extra_outputs(${OUTPUT_NAME})
