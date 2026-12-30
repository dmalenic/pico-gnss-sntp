# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
set(OUTPUT_NAME pico_lcd_2_demo)

add_executable(
        ${OUTPUT_NAME}
        ${OUTPUT_NAME}.cpp
)

# Pull in pico libraries that we need
target_link_libraries(${OUTPUT_NAME} pico_stdlib hardware_spi hardware_pwm hardware_dma button pico_lcd_2 st7789 pico_graphics)

# create map/bin/hex file etc.
pico_add_extra_outputs(${OUTPUT_NAME})