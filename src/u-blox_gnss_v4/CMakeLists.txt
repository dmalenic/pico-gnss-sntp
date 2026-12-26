set(OUTPUT_NAME u-blox_gnss_demo)

if (PICO_BOARD STREQUAL "pico2_w")

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_pps.pio
            gnss_navpvt.cpp
    )

    pico_generate_pio_header(${OUTPUT_NAME} ${CMAKE_CURRENT_LIST_DIR}/gnss_pps.pio)

else ()

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_navpvt.cpp
    )

endif ()

target_pico_board(${OUTPUT_NAME} PRIVATE)

# Pull in pico libraries that we need
target_link_libraries(${OUTPUT_NAME}
        pico_stdlib
        SparkFun_u-blox_GNSS_v4-port
        hardware_spi
        hardware_gpio
        hardware_pwm
        hardware_dma
        hardware_pio
        button
        rgbled
        pico_display_28
        st7789
        pico_graphics
        pico_multicore
)

target_include_directories(${OUTPUT_NAME} INTERFACE
        ${DRIVER_NAME} INTERFACE ${CMAKE_CURRENT_LIST_DIR}
)

# create map/bin/hex file etc.
pico_add_extra_outputs(${OUTPUT_NAME})

pico_set_math_option(${OUTPUT_NAME})
pico_enable_stdio_usb(${OUTPUT_NAME} 1)
pico_enable_stdio_uart(${OUTPUT_NAME} 0)

# make sure application runs from RAM i.e. no warm-up needed, application runs as fast as possible
pico_set_binary_type(${OUTPUT_NAME} copy_to_ram)
