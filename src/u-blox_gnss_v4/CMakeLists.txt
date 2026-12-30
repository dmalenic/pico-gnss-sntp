# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#
set(OUTPUT_NAME u-blox_gnss_demo)

if (PICO_BOARD STREQUAL "pico2_w")

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_pps.pio
            gnss_navpvt.cpp
            callendar.cpp
            lwip_dhcp_timezone.cpp
            lwip_sntp_client_conn.cpp
            lwip_sntp_client_observer.cpp
            lwip_sntp_server_conn.cpp
            sntp_server_protocol.cpp
            sntp_event_log.cpp
            wifi_conn.cpp
            lwip_sntp_server_conn.hpp
    )

    pico_generate_pio_header(${OUTPUT_NAME} ${CMAKE_CURRENT_LIST_DIR}/gnss_pps.pio)

elseif (PICO_BOARD STREQUAL "pico2")

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_pps.pio
            gnss_navpvt.cpp
            callendar.cpp
    )

    pico_generate_pio_header(${OUTPUT_NAME} ${CMAKE_CURRENT_LIST_DIR}/gnss_pps.pio)

elseif (PICO_BOARD STREQUAL "pico_w")

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_pps.pio
            gnss_navpvt.cpp
            callendar.cpp
            lwip_dhcp_timezone.cpp
            lwip_sntp_client_conn.cpp
            lwip_sntp_client_observer.cpp
            lwip_sntp_server_conn.cpp
            sntp_server_protocol.cpp
            sntp_event_log.cpp
            wifi_conn.cpp
            lwip_sntp_server_conn.hpp
    )

    pico_generate_pio_header(${OUTPUT_NAME} ${CMAKE_CURRENT_LIST_DIR}/gnss_pps.pio)

else ()

    add_executable(${OUTPUT_NAME}
            gnss_demo_pvt.cpp
            gnss_display.cpp
            gnss_display_format.cpp
            gnss_pps.cpp
            gnss_pps.pio
            gnss_navpvt.cpp
            callendar.cpp
    )

    pico_generate_pio_header(${OUTPUT_NAME} ${CMAKE_CURRENT_LIST_DIR}/gnss_pps.pio)

endif ()

if (PICO_BOARD STREQUAL "pico2_w" OR PICO_BOARD STREQUAL "pico_w")
    target_link_options(${OUTPUT_NAME} PRIVATE
            "-Wl,--wrap=udp_sendto"
            "-Wl,--wrap=udp_recv"
    )
endif ()


target_pico_board(${OUTPUT_NAME} PRIVATE)

pico_add_linker_script_override_path(${OUTPUT_NAME}
        ${CMAKE_CURRENT_LIST_DIR}/linker
        FILES default_text_excludes.incl
)


# Pull in pico libraries that we need
if (PICO_BOARD STREQUAL "pico2_w")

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
            pico_cyw43_arch_lwip_threadsafe_background
            pico_lwip_sntp  # LWIP sntp application
            pico_sync       # thread synchronisation (critical section)
    )

elseif (PICO_BOARD STREQUAL "pico2")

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
            pico_sync       # thread synchronisation (critical section)
    )

elseif (PICO_BOARD STREQUAL "pico_w")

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
            pico_cyw43_arch_lwip_threadsafe_background
            pico_lwip_sntp  # LWIP sntp application
            pico_sync       # thread synchronisation (critical section)
    )

else ()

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
endif ()

if (${PICO_PLATFORM} MATCHES "rp2040")
    # disable SNTP round-trip compensation on RP2040 because
    # its aon_timer hardware only has a resolution of 1 second
    add_compile_definitions(DISABLE_SNTP_COMP_ROUNDTRIP)
endif ()

target_compile_definitions(${OUTPUT_NAME} PRIVATE
        WIFI_SSID=\"${WIFI_SSID}\"
        WIFI_PASSWORD=\"${WIFI_PASSWORD}\"
        TZ=\"${TZ}\"
)

target_include_directories(${OUTPUT_NAME} INTERFACE
        ${DRIVER_NAME} INTERFACE ${CMAKE_CURRENT_LIST_DIR}
)

# required to enable access to lwipopts.h that contains project specific LWIP configuration overrides. It is located
# in the same directory as other project sources but it is included from SDK file
# `pico-sdk/lib/lwip/src/include/lwip/opt.h`
target_include_directories(${OUTPUT_NAME} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# create map/bin/hex file etc.
pico_add_extra_outputs(${OUTPUT_NAME})

pico_set_math_option(${OUTPUT_NAME})
pico_enable_stdio_usb(${OUTPUT_NAME} 1)
pico_enable_stdio_uart(${OUTPUT_NAME} 0)