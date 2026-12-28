# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#

cmake_minimum_required(VERSION 3.15)
project(SparkFunUBloxGNSSHostTest LANGUAGES CXX)

set(GNSS_PORT_DIR ${CMAKE_CURRENT_LIST_DIR}/../..)

add_executable(gnss_uart_host_test
    ${CMAKE_CURRENT_LIST_DIR}/test_uart.cpp
    ${GNSS_PORT_DIR}/sfe_bus.cpp
    ${GNSS_PORT_DIR}/sfe_debug.cpp
    ${GNSS_PORT_DIR}/u-blox_GNSS.cpp
)

target_compile_features(gnss_uart_host_test PRIVATE cxx_std_17)
target_compile_definitions(gnss_uart_host_test PRIVATE SFE_UBLOX_GNSS_HOST_TEST)
target_include_directories(gnss_uart_host_test PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/pico_mock
    ${GNSS_PORT_DIR}
)