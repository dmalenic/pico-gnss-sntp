# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#

cmake_minimum_required(VERSION 3.15)

if(NOT DEFINED ENV{PICO_SDK_PATH})
  message(FATAL_ERROR "Set PICO_SDK_PATH to the Raspberry Pi Pico SDK directory")
endif()

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(SparkFunUBloxGNSSPicoConsumer LANGUAGES C CXX ASM)

pico_sdk_init()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(GNSS_PORT_DIR ${CMAKE_CURRENT_LIST_DIR}/../..)
add_subdirectory(${GNSS_PORT_DIR} gnss_port)

add_executable(gnss_pico_consumer consumer.cpp)
target_link_libraries(gnss_pico_consumer PRIVATE pico_stdlib SparkFun_u-blox_GNSS_v4-port)
pico_add_extra_outputs(gnss_pico_consumer)