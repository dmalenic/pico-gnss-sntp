/**
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified form of SparkFun Electronics code.
 * Original copyright holder: SparkFun Electronics.
 *
 * Please see LICENSE.md for more details
 *
 * https://github.com/sparkfun/SparkFun_u-blox_GNSS_v4
 *
 * @file sfe_platform.h
 *
 * Raspberry Pi Pico SDK helpers and standard C++ types for the serial-only port.
 */

#pragma once

#if !defined(SFE_UBLOX_GNSS_HOST_TEST)
#define SFE_UBLOX_GNSS_PICO 1
#endif

#if defined(SFE_UBLOX_GNSS_PICO) || defined(SFE_UBLOX_GNSS_HOST_TEST)

#define SFE_UBLOX_GNSS_PICO 1

#include <stdio.h>
#include <string>
#include <pico/stdlib.h>
#include <pico/time.h>
#include <hardware/gpio.h>

#ifndef DEC
#define DEC 10
#endif
#ifndef HEX
#define HEX 16
#endif

namespace SparkFun_UBLOX_GNSS
{
    typedef std::string sfe_string_t;

    static unsigned long sfe_millis() { return static_cast<unsigned long>(time_us_64() / 1000ULL); }
    static unsigned long sfe_micros() { return static_cast<unsigned long>(time_us_64()); }
    static void sfe_delay(const unsigned long ms) { sleep_ms(ms); }

    static void sfe_pin_output(const int pin)
    {
        gpio_init(static_cast<uint>(pin));
        gpio_set_dir(static_cast<uint>(pin), GPIO_OUT);
    }

    static void sfe_pin_write(const int pin, const bool high) { gpio_put(static_cast<uint>(pin), high); }

    static void sfe_string_from_double(sfe_string_t& str, const double value, const int decimalPlaces)
    {
        char buf[40];
        snprintf(buf, sizeof(buf), "%.*f", decimalPlaces, value);
        str = buf;
    }
} // namespace SparkFun_UBLOX_GNSS

#else

#error "SparkFun u-blox GNSS v4 Pico port requires the Raspberry Pi Pico SDK."

#endif
