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
 * An Arduino Library which allows you to communicate seamlessly with u-blox GNSS modules using the Configuration Interface
 * 
 * SparkFun sells these at its website: www.sparkfun.com
 * Do you like this library? Help support SparkFun. Buy a board!
 * https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-zed-x20p-qwiic.html
 * https://www.sparkfun.com/sparkfun-gps-rtk2-board-zed-f9p-qwiic-gps-15136.html
 * https://www.sparkfun.com/sparkfun-gps-rtk-sma-breakout-zed-f9p-qwiic.html
 * https://www.sparkfun.com/sparkfun-gnss-receiver-breakout-max-m10s-qwiic.html
 * https://www.sparkfun.com/sparkfun-gps-rtk-dead-reckoning-breakout-zed-f9r-qwiic-gps-22693.html
 *
 * Original version by Nathan Seidle @ SparkFun Electronics, September 6th, 2018
 * v2.0 rework by Paul Clark @ SparkFun Electronics, December 31st, 2020
 * v3.0 rework by Paul Clark @ SparkFun Electronics, December 8th, 2022
 * v4.0 rework by Claude, directed by Paul Clark @ SparkFun Electronics, September 2026
 *
 * https://github.com/sparkfun/SparkFun_u-blox_GNSS_v4
 *
 * 
 * @file sfe_bus.cpp
 */

#include "sfe_platform.h"

#if defined(SFE_UBLOX_GNSS_PICO)

#include "sfe_bus.h"
#include <cinttypes>

namespace SparkFun_UBLOX_GNSS
{
    bool SfeSerial::init(uart_inst_t* uart, const uint32_t baudRate, const uint8_t txPin, const uint8_t rxPin)
    {
        if ((uart == nullptr) || (baudRate == 0) || (txPin == rxPin))
            return false;

        serialPort_ = nullptr;
        if (uart_init(uart, baudRate) == 0)
            return false;

        uart_set_format(uart, 8, 1, UART_PARITY_NONE);
        uart_set_fifo_enabled(uart, true);
        gpio_set_function(txPin, GPIO_FUNC_UART);
        gpio_set_function(rxPin, GPIO_FUNC_UART);

        while (uart_is_readable(uart))
            (void)uart_getc(uart);

        serialPort_ = uart;
        return true;
    }

    uint16_t SfeSerial::available()
    {
        return (serialPort_ != nullptr) && uart_is_readable(serialPort_) ? 1 : 0;
    }

    uint8_t SfeSerial::writeBytes(uint8_t* data, const uint8_t length)
    {
        if ((serialPort_ == nullptr) || (data == nullptr) || (length == 0))
            return 0;

        uart_write_blocking(serialPort_, data, length);
        return length;
    }

    uint8_t SfeSerial::readBytes(uint8_t* data, const uint8_t length)
    {
        if ((serialPort_ == nullptr) || (data == nullptr))
            return 0;

        uint8_t count = 0;
        while ((count < length) && uart_is_readable(serialPort_))
            data[count++] = static_cast<uint8_t>(uart_getc(serialPort_));
        return count;
    }

    void SfeOutput::write(const uint8_t c) const
    {
        if (outputPort_ != nullptr)
            uart_putc_raw(outputPort_, static_cast<char>(c));
    }

    void SfeOutput::print_str(const char* text) const
    {
        if ((outputPort_ == nullptr) || (text == nullptr))
            return;
        uart_puts(outputPort_, text);
    }

    void SfeOutput::print(uint32_t value, int base) const
    {
        if (outputPort_ == nullptr)
            return;
        if ((base < 2) || (base > 36))
            base = DEC;

        char digits[33];
        size_t count = 0;
        do
        {
            const uint32_t digit = value % static_cast<uint32_t>(base);
            digits[count++] = static_cast<char>(digit < 10 ? ('0' + digit) : ('A' + digit - 10));
            value /= static_cast<uint32_t>(base);
        }
        while (value != 0);

        while (count > 0)
            uart_putc_raw(outputPort_, digits[--count]);
    }

    void SfeOutput::println(const uint32_t value) const
    {
        print(value);
        println();
    }

    void SfeOutput::println(const uint32_t value, const int base) const
    {
        print(value, base);
        println();
    }
} // namespace SparkFun_UBLOX_GNSS

#endif // SFE_UBLOX_GNSS_ARDUINO
