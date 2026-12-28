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
 * A Pico SDK library which communicates with u-blox GNSS modules over a hardware UART.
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
 * @file sfe_bus.h
 */

#pragma once

#include "sfe_platform.h"

#if defined(SFE_UBLOX_GNSS_PICO)

#include <hardware/uart.h>
#include <stddef.h>
#include <stdint.h>

namespace SparkFun_UBLOX_GNSS
{
    class GNSSDeviceBus
    {
    public:
        virtual ~GNSSDeviceBus() = default;
        virtual uint16_t available() = 0;
        virtual uint8_t writeBytes(uint8_t* data, uint8_t length) = 0;
        virtual uint8_t readBytes(uint8_t* data, uint8_t length) = 0;
    };

    class SfeSerial : public GNSSDeviceBus
    {
    public:
        bool init(uart_inst_t* uart, uint32_t baudRate, uint8_t txPin, uint8_t rxPin);
        uint16_t available() override;
        uint8_t writeBytes(uint8_t* data, uint8_t length) override;
        uint8_t readBytes(uint8_t* data, uint8_t length) override;

    private:
        uart_inst_t* serialPort_ = nullptr;
    };

    class SfeOutput
    {
    public:
        void init(uart_inst_t* outputPort) { outputPort_ = outputPort; }
        bool operator==(const SfeOutput& other) const { return outputPort_ == other.outputPort_; }
        bool operator!=(const SfeOutput& other) const { return !(*this == other); }
        void write(uint8_t c) const;
        void print(const char* text) const { print_str(text); }
        void print(const std::string& text) const { print_str(text.c_str()); }
        void print(const uint32_t value) const { print(value, DEC); }
        void print(uint32_t value, int base) const;
        void println() const { print("\r\n"); };

        void println(const char* text) const
        {
            print_str(text);
            print_str("\r\n");
        };

        void println(const std::string& text) const
        {
            print_str(text.c_str());
            print_str("\r\n");
        }

        void println(uint32_t value) const;
        void println(uint32_t value, int base) const;

    private:
        uart_inst_t* outputPort_ = nullptr;
        void print_str(const char* text) const;
    };

    typedef SfeOutput sfe_print_t;

    class SfePrint
    {
    public:
        void init(sfe_print_t& outputPort) { outputPort_ = &outputPort; }
        bool operator==(const SfePrint& other) const { return outputPort_ == other.outputPort_; }
        bool operator!=(const SfePrint& other) const { return !(*this == other); }
        void write(const uint8_t c) const { if (outputPort_ != nullptr) outputPort_->write(c); }
        void print(const char* text) const { if (outputPort_ != nullptr) outputPort_->print(text); }
        void print(const uint32_t value) const { if (outputPort_ != nullptr) outputPort_->print(value); }

        void print(const uint32_t value, const int base) const
        {
            if (outputPort_ != nullptr) outputPort_->print(value, base);
        }

        void print(const uint16_t value) const { if (outputPort_ != nullptr) outputPort_->print(value); }
        void println() const { if (outputPort_ != nullptr) outputPort_->println(); }
        void println(const char* text) const { if (outputPort_ != nullptr) outputPort_->println(text); }
        void println(const size_t value) const { if (outputPort_ != nullptr) outputPort_->println(value); }

        void println(const uint8_t value, const int base) const
        {
            if (outputPort_ != nullptr) outputPort_->println(value, base);
        }

    private:
        sfe_print_t* outputPort_ = nullptr;
    };
} // namespace SparkFun_UBLOX_GNSS

#endif // SFE_UBLOX_GNSS_PICO
