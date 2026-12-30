/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "pimoroni_bus.hpp"

namespace waveshare
{
    class PicoLcd2
    {
    public:
        static constexpr int WIDTH = 320;
        static constexpr int HEIGHT = 240;
        static constexpr uint8_t Key0 = 15;
        static constexpr uint8_t Key1 = 17;
        static constexpr uint8_t Key2 = 2;
        static constexpr uint8_t Key3 = 3;
    };
    static const pimoroni::SPIPins LCD2_SPI_PINS = { spi1, 9, 10, 11, pimoroni::PIN_UNUSED, 8, 13, 12 };
}
