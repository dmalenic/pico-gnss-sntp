/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

namespace pimoroni
{
    struct PicoDisplay28
    {
        static constexpr int WIDTH = 320;
        static constexpr int HEIGHT = 240;
        static constexpr int LED_R = 0;
        static constexpr int LED_G = 1;
        static constexpr int LED_B = 2;
        static constexpr int A = 3;
        static constexpr int B = 4;
    };

    constexpr int BG_SPI_FRONT = 0;

    inline int get_spi_pins(const int)
    {
        return 0;
    }
}