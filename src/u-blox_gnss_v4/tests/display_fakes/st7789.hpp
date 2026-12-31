/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "pico_graphics.hpp"

namespace pimoroni
{
    constexpr int ROTATE_0 = 0;

    class ST7789
    {
    public:
        ST7789(const int width, const int height, const int, const bool, const int)
            : width(width), height(height) {}

        void set_backlight(const int) {}
        void update(PicoGraphics_PenRGB332*) {}

        int width;
        int height;
    };
}