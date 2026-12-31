/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace pimoroni
{
    struct Point
    {
        Point(const int xValue, const int yValue) : x(xValue), y(yValue) {}
        int x;
        int y;
    };

    struct Rect
    {
        Rect(const int xValue, const int yValue, const int widthValue, const int heightValue)
            : x(xValue), y(yValue), width(widthValue), height(heightValue) {}
        int x;
        int y;
        int width;
        int height;
    };

    struct TextCall
    {
        std::string text;
        Point point;
        int maxWidth;
        float scale;
    };

    inline std::vector<TextCall> fake_text_calls;

    class PicoGraphics_PenRGB332
    {
    public:
        PicoGraphics_PenRGB332(const int width, const int height, void*) : width(width), height(height) {}

        int create_pen(const uint8_t, const uint8_t, const uint8_t)
        {
            return nextPen++;
        }

        void set_pen(const int) {}
        void clear() {}
        void set_font(const int*) {}
        void circle(Point, int) {}
        void rectangle(Rect) {}

        void text(const std::string& value, const Point point, const int maxWidth, const float scale)
        {
            fake_text_calls.push_back({value, point, maxWidth, scale});
        }

        int measure_text(const std::string& value, const float scale) const
        {
            return static_cast<int>(value.size() * 8 * scale);
        }

        int width;
        int height;

    private:
        int nextPen = 0;
    };
}