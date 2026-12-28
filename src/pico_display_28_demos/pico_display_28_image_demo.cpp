/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include <string.h>
#include <math.h>
#include <vector>
#include <cstdlib>
#include <random>

#include "pico_display_28.hpp"
#include "st7789.hpp"
#include "pico_graphics.hpp"
#include "rgbled.hpp"

using namespace pimoroni;

static ST7789 st7789(PicoDisplay28::WIDTH, PicoDisplay28::HEIGHT, ROTATE_0, false, get_spi_pins(BG_SPI_FRONT));
static PicoGraphics_PenRGB332 graphics(st7789.width, st7789.height, nullptr);

static RGBLED led(PicoDisplay28::LED_R, PicoDisplay28::LED_G, PicoDisplay28::LED_B);


__attribute__((noreturn))
int main(__attribute__((unused)) int argc, __attribute__((unused)) char* argv[])
{
    st7789.set_backlight(100);

    struct pt
    {
        float x;
        float y;
        uint8_t r;
        float dx;
        float dy;
        uint16_t pen;
    };

    std::vector<pt> shapes;
    std::default_random_engine generator;
    std::uniform_int_distribution<int> distribution(0,RAND_MAX);
    for (int i = 0; i < 100; i++)
    {
        pt shape{};
        shape.x = static_cast<float>(distribution(generator) % graphics.bounds.w);
        shape.y = static_cast<float>(distribution(generator) % graphics.bounds.h);
        shape.r = static_cast<uint8_t>(distribution(generator) % 10 + 3);
        shape.dx = static_cast<float>(distribution(generator) % 255) / 128.0f;
        shape.dy = static_cast<float>(distribution(generator) % 255) / 128.0f;
        shape.pen = graphics.create_pen(distribution(generator) % 255, distribution(generator) % 255,
                                        distribution(generator) % 255);
        shapes.push_back(shape);
    }

    const Pen BG = graphics.create_pen(120, 40, 60);
    const Pen YELLOW = graphics.create_pen(255, 255, 0);
    const Pen TEAL = graphics.create_pen(0, 255, 255);
    const Pen WHITE = graphics.create_pen(255, 255, 255);

    for (uint32_t i = 0; true; ++i)
    {
        graphics.set_pen(BG);
        graphics.clear();

        for (auto& [x, y, r, dx, dy, pen] : shapes)
        {
            x += dx;
            y += dy;
            if (x < 0) dx *= -1;
            if (x >= static_cast<float>(graphics.bounds.w)) dx *= -1;
            if (y < 0) dy *= -1;
            if (y >= static_cast<float>(graphics.bounds.h)) dy *= -1;

            graphics.set_pen(pen);
            graphics.circle(Point(static_cast<int32_t>(x), static_cast<int32_t>(y)), r);
        }

        const float led_step = fmod(static_cast<float>(i) / 20.0f, static_cast<float>(M_PI) * 2.0f);
        const int r = static_cast<int>((sin(led_step) * 32.0f) + 32.0f);
        led.set_rgb(r, static_cast<uint8_t>(static_cast<float>(r) / 1.2f), r);


        std::vector<Point> poly;
        poly.emplace_back(30, 30);
        poly.emplace_back(50, 35);
        poly.emplace_back(70, 25);
        poly.emplace_back(80, 65);
        poly.emplace_back(50, 85);
        poly.emplace_back(30, 45);

        graphics.set_pen(YELLOW);
        //pico_display.pixel(Point(0, 0));
        graphics.polygon(poly);

        graphics.set_pen(TEAL);
        graphics.triangle(Point(50, 50), Point(130, 80), Point(80, 110));

        graphics.set_pen(WHITE);
        graphics.line(Point(50, 50), Point(120, 80));
        graphics.line(Point(20, 20), Point(120, 20));
        graphics.line(Point(20, 20), Point(20, 120));

        for (int r1 = 0; r1 < 30; r1++)
        {
            for (int j = 0; j < 10; j++)
            {
                float rads = static_cast<float>((M_PI * 2.0f) / 30.0f) * static_cast<float>(r1);
                rads += (static_cast<float>(i) / 100.0f);
                rads += (static_cast<float>(j) / 100.0f);
                const float cx = sin(rads) * 300.0f;
                const float cy = cos(rads) * 300.0f;
                graphics.line(Point(120, 67), Point(static_cast<int32_t>(cx) + 120, static_cast<int32_t>(cy) + 67));
            }
        }

        // update screen
        st7789.update(&graphics);
        sleep_ms(1000 / 60);
    }
}
