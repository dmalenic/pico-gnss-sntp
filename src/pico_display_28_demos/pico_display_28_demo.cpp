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
#include "button.hpp"

using namespace pimoroni;

static ST7789 st7789(PicoDisplay28::WIDTH, PicoDisplay28::HEIGHT, ROTATE_0, false, get_spi_pins(BG_SPI_FRONT));
static PicoGraphics_PenRGB332 graphics(st7789.width, st7789.height, nullptr);

static RGBLED led(PicoDisplay28::LED_R, PicoDisplay28::LED_G, PicoDisplay28::LED_B);

static Button button_a(PicoDisplay28::A);
static Button button_b(PicoDisplay28::B);
static Button button_x(PicoDisplay28::X);
static Button button_y(PicoDisplay28::Y);

__attribute__((noreturn))
int main(__attribute__((unused)) int argc, __attribute__((unused)) char* argv[])
{
    char fpsbuf[512]; // Make sure buffer don't overflow
    // Counter for number of frames displayed
    int frame_counter = 0;

    st7789.set_backlight(255);
    led.set_rgb(0, 0, 0);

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
        shape.dx = static_cast<float>(distribution(generator) % 255) / 64.0f;
        shape.dy = static_cast<float>(distribution(generator) % 255) / 64.0f;
        shape.pen = graphics.create_pen(distribution(generator) % 255, distribution(generator) % 255,
                                        distribution(generator) % 255);
        shapes.push_back(shape);
    }

    Point text_location(0, 0);

    const Pen BG = graphics.create_pen(120, 40, 60);
    const Pen WHITE = graphics.create_pen(255, 255, 255);

    // Microsecond timer
    // Get the start time
    const uint64_t start = time_us_64();

    while (true)
    {
        if (button_a.raw()) text_location.x -= 1;
        if (button_b.raw()) text_location.x += 1;

        if (button_x.raw()) text_location.y -= 1;
        if (button_y.raw()) text_location.y += 1;

        graphics.set_pen(BG);
        graphics.clear();

        for (auto& [x, y, r, dx, dy, pen] : shapes)
        {
            x += dx;
            y += dy;
            if ((x - static_cast<float>(r)) < 0)
            {
                dx *= -1;
                x = r;
            }
            if ((x + static_cast<float>(r)) >= static_cast<float>(graphics.bounds.w))
            {
                dx *= -1;
                x = static_cast<float>(graphics.bounds.w - r);
            }
            if ((y - static_cast<float>(r)) < 0)
            {
                dy *= -1;
                y = r;
            }
            if ((y + static_cast<float>(r)) >= static_cast<float>(graphics.bounds.h))
            {
                dy *= -1;
                y = static_cast<float>(graphics.bounds.h - r);
            }

            graphics.set_pen(pen);
            graphics.circle(Point(static_cast<int32_t>(x), static_cast<int32_t>(y)), r);
        }

        // Since HSV takes a float from 0.0 to 1.0 indicating hue,
        // then we can divide millis by the number of milliseconds
        // we want a full colour cycle to take. 5000 = 5 sec
        const RGB p = RGB::from_hsv(static_cast<float>(millis()) / 5000.0f, 1.0f,
                                    0.5f + sinf(static_cast<float>(millis()) / 100.0f / 3.14159f) * 0.5f);

        led.set_rgb(p.r, p.g, p.b);

        frame_counter++;

        // Microsecond timer
        // Get the current time to calculate the elapsed time next
        const uint64_t elapsed = time_us_64();
        // Frames per second to display
        const float fps = (static_cast<float>(frame_counter) / static_cast<float>(elapsed - start)) * 1000000;
        sprintf(fpsbuf, "Frame = %d, FPS = %5.2f", frame_counter, fps);
        // Create output text

        graphics.set_pen(WHITE);
        graphics.text(fpsbuf, text_location, 320, 2);
        // Render Frame counter and FPS to screen

        // update screen
        st7789.update(&graphics);
    }
}
