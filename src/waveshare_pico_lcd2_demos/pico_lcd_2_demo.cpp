/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "st7789.hpp"
#include "pico_graphics.hpp"
#include "button.hpp"
#include "pico_lcd_2.hpp"
#include <string.h>
#include <vector>
#include <cstdlib>
#include <random>


using namespace waveshare;

// Display driver
static pimoroni::ST7789 st7789(PicoLcd2::WIDTH, PicoLcd2::HEIGHT, pimoroni::ROTATE_180, false, waveshare::LCD2_SPI_PINS);

// Graphics library - in RGB332 mode you get 256 colours and optional dithering for 75K RAM.
static pimoroni::PicoGraphics_PenRGB332 graphics(st7789.width, st7789.height, nullptr);


// And each button
static pimoroni::Button button_0(waveshare::PicoLcd2::Key0);
static pimoroni::Button button_1(waveshare::PicoLcd2::Key1);
static pimoroni::Button button_2(waveshare::PicoLcd2::Key2);
static pimoroni::Button button_3(waveshare::PicoLcd2::Key3);

__attribute__((noreturn))
int main(__attribute__((unused)) int argc, __attribute__((unused)) char* argv[])
{
    stdio_init_all();

    char fpsbuf[512]; // Make sure buffer don't overflow
    // Counter for number of frames displayed
    int frame_counter = 0;

    st7789.set_backlight(255);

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

    pimoroni::Point text_location(0, 0);

    const pimoroni::Pen BG = graphics.create_pen(120, 40, 60);
    const pimoroni::Pen WHITE = graphics.create_pen(255, 255, 255);

    // Microsecond timer
    // Get the start time
    const uint64_t start = time_us_64();

    while (true)
    {
        if (button_0.raw()) text_location.x -= 1;
        if (button_1.raw()) text_location.x += 1;

        if (button_2.raw()) text_location.y -= 1;
        if (button_3.raw()) text_location.y += 1;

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
            graphics.circle(pimoroni::Point(static_cast<int32_t>(x), static_cast<int32_t>(y)), r);
        }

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
