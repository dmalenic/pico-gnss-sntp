/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "pico_graphics.hpp"

namespace pimoroni
{
    PicoGraphics_Pen1BitY::PicoGraphics_Pen1BitY(const uint16_t width, const uint16_t height, void* frame_buffer,
                                                 const uint16_t layers)
        : PicoGraphics(width, height, layers, frame_buffer)
    {
        this->pen_type = PEN_1BIT;
        if (this->frame_buffer == nullptr)
        {
            this->frame_buffer = static_cast<void*>(new uint8_t[buffer_size(width, height)]);
        }
    }

    void PicoGraphics_Pen1BitY::set_pen(const uint c)
    {
        color = c;
    }

    void PicoGraphics_Pen1BitY::set_pen(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        color = std::max(r, std::max(g, b)) >> 4;
    }

    void PicoGraphics_Pen1BitY::set_pixel(const Point& p)
    {
        // pointer to byte in framebuffer that contains this pixel
        auto* buf = static_cast<uint8_t*>(frame_buffer);
        uint8_t* f = &buf[(p.y / 8) + (p.x * bounds.h / 8)];

        const uint bo = 7 - (p.y & 0b111);

        uint8_t dc_;

        if (color == 0)
        {
            dc_ = 0;
        }
        else if (color == 15)
        {
            dc_ = 1;
        }
        else
        {
            const uint8_t dmv_ = dither16_pattern[(p.x & 0b11) | ((p.y & 0b11) << 2)];
            dc_ = color > dmv_ ? 1 : 0;
        }

        // forcibly clear the bit
        *f &= ~(1U << bo);

        // set pixel
        *f |= (dc_ << bo);
    }

    void PicoGraphics_Pen1BitY::set_pixel_span(const Point& p, uint l)
    {
        Point lp = p;
        if (p.x + static_cast<int>(l) >= bounds.w)
        {
            l = bounds.w - p.x;
        }
        while (l--)
        {
            set_pixel(lp);
            lp.x++;
        }
    }
}
