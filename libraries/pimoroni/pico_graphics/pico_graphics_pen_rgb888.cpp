/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "pico_graphics.hpp"

namespace pimoroni
{
    PicoGraphics_PenRGB888::PicoGraphics_PenRGB888(const uint16_t width, const uint16_t height, void* frame_buffer,
                                                   const uint16_t layers)
        : PicoGraphics(width, height, layers, frame_buffer)
    {
        this->pen_type = PEN_RGB888;
        if (this->frame_buffer == nullptr)
        {
            this->frame_buffer = static_cast<void*>(new uint8_t[buffer_size(width, height)]);
        }
    }

    void PicoGraphics_PenRGB888::set_pen(const uint c)
    {
        color = c;
    }

    void PicoGraphics_PenRGB888::set_pen(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        src_color = {r, g, b};
        color = src_color.to_rgb888();
    }

    int PicoGraphics_PenRGB888::create_pen(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        return static_cast<int>(RGB(r, g, b).to_rgb888());
    }

    int PicoGraphics_PenRGB888::create_pen_hsv(const float h, const float s, const float v)
    {
        return static_cast<int>(RGB::from_hsv(h, s, v).to_rgb888());
    }

    void PicoGraphics_PenRGB888::set_pixel(const Point& p)
    {
        auto* buf = static_cast<uint32_t*>(frame_buffer);
        buf += this->layer_offset;
        buf[p.y * bounds.w + p.x] = color;
    }

    void PicoGraphics_PenRGB888::set_pixel_span(const Point& p, uint l)
    {
        // pointer to byte in framebuffer that contains this pixel
        auto* buf = static_cast<uint32_t*>(frame_buffer);
        buf += this->layer_offset;
        buf = &buf[p.y * bounds.w + p.x];

        while (l--)
        {
            *buf++ = color;
        }
    }

    bool PicoGraphics_PenRGB888::render_tile(const Tile* tile)
    {
        // Unpack our pen colour
        const uint32_t sr = (color >> 16) & 0xff;
        const uint32_t sg = (color >> 8) & 0xff;
        const uint32_t sb = (color >> 0) & 0xff;

        for (int y = 0; y < tile->h; y++)
        {
            const uint8_t* p_alpha = &tile->data[(y * tile->stride)];
            uint32_t* p_dest = &static_cast<uint32_t*>(frame_buffer)[tile->x + ((tile->y + y) * bounds.w)];
            for (int x = 0; x < tile->w; x++)
            {
                const uint32_t dest = *p_dest;

                // TODO: Alpha blending
                if (const uint8_t alpha = *p_alpha; alpha == 255)
                {
                    *p_dest = color;
                }
                else if (alpha != 0)
                {
                    // blend the pixel
                    const uint32_t dr = (dest >> 16) & 0xff;
                    const uint32_t dg = (dest >> 8) & 0xff;
                    const uint32_t db = (dest >> 0) & 0xff;

                    const uint8_t r = ((sr * alpha) + (dr * (255 - alpha))) >> 8;
                    const uint8_t g = ((sg * alpha) + (dg * (255 - alpha))) >> 8;
                    const uint8_t b = ((sb * alpha) + (db * (255 - alpha))) >> 8;

                    *p_dest = (r << 16) | (g << 8) | b;
                }

                p_dest++;
                p_alpha++;
            }
        }

        return true;
    }
}
