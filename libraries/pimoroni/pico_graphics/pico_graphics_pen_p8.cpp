/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include <algorithm>

#include "pico_graphics.hpp"

namespace pimoroni
{
    PicoGraphics_PenP8::PicoGraphics_PenP8(uint16_t width, uint16_t height, void* frame_buffer, uint16_t layers)
        : PicoGraphics(width, height, layers, frame_buffer)
    {
        this->pen_type = PEN_P8;
        if (this->frame_buffer == nullptr)
        {
            this->frame_buffer = static_cast<void*>(new uint8_t[buffer_size(width, height)]);
        }
        for (auto i = 0u; i < palette_size; i++)
        {
            palette[i] = {static_cast<uint8_t>(i), static_cast<uint8_t>(i), static_cast<uint8_t>(i)};
            used[i] = false;
        }
        cache_built = false;
    }

    void PicoGraphics_PenP8::set_pen(const uint c)
    {
        color = c;
    }

    void PicoGraphics_PenP8::set_pen(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        if (int pen = RGB(r, g, b).closest(palette, 16); pen != -1) color = pen;
    }

    int PicoGraphics_PenP8::update_pen(uint8_t i, uint8_t r, uint8_t g, uint8_t b)
    {
        i &= 0xff;
        used[i] = true;
        palette[i] = {r, g, b};
        cache_built = false;
        return i;
    }

    int PicoGraphics_PenP8::create_pen(uint8_t r, uint8_t g, uint8_t b)
    {
        // Create a colour and place it in the palette if there's space
        for (auto i = 0u; i < palette_size; i++)
        {
            if (!used[i])
            {
                palette[i] = {r, g, b};
                used[i] = true;
                cache_built = false;
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    int PicoGraphics_PenP8::create_pen_hsv(const float h, const float s, const float v)
    {
        const RGB p = RGB::from_hsv(h, s, v);
        return create_pen(p.r, p.g, p.b);
    }

    int PicoGraphics_PenP8::reset_pen(const uint8_t i)
    {
        palette[i] = {0, 0, 0};
        used[i] = false;
        cache_built = false;
        return i;
    }

    void PicoGraphics_PenP8::set_pixel(const Point& p)
    {
        auto* buf = static_cast<uint8_t*>(frame_buffer);
        buf += this->layer_offset;
        buf[p.y * bounds.w + p.x] = color;
    }

    void PicoGraphics_PenP8::set_pixel_span(const Point& p, uint l)
    {
        // pointer to byte in framebuffer that contains this pixel
        auto* buf = static_cast<uint8_t*>(frame_buffer);
        buf += this->layer_offset;
        buf = &buf[p.y * bounds.w + p.x];

        while (l--)
        {
            *buf++ = color;
        }
    }

    void PicoGraphics_PenP8::get_dither_candidates(const RGB& col, const RGB* palette, const size_t len,
                                                   std::array<uint8_t, 16>& candidates)
    {
        RGB error;
        for (unsigned char& candidate : candidates)
        {
            candidate = (col + error).closest(palette, len);
            error += (col - palette[candidate]);
        }

        // sort by a rough approximation of luminance, this ensures that neighbouring
        // pixels in the dither matrix are at extreme opposites of luminance
        // giving a more balanced output
        std::sort(candidates.begin(), candidates.end(), [palette](const int a, const int b)
        {
            return palette[a].luminance() > palette[b].luminance();
        });
    }

    void PicoGraphics_PenP8::set_pixel_dither(const Point& p, const RGB& c)
    {
        if (!bounds.contains(p)) return;

        if (!cache_built)
        {
            for (uint i = 0; i < 512; i++)
            {
                RGB cache_col(static_cast<int16_t>((i & 0x1C0) >> 1), static_cast<int16_t>((i & 0x38) << 2),
                              static_cast<int16_t>((i & 0x7) << 5));
                get_dither_candidates(cache_col, palette, palette_size, candidate_cache[i]);
            }
            cache_built = true;
        }

        const uint cache_key = ((c.r & 0xE0) << 1) | ((c.g & 0xE0) >> 2) | ((c.b & 0xE0) >> 5);
        //get_dither_candidates(c, palette, 256, candidates);

        // find the pattern coordinate offset
        const uint pattern_index = (p.x & 0b11) | ((p.y & 0b11) << 2);

        // set the pixel
        //color = candidates[pattern[pattern_index]];
        color = candidate_cache[cache_key][dither16_pattern[pattern_index]];
        set_pixel(p);
    }

    void PicoGraphics_PenP8::frame_convert(const PenType type, const conversion_callback_func& callback)
    {
        // Treat our void* frame_buffer as uint8_t
        const auto* src = static_cast<uint8_t*>(frame_buffer);

        if (layers > 1)
        {
            // The size of a single layer
            const uint offset = this->bounds.w * this->bounds.h;

            if (type == PEN_RGB565)
            {
                // Cache the RGB888 palette as RGB565
                RGB565 cache[palette_size];
                for (auto i = 0u; i < palette_size; i++)
                {
                    cache[i] = palette[i].to_rgb565();
                }

                frame_convert_rgb565(callback, [&]()
                {
                    // Check the *palette* index, rather than the colour
                    // Thus palette entry 0 is *always* transparent
                    uint8_t c = 0;

                    // Iterate through layers in reverse order
                    // Return the first nonzero (not transparent) pixel
                    for (auto layer = this->layers; layer > 0; layer--)
                    {
                        c = *(src + offset * (layer - 1));
                        if (c) break;
                    }

                    src++;

                    return cache[c];
                });
            }
            else if (type == PEN_RGB888)
            {
                frame_convert_rgb888(callback, [&]()
                {
                    // Check the *palette* index, rather than the colour
                    // Thus palette entry 0 is *always* transparent
                    uint8_t c = 0;

                    // Iterate through layers in reverse order
                    // Return the first nonzero (not transparent) pixel
                    for (auto layer = this->layers; layer > 0; layer--)
                    {
                        c = *(src + offset * (layer - 1));
                        if (c) break;
                    }

                    src++;

                    return palette[c].to_rgb888();
                });
            }
        }
        else
        {
            if (type == PEN_RGB565)
            {
                // Cache the RGB888 palette as RGB565
                RGB565 cache[palette_size];
                for (auto i = 0u; i < palette_size; i++)
                {
                    cache[i] = palette[i].to_rgb565();
                }

                frame_convert_rgb565(callback, [&]()
                {
                    return cache[*src++];
                });
            }
            else if (type == PEN_RGB888)
            {
                frame_convert_rgb888(callback, [&]()
                {
                    return palette[*src++].to_rgb888();
                });
            }
        }
    }

    bool PicoGraphics_PenP8::render_tile(const Tile* tile)
    {
        for (int y = 0; y < tile->h; y++)
        {
            const uint8_t* p_alpha = &tile->data[(y * tile->stride)];
            uint8_t* p_dest = &static_cast<uint8_t*>(frame_buffer)[tile->x + ((tile->y + y) * bounds.w)];
            for (int x = 0; x < tile->w; x++)
            {
                if (const uint8_t alpha = *p_alpha; alpha != 0)
                {
                    *p_dest = color;
                }

                p_dest++;
                p_alpha++;
            }
        }

        return true;
    }
}
