/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "hershey_fonts.hpp"
#include "common/pimoroni/unicode_sorta.hpp"
#include <cmath>

namespace hershey
{
#ifndef MICROPY_BUILD_TYPE
    const std::map<std::string, const font_t*> fonts = {
        {"sans", &futural},
        //{ "sans_bold",    &futuram },
        {"gothic", &gothgbt},
        //{ "cursive_bold", &scriptc },
        {"cursive", &scripts},
        {"serif_italic", &timesi},
        {"serif", &timesr},
        //{ "serif_bold",   &timesrb }
    };
#endif

    bool has_font(const std::string_view font)
    {
        if (font == "sans"
            || font == "gothic"
            || font == "cursive"
            || font == "serif_italic"
            || font == "serif")
        {
            return true;
        }
        return false;
    }

    const font_t* font(const std::string_view font)
    {
        if (font == "sans") return &futural;
        if (font == "gothic") return &gothgbt;
        if (font == "cursive") return &scripts;
        if (font == "serif_italic") return &timesi;
        if (font == "serif") return &timesr;
        return &futural;
    }

    inline float deg2rad(float degrees)
    {
        return static_cast<float>((degrees * M_PI) / 180.0);
    }

    const font_glyph_t* glyph_data(const font_t* font, unsigned char c)
    {
        if (c < 32 || c > 127 + 64)
        {
            // + 64 char re-mappings defined in unicode_sorta.hpp
            return nullptr;
        }

        if (c > 127)
        {
            c = unicode_sorta::char_base_195[c - 128];
        }

        return &font->chars[c - 32];
    }

    int32_t measure_glyph(const font_t* font, const unsigned char c, const float s)
    {
        const font_glyph_t* gd = glyph_data(font, c);

        // if glyph data not found (id too great) then skip
        if (!gd)
        {
            return 0;
        }

        return static_cast<int32_t>(gd->width) * static_cast<int32_t>(s);
    }

    int32_t measure_text(const font_t* font, const std::string_view message, const float s)
    {
        int32_t width = 0;
        for (auto& c : message)
        {
            width += measure_glyph(font, c, s);
        }
        return width;
    }

    int32_t glyph(const font_t* font, const line_func& line, const unsigned char c, const int32_t x, const int32_t y,
                  const float s, float a)
    {
        const font_glyph_t* gd = glyph_data(font, c);

        // if glyph data not found (id too great) then skip
        if (!gd)
        {
            return 0;
        }

        a = deg2rad(a);
        const float as = sinf(a);
        const float ac = cosf(a);

        const int8_t* pv = gd->vertices;
        auto cx = static_cast<int8_t>(static_cast<float>(*pv++) * s);
        auto cy = static_cast<int8_t>(static_cast<float>(*pv++) * s);
        bool pen_down = true;

        for (uint32_t i = 1; i < gd->vertex_count; i++)
        {
            if (pv[0] == -128 && pv[1] == -128)
            {
                pen_down = false;
                pv += 2;
            }
            else
            {
                const auto nx = static_cast<int8_t>(static_cast<float>(*pv++) * s);
                const auto ny = static_cast<int8_t>(static_cast<float>(*pv++) * s);

                const int rcx = std::lround(static_cast<float>(cx) * ac - static_cast<float>(cy) * as);
                const int rcy = std::lround(static_cast<float>(cx) * as + static_cast<float>(cy) * ac);

                const int rnx = std::lround(static_cast<float>(nx) * ac - static_cast<float>(ny) * as);
                const int rny = std::lround(static_cast<float>(nx) * as + static_cast<float>(ny) * ac);

                if (pen_down)
                {
                    line(rcx + x, rcy + y, rnx + x, rny + y);
                }

                cx = nx;
                cy = ny;
                pen_down = true;
            }
        }

        return static_cast<int32_t>(static_cast<float>(gd->width) * s);
    }

    void text(const font_t* font, const line_func& line, const std::string_view message, const int32_t x,
              const int32_t y, const float s, const float a)
    {
        const int32_t cx = x;
        const int32_t cy = y;

        int32_t ox = 0;

        const float as = sinf(deg2rad(a));
        const float ac = cosf(deg2rad(a));

        for (auto& c : message)
        {
            const int rcx = std::lround(static_cast<float>(ox) * ac);
            const int rcy = std::lround(static_cast<float>(ox) * as);

            ox += glyph(font, line, c, cx + rcx, cy + rcy, s, a);
        }
    }
}
