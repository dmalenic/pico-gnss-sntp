/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#pragma once

#include "af-file-io.h"
#include "af-memory.h"

#define AF_FILE void*
#define AF_FREAD(p, size, nmemb, stream) fileio_read(stream, p, nmemb)
#define AF_FGETC(stream) fileio_getc(stream)

#define AF_MALLOC(size)         af_malloc(size)
#define AF_REALLOC(p, size)     af_realloc(p, size)
#define AF_FREE(p)              af_free(p)

#define AF_TRACKED_MALLOC(size)         af_tracked_malloc(size)
#define AF_TRACKED_REALLOC(p, size)     af_tracked_realloc(p, size)
#define AF_TRACKED_FREE(p)              af_tracked_free(p)

#define PP_MALLOC(size)         af_malloc(size)
#define PP_REALLOC(p, size)     af_realloc(p, size)
#define PP_FREE(p)              af_free(p)

#define PP_TRACKED_MALLOC(size)         af_tracked_malloc(size)
#define PP_TRACKED_REALLOC(p, size)     af_tracked_realloc(p, size)
#define PP_TRACKED_FREE(p)              af_tracked_free(p)

#define AF_DEBUG(...)          af_debug(__VA_ARGS__)

#include "pretty-poly.h"
#include "alright-fonts.h"
#include "pico_graphics.hpp"

pp_rect_t pp_contour_bounds(const pp_path_t* c);

namespace pimoroni
{
    // Integer point types cause compound error in transformations
    typedef float pico_vector_point_type;

    class PicoVector
    {
        af_text_metrics_t text_metrics{};
        // Hold copies of pretty-poly's pointers
        // so MicroPython does not garbage collect them!
        void* _pp_nodes;
        void* _pp_node_counts;

    public:
        static PicoGraphics* graphics;

        explicit PicoVector(PicoGraphics* pico_graphics)
        {
            PicoVector::graphics = pico_graphics;

            // TODO: Make these configurable?
            // Tile buffer size, Max nodes per scanline
            pp_init(16);
            _pp_nodes = pp_nodes;
            _pp_node_counts = pp_node_counts;

            pp_transform(nullptr);

            pp_tile_callback(PicoVector::tile_callback);

            set_antialiasing(pico_graphics->supports_alpha_blend() ? PP_AA_X4 : PP_AA_NONE);

            pp_clip(pico_graphics->clip.x, pico_graphics->clip.y, pico_graphics->clip.w, pico_graphics->clip.h);

            text_metrics.align = AF_H_ALIGN_LEFT;
            text_metrics.line_height = 110;
            text_metrics.letter_spacing = 95;
            text_metrics.word_spacing = 200;
            text_metrics.size = 48;
            text_metrics.face = nullptr;
            text_metrics.transform = nullptr;
            // Should be set before rendering chars
            //text_metrics.transform = (pp_mat3_t *)af_malloc(sizeof(pp_mat3_t));
            //*text_metrics.transform = pp_mat3_identity();
        }

        ~PicoVector()
        {
            pp_deinit();
        }

        static void tile_callback(const pp_tile_t* tile)
        {
            // TODO: we're using a cast here to avoid a hard dependency link between PicoGraphics and PicoVector. These types might subtly mismatch, though...
            graphics->render_tile((Tile*)tile);
        }

        static void set_antialiasing(const pp_antialias_t antialias)
        {
            pp_antialias(antialias);
        }

        void set_font_size(const unsigned int font_size)
        {
            text_metrics.size = static_cast<float>(font_size);
        }

        void set_font_word_spacing(const uint font_wordspacing)
        {
            text_metrics.word_spacing = static_cast<float>(font_wordspacing);
        }

        void set_font_letter_spacing(const uint font_letterspacing)
        {
            text_metrics.letter_spacing = static_cast<float>(font_letterspacing);
        }

        void set_font_line_height(const uint font_line_height)
        {
            text_metrics.line_height = static_cast<float>(font_line_height);
        }

        void set_font_align(const uint font_align)
        {
            text_metrics.align = font_align;
        }

        pp_rect_t measure_text(const std::string_view text, pp_mat3_t* t)
        {
            text_metrics.transform = t;
            return af_measure(text_metrics.face, text.data(), text.size(), 0, &text_metrics);
        }

        bool set_font(const std::string_view font_path, const unsigned int font_size)
        {
            if (text_metrics.face)
            {
                af_tracked_free(text_metrics.face->glyphs);
                af_tracked_free(text_metrics.face);
            }
            text_metrics.face = static_cast<af_face_t*>(af_tracked_malloc(sizeof(af_face_t)));
            //bool result = text_metrics.face.load(font_path);
            void* font = fileio_open(font_path.data());
            const bool result = af_load_font_file(font, text_metrics.face);

            set_font_size(font_size);

            return result;
        }

        bool set_font(void* font, const uint font_size)
        {
            if (text_metrics.face)
            {
                af_tracked_free(text_metrics.face->glyphs);
                af_tracked_free(text_metrics.face);
            }
            text_metrics.face = static_cast<af_face_t*>(af_tracked_malloc(sizeof(af_face_t)));
            const bool result = af_load_font_file(font, text_metrics.face);

            set_font_size(font_size);

            return result;
        }

        pp_point_t text(std::string_view text, int max_width, int max_height, pp_mat3_t* t = nullptr);

        static void transform(const pp_path_t* path, pp_mat3_t* t);
        static void transform(const pp_poly_t* poly, pp_mat3_t* t);

        static void rotate(const pp_path_t* path, pp_point_t origin, float angle);
        static void rotate(const pp_poly_t* poly, pp_point_t origin, float angle);

        static void translate(const pp_path_t* path, pp_point_t translation);
        static void translate(const pp_poly_t* poly, pp_point_t translation);

        static void draw(pp_poly_t* poly);
        static void draw(pp_poly_t* poly, pp_mat3_t* t);

        void draw(pp_path_t* path)
        {
            pp_poly_t* poly = pp_poly_new();
            poly->paths = path;
            draw(poly);
            poly->paths = nullptr; // Don't free our non-owned path
            pp_poly_free(poly);
        };

        void draw(pp_path_t* path, pp_mat3_t* t)
        {
            pp_poly_t* poly = pp_poly_new();
            poly->paths = path;
            draw(poly, t);
            poly->paths = nullptr; // Don't free our non-owned path
            pp_poly_free(poly);
        };

        static constexpr size_t pretty_poly_buffer_size()
        {
            return 0;
        };
    };
}
