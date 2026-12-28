/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

/*

  Pretty Poly 🦜 - super-sampling polygon renderer for low resource platforms.

  Jonathan Williamson, August 2022
  Examples, source, and more: https://github.com/lowfatcode/pretty-poly
  MIT License https://github.com/lowfatcode/pretty-poly/blob/main/LICENSE

  An easy way to render high quality graphics in embedded applications running
  on resource constrained microcontrollers such as the Cortex M0 and up.

    - Renders polygons: concave, self-intersecting, multi contour, holes, etc.
    - C11 header only library: simply copy the header file into your project
    - Tile based renderer: low memory footprint, cache coherency
    - Low memory usage: ~4kB of heap memory required
    - High speed on low resource platforms: optionally no floating point
    - Antialiasing modes: X1 (none), X4 and X16 super sampling
    - Bounds clipping: all results clipped to supplied clip rectangle
    - Pixel format agnostic: renders a "tile" to blend into your framebuffer
    - Support for hardware interpolators on rp2040 (thanks @MichaelBell!)

  Contributor bwaaaaaarks! 🦜

    @MichaelBell - lots of bug fixes, performance boosts, and suggestions.
    @gadgetoid - integrating into the PicoVector library and testing.

*/

#ifndef PP_INCLUDE_H
#define PP_INCLUDE_H

#include <stdlib.h>
#include <stdint.h>
#include <limits.h>
#include <string.h>
#include <math.h>

#ifndef PP_COORD_TYPE
#define PP_COORD_TYPE float
#endif

#ifndef PP_TILE_BUFFER_SIZE
#define PP_TILE_BUFFER_SIZE 64
#endif

#ifndef PP_SCALE_TO_ALPHA
#define PP_SCALE_TO_ALPHA 1
#endif

#if defined(PICO_ON_DEVICE) && PICO_ON_DEVICE
#define USE_RP2040_INTERP
#include "hardware/interp.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

// 3x3 matrix type allows for optional transformation of polygon during render
typedef struct
{
    float v00, v10, v20, v01, v11, v21, v02, v12, v22;
} pp_mat3_t;

pp_mat3_t pp_mat3_identity();
void pp_mat3_rotate(pp_mat3_t* m, float a);
void pp_mat3_rotate_rad(pp_mat3_t* m, float a);
void pp_mat3_translate(pp_mat3_t* m, float x, float y);
void pp_mat3_scale(pp_mat3_t* m, float x, float y);
void pp_mat3_mul(pp_mat3_t* m1, const pp_mat3_t* m2);

// point type used to hold polygon vertex coordinates
typedef struct __attribute__((__packed__)) pp_point_t
{
    PP_COORD_TYPE x, y;
} pp_point_t;

pp_point_t pp_point_add(const pp_point_t* p1, const pp_point_t* p2);
pp_point_t pp_point_sub(const pp_point_t* p1, const pp_point_t* p2);
pp_point_t pp_point_mul(const pp_point_t* p1, const pp_point_t* p2);
pp_point_t pp_point_div(const pp_point_t* p1, const pp_point_t* p2);
pp_point_t pp_point_transform(const pp_point_t* p, const pp_mat3_t* m);

// rect type
typedef struct
{
    int32_t x, y, w, h;
} pp_rect_t;

bool pp_rect_empty(const pp_rect_t* r);
pp_rect_t pp_rect_intersection(const pp_rect_t* r1, const pp_rect_t* r2);
pp_rect_t pp_rect_merge(const pp_rect_t* r1, const pp_rect_t* r2);
pp_rect_t pp_rect_transform(const pp_rect_t* r, const pp_mat3_t* m);

// antialias levels
typedef enum { PP_AA_NONE = 0, PP_AA_FAST = 1, PP_AA_X4 = 1, PP_AA_BEST = 2, PP_AA_X16 = 2 } pp_antialias_t;

typedef struct
{
    int32_t x, y, w, h;
    uint32_t stride;
    uint8_t* data;
} pp_tile_t;

typedef struct _pp_path_t
{
    pp_point_t* points;
    int count; // number of points currently stored in points buffer
    int storage; // size of *points buffer
    struct _pp_path_t* next; // next path in the linked list
} pp_path_t;

void pp_path_add_point(pp_path_t* path, pp_point_t p);
void pp_path_add_points(pp_path_t* path, const pp_point_t* p, int count);
void pp_path_add_path(pp_path_t* path, pp_path_t* other);
void pp_path_union(pp_path_t* path, pp_path_t* other);
pp_rect_t pp_path_bounds(const pp_path_t* path);

typedef struct
{
    pp_path_t* paths;
} pp_poly_t;

pp_poly_t* pp_poly_new();
void pp_poly_free(pp_poly_t* poly);
pp_path_t* pp_poly_tail_path(const pp_poly_t* p);
pp_path_t* pp_poly_add_path(pp_poly_t* p, int32_t points = -1);
pp_rect_t pp_poly_bounds(pp_poly_t* p);
int pp_poly_path_count(const pp_poly_t* p);
void pp_poly_merge(pp_poly_t* p, pp_poly_t* m);

// user settings
typedef void (*pp_tile_callback_t)(const pp_tile_t* tile);

extern pp_rect_t _pp_clip;
extern pp_tile_callback_t pp_tile_callback_;
extern pp_antialias_t pp_antialias_;
extern pp_mat3_t* pp_transform_;

// Our parent scope might want to hold a pointer to these
// ie: MicroPython to avoid garbage collection
extern int32_t* pp_nodes;
extern uint32_t* pp_node_counts;

void pp_clip(int32_t x, int32_t y, int32_t w, int32_t h);
void pp_tile_callback(pp_tile_callback_t callback);
void pp_antialias(pp_antialias_t antialias);
pp_mat3_t* pp_transform(pp_mat3_t* transform);
void pp_render(pp_poly_t* polygon);

void pp_init(uint32_t max_nodes_per_scanline);
void pp_deinit();


#ifdef __cplusplus
}
#endif

#ifdef PP_IMPLEMENTATION

#ifndef PP_MALLOC
#define PP_MALLOC(size)         malloc(size)
#define PP_REALLOC(p, size)     realloc(p, size)
#define PP_FREE(p)              free(p)
#endif

#ifndef PP_TRACKED_MALLOC
#define PP_TRACKED_MALLOC(size)         malloc(size)
#define PP_TRACKED_REALLOC(p, size)     realloc(p, size)
#define PP_TRACKED_FREE(p)              free(p)
#endif

#ifdef PP_DEBUG
#define debug(...) printf(__VA_ARGS__)
#else
#define debug(...)
#endif

pp_rect_t _pp_clip = (pp_rect_t){-INT_MAX, -INT_MAX, INT_MAX, INT_MAX};
pp_tile_callback_t pp_tile_callback_ = nullptr;
pp_antialias_t pp_antialias_ = PP_AA_X4;
pp_mat3_t* pp_transform_ = nullptr;

int pp_max_(int a, int b) { return a > b ? a : b; }
int pp_min_(int a, int b) { return a < b ? a : b; }
int pp_sign_(int v) { return (v > 0) - (v < 0); }

void pp_swap_(int* a, int* b)
{
    int t = *a;
    *a = *b;
    *b = t;
}

// pp_mat3_t implementation
pp_mat3_t pp_mat3_identity()
{
    pp_mat3_t m;
    memset(&m, 0, sizeof(pp_mat3_t));
    m.v00 = m.v11 = m.v22 = 1.0f;
    return m;
}

void pp_mat3_rotate(pp_mat3_t* m, const float a)
{
    pp_mat3_rotate_rad(m, a * static_cast<float>(M_PI) / 180.0f);
}

void pp_mat3_rotate_rad(pp_mat3_t* m, const float a)
{
    const float c = cosf(a), s = sinf(a);
    pp_mat3_t r = pp_mat3_identity();
    r.v00 = c;
    r.v01 = -s;
    r.v10 = s;
    r.v11 = c;
    pp_mat3_mul(m, &r);
}

void pp_mat3_translate(pp_mat3_t* m, const float x, const float y)
{
    pp_mat3_t r = pp_mat3_identity();
    r.v02 = x;
    r.v12 = y;
    pp_mat3_mul(m, &r);
}

void pp_mat3_scale(pp_mat3_t* m, const float x, const float y)
{
    pp_mat3_t r = pp_mat3_identity();
    r.v00 = x;
    r.v11 = y;
    pp_mat3_mul(m, &r);
}

void pp_mat3_mul(pp_mat3_t* m1, const pp_mat3_t* m2)
{
    pp_mat3_t r;
    r.v00 = m1->v00 * m2->v00 + m1->v01 * m2->v10 + m1->v02 * m2->v20;
    r.v01 = m1->v00 * m2->v01 + m1->v01 * m2->v11 + m1->v02 * m2->v21;
    r.v02 = m1->v00 * m2->v02 + m1->v01 * m2->v12 + m1->v02 * m2->v22;
    r.v10 = m1->v10 * m2->v00 + m1->v11 * m2->v10 + m1->v12 * m2->v20;
    r.v11 = m1->v10 * m2->v01 + m1->v11 * m2->v11 + m1->v12 * m2->v21;
    r.v12 = m1->v10 * m2->v02 + m1->v11 * m2->v12 + m1->v12 * m2->v22;
    r.v20 = m1->v20 * m2->v00 + m1->v21 * m2->v10 + m1->v22 * m2->v20;
    r.v21 = m1->v20 * m2->v01 + m1->v21 * m2->v11 + m1->v22 * m2->v21;
    r.v22 = m1->v20 * m2->v02 + m1->v21 * m2->v12 + m1->v22 * m2->v22;
    *m1 = r;
}

// pp_point_t implementation
pp_point_t pp_point_add(const pp_point_t* p1, const pp_point_t* p2)
{
    return (pp_point_t){.x = p1->x + p2->x, .y = p1->y + p2->y};
}

pp_point_t pp_point_sub(const pp_point_t* p1, const pp_point_t* p2)
{
    return (pp_point_t){.x = p1->x - p2->x, .y = p1->y - p2->y};
}

pp_point_t pp_point_mul(const pp_point_t* p1, const pp_point_t* p2)
{
    return (pp_point_t){.x = p1->x * p2->x, .y = p1->y * p2->y};
}

pp_point_t pp_point_div(const pp_point_t* p1, const pp_point_t* p2)
{
    return (pp_point_t){.x = p1->x / p2->x, .y = p1->y / p2->y};
}

pp_point_t pp_point_transform(const pp_point_t* p, const pp_mat3_t* m)
{
    return (pp_point_t){
        .x = (m->v00 * p->x + m->v01 * p->y + m->v02),
        .y = (m->v10 * p->x + m->v11 * p->y + m->v12)
    };
}

// pp_rect_t implementation
bool pp_rect_empty(const pp_rect_t* r)
{
    return r->w == 0 || r->h == 0;
}

pp_rect_t pp_rect_intersection(const pp_rect_t* r1, const pp_rect_t* r2)
{
    return (pp_rect_t){
        .x = pp_max_(r1->x, r2->x), .y = pp_max_(r1->y, r2->y),
        .w = pp_max_(0, pp_min_(r1->x + r1->w, r2->x + r2->w) - pp_max_(r1->x, r2->x)),
        .h = pp_max_(0, pp_min_(r1->y + r1->h, r2->y + r2->h) - pp_max_(r1->y, r2->y))
    };
}

pp_rect_t pp_rect_merge(const pp_rect_t* r1, const pp_rect_t* r2)
{
    return (pp_rect_t){
        .x = pp_min_(r1->x, r2->x),
        .y = pp_min_(r1->y, r2->y),
        .w = pp_max_(r1->x + r1->w, r2->x + r2->w) - pp_min_(r1->x, r2->x),
        .h = pp_max_(r1->y + r1->h, r2->y + r2->h) - pp_min_(r1->y, r2->y)
    };
}

pp_rect_t pp_rect_transform(const pp_rect_t* r, const pp_mat3_t* m)
{
    pp_point_t tl = {.x = static_cast<float>(r->x), .y = static_cast<float>(r->y)};
    pp_point_t tr = {.x = static_cast<float>(r->x) + static_cast<float>(r->w), .y = static_cast<float>(r->y)};
    pp_point_t bl = {.x = static_cast<float>(r->x), .y = static_cast<float>(r->y) + static_cast<float>(r->h)};
    pp_point_t br = {
        .x = static_cast<float>(r->x) + static_cast<float>(r->w),
        .y = static_cast<float>(r->y) + static_cast<float>(r->h)
    };

    tl = pp_point_transform(&tl, m);
    tr = pp_point_transform(&tr, m);
    bl = pp_point_transform(&bl, m);
    br = pp_point_transform(&br, m);

    const auto minx = static_cast<PP_COORD_TYPE>(pp_min_(static_cast<int>(tl.x),
                                                         pp_min_(static_cast<int>(tr.x),
                                                                 pp_min_(static_cast<int>(bl.x),
                                                                         static_cast<int>(br.x)))));
    const auto miny = static_cast<PP_COORD_TYPE>(pp_min_(static_cast<int>(tl.y),
                                                         pp_min_(static_cast<int>(tr.y),
                                                                 pp_min_(static_cast<int>(bl.y),
                                                                         static_cast<int>(br.y)))));
    const auto maxx = static_cast<PP_COORD_TYPE>(pp_max_(static_cast<int>(tl.x),
                                                         pp_max_(static_cast<int>(tr.x),
                                                                 pp_max_(static_cast<int>(bl.x),
                                                                         static_cast<int>(br.x)))));
    const auto maxy = static_cast<PP_COORD_TYPE>(pp_max_(static_cast<int>(tl.y),
                                                         pp_max_(static_cast<int>(tr.y),
                                                                 pp_max_(static_cast<int>(bl.y),
                                                                         static_cast<int>(br.y)))));

    return (pp_rect_t){
        .x = static_cast<int32_t>(minx),
        .y = static_cast<int32_t>(miny),
        .w = static_cast<int32_t>(maxx - minx),
        .h = static_cast<int32_t>(maxy - miny)
    };
}

// pp_tile_t implementation
uint8_t pp_tile_get(const pp_tile_t* tile, const int32_t x, const int32_t y)
{
    return tile->data[(x - tile->x) + (y - tile->y) * PP_TILE_BUFFER_SIZE];
}

pp_poly_t* pp_poly_new()
{
    auto* poly = static_cast<pp_poly_t*>(PP_MALLOC(sizeof(pp_poly_t)));
    poly->paths = nullptr;
    return poly;
}

pp_path_t* pp_path_new(const int32_t points = -1)
{
    auto* path = static_cast<pp_path_t*>(PP_MALLOC(sizeof(pp_path_t)));
    memset(path, 0, sizeof(pp_path_t));
    path->storage = points > -1 ? points : 8;
    path->points = static_cast<pp_point_t*>(PP_MALLOC(sizeof(pp_point_t) * path->storage));
    return path;
}

void pp_path_free(pp_path_t* path)
{
    PP_FREE(path->points);
    PP_FREE(path);
}

void pp_poly_free(pp_poly_t* poly)
{
    if (poly->paths)
    {
        pp_path_t* path = poly->paths;
        while (path)
        {
            pp_path_t* free_path = path;
            path = path->next;
            pp_path_free(free_path);
        }
    }
    PP_FREE(poly);
}

// polygon and path implementation
pp_path_t* pp_poly_tail_path(const pp_poly_t* poly)
{
    pp_path_t* path = poly->paths;
    while (path->next) path = path->next;
    return path;
}

int pp_poly_path_count(const pp_poly_t* poly)
{
    if (!poly->paths) return 0;
    pp_path_t* path = poly->paths;
    int i = 0;
    while (path->next)
    {
        i++;
        path = path->next;
    }
    return i;
}

pp_path_t* pp_poly_add_path(pp_poly_t* poly, const int32_t points)
{
    pp_path_t* path = pp_path_new(points);

    if (!poly->paths)
    {
        poly->paths = path;
    }
    else
    {
        pp_path_t* tail = pp_poly_tail_path(poly);
        tail->next = path;
    }

    return path;
}

void pp_poly_merge(pp_poly_t* p, pp_poly_t* m)
{
    if (!p->paths)
    {
        p->paths = m->paths;
    }
    else
    {
        pp_poly_tail_path(p)->next = m->paths;
    }

    m->paths = nullptr;
    pp_poly_free(m);
}

pp_point_t* pp_path_tail_point(const pp_path_t* path)
{
    return (path->count > 0) ? &path->points[path->count - 1] : nullptr;
}

void pp_path_add_point(pp_path_t* path, pp_point_t p)
{
    if (path->count == path->storage)
    {
        // no storage left, double buffer size
        if (path->points)
        {
            path->storage *= 2;
            path->points = static_cast<pp_point_t*>(PP_REALLOC(path->points, sizeof(pp_point_t) * (path->storage)));
        }
        else
        {
            path->storage = 8;
            path->points = static_cast<pp_point_t*>(PP_MALLOC(sizeof(pp_point_t) * (path->storage)));
        }
    }
    path->points[path->count] = p;
    path->count++;
}

void pp_path_add_points(pp_path_t* path, const pp_point_t* points, const int count)
{
    if (count + path->count > path->storage)
    {
        // not enough storage, allocate
        path->storage = path->count + count;
        path->points = (pp_point_t*)PP_REALLOC(path->points, sizeof(pp_point_t) * (path->storage));
    }
    memcpy(&path->points[path->count], points, sizeof(pp_point_t) * count);
    path->count += count;
}

// pp_contour_t implementation
pp_rect_t pp_path_bounds(const pp_path_t* path)
{
    int minx = INT_MAX, maxx = -INT_MAX, miny = INT_MAX, maxy = -INT_MAX;
    for (int i = 0; i < path->count; i++)
    {
        minx = pp_min_(minx, static_cast<int>(path->points[i].x));
        miny = pp_min_(miny, static_cast<int>(path->points[i].y));
        maxx = pp_max_(maxx, static_cast<int>(path->points[i].x));
        maxy = pp_max_(maxy, static_cast<int>(path->points[i].y));
    }
    return (pp_rect_t){minx, miny, maxx - minx, maxy - miny};
}

void pp_path_union(__attribute__((unused))pp_path_t* path, __attribute__((unused))pp_path_t* other)
{
}

pp_rect_t pp_poly_bounds(pp_poly_t* p)
{
    pp_path_t* path = p->paths;
    if (!path) return (pp_rect_t){};
    pp_rect_t b = pp_path_bounds(path);
    path = path->next;
    while (path)
    {
        pp_rect_t cb = pp_path_bounds(path);
        b = pp_rect_merge(&b, &cb);
        path = path->next;
    }
    return b;
}

uint32_t pp_max_nodes_per_scanline_ = 0;

// buffer that each tile is rendered into before callback
// This allocates 4k up-front to ensure it's stored in Pico's RAM
// Rather than potentially allocating into PSRAM at runtime and trashing perf
uint8_t pp_tile_buffer[PP_TILE_BUFFER_SIZE * PP_TILE_BUFFER_SIZE];

// polygon node buffer handles at most 16 line intersections per scanline
// is this enough for cjk/emoji? (requires a 2kB buffer)
int32_t* pp_nodes;
uint32_t* pp_node_counts;

uint8_t pp_alpha_map_none_[2] = {0, 255};
uint8_t pp_alpha_map_x4_[5] = {0, 63, 127, 190, 255};
uint8_t pp_alpha_map_x16_[17] = {0, 16, 32, 48, 64, 80, 96, 112, 128, 144, 160, 176, 192, 208, 224, 240, 255};

void pp_init(const uint32_t max_nodes_per_scanline)
{
    if (pp_nodes && pp_max_nodes_per_scanline_ == max_nodes_per_scanline) return;

    pp_deinit();

    pp_max_nodes_per_scanline_ = max_nodes_per_scanline;
    pp_nodes = static_cast<int32_t*>(PP_TRACKED_MALLOC(
        PP_TILE_BUFFER_SIZE * 4 * max_nodes_per_scanline * 2 * sizeof(int32_t)));
    pp_node_counts = static_cast<uint32_t*>(PP_TRACKED_MALLOC(PP_TILE_BUFFER_SIZE * 4 * sizeof(uint32_t)));
}

void pp_deinit()
{
    if (pp_nodes)
        PP_TRACKED_FREE(pp_nodes);
    if (pp_node_counts)
        PP_TRACKED_FREE(pp_node_counts);
    pp_nodes = nullptr;
    pp_node_counts = nullptr;
}

void pp_clip(const int32_t x, const int32_t y, const int32_t w, const int32_t h)
{
    _pp_clip = (pp_rect_t){.x = x, .y = y, .w = w, .h = h};
}

void pp_tile_callback(const pp_tile_callback_t callback)
{
    pp_tile_callback_ = callback;
}

// maximum tile bounds determined by antialias level
void pp_antialias(const pp_antialias_t antialias)
{
    pp_antialias_ = antialias;
}

pp_mat3_t* pp_transform(pp_mat3_t* transform)
{
    pp_mat3_t* old = pp_transform_;
    pp_transform_ = transform;
    return old;
}

// write out the tile bits
void debug_tile(const pp_tile_t* tile)
{
    debug("  - tile %d, %d (%d x %d)\n", tile->x, tile->y, tile->w, tile->h);
    for (int32_t y = 0; y < tile->h; y++)
    {
        debug("[%3d]: ", y);
        for (int32_t x = 0; x < tile->w; x++)
        {
            debug("%02x", pp_tile_get(tile, x, y));
        }
        debug("\n");
    }
    debug("-----------------------\n");
}

void add_line_segment_to_nodes(const pp_point_t start, const pp_point_t end, const pp_rect_t* tb)
{
    auto sx = static_cast<int32_t>(start.x), sy = static_cast<int32_t>(start.y), ex = static_cast<int32_t>(end.x), ey =
             static_cast<int32_t>(end.y);

    if (ey < sy)
    {
        // swap endpoints if line "pointing up", we do this because we
        // alway skip the last scanline (so that polygons can but cleanly
        // up against each other without overlap)
        const int32_t ty = sy;
        sy = ey;
        ey = ty;
        const int32_t tx = sx;
        sx = ex;
        ex = tx;
    }

    // early out if line is completely outside the tile, or has no gradient
    if (ey < 0 || sy >= static_cast<int>(tb->h << pp_antialias_) || sy == ey) return;

    debug("      + line segment from %d, %d to %d, %d\n", sx, sy, ex, ey);

    // determine how many in-bounds lines to render
    int y = pp_max_(0, sy);
    int count = pp_min_(static_cast<int>(tb->h << pp_antialias_), ey) - y;

    int x = sx;
    int e = 0;

    const int xinc = pp_sign_(ex - sx);
    const int einc = abs(ex - sx) + 1;
    const int dy = ey - sy;

    // if sy < 0 jump to the start, note this does use a divide
    // but potentially saves many wasted loops below, so is likely worth it.
    if (sy < 0)
    {
        e = einc * -sy;
        const int xjump = e / dy;
        e -= dy * xjump;
        x += xinc * xjump;
    }

    int32_t* pp_scanline_nodes = &pp_nodes[y * pp_max_nodes_per_scanline_ * 2];
    const int32_t nodes_step = static_cast<int32_t>(pp_max_nodes_per_scanline_) * 2;

    if constexpr (const int full_tile_width = (tb->w << pp_antialias_); false && pp_min_(x, ex) >= 0 && pp_max_(x, ex)
        <= full_tile_width)
    {
        // loop over scanlines
        while (count--)
        {
            // consume accumulated error
            while (e > dy)
            {
                e -= dy;
                x += xinc;
            }

            //debug("      + adding node at %d, %d\n", x, y);
            // add node to node list
            pp_scanline_nodes[pp_node_counts[y]++] = x;

            // step to next scanline and accumulate error
            y++;
            e += einc;
            pp_scanline_nodes += nodes_step;
        }
    }
    else
    {
        // loop over scanlines
        while (count--)
        {
            // consume accumulated error
            while (e > dy)
            {
                e -= dy;
                x += xinc;
            }

            // clamp node x value to tile bounds
            const int nx = pp_max_(pp_min_(x, full_tile_width), 0);
            //debug("      + adding node at %d, %d\n", x, y);
            // add node to node list
            pp_scanline_nodes[pp_node_counts[y]++] = nx;

            // step to next scanline and accumulate error
            y++;
            e += einc;
            pp_scanline_nodes += nodes_step;
        }
    }
}

void build_nodes(const pp_path_t* path, const pp_rect_t* tb)
{
    const auto aa_scale = static_cast<float>(1 << pp_antialias_);

    auto tile_origin = (pp_point_t){static_cast<float>(tb->x) * aa_scale, static_cast<float>(tb->y) * aa_scale};

    // start with the last point to close the loop, transform it, scale for antialiasing, and offset to tile origin
    pp_point_t last = path->points[path->count - 1];
    if (pp_transform_) last = pp_point_transform(&last, pp_transform_);
    last.x *= aa_scale;
    last.y *= aa_scale;
    last = pp_point_sub(&last, &tile_origin);

    for (int i = 0; i < path->count; i++)
    {
        pp_point_t next = path->points[i];
        if (pp_transform_) next = pp_point_transform(&next, pp_transform_);
        next.x *= aa_scale;
        next.y *= aa_scale;
        next = pp_point_sub(&next, &tile_origin);
        add_line_segment_to_nodes(last, next, tb);
        last = next;
    }
}

int compare_nodes(const void* a, const void* b)
{
    return *((int*)a) - *((int*)b);
}

pp_rect_t render_nodes(__attribute__((unused))pp_rect_t* tb)
{
    pp_rect_t rb = {PP_TILE_BUFFER_SIZE << pp_antialias_, 0, 0, 0}; // render bounds
    int maxx = 0, maxy = -1;
    const int antialias_mask = (1 << pp_antialias_) - 1;
    debug("  + render tile %d, %d - %d, %d\n", tb->x, tb->y, tb->w, tb->h);

    for (int y = 0; y < (PP_TILE_BUFFER_SIZE << pp_antialias_); y++)
    {
        int32_t* pp_scanline_nodes = &pp_nodes[y * pp_max_nodes_per_scanline_ * 2];

        // debug("    : row %d node count %d\n", y, pp_node_counts[y]);

        if (pp_node_counts[y] == 0) continue; // no nodes on this raster line

        qsort(pp_scanline_nodes, pp_node_counts[y], sizeof(int), compare_nodes);

        unsigned char* row_data = &pp_tile_buffer[(y >> pp_antialias_) * PP_TILE_BUFFER_SIZE];

        bool rendered_any = false;

        rb.x = pp_min_(rb.x, *pp_scanline_nodes);
        for (uint32_t i = 0; i < pp_node_counts[y]; i += 2)
        {
            const int sx = *pp_scanline_nodes++;
            const int ex = *pp_scanline_nodes++;

            if (sx == ex)
            {
                // empty span, nothing to do
                continue;
            }

            // update render bounds
            rendered_any = true;

            if (pp_antialias_)
            {
                int ax = sx >> pp_antialias_;
                const int aex = ex >> pp_antialias_;

                if (ax == aex)
                {
                    row_data[ax] += ex - sx;
                    continue;
                }

                row_data[ax] += (1 << pp_antialias_) - (sx & antialias_mask);
                for (ax++; ax < aex; ax++)
                {
                    row_data[ax] += (1 << pp_antialias_);
                }

                // This might add 0 to the byte after the end of the row,
                // TODO check that's OK
                row_data[ax] += ex & antialias_mask;
            }
            else
            {
                for (int x = sx; x < ex; x++)
                {
                    row_data[x]++;
                }
            }
        }

        maxx = pp_max_(*(pp_scanline_nodes - 1) - 1, maxx);
        if (rendered_any)
        {
            maxy = y;
        }
        else if (y == rb.y)
        {
            ++rb.y;
        }
    }

    rb.w = (maxx >= rb.x) ? maxx + 1 - rb.x : 0;
    rb.h = (maxy >= rb.y) ? maxy + 1 - rb.y : 0;

    // shifting the width and height effectively "floors" the result which can
    // mean we lose a pixel off the right or bottom edge of the tile. by adding
    // either 1 (at x4) or 3 (at x16) we change that to a "ceil" instead ensuring
    // the full tile bounds are returned
    if (pp_antialias_)
    {
        const int max_x = rb.x + rb.w + (pp_antialias_ | 0b1);
        const int max_y = rb.y + rb.h + (pp_antialias_ | 0b1);

        rb.x >>= pp_antialias_;
        rb.y >>= pp_antialias_;
        rb.w = (max_x >> pp_antialias_) - rb.x;
        rb.h = (max_y >> pp_antialias_) - rb.y;
    }

    const uint8_t* p_alpha_map = pp_alpha_map_none_;
    if (pp_antialias_ == 1) p_alpha_map = pp_alpha_map_x4_;
    if (pp_antialias_ == 2) p_alpha_map = pp_alpha_map_x16_;
#if PP_SCALE_TO_ALPHA == 1
    for (int y = rb.y; y < rb.y + rb.h; y++)
    {
        unsigned char* row_data = &pp_tile_buffer[y * PP_TILE_BUFFER_SIZE + rb.x];
        for (int x = rb.x; x < rb.x + rb.w; x++)
        {
            *row_data = p_alpha_map[*row_data];
            row_data++;
        }
    }
#endif

    debug("    : rendered tile bounds %d, %d (%d x %d)\n", rb.x, rb.y, rb.w, rb.h);

    return rb;
}

void pp_render(pp_poly_t* polygon)
{
    debug("> draw polygon with %u contours\n", pp_poly_path_count(polygon));

    if (!polygon->paths) return;

    // determine extreme bounds
    pp_rect_t pb = pp_poly_bounds(polygon);

    if (pp_transform_)
    {
        pb = pp_rect_transform(&pb, pp_transform_);
    }

    debug("  - polygon bounds %d, %d (%d x %d)\n", pb.x, pb.y, pb.w, pb.h);
    debug("  - clip %d, %d (%d x %d)\n", _pp_clip.x, _pp_clip.y, _pp_clip.w, _pp_clip.h);

#ifdef USE_RP2040_INTERP
    interp_hw_save_t interp1_save;
    interp_save(interp1, &interp1_save);

    interp_config cfg = interp_default_config();
    interp_config_set_clamp(&cfg, true);
    interp_config_set_signed(&cfg, true);
    interp_set_config(interp1, 0, &cfg);
    interp1->base[0] = 0;
#endif

    // iterate over tiles
    debug("  - processing tiles\n");
    for (int32_t y = pb.y; y < pb.y + pb.h; y += PP_TILE_BUFFER_SIZE)
    {
        for (int32_t x = pb.x; x < pb.x + pb.w; x += PP_TILE_BUFFER_SIZE)
        {
            pp_rect_t tb = (pp_rect_t){.x = x, .y = y, .w = PP_TILE_BUFFER_SIZE, .h = PP_TILE_BUFFER_SIZE};
            tb = pp_rect_intersection(&tb, &_pp_clip);
            debug("    : %d, %d (%d x %d)\n", tb.x, tb.y, tb.w, tb.h);

            // if no intersection then skip tile
            if (pp_rect_empty(&tb))
            {
                debug("    : empty when clipped, skipping\n");
                continue;
            }

            // clear existing tile data and nodes
            memset(pp_node_counts, 0, PP_TILE_BUFFER_SIZE * 4 * sizeof(uint32_t));
            memset(pp_tile_buffer, 0, sizeof(pp_tile_buffer));

            // build the nodes for each pp_path_t
            pp_path_t* path = polygon->paths;
            if (!path) return;
            do
            {
                debug("    : build nodes for path (%d points)\n", path->count);
                build_nodes(path, &tb);
                path = path->next;
            }
            while (path);

            debug("    : render the tile\n");
            // render the tile

            pp_rect_t rb = render_nodes(&tb);
            tb.x += rb.x;
            tb.y += rb.y;
            tb.w = rb.w;
            tb.h = rb.h;

            if (pp_rect_empty(&tb))
            {
                debug("    : empty after rendering, skipping\n");
                continue;
            }

            pp_tile_t tile = {
                .x = tb.x, .y = tb.y, .w = tb.w, .h = tb.h,
                .stride = PP_TILE_BUFFER_SIZE,
                .data = pp_tile_buffer + rb.x + (PP_TILE_BUFFER_SIZE * rb.y)
            };

            pp_tile_callback_(&tile);
        }
    }

#ifdef USE_RP2040_INTERP
    interp_restore(interp1, &interp1_save);
#endif
}

#endif // PP_IMPLEMENTATION

#endif // PP_INCLUDE_H
