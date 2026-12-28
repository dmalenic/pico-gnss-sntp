/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "af-memory.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

void* af_tracked_malloc(const size_t size)
{
    return malloc(size);
}

void* af_tracked_realloc(void* p, const size_t size)
{
    return realloc(p, size);
}

void af_tracked_free(void* p)
{
    free(p);
}

void* af_malloc(const size_t size)
{
    return malloc(size);
}

void* af_realloc(void* p, const size_t size)
{
    return realloc(p, size);
}

void af_free(void* p)
{
    free(p);
}

void af_debug(const char* fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int ret = printf(fmt, ap);
    va_end(ap);
    (void)ret;
}
