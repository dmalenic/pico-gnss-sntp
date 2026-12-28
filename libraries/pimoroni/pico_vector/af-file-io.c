/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "af-file-io.h"
#include "string.h"
#include <stdint.h>

static size_t ptr = 0;

void* fileio_open(__attribute__((unused))const char* filename)
{
    ptr = 0;
    return NULL;
}

void fileio_close(__attribute__((unused))void* fhandle)
{
    ptr = 0;
}

size_t fileio_read(const void* fhandle, void* buf, const size_t len)
{
    memcpy(buf, fhandle + ptr, len);
    ptr += len;
    return len;
}

int fileio_getc(const void* fhandle)
{
    const uint8_t* f = fhandle;
    const int c = f[ptr];
    ptr += 1;
    return c;
}

size_t fileio_tell(__attribute__((unused))void* fhandle)
{
    return ptr;
}

size_t fileio_seek(__attribute__((unused))void* fhandle, const size_t pos)
{
    ptr = pos;
    return ptr;
}
