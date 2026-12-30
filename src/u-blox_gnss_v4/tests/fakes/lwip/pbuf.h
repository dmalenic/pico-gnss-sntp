/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "lwip/dhcp.h"

#include <cstring>

struct pbuf
{
    pbuf* next = nullptr;
    void* payload = nullptr;
    u16_t tot_len = 0;
    u16_t len = 0;
};

extern "C" u16_t pbuf_copy_partial(const struct pbuf* pbuf, void* dataptr, u16_t length, u16_t offset);