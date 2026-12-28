/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>

struct netif
{
    struct
    {
        uint32_t addr;
    } ip_addr;
};

extern netif* netif_default;