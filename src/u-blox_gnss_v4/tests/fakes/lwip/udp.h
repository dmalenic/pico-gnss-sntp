/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"

constexpr err_t ERR_OK = 0;
constexpr err_t ERR_MEM = -1;

struct udp_pcb;
using udp_recv_fn = void (*)(void*, udp_pcb*, pbuf*, const ip_addr_t*, u16_t);

struct udp_pcb
{
    u16_t local_port = 0;
    udp_recv_fn recv = nullptr;
    void* recv_arg = nullptr;
};