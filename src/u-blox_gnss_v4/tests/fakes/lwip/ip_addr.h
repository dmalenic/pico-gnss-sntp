/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>

using u8_t = uint8_t;
using u16_t = uint16_t;
using err_t = int;

struct ip4_addr_t
{
    uint8_t bytes[4]{};
};

struct ip_addr_t
{
    ip4_addr_t addr{};
};

#define IP_IS_V4(address) (true)
#define ip_2_ip4(address) (&((address)->addr))
#define ip4_addr1(address) ((address)->bytes[0])
#define ip4_addr2(address) ((address)->bytes[1])
#define ip4_addr3(address) ((address)->bytes[2])
#define ip4_addr4(address) ((address)->bytes[3])

#define IPADDR_STRLEN_MAX 16
bool ip_addr_isany(const ip_addr_t* address);
char* ipaddr_ntoa_r(const ip_addr_t* address, char* buffer, int bufferLength);