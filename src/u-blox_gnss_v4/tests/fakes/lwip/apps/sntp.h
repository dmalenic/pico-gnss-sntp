/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>

#include "lwip/ip_addr.h"

constexpr uint8_t SNTP_OPMODE_POLL = 0;
constexpr uint16_t SNTP_PORT = 123;

void sntp_setservername(uint8_t index, const char* server);
const ip_addr_t* sntp_getserver(uint8_t index);
void sntp_servermode_dhcp(int enabled);
void sntp_setoperatingmode(uint8_t mode);
void sntp_init();