/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "lwip/netif.h"

#include <cstdint>

constexpr int CYW43_WL_GPIO_LED_PIN = 0;
constexpr uint32_t CYW43_AUTH_WPA2_AES_PSK = 0;

int cyw43_arch_init();
void cyw43_arch_lwip_begin();
void cyw43_arch_lwip_end();
void cyw43_arch_gpio_put(int pin, bool value);
void cyw43_arch_enable_sta_mode();
int cyw43_arch_wifi_connect_timeout_ms(const char* ssid, const char* password, uint32_t auth,
                                       uint32_t timeoutMs);