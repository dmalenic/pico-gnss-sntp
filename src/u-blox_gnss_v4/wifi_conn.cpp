/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "wifi_conn.hpp"

#include "lwip/netif.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#include <cstdio>
#include <cstring>

namespace wifi_conn
{
    bool initialize()
    {
        if (cyw43_arch_init())
            panic("{ fatal: \"Wi-Fi init failed\" }\n");

        // The onboard LED is connected to the CYW43 chip and is available after initialization.
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
        return true;
    }

    bool connect(const int n_attempts)
    {
        cyw43_arch_enable_sta_mode();
        if (strlen(reinterpret_cast<const char*>(WIFI_SSID)) == 0)
            panic("{ fatal: \"Wi-Fi SSID is not defined\" }");
        if (strlen(reinterpret_cast<const char*>(WIFI_PASSWORD)) == 0)
            panic("{ fatal: \"Wi-Fi Password is not defined\" }");

        for (int attempt = 0; attempt < n_attempts; ++attempt)
        {
            printf("{ info: \"Connecting to Wi-Fi with SSID %s\" }\n", WIFI_SSID);
            if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK, 30000))
            {
                printf("{ info: \"Failed to connect to Wi-Fi with SSID %s\" }\n", WIFI_SSID);
                continue;
            }

            const auto* ip_address = reinterpret_cast<const uint8_t*>(&(netif_default->ip_addr.addr));
            printf("{ info: { IP_address: \"%u.%u.%u.%u\" } }\n", static_cast<unsigned>(ip_address[0]),
                   static_cast<unsigned>(ip_address[1]), static_cast<unsigned>(ip_address[2]),
                   static_cast<unsigned>(ip_address[3]));
            return true;
        }

        return false;
    }
}