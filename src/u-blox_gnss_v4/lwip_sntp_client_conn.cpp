/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_sntp_client_conn.hpp"
#include "lwip_dhcp_timezone.hpp"

#include "hardware/timer.h"
#include "pico/cyw43_arch.h"
#include "pico/critical_section.h"
#include "pico/stdlib.h"
#include "lwip/apps/sntp.h"

#include <cstdio>
#include <cstring>

static critical_section_t system_time_critical_section;
static uint64_t system_time_utc_anchor_us;
static uint64_t system_time_monotonic_anchor_us;
static bool system_time_is_initialised;
static constexpr char ntp_fallback_server[] = "pool.ntp.org";


namespace lwip_sntp_cli
{
#if defined (CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    namespace
    {
        bool wifi_init_all(int n_attempts);
    }

    bool lwip_conn_init()
    {
        lwip_dhcp_timezone::reset();
        const bool rv = wifi_init_all(5);
        return rv;
    }

    void lwip_sntp_client_start()
    {
        // initialise the lwIP/SNTP application
        cyw43_arch_lwip_begin();
        sntp_setoperatingmode(SNTP_OPMODE_POLL); // lwIP/SNTP also accepts SNTP_OPMODE_LISTENONLY
        sntp_init();
        cyw43_arch_lwip_end();
    }

    std::string timezone_string()
    {
        cyw43_arch_lwip_begin();
        const std::string timezone = lwip_dhcp_timezone::get();
        cyw43_arch_lwip_end();
        return timezone;
    }

    bool get_time_utc(uint64_t* seconds_ptr, uint32_t* microseconds_ptr)
    {
        if (seconds_ptr == nullptr || microseconds_ptr == nullptr)
            return false;

        critical_section_enter_blocking(&system_time_critical_section);
        if (!system_time_is_initialised)
        {
            critical_section_exit(&system_time_critical_section);
            return false;
        }

        const uint64_t monotonic_now_us = time_us_64();
        if (monotonic_now_us < system_time_monotonic_anchor_us)
        {
            critical_section_exit(&system_time_critical_section);
            return false;
        }

        const uint64_t current_utc_us = system_time_utc_anchor_us +
            (monotonic_now_us - system_time_monotonic_anchor_us);
        *seconds_ptr = current_utc_us / 1000000;
        *microseconds_ptr = static_cast<uint32_t>(current_utc_us % 1000000);
        critical_section_exit(&system_time_critical_section);
        return true;
    }

    namespace
    {
        bool wifi_init_all(const int n_attempts)
        {
            critical_section_init(&system_time_critical_section);
            system_time_utc_anchor_us = 0;
            system_time_monotonic_anchor_us = 0;
            system_time_is_initialised = false;

            // Initialise the Wi-Fi chip
            if (cyw43_arch_init())
            {
                panic("{ fatal: \"Wi-Fi init failed\" }\n");
            }

            // Enable DHCP-provided NTP servers before the first DHCP lease is processed.
            cyw43_arch_lwip_begin();
            sntp_setservername(0, ntp_fallback_server);
            sntp_servermode_dhcp(1);
            cyw43_arch_lwip_end();

            // on Pico-W the on-board LED is wired to the CYW43 chip, not to an RP2040 GPIO,
            // so it can only be driven after cyw43_arch_init() (called in wifi_init_all())
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);

            // Enable Wi-Fi station mode
            cyw43_arch_enable_sta_mode();
            if (strlen(reinterpret_cast<const char*>(WIFI_SSID)) == 0)
            {
                panic("{ fatal: \"Wi-Fi SSID is not defined\" }");
            }
            if (strlen(reinterpret_cast<const char*>(WIFI_PASSWORD)) == 0)
            {
                panic("{ fatal: \"Wi-Fi Password is not defined\" }");
            }
            for (int i = 0; i < n_attempts; ++i)
            {
                printf("{ event: \"Connecting to Wi-Fi with SSID %s\" }\n", WIFI_SSID);
                if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK, 30000))
                {
                    printf("{ event: \"Failed to connect to Wi-Fi with SSID %s\" }\n", WIFI_SSID);
                }
                else
                {
                    // display the ip address in a human-readable form
                    const auto* ip_address = reinterpret_cast<uint8_t*>(&(netif_default->ip_addr.addr));
                    printf("{ IP_address: \"%d.%d.%d.%d\" }\n", ip_address[0], ip_address[1], ip_address[2],
                           ip_address[3]);
                    return true;
                }
            }

            return false;
        }
    }
#endif
}

#if defined __cplusplus
extern "C" {
#endif

// callback for lwIP/SNTP to set the UTC system time
void sntp_set_system_time_us(const uint32_t sec, const uint32_t us)
{
    critical_section_enter_blocking(&system_time_critical_section);
    system_time_utc_anchor_us = static_cast<uint64_t>(sec) * 1000000 + us;
    system_time_monotonic_anchor_us = time_us_64();
    system_time_is_initialised = true;
    critical_section_exit(&system_time_critical_section);
    puts("-> synchronised system time from NTP");
}


// callback for lwIP/SNTP to read system time (UTC)
void sntp_get_system_time_us(uint32_t* sec_ptr, uint32_t* us_ptr)
{
    if (sec_ptr == nullptr || us_ptr == nullptr)
        return;

    uint64_t seconds = 0;
    uint32_t microseconds = 0;
    if (lwip_sntp_cli::get_time_utc(&seconds, &microseconds))
    {
        *sec_ptr = static_cast<uint32_t>(seconds);
        *us_ptr = microseconds;
    }
    else
    {
        *sec_ptr = 0;
        *us_ptr = 0;
    }
}


#if defined __cplusplus
}
#endif