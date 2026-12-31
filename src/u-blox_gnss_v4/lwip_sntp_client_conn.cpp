/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_sntp_client_conn.hpp"
#include "lwip_dhcp_timezone.hpp"
#include "wifi_conn.hpp"

#include "hardware/timer.h"
#include "pico/cyw43_arch.h"
#include "pico/critical_section.h"
#include "lwip/apps/sntp.h"
#include "lwip/ip_addr.h"

#include <cstdio>

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
namespace
{
    constexpr char ntp_fallback_server[] = "pool.ntp.org";
    uint32_t system_time_update_count = 0;
    std::string last_logged_server_address;

    bool get_configured_server_address(std::string* address)
    {
        if (address == nullptr)
            return false;

        char buffer[IPADDR_STRLEN_MAX]{};
        bool available = false;
        cyw43_arch_lwip_begin();
        const ip_addr_t* server = sntp_getserver(0);
        if (server != nullptr && !ip_addr_isany(server) &&
            ipaddr_ntoa_r(server, buffer, sizeof(buffer)) != nullptr)
            available = true;
        cyw43_arch_lwip_end();

        if (available)
            *address = buffer;
        return available;
    }
}
#endif

static critical_section_t system_time_critical_section;
static uint64_t system_time_utc_anchor_us;
static uint64_t system_time_monotonic_anchor_us;
static bool system_time_is_initialised;


namespace lwip_sntp_cli
{
#if defined (CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    bool lwip_conn_init()
    {
        critical_section_init(&system_time_critical_section);
        system_time_utc_anchor_us = 0;
        system_time_monotonic_anchor_us = 0;
        system_time_is_initialised = false;
        system_time_update_count = 0;
        lwip_dhcp_timezone::reset();

        if (!wifi_conn::initialize())
            return false;

        // Configure the fallback and enable DHCP NTP servers before the first lease is processed.
        cyw43_arch_lwip_begin();
        sntp_setservername(0, ntp_fallback_server);
        sntp_servermode_dhcp(1);
        cyw43_arch_lwip_end();

        return wifi_conn::connect(5);
    }

    void lwip_sntp_client_start()
    {
        last_logged_server_address.clear();

        cyw43_arch_lwip_begin();
        sntp_setoperatingmode(SNTP_OPMODE_POLL); // lwIP/SNTP also accepts SNTP_OPMODE_LISTENONLY
        sntp_init();
        cyw43_arch_lwip_end();

        std::string serverAddress;
        if (get_configured_server_address(&serverAddress))
        {
            last_logged_server_address = serverAddress;
            printf("{ info: { SNTP_server_IP_address: \"%s\" } }\n", serverAddress.c_str());
        }
        else
            printf("{ info: \"SNTP server IP address is not available yet (DNS/DHCP pending).\" }\n");
    }

    void log_server_address_if_changed()
    {
        std::string serverAddress;
        if (!get_configured_server_address(&serverAddress) || serverAddress == last_logged_server_address)
            return;

        last_logged_server_address = serverAddress;
        printf("{ info: { SNTP_server_IP_address: \"%s\" } }\n", serverAddress.c_str());
    }

    std::string server_address()
    {
        std::string address;
        get_configured_server_address(&address);
        return address;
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

    uint32_t time_update_count()
    {
        return system_time_update_count;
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
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    ++system_time_update_count;
#endif
    critical_section_exit(&system_time_critical_section);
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