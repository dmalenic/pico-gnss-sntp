/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../callendar.hpp"
#include "../lwip_sntp_client_conn.hpp"

#include "hardware/timer.h"
#include "lwip/apps/sntp.h"
#include "lwip/netif.h"
#include "pico/critical_section.h"

#include <cassert>
#include <cstdint>
#include <string>
#include <vector>

extern "C" void sntp_set_system_time_us(uint32_t seconds, uint32_t microseconds);
extern "C" void sntp_get_system_time_us(uint32_t * seconds, uint32_t * microseconds);

namespace
{
    uint64_t fakeMonotonicUs = 0;
    struct netif fakeNetif{};
    std::vector<std::string> callOrder;
    std::string fallbackServer;

    void testCalendarConversion()
    {
        callendar::Timestamp timestamp{};
        assert(callendar::timestampFromUnixTime(1704067200, 123456, &timestamp));
        assert(timestamp.year == 2024 && timestamp.month == 1 && timestamp.day == 1);
        assert(timestamp.hour == 0 && timestamp.minute == 0 && timestamp.second == 0);
        assert(timestamp.nanosecond == 123456000);
        assert(timestamp.valid == (callendar::VALID_DATE | callendar::VALID_TIME |
            callendar::VALID_FULLY_RESOLVED));

        assert(!callendar::timestampFromUnixTime(1704067200, 1000000, &timestamp));
        assert(!callendar::timestampFromUnixTime(0, 0, &timestamp));
        assert(!callendar::timestampFromUnixTime(UINT64_MAX, 0, &timestamp));
        assert(!callendar::timestampFromUnixTime(1704067200, 0, nullptr));
    }

    void testSntpClockCallbacks()
    {
        assert(lwip_sntp_cli::lwip_conn_init());

        uint64_t seconds = 0;
        uint32_t microseconds = 0;
        assert(!lwip_sntp_cli::get_time_utc(&seconds, &microseconds));
        uint32_t callbackSeconds = 1;
        uint32_t callbackMicroseconds = 1;
        sntp_get_system_time_us(&callbackSeconds, &callbackMicroseconds);
        assert(callbackSeconds == 0 && callbackMicroseconds == 0);

        fakeMonotonicUs = 5000000;
        sntp_set_system_time_us(1704067200, 123456);
        assert(lwip_sntp_cli::get_time_utc(&seconds, &microseconds));
        assert(seconds == 1704067200 && microseconds == 123456);
        sntp_get_system_time_us(&callbackSeconds, &callbackMicroseconds);
        assert(callbackSeconds == 1704067200 && callbackMicroseconds == 123456);

        fakeMonotonicUs += 1600765;
        assert(lwip_sntp_cli::get_time_utc(&seconds, &microseconds));
        assert(seconds == 1704067201 && microseconds == 724221);
        sntp_get_system_time_us(&callbackSeconds, &callbackMicroseconds);
        assert(callbackSeconds == 1704067201 && callbackMicroseconds == 724221);

        sntp_set_system_time_us(1704153600, 900000);
        fakeMonotonicUs += 250000;
        assert(lwip_sntp_cli::get_time_utc(&seconds, &microseconds));
        assert(seconds == 1704153601 && microseconds == 150000);
    }

    void testDhcpNtpFallbackOrdering()
    {
        assert(callOrder.size() == 6);
        assert(callOrder[0] == "cyw43-init");
        assert(callOrder[1] == "led-off");
        assert(callOrder[2] == "fallback-server");
        assert(callOrder[3] == "dhcp-ntp-enabled");
        assert(callOrder[4] == "station-mode");
        assert(callOrder[5] == "wifi-connect");
        assert(fallbackServer == "pool.ntp.org");

        callOrder.clear();
        lwip_sntp_cli::lwip_sntp_client_start();
        assert(callOrder.size() == 2);
        assert(callOrder[0] == "poll-mode");
        assert(callOrder[1] == "sntp-init");
    }
}

netif* netif_default = &fakeNetif;

uint64_t time_us_64()
{
    return fakeMonotonicUs;
}

void critical_section_init(critical_section_t* section)
{
    section->initialized = true;
}

void critical_section_enter_blocking(critical_section_t* section)
{
    assert(section->initialized);
}

void critical_section_exit(critical_section_t* section)
{
    assert(section->initialized);
}

int cyw43_arch_init()
{
    callOrder.emplace_back("cyw43-init");
    return 0;
}

void cyw43_arch_lwip_begin()
{
}

void cyw43_arch_lwip_end()
{
}

void cyw43_arch_gpio_put(int, bool)
{
    callOrder.emplace_back("led-off");
}

void cyw43_arch_enable_sta_mode()
{
    callOrder.emplace_back("station-mode");
}

int cyw43_arch_wifi_connect_timeout_ms(const char*, const char*, uint32_t, uint32_t)
{
    callOrder.emplace_back("wifi-connect");
    return 0;
}

void sntp_setservername(uint8_t index, const char* server)
{
    assert(index == 0);
    fallbackServer = server;
    callOrder.emplace_back("fallback-server");
}

void sntp_servermode_dhcp(int enabled)
{
    assert(enabled == 1);
    callOrder.emplace_back("dhcp-ntp-enabled");
}

void sntp_setoperatingmode(uint8_t mode)
{
    assert(mode == SNTP_OPMODE_POLL);
    callOrder.emplace_back("poll-mode");
}

void sntp_init()
{
    callOrder.emplace_back("sntp-init");
}

void panic(const char*, ...)
{
    assert(false);
}

namespace lwip_dhcp_timezone
{
    void reset()
    {
    }

    std::string get() { return "UTC0"; }
}

int main()
{
    testCalendarConversion();
    testSntpClockCallbacks();
    testDhcpNtpFallbackOrdering();
}