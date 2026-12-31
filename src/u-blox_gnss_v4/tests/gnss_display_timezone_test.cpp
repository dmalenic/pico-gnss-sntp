/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../gnss_display.hpp"
#include "../lwip_dhcp_timezone.hpp"
#include "../lwip_dhcp_timezone_hooks.h"
#include "display_fakes/pico_graphics.hpp"
#include "lwip/prot/dhcp.h"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace
{
    using namespace pimoroni;

    constexpr int timezoneY = gnss_display::DATE_TOP + gnss_display::DATE_HEIGHT;

    gnss_navpvt::Timestamp timestamp(const uint16_t year, const uint8_t month, const uint8_t day,
                                     const uint8_t hour, const uint8_t minute, const uint8_t second)
    {
        return {
            year, month, day, hour, minute, second, 0,
            static_cast<uint8_t>(gnss_navpvt::VALID_DATE | gnss_navpvt::VALID_TIME |
                gnss_navpvt::VALID_FULLY_RESOLVED),
            gnss_navpvt::FIX_TYPE_TIME_ONLY
        };
    }

    void parseDhcpTimezone(const std::string& value)
    {
        std::vector<char> bytes(value.begin(), value.end());
        struct pbuf packet{};
        packet.payload = bytes.data();
        packet.len = static_cast<u16_t>(bytes.size());
        packet.tot_len = packet.len;
        gnss_dhcp_timezone_parse_option(nullptr, nullptr, DHCP_STATE_REQUESTING, nullptr, DHCP_ACK,
                                        100, static_cast<u8_t>(bytes.size()), &packet, 0);
    }

    const TextCall& timezoneLabel()
    {
        const auto label = std::find_if(fake_text_calls.begin(), fake_text_calls.end(), [](const TextCall& call)
        {
            return call.text.rfind("TZ: ", 0) == 0;
        });
        assert(label != fake_text_calls.end());
        return *label;
    }

    void updateDisplay(const gnss_navpvt::Timestamp& time)
    {
        fake_text_calls.clear();
        gnss_display::update({}, time);
        const TextCall& label = timezoneLabel();
        assert(label.point.x == gnss_display::ISO_DATE_LEFT);
        assert(label.point.y == timezoneY);
        assert(label.point.y + 16 <= gnss_display::CLOCK_TOP);
        assert(label.point.y + 16 <= gnss_display::DISPLAY_HEIGHT);
    }

    void testFallbackAndDhcpTimezone()
    {
        lwip_dhcp_timezone::reset();
        updateDisplay(timestamp(2024, 1, 1, 12, 0, 0));
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        assert(timezoneLabel().text == "TZ: CET");
#else
        assert(timezoneLabel().text == "TZ: CET");
#endif

        parseDhcpTimezone("EST5EDT,M3.2.0,M11.1.0");
        updateDisplay(timestamp(2024, 1, 1, 12, 0, 0));
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        assert(timezoneLabel().text == "TZ: EST");
#else
        assert(timezoneLabel().text == "TZ: CET");
#endif

        parseDhcpTimezone("UTC0");
        updateDisplay(timestamp(2024, 1, 1, 12, 0, 0));
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        assert(timezoneLabel().text == "TZ: UTC");
#else
        assert(timezoneLabel().text == "TZ: CET");
#endif
    }

    void testMalformedOptionAndDaylightTransition()
    {
        lwip_dhcp_timezone::reset();
        parseDhcpTimezone("not-a-timezone");
        updateDisplay(timestamp(2024, 1, 1, 12, 0, 0));
        assert(timezoneLabel().text == "TZ: CET");

        parseDhcpTimezone("EST5EDT,M3.2.0,M11.1.0");
        updateDisplay(timestamp(2024, 3, 10, 6, 59, 59));
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        assert(timezoneLabel().text == "TZ: EST");
#else
        assert(timezoneLabel().text == "TZ: CET");
#endif

        updateDisplay(timestamp(2024, 3, 10, 7, 0, 0));
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        assert(timezoneLabel().text == "TZ: EDT");
#else
        assert(timezoneLabel().text == "TZ: CET");
#endif
    }
}

extern "C" u16_t pbuf_copy_partial(const struct pbuf* packet, void* destination, const u16_t length,
                                   const u16_t offset)
{
    if (packet == nullptr || offset >= packet->tot_len)
        return 0;
    const u16_t bytesToCopy = std::min<u16_t>(length, static_cast<u16_t>(packet->tot_len - offset));
    std::memcpy(destination, static_cast<const char*>(packet->payload) + offset, bytesToCopy);
    return bytesToCopy;
}

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
namespace lwip_sntp_cli
{
    std::string timezone_string()
    {
        return lwip_dhcp_timezone::get();
    }
}
#endif

int main()
{
    testFallbackAndDhcpTimezone();
    testMalformedOptionAndDaylightTransition();
}