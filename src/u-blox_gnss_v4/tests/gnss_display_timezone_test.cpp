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

    const TextCall* textAtY(const int y, const std::string& text)
    {
        const auto call = std::find_if(fake_text_calls.begin(), fake_text_calls.end(), [y, &text](const TextCall& item)
        {
            return item.point.y == y && item.text == text;
        });
        return call == fake_text_calls.end() ? nullptr : &*call;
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

    void updateSntpDisplay(const gnss_navpvt::Timestamp& time, const bool timestamp_valid,
                           const std::string& server_address)
    {
        fake_text_calls.clear();
        gnss_display::update_sntp_client(time, timestamp_valid, server_address);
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

    void testSntpClientAddressDisplay()
    {
        const int serverRow = gnss_display::POSITION_TOP + gnss_display::POSITION_LINE_HEIGHT;
        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), false, "");
        const TextCall* pending = textAtY(serverRow, "NTP pending");
        assert(pending != nullptr);
        assert(std::none_of(fake_text_calls.begin(), fake_text_calls.end(), [](const TextCall& call)
        {
            return call.text.rfind("TZ: ", 0) == 0;
        }));

        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), false, "192.0.2.123");
        assert(textAtY(serverRow, "NTP 192.0.2.123") != nullptr);
        assert(std::none_of(fake_text_calls.begin(), fake_text_calls.end(), [](const TextCall& call)
        {
            return call.text.rfind("TZ: ", 0) == 0;
        }));

        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), false, "");
        assert(textAtY(serverRow, "NTP pending") != nullptr);

        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), true, "192.0.2.123");
        assert(textAtY(serverRow, "NTP 192.0.2.123") != nullptr);
        assert(std::any_of(fake_text_calls.begin(), fake_text_calls.end(), [](const TextCall& call)
        {
            return call.text.rfind("TZ: ", 0) == 0;
        }));

        constexpr char longestAddress[] = "255.255.255.255";
        const std::string longestLabel = std::string("NTP ") + longestAddress;
        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), true, longestAddress);
        const TextCall* longest = textAtY(serverRow, longestLabel);
        assert(longest != nullptr);
        const int longestTextWidth = static_cast<int>(longestLabel.size()) * 16;
        assert(longest->point.x >= 0);
        assert(longest->point.x + longestTextWidth <= gnss_display::DISPLAY_WIDTH);

        const gnss_navpvt::Position position{.longitude = -1224194000, .latitude = 377749000,
            .altitude = 1200, .accuracy = 100, .valid = true};
        const auto longitude = gnss_display::formatLongitude(position.longitude);
        fake_text_calls.clear();
        gnss_display::update(position, timestamp(2024, 1, 1, 12, 0, 0));
        assert(textAtY(serverRow, longitude) != nullptr);
        assert(textAtY(serverRow, longestLabel) == nullptr);

        updateSntpDisplay(timestamp(2024, 1, 1, 12, 0, 0), true, "198.51.100.8");
        assert(textAtY(serverRow, "NTP 198.51.100.8") != nullptr);
        assert(textAtY(serverRow, longitude) == nullptr);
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
    testSntpClientAddressDisplay();
}