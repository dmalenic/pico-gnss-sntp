#include "../gnss_display_format.hpp"
#include "../lwip_dhcp_timezone.hpp"
#include "../lwip_dhcp_timezone_hooks.h"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstring>
#include <string>
#include <tuple>
#include <vector>

namespace
{
    struct PbufChain
    {
        explicit PbufChain(const std::vector<u8_t>& bytes, const size_t split)
            : firstBytes(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(split)),
              secondBytes(bytes.begin() + static_cast<std::ptrdiff_t>(split), bytes.end())
        {
            first.payload = firstBytes.data();
            first.len = static_cast<u16_t>(firstBytes.size());
            first.tot_len = static_cast<u16_t>(bytes.size());
            first.next = secondBytes.empty() ? nullptr : &second;
            if (!secondBytes.empty())
            {
                second.payload = secondBytes.data();
                second.len = static_cast<u16_t>(secondBytes.size());
                second.tot_len = second.len;
                second.next = nullptr;
            }
        }

        std::vector<u8_t> firstBytes;
        std::vector<u8_t> secondBytes;
        struct pbuf first{};
        struct pbuf second{};
    };

    std::vector<u8_t> timezoneOption(const std::string& timezone, const bool typeBefore,
                                     const u8_t messageType)
    {
        std::vector<u8_t> bytes;
        if (typeBefore)
            bytes.insert(bytes.end(), {DHCP_OPTION_MESSAGE_TYPE, DHCP_OPTION_MESSAGE_TYPE_LEN, messageType});

        bytes.push_back(100);
        bytes.push_back(static_cast<u8_t>(timezone.size()));
        bytes.insert(bytes.end(), timezone.begin(), timezone.end());

        if (!typeBefore)
            bytes.insert(bytes.end(), {DHCP_OPTION_MESSAGE_TYPE, DHCP_OPTION_MESSAGE_TYPE_LEN, messageType});
        bytes.push_back(DHCP_OPTION_END);
        return bytes;
    }

    void submitTimezoneOption(const std::string& timezone, const bool typeBefore, const u8_t messageType,
                              const u8_t state, const size_t split)
    {
        const std::vector<u8_t> bytes = timezoneOption(timezone, typeBefore, messageType);
        const size_t valueOffset = typeBefore ? 5 : 2;
        PbufChain pbuf(bytes, split);
        gnss_dhcp_timezone_parse_option(nullptr, nullptr, state, nullptr,
                                        typeBefore ? messageType : 0, 100,
                                        static_cast<u8_t>(timezone.size()), &pbuf.first,
                                        static_cast<u16_t>(valueOffset));
    }

    void testTimezoneOptionAfterMessageType()
    {
        lwip_dhcp_timezone::reset();
        const std::string eastern = "EST5EDT,M3.2.0,M11.1.0";
        submitTimezoneOption(eastern, true, DHCP_ACK, DHCP_STATE_REQUESTING, 8);
        assert(lwip_dhcp_timezone::get() == eastern);
    }

    void testTimezoneOptionBeforeMessageTypeAcrossPbufs()
    {
        lwip_dhcp_timezone::reset();
        const std::string timezone = "UTC0";
        const size_t split = 2 + timezone.size() / 2;
        submitTimezoneOption(timezone, false, DHCP_ACK, DHCP_STATE_REQUESTING, split);
        assert(lwip_dhcp_timezone::get() == timezone);
    }

    void testNonAckAndUnexpectedStateAreIgnored()
    {
        lwip_dhcp_timezone::reset();
        submitTimezoneOption("UTC0", true, DHCP_OFFER, DHCP_STATE_REQUESTING, 4);
        assert(lwip_dhcp_timezone::get() == gnss_navpvt::TZ_STRING);

        submitTimezoneOption("UTC0", true, DHCP_ACK, DHCP_STATE_SELECTING, 4);
        assert(lwip_dhcp_timezone::get() == gnss_navpvt::TZ_STRING);
    }

    void testMalformedTimezoneFallsBackAndResetClearsCache()
    {
        lwip_dhcp_timezone::reset();
        submitTimezoneOption("not-a-timezone", true, DHCP_ACK, DHCP_STATE_REQUESTING, 6);
        assert(lwip_dhcp_timezone::get() == gnss_navpvt::TZ_STRING);

        submitTimezoneOption("EST5", true, DHCP_ACK, DHCP_STATE_REQUESTING, 4);
        assert(lwip_dhcp_timezone::get() == "EST5");
        lwip_dhcp_timezone::reset();
        assert(lwip_dhcp_timezone::get() == gnss_navpvt::TZ_STRING);
    }

    void testDateAndClockUseTheSameTimezoneSnapshot()
    {
        constexpr gnss_navpvt::Timestamp timestamp{
            2024, 1, 1, 0, 0, 0, 0,
            static_cast<uint8_t>(gnss_navpvt::VALID_DATE | gnss_navpvt::VALID_TIME |
                                 gnss_navpvt::VALID_FULLY_RESOLVED),
            gnss_navpvt::FIX_TYPE_TIME_ONLY
        };
        const std::string timezone = "EST5";
        const std::string clock = gnss_display::formatClock(timestamp, timezone.c_str());
        const auto [dateTime, abbreviation] =
            gnss_display::formatIso8601andTimezoneName(timestamp, timezone.c_str());
        assert(clock == "19:00:00");
        assert(dateTime.find("2023-12-31T19:00:00.000-05:00") != std::string::npos);
        assert(abbreviation == "TZ: EST");
    }
}

namespace gnss_navpvt
{
    const char TZ_STRING[] = "CET-1CEST,M3.5.0,M10.5.0/3";

    bool isValidTimezoneString(const char* timezone)
    {
        return timezone != nullptr &&
            (std::strcmp(timezone, "UTC0") == 0 || std::strcmp(timezone, "EST5") == 0 ||
             std::strcmp(timezone, "EST5EDT,M3.2.0,M11.1.0") == 0);
    }

    NormalizedTimestamp normalizeTimestamp(const Timestamp& timestamp, const char* timezone)
    {
        if (std::strcmp(timezone, "EST5") == 0)
            return {2023, 12, 31, 19, 0, 0, 0, -18000, "EST", "", "EST", DayOfWeek::Sunday};
        return {timestamp.year, timestamp.month, timestamp.day, timestamp.hour, timestamp.minute,
                timestamp.second, 0, 0, "UTC", "", "UTC", DayOfWeek::Monday};
    }
}

extern "C" u16_t pbuf_copy_partial(const struct pbuf* pbuf, void* dataptr, const u16_t length,
                                   const u16_t offset)
{
    auto* destination = static_cast<u8_t*>(dataptr);
    const struct pbuf* current = pbuf;
    u16_t currentOffset = offset;
    u16_t copied = 0;

    while (current != nullptr && currentOffset >= current->len)
    {
        currentOffset = static_cast<u16_t>(currentOffset - current->len);
        current = current->next;
    }
    while (current != nullptr && copied < length)
    {
        const u16_t available = static_cast<u16_t>(current->len - currentOffset);
        const u16_t amount = std::min<u16_t>(available, static_cast<u16_t>(length - copied));
        std::memcpy(destination + copied, static_cast<const u8_t*>(current->payload) + currentOffset, amount);
        copied = static_cast<u16_t>(copied + amount);
        currentOffset = 0;
        current = current->next;
    }
    return copied;
}

int main()
{
    testTimezoneOptionAfterMessageType();
    testTimezoneOptionBeforeMessageTypeAcrossPbufs();
    testNonAckAndUnexpectedStateAreIgnored();
    testMalformedTimezoneFallsBackAndResetClearsCache();
    testDateAndClockUseTheSameTimezoneSnapshot();
}