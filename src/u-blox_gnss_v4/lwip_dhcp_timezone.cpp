/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_dhcp_timezone.hpp"

#include "gnss_navpvt.hpp"
#include "lwip_dhcp_timezone_hooks.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace
{
    constexpr u8_t dhcpTimezoneOption = 100;
    constexpr size_t maximumTimezoneLength = 255;

    std::array<char, maximumTimezoneLength + 1> cachedTimezone{};
    bool hasCachedTimezone = false;

    bool isAckState(const u8_t state)
    {
        return state == DHCP_STATE_REQUESTING || state == DHCP_STATE_REBOOTING ||
            state == DHCP_STATE_RENEWING || state == DHCP_STATE_REBINDING;
    }

    bool readPbufByte(const pbuf* pbuf, const u32_t offset, u8_t& value)
    {
        if (pbuf == nullptr || offset >= pbuf->tot_len || offset > UINT16_MAX)
            return false;
        return pbuf_copy_partial(pbuf, &value, 1, static_cast<u16_t>(offset)) == 1;
    }

    bool ackMessageTypeFollows(const pbuf* pbuf, const u32_t startOffset)
    {
        if (pbuf == nullptr)
            return false;

        u32_t offset = startOffset;
        while (offset < pbuf->tot_len)
        {
            u8_t option = 0;
            if (!readPbufByte(pbuf, offset, option))
                return false;
            if (option == DHCP_OPTION_END)
                return false;
            if (option == DHCP_OPTION_PAD)
            {
                ++offset;
                continue;
            }

            u8_t optionLength = 0;
            if (!readPbufByte(pbuf, offset + 1, optionLength))
                return false;
            const u32_t valueOffset = offset + 2;
            const u32_t optionEnd = valueOffset + optionLength;
            if (optionEnd > pbuf->tot_len)
                return false;

            if (option == DHCP_OPTION_MESSAGE_TYPE)
            {
                u8_t messageType = 0;
                return optionLength == DHCP_OPTION_MESSAGE_TYPE_LEN &&
                    readPbufByte(pbuf, valueOffset, messageType) && messageType == DHCP_ACK;
            }
            offset = optionEnd;
        }
        return false;
    }
}

namespace lwip_dhcp_timezone
{
    void reset()
    {
        cachedTimezone[0] = '\0';
        hasCachedTimezone = false;
    }

    std::string get()
    {
        return hasCachedTimezone ? cachedTimezone.data() : gnss_navpvt::TZ_STRING;
    }
}

extern "C" void gnss_dhcp_timezone_parse_option(const struct netif* netif, const struct dhcp* dhcp, const u8_t state,
                                                const struct dhcp_msg* msg, const u8_t msg_type,
                                                const u8_t option, const u8_t len, const struct pbuf* pbuf,
                                                const u16_t option_value_offset)
{
    (void)netif;
    (void)dhcp;
    (void)msg;

    if (option != dhcpTimezoneOption || !isAckState(state))
        return;

    const u32_t valueEnd = static_cast<u32_t>(option_value_offset) + len;
    if (pbuf == nullptr || valueEnd > pbuf->tot_len)
        return;

    const bool isAck = msg_type == DHCP_ACK ||
        (msg_type == 0 && ackMessageTypeFollows(pbuf, valueEnd));
    if (!isAck)
        return;

    std::array < char, maximumTimezoneLength + 1 > candidate{};
    if (len == 0 || pbuf_copy_partial(pbuf, candidate.data(), len, option_value_offset) != len)
        return;

    size_t timezoneLength = len;
    if (candidate[timezoneLength - 1] == '\0')
        --timezoneLength;
    if (timezoneLength == 0 || std::memchr(candidate.data(), '\0', timezoneLength) != nullptr)
        return;

    candidate[timezoneLength] = '\0';
    if (!gnss_navpvt::isValidTimezoneString(candidate.data()))
        return;

    std::memcpy(cachedTimezone.data(), candidate.data(), timezoneLength + 1);
    hasCachedTimezone = true;
}