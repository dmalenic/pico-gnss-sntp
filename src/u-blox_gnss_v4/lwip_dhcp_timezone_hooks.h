/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#ifndef GNSS_LWIP_DHCP_TIMEZONE_HOOKS_H
#define GNSS_LWIP_DHCP_TIMEZONE_HOOKS_H

#include "lwip/dhcp.h"
#include "lwip/pbuf.h"
#include "lwip/prot/dhcp.h"

#ifdef __cplusplus
extern "C" {
#endif

void gnss_dhcp_timezone_parse_option(const struct netif* netif, const struct dhcp* dhcp, u8_t state,
                                     const struct dhcp_msg* msg, u8_t msg_type, u8_t option, u8_t len,
                                     const struct pbuf* pbuf, u16_t option_value_offset);

#ifdef __cplusplus
}
#endif

#define LWIP_HOOK_DHCP_PARSE_OPTION(netif, dhcp, state, msg, msg_type, option, len, pbuf, offset) \
    gnss_dhcp_timezone_parse_option(netif, dhcp, state, msg, msg_type, option, len, pbuf, offset)

#endif