/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "lwip/dhcp.h"

struct dhcp_msg;

#define DHCP_STATE_REQUESTING 1
#define DHCP_STATE_REBOOTING 3
#define DHCP_STATE_REBINDING 4
#define DHCP_STATE_RENEWING 5
#define DHCP_STATE_SELECTING 6

#define DHCP_OPTION_PAD 0
#define DHCP_OPTION_MESSAGE_TYPE 53
#define DHCP_OPTION_MESSAGE_TYPE_LEN 1
#define DHCP_OPTION_END 255

#define DHCP_DISCOVER 1
#define DHCP_OFFER 2
#define DHCP_ACK 5