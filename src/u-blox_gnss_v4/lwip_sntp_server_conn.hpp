/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "callendar.hpp"

#include <cstdint>

/*
 * This module defines SNTP server functionality available on (Pico2-W or Pico-W) equipped with a single reference clock
 * (GNSS module connected - currently only UART connection is supported). GNSS module PPS signal is the primary time
 * reference. This module in not active if GNSS module is not detected on a system startup.
 *
 * Upon receiving a client request from the IP subnet this microcontroller is connected tu, an SNTP primary server
 * constructs and sends the reply packet as described in RFC 5905 Section 14. Request not originating from the same
 * subnet are dropped.
 *
 * If PPS signal is temporary not available due to bad satellite reception requests are dropped. Functionality resumes
 * after PPS signal reception become available.
 */
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)

namespace lwip_sntp_srv
{
    /** Start the GNSS-backed SNTP server on UDP port 123. Call only after GNSS and Wi-Fi init succeed. */
    bool start();

    /** Submit a NAV-PVT sample for initial synchronisation or recovery after a PPS gap. */
    void update_gnss_time(const callendar::Timestamp& timestamp, uint64_t navpvtReceivedUs);
}
#endif