/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>
#include <string>

namespace lwip_sntp_cli
{
#if defined (CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    bool lwip_conn_init();
    void lwip_sntp_client_start();
    void log_server_address_if_changed();
    std::string server_address();
    std::string timezone_string();
    bool get_time_utc(uint64_t * seconds_ptr, uint32_t * microseconds_ptr);
    uint32_t time_update_count();
#endif
}