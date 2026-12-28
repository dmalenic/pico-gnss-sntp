/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>

#include "callendar.hpp"

namespace gnss_navpvt
{
    using callendar::DayOfWeek;
    using callendar::FIX_TYPE_TIME_ONLY;
    using callendar::NormalizedTimestamp;
    using callendar::Timestamp;
    using callendar::TZ_STRING;
    using callendar::VALID_DATE;
    using callendar::VALID_FULLY_RESOLVED;
    using callendar::VALID_MAG;
    using callendar::VALID_TIME;
    using callendar::isValidTimezoneString;
    using callendar::normalizeTimestamp;

    constexpr uint8_t FIX_TYPE_NO_FIX = 0;
    constexpr uint8_t FIX_TYPE_DEAD_RECKONING_ONLY = 1;
    constexpr uint8_t FIX_TYPE_2D = 2; ///< Signal from only 3 SVs,  constant altitude assumed
    constexpr uint8_t FIX_TYPE_3D = 3;
    constexpr uint8_t FIX_TYPE_GNSS_DEAD_RECKONING_COMBINED = 4; ///< GNSS + Dead reckoning

    struct Position
    {
        int32_t longitude;
        int32_t latitude;
        int32_t altitude;
        uint32_t accuracy;
        bool valid;
    };


    /**
     * Initialize SparkFun u-blox GNSS module for communicating using UBX messages over UART.
     *
     * Current implementation blocks in attempting to detect u-blox GNSS module till one responds. The return value
     * reflects if UBX messaging configuration is successful once the GNSS module has been detected.
     *
     * @return true if UBX messaging initialisation is successful false otherwise.
     */
    bool gnss_init();

    /**
     * Processes GNSS UBX NAVPVT message.
     *
     * Current version extracts only time and position information, velocity and orientation information is ignored.
     * It correlates the message with the last PPS signa (if one is available)
     *
     * @param timestamp time part of NAVPVT message
     * @param position position part of NAVPVT message
     * @param pps_record_idx correlation with the last PPS information
     * @return true if NAVPVT message has been received, false otherwise.
     */
    bool process_gnss_navpvt(Timestamp * timestamp, Position * position, uint32_t * pps_record_idx,
                             uint64_t * navpvt_received_us);
}