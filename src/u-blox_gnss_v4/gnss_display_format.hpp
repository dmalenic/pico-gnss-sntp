/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>
#include <string>

#include "pico_display_28.hpp"

#include "gnss_navpvt.hpp"

namespace gnss_display
{
    constexpr int DISPLAY_WIDTH = pimoroni::PicoDisplay28::WIDTH;
    constexpr int DISPLAY_HEIGHT = pimoroni::PicoDisplay28::HEIGHT;
    constexpr int ISO_DATE_LEFT = 10;
    constexpr int DATE_TOP = 10;
    constexpr int DATE_HEIGHT = 18;
    constexpr int CLOCK_TOP = 50;
    constexpr int CLOCK_HEIGHT = DISPLAY_HEIGHT / 2;
    constexpr int POSITION_TOP = 183;
    constexpr int POSITION_LINE_HEIGHT = 18;
    constexpr int POSITION_LINE_COUNT = 3;

    /** Compatibility alias for NormalizedTimestamp. */
    using NormalizedTimezone = gnss_navpvt::NormalizedTimestamp;

    /**
     * Format the normalised local date and time as YYYY-MM-DDThh:mm:ss.sss±hh:mm and current timezone name.
     * The offset includes hours and minutes only; timezone offset seconds are not printed.
     * @param timestamp GNSS determine timestamp
     * @param gnuTimezoneString GNU timezone string
     * @return tuple with 2 strings holding ISO formated timestamp and timezone name
     */
    std::tuple<std::string, std::string> formatIso8601andTimezoneName(const gnss_navpvt::Timestamp& timestamp,
                                                                      const char* gnuTimezoneString =
                                                                          gnss_navpvt::TZ_STRING);

    /** Format the timestamp's local clock time as HH:MM:SS using the supplied POSIX timezone string. */
    std::string formatClock(const gnss_navpvt::Timestamp& timestamp,
                            const char* gnuTimezoneString = gnss_navpvt::TZ_STRING);

    /** Format a signed GNSS latitude value, in 10^-7 degrees, as degrees/minutes/seconds. */
    std::string formatLatitude(int32_t latitude);

    /** Format a signed GNSS longitude value, in 10^-7 degrees, as degrees/minutes/seconds. */
    std::string formatLongitude(int32_t longitude);

    /** Format altitude in millimeters. */
    std::string formatAltitude(int32_t altitude);
}