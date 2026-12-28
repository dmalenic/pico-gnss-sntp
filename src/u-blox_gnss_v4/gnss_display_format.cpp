/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "gnss_display_format.hpp"
#include "gnss_navpvt.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cinttypes>

namespace gnss_display
{
    using gnss_navpvt::Timestamp;
    using gnss_navpvt::NormalizedTimestamp;
    using gnss_navpvt::DayOfWeek;

    namespace
    {
        struct Coordinate
        {
            int32_t degrees;
            uint32_t minutes;
            uint32_t secondsMillis;
        };

        /** Convert a signed 10^-7 degree coordinate to rounded degrees, minutes, and seconds × 1000. */
        Coordinate toDegreesMinutesSeconds(const int32_t coordinate)
        {
            constexpr int64_t unitsPerDegree = 10000000;
            const int64_t absolute = coordinate < 0 ? -coordinate : coordinate;
            int64_t degrees = coordinate / unitsPerDegree;
            const int64_t remainder = absolute % unitsPerDegree;
            const int64_t roundedArcMillis = (remainder * 3600000 + unitsPerDegree / 2) / unitsPerDegree;
            degrees += roundedArcMillis / 3600000;
            const auto remainingArcMillis = static_cast<uint32_t>(roundedArcMillis % 3600000);

            return {
                static_cast<int32_t>(degrees),
                remainingArcMillis / 60000,
                remainingArcMillis % 60000
            };
        }

        /** Format a coordinate using the supplied label and the shared DMS representation. */
        std::string formatCoordinate(const char* label, const int32_t coordinate)
        {
            const auto [degrees, minutes, secondsMillis] = toDegreesMinutesSeconds(coordinate);
            char buffer[48];
            std::snprintf(buffer, sizeof(buffer), "%s: %4d°%02u'%02u.%03u\"",
                          label, degrees, minutes,
                          secondsMillis / 1000, secondsMillis % 1000);
            return buffer;
        }
    }

    static std::string to_day_of_week_abbreviation(const DayOfWeek day_of_week)
    {
        switch (day_of_week)
        {
        case DayOfWeek::Sunday:
            return "Sun";
        case DayOfWeek::Monday:
            return "Mon";
        case DayOfWeek::Tuesday:
            return "Tue";
        case DayOfWeek::Wednesday:
            return "Wed";
        case DayOfWeek::Thursday:
            return "Thu";
        case DayOfWeek::Friday:
            return "Fri";
        case DayOfWeek::Saturday:
            return "Sat";
        default:
            return "Sun";
        }
    }

    std::tuple<std::string, std::string> formatIso8601andTimezoneName(const Timestamp& timestamp,
                                                                      const char* gnuTimezoneString)
    {
        const NormalizedTimestamp time = normalizeTimestamp(timestamp, gnuTimezoneString);
        const int offsetMagnitude = std::abs(time.utc_offset);
        const char offsetSign = time.utc_offset < 0 ? '-' : '+';
        char buffer1[36];
        std::snprintf(buffer1, sizeof(buffer1), "%3.3s %04d-%02d-%02dT%02d:%02d:%06.3f%c%02d:%02d",
                      to_day_of_week_abbreviation(time.dayOfWeek).c_str(),
                      time.year, time.month, time.day, time.hour, time.minute, time.second + time.millisecond / 1000.0,
                      offsetSign,
                      offsetMagnitude / 3600, offsetMagnitude % 3600 / 60);
        char buffer2[16];
        std::snprintf(buffer2, sizeof(buffer2), "TZ: %s", time.CurrentTZ.c_str());
        const std::tuple<std::string, std::string> rv(buffer1, buffer2);
        return rv;
    }

    std::string formatClock(const Timestamp& timestamp, const char* gnuTimezoneString)
    {
        const NormalizedTimestamp time = normalizeTimestamp(timestamp, gnuTimezoneString);
        char buffer[16];
        std::snprintf(buffer, sizeof(buffer), "%02d:%02d:%02d", time.hour, time.minute, time.second);
        return buffer;
    }

    std::string formatLatitude(const int32_t latitude)
    {
        return formatCoordinate("LAT ", latitude);
    }

    std::string formatLongitude(const int32_t longitude)
    {
        return formatCoordinate("LONG", longitude);
    }

    std::string formatAltitude(const int32_t altitude)
    {
        char buf[32];
        snprintf(buf, 32, "ALT : %12.3f [m]", static_cast<float>(altitude) / 1000.0f);
        return std::string(buf);
    }
}