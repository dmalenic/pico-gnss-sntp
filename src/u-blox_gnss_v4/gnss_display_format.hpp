#pragma once

#include <cstdint>
#include <string>

#include "pico_display_28.hpp"

namespace gnss_display
{
    extern const char TZ_STRING[];

    constexpr int DISPLAY_WIDTH = pimoroni::PicoDisplay28::WIDTH;
    constexpr int DISPLAY_HEIGHT = pimoroni::PicoDisplay28::HEIGHT;
    constexpr int DATE_TOP = 10;
    constexpr int DATE_HEIGHT = 18;
    constexpr int CLOCK_TOP = 50;
    constexpr int CLOCK_HEIGHT = DISPLAY_HEIGHT / 2;
    constexpr int POSITION_TOP = 183;
    constexpr int POSITION_LINE_HEIGHT = 18;
    constexpr int POSITION_LINE_COUNT = 3;

    constexpr uint8_t VALID_DATE = 1;           ///< Valid UTC Date
    constexpr uint8_t VALID_TIME = 2;           ///< Valid UTC Time
    constexpr uint8_t VALID_FULLY_RESOLVED = 4; ///< UTC time of day has been fully resolved (no seconds-uncertainty)
    constexpr uint8_t VALID_MAG  = 8;           ///< Valid Magnetic Declination

    /** A GNSS date and time in UTC, with the sub-second component in nanoseconds. */
    struct Timestamp
    {
        uint16_t year;              ///< Year (UTC)
        uint8_t month;              ///< Month, range 1..12 (UTC)
        uint8_t day;                ///< Day of month, range 1..31 (UTC)
        uint8_t hour;               ///< Hour of day, range 0..23 (UTC)
        uint8_t minute;             ///< Minute of hour, range 0..59 (UTC)
        uint8_t second;             ///< Seconds of minute, range 0..60 (UTC)
        int32_t nanosecond;         ///< fraction of a second [ns], range -1e9 ... 1e9 (UTC)
        uint8_t valid;              ///< validity flag
    };

    /** Weekday numbering used by NormalizedTimestamp, with Sunday as zero. */
    enum class DayOfWeek
    {
        Sunday,
        Monday,
        Tuesday,
        Wednesday,
        Thursday,
        Friday,
        Saturday
    };

    /** A timestamp converted to local civil time, including timezone metadata. */
    struct NormalizedTimestamp
    {
        int year;
        int month;
        int day;
        int hour;
        int minute;
        int second;
        int millisecond;
        int utc_offset; ///< Active UTC offset in seconds east of UTC.
        std::string TZName; ///< Standard-time abbreviation parsed from the POSIX timezone string.
        std::string DSTName; ///< Daylight-time abbreviation; empty when no DST rule is configured.
        std::string CurrentTZ; ///< Abbreviation active at this normalised timestamp.
        DayOfWeek dayOfWeek; ///< Weekday of the normalised local date.
    };

    /** Compatibility alias for NormalizedTimestamp. */
    using NormalizedTimezone = NormalizedTimestamp;

    /**
     * Round a UTC GNSS timestamp to milliseconds and convert it using POSIX timezone rules.
     * Clock inputs are expected to have a year of 2020 or later; local normalisation may
     * produce a date in late 2019 due to timezone offsets or rounding. The offset in the
     * result is seconds east of UTC; null or invalid rules fall back to UTC.
     */
    NormalizedTimestamp normalizeTimestamp(const Timestamp& timestamp, const char* gnuTimezoneString = TZ_STRING);

    /**
     * Format the normalised local date and time as YYYY-MM-DDThh:mm:ss.sss±hh:mm and current timezone name.
     * The offset includes hours and minutes only; timezone offset seconds are not printed.
     * @param timestamp GNSS determine timestamp
     * @param gnuTimezoneString GNU timezone string
     * @return tuple with 2 strings holding ISO formated timestamp and timezone name
     */
    std::tuple<std::string, std::string> formatIso8601andTimezoneName(const Timestamp& timestamp, const char* gnuTimezoneString = TZ_STRING);

    /** Format the timestamp's local clock time as HH:MM:SS using TZ_STRING. */
    std::string formatClock(const Timestamp& timestamp);

    /** Format a signed GNSS latitude value, in 10^-7 degrees, as degrees/minutes/seconds. */
    std::string formatLatitude(int32_t latitude);

    /** Format a signed GNSS longitude value, in 10^-7 degrees, as degrees/minutes/seconds. */
    std::string formatLongitude(int32_t longitude);

    /** Format altitude in millimeters. */
    std::string formatAltitude(int32_t altitude);
}
