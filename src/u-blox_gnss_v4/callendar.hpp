/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdint>
#include <string>

namespace callendar
{
    extern const char TZ_STRING[];

    constexpr uint8_t VALID_DATE = 1; ///< Valid UTC Date
    constexpr uint8_t VALID_TIME = 2; ///< Valid UTC Time
    constexpr uint8_t VALID_FULLY_RESOLVED = 4; ///< UTC time of day has been fully resolved (no seconds-uncertainty)
    constexpr uint8_t VALID_MAG = 8; ///< Valid Magnetic Declination
    constexpr uint8_t FIX_TYPE_TIME_ONLY = 5; ///< Time-only timestamp (GNSS or external clock source).

    /** A UTC date and time with a sub-second component in nanoseconds. */
    struct Timestamp
    {
        uint16_t year; ///< Year (UTC)
        uint8_t month; ///< Month, range 1..12 (UTC)
        uint8_t day; ///< Day of month, range 1..31 (UTC)
        uint8_t hour; ///< Hour of day, range 0..23 (UTC)
        uint8_t minute; ///< Minute of hour, range 0..59 (UTC)
        uint8_t second; ///< Seconds of minute, range 0..60 (UTC)
        int32_t nanosecond; ///< fraction of a second [ns], range -1e9 ... 1e9 (UTC)
        uint8_t valid; ///< validity flag
        uint8_t fixType; ///< GNSS fix type, range 0..5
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

    /**
     * Round a UTC timestamp to milliseconds and convert it using POSIX timezone rules.
     *
     * Clock inputs are expected to have a year of 2020 or later; local normalisation may
     * produce a date in late 2019 due to timezone offsets or rounding. The offset in the
     * result is seconds east of UTC; null or invalid rules fall back to UTC.
     */
    NormalizedTimestamp normalizeTimestamp(const Timestamp& timestamp, const char* gnuTimezoneString = TZ_STRING);

    /** Return whether the supplied string is a valid POSIX timezone accepted by normalizeTimestamp. */
    bool isValidTimezoneString(const char* gnuTimezoneString);

    /**
     * Convert Unix seconds and microseconds to a fully resolved UTC timestamp.
     *
     * Seconds before 2020 or beyond the range of the timestamp's year field are rejected.
     * Invalid input leaves the output unchanged.
     */
    bool timestampFromUnixTime(uint64_t unixSeconds, uint32_t microseconds, Timestamp* timestamp);

    /**
     * Convert a validated UTC calendar timestamp to Unix seconds and microseconds.
     *
     * The timestamp must be on or after 2020-01-01 and before year 65536. Leap-second
     * values and invalid calendar fields are rejected. The output is unchanged on failure.
     */
    bool unixTimeFromTimestamp(const Timestamp& timestamp, uint64_t* unixSeconds, uint32_t* microseconds);

    /**
     * Convert time value returned by pico SDK `time_us` to unix seconds and microseconds.
     *
     * Seconds before 2020 are rejected. Upper bound is determined by upper bound of pico SDK `time_us` function.
     * Quote from pico SDK documentation: "we apologize for introducing a potential year 5851444 bug".
     *
     * @param [in] picoTime_us
     * @param [out] unixSeconds
     * @param [out] microsconds
     * @return true if conversion is successful
     */
    bool unixTimeFromPicoTime_us(uint64_t picoTime_us, uint64_t* unixSeconds, uint32_t* microsconds);
}