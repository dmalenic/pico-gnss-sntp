#pragma once

#include <cstdint>
#include <string>

namespace gnss_navpvt
{
    extern const char TZ_STRING[];

    constexpr uint8_t VALID_DATE = 1; ///< Valid UTC Date
    constexpr uint8_t VALID_TIME = 2; ///< Valid UTC Time
    constexpr uint8_t VALID_FULLY_RESOLVED = 4; ///< UTC time of day has been fully resolved (no seconds-uncertainty)
    constexpr uint8_t VALID_MAG = 8; ///< Valid Magnetic Declination

    constexpr uint8_t FIX_TYPE_NO_FIX = 0;
    constexpr uint8_t FIX_TYPE_DEAD_RECKONING_ONLY = 1;
    constexpr uint8_t FIX_TYPE_2D = 2; ///< Signal from only 3 SVs,  constant altitude assumed
    constexpr uint8_t FIX_TYPE_3D = 3;
    constexpr uint8_t FIX_TYPE_GNSS_DEAD_RECKONING_COMBINED = 4; ///< GNSS + Dead reckoning
    constexpr uint8_t FIX_TYPE_TIME_ONLY = 5; ///< Time only fix (High precision devices)

    /** A GNSS date and time in UTC, with the sub-second component in nanoseconds. */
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
        uint8_t fixType; ///> GNSS fix Type, range 0..5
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

    struct Position
    {
        std::int32_t longitude;
        int32_t latitude;
        int32_t altitude;
    };

    /**
     * Round a UTC GNSS timestamp to milliseconds and convert it using POSIX timezone rules.
     *
     * Clock inputs are expected to have a year of 2020 or later; local normalisation may
     * produce a date in late 2019 due to timezone offsets or rounding. The offset in the
     * result is seconds east of UTC; null or invalid rules fall back to UTC.
     */
    NormalizedTimestamp normalizeTimestamp(const Timestamp& timestamp, const char* gnuTimezoneString = TZ_STRING);

    /** Return whether the supplied string is a valid POSIX timezone accepted by normalizeTimestamp. */
    bool isValidTimezoneString(const char* gnuTimezoneString);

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
    bool process_gnss_navpvt(Timestamp* timestamp, Position* position, uint32_t* pps_record_idx);
}
