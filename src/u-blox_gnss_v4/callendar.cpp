/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "callendar.hpp"

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>

namespace callendar
{
    // more information on time zone string:
    // https://ftp.gnu.org/old-gnu/Manuals/glibc-2.2.3/html_node/libc_431.html
    // https://github.com/nayarsystems/posix_tz_db/
    const char TZ_STRING[] = "CET-1CEST,M3.5.0,M10.5.0/3";
    // Test Timezones ----
    // const char TZ_STRING[] = "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45";    // Pacific/Chatham
    // const char TZ_STRING[] = "NZST-12NZDT,M9.5.0,M4.1.0/3";    // Pacific/Auckland
    // const char TZ_STRING[] = "HST10HDT,M3.2.0,M11.1.0";        // America/Adak
    // const char TZ_STRING[] = "ChST-10";     // Pacific/Guam
    // const char TZ_STRING[] = "SST11";       // Pacific/Midway
    // const char TZ_STRING[] = "<+11>-11";    // Pacific/Kosrae
    // const char TZ_STRING[] = "<+12>-12";    // Pacific/Kwajalein
    // const char TZ_STRING[] = "<+13>-13";    // Pacific/Tongatapu
    // const char TZ_STRING[] = "<+14>-14";    // Pacific/Kiritimati
    // ----

    namespace
    {
        /** Return whether year is a leap year in the proleptic Gregorian calendar. */
        bool isLeapYear(const int year)
        {
            return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
        }

        /** Return the number of days in a month; invalid month numbers use 31. */
        int daysInMonth(const int year, const int month)
        {
            static constexpr int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
            if (month == 2 && isLeapYear(year))
                return 29;
            if (month < 1 || month > 12)
                return 31;
            return days[month - 1];
        }

        /** Convert a proleptic Gregorian date to days relative to 1970-01-01. */
        int64_t daysFromCivil(int year, const unsigned month, const unsigned day)
        {
            year -= month <= 2;
            const int era = year / 400;
            const auto yearOfEra = static_cast<unsigned>(year - era * 400);
            const unsigned adjustedMonth = month > 2 ? month - 3 : month + 9;
            const unsigned dayOfYear = (153 * adjustedMonth + 2) / 5 + day - 1;
            const unsigned dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
            return static_cast<int64_t>(era) * 146097 + dayOfEra - 719468;
        }

        struct CivilDate
        {
            int year;
            int month;
            int day;
        };

        /** Convert days relative to 1970-01-01 to a proleptic Gregorian date. */
        CivilDate civilFromDays(int64_t days)
        {
            days += 719468;
            const int64_t era = days / 146097;
            const auto dayOfEra = static_cast<unsigned>(days - era * 146097);
            const unsigned yearOfEra = (dayOfEra - dayOfEra / 1460 + dayOfEra / 36524 - dayOfEra / 146096) / 365;
            int year = static_cast<int>(yearOfEra) + static_cast<int>(era * 400);
            const unsigned dayOfYear = dayOfEra - (365 * yearOfEra + yearOfEra / 4 - yearOfEra / 100);
            const unsigned monthPrime = (5 * dayOfYear + 2) / 153;
            const unsigned day = dayOfYear - (153 * monthPrime + 2) / 5 + 1;
            const int month = static_cast<int>(monthPrime) + (monthPrime < 10 ? 3 : -9);
            year += month <= 2;
            return {year, month, static_cast<int>(day)};
        }

        /** Return a non-negative remainder for a positive divisor. */
        int floorMod(const int value, const int divisor)
        {
            const int remainder = value % divisor;
            return remainder < 0 ? remainder + divisor : remainder;
        }

        enum class RuleKind
        {
            Julian,
            DayOfYear,
            MonthWeekDay
        };

        struct TransitionRule
        {
            RuleKind kind = RuleKind::Julian;
            int day = 0;
            int month = 0;
            int week = 0;
            int weekday = 0;
            int seconds = 7200;
        };

        struct PosixTimezone
        {
            std::string standardName;
            std::string daylightName;
            int standardOffset = 0;
            int daylightOffset = 0;
            bool hasDaylight = false;
            TransitionRule daylightStart;
            TransitionRule standardStart;
        };

        /** Parse a bounded, unsigned decimal integer and advance the input cursor. */
        bool parseNumber(const char*& cursor, int& value, const int maximum)
        {
            if (!std::isdigit(static_cast<unsigned char>(*cursor)))
                return false;

            value = 0;
            while (std::isdigit(static_cast<unsigned char>(*cursor)))
            {
                const int digit = *cursor - '0';
                if (digit > maximum || value > (maximum - digit) / 10)
                    return false;
                value = value * 10 + digit;
                ++cursor;
            }
            return true;
        }

        /** Parse an alphabetic or angle-bracketed POSIX timezone name. */
        bool parseName(const char*& cursor, std::string& name)
        {
            name.clear();
            if (*cursor == '<')
            {
                ++cursor;
                while (*cursor != '\0' && *cursor != '>')
                    name.push_back(*cursor++);
                if (*cursor != '>' || name.empty())
                    return false;
                ++cursor;
                return true;
            }

            while (std::isalpha(static_cast<unsigned char>(*cursor)))
                name.push_back(*cursor++);
            return name.size() >= 3;
        }

        /** Parse a POSIX signed offset and return its value in seconds east of UTC. */
        bool parseOffset(const char*& cursor, int& eastOfUtc, const int maximumHours)
        {
            int sign = 1;
            if (*cursor == '+' || *cursor == '-')
            {
                if (*cursor == '-')
                    sign = -1;
                ++cursor;
            }

            int hours = 0;
            int minutes = 0;
            int seconds = 0;
            if (!parseNumber(cursor, hours, maximumHours))
                return false;
            if (*cursor == ':')
            {
                ++cursor;
                if (!parseNumber(cursor, minutes, 59))
                    return false;
                if (*cursor == ':')
                {
                    ++cursor;
                    if (!parseNumber(cursor, seconds, 59))
                        return false;
                }
            }

            const int westOfUtc = sign * (hours * 3600 + minutes * 60 + seconds);
            if (std::abs(westOfUtc) > maximumHours * 3600)
                return false;
            eastOfUtc = -westOfUtc;
            return true;
        }

        /** Parse a Julian, zero-based day-of-year, or month/week/weekday transition rule. */
        bool parseTransitionRule(const char*& cursor, TransitionRule& rule)
        {
            if (*cursor == 'J')
            {
                ++cursor;
                rule.kind = RuleKind::Julian;
                if (!parseNumber(cursor, rule.day, 365) || rule.day == 0)
                    return false;
            }
            else if (*cursor == 'M')
            {
                ++cursor;
                rule.kind = RuleKind::MonthWeekDay;
                if (!parseNumber(cursor, rule.month, 12) || rule.month == 0 || *cursor++ != '.' ||
                    !parseNumber(cursor, rule.week, 5) || rule.week == 0 || *cursor++ != '.' ||
                    !parseNumber(cursor, rule.weekday, 6))
                    return false;
            }
            else
            {
                rule.kind = RuleKind::DayOfYear;
                if (!parseNumber(cursor, rule.day, 365))
                    return false;
            }

            if (*cursor == '/')
            {
                ++cursor;
                int secondsEast = 0;
                if (!parseOffset(cursor, secondsEast, 167))
                    return false;
                rule.seconds = -secondsEast;
            }
            return true;
        }

        /** Parse standard/DST names, offsets, and transition rules from a POSIX TZ string. */
        bool parseTimezone(const char* timezoneString, PosixTimezone& timezone)
        {
            if (timezoneString == nullptr || *timezoneString == '\0')
                return false;

            const char* cursor = timezoneString;
            if (!parseName(cursor, timezone.standardName) || !parseOffset(cursor, timezone.standardOffset, 24))
                return false;
            if (*cursor == '\0')
                return true;

            if (!parseName(cursor, timezone.daylightName))
                return false;
            timezone.hasDaylight = true;
            timezone.daylightOffset = timezone.standardOffset + 3600;
            if (std::isdigit(static_cast<unsigned char>(*cursor)) || *cursor == '+' || *cursor == '-')
            {
                if (!parseOffset(cursor, timezone.daylightOffset, 24))
                    return false;
            }

            if (*cursor == '\0')
            {
                timezone.daylightStart = {RuleKind::MonthWeekDay, 0, 3, 2, 0, 7200};
                timezone.standardStart = {RuleKind::MonthWeekDay, 0, 11, 1, 0, 7200};
                return true;
            }
            if (*cursor++ != ',' || !parseTransitionRule(cursor, timezone.daylightStart) || *cursor++ != ',' ||
                !parseTransitionRule(cursor, timezone.standardStart) || *cursor != '\0')
                return false;
            return true;
        }

        /** Resolve a transition rule to a zero-based day number within its year. */
        int dayOfYearForRule(const int year, const TransitionRule& rule)
        {
            if (rule.kind == RuleKind::Julian)
            {
                return rule.day - 1 + (isLeapYear(year) && rule.day >= 60 ? 1 : 0);
            }
            if (rule.kind == RuleKind::DayOfYear)
                return rule.day;

            const int firstWeekday = floorMod(static_cast<int>((daysFromCivil(year, rule.month, 1) + 4) % 7), 7);
            int day = 1 + floorMod(rule.weekday - firstWeekday, 7) + (rule.week - 1) * 7;
            if (const int monthLength = daysInMonth(year, rule.month); day > monthLength)
                day -= 7;
            return static_cast<int>(daysFromCivil(year, rule.month, static_cast<unsigned>(day)) - daysFromCivil(
                year, 1, 1));
        }

        /** Convert a local transition rule to a UTC Unix-second instant. */
        int64_t transitionTime(const int year, const TransitionRule& rule, const int offsetBefore)
        {
            const int64_t day = daysFromCivil(year, 1, 1) + dayOfYearForRule(year, rule);
            return day * 86400 + rule.seconds - offsetBefore;
        }

        /** Determine which standard/DST period contains the given UTC instant. */
        bool isDaylightTime(const PosixTimezone& timezone, const int64_t utcSeconds, const int utcYear)
        {
            if (!timezone.hasDaylight)
                return false;

            int64_t latestTransition = std::numeric_limits<int64_t>::min();
            bool daylight = false;
            for (int year = utcYear - 2; year <= utcYear + 2; ++year)
            {
                const int64_t start = transitionTime(year, timezone.daylightStart, timezone.standardOffset);
                const int64_t end = transitionTime(year, timezone.standardStart, timezone.daylightOffset);
                if (start <= utcSeconds && start > latestTransition)
                {
                    latestTransition = start;
                    daylight = true;
                }
                if (end <= utcSeconds && end > latestTransition)
                {
                    latestTransition = end;
                    daylight = false;
                }
            }
            return daylight;
        }

        /** Build local calendar fields and timezone metadata from Unix seconds and an offset. */
        NormalizedTimestamp timestampFromUnixSeconds(const int64_t seconds, const int millisecond,
                                                     const int utc_offset, const PosixTimezone& timezone,
                                                     const bool daylight)
        {
            const int64_t localSeconds = seconds + utc_offset;
            const int64_t days = localSeconds / 86400;
            const int secondOfDay = static_cast<int>(localSeconds % 86400);
            const auto [year, month, day] = civilFromDays(days);
            const int weekday = static_cast<int>((days + 4) % 7);
            return {
                year,
                month,
                day,
                secondOfDay / 3600,
                secondOfDay / 60 % 60,
                secondOfDay % 60,
                millisecond,
                utc_offset,
                timezone.standardName,
                timezone.daylightName,
                daylight ? timezone.daylightName : timezone.standardName,
                static_cast<DayOfWeek>(weekday)
            };
        }
    }

    NormalizedTimestamp normalizeTimestamp(const Timestamp& timestamp, const char* gnuTimezoneString)
    {
        const int64_t nanoseconds = timestamp.nanosecond;
        const int64_t roundedMilliseconds =
            (nanoseconds + (nanoseconds >= 0 ? 500000ll : -500000ll)) / 1000000ll;
        const int64_t secondsAdjustment = roundedMilliseconds >= 0
                                              ? roundedMilliseconds / 1000
                                              : -((-roundedMilliseconds + 999) / 1000);
        const int millisecond = static_cast<int>(roundedMilliseconds - secondsAdjustment * 1000);
        const int64_t utcSeconds = daysFromCivil(timestamp.year, timestamp.month, timestamp.day) * 86400 +
            timestamp.hour * 3600 + timestamp.minute * 60 + timestamp.second + secondsAdjustment;

        PosixTimezone timezone;
        if (!parseTimezone(gnuTimezoneString, timezone))
        {
            timezone.standardName = "UTC";
            timezone.daylightName.clear();
            timezone.standardOffset = 0;
            timezone.daylightOffset = 0;
            timezone.hasDaylight = false;
        }

        const int64_t utcDays = utcSeconds / 86400;
        const int utcYear = civilFromDays(utcDays).year;
        const bool daylight = isDaylightTime(timezone, utcSeconds, utcYear);
        const int offset = daylight ? timezone.daylightOffset : timezone.standardOffset;
        return timestampFromUnixSeconds(utcSeconds, millisecond, offset, timezone, daylight);
    }

    bool isValidTimezoneString(const char* gnuTimezoneString)
    {
        PosixTimezone timezone;
        return parseTimezone(gnuTimezoneString, timezone);
    }

    const auto earliestSupportedSeconds = static_cast<uint64_t>(daysFromCivil(2020, 1, 1) * 86400);
    const auto afterLastSupportedSeconds = static_cast<uint64_t>(daysFromCivil(65536, 1, 1) * 86400);

    bool timestampFromUnixTime(const uint64_t unixSeconds, const uint32_t microseconds, Timestamp* timestamp)
    {
        if (timestamp == nullptr || microseconds >= 1000000)
            return false;

        if (unixSeconds < earliestSupportedSeconds || unixSeconds >= afterLastSupportedSeconds)
            return false;

        const auto [year, month, day] = civilFromDays(static_cast<int64_t>(unixSeconds / 86400));
        const auto secondOfDay = static_cast<uint32_t>(unixSeconds % 86400);
        *timestamp = {
            static_cast<uint16_t>(year),
            static_cast<uint8_t>(month),
            static_cast<uint8_t>(day),
            static_cast<uint8_t>(secondOfDay / 3600),
            static_cast<uint8_t>(secondOfDay / 60 % 60),
            static_cast<uint8_t>(secondOfDay % 60),
            static_cast<int32_t>(microseconds * 1000),
            static_cast<uint8_t>(VALID_DATE | VALID_TIME | VALID_FULLY_RESOLVED),
            FIX_TYPE_TIME_ONLY
        };
        return true;
    }

    bool unixTimeFromTimestamp(const Timestamp& timestamp, uint64_t* unixSeconds, uint32_t* microseconds)
    {
        if (unixSeconds == nullptr || microseconds == nullptr || timestamp.year < 2020 || timestamp.month < 1 ||
            timestamp.month > 12 || timestamp.day < 1 || timestamp.day > daysInMonth(timestamp.year, timestamp.month) ||
            timestamp.hour > 23 || timestamp.minute > 59 || timestamp.second > 59 ||
            timestamp.nanosecond < -1000000000 || timestamp.nanosecond > 1000000000)
            return false;

        int64_t seconds = daysFromCivil(timestamp.year, timestamp.month, timestamp.day) * 86400 +
            timestamp.hour * 3600 + timestamp.minute * 60 + timestamp.second;
        int64_t nanoseconds = timestamp.nanosecond;
        seconds += nanoseconds / 1000000000;
        nanoseconds %= 1000000000;
        if (nanoseconds < 0)
        {
            --seconds;
            nanoseconds += 1000000000;
        }

        auto roundedMicroseconds = static_cast<uint32_t>((nanoseconds + 500) / 1000);
        if (roundedMicroseconds == 1000000)
        {
            ++seconds;
            roundedMicroseconds = 0;
        }

        if (seconds < static_cast<int64_t>(earliestSupportedSeconds) ||
            seconds >= static_cast<int64_t>(afterLastSupportedSeconds))
            return false;

        *unixSeconds = static_cast<uint64_t>(seconds);
        *microseconds = roundedMicroseconds;
        return true;
    }

    bool unixTimeFromPicoTime_us(const uint64_t picoTime_us, uint64_t* unixSeconds, uint32_t* microsconds)
    {
        if (unixSeconds == nullptr || microsconds == nullptr)
            return false;

        if (picoTime_us / 1000000 < earliestSupportedSeconds)
            return false;

        *microsconds = picoTime_us % 1000000;
        *unixSeconds = picoTime_us / 1000000;

        return true;
    }
}