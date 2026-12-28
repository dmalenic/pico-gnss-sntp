/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../callendar.hpp"

#include <cassert>
#include <cstdint>
#include <ctime>

namespace
{
    using namespace callendar;

    Timestamp timestamp(const int year, const int month, const int day, const int hour = 0, const int minute = 0,
                        const int second = 0, const int32_t nanosecond = 0)
    {
        return {
            static_cast<uint16_t>(year), static_cast<uint8_t>(month), static_cast<uint8_t>(day),
            static_cast<uint8_t>(hour), static_cast<uint8_t>(minute), static_cast<uint8_t>(second),
            nanosecond, static_cast<uint8_t>(VALID_DATE | VALID_TIME | VALID_FULLY_RESOLVED), 0
        };
    }

    void assertDate(const NormalizedTimestamp& actual, const int year, const int month, const int day)
    {
        assert(actual.year == year);
        assert(actual.month == month);
        assert(actual.day == day);
    }

    void testCalendarThroughYear3025()
    {
        for (int year = 2020; year <= 3025; ++year)
        {
            for (int dayOfYear = 0;; ++dayOfYear)
            {
                std::tm hostCalendar{};
                hostCalendar.tm_year = year - 1900;
                hostCalendar.tm_mday = dayOfYear + 1;
                const std::time_t epochSeconds = timegm(&hostCalendar);
                std::tm expected{};
                assert(gmtime_r(&epochSeconds, &expected) != nullptr);
                if (expected.tm_year + 1900 != year)
                    break;

                const int month = expected.tm_mon + 1;
                const int day = expected.tm_mday;
                const NormalizedTimestamp actual = normalizeTimestamp(timestamp(year, month, day), "UTC0");
                assertDate(actual, year, month, day);
                assert(actual.dayOfWeek == static_cast<DayOfWeek>(expected.tm_wday));
                assert(actual.hour == 0 && actual.minute == 0 && actual.second == 0);

                Timestamp converted{};
                assert(timestampFromUnixTime(static_cast<uint64_t>(epochSeconds), 123456, &converted));
                assert(converted.year == year && converted.month == month && converted.day == day);
                assert(converted.hour == 0 && converted.minute == 0 && converted.second == 0);
                assert(converted.nanosecond == 123456000);
            }
        }
    }

    void testCenturyLeapRules()
    {
        assertDate(normalizeTimestamp(timestamp(2100, 2, 28), "UTC0"), 2100, 2, 28);
        assertDate(normalizeTimestamp(timestamp(2100, 3, 1), "UTC0"), 2100, 3, 1);
        assertDate(normalizeTimestamp(timestamp(2200, 3, 1), "UTC0"), 2200, 3, 1);
        assertDate(normalizeTimestamp(timestamp(2300, 3, 1), "UTC0"), 2300, 3, 1);
        assertDate(normalizeTimestamp(timestamp(2400, 2, 29), "UTC0"), 2400, 2, 29);
        assertDate(normalizeTimestamp(timestamp(3000, 3, 1), "UTC0"), 3000, 3, 1);
    }

    void testPre2020LocalRolloverAndFractionalRounding()
    {
        const NormalizedTimestamp timezoneRollover = normalizeTimestamp(timestamp(2020, 1, 1), "EST5");
        assertDate(timezoneRollover, 2019, 12, 31);
        assert(timezoneRollover.hour == 19 && timezoneRollover.utc_offset == -18000);
        assert(timezoneRollover.dayOfWeek == DayOfWeek::Tuesday);

        const NormalizedTimestamp negativeFraction =
            normalizeTimestamp(timestamp(2020, 1, 1, 0, 0, 0, -1000000), "UTC0");
        assertDate(negativeFraction, 2019, 12, 31);
        assert(negativeFraction.hour == 23 && negativeFraction.minute == 59 && negativeFraction.second == 59);
        assert(negativeFraction.millisecond == 999);

        const NormalizedTimestamp positiveCarry =
            normalizeTimestamp(timestamp(2020, 12, 31, 23, 59, 59, 999500000), "UTC0");
        assertDate(positiveCarry, 2021, 1, 1);
        assert(positiveCarry.hour == 0 && positiveCarry.minute == 0 && positiveCarry.second == 0);
        assert(positiveCarry.millisecond == 0);
    }

    void testDstTransitionsAndFutureRules()
    {
        constexpr const char* eastern = "EST5EDT,M3.2.0,M11.1.0";
        const NormalizedTimestamp springBefore =
            normalizeTimestamp(timestamp(2020, 3, 8, 6, 59, 59), eastern);
        const NormalizedTimestamp springAfter = normalizeTimestamp(timestamp(2020, 3, 8, 7, 0, 0), eastern);
        assert(springBefore.hour == 1 && springBefore.minute == 59 && springBefore.second == 59);
        assert(springBefore.utc_offset == -18000 && springBefore.CurrentTZ == "EST");
        assert(springAfter.hour == 3 && springAfter.minute == 0 && springAfter.second == 0);
        assert(springAfter.utc_offset == -14400 && springAfter.CurrentTZ == "EDT");

        const NormalizedTimestamp fallBefore =
            normalizeTimestamp(timestamp(2020, 11, 1, 5, 59, 59), eastern);
        const NormalizedTimestamp fallAfter = normalizeTimestamp(timestamp(2020, 11, 1, 6, 0, 0), eastern);
        assert(fallBefore.hour == 1 && fallBefore.minute == 59 && fallBefore.second == 59);
        assert(fallBefore.utc_offset == -14400 && fallBefore.CurrentTZ == "EDT");
        assert(fallAfter.hour == 1 && fallAfter.minute == 0 && fallAfter.second == 0);
        assert(fallAfter.utc_offset == -18000 && fallAfter.CurrentTZ == "EST");

        const NormalizedTimestamp futureSummer =
            normalizeTimestamp(timestamp(3020, 7, 1, 12), eastern);
        assert(futureSummer.utc_offset == -14400 && futureSummer.CurrentTZ == "EDT");

        const NormalizedTimestamp southernSummer = normalizeTimestamp(
            timestamp(2020, 1, 15, 12), "AEST-10AEDT-11,M10.1.0,M4.1.0/3");
        assert(southernSummer.hour == 23 && southernSummer.utc_offset == 39600);
        assert(southernSummer.CurrentTZ == "AEDT");
    }
}

int main()
{
    testCalendarThroughYear3025();
    testCenturyLeapRules();
    testPre2020LocalRolloverAndFractionalRounding();
    testDstTransitionsAndFutureRules();
}