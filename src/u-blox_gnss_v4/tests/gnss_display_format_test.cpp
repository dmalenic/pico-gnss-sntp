/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../gnss_display_format.hpp"

#include <cassert>
#include <string>

using namespace gnss_display;

namespace gnss_display
{
    const char TZ_STRING[] = "CET-1CEST,M3.5.0,M10.5.0/3";
}

namespace
{
    void assertLocalTime(const NormalizedTimestamp& time, const int year, const int month, const int day,
                         const int hour, const int minute, const int second, const int millisecond = 0)
    {
        assert(time.year == year);
        assert(time.month == month);
        assert(time.day == day);
        assert(time.hour == hour);
        assert(time.minute == minute);
        assert(time.second == second);
        assert(time.millisecond == millisecond);
    }

    void assertWeekday(const Timestamp& timestamp, const DayOfWeek weekday, const char* timezone = "UTC0")
    {
        assert(normalizeTimestamp(timestamp, timezone).dayOfWeek == weekday);
    }
}

int main()
{
    assert(formatLatitude(0) == "LAT:    0 00' 00.000\"");
    assert(formatLatitude(-1) == "LAT: -  0 00' 00.000\"");
    assert(formatLatitude(123456789) == "LAT:   12 20' 44.444\"");
    assert(formatLongitude(-1800000000) == "LON: -180 00' 00.000\"");
    assert(formatLongitude(1799999999) == "LON:  180 00' 00.000\"");
    assert(formatLatitude(899999999) == "LAT:   90 00' 00.000\"");
    assert(formatAltitude(-1250) == "ALT: -1250 (mm)     ");
    assert(formatAltitude(-2147483648) == "ALT: -2147483648 (mm)     ");
    assert(formatAltitude(2147483647) == "ALT: 2147483647 (mm)     ");

    assertWeekday({2024, 1, 7, 12, 0, 0, 0}, DayOfWeek::Sunday);
    assertWeekday({2024, 1, 8, 12, 0, 0, 0}, DayOfWeek::Monday);
    assertWeekday({2024, 1, 9, 12, 0, 0, 0}, DayOfWeek::Tuesday);
    assertWeekday({2024, 1, 10, 12, 0, 0, 0}, DayOfWeek::Wednesday);
    assertWeekday({2024, 1, 11, 12, 0, 0, 0}, DayOfWeek::Thursday);
    assertWeekday({2024, 1, 12, 12, 0, 0, 0}, DayOfWeek::Friday);
    assertWeekday({2024, 1, 13, 12, 0, 0, 0}, DayOfWeek::Saturday);
    assertWeekday({1969, 12, 31, 12, 0, 0, 0}, DayOfWeek::Wednesday);
    assertWeekday({2000, 1, 1, 12, 0, 0, 0}, DayOfWeek::Saturday);
    assertWeekday({2000, 2, 29, 12, 0, 0, 0}, DayOfWeek::Tuesday);
    assertWeekday({2024, 12, 31, 23, 30, 0, 0}, DayOfWeek::Wednesday, "CET-1");
    assertWeekday({2024, 3, 10, 4, 59, 59, 999600000}, DayOfWeek::Sunday,
                  "EST5EDT,M3.2.0,M11.1.0");
    assertWeekday({2024, 1, 1, 23, 59, 59, 999600000}, DayOfWeek::Tuesday);

    const Timestamp regular = {2024, 2, 29, 12, 34, 56, 789400000};
    assert(formatIso8601(regular) == "2024-02-29T13:34:56+01:00");
    assert(formatIso8601(regular, "UTC0") == "2024-02-29T12:34:56+00:00");
    assert(formatClock(regular) == "13:34:56");

    assert(formatIso8601({2024, 7, 1, 12, 0, 0, 0}) == "2024-07-01T14:00:00+02:00");
    assert(formatIso8601({2024, 12, 31, 23, 59, 59, 999600000}, "UTC0") == "2025-01-01T00:00:00+00:00");
    assert(formatIso8601({2000, 3, 1, 0, 0, 0, -1000000}, "UTC0") == "2000-02-29T23:59:59+00:00");
    assert(formatIso8601({2023, 1, 1, 0, 0, 0, -1000000000}, "UTC0") == "2022-12-31T23:59:59+00:00");
    assert(formatIso8601({2024, 1, 1, 0, 0, 0, 1000000000}, "UTC0") == "2024-01-01T00:00:01+00:00");

    const NormalizedTimestamp winter = normalizeTimestamp(regular);
    assertLocalTime(winter, 2024, 2, 29, 13, 34, 56, 789);
    assert(winter.UTCoffset == 3600);
    assert(winter.TZName == "CET");
    assert(winter.DSTName == "CEST");
    assert(winter.CurrentTZ == "CET");

    const NormalizedTimezone summer = normalizeTimestamp({2024, 7, 1, 12, 0, 0, 0});
    assertLocalTime(summer, 2024, 7, 1, 14, 0, 0);
    assert(summer.UTCoffset == 7200);
    assert(summer.CurrentTZ == "CEST");

    const NormalizedTimestamp amsterdamStartBefore = normalizeTimestamp({2024, 3, 31, 0, 59, 59, 0});
    const NormalizedTimestamp amsterdamStartAfter = normalizeTimestamp({2024, 3, 31, 1, 0, 0, 0});
    assert(formatIso8601({2024, 3, 31, 0, 59, 59, 0}) == "2024-03-31T01:59:59+01:00");
    assert(formatIso8601({2024, 3, 31, 1, 0, 0, 0}) == "2024-03-31T03:00:00+02:00");
    assertLocalTime(amsterdamStartBefore, 2024, 3, 31, 1, 59, 59);
    assert(amsterdamStartBefore.UTCoffset == 3600);
    assertLocalTime(amsterdamStartAfter, 2024, 3, 31, 3, 0, 0);
    assert(amsterdamStartAfter.UTCoffset == 7200);

    const NormalizedTimestamp amsterdamEndBefore = normalizeTimestamp({2024, 10, 27, 0, 59, 59, 0});
    const NormalizedTimestamp amsterdamEndAfter = normalizeTimestamp({2024, 10, 27, 1, 0, 0, 0});
    assertLocalTime(amsterdamEndBefore, 2024, 10, 27, 2, 59, 59);
    assert(formatIso8601({2024, 10, 27, 0, 59, 59, 0}) == "2024-10-27T02:59:59+02:00");
    assert(formatIso8601({2024, 10, 27, 1, 0, 0, 0}) == "2024-10-27T02:00:00+01:00");
    assert(amsterdamEndBefore.CurrentTZ == "CEST");
    assertLocalTime(amsterdamEndAfter, 2024, 10, 27, 2, 0, 0);
    assert(amsterdamEndAfter.CurrentTZ == "CET");

    const NormalizedTimestamp roundedAcrossStart = normalizeTimestamp({2024, 3, 31, 0, 59, 59, 999600000});
    assert(formatIso8601({2024, 3, 31, 0, 59, 59, 999600000}) == "2024-03-31T03:00:00+02:00");
    assertLocalTime(roundedAcrossStart, 2024, 3, 31, 3, 0, 0);
    assert(roundedAcrossStart.UTCoffset == 7200);
    assertLocalTime(normalizeTimestamp({2024, 1, 1, 0, 0, 0, -1000000}), 2024, 1, 1, 0, 59, 59, 999);

    const NormalizedTimestamp localYearRollover = normalizeTimestamp({2024, 12, 31, 23, 30, 0, 0});
    assert(formatIso8601({2024, 12, 31, 23, 30, 0, 0}) == "2025-01-01T00:30:00+01:00");
    assertLocalTime(localYearRollover, 2025, 1, 1, 0, 30, 0);

    const NormalizedTimestamp southernSummer = normalizeTimestamp({2024, 1, 15, 12, 0, 0, 0},
                                                                  "AEST-10AEDT-11,M10.1.0,M4.1.0/3");
    assertLocalTime(southernSummer, 2024, 1, 15, 23, 0, 0);
    assert(southernSummer.UTCoffset == 39600);
    assert(southernSummer.CurrentTZ == "AEDT");
    const NormalizedTimestamp southernWinter = normalizeTimestamp({2024, 7, 15, 12, 0, 0, 0},
                                                                  "AEST-10AEDT-11,M10.1.0,M4.1.0/3");
    assertLocalTime(southernWinter, 2024, 7, 15, 22, 0, 0);
    assert(southernWinter.UTCoffset == 36000);

    const NormalizedTimestamp julianRuleBefore = normalizeTimestamp({2024, 3, 1, 6, 59, 59, 0},
                                                                    "EST5EDT,J60/2,J300/2");
    const NormalizedTimestamp julianRuleAfter = normalizeTimestamp({2024, 3, 1, 7, 0, 0, 0},
                                                                   "EST5EDT,J60/2,J300/2");
    assert(julianRuleBefore.UTCoffset == -18000);
    assert(julianRuleAfter.UTCoffset == -14400);

    const NormalizedTimestamp dayOfYearRule = normalizeTimestamp({2024, 3, 1, 7, 0, 0, 0},
                                                                 "EST5EDT,60/2,300/2");
    assert(dayOfYearRule.UTCoffset == -14400);

    const NormalizedTimestamp defaultRules = normalizeTimestamp({2024, 7, 1, 12, 0, 0, 0}, "EST5EDT");
    assert(defaultRules.UTCoffset == -14400);
    assert(defaultRules.CurrentTZ == "EDT");

    const NormalizedTimestamp quarterHour = normalizeTimestamp({2024, 1, 1, 0, 0, 0, 0}, "IST-5:30:15");
    assertLocalTime(quarterHour, 2024, 1, 1, 5, 30, 15);
    assert(quarterHour.UTCoffset == 19815);
    assert(formatIso8601({2024, 1, 1, 0, 0, 0, 0}, "IST-5:30:15") == "2024-01-01T05:30:15+05:30");

    assert(formatIso8601({2024, 1, 1, 0, 0, 0, 0}, "NST3:30") == "2023-12-31T20:30:00-03:30");
    assert(formatIso8601({2024, 1, 1, 0, 0, 0, 0}, "<NEG>0:00:30") == "2023-12-31T23:59:30-00:00");

    const NormalizedTimestamp quotedName = normalizeTimestamp({2024, 1, 1, 0, 0, 0, 0}, "<+03>-3");
    assertLocalTime(quotedName, 2024, 1, 1, 3, 0, 0);
    assert(quotedName.TZName == "+03");
    assert(quotedName.CurrentTZ == "+03");

    const NormalizedTimestamp utc = normalizeTimestamp({2024, 1, 1, 0, 0, 0, 0}, "UTC0");
    assertLocalTime(utc, 2024, 1, 1, 0, 0, 0);
    assert(utc.UTCoffset == 0);
    assert(utc.TZName == "UTC");
    assert(utc.DSTName.empty());
    assert(utc.CurrentTZ == "UTC");

    const NormalizedTimestamp nullTimezone = normalizeTimestamp({2024, 1, 1, 0, 0, 0, 0}, nullptr);
    const NormalizedTimestamp invalidTimezone = normalizeTimestamp({2024, 1, 1, 0, 0, 0, 0}, "UTC+bad");
    assertLocalTime(nullTimezone, 2024, 1, 1, 0, 0, 0);
    assertLocalTime(invalidTimezone, 2024, 1, 1, 0, 0, 0);
    assert(nullTimezone.CurrentTZ == "UTC");
    assert(invalidTimezone.CurrentTZ == "UTC");

    assert(formatLatitude(-900000000).size() == 21);
    assert(formatLongitude(-1800000000).size() == 21);
    assert(formatIso8601(regular).size() * 11 <= DISPLAY_WIDTH);
    assert(formatLatitude(-900000000).size() * 13 <= DISPLAY_WIDTH);
    assert(formatLongitude(-1800000000).size() * 13 <= DISPLAY_WIDTH);
    assert((formatAltitude(-2147483648).size() - 5) * 13 <= DISPLAY_WIDTH);
    assert((formatAltitude(2147483647).size() - 5) * 13 <= DISPLAY_WIDTH);
    assert(DATE_TOP >= 0 && DATE_TOP + DATE_HEIGHT <= DISPLAY_HEIGHT / 4);
    assert(CLOCK_TOP >= DISPLAY_HEIGHT / 4);
    assert(CLOCK_TOP + CLOCK_HEIGHT <= 3 * DISPLAY_HEIGHT / 4);
    assert(POSITION_TOP >= 3 * DISPLAY_HEIGHT / 4);
    assert(POSITION_TOP + (POSITION_LINE_COUNT - 1) * POSITION_LINE_HEIGHT + POSITION_TEXT_HEIGHT <= DISPLAY_HEIGHT);
}