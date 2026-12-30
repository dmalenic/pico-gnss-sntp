/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../callendar.hpp"
#include "../sntp_server_protocol.hpp"

#include <array>
#include <cassert>
#include <cstdint>

namespace
{
    constexpr uint64_t JANUARY_1_2024 = 1704067200;
    constexpr uint8_t VALID_TIME = callendar::VALID_DATE | callendar::VALID_TIME |
        callendar::VALID_FULLY_RESOLVED;

    uint32_t read_u32(const uint8_t* input)
    {
        return (static_cast<uint32_t>(input[0]) << 24) | (static_cast<uint32_t>(input[1]) << 16) |
            (static_cast<uint32_t>(input[2]) << 8) | input[3];
    }

    callendar::Timestamp timestamp(const uint8_t second, const int32_t nanoseconds = 250000000)
    {
        return {2024, 1, 1, 0, 0, second, nanoseconds, VALID_TIME, callendar::FIX_TYPE_TIME_ONLY};
    }

    void testCalendarConversion()
    {
        uint64_t seconds = 123;
        uint32_t microseconds = 456;
        assert(callendar::unixTimeFromTimestamp(timestamp(0), &seconds, &microseconds));
        assert(seconds == JANUARY_1_2024 && microseconds == 250000);

        auto negativeFraction = timestamp(1, -250000000);
        assert(callendar::unixTimeFromTimestamp(negativeFraction, &seconds, &microseconds));
        assert(seconds == JANUARY_1_2024 && microseconds == 750000);

        const auto invalidLeapSecond = timestamp(60);
        assert(!callendar::unixTimeFromTimestamp(invalidLeapSecond, &seconds, &microseconds));
        auto invalidDate = timestamp(0);
        invalidDate.month = 2;
        invalidDate.day = 30;
        assert(!callendar::unixTimeFromTimestamp(invalidDate, &seconds, &microseconds));
        assert(seconds == JANUARY_1_2024 && microseconds == 750000);
    }

    void testPpsClockAndRecovery()
    {
        sntp_server::Clock clock;
        sntp_server::UtcTime output{};
        sntp_server::PpsSnapshot pps{5000000, 100, 0};
        assert(!clock.get_time(5300000, pps, &output));

        assert(clock.update_from_gnss(timestamp(0), 5320000, pps));
        assert(clock.get_time(5800000, pps, &output));
        assert(output.seconds == JANUARY_1_2024 && output.microseconds == 800000);

        pps = {6000000, 101, 0};
        assert(clock.get_time(6050000, pps, &output));
        assert(output.seconds == JANUARY_1_2024 + 1 && output.microseconds == 50000);

        assert(!clock.get_time(7200001, pps, &output));
        pps = {8000000, 102, 1};
        assert(!clock.get_time(8100000, pps, &output));
        auto unresolvedTime = timestamp(2);
        unresolvedTime.valid = callendar::VALID_DATE | callendar::VALID_TIME;
        assert(!clock.update_from_gnss(unresolvedTime, 8320000, pps));

        auto validTime = timestamp(2);
        assert(clock.update_from_gnss(validTime, 8320000, pps));
        assert(clock.get_time(8420000, pps, &output));
        assert(output.seconds == JANUARY_1_2024 + 2 && output.microseconds == 420000);

        validTime.valid = callendar::VALID_DATE | callendar::VALID_TIME;
        assert(!clock.update_from_gnss(validTime, 8320000, pps));
        assert(!clock.update_from_gnss(timestamp(3), 7999999, pps));
    }

    void testNegativeCorrectionReceivedAfterNextPps()
    {
        sntp_server::Clock clock;
        sntp_server::UtcTime output{};
        const auto correctedTimestamp = timestamp(0, -165231);
        const sntp_server::PpsSnapshot latestPps{6000000, 101, 0};

        assert(clock.update_from_gnss(correctedTimestamp, 6067837, latestPps));
        assert(clock.get_time(6100000, latestPps, &output));
        assert(output.seconds == JANUARY_1_2024 && output.microseconds == 100000);

        sntp_server::Clock unavailablePrecedingPps;
        assert(!unavailablePrecedingPps.update_from_gnss(correctedTimestamp, 6067837, {6000000, 1, 0}));

        sntp_server::Clock lateSample;
        assert(!lateSample.update_from_gnss(correctedTimestamp, 6900000, latestPps));
    }

    void testPacketFormatAndSubnet()
    {
        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> request{};
        request[0] = 0x23; // version 4, client mode
        request[2] = 6;
        for (size_t i = 40; i < request.size(); ++i)
            request[i] = static_cast<uint8_t>(i);

        assert(sntp_server::is_client_request(request.data(), request.size()));
        assert(!sntp_server::is_client_request(request.data(), request.size() - 1));
        request[0] = 0x13; // version 2
        assert(!sntp_server::is_client_request(request.data(), request.size()));
        request[0] = 0x24; // server mode
        assert(!sntp_server::is_client_request(request.data(), request.size()));
        request[0] = 0x23;

        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> response{};
        sntp_server::build_server_response(request.data(), {2085978495, 500000},
                                           {2085978496, 250000}, {2085978496, 300000}, &response);
        assert(response[0] == 0x24 && response[1] == 1 && response[2] == 6);
        assert(response[3] == static_cast<uint8_t>(-20));
        assert(response[11] == 66);
        assert(response[12] == 'G' && response[13] == 'N' && response[14] == 'S' && response[15] == 'S');
        assert(read_u32(response.data() + 16) == UINT32_MAX); // 2036 NTP era rollover
        assert(read_u32(response.data() + 20) == 0x80000000);
        assert(response[24] == request[40] && response[31] == request[47]);
        assert(read_u32(response.data() + 32) == 0);
        assert(read_u32(response.data() + 36) == 0x40000000);
        assert(read_u32(response.data() + 40) == 0);

        constexpr uint32_t local = (192u << 24) | (168u << 16) | (10u << 8) | 25u;
        constexpr uint32_t mask = 0xffffff00;
        assert(sntp_server::is_same_subnet((192u << 24) | (168u << 16) | (10u << 8) | 99u,
                                           local, mask));
        assert(!sntp_server::is_same_subnet((192u << 24) | (168u << 16) | (11u << 8) | 1u,
                                            local, mask));
    }
}

int main()
{
    testCalendarConversion();
    testPpsClockAndRecovery();
    testNegativeCorrectionReceivedAfterNextPps();
    testPacketFormatAndSubnet();
}