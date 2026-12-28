/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "callendar.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace sntp_server
{
    constexpr size_t NTP_PACKET_SIZE = 48;
    constexpr uint64_t PPS_FRESHNESS_US = 1200000;

    struct PpsSnapshot
    {
        uint64_t lastPpsUs;
        uint64_t sequence;
        uint32_t continuityGeneration;
    };

    struct UtcTime
    {
        uint64_t seconds;
        uint32_t microseconds;
    };

    /** UTC clock whose integer seconds are established by qualified GNSS PPS edges. */
    class Clock
    {
    public:
        bool update_from_gnss(const callendar::Timestamp& timestamp, uint64_t navpvtReceivedUs,
                              const PpsSnapshot& pps);
        bool get_time(uint64_t nowUs, const PpsSnapshot& pps, UtcTime* time) const;
        bool get_reference_time(UtcTime* time) const;

    private:
        bool valid_ = false;
        uint64_t anchorUnixSeconds_ = 0;
        uint64_t anchorPpsSequence_ = 0;
        uint32_t anchorContinuityGeneration_ = 0;
        UtcTime referenceTime_ = {};
    };

    bool is_client_request(const uint8_t* request, size_t length);
    void build_server_response(const uint8_t* request, const UtcTime& referenceTime,
                               const UtcTime& receiveTime, const UtcTime& transmitTime,
                               std::array<uint8_t, NTP_PACKET_SIZE>* response);
    bool is_same_subnet(uint32_t sourceAddress, uint32_t localAddress, uint32_t netmask);

    uint32_t ntp_seconds(uint64_t unixSeconds);
    uint32_t ntp_fraction(uint32_t microseconds);
}