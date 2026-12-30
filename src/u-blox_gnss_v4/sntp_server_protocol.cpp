/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "sntp_server_protocol.hpp"

#include <cstring>
#include <limits>

namespace sntp_server
{
    namespace
    {
        constexpr uint64_t NTP_UNIX_EPOCH_OFFSET = 2208988800ull;
        constexpr uint32_t ROOT_DISPERSION_1MS = 66;

        void write_u32(uint8_t* output, const uint32_t value)
        {
            output[0] = static_cast<uint8_t>(value >> 24);
            output[1] = static_cast<uint8_t>(value >> 16);
            output[2] = static_cast<uint8_t>(value >> 8);
            output[3] = static_cast<uint8_t>(value);
        }

        void write_timestamp(uint8_t* output, const UtcTime& time)
        {
            write_u32(output, ntp_seconds(time.seconds));
            write_u32(output + 4, ntp_fraction(time.microseconds));
        }
    }

    bool Clock::update_from_gnss(const callendar::Timestamp& timestamp, const uint64_t navpvtReceivedUs,
                                 const PpsSnapshot& pps)
    {
        constexpr uint8_t requiredValidity = callendar::VALID_DATE | callendar::VALID_TIME |
            callendar::VALID_FULLY_RESOLVED;
        if ((timestamp.valid & requiredValidity) != requiredValidity || pps.sequence == 0 ||
            navpvtReceivedUs < pps.lastPpsUs || navpvtReceivedUs - pps.lastPpsUs > PPS_FRESHNESS_US)
            return false;

        UtcTime gnssTime{};
        if (!callendar::unixTimeFromTimestamp(timestamp, &gnssTime.seconds, &gnssTime.microseconds))
            return false;

        const uint64_t latestPpsDelayUs = navpvtReceivedUs - pps.lastPpsUs;
        uint64_t anchorPpsSequence = pps.sequence;
        uint64_t navpvtLatencyUs;
        if (latestPpsDelayUs >= gnssTime.microseconds)
        {
            navpvtLatencyUs = latestPpsDelayUs - gnssTime.microseconds;
        }
        else if (pps.sequence > 1)
        {
            const uint64_t precedingPpsDelayUs = latestPpsDelayUs + 1000000;
            if (precedingPpsDelayUs < gnssTime.microseconds)
                return false;
            navpvtLatencyUs = precedingPpsDelayUs - gnssTime.microseconds;
            anchorPpsSequence = pps.sequence - 1;
        }
        else
        {
            return false;
        }

        if (navpvtLatencyUs > 800000)
            return false;

        anchorUnixSeconds_ = gnssTime.seconds;
        anchorPpsSequence_ = anchorPpsSequence;
        anchorContinuityGeneration_ = pps.continuityGeneration;
        referenceTime_ = {gnssTime.seconds, 0};
        valid_ = true;
        return true;
    }

    bool Clock::get_time(const uint64_t nowUs, const PpsSnapshot& pps, UtcTime* time) const
    {
        if (!valid_ || time == nullptr || pps.sequence < anchorPpsSequence_ ||
            pps.continuityGeneration != anchorContinuityGeneration_ || nowUs < pps.lastPpsUs ||
            nowUs - pps.lastPpsUs > PPS_FRESHNESS_US)
            return false;

        const uint64_t elapsedUs = nowUs - pps.lastPpsUs;
        const uint64_t elapsedSeconds = pps.sequence - anchorPpsSequence_ + elapsedUs / 1000000;
        if (anchorUnixSeconds_ > std::numeric_limits<uint64_t>::max() - elapsedSeconds)
            return false;

        *time = {anchorUnixSeconds_ + elapsedSeconds, static_cast<uint32_t>(elapsedUs % 1000000)};
        return true;
    }

    bool Clock::get_reference_time(UtcTime* time) const
    {
        if (!valid_ || time == nullptr)
            return false;
        *time = referenceTime_;
        return true;
    }

    bool is_client_request(const uint8_t* request, const size_t length)
    {
        if (request == nullptr || length != NTP_PACKET_SIZE)
            return false;

        const uint8_t version = (request[0] >> 3) & 0x07;
        const uint8_t mode = request[0] & 0x07;
        return (version == 3 || version == 4) && mode == 3;
    }

    void build_server_response(const uint8_t* request, const UtcTime& referenceTime,
                               const UtcTime& receiveTime, const UtcTime& transmitTime,
                               std::array<uint8_t, NTP_PACKET_SIZE>* response)
    {
        if (request == nullptr || response == nullptr)
            return;

        response->fill(0);
        const uint8_t version = (request[0] >> 3) & 0x07;
        (*response)[0] = static_cast<uint8_t>((version << 3) | 4); // LI=0, server mode
        (*response)[1] = 1; // stratum 1, primary reference clock
        (*response)[2] = request[2];
        (*response)[3] = static_cast<uint8_t>(-20); // approximately 1 us precision
        (*response)[11] = static_cast<uint8_t>(ROOT_DISPERSION_1MS);
        std::memcpy(response->data() + 12, "GNSS", 4);
        write_timestamp(response->data() + 16, referenceTime);
        std::memcpy(response->data() + 24, request + 40, 8);
        write_timestamp(response->data() + 32, receiveTime);
        write_timestamp(response->data() + 40, transmitTime);
    }

    bool is_same_subnet(const uint32_t sourceAddress, const uint32_t localAddress, const uint32_t netmask)
    {
        return (sourceAddress & netmask) == (localAddress & netmask);
    }

    uint32_t ntp_seconds(const uint64_t unixSeconds)
    {
        return static_cast<uint32_t>(unixSeconds + NTP_UNIX_EPOCH_OFFSET);
    }

    uint32_t ntp_fraction(const uint32_t microseconds)
    {
        return static_cast<uint32_t>((static_cast<uint64_t>(microseconds) << 32) / 1000000);
    }
}