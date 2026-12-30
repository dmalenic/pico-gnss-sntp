/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <array>
#include <cstdint>

namespace sntp_event_log
{
    constexpr uint8_t EVENT_LOG_CAPACITY = 64;

    enum class EventType : uint8_t
    {
        client_request_sent,
        client_response_received,
        server_request_received,
        server_response_sent,
        buffer_full
    };

    enum class IpVersion : uint8_t
    {
        none,
        ipv4,
        ipv6
    };

    struct IpAddress
    {
        IpVersion version = IpVersion::none;
        std::array<uint8_t, 16> bytes{};
    };

    struct Event
    {
        uint64_t utc_seconds = 0;
        uint32_t utc_microseconds = 0;
        EventType type = EventType::buffer_full;
        IpAddress counterparty{};
        bool successful = false;
        bool utc_available = false;
        bool will_fill_buffer = false;
    };

    /** Initialize the queue lock before enabling Wi-Fi callbacks. */
    void initialize();

    /** Queue one event; when one slot remains, enqueue the full marker instead. */
    void post(EventType type, const IpAddress& counterparty, bool successful, bool utc_available,
              uint64_t utc_seconds, uint32_t utc_microseconds);

    /** Remove the oldest event. Returns false when the queue is empty. */
    bool read(Event* event);

    /** Print at most one queued event, for use by the foreground loop. */
    void log_one();
}