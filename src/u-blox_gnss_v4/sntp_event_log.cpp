/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "sntp_event_log.hpp"

#include "callendar.hpp"
#include "pico/critical_section.h"

#include <cstdio>

namespace
{
    using sntp_event_log::Event;
    using sntp_event_log::EventType;

    std::array<Event, sntp_event_log::EVENT_LOG_CAPACITY> events{};
    critical_section_t event_log_critical_section{};
    uint8_t event_log_head = 0;
    uint8_t event_log_tail = 0;
    uint8_t event_log_count = 0;
    bool event_log_initialized = false;

    const char* event_type_text(const EventType type)
    {
        switch (type)
        {
        case EventType::client_request_sent:
            return "SNTP client request sent";
        case EventType::client_response_received:
            return "SNTP client response received";
        case EventType::server_request_received:
            return "SNTP server request received";
        case EventType::server_response_sent:
            return "SNTP server response sent";
        case EventType::buffer_full:
            return "SNTP event log buffer full";
        }
        return "Unknown SNTP event";
    }

    void format_ip_address(const sntp_event_log::IpAddress& address, char* output, const size_t output_size)
    {
        if (output_size == 0)
            return;

        if (address.version == sntp_event_log::IpVersion::ipv4)
        {
            snprintf(output, output_size, "%u.%u.%u.%u", static_cast<unsigned>(address.bytes[0]),
                     static_cast<unsigned>(address.bytes[1]), static_cast<unsigned>(address.bytes[2]),
                     static_cast<unsigned>(address.bytes[3]));
        }
        else if (address.version == sntp_event_log::IpVersion::ipv6)
        {
            snprintf(output, output_size,
                     "%x:%x:%x:%x:%x:%x:%x:%x",
                     (static_cast<unsigned>(address.bytes[0]) << 8) | address.bytes[1],
                     (static_cast<unsigned>(address.bytes[2]) << 8) | address.bytes[3],
                     (static_cast<unsigned>(address.bytes[4]) << 8) | address.bytes[5],
                     (static_cast<unsigned>(address.bytes[6]) << 8) | address.bytes[7],
                     (static_cast<unsigned>(address.bytes[8]) << 8) | address.bytes[9],
                     (static_cast<unsigned>(address.bytes[10]) << 8) | address.bytes[11],
                     (static_cast<unsigned>(address.bytes[12]) << 8) | address.bytes[13],
                     (static_cast<unsigned>(address.bytes[14]) << 8) | address.bytes[15]);
        }
        else
        {
            snprintf(output, output_size, "unknown");
        }
    }

    void format_utc_timestamp(const Event& event, char* output, const size_t output_size)
    {
        if (!event.utc_available)
        {
            snprintf(output, output_size, "unavailable");
            return;
        }

        callendar::Timestamp timestamp{};
        if (!callendar::timestampFromUnixTime(event.utc_seconds, event.utc_microseconds, &timestamp))
        {
            snprintf(output, output_size, "invalid");
            return;
        }

        snprintf(output, output_size, "%04u-%02u-%02uT%02u:%02u:%02u.%06uZ",
                 static_cast<unsigned>(timestamp.year), static_cast<unsigned>(timestamp.month),
                 static_cast<unsigned>(timestamp.day), static_cast<unsigned>(timestamp.hour),
                 static_cast<unsigned>(timestamp.minute), static_cast<unsigned>(timestamp.second),
                 static_cast<unsigned>(event.utc_microseconds));
    }
}

namespace sntp_event_log
{
    void initialize()
    {
        if (event_log_initialized)
            return;

        critical_section_init(&event_log_critical_section);
        event_log_head = 0;
        event_log_tail = 0;
        event_log_count = 0;
        event_log_initialized = true;
    }

    void post(const EventType type, const IpAddress& counterparty, const bool successful,
              const bool utc_available, const uint64_t utc_seconds, const uint32_t utc_microseconds)
    {
        if (!event_log_initialized || (utc_available && utc_microseconds >= 1000000))
            return;

        critical_section_enter_blocking(&event_log_critical_section);
        if (event_log_count == EVENT_LOG_CAPACITY)
        {
            critical_section_exit(&event_log_critical_section);
            return;
        }

        Event event{};
        event.utc_seconds = utc_seconds;
        event.utc_microseconds = utc_microseconds;
        event.type = type;
        event.counterparty = counterparty;
        event.successful = successful;
        event.utc_available = utc_available;

        if (EVENT_LOG_CAPACITY - event_log_count == 1)
        {
            event.type = EventType::buffer_full;
            event.successful = false;
            event.will_fill_buffer = true;
        }

        events[event_log_tail] = event;
        event_log_tail = static_cast<uint8_t>((event_log_tail + 1) % EVENT_LOG_CAPACITY);
        ++event_log_count;
        critical_section_exit(&event_log_critical_section);
    }

    bool read(Event* event)
    {
        if (event == nullptr || !event_log_initialized)
            return false;

        critical_section_enter_blocking(&event_log_critical_section);
        if (event_log_count == 0)
        {
            critical_section_exit(&event_log_critical_section);
            return false;
        }

        *event = events[event_log_head];
        event_log_head = static_cast<uint8_t>((event_log_head + 1) % EVENT_LOG_CAPACITY);
        --event_log_count;
        critical_section_exit(&event_log_critical_section);
        return true;
    }

    void log_one()
    {
        Event event{};
        if (!read(&event))
            return;

        char timestamp[40]{};
        char ip_address[48]{};
        format_utc_timestamp(event, timestamp, sizeof(timestamp));
        format_ip_address(event.counterparty, ip_address, sizeof(ip_address));
        printf("{ info: { timestamp_utc: \"%s\", event: \"%s\", IP_address: \"%s\", successful: %s, "
               "will_fill_buffer: %s } }\n",
               timestamp, event_type_text(event.type), ip_address, event.successful ? "true" : "false",
               event.will_fill_buffer ? "true" : "false");
    }
}