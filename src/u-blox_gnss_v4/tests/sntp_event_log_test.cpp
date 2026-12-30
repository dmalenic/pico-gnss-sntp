/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../sntp_event_log.hpp"

#include "pico/critical_section.h"

#include <cassert>
#include <cstdint>

void critical_section_init(critical_section_t* section)
{
    section->initialized = true;
}

void critical_section_enter_blocking(critical_section_t* section)
{
    assert(section->initialized);
}

void critical_section_exit(critical_section_t* section)
{
    assert(section->initialized);
}

int main()
{
    using namespace sntp_event_log;

    initialize();
    Event event{};
    assert(!read(&event));

    const IpAddress peer{IpVersion::ipv4, {192, 0, 2, 1}};
    for (uint8_t index = 0; index < EVENT_LOG_CAPACITY - 1; ++index)
        post(EventType::client_request_sent, peer, true, true, 1704067200 + index, 123456);

    for (uint8_t index = 0; index < EVENT_LOG_CAPACITY - 1; ++index)
    {
        assert(read(&event));
        assert(event.type == EventType::client_request_sent);
        assert(event.counterparty.bytes[0] == 192 && event.counterparty.bytes[3] == 1);
        assert(event.successful && event.utc_available && !event.will_fill_buffer);
        assert(event.utc_seconds == UINT64_C(1704067200) + index && event.utc_microseconds == 123456);
    }

    for (uint8_t index = 0; index < EVENT_LOG_CAPACITY; ++index)
        post(EventType::server_request_received, peer, true, false, 0, 0);

    for (uint8_t index = 0; index < EVENT_LOG_CAPACITY - 1; ++index)
    {
        assert(read(&event));
        assert(event.type == EventType::server_request_received);
        assert(!event.utc_available && !event.will_fill_buffer);
    }

    assert(read(&event));
    assert(event.type == EventType::buffer_full);
    assert(event.counterparty.version == IpVersion::ipv4);
    assert(event.counterparty.bytes[0] == 192 && event.counterparty.bytes[3] == 1);
    assert(!event.successful && event.will_fill_buffer);
    assert(!read(&event));

    for (uint8_t index = 0; index < 10; ++index)
        post(EventType::server_response_sent, peer, index % 2 == 0, true, 1704067300 + index, 0);
    for (uint8_t index = 0; index < 5; ++index)
    {
        assert(read(&event));
        assert(event.type == EventType::server_response_sent);
    }
    for (uint8_t index = 0; index < 5; ++index)
        post(EventType::client_response_received, peer, true, true, 1704067400 + index, 0);

    for (uint8_t index = 5; index < 10; ++index)
    {
        assert(read(&event));
        assert(event.utc_seconds == UINT64_C(1704067300) + index);
    }
    for (uint8_t index = 0; index < 5; ++index)
    {
        assert(read(&event));
        assert(event.type == EventType::client_response_received);
    }
    assert(!read(&event));
}