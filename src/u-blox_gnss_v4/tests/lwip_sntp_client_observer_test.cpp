/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "../lwip_sntp_client_conn.hpp"
#include "../sntp_event_log.hpp"

#include "lwip/apps/sntp.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "pico/critical_section.h"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>

extern "C" err_t __wrap_udp_sendto(udp_pcb* pcb, pbuf* packet, const ip_addr_t* destination_address,
                                    u16_t destination_port);
extern "C" void __wrap_udp_recv(udp_pcb* pcb, udp_recv_fn receiver, void* receiver_arg);

namespace
{
    err_t sendResult = ERR_OK;
    uint32_t updateCount = 0;
    bool acceptResponse = false;
    bool clockAvailable = true;

    void original_receiver(void*, udp_pcb*, pbuf*, const ip_addr_t*, u16_t)
    {
        if (acceptResponse)
            ++updateCount;
    }
}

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

namespace lwip_sntp_cli
{
    bool get_time_utc(uint64_t* seconds, uint32_t* microseconds)
    {
        if (!clockAvailable)
            return false;
        *seconds = 1704067200;
        *microseconds = 250000;
        return true;
    }

    uint32_t time_update_count()
    {
        return updateCount;
    }
}

extern "C" u16_t pbuf_copy_partial(const pbuf* packet, void* destination, const u16_t length, const u16_t offset)
{
    if (packet == nullptr || packet->payload == nullptr || offset > packet->len ||
        length > packet->len - offset)
        return 0;
    std::memcpy(destination, static_cast<const uint8_t*>(packet->payload) + offset, length);
    return length;
}

extern "C" err_t __real_udp_sendto(udp_pcb*, pbuf*, const ip_addr_t*, u16_t)
{
    return sendResult;
}

extern "C" void __real_udp_recv(udp_pcb* pcb, udp_recv_fn receiver, void* receiver_arg)
{
    pcb->recv = receiver;
    pcb->recv_arg = receiver_arg;
}

int main()
{
    using namespace sntp_event_log;

    initialize();
    udp_pcb clientPcb{};
    __wrap_udp_recv(&clientPcb, original_receiver, nullptr);
    assert(clientPcb.recv != original_receiver);

    std::array<uint8_t, 48> bytes{};
    bytes[0] = 0x23;
    pbuf request{nullptr, bytes.data(), 48, 48};
    ip_addr_t server{};
    server.addr.bytes[0] = 192;
    server.addr.bytes[1] = 0;
    server.addr.bytes[2] = 2;
    server.addr.bytes[3] = 9;

    assert(__wrap_udp_sendto(&clientPcb, &request, &server, SNTP_PORT) == ERR_OK);
    sendResult = ERR_MEM;
    assert(__wrap_udp_sendto(&clientPcb, &request, &server, SNTP_PORT) == ERR_MEM);

    ip_addr_t peer{};
    peer.addr.bytes[0] = 203;
    peer.addr.bytes[1] = 0;
    peer.addr.bytes[2] = 113;
    peer.addr.bytes[3] = 4;
    pbuf response{nullptr, bytes.data(), 48, 48};
    acceptResponse = true;
    clientPcb.recv(clientPcb.recv_arg, &clientPcb, &response, &peer, SNTP_PORT);
    acceptResponse = false;
    clientPcb.recv(clientPcb.recv_arg, &clientPcb, &response, &peer, SNTP_PORT);

    Event event{};
    assert(read(&event));
    assert(event.type == EventType::client_request_sent && event.successful);
    assert(event.counterparty.bytes[0] == 192 && event.counterparty.bytes[3] == 9);
    assert(read(&event));
    assert(event.type == EventType::client_request_sent && !event.successful);
    assert(read(&event));
    assert(event.type == EventType::client_response_received && event.successful);
    assert(event.counterparty.bytes[0] == 203 && event.counterparty.bytes[3] == 4);
    assert(read(&event));
    assert(event.type == EventType::client_response_received && !event.successful);
    assert(!read(&event));
}