/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_sntp_client_conn.hpp"
#include "sntp_event_log.hpp"

#include "lwip/apps/sntp.h"
#include "lwip/ip_addr.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"

#include <array>

namespace
{
    constexpr size_t MAX_OBSERVED_UDP_RECEIVERS = 8;
    constexpr size_t SNTP_PACKET_SIZE = 48;
    constexpr uint8_t SNTP_CLIENT_MODE_V4 = 0x23;

    struct ReceiverEntry
    {
        udp_pcb* pcb = nullptr;
        udp_recv_fn receiver = nullptr;
        void* receiver_arg = nullptr;
        bool in_use = false;
    };

    std::array<ReceiverEntry, MAX_OBSERVED_UDP_RECEIVERS> receiver_entries{};
    udp_pcb* sntp_client_pcb = nullptr;

    sntp_event_log::IpAddress copy_ip_address(const ip_addr_t* address)
    {
        sntp_event_log::IpAddress copied{};
        if (address == nullptr)
            return copied;

        if (IP_IS_V4(address))
        {
            const ip4_addr_t* ipv4 = ip_2_ip4(address);
            copied.version = sntp_event_log::IpVersion::ipv4;
            copied.bytes[0] = ip4_addr1(ipv4);
            copied.bytes[1] = ip4_addr2(ipv4);
            copied.bytes[2] = ip4_addr3(ipv4);
            copied.bytes[3] = ip4_addr4(ipv4);
        }
#if LWIP_IPV6
        else if (IP_IS_V6(address))
        {
            const ip6_addr_t* ipv6 = ip_2_ip6(address);
            copied.version = sntp_event_log::IpVersion::ipv6;
            for (size_t i = 0; i < copied.bytes.size(); ++i)
                copied.bytes[i] = ip6_addr_get_byte(ipv6, i);
        }
#endif
        return copied;
    }

    ReceiverEntry* find_entry(udp_pcb* pcb)
    {
        for (auto& entry : receiver_entries)
        {
            if (entry.in_use && entry.pcb == pcb)
                return &entry;
        }
        return nullptr;
    }

    void post_client_event(const sntp_event_log::EventType type,
                           const sntp_event_log::IpAddress& counterparty, const bool successful)
    {
        uint64_t seconds = 0;
        uint32_t microseconds = 0;
        const bool utc_available = lwip_sntp_cli::get_time_utc(&seconds, &microseconds);
        sntp_event_log::post(type, counterparty, successful, utc_available, seconds, microseconds);
    }

    void client_receive_observer(void* arg, udp_pcb* pcb, pbuf* packet,
                                 const ip_addr_t* source_address, const u16_t source_port)
    {
        auto* entry = static_cast<ReceiverEntry*>(arg);
        if (entry == nullptr || entry->receiver == nullptr)
            return;

        const sntp_event_log::IpAddress peer = copy_ip_address(source_address);
        const uint32_t updates_before = lwip_sntp_cli::time_update_count();
        entry->receiver(entry->receiver_arg, pcb, packet, source_address, source_port);

        if (pcb == sntp_client_pcb)
        {
            const bool accepted = lwip_sntp_cli::time_update_count() != updates_before;
            post_client_event(sntp_event_log::EventType::client_response_received, peer, accepted);
        }
    }
}

extern "C"
{
    err_t __real_udp_sendto(udp_pcb* pcb, pbuf* packet, const ip_addr_t* destination_address, u16_t destination_port);
    void __real_udp_recv(udp_pcb* pcb, udp_recv_fn receiver, void* receiver_arg);

    err_t __wrap_udp_sendto(udp_pcb* pcb, pbuf* packet, const ip_addr_t* destination_address,
                            const u16_t destination_port)
    {
        std::array<uint8_t, 1> first_byte{};
        const bool is_sntp_request = pcb != nullptr && packet != nullptr && destination_port == SNTP_PORT &&
            packet->tot_len == SNTP_PACKET_SIZE &&
            pbuf_copy_partial(packet, first_byte.data(), first_byte.size(), 0) == first_byte.size() &&
            first_byte[0] == SNTP_CLIENT_MODE_V4 && find_entry(pcb) != nullptr;

        const err_t result = __real_udp_sendto(pcb, packet, destination_address, destination_port);
        if (is_sntp_request)
        {
            sntp_client_pcb = pcb;
            post_client_event(sntp_event_log::EventType::client_request_sent,
                              copy_ip_address(destination_address), result == ERR_OK);
        }
        return result;
    }

    void __wrap_udp_recv(udp_pcb* pcb, udp_recv_fn receiver, void* receiver_arg)
    {
        if (pcb == nullptr)
        {
            __real_udp_recv(pcb, receiver, receiver_arg);
            return;
        }

        ReceiverEntry* entry = find_entry(pcb);
        if (receiver == nullptr)
        {
            if (entry != nullptr)
                *entry = {};
            __real_udp_recv(pcb, receiver, receiver_arg);
            return;
        }

        if (pcb->local_port == 0)
        {
            if (entry == nullptr)
            {
                for (auto& candidate : receiver_entries)
                {
                    if (!candidate.in_use)
                    {
                        entry = &candidate;
                        break;
                    }
                }
            }

            if (entry != nullptr)
            {
                entry->pcb = pcb;
                entry->receiver = receiver;
                entry->receiver_arg = receiver_arg;
                entry->in_use = true;
                __real_udp_recv(pcb, client_receive_observer, entry);
                return;
            }
        }

        __real_udp_recv(pcb, receiver, receiver_arg);
    }
}