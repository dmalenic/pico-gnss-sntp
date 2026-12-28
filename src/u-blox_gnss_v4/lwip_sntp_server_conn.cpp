/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_sntp_server_conn.hpp"

#include "gnss_pps.hpp"
#include "sntp_server_protocol.hpp"

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)

#include "hardware/timer.h"
#include "lwip/err.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "pico/critical_section.h"
#include "pico/cyw43_arch.h"

#include <array>
#include <cstdio>

namespace
{
    critical_section_t server_clock_critical_section;
    bool server_clock_critical_section_initialized = false;
    bool server_started = false;
    udp_pcb* server_pcb = nullptr;
    sntp_server::Clock server_clock;

    bool get_server_clock_time(const uint64_t nowUs, sntp_server::UtcTime* time,
                               sntp_server::UtcTime* referenceTime)
    {
        gnss_pps::PpsSnapshot gnssPps{};
        if (!gnss_pps::get_latest_pps_snapshot(&gnssPps))
            return false;

        const sntp_server::PpsSnapshot pps{
            gnssPps.lastPpsUs,
            gnssPps.sequence,
            gnssPps.continuityGeneration
        };

        critical_section_enter_blocking(&server_clock_critical_section);
        const bool validTime = server_clock.get_time(nowUs, pps, time) &&
            server_clock.get_reference_time(referenceTime);
        critical_section_exit(&server_clock_critical_section);
        return validTime;
    }

    bool source_is_local_subnet(const ip_addr_t* sourceAddress)
    {
        if (sourceAddress == nullptr || netif_default == nullptr)
            return false;

        const uint32_t source = ip4_addr_get_u32(ip_2_ip4(sourceAddress));
        const uint32_t local = ip4_addr_get_u32(ip_2_ip4(&netif_default->ip_addr));
        const uint32_t mask = ip4_addr_get_u32(ip_2_ip4(&netif_default->netmask));
        return sntp_server::is_same_subnet(source, local, mask);
    }

    void server_udp_receive(void*, udp_pcb* pcb, pbuf* packet, const ip_addr_t* sourceAddress,
                            const u16_t sourcePort)
    {
        if (packet == nullptr)
            return;

        if (packet->tot_len != sntp_server::NTP_PACKET_SIZE || sourcePort == 0 ||
            !source_is_local_subnet(sourceAddress))
        {
            pbuf_free(packet);
            return;
        }

        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> request{};
        if (pbuf_copy_partial(packet, request.data(), request.size(), 0) != request.size() ||
            !sntp_server::is_client_request(request.data(), request.size()))
        {
            pbuf_free(packet);
            return;
        }

        sntp_server::UtcTime referenceTime{};
        sntp_server::UtcTime receiveTime{};
        sntp_server::UtcTime transmitTime{};
        if (const uint64_t receiveUs = time_us_64(); !get_server_clock_time(receiveUs, &receiveTime, &referenceTime))
        {
            pbuf_free(packet);
            return;
        }

        if (const uint64_t transmitUs = time_us_64(); !get_server_clock_time(transmitUs, &transmitTime, &referenceTime))
        {
            pbuf_free(packet);
            return;
        }

        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> response{};
        sntp_server::build_server_response(request.data(), referenceTime, receiveTime, transmitTime, &response);
        if (pbuf* responsePacket = pbuf_alloc(PBUF_TRANSPORT, response.size(), PBUF_RAM); responsePacket != nullptr)
        {
            if (pbuf_take(responsePacket, response.data(), response.size()) == ERR_OK)
            {
                udp_sendto(pcb, responsePacket, sourceAddress, sourcePort);
            }
            pbuf_free(responsePacket);
        }
        pbuf_free(packet);
    }
}

namespace lwip_sntp_srv
{
    bool start()
    {
        if (server_started)
            return true;

        critical_section_init(&server_clock_critical_section);
        server_clock_critical_section_initialized = true;

        cyw43_arch_lwip_begin();
        server_pcb = udp_new_ip_type(IPADDR_TYPE_V4);
        if (server_pcb == nullptr)
        {
            cyw43_arch_lwip_end();
            std::puts("{ event: \"Failed to allocate SNTP server UDP PCB\" }");
            return false;
        }

        if (udp_bind(server_pcb, IP_ADDR_ANY, 123) != ERR_OK)
        {
            udp_remove(server_pcb);
            server_pcb = nullptr;
            cyw43_arch_lwip_end();
            std::puts("{ event: \"Failed to bind SNTP server UDP port 123\" }");
            return false;
        }

        udp_recv(server_pcb, server_udp_receive, nullptr);
        cyw43_arch_lwip_end();
        server_started = true;
        std::puts("{ event: \"GNSS SNTP server listening on UDP port 123\" }");
        return true;
    }

    void update_gnss_time(const callendar::Timestamp& timestamp, const uint64_t navpvtReceivedUs)
    {
        if (!server_started || !server_clock_critical_section_initialized)
            return;

        gnss_pps::PpsSnapshot gnssPps{};
        if (!gnss_pps::get_latest_pps_snapshot(&gnssPps))
            return;

        const sntp_server::PpsSnapshot pps{
            gnssPps.lastPpsUs,
            gnssPps.sequence,
            gnssPps.continuityGeneration
        };
        critical_section_enter_blocking(&server_clock_critical_section);
        const bool updated = server_clock.update_from_gnss(timestamp, navpvtReceivedUs, pps);
        critical_section_exit(&server_clock_critical_section);
        if (updated)
            std::puts("{ event: \"GNSS time reference synchronized to PPS\" }");
    }
}

#endif
