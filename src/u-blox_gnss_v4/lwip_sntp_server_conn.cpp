/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "lwip_sntp_server_conn.hpp"

#include "gnss_pps.hpp"
#include "sntp_event_log.hpp"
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

namespace
{
    critical_section_t server_clock_critical_section;
    bool server_clock_critical_section_initialized = false;
    bool server_started = false;
    udp_pcb* server_pcb = nullptr;
    sntp_server::Clock server_clock;

    sntp_event_log::IpAddress copy_ip_address(const ip_addr_t* address)
    {
        sntp_event_log::IpAddress copied{};
        if (address != nullptr && IP_IS_V4(address))
        {
            const ip4_addr_t* ipv4 = ip_2_ip4(address);
            copied.version = sntp_event_log::IpVersion::ipv4;
            copied.bytes[0] = ip4_addr1(ipv4);
            copied.bytes[1] = ip4_addr2(ipv4);
            copied.bytes[2] = ip4_addr3(ipv4);
            copied.bytes[3] = ip4_addr4(ipv4);
        }
        return copied;
    }

    void post_server_event(const sntp_event_log::EventType type,
                           const sntp_event_log::IpAddress& counterparty, const bool successful,
                           const sntp_server::UtcTime& timestamp, const bool utc_available)
    {
        sntp_event_log::post(type, counterparty, successful, utc_available,
                             timestamp.seconds, timestamp.microseconds);
    }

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

        const sntp_event_log::IpAddress peer = copy_ip_address(sourceAddress);
        sntp_server::UtcTime referenceTime{};
        sntp_server::UtcTime receiveTime{};
        const bool utcAvailable = get_server_clock_time(time_us_64(), &receiveTime, &referenceTime);

        const auto reject_request = [&]()
        {
            post_server_event(sntp_event_log::EventType::server_request_received, peer, false,
                              receiveTime, utcAvailable);
            pbuf_free(packet);
        };

        if (packet->tot_len != sntp_server::NTP_PACKET_SIZE || sourcePort == 0 ||
            !source_is_local_subnet(sourceAddress))
        {
            reject_request();
            return;
        }

        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> request{};
        if (pbuf_copy_partial(packet, request.data(), request.size(), 0) != request.size() ||
            !sntp_server::is_client_request(request.data(), request.size()) || !utcAvailable)
        {
            reject_request();
            return;
        }

        sntp_server::UtcTime transmitTime{};
        if (const uint64_t transmitUs = time_us_64(); !get_server_clock_time(transmitUs, &transmitTime, &referenceTime))
        {
            reject_request();
            return;
        }

        std::array<uint8_t, sntp_server::NTP_PACKET_SIZE> response{};
        sntp_server::build_server_response(request.data(), referenceTime, receiveTime, transmitTime, &response);
        post_server_event(sntp_event_log::EventType::server_request_received, peer, true,
                          receiveTime, true);

        bool responseSent = false;
        if (pbuf* responsePacket = pbuf_alloc(PBUF_TRANSPORT, response.size(), PBUF_RAM); responsePacket != nullptr)
        {
            if (pbuf_take(responsePacket, response.data(), response.size()) == ERR_OK)
            {
                const err_t sendResult = udp_sendto(pcb, responsePacket, sourceAddress, sourcePort);
                responseSent = sendResult == ERR_OK;
            }
            pbuf_free(responsePacket);
        }
        post_server_event(sntp_event_log::EventType::server_response_sent, peer, responseSent,
                          transmitTime, true);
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
            return false;
        }

        if (udp_bind(server_pcb, IP_ADDR_ANY, 123) != ERR_OK)
        {
            udp_remove(server_pcb);
            server_pcb = nullptr;
            cyw43_arch_lwip_end();
            return false;
        }

        udp_recv(server_pcb, server_udp_receive, nullptr);
        cyw43_arch_lwip_end();
        server_started = true;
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
        server_clock.update_from_gnss(timestamp, navpvtReceivedUs, pps);
        critical_section_exit(&server_clock_critical_section);
    }
}

#endif
