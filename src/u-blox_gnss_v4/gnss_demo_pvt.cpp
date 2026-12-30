/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "SparkFun_u-blox_GNSS_v4.h"
#include "gnss_display.hpp"
#include "gnss_pps.hpp"
#include "gnss_navpvt.hpp"
#include "callendar.hpp"
#include "pico/platform.h"
#include <cmath>
#include <ctime>

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
#include "lwip_sntp_client_conn.hpp"
#include "lwip_sntp_server_conn.hpp"
#include "sntp_event_log.hpp"
#endif

static bool gnss_present = false;
static uint64_t idle_us = time_us_64();

/**
 * The main program runs this function once on startup.
 *
 * 1. Setup Pico standard input.
 * 2. Initialises Pimoroni Display Pack 2.8"
 * 3. Initialises SparkFun NEO-F10N L1/L5 GNSS module
 * 4. Sets-up UART communication between Pico and GNSS module.
 */
static void setup()
{
    stdio_init_all();

    puts("{ info: \"u-blox_gnss_demo starting\" }");

    gnss_display::initialize();
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    sntp_event_log::initialize();
    gnss_display::show_module_init_status_msg("Waiting for Wi-Fi connection...");
    if (!lwip_sntp_cli::lwip_conn_init())
    {
        panic("{ fatal: \"WiFi connection initialization failed.\" }");
    }
#endif

    gnss_display::show_module_init_status_msg("Waiting for GNSS...");
    gnss_pps::initialize(&gnss_pps::core2_gnss_pps_pio_handler);

    gnss_present = gnss_navpvt::gnss_init();
    if (gnss_present)
    {
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        if (!lwip_sntp_srv::start())
        {
            panic("{ fatal: \"GNSS SNTP server initialization failed.\" }");
        }
#endif
    }
    else
    {
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        gnss_display::show_module_init_status_msg("Connecting to NTP server...");
        lwip_sntp_cli::lwip_sntp_client_start();
#else
        gnss_display::show_module_init_status_msg("Required Wi-Fi or GNSS module!");
        panic("{ fatal: \"No time reference present\" }");
#endif
    }
}

/**
 * The program control loop.
 *
 * The main function calls this function in an infinite loop.
 */
static void loop()
{
    using gnss_navpvt::Timestamp;
    using gnss_navpvt::Position;
    Timestamp timestamp = {};
    Position position = {};
    uint32_t pps_record_idx = 0;
    uint64_t navpvt_received_us = 0;

    if (gnss_present && gnss_navpvt::process_gnss_navpvt(&timestamp, &position, &pps_record_idx,
                                                         &navpvt_received_us))
    {
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        lwip_sntp_srv::update_gnss_time(timestamp, navpvt_received_us);
#endif
        static uint32_t pps_prev_record_idx = 0;

        critical_section_enter_blocking(&gnss_pps::critical_section_pps_record);
        const uint32_t pio_ticks_per_second = gnss_pps::pps_record[pps_record_idx].pio_ticks_per_second;
        const uint32_t cpu_cycle_count_per_second = gnss_pps::pps_record[pps_record_idx].cpu_cycle_count_per_second;
        const uint32_t last_pps_cycle_count = gnss_pps::pps_record[pps_record_idx].last_pps_cycle_count;
        const uint32_t last_navpvt_cycle_count = gnss_pps::pps_record[pps_record_idx].last_navpvt_cycle_count;
        const uint64_t last_pps_us = gnss_pps::pps_record[pps_record_idx].last_pps_us;
        const uint64_t last_navpvt_us = gnss_pps::pps_record[pps_record_idx].last_navpvt_us;
        critical_section_exit(&gnss_pps::critical_section_pps_record);

        printf("\n{ info: { cyc_cnt_dif: %" PRIi32
               ", pps_rec_idx: %" PRIu32
               ", cpu_cyc_per_sec: %" PRIu32
               ", pio_cyc_per_sec: %" PRIu32
               ", cyc_cnt_lst_pps_sig: %" PRIu32
               ", cyc_cnt_lst_navpvt_rd: %" PRIu32
               ", lst_pps_us: %llu, lst_navpvt_us: %llu, dif: %lld"
               ", cor_ns: %" PRIi32
               ", valid: { dt: %s, tm: %s, fully_rslvd: %s }"
               ", fixType: \"%s\" } }\n",
               gnss_pps::cpu_cycle_counter_core_diff, // cpu cycle counter difference between core1 and core 2
               pps_record_idx,
               cpu_cycle_count_per_second,
               pio_ticks_per_second,
               last_pps_cycle_count,
               last_navpvt_cycle_count,
               last_pps_us,
               last_navpvt_us,
               absolute_time_diff_us(last_pps_us, last_navpvt_us),
               timestamp.nanosecond, // nanosecond correction from NAVPVT message
               timestamp.valid & gnss_navpvt::VALID_DATE ? "true" : "false",
               timestamp.valid & gnss_navpvt::VALID_TIME ? "true" : "false",
               timestamp.valid & gnss_navpvt::VALID_FULLY_RESOLVED ? "true" : "false",
               timestamp.fixType == gnss_navpvt::FIX_TYPE_NO_FIX
                   ? "no-fix"
                   : timestamp.fixType == gnss_navpvt::FIX_TYPE_DEAD_RECKONING_ONLY
                   ? "dead-reckoning-only"
                   : timestamp.fixType == gnss_navpvt::FIX_TYPE_2D
                   ? "2D"
                   : timestamp.fixType == gnss_navpvt::FIX_TYPE_3D
                   ? "3D"
                   : timestamp.fixType == gnss_navpvt::FIX_TYPE_GNSS_DEAD_RECKONING_COMBINED
                   ? "GNSS+dead reckoning"
                   : timestamp.fixType == gnss_navpvt::FIX_TYPE_TIME_ONLY
                   ? "time-only"
                   : "unknown");

        // printf("{ raw_lat: %" PRIi32 ", raw_long: %" PRIi32 ", unit = \"degrees * 10^-7\" alt: %" PRIi32
        //        ", unit = \"[mm]\", accuracy: %" PRIu32 " }\n",
        //        position.latitude, position.longitude, position.altitude, position.accuracy);
        if (pps_record_idx != pps_prev_record_idx)
        {
            // visual detection of PPS signal
            gnss_display::rotate_rgb_led();
        }

        gnss_pps::PpsSnapshot pps_snapshot = {};
        if (gnss_pps::get_latest_pps_snapshot(&pps_snapshot))
        {
            static uint64_t anchored_sequence = 0;
            static bool pps_available = false;
            if (anchored_sequence < pps_snapshot.sequence)
            {
                if (!pps_available)
                {
                    printf("{ info: \"PPS signal available\" }\n");
                    pps_available = true;
                }
                static int32_t max_delta = 0;
                static uint64_t prev_pps_us = 0;

                // PIO ticks happen every second cpu clock cycle plus 3 cycles data sending overhead.
                const auto delta = static_cast<int32_t>(cpu_cycle_count_per_second - pio_ticks_per_second);
                if (delta > max_delta)
                {
                    max_delta = delta;
                }
                // some statistics
                const uint64_t now = time_us_64();
                printf("{ info: { dif_pio_cyc_vs_cpu_cyc: %" PRIi32 ", max_dif: %" PRIi32
                       ", prev_pps_us: %llu, last_pps_us: %llu"
                       ", from_idle_us: %lld, to_now: %lld, core1_process_time: %lld, unit: \"[us]\" } }\n",
                       delta, max_delta, prev_pps_us, last_pps_us,
                       idle_us, now, absolute_time_diff_us(idle_us, now));
                prev_pps_us = last_pps_us;
            }
            else
            {
                if (pps_available)
                {
                    printf("{ info: \"PPS signal NOT available\" }\n");
                    pps_available = false;
                }
            }
        }
        pps_prev_record_idx = pps_record_idx;
        gnss_display::update(position, timestamp);
    }
    else if (!gnss_present)
    {
        // we are acting as a clock that gets accurate time using SNTP protocol
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        constexpr absolute_time_t DISPLAY_REFRESH_INTERVAL_US = 100 * 1000;
        static absolute_time_t next_activation_us = get_absolute_time() + DISPLAY_REFRESH_INTERVAL_US;
        const absolute_time_t now = get_absolute_time();
        if (now >= next_activation_us)
        {
            next_activation_us = now + DISPLAY_REFRESH_INTERVAL_US;
            lwip_sntp_cli::log_server_address_if_changed();
            uint64_t seconds = 0;
            uint32_t microseconds = 0;
            if (lwip_sntp_cli::get_time_utc(&seconds, &microseconds) &&
                callendar::timestampFromUnixTime(seconds, microseconds, &timestamp))
            {
                // No GNSS means there is no position information to display.
                position.valid = false;
                gnss_display::update(position, timestamp);
            }
        }
#endif
    }

    gnss_display::handle_button_press();
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    sntp_event_log::log_one();
#endif
}

static void idle()
{
    idle_us = time_us_64();
}

__attribute__ ((noreturn))
int main(__attribute__((unused))int argc, __attribute__((unused))char* argv[])
{
    setup();
    while (true)
    {
        loop();
        idle();
    }
}
