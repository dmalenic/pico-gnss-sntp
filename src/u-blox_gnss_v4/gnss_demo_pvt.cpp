#include "SparkFun_u-blox_GNSS_v4.h"
#include "gnss_display.hpp"
#include "gnss_pps.hpp"
#include "gnss_navpvt.hpp"
#include "pico/platform.h"
#include <cmath>
#include <ctime>

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
#include "lwip_sntp_conn.hpp"
#endif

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

    gnss_display::initialize();
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    gnss_display::show_module_init_status_msg("Waiting for Wi-Fi connection...");
    if (!lwip_sntp::lwip_conn_init())
    {
        panic("WiFi connection initialization failed.");
    }
#endif

    gnss_display::show_module_init_status_msg("Waiting for GNSS...");
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)
    gnss_pps::initialize(&gnss_pps::core2_gnss_pps_pio_handler);
#else
    gnss_pps::initialize(&gnss_pps::gpio_pps_irq_callback);
#endif
    if (!gnss_navpvt::gnss_init())
    {
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        gnss_display::show_module_init_status_msg("No GNSS, connecting to NTP server and working as a clock only...");
        // TODO initiate SNTP client
#else
        gnss_display::show_module_init_status_msg("Pico or Pico2 without Wi-Fi require GNSS module connection...");
#endif
    }
    else
    {
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        // TODO GNSS detected, start SNTP SERVER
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

    if (gnss_navpvt::process_gnss_navpvt(&timestamp, &position, &pps_record_idx))
    {
#if defined(CURRENT_TARGET_PICO2_W)
        static uint32_t pps_prev_record_idx = 0;
        printf("cycle count difference: %" PRIi32
               "\tpps_record_idx: %" PRIu32
               "\tcycle count for the last PPS signal %" PRIu32
               "\tcycle count for the last NAVPVT read %" PRIu32
               "\tnanoseconds correction: %" PRIi32
               "\tlast_nav_us: %llu\tlast_pps_us: %llu\tdifference: %lld"
               "\tvalid { date: %s, time: %s, fully_resolved: %s }"
               "\tfixType: %s\n",
               gnss_pps::cpu_cycle_counter_core_diff,
               pps_record_idx,
               gnss_pps::pps_record[pps_record_idx].last_pps_cycle_count,
               gnss_pps::pps_record[pps_record_idx].last_navpvt_cycle_count,
               timestamp.nanosecond,
               gnss_pps::pps_record[pps_record_idx].last_navpvt_us,
               gnss_pps::pps_record[pps_record_idx].last_pps_us,
               absolute_time_diff_us(gnss_pps::pps_record[pps_record_idx].last_pps_us,
                                     gnss_pps::pps_record[pps_record_idx].last_navpvt_us),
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
        if (pps_record_idx != pps_prev_record_idx)
        {
            // visual detection of PPS signal
            gnss_display::rotate_rgb_led();
        }
        else
        {
            gnss_pps::pps_state = gnss_pps::UNAVAILABLE;
        }
        switch (gnss_pps::pps_state)
        {
        case gnss_pps::STARTING:
            printf("\nGNS_PPS is starting\n\n");
            break;
        case gnss_pps::UNAVAILABLE:
            printf("\nSatellite signals too weak for GNSS module to generate accurate PPS signal.\n\n");
            break;
        case gnss_pps::RUNNING:
            {
                static int32_t max_delta = 0;
                static uint64_t prev_us_since_boot = 0;
                const uint32_t diff_ccc = gnss_pps::pps_record[pps_record_idx].cpu_cycle_count_per_second;
                const uint32_t diff_pio = gnss_pps::pps_record[pps_record_idx].pio_ticks_per_second;
                const uint64_t curr_us_since_boot = gnss_pps::pps_record[pps_record_idx].last_pps_us;

                // PIO ticks happen every second cpu clock cycle plus 3 cycles data sending overhead.
                const auto delta = static_cast<int32_t>(diff_ccc - diff_pio);
                if (delta > max_delta)
                {
                    max_delta = delta;
                }
                // some statistics
                printf("difference PIO: %" PRIu32 "\tcycle counter: %" PRIu32 "\tdifference: %" PRIi32 "\t"
                       "max difference: %" PRIi32 "\tprevious us since boot: %llu\tcurrent us since boot: %llu\n",
                       diff_pio, diff_ccc, delta, max_delta, prev_us_since_boot, curr_us_since_boot);
                prev_us_since_boot = curr_us_since_boot;
            }
            break;
        default:
            break;
        }
        pps_prev_record_idx = pps_record_idx;
#endif
    }

    gnss_display::update(position, timestamp);

    gnss_display::handle_button_press();
}

__attribute__ ((noreturn))
int main(__attribute__((unused))

int argc, __attribute__((unused))
char* argv[]
)
{
    setup();
    while (true)
    {
        loop();
    }
}