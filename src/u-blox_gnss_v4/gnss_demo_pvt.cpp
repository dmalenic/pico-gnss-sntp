#include "SparkFun_u-blox_GNSS_v4.h"
#include "gnss_display.hpp"
#include "gnss_pps.hpp"
#include "gnss_navpvt.hpp"
#include <pico/float.h>
#include <cmath>
#include <ctime>

#include "pico/multicore.h"

#if !defined(CURRENT_TARGET_PICO2_W)
/// The GPIO callback function to handle interrupts
static void gpio_pps_irq_callback(const uint gpio, __attribute__ ((unused)) const uint32_t events)
{
    if (gpio == gnss_pps::gnss_pps_pin)
        gnss_display::rotate_rgb_led();
}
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
#if defined(CURRENT_TARGET_PICO2_W)
    gnss_pps::initialize(&gnss_pps::core2_gnss_pps_pio_handler);
#else
    gnss_pps::initialize(&gpio_pps_irq_callback);
#endif

    printf("Ported SparkFun u-blox Example");

    gnss_navpvt::gnss_init();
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
               timestamp.valid & gnss_navpvt::VALID_DATE ? "true": "false",
               timestamp.valid & gnss_navpvt::VALID_TIME ? "true" : "false",
               timestamp.valid & gnss_navpvt::VALID_FULLY_RESOLVED? "true" : "false",
               timestamp.fixType == gnss_navpvt::FIX_TYPE_NO_FIX ? "no-fix" :
               timestamp.fixType == gnss_navpvt::FIX_TYPE_DEAD_RECKONING_ONLY ? "dead-reckoning-only" :
               timestamp.fixType == gnss_navpvt::FIX_TYPE_2D ? "2D" :
               timestamp.fixType == gnss_navpvt::FIX_TYPE_3D ? "3D" :
               timestamp.fixType == gnss_navpvt::FIX_TYPE_GNSS_DEAD_RECKONING_COMBINED ? "GNSS+dead reckoning" :
               timestamp.fixType == gnss_navpvt::FIX_TYPE_TIME_ONLY ? "time-only" : "unknown");
#endif
        gnss_display::rotate_rgb_led();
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