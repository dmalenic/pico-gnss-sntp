#include "SparkFun_u-blox_GNSS_v4.h"
#include "gnss_display.hpp"
#include "gnss_pps.hpp"
#include <pico/float.h>
#include <cmath>

#include "pico/multicore.h"

static SFE_UBLOX_GNSS gnss;

#if !defined(CURRENT_TARGET_PICO2_W)
/// The GPIO callback function to handle interrupts
static void gpio_pps_irq_callback(const uint gpio, __attribute__((unused)) const uint32_t events)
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

    // gnss.enableDebugging(); // Uncomment this line to enable helpful debug messages on stdout

    // Pico uart0 TX=GP0 and RX=GP1 on RP2040 Pico boards.
    // Pico uart1 TX=GP8 and RX=GP9 on RP2040 Pico boards - needed if stdio is configured over uart0.
    while (!gnss.begin(uart0, 38400, 0, 1))
    {
        printf("u-blox GNSS not detected. Retrying...");
        sleep_ms(1000);
    }

    gnss.setUART1Output(COM_TYPE_UBX); //Set the UART1 port to output UBX only (turn off NMEA noise)

    //gnss.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT); //Optional: save (only) the communications port settings to flash and BBR
}

/**
 * The program control loop.
 *
 * The main function calls this function in an infinite loop.
 */
static void loop()
{
    if (gnss.getNAVPVT())
    {
#if defined(CURRENT_TARGET_PICO2_W)
        const uint32_t gnss_read_cpu_ticks = gnss_pps::cycle_counter_read();
        const int32_t nanosecond_correction = gnss.getNanosecond();

        if (multicore_fifo_rvalid())
        {
            multicore_fifo_pop_blocking_inline();
            if (gnss_pps::last_pps_record.state == gnss_pps::RUNNING)
            {
                printf("cycle count difference: %" PRIi32
                       "\tcycle count for the last PPS signal %" PRIu32
                       "\tcycle count for the last NAVPVT read %" PRIu32
                       "\tnanoseconds correction: %" PRIi32 "\n",
                       gnss_pps::last_pps_record.cpu_cycle_counter_core_diff,
                       gnss_pps::last_pps_record.last_pps_cycle_count,
                       gnss_read_cpu_ticks,
                       nanosecond_correction);
            }
            else
            {
                switch (gnss_pps::last_pps_record.state)
                {
                case gnss_pps::UNAVAILABLE: printf("\nGNS PPS last record state: UNAVAILABLE.\n\n");
                    break;
                case gnss_pps::STARTING: printf("\nGNS PPS last record state: STARTING\n\n");
                    break;
                default: printf("GNS PPS last record state: RUNNING\n");
                    break;
                }
            }
            gnss_display::rotate_rgb_led();
        }
#endif

        const int32_t latitude = gnss.getLatitude();
        const int32_t longitude = gnss.getLongitude();
        const int32_t altitude = gnss.getAltitudeMSL(); // Altitude above Mean Sea Level

        const gnss_display::Timestamp timestamp = {
            gnss.getYear(),
            gnss.getMonth(),
            gnss.getDay(),
            gnss.getHour(),
            gnss.getMinute(),
            gnss.getSecond(),
            gnss.getNanosecond(),
            gnss.getTimeValid()
        };

        gnss_display::update(latitude, longitude, altitude, timestamp);
    }
    gnss_display::handle_button_press();
}

__attribute__((noreturn))
int main(__attribute__((unused)) int argc, __attribute__((unused)) char* argv[])
{
    setup();
    while (true)
    {
        loop();
    }
}
