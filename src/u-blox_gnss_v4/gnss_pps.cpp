#include "gnss_pps.hpp"

#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/multicore.h"

#include <cstdint>
#include <cinttypes>
#include <complex>

#include "gnss_display.hpp"

#if defined(CURRENT_TARGET_PICO2_W)
#include "gnss_pps.pio.h"
#endif


namespace gnss_pps
{
#if defined(CURRENT_TARGET_PICO2_W)
    pps_record_t last_pps_record = {
        .state = UNAVAILABLE,
        .cpu_cycle_count_per_second = 0,
        .pio_ticks_per_second = 0,
        .last_pps_cycle_count = 0,
        .last_pps_seconds = 0,
    };

    namespace
    {
        void init_pps_pio(gpio_pps_pio_handler_core2_t* pps_pio_handler);
    }

    void initialize(gpio_pps_pio_handler_core2_t* pps_pio_handler)
#else
    void initialize(gpio_pps_irq_callback_t * callback)
#endif
    {
        // initialize PPS pin
        gpio_init(gnss_pps_pin);
        gpio_set_dir(gnss_pps_pin, false);
        gpio_pull_down(gnss_pps_pin);
        gpio_set_input_hysteresis_enabled(gnss_pps_pin, true);

#if defined(CURRENT_TARGET_PICO2_W)
        // initialize PPS PIO
        init_pps_pio(pps_pio_handler);
#else

        // Enable interrupts for the GPIO pin. Note: Currently the GPIO parameter is ignored,
        // and this callback will be called for any enabled GPIO IRQ on any pin
        gpio_set_irq_enabled_with_callback(gnss_pps_pin, GPIO_IRQ_EDGE_RISE, true, callback); //#warning "Using Pico"
#endif
    }


#if defined(CURRENT_TARGET_PICO2_W)
    namespace
    {
        void init_pps_pio(gpio_pps_pio_handler_core2_t* pps_pio_handler)
        {
            printf("Initializing PIO PPS\n");
            int pio_sm, pio_offset;
            PIO pio;

            // find a PIO instance with a free state machine that has enough memory to hold the program
            if (pio_sm = pio_claim_unused_sm(pio0, false); pio_sm >= 0 && pio_can_add_program(pio0, &gnss_pps_program))
            {
                // try pio0
                pio_offset = pio_add_program(pio0, &gnss_pps_program);
                pio = pio0;
            }
            else
            {
                // try pio1
                if (pio_sm >= 0)
                {
                    pio_claim_unused_sm(pio0, pio_sm);
                }
                if (pio_sm = pio_claim_unused_sm(pio1, false); pio_sm >= 0 && pio_can_add_program(
                    pio1, &gnss_pps_program))
                {
                    pio_offset = pio_add_program(pio1, &gnss_pps_program);
                    pio = pio1;
                }
                else
                {
                    // try pio2
                    if (pio_sm >= 0)
                    {
                        pio_claim_unused_sm(pio1, pio_sm);
                    }
                    if (pio_sm = pio_claim_unused_sm(pio2, false); pio_sm >= 0 && pio_can_add_program(
                        pio2, &gnss_pps_program))
                    {
                        pio_offset = pio_add_program(pio2, &gnss_pps_program);
                        pio = pio2;
                    }
                    else
                    {
                        panic("Can not find free PIO state machine able to hold GNSS_PPS PIO program");
                    }
                }
            }
            printf("Loaded GNSS_PPS PIO program to %s, state machine %d, offset %d",
                   pio == pio0 ? "pio0" : pio == pio1 ? "pio1" : "pio2", pio_sm, pio_offset);

            // configure PIO state machine
            pio_sm_config c = gnss_pps_program_get_default_config(pio_offset);
            sm_config_set_in_pins(&c, gnss_pps_pin);
            sm_config_set_jmp_pin(&c, gnss_pps_pin);
            sm_config_set_clkdiv_int_frac(&c, 1, 0);
            pio_sm_init(pio, pio_sm, pio_offset, &c);

            // start PIO state machine
            pio_sm_set_enabled(pio, pio_sm, true);

            // start 2nd core to monitor PPS pin PIO program output
            multicore_launch_core1(pps_pio_handler);
            // push cycle counter value
            cycle_counter_start();
            multicore_fifo_push_blocking_inline(cycle_counter_read());
            // push pio and sm information
            multicore_fifo_push_blocking_inline(reinterpret_cast<uint32_t>(pio));
            multicore_fifo_push_blocking_inline(static_cast<uint32_t>(pio_sm));
            printf("Started PPS PIO monitoring on core 2\n");
        }

        bool push_core2_state()
        {
            if (multicore_fifo_wready())
            {
                multicore_fifo_push_blocking_inline(last_pps_record.last_pps_seconds);
                return true;
            }
            printf("\nCore 1 is blocking multiprocessor FIFO.\n\n");
            return false;
        }
    }

    void core2_gnss_pps_pio_handler()
    {
        cycle_counter_start();
        last_pps_record.cpu_cycle_counter_core_diff =
            static_cast<int32_t>(cycle_counter_read()) - static_cast<int32_t>(multicore_fifo_pop_blocking_inline());
        const auto pio = reinterpret_cast<PIO>(multicore_fifo_pop_blocking());
        const auto pio_sm = static_cast<int>(multicore_fifo_pop_blocking());

        while (true)
        {
            // initial counter values
            uint32_t prev_pio_ctr = pio_sm_get_blocking(pio, pio_sm);
            uint32_t prev_ccc = cycle_counter_read();
            uint64_t prev_sec_since_boot = secs_since_boot();

            // at least one PPS signal received since state was UNAVAILABLE
            last_pps_record.state = STARTING;

            while (true)
            {
                static int32_t max_delta = 0;
                const uint32_t curr_pio_ctr = pio_sm_get_blocking(pio, pio_sm);
                const uint32_t curr_ccc = cycle_counter_read();
                const uint64_t curr_sec_since_boot = secs_since_boot();

                if (curr_sec_since_boot - prev_sec_since_boot >= 2)
                {
                    printf("\nSatellite signals too weak for GNSS module to generate accurate PPS signal.\n\n");
                    last_pps_record.state = UNAVAILABLE;
                    push_core2_state();
                }
                else
                {
                    // calculate the difference
                    const uint32_t diff_ccc = curr_ccc - prev_ccc;
                    uint32_t diff_pio = prev_pio_ctr - curr_pio_ctr;

                    diff_pio = (diff_pio << 1) + 3;
                    // PIO ticks happen every second cpu clock cycle plus 3 cycles data sending overhead.
                    const auto delta = static_cast<int32_t>(diff_ccc - diff_pio);
                    if (delta > max_delta)
                    {
                        max_delta = delta;
                    }

                    // at least two consecutive PPS signals have been received within the last 0.5-1.5 seconds
                    last_pps_record = {
                        .state = RUNNING,
                        .cpu_cycle_count_per_second = diff_ccc,
                        .pio_ticks_per_second = diff_pio,
                        .last_pps_cycle_count = curr_ccc,
                        .last_pps_seconds = static_cast<uint32_t>(curr_sec_since_boot),
                    };
                    if (!push_core2_state())
                    {
                        last_pps_record.state = UNAVAILABLE;
                        break;
                    }

                    // some statistics
                    printf("difference PIO: %" PRIu32 "\tcycle counter: %" PRIu32 "\tdifference: %" PRIi32 "\t"
                           "max difference: %" PRIi32 "\tprevious second: %llu\tcurrent second: %llu\n",
                           diff_pio, diff_ccc, delta, max_delta, prev_sec_since_boot, curr_sec_since_boot);
                }
                // prepare for the next round
                prev_ccc = curr_ccc;
                prev_pio_ctr = curr_pio_ctr;
                prev_sec_since_boot = curr_sec_since_boot;
            }
        }
    }
#endif
}
