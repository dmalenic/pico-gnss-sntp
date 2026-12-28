/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "gnss_pps.hpp"

#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/multicore.h"

#include <cstdint>
#include <cinttypes>

#include "gnss_display.hpp"

#include "gnss_pps.pio.h"
#include "hardware/clocks.h"


namespace gnss_pps
{

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)

#define DEMCR      (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL   (*(volatile uint32_t *)0xE0001000u)

    /**
     * Starts cpu cycle counter
     *
     * It is not available on RP2040 and enables cpu cycle counter only for a core on which it is executed.
     */
    static void cycle_counter_start()
    {
        DEMCR |= (1u << 24); // Enable trace
        DWT_CTRL |= 1u; // Enable cycle counter
    }

#else

    static uint32_t cpu_clock_mhz;
#include <hardware/clocks.h>

    static void cycle_counter_start()
    {
        cpu_clock_mhz = frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS) / 1000;
    }

    uint32_t cycle_counter_read()
    {
        return time_us_32() * cpu_clock_mhz;
    }
#endif

    critical_section_t critical_section_pps_record;
    int32_t cpu_cycle_counter_core_diff;
    pps_record_t pps_record[MAX_PPS_RECORDS] = {};
    static uint32_t pps_record_idx = 0;
    static PpsSnapshot latest_pps_snapshot = {};
    static bool pps_timeout_seen = false;

    bool get_latest_pps_snapshot(PpsSnapshot* snapshot)
    {
        if (snapshot == nullptr)
            return false;

        critical_section_enter_blocking(&critical_section_pps_record);
        *snapshot = latest_pps_snapshot;
        critical_section_exit(&critical_section_pps_record);
        return snapshot->sequence != 0;
    }

    namespace
    {
        void init_pps_pio(gpio_pps_pio_handler_core2_t* pps_pio_handler);
    }

    void initialize(gpio_pps_pio_handler_core2_t* pps_pio_handler)
    {
        // initialize PPS pin
        gpio_init(gnss_pps_pin);
        gpio_set_dir(gnss_pps_pin, false);
        gpio_pull_down(gnss_pps_pin);
        gpio_set_input_hysteresis_enabled(gnss_pps_pin, true);

        critical_section_init(&critical_section_pps_record);

        // initialize PPS PIO
        init_pps_pio(pps_pio_handler);
    }


    namespace
    {
        void init_pps_pio(gpio_pps_pio_handler_core2_t* pps_pio_handler)
        {
            printf("{ event: \"Initializing PIO PPS\" }\n");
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
                    pio_sm_unclaim(pio0, pio_sm); // unclaim pio0 if it has been claimed
                }
                if (pio_sm = pio_claim_unused_sm(pio1, false); pio_sm >= 0 && pio_can_add_program(
                    pio1, &gnss_pps_program))
                {
                    pio_offset = pio_add_program(pio1, &gnss_pps_program);
                    pio = pio1;
                }
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)
                else
                {
                    // try pio2 (available only on Pico2 or Pico2-W)
                    if (pio_sm >= 0)
                    {
                        pio_sm_unclaim(pio1, pio_sm); // unclaim pio1 if it has been claimed
                    }
                    if (pio_sm = pio_claim_unused_sm(pio2, false); pio_sm >= 0 && pio_can_add_program(
                        pio2, &gnss_pps_program))
                    {
                        pio_offset = pio_add_program(pio2, &gnss_pps_program);
                        pio = pio2;
                    }
#endif
                    else
                    {
                        panic("{ fatal: \"Can not find free PIO state machine able to hold GNSS_PPS PIO program.\" }");
                    }
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)
                }
#endif
            }
            printf("{ event: \"Loaded GNSS_PPS PIO program\", pio: \"%s\", state_machine: %d, offset: %d }\n",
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
            printf("{ event: \"Started PPS PIO monitoring on core 2\" }\n");
        }

        bool push_core2_state()
        {
            if (multicore_fifo_wready())
            {
                multicore_fifo_push_blocking_inline(pps_record_idx);
                pps_record_idx = (pps_record_idx + 1) % MAX_PPS_RECORDS;
                return true;
            }
            return false;
        }
    }

    void core2_gnss_pps_pio_handler()
    {
        cycle_counter_start();
        cpu_cycle_counter_core_diff =
            static_cast<int32_t>(cycle_counter_read()) - static_cast<int32_t>(multicore_fifo_pop_blocking_inline());
        const auto pio = reinterpret_cast<PIO>(multicore_fifo_pop_blocking());
        const auto pio_sm = static_cast<int>(multicore_fifo_pop_blocking());

        while (true)
        {
            // initial counter values
            uint32_t prev_pio_ctr = pio_sm_get_blocking(pio, pio_sm);
            uint32_t prev_ccc = cycle_counter_read();
            uint64_t prev_sec_since_boot = time_us_64();

            // at least one PPS signal received since state was UNAVAILABLE
            critical_section_enter_blocking(&critical_section_pps_record);
            critical_section_exit(&critical_section_pps_record);

            while (true)
            {
                const uint32_t curr_pio_ctr = pio_sm_get_blocking(pio, pio_sm);
                const uint32_t curr_ccc = cycle_counter_read();
                const uint64_t curr_sec_since_boot = time_us_64();

                if (curr_sec_since_boot - prev_sec_since_boot >= 1'200'000)
                {
                    critical_section_enter_blocking(&critical_section_pps_record);
                    if (!pps_timeout_seen)
                    {
                        ++latest_pps_snapshot.continuityGeneration;
                        pps_timeout_seen = true;
                    }
                    critical_section_exit(&critical_section_pps_record);
                }
                else
                {
                    // calculate the difference
                    const uint32_t diff_ccc = curr_ccc - prev_ccc;
                    uint32_t diff_pio = prev_pio_ctr - curr_pio_ctr;

                    diff_pio = (diff_pio << 1) + 3;

                    // at least two consecutive PPS signals have been received within the last 0.5-1.5 seconds
                    critical_section_enter_blocking(&critical_section_pps_record);
                    pps_timeout_seen = false;
                    pps_record[pps_record_idx].pio_ticks_per_second = diff_pio;
                    pps_record[pps_record_idx].cpu_cycle_count_per_second = diff_ccc;
                    pps_record[pps_record_idx].last_pps_cycle_count = curr_ccc;
                    pps_record[pps_record_idx].last_pps_us = curr_sec_since_boot;
                    latest_pps_snapshot.lastPpsUs = curr_sec_since_boot;
                    ++latest_pps_snapshot.sequence;
                    critical_section_exit(&critical_section_pps_record);

                    if (!push_core2_state())
                    {
                        break;
                    }
                }
                // prepare for the next round
                prev_ccc = curr_ccc;
                prev_pio_ctr = curr_pio_ctr;
                prev_sec_since_boot = curr_sec_since_boot;
            }
        }
    }
}
