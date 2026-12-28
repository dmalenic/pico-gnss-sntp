/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "pico/critical_section.h"
#include "pico/types.h"

namespace gnss_pps
{
    constexpr uint gnss_pps_pin = 2;

    typedef void (gpio_pps_pio_handler_core2_t)();
    /**
     * Initialises core 2 to process PIO program output.
     *
     * Starts core 2 with a function that processes output from PIO program that monitors PPS pin.
     * The core 2 program writes its output to a shared circular buffer and passes the pointer with the last written
     * record to core 1 using multicore FIFO.
     */
    void initialize(gpio_pps_pio_handler_core2_t* pps_pio_handler);

    /**
     * The code that runs on core 2 and processes the output from PPS PIO program.
     *
     * This code reads PPS counter, current clock tick counter, the current number of seconds since boot, and
     * populates `pps_state` record.
     */
    void core2_gnss_pps_pio_handler();

    /**
     * The last PPS signal processing record
     */
    typedef struct pps_record
    {
        /// the difference between two last PIO tick values (valid if state is RUNNING)
        uint32_t pio_ticks_per_second;
        /// the difference between two last CPU tick values (valid if state is RUNNING)
        uint32_t cpu_cycle_count_per_second;
        /// the cpu_cycle count when the last pps value is received (within 50 cpu cycles)
        uint32_t last_pps_cycle_count;
        /// the cpu_cycle_count when the last GNSS NAVPVT message is received
        uint32_t last_navpvt_cycle_count;
        /// the last microsecond since boot when the valid PPS signal has been received
        uint64_t last_pps_us;
        /// the last microsecond since boot when the valid GNSS NAVPVT message has been received
        uint64_t last_navpvt_us;
    } pps_record_t;

    /** A consistent snapshot of PPS timing and continuity state. */
    struct PpsSnapshot
    {
        uint64_t lastPpsUs;
        uint64_t sequence;
        uint32_t continuityGeneration;
    };

    /** Copy the latest PPS snapshot; false is returned before the first qualified pulse. */
    bool get_latest_pps_snapshot(PpsSnapshot* snapshot);

    /// difference between cpu cycle counters on core 1 and core 2 (determined on core 2 start)
    extern int32_t cpu_cycle_counter_core_diff;
    /// critical section to protect writing/reading pps_record
    extern critical_section_t critical_section_pps_record;

    constexpr uint32_t MAX_PPS_RECORDS = 4;
    extern pps_record_t pps_record[MAX_PPS_RECORDS];
    uint32_t get_cpu_frequency_hz();


#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)

#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)

    /**
     * Returns the current value of cpu core cycle counter.
     * @return core cycle counter value
     */
    inline uint32_t cycle_counter_read()
    {
        return DWT_CYCCNT;
    }
#else
    /**
     * Returns the approximation of current value of a core cycle counter.
     *
     * Note: RP2040 does not have a core cycle counter so the value is approximated by multiplying the `time_us_32()`
     * with CPU clock frequency in MHz with significantly reduced accuracy. Luckily the actual time evaluation uses
     * PIO, and the cpu cycle clock is just for statistics.
     *
     * @return core cycle counter value
     */
    uint32_t cycle_counter_read();
#endif
}