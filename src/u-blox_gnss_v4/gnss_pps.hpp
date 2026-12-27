#pragma once

#include "pico/types.h"
#include "hardware/timer.h"

namespace gnss_pps
{
    constexpr uint gnss_pps_pin = 2;

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)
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
     * PPS signal state
     */
    typedef enum pps_state
    {
        UNAVAILABLE, ///< no PPS signal for more than 1100ms
        STARTING, ///< received 1st PPS signal, waiting for the 2nd to determine the CPU ticks discrepancy
        RUNNING ///< regularly receiving PPS signal and determining CPU ticks discrepancy
    } pps_state_t;

    /**
     * The last PPS signal processing record
     */
    typedef struct pps_record
    {
        /// the difference between two last CPU tick values (valid if state is RUNNING)
        uint32_t cpu_cycle_count_per_second;
        /// the difference between two last PIO tick values (valid if state is RUNNING)
        uint32_t pio_ticks_per_second;
        /// the cpu_cycle count when the last pps value is received (within 50 cpu cycles)
        uint32_t last_pps_cycle_count;
        /// the cpu_cycle_count when the last GNSS NAVPVT message is received
        uint32_t last_navpvt_cycle_count;
        /// the last microsecond since boot when the valid PPS signal has been received
        uint64_t last_pps_us;
        /// the last microsecond since boot when the valid GNSS NAVPVT message has been received
        uint64_t last_navpvt_us;
    } pps_record_t;
    /// difference between cpu cycle counters on core 1 and core 2 (set on core 2 start and never change)
    extern int32_t cpu_cycle_counter_core_diff;
    /// the state of PPS reception
    extern pps_state_t pps_state;

    constexpr uint32_t MAX_PPS_RECORDS = 4;
    extern pps_record_t pps_record[MAX_PPS_RECORDS];

#else

    /**
     * PPS pin interrupt handler
     */
    void gpio_pps_irq_callback(const uint gpio, const uint32_t events);

    typedef void (gpio_pps_irq_callback_t)(uint gpio, uint32_t events);
    /**
     * Initializes PPS interrupt handling for the GNSS PPS GPIO pin.
     *
     * Enables rising-edge GPIO interrupts on the configured GNSS PPS pin and
     * registers the callback to be invoked when GPIO interrupt events occur.
     * The callback should inspect its GPIO and event arguments if it needs to
     * distinguish PPS interrupts from other enabled GPIO interrupts.
     *
     * @param callback Pointer to the GPIO interrupt callback function to register.
     */
    void initialize(gpio_pps_irq_callback_t* callback);
#endif

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO2)

#define DEMCR      (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL   (*(volatile uint32_t *)0xE0001000u)
#define DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)

    /**
     * Starts cpu cycle counter
     *
     * It is not available on RP2040 and enables cpu cycle counter only for a core on which it is executed.
     */
    inline void cycle_counter_start()
    {
        DEMCR |= (1u << 24); // Enable trace
        DWT_CTRL |= 1u; // Enable cycle counter
    }

    /**
     * Returns the current value of cpu cycle counter or a core on which it is executed.
     * @return core cycle counter value
     */
    inline uint32_t cycle_counter_read()
    {
        return DWT_CYCCNT;
    }

#else
    inline void cycle_counter_init()
    {
    }

    inline uint32_t cycle_counter_read() { return 0; }
#endif
}