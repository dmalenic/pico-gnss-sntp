/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

/**
 * @file
 *
 * @author (c) Damir Maleničić
 *
 * @date 2024-01-06
 *
 * @brief Debounce a group of consecutive GPIO pins using a PIO state machine.
 *
 * @details
 *
 * The PIO program monitors `debouncer_NO_PINS` consecutive GPIO pins, starting at the pin passed to `begin()`.
 * The pin count is defined by `NO_PINS` in `debouncer.pio`; change it there and rebuild to use a different group size.
 *
 * Use the shared `debouncer` instance. `begin()` claims a PIO state machine and starts monitoring the group; `end()`
 * unregisters its callbacks and releases the state machine and PIO program. The pin-based overload chooses the first
 * monitored GPIO directly. The `Button`-based overload chooses the lowest pin in the supplied list and marks buttons
 * inside the resulting monitored range as debounced.
 *
 * A per-pin callback receives that pin's state whenever the PIO program reports a stable group state. It is called for
 * every report, not only when that particular pin changes. The global callback receives the full pin-state bit mask.
 * Both callback types run in the PIO interrupt handler, so keep them short and avoid blocking operations. The first
 * report follows startup and contains the initial stable pin state.
 *
 * @note The default group contains four pins. The monitored range must satisfy
 *       `initial_pin + no_pins() <= RP2040_MAX_NO_PINS` (30 by default). The supported debounce interval is 500 to
 *       30000 microseconds; the default is 5000 microseconds. The divider calculation assumes a 125 MHz system clock.
 *
 *        If you need to debounce a single button you might usi the excellent @code GitJer @endcode library
 *        https://github.com/GitJer/Some_RPI-Pico_stuff/tree/main/Button-debouncer . PIO program is shorter
 *        but requires a state-machine per button.
 *
 * @par API
 *
 * - `no_pins()` returns the number of GPIO pins in the monitored group.
 * - `begin(initial_pin, debounce_time_us)` starts monitoring the consecutive group beginning at `initial_pin`.
 * - `begin(buttons, debounce_time_us)` selects the group from a list of `Button` objects.
 * - `end()` stops monitoring and releases the PIO resources.
 * - `is_active()` and `error()` report whether the debouncer is active and the last error.
 * - `from_pin()` returns the first monitored pin; `to_pin()` returns one past the last monitored pin (exclusive).
 * - `get_pin(pin)` returns the latest state of a monitored pin.
 * - `register_callback(pin, callback)` and `unregister_callback(pin)` manage a callback for one monitored pin.
 * - `register_global_callback(callback)` and `unregister_global_callback()` manage the group-state callback.
 *
 * The class is a singleton: construct and use it through the exported `debouncer` reference. `debouncer_error_t`
 * describes errors reported by `begin()` and `end()`.
 */

#pragma once

#include <vector>

#include "debouncer.pio.h"
#include "button.hpp"

#if !defined RP2040_MAX_NO_PINS
#define RP2040_MAX_NO_PINS  30
#endif

namespace pimoroni
{
    typedef void (*debouncer_callback_t)(uint8_t pin, bool pin_state);
    typedef void (*debouncer_global_callback_t)(uint32_t pin_states);


    class Button; // forward declaration to break circular dependency


    typedef enum
    {
        E_DEBOUNCER_OK = 0,
        E_DEBOUNCER_ALREADY_ACTIVE,
        E_DEBOUNCER_NOT_ACTIVE,
        E_DEBOUNCER_INVALID_INITIAL_PIN,
        E_DEBOUNCER_INVALID_PIN,
        E_DEBOUNCER_PINS_WRAPPING,
        E_DEBOUNCER_DEBOUNCE_TIME_TOO_SHORT,
        E_DEBOUNCER_DEBOUNCE_TIME_TOO_LONG,
    } debouncer_error_t;


    class Debouncer
    {
    public:
        static constexpr uint8_t INVALID_PIN = 255;
        static constexpr uint8_t INVALID_MEMORY_OFFSET = 255;
        static constexpr int INVALID_SM = -1;

        [[nodiscard]] static uint8_t no_pins() { return debouncer_NO_PINS; }

        Debouncer(const Debouncer&) = delete;
        Debouncer(Debouncer&&) = delete;
        Debouncer& operator=(const Debouncer&) = delete;
        Debouncer& operator=(Debouncer&&) = delete;
        void* operator new(size_t) = delete;
        void* operator new[](size_t) = delete;

        bool begin(uint8_t initial_pin, uint32_t debounce_time_us = default_debounce_time_us);
        bool begin(const std::vector<Button*>&, uint32_t debounce_time_us = default_debounce_time_us);
        bool end();
        [[nodiscard]] bool is_active() const { return from_pin_ != INVALID_PIN; }
        [[nodiscard]] debouncer_error_t error() const { return error_; };
        [[nodiscard]] uint8_t from_pin() const { return from_pin_; }
        [[nodiscard]] uint8_t to_pin() const { return to_pin_; }
        [[nodiscard]] bool get_pin(uint8_t pin) const;
        [[nodiscard]] bool register_callback(uint8_t pin, debouncer_callback_t callback) const;
        [[nodiscard]] bool unregister_callback(uint8_t pin) const;
        static void register_global_callback(debouncer_global_callback_t callback);
        static void unregister_global_callback();

    private:
        static constexpr uint32_t default_debounce_time_us = 5000;

        Debouncer() :
            from_pin_(INVALID_PIN),
            to_pin_(INVALID_PIN),
            error_(E_DEBOUNCER_OK)
        {
        };
        virtual ~Debouncer() { if (is_active()) end(); };

        uint8_t from_pin_;
        uint8_t to_pin_;
        debouncer_error_t error_;

        [[nodiscard]] bool is_pin_valid(uint8_t pin) const
        {
            if (pin < from_pin_) return false;
            if (pin >= to_pin_) return false;
            return true;
        }

        static PIO pio;
        static int pio_sm;
        static uint8_t pio_offset;
        static pio_interrupt_source source;

        friend Debouncer& instance();
        friend void on_pioN_irq0();
        friend void init_pio_debouncer_program(uint8_t initial_pin, uint32_t debounce_us);
        friend void remove_pio_debouncer_program();
    };

    extern Debouncer& debouncer;
}
