/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2022 Damir Maleničić
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */
/**
 * @file
 *
 * @author (c) Damir Maleničić
 *
 * @date 2024-01-06
 *
 * @brief A C++ Class and corresponding C API wrapper that implements pin debouncing functionality for Pico using PIO.
 *
 * @details
 *
 * This class debounces a set of consecutive pins using PIO. The number of pins is defined by a constant `debouncer_NO_PINS`
 * declared in `debouncer.pio`. The number of pins can be changed by modifying the constant and recompiling the program.
 *
 * The class exposes Arduino style API, using a singleton pattern and methods `begin()` and `end()`. The `begin()` method
 * initialises the PIO state machine and registers a callback function for each pin. The callback function is called when
 * the pin state changes. The `end()` method unregisters the callback functions and stops the PIO state machine.
 *
 * For C applications, the class exposes C style API, using functions `debouncer_claim()` and `debouncer_unclaim()` which
 * are wrappers for the C++ methods `begin()` and `end()`.
 *
 * @note If your need is to debounce button or two you might be better off using excellent @code GitJer @endcode library
 *   https://github.com/GitJer/Some_RPI-Pico_stuff/tree/main/Button-debouncer . It is shorter but requires a
 *   state-machine per button. My need was different, I needed to debounce at least 4 buttons and use additional PIO
 *   programs that share PIO instance with GitJer's program and compete for PIO state-machines.
 *   I needed at least one completely free PIO instance for other PIO programs.
 *   Whatever your needs are, take a look at GitJer's program it is worth studying his approach.
 *
 * API
 *
 * - `Debouncer()`: Default constructor. It initialises the `from_pin_` to `INVALID_PIN`, `to_pin_` to `INVALID_PIN`, and `error_` to `OK`.
 * - `~Debouncer()`: Destructor. If the debouncer is active, it stops its state machine and removes the PIO program from PIO instance memory.
 * - `no_pins()`: Returns the number of pins defined by `debouncer_NO_PINS`.
 * - `begin(uint8_t initial_pin, uint32_t debounce_time_us)`: Initialises the debouncer with the specified initial pin and debounce time. Returns `true` if successful, `false` otherwise.
 * - `end()`: stops the debouncer state machine operation. Returns `true` if successful, `false` otherwise.
 * - `is_active() const`: Checks if the debouncer is active. Returns `true` if active, `false` otherwise.
 * - `error() const`: Returns the last error.
 * - `from_pin() const`: Returns the initial pin used to start the debouncer.
 * - `to_pin() const`: Returns the final pin used by the debouncer.
 * - `get_pin(uint8_t pin)`: Returns the state of the specified pin.
 * - `register_callback(uint8_t pin, debouncer_callback_t callback)`: Registers a callback function for the specified pin. Returns `true` if successful, `false` otherwise.
 * - `unregister_callback(uint8_t pin)`: Unregisters the callback function for the specified pin. Returns `true` if successful, `false` otherwise.
 * - `register_global_callback(debouncer_global_callback_t callback)`: Registers a global callback function.
 * - `unregister_global_callback()`: Unregisters the global callback function.
 *
 * The `debouncer_error_t` is an enum used to represent the error of the debouncer.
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
