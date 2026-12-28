/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#pragma once

#include <stdint.h>
#include "pico/stdlib.h"
#include "pimoroni_common.hpp"
#include "debouncer.hpp"

namespace pimoroni
{
    class Button
    {
    public:
        explicit Button(const uint pin, const Polarity polarity = ACTIVE_LOW, const uint32_t repeat_time = 200,
                        const uint32_t hold_time = 1000) :
            pin(pin), polarity(polarity), repeat_time(repeat_time), hold_time(hold_time)
        {
            gpio_set_function(pin, GPIO_FUNC_SIO);
            gpio_set_dir(pin, GPIO_IN);
            if (polarity == ACTIVE_LOW)
            {
                gpio_pull_up(pin);
            }
            else
            {
                gpio_pull_down(pin);
            }
        }

        Button(const Button&) = delete;
        Button(Button&&) = delete;
        Button& operator=(const Button&) = delete;
        Button& operator=(Button&&) = delete;

        virtual ~Button() = default;

        [[nodiscard]] bool raw() const;
        bool read();

    private:
        uint pin;
        Polarity polarity;
        uint32_t repeat_time;
        uint32_t hold_time;
        bool pressed = false;
        bool last_state = false;
        uint32_t pressed_time = 0;
        uint32_t last_time = 0;
        bool debounced = false;
        friend class Debouncer;
    };
}
