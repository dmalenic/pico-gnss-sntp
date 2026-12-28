/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <pico/mock.h>
#include "tests/host/pico_mock/pico/mock.h"

constexpr uint GPIO_OUT = 1;
constexpr uint GPIO_FUNC_UART = 2;

inline void gpio_init(__attribute__((unused))uint pin)
{
}

inline void gpio_set_dir(const uint pin, const uint direction)
{
    pico_mock::gpioDirections[pin] = direction == GPIO_OUT;
}

inline void gpio_put(__attribute__((unused))uint pin, __attribute__((unused))bool high)
{
}

inline void gpio_set_function(const uint pin, const uint function)
{
    pico_mock::gpioFunctions[pin] = static_cast<int>(function);
}
