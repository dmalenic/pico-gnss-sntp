/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <pico/mock.h>

enum uart_parity_t
{
    UART_PARITY_NONE
};

inline uint uart_init(const uart_inst_t* uart, const uint baudRate)
{
    auto& state = pico_mock::uarts[uart->id];
    state.initialized = true;
    state.baudRate = baudRate;
    return baudRate;
}

inline void uart_set_format(uart_inst_t*, uint, uint, uart_parity_t)
{
}

inline void uart_set_fifo_enabled(const uart_inst_t* uart, const bool enabled)
{
    pico_mock::uarts[uart->id].fifoEnabled = enabled;
}

inline bool uart_is_readable(const uart_inst_t* uart) { return !pico_mock::uarts[uart->id].received.empty(); }

inline int uart_getc(const uart_inst_t* uart)
{
    auto& received = pico_mock::uarts[uart->id].received;
    if (received.empty())
        return -1;
    const uint8_t byte = received.front();
    received.pop_front();
    return byte;
}

inline void uart_write_blocking(const uart_inst_t* uart, const uint8_t* data, const size_t length)
{
    auto& state = pico_mock::uarts[uart->id];
    state.transmitted.insert(state.transmitted.end(), data, data + length);
    if (state.onWrite)
        state.onWrite(state);
}

inline void uart_putc_raw(const uart_inst_t* uart, const char c)
{
    const uint8_t byte = static_cast<uint8_t>(c);
    uart_write_blocking(uart, &byte, 1);
}

inline void uart_puts(const uart_inst_t* uart, const char* text)
{
    while (*text != '\0')
        uart_putc_raw(uart, *text++);
}
