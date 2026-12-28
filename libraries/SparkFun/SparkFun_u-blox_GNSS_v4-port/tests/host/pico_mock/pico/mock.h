/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

using uint = unsigned int;

struct uart_inst_t
{
    uint8_t id;
};

inline uart_inst_t uart0Instance{0};
inline uart_inst_t uart1Instance{1};
inline uart_inst_t* uart0 = &uart0Instance;
inline uart_inst_t* uart1 = &uart1Instance;

namespace pico_mock
{
    struct UartState
    {
        bool initialized = false;
        bool fifoEnabled = false;
        uint32_t baudRate = 0;
        uint8_t txPin = 0;
        uint8_t rxPin = 0;
        std::vector<uint8_t> transmitted;
        std::deque<uint8_t> received;
        std::function<void(UartState&)> onWrite;
    };

    inline std::array<UartState, 2> uarts;
    inline std::array<int, 32> gpioFunctions{};
    inline std::array<bool, 32> gpioDirections{};
    inline uint64_t clockUs = 0;

    inline void reset()
    {
        uarts = {};
        gpioFunctions = {};
        gpioDirections = {};
        clockUs = 0;
    }

    inline void inject(const uart_inst_t* uart, const uint8_t* data, const size_t length)
    {
        auto& received = uarts[uart->id].received;
        for (size_t i = 0; i < length; ++i)
            received.push_back(data[i]);
    }
} // namespace pico_mock
