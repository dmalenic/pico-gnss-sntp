/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "mock.h"

inline void sleep_ms(const uint32_t ms)
{
    pico_mock::clockUs += static_cast<uint64_t>(ms) * 1000ULL;
}
