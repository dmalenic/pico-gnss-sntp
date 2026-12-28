/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "mock.h"

inline uint64_t time_us_64()
{
    pico_mock::clockUs += 1000;
    return pico_mock::clockUs;
}
