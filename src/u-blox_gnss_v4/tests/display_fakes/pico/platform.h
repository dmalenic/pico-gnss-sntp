/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <cstdlib>

#define __not_in_flash_func(function) function

[[noreturn]] inline void panic(const char*, ...)
{
    std::abort();
}