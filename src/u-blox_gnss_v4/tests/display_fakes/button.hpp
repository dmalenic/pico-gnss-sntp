/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <vector>

class Button
{
public:
    explicit Button(const int) {}
    bool read() const { return false; }
};

class Debouncer
{
public:
    bool begin(const std::vector<Button*>&) { return true; }
    int error() const { return 0; }
};

inline Debouncer debouncer;