/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#pragma once

#include <string_view>

class file_io
{
private:
    void* state;
    size_t filesize = 0;

public:
    explicit file_io(std::string_view path);
    ~file_io();
    size_t seek(size_t pos);
    size_t read(void* buf, size_t len);
    size_t tell();
    bool fail();
};
