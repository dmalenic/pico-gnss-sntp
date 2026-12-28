/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include <string>

namespace lwip_dhcp_timezone
{
    /** Clear any timezone learned from a previous DHCP discovery. */
    void reset();

    /** Return the validated DHCP timezone, or the built-in timezone fallback. */
    std::string get();
}