/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

namespace wifi_conn
{
    /** Initialize the CYW43 device before configuring lwIP services. */
    bool initialize();

    /** Enable station mode and connect using the configured credentials. */
    bool connect(int n_attempts);
}