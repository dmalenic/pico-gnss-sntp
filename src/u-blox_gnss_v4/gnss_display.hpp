/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

#include "gnss_display_format.hpp"

namespace gnss_display
{
    /** Start button debouncer PIO program, clear the display, turn on its backlight. */
    void initialize();

    /** Clear the display and show the initial module specific waiting message */
    void show_module_init_status_msg(const char* message);

    /**
     * Store and display a GNSS fix and its timestamp, then print the formatted position to stdout.
     * Latitude and longitude use 10^-7 degrees; altitude is in millimeters.
     */
    void update(const gnss_navpvt::Position& position, const gnss_navpvt::Timestamp& timestamp);

    /** Advance the onboard RGB LED to its next color in the red-green-blue cycle. */
    void rotate_rgb_led();

    /** Read the palette buttons and redraw using the selected green or amber color palette. */
    void handle_button_press();
}