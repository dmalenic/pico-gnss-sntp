#pragma once

#include "gnss_display_format.hpp"
#include "pico/types.h"

namespace gnss_display
{
    /** Clear the display, turn on its backlight, and show the initial waiting message. */
    void initialize();

    /**
     * Store and display a GNSS fix and its timestamp, then print the formatted position to stdout.
     * Latitude and longitude use 10^-7 degrees; altitude is in millimeters.
     */
    void update(int32_t latitude, int32_t longitude, int32_t altitude, const Timestamp& timestamp);

    /** Advance the onboard RGB LED to its next color in the red-green-blue cycle. */
    void rotate_rgb_led();

    /** Read the palette buttons and redraw using the selected green or amber color palette. */
    void handle_button_press();
}
