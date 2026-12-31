/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "gnss_display.hpp"

#include "st7789.hpp"
#include "button.hpp"
#include "rgbled.hpp"
#include "pico_display_28.hpp"
#include "pico_graphics.hpp"
#include "font8_data.hpp"
#include "pico/platform.h"

#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
#include "lwip_sntp_client_conn.hpp"
#endif

#include <algorithm>
#include <array>
#include <cinttypes>
#include <vector>

namespace gnss_display
{
    namespace
    {
        enum RGB_led_wheel
        {
            RED,
            GREEN,
            BLUE
        };

        typedef struct pallet
        {
            int clock_digits_color;
            int gnss_info_color;
        } pallet_t;

        typedef struct state
        {
            gnss_navpvt::Timestamp last_timestamp;
            std::string timezone_string;
            std::string last_iso8601_text;
            std::string current_timezone;
            std::string last_latitude_text;
            std::string last_longitude_text;
            std::string last_altitude_text;
            std::string sntp_server_address;
            pallet_t current_pallet;
            bool position_valid = false;
            bool timestamp_valid = false;
            bool sntp_client_mode = false;
        } display_state_t;
    }

    namespace
    {
        using namespace pimoroni;

        ST7789 display(PicoDisplay28::WIDTH, PicoDisplay28::HEIGHT, ROTATE_0, false, get_spi_pins(BG_SPI_FRONT));
        PicoGraphics_PenRGB332 graphics(display.width, display.height, nullptr);

        const pallet_t pallet_green = {
            .clock_digits_color = graphics.create_pen(70, 220, 180),
            .gnss_info_color = graphics.create_pen(27, 120, 83)
        };
        const pallet_t pallet_amber = {
            .clock_digits_color = graphics.create_pen(220, 180, 70),
            .gnss_info_color = graphics.create_pen(120, 83, 27)
        };

        RGBLED rgb_led(PicoDisplay28::LED_R, PicoDisplay28::LED_G, PicoDisplay28::LED_B);
        Button button_a(PicoDisplay28::A);
        Button button_b(PicoDisplay28::B);
        display_state_t display_state = {.current_pallet = pallet_green};

        const int background_color = graphics.create_pen(5, 12, 24);
        const int startup_info_color = graphics.create_pen(230, 245, 255);

        constexpr int digitWidth = 38;
        constexpr int digitHeight = CLOCK_HEIGHT;
        constexpr int segmentThickness = 8;
        constexpr int digitGap = 6;
        constexpr int colonWidth = 10;
        constexpr int colonGap = 5;

        const std::array<uint8_t, 10> digitSegments = {
            0b1111110, 0b0110000, 0b1101101, 0b1111001, 0b0110011,
            0b1011011, 0b1011111, 0b1110000, 0b1111111, 0b1111011
        };

        /** Draw one horizontal clock segment at the given top-left coordinate. */
        void drawHorizontalSegment(const int x, const int y)
        {
            const int bodyLeft = x + segmentThickness / 2;
            const int bodyRight = x + digitWidth - segmentThickness / 2;
            graphics.circle(Point(bodyLeft, y + segmentThickness / 2), segmentThickness / 2);
            graphics.rectangle(Rect(bodyLeft, y, bodyRight - bodyLeft + 1, segmentThickness + 1));
            graphics.circle(Point(bodyRight, y + segmentThickness / 2), segmentThickness / 2);
        }

        /** Draw one vertical clock segment between the supplied y coordinates. */
        void drawVerticalSegment(const int x, const int y1, const int y2)
        {
            const int bodyTop = y1 + segmentThickness / 2;
            const int bodyBottom = y2 - segmentThickness / 2;
            graphics.circle(Point(x + segmentThickness / 2, bodyTop), segmentThickness / 2);
            graphics.rectangle(Rect(x, bodyTop, segmentThickness + 1, bodyBottom - bodyTop + 1));
            graphics.circle(Point(x + segmentThickness / 2, bodyBottom), segmentThickness / 2);
        }

        /** Draw the seven-segment representation of a decimal digit at x. */
        void drawDigit(const int digit, const int x)
        {
            constexpr int y = CLOCK_TOP;
            constexpr int middle = y + digitHeight / 2 - segmentThickness / 2;
            constexpr int bottom = y + digitHeight - segmentThickness;
            const int right = x + digitWidth - segmentThickness;
            const uint8_t segments = digitSegments[static_cast<size_t>(digit)];

            if (segments & 0b1000000) drawHorizontalSegment(x, y);
            if (segments & 0b0100000) drawVerticalSegment(right, y, middle + segmentThickness);
            if (segments & 0b0010000) drawVerticalSegment(right, middle, bottom + segmentThickness);
            if (segments & 0b0001000) drawHorizontalSegment(x, bottom);
            if (segments & 0b0000100) drawVerticalSegment(x, middle, bottom + segmentThickness);
            if (segments & 0b0000010) drawVerticalSegment(x, y, middle + segmentThickness);
            if (segments & 0b0000001) drawHorizontalSegment(x, middle);
        }

        /** Draw a centered HH:MM:SS clock using the currently selected clock color. */
        void drawClock(const std::string& time)
        {
            constexpr int totalWidth = 6 * digitWidth + 5 * digitGap + 2 * (colonWidth + 2 * colonGap);
            int x = (DISPLAY_WIDTH - totalWidth) / 2;
            graphics.set_pen(display_state.current_pallet.clock_digits_color);
            for (char i : time)
            {
                if (i == ':')
                {
                    graphics.set_pen(display_state.current_pallet.clock_digits_color);
                    graphics.circle(Point(x + colonWidth / 2 + 1, CLOCK_TOP + 40), segmentThickness / 2);
                    graphics.circle(Point(x + colonWidth / 2 + 1, CLOCK_TOP + 80), segmentThickness / 2);
                    x += colonWidth + 2 * colonGap;
                }
                else
                {
                    drawDigit(i - '0', x);
                    x += digitWidth + digitGap;
                }
            }
        }

        /** Draw text left aligned horizontally at x, y using the current font and the given scale. */
        void drawTextLeftAligned(const std::string& text, const int x, const int y, const float scale)
        {
            graphics.text(text, Point(x, y), DISPLAY_WIDTH, scale);
        }

        /** Draw text centered horizontally at y using the current font and the given scale. */
        void drawTextCentered(const std::string& text, const int y, const float scale)
        {
            const int textWidth = graphics.measure_text(text, scale);
            graphics.text(text, Point((DISPLAY_WIDTH - textWidth) / 2, y), DISPLAY_WIDTH, scale);
        }

        /** Draw text centered horizontally at y using the current font and the given scale. */
        void drawTextLeft(const std::string& text, const int y, const int textWidth, const float scale)
        {
            const int positionLeft = (DISPLAY_WIDTH - textWidth) / 2;
            graphics.text(text, Point(positionLeft, y), DISPLAY_WIDTH, scale);
        }

        /** Redraw the timestamp, clock, and position fields from the current display state. */
        void redraw()
        {
            graphics.set_pen(background_color);
            graphics.clear();

            if (display_state.timestamp_valid)
            {
                graphics.set_font(&font8);
                graphics.set_pen(display_state.current_pallet.gnss_info_color);
                drawTextLeftAligned(display_state.last_iso8601_text, ISO_DATE_LEFT, DATE_TOP, 2);
                drawTextLeftAligned(display_state.current_timezone, ISO_DATE_LEFT, DATE_TOP + DATE_HEIGHT, 2);

                drawClock(formatClock(display_state.last_timestamp, display_state.timezone_string.c_str()));
            }

            if (display_state.position_valid)
            {
                graphics.set_font(&font8);
                graphics.set_pen(display_state.current_pallet.gnss_info_color);
                // determine the positionWidth on the first call and add 10% compensation for proportional font
                static const int positionWidth = std::max({
                    graphics.measure_text(display_state.last_latitude_text, 2),
                    graphics.measure_text(display_state.last_longitude_text, 2),
                    graphics.measure_text(display_state.last_altitude_text, 2)
                }) * 11 / 10;
                drawTextLeft(display_state.last_latitude_text, POSITION_TOP, positionWidth, 2);
                drawTextLeft(display_state.last_longitude_text, POSITION_TOP + POSITION_LINE_HEIGHT, positionWidth, 2);
                drawTextLeft(display_state.last_altitude_text, POSITION_TOP + 2 * POSITION_LINE_HEIGHT, positionWidth,
                             2);
            }
            else if (display_state.sntp_client_mode)
            {
                graphics.set_font(&font8);
                graphics.set_pen(display_state.current_pallet.gnss_info_color);
                const std::string serverLabel = display_state.sntp_server_address.empty()
                                                    ? "NTP pending"
                                                    : "NTP " + display_state.sntp_server_address;
                drawTextCentered(serverLabel, POSITION_TOP + POSITION_LINE_HEIGHT, 2);
            }

            display.update(&graphics);
        }
    }

    void initialize()
    {
        // if the debouncer initialisation failed, we cannot continue.
        // the visual confirmation is bright RGBLED
        if (const std::vector buttons = {&button_a, &button_b};
            !debouncer.begin(buttons))
        {
            panic("{ fatal: \"Failed to initialize debouncer. Error code %d.\" }", debouncer.error());
        }
        // debouncer is initialised proceed with display initialisation.
        rgb_led.set_rgb(0, 0, 0);
        display.set_backlight(255);
        graphics.set_pen(background_color);
        graphics.clear();
        graphics.set_pen(startup_info_color);
        graphics.set_font(&font8);
    }

    void show_module_init_status_msg(const char* message)
    {
        graphics.set_pen(background_color);
        graphics.clear();
        graphics.set_pen(startup_info_color);
        graphics.set_font(&font8);
        drawTextCentered(message, 112, 2);
        display.update(&graphics);
    }

    void update(const ::gnss_navpvt::Position& position, const gnss_navpvt::Timestamp& timestamp)
    {
        display_state.sntp_client_mode = false;
        display_state.timestamp_valid = true;
        display_state.last_timestamp = timestamp;
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
        display_state.timezone_string = lwip_sntp_cli::timezone_string();
#else
        display_state.timezone_string = gnss_navpvt::TZ_STRING;
#endif
        const auto iso = formatIso8601andTimezoneName(timestamp, display_state.timezone_string.c_str());
        display_state.last_iso8601_text = std::get < 0 > (iso);
        display_state.current_timezone = std::get < 1 > (iso);
        display_state.position_valid = position.valid;
        if (display_state.position_valid)
        {
            display_state.last_latitude_text = formatLatitude(position.latitude);
            display_state.last_longitude_text = formatLongitude(position.longitude);
            display_state.last_altitude_text = formatAltitude(position.altitude);
        }
        redraw();
    }

    void update_sntp_client(const gnss_navpvt::Timestamp& timestamp, const bool timestamp_valid,
                            const std::string& server_address)
    {
        display_state.sntp_client_mode = true;
        display_state.timestamp_valid = timestamp_valid;
        display_state.position_valid = false;
        display_state.sntp_server_address = server_address;
        if (timestamp_valid)
        {
            display_state.last_timestamp = timestamp;
#if defined(CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
            display_state.timezone_string = lwip_sntp_cli::timezone_string();
#else
            display_state.timezone_string = gnss_navpvt::TZ_STRING;
#endif
            const auto iso = formatIso8601andTimezoneName(timestamp, display_state.timezone_string.c_str());
            display_state.last_iso8601_text = std::get < 0 > (iso);
            display_state.current_timezone = std::get < 1 > (iso);
        }
        redraw();
    }

    void __not_in_flash_func(rotate_rgb_led)()
    {
        static RGB_led_wheel rgb_led_wheel = RED;
        switch (rgb_led_wheel)
        {
        case RED:
            rgb_led.set_rgb(64, 0, 0);
            rgb_led_wheel = GREEN;
            break;

        case GREEN:
            rgb_led.set_rgb(0, 48, 0);
            rgb_led_wheel = BLUE;
            break;

        case BLUE:
            rgb_led.set_rgb(0, 0, 96);
            rgb_led_wheel = RED;
            break;
        }
    }

    void handle_button_press()
    {
        if (button_a.read())
        {
            display_state.current_pallet = pallet_green;
            redraw();
        }
        else if (button_b.read())
        {
            display_state.current_pallet = pallet_amber;
            redraw();
        }
    }
}