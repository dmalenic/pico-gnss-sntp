#include "gnss_display.hpp"

#include "st7789.hpp"
#include "button.hpp"
#include "rgbled.hpp"
#include "pico_display_28.hpp"
#include "pico_graphics.hpp"
#include "font8_data.hpp"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <vector>

namespace gnss_display
{
    // more information on time zone string:
    // https://ftp.gnu.org/old-gnu/Manuals/glibc-2.2.3/html_node/libc_431.html
    // https://github.com/nayarsystems/posix_tz_db/
    const char TZ_STRING[] = "CET-1CEST,M3.5.0,M10.5.0/3";
    // Test Timezones ----
    // const char TZ_STRING[] = "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45";    // Pacific/Chatham
    // const char TZ_STRING[] = "NZST-12NZDT,M9.5.0,M4.1.0/3";    // Pacific/Auckland
    // const char TZ_STRING[] = "HST10HDT,M3.2.0,M11.1.0";        // America/Adak
    // const char TZ_STRING[] = "ChST-10";     // Pacific/Guam
    // const char TZ_STRING[] = "SST11";       // Pacific/Midway
    // const char TZ_STRING[] = "<+11>-11";    // Pacific/Kosrae
    // const char TZ_STRING[] = "<+12>-12";    // Pacific/Kwajalein
    // const char TZ_STRING[] = "<+13>-13";    // Pacific/Tongatapu
    // const char TZ_STRING[] = "<+14>-14";    // Pacific/Kiritimati
    // ----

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
            Timestamp last_timestamp;
            std::string last_iso8601_text;
            std::string current_timezone;
            std::string last_latitude_text;
            std::string last_longitude_text;
            std::string last_altitude_text;
            pallet_t current_pallet;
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

            graphics.set_font(&font8);
            graphics.set_pen(display_state.current_pallet.gnss_info_color);
            drawTextCentered(display_state.last_iso8601_text, DATE_TOP, 2);
            const int isoTextWidth = graphics.measure_text(display_state.last_iso8601_text, 2);
            drawTextLeft(display_state.current_timezone, DATE_TOP + DATE_HEIGHT, isoTextWidth, 2);

            drawClock(formatClock(display_state.last_timestamp));

            graphics.set_font(&font8);
            graphics.set_pen(display_state.current_pallet.gnss_info_color);
            const int positionWidth = std::max({
                graphics.measure_text(display_state.last_latitude_text, 2),
                graphics.measure_text(display_state.last_longitude_text, 2),
                graphics.measure_text(display_state.last_altitude_text, 2)
            });
            // const int positionLeft = (DISPLAY_WIDTH - positionWidth) / 2;
            drawTextLeft(display_state.last_latitude_text, POSITION_TOP, positionWidth, 2);
            // graphics.text(display_state.last_latitude_text, Point(positionLeft, POSITION_TOP), DISPLAY_WIDTH, 2);
            drawTextLeft(display_state.last_longitude_text, POSITION_TOP + POSITION_LINE_HEIGHT, positionWidth, 2);
            // graphics.text(display_state.last_longitude_text, Point(positionLeft, POSITION_TOP + POSITION_LINE_HEIGHT),
            //               DISPLAY_WIDTH, 2);
            drawTextLeft(display_state.last_altitude_text, POSITION_TOP + 2 * POSITION_LINE_HEIGHT, positionWidth, 2);
            // graphics.text(display_state.last_altitude_text,
            //               Point(positionLeft, POSITION_TOP + 2 * POSITION_LINE_HEIGHT), DISPLAY_WIDTH, 2);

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
            panic("Failed to initialize debouncer. Error code %d.", debouncer.error());
        }
        // debouncer is initialised proceed with display initialisation.
        rgb_led.set_rgb(0, 0, 0);
        display.set_backlight(255);
        graphics.set_pen(background_color);
        graphics.clear();
        graphics.set_pen(startup_info_color);
        graphics.set_font(&font8);
        drawTextCentered("Waiting for GNSS...", 112, 2);
        display.update(&graphics);
    }

    void update(const int32_t latitude, const int32_t longitude, const int32_t altitude, const Timestamp& timestamp)
    {
        display_state.last_timestamp = timestamp;
        const auto iso = formatIso8601andTimezoneName(timestamp);
        display_state.last_iso8601_text = std::get<0>(iso);
        display_state.current_timezone = std::get<1>(iso);
        display_state.last_latitude_text = formatLatitude(latitude);
        display_state.last_longitude_text = formatLongitude(longitude);
        display_state.last_altitude_text = formatAltitude(altitude);
        redraw();

        printf("Raw Lat: %" PRIi32 " Long: %" PRIi32 " (degrees * 10^-7) Alt: %" PRIi32 " [mm] ",
               latitude, longitude, altitude);
        printf("\t;\tProcessed:\t%s %s %s\n",
               formatLatitude(latitude).c_str(),
               formatLongitude(longitude).c_str(),
               formatAltitude(altitude).c_str());
    }

    void rotate_rgb_led()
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
