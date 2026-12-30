# Waveshare Pico LCD 2 <!-- omit in toc -->

Waveshare Pico LCD 2 uses the same grqphic chip ST7789 as the Pimoroni Pico Display Pack 2.8".
It offers 320x240 IPS LCD screen and four switches but no RGB LED!

- [Example Program](#example-program)
- [Function Reference](#function-reference)
  - [PicoGraphics](#picographics)
  - [ST7789](#st7789)

## Example Program

The following example sets up Pico LCD 2 Display, displays some basic demo text and graphics.

```c++
#include "st7789.hpp"
#include "pico_graphics.hpp"
#include "button.hpp"
#include "pico_lcd_2.hpp"

// Display driver
static pimoroni::ST7789 st7789(waveshare::PicoLcd2::WIDTH, waveshare::PicoLcd2::HEIGHT, pimoroni::ROTATE_0, false, waveshare::LCD2_SPI_PINS);

// Graphics library - in RGB332 mode you get 256 colours and optional dithering for 75K RAM.
static pimoroni::PicoGraphics_PenRGB332 graphics(st7789.width, st7789.height, nullptr);

// And each button
static pimoroni::Button button_0(waveshare::PicoLcd2::Key0);
static pimoroni::Button button_1(waveshare::PicoLcd2::Key1);
static pimoroni::Button button_2(waveshare::PicoLcd2::Key2);
static pimoroni::Button button_3(waveshare::PicoLcd2::Key3);

int main() {

    // set the backlight to a value between 0 and 255
    // the backlight is driven via PWM and is gamma corrected by our
    // library to give a gorgeous linear brightness range.
    st7789.set_backlight(100);

    while(true) {
        uint8_t r = 0, g = 0, b = 0;

        // detect if the A button is pressed (could be A, B, X, or Y)
        if(button_0.raw()) {
            // set color
            r = 255;;
        }
        if(button_1.raw()) {
            // set color
            g = 255;
        }
        if(button_2.raw()) {
            // set color
            b = 255;
        }
        if(button_2.raw()) {
            // invert colors
            r = ~r;
            b = ~b;
            g = ~g;
        }

        // set the colour of the pen
        // parameters are red, green, blue all between 0 and 255
        graphics.set_pen(30, 40, 50);

        // fill the screen with the current pen colour
        graphics.clear();

        // draw a box to put some text in
        graphics.set_pen(10, 20, 30);
        pimoroni::Rect text_rect(10, 10, 150, 150);
        graphics.rectangle(text_rect);

        // write some text inside the box with 10 pixels of margin
        // automatically word wrapping
        text_rect.deflate(10);
        graphics.set_pen(r, g, b);
        graphics.text("This is a message", pimoroni::Point(text_rect.x, text_rect.y), text_rect.w);

        // now we've done our drawing let's update the screen
        st7789.update(&graphics);
    }
}
```

## Function Reference

### PicoGraphics

Pico Display uses our Pico Graphics library to draw graphics and text. For more information [read the Pico Graphics function reference.](../pico_graphics/README.md#function-reference).

### ST7789

Pico Display uses the ST7789 display driver to handle the LCD. For more information [read the ST7789 README.](../../drivers/st7789/README.md).
