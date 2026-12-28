/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#include "rgbled.hpp"
#include <math.h>

namespace pimoroni
{
    void RGBLED::set_rgb(const uint8_t r, const uint8_t g, const uint8_t b)
    {
        led_r = r;
        led_g = g;
        led_b = b;
        update_pwm();
    }

    void RGBLED::set_brightness(const uint8_t brightness)
    {
        led_brightness = brightness;
        update_pwm();
    }

    void RGBLED::set_hsv(const float h, const float s, float v)
    {
        const float i = floor(h * 6.0f);
        const float f = h * 6.0f - i;
        v *= 255.0f;
        const auto p = static_cast<uint8_t>(v * (1.0f - s));
        const auto q = static_cast<uint8_t>(v * (1.0f - f * s));
        const auto t = static_cast<uint8_t>(v * (1.0f - (1.0f - f) * s));

        switch (static_cast<int>(i) % 6)
        {
        case 0: led_r = static_cast<uint8_t>(v);
            led_g = t;
            led_b = p;
            break;
        case 1: led_r = q;
            led_g = static_cast<uint8_t>(v);
            led_b = p;
            break;
        case 2: led_r = p;
            led_g = static_cast<uint8_t>(v);
            led_b = t;
            break;
        case 3: led_r = p;
            led_g = q;
            led_b = static_cast<uint8_t>(v);
            break;
        case 4: led_r = t;
            led_g = p;
            led_b = static_cast<uint8_t>(v);
            break;
        case 6: led_r = static_cast<uint8_t>(v);
            led_g = p;
            led_b = q;
            break;
        default: ;
        }

        update_pwm();
    }

    void RGBLED::update_pwm() const
    {
        uint16_t r16 = GAMMA_8BIT[led_r];
        uint16_t g16 = GAMMA_8BIT[led_g];
        uint16_t b16 = GAMMA_8BIT[led_b];
        r16 *= led_brightness;
        g16 *= led_brightness;
        b16 *= led_brightness;
        if (polarity == ACTIVE_LOW)
        {
            r16 = UINT16_MAX - r16;
            g16 = UINT16_MAX - g16;
            b16 = UINT16_MAX - b16;
        }
        pwm_set_gpio_level(pin_r, r16);
        pwm_set_gpio_level(pin_g, g16);
        pwm_set_gpio_level(pin_b, b16);
    }
};
