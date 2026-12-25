#pragma once

#include <cstdint>

namespace pimoroni
{
    class PicoDisplay28
    {
    public:
        static constexpr int WIDTH = 320;
        static constexpr int HEIGHT = 240;
        static constexpr uint8_t A = 12;
        static constexpr uint8_t B = 13;
        static constexpr uint8_t X = 14;
        static constexpr uint8_t Y = 15;
        static constexpr uint8_t LED_R = 26;
        static constexpr uint8_t LED_G = 27;
        static constexpr uint8_t LED_B = 28;
    };
}
