/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified fork of code originally by Pimoroni Ltd.
 * Original copyright holder: Pimoroni Ltd.
 */

#pragma once
#include "pimoroni_common.hpp"
#include "hardware/spi.h"

namespace pimoroni
{
    struct SPIPins
    {
        spi_inst_t* spi;
        uint cs;
        uint sck;
        uint mosi;
        uint miso;
        uint dc;
        uint bl;
        uint reset = PIN_UNUSED;
    };

    struct ParallelPins
    {
        uint cs;
        uint dc;
        uint wr_sck;
        uint rd_sck;
        uint d0;
        uint bl;
        uint reset = PIN_UNUSED;
    };

    SPIPins get_spi_pins(BG_SPI_SLOT slot);
}
