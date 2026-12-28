/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "SparkFun_u-blox_GNSS_v4.h"

int main()
{
    SFE_UBLOX_GNSS gnss;
    SparkFun_UBLOX_GNSS::SfeOutput debugOutput;
    debugOutput.init(uart0);

    gnss.connectedToUART2();
    gnss.enableDebugging(debugOutput);
    gnss.begin(uart1, 38400, 8, 9, 0, true);
    gnss.checkUblox();
    return 0;
}
