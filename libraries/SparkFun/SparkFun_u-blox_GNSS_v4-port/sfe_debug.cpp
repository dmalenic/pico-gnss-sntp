/**
 * @date 2026
 * @copyright Copyright (c) 2026, SparkFun Electronics Inc. This project is released under the MIT License.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 * Modified form of SparkFun Electronics code.
 * Original copyright holder: SparkFun Electronics.
 * 
 * Please see LICENSE.md for more details
 * 
 * An Arduino Library which allows you to communicate seamlessly with u-blox GNSS modules using the Configuration Interface
 * 
 * SparkFun sells these at its website: www.sparkfun.com
 * Do you like this library? Help support SparkFun. Buy a board!
 * https://www.sparkfun.com/sparkfun-allband-gnss-rtk-breakout-zed-x20p-qwiic.html
 * https://www.sparkfun.com/sparkfun-gps-rtk2-board-zed-f9p-qwiic-gps-15136.html
 * https://www.sparkfun.com/sparkfun-gps-rtk-sma-breakout-zed-f9p-qwiic.html
 * https://www.sparkfun.com/sparkfun-gnss-receiver-breakout-max-m10s-qwiic.html
 * https://www.sparkfun.com/sparkfun-gps-rtk-dead-reckoning-breakout-zed-f9r-qwiic-gps-22693.html
 *
 * Original version by Nathan Seidle @ SparkFun Electronics, September 6th, 2018
 * v2.0 rework by Paul Clark @ SparkFun Electronics, December 31st, 2020
 * v3.0 rework by Paul Clark @ SparkFun Electronics, December 8th, 2022
 * v4.0 rework by Claude, directed by Paul Clark @ SparkFun Electronics, September 2026
 *
 * https://github.com/sparkfun/SparkFun_u-blox_GNSS_v4
 *
 * 
 * @file sfe_debug.cpp
 *
 * Definitions for SparkFun_UBLOX_GNSS::SfeDebugPrint - see sfe_debug.h for why this class exists
 * and how DevUBLOXGNSS, ubxMessageVector and nmeaMessageVector each come to inherit it.
 *
 * These seven methods are unchanged from the original DevUBLOXGNSS::debugPrint()/debugPrintln()
 * implementations - only their qualification (and the class they belong to) has moved.
 */

#include "sfe_debug.h"

using namespace SparkFun_UBLOX_GNSS;

// Safely print messages
void SfeDebugPrint::debugPrint(const char* message, const bool important) const
{
    if (shouldPrintDebug(important))
        printf("%s", message);
}

// Safely print messages
void SfeDebugPrint::debugPrintln(const char* message, const bool important) const
{
    if (shouldPrintDebug(important))
        printf("%s\n", message);
}

// Safely print debug values
void SfeDebugPrint::debugPrint(const uint32_t value, const bool important) const
{
    if (shouldPrintDebug(important))
        printf("%" PRIu32 "", value);
}

// Safely print debug values in a given base (e.g. HEX)
void SfeDebugPrint::debugPrint(uint32_t value, int printBase, const bool important) const
{
    if (shouldPrintDebug(important))
    {
        if ((printBase < 2) || (printBase > 36))
            printBase = DEC;

        char digits[33];
        size_t count = 0;
        do
        {
            const uint32_t digit = value % static_cast<uint32_t>(printBase);
            digits[count++] = static_cast<char>(digit < 10 ? ('0' + digit) : ('A' + digit - 10));
            value /= static_cast<uint32_t>(printBase);
        }
        while (value != 0);

        while (count > 0)
            stdio_putchar_raw(digits[--count]);
    }
}

// Safely print debug values
void SfeDebugPrint::debugPrintln(const uint32_t value, const bool important) const
{
    if (shouldPrintDebug(important))
        printf("%" PRIu32 "\n", value);
}

// Safely print debug values in a given base (e.g. HEX)
void SfeDebugPrint::debugPrintln(const uint32_t value, const int printBase, const bool important) const
{
    if (shouldPrintDebug(important))
    {
        debugPrint(value, printBase);
        debugPrintln();
    }
}

// Safely print a blank debug line
void SfeDebugPrint::debugPrintln() const
{
    if (printDebug_ == true)
        // never important - don't print if doing limited debugging
        if (!printLimitedDebug_)
            printf("\n");
}
