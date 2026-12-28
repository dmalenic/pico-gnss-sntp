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
 * @file SparkFun_u-blox_GNSS_v4.h
 */

#pragma once

#include "sfe_platform.h"

#include "u-blox_GNSS.h"
#include "u-blox_external_typedefs.h"
#include "sfe_bus.h"

#if defined(SFE_UBLOX_GNSS_PICO)
class SFE_UBLOX_GNSS : public DevUBLOXGNSS
{
public:
    SFE_UBLOX_GNSS() = default;
    ~SFE_UBLOX_GNSS() override = default;

    bool begin(uart_inst_t* uart, const uint32_t baudRate, const uint8_t txPin, const uint8_t rxPin,
               const uint16_t maxWait = kUBLOXGNSSDefaultMaxWait, const bool assumeSuccess = false)
    {
        if (!_serialBus.init(uart, baudRate, txPin, rxPin))
            return false;

        setCommunicationBus(_serialBus);
        return init(maxWait, assumeSuccess);
    }

private:
    SparkFun_UBLOX_GNSS::SfeSerial _serialBus;
};

#endif // SFE_UBLOX_GNSS_PICO
