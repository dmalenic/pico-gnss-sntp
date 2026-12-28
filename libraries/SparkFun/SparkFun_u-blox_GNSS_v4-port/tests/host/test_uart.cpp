/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "SparkFun_u-blox_GNSS_v4.h"

#include <cassert>
#include <cstdint>
#include <iostream>
#include <vector>

#include <pico/mock.h>

static std::vector<uint8_t> makeUbx(uint8_t messageClass, uint8_t messageId, const std::vector<uint8_t>& payload)
{
    std::vector<uint8_t> message{
        0xB5, 0x62, messageClass, messageId,
        static_cast<uint8_t>(payload.size()), static_cast<uint8_t>(payload.size() >> 8)
    };
    message.insert(message.end(), payload.begin(), payload.end());
    uint8_t checksumA = 0;
    uint8_t checksumB = 0;
    for (size_t i = 2; i < message.size(); ++i)
    {
        checksumA += message[i];
        checksumB += checksumA;
    }
    message.push_back(checksumA);
    message.push_back(checksumB);
    return message;
}

int main()
{
    pico_mock::reset();

    SFE_UBLOX_GNSS gnss;
    auto& uart = pico_mock::uarts[uart1->id];
    bool nmeaInjected = false;
    const uint8_t nmea[] = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    uart.onWrite = [&nmeaInjected, &uart, &nmea](pico_mock::UartState&)
    {
        if (!nmeaInjected)
        {
            pico_mock::inject(uart1, nmea, sizeof(nmea) - 1);
            nmeaInjected = true;
        }
    };

    assert(gnss.begin(uart1, 38400, 4, 5, 3, true));
    assert(uart.initialized);
    assert(uart.baudRate == 38400);
    assert(uart.fifoEnabled);
    assert(!pico_mock::uarts[uart0->id].initialized);
    assert(pico_mock::gpioFunctions[4] == GPIO_FUNC_UART);
    assert(pico_mock::gpioFunctions[5] == GPIO_FUNC_UART);
    assert(!uart.transmitted.empty());
    assert(uart.transmitted[0] == 0xB5 && uart.transmitted[1] == 0x62);

    uart.onWrite = [](pico_mock::UartState&)
    {
        static bool ackInjected = false;
        if (!ackInjected)
        {
            const auto ack = makeUbx(0x05, 0x01, {0x06, 0x08});
            pico_mock::inject(uart1, ack.data(), ack.size());
            ackInjected = true;
        }
    };

    ubxPacket command{};
    command.cls = 0x06;
    command.id = 0x08;
    command.len = 0;
    command.payload = nullptr;
    assert(gnss.sendCommand(&command, 10, true) == SFE_UBLOX_STATUS_DATA_SENT);

    uart.onWrite = [](pico_mock::UartState&)
    {
    };
    command.id = 0x09;
    assert(gnss.sendCommand(&command, 3, true) == SFE_UBLOX_STATUS_TIMEOUT);

    SparkFun_UBLOX_GNSS::SfeSerial serial;
    assert(serial.init(uart0, 9600, 6, 7));
    uint8_t data[] = {1, 2, 3};
    assert(serial.writeBytes(data, sizeof(data)) == sizeof(data));
    assert((pico_mock::uarts[uart0->id].transmitted == std::vector<uint8_t>{1, 2, 3}));
    pico_mock::inject(uart0, data, sizeof(data));
    uint8_t received[3]{};
    assert(serial.available() == 1);
    assert(serial.readBytes(received, sizeof(received)) == sizeof(received));
    assert((std::vector<uint8_t>(received, received + sizeof(received)) == std::vector<uint8_t>{1, 2, 3}));
    assert(serial.available() == 0);

    SparkFun_UBLOX_GNSS::SfeOutput output;
    output.init(uart0);
    output.print(std::string("GNSS"));
    output.println(255, HEX);
    assert(
        (pico_mock::uarts[uart0->id].transmitted == std::vector<uint8_t>{1, 2, 3, 'G', 'N', 'S', 'S', 'F', 'F', '\r',
            '\n'}));

    std::cout << "Pico UART host tests passed\n";
    return 0;
}
