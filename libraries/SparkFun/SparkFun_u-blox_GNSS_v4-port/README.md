# SparkFun u-blox GNSS v4 Pico port

This library port targets the Raspberry Pi Pico SDK and supports UBX/NMEA communication over a Pico hardware UART. It keeps the receiver configuration and parsing API close to the upstream SparkFun library, while using `std::string` and removing Arduino, I2C, and SPI transport support.

## CMake integration

The project must already have initialized the Pico SDK. Add the library directory and link the target:

```cmake
add_subdirectory(libraries/SparkFun_u-blox_GNSS_v4-port)
target_link_libraries(my_target INTERFACE SparkFun_u-blox_GNSS_v4-port)
```

## UART setup

`begin` takes the Pico UART instance, baud rate, TX GPIO, and RX GPIO. It configures 8 data bits, no parity, one stop bit, and the UART FIFO. The GNSS receiver's UART port is separate from the Pico UART peripheral: by default receiver UART1 message-output keys are used; call `connectedToUART2()` before `begin` if the connected receiver port is UART2.

```cpp
#include "SparkFun_u-blox_GNSS_v4.h"

SFE_UBLOX_GNSS gnss;

int main()
{
  stdio_init_all();

  // Pico uart1 TX=GP8 and RX=GP9 on RP2040 Pico boards.
  if (!gnss.begin(uart1, 38400, 8, 9))
    return 1;

  while (true)
  {
    gnss.checkUblox();
    sleep_ms(1);
  }
}
```

Select valid UART-capable GPIOs for the particular Pico board and wire Pico TX to receiver RX, Pico RX to receiver TX, and connect ground. The receiver and Pico UART baud rates must match.

## Polling and output

Call `checkUblox()` frequently while data is arriving. The Pico UART FIFO is small (32 bytes on RP2040); this port does not add an interrupt-driven software receive queue, so long blocking work or high message rates can overrun incoming data. Poll especially often when enabling multiple UBX/NMEA reports or RTCM output.

For debug or parsed-data output, initialize an `SfeOutput` with an already configured UART and pass it to `enableDebugging()` or the relevant output-port setter. Use a different UART or an application-managed console if debug text must not be sent to the GNSS receiver. GNSS string getters use `std::string` through the `sfe_string_t` alias.

```cpp
SparkFun_UBLOX_GNSS::SfeOutput console;
console.init(uart0); // Configure uart0 and its GPIOs in the application first.
gnss.enableDebugging(console);
```

`checkUblox()` is nonblocking and reads only bytes currently in the UART FIFO. For very high throughput, consider an application-level UART RX interrupt/ring buffer and integrate it with the library rather than blocking the polling loop.