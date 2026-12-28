# Raspberry Pi Pico GNSS Clock and SNTP

This project builds a clock for the [Pimoroni Pico Display Pack 2.8-inch](https://shop.pimoroni.com/en-eu/products/pico-display-pack-2-8) and Raspberry Pi Pico-family boards. It can use an [u-blox](https://en.wikipedia.org/wiki/U-blox) GNSS receiver as its reference clock, run an [SNTP](https://en.wikipedia.org/wiki/Network_Time_Protocol#SNTP) client to obtain fallback time on Wi-Fi boards, or provide SNTP time to local-network clients when [GNSS](https://en.wikipedia.org/wiki/Satellite_navigation) and [PPS](https://en.wikipedia.org/wiki/Pulse-per-second_signal) are available.

The GNSS implementation has been tested with the [SparkFun u-blox NEO-F10N L1/L5 breakout](https://www.sparkfun.com/sparkfun-gnss-l1-l5-breakout-neo-f10n-sma.html). The SparkFun library port in this project communicates with the receiver over UART. Other u-blox receivers may work if they provide the NAV-PVT data and PPS output this application needs; compatibility beyond the tested module is not guaranteed.

Pico2 and Pico2-W are recommended when GNSS PPS timing precision is important. The RP2040-based Pico and Pico-W have more limited timing-counter capabilities for using the full precision of the PPS reference.

## Operating modes

The mode is selected at the startup:

| Board | GNSS receiver available at startup | GNSS receiver unavailable at startup |
| --- | --- | --- |
| `pico`, `pico2` | Displays GNSS time; no Wi-Fi/SNTP networking | GNSS-only application cannot obtain network time |
| `pico_w`, `pico2_w` | Displays GNSS time and runs an SNTP server on UDP port 123 | Runs an SNTP client and displays time after its first valid reply |

The Wi-Fi SNTP server only responds to valid client requests from its local IPv4 subnet while PPS timing is fresh. It drops requests during a PPS outage and resumes after a valid NAV-PVT sample re-establishes the time reference. If GNSS is absent during the startup, the server is not started; the Wi-Fi board remains in SNTP-client mode.

On Pico-W and Pico2-W, the display uses a valid POSIX timezone string from DHCP option 100 when available. Otherwise, and on non-Wi-Fi boards, the fallback is `CET-1CEST,M3.5.0,M10.5.0/3`. The CMake `TZ` environment variable does not currently change the display timezone; edit `TZ_STRING` in `src/u-blox_gnss_v4/callendar.cpp` to change the fallback. See the [application README](src/u-blox_gnss_v4/README.md) for runtime details, UART wiring, PPS assumptions, and host tests.

## Hardware

- Raspberry Pi Pico, Pico-W, Pico2, or Pico2-W.
- Pimoroni Pico Display Pack 2.8-inch.
- Optional UART-connected u-blox GNSS receiver. Connect Pico GP0/TX to receiver RX, Pico GP1/RX to receiver TX, connect ground and power supply (3V3 or VSYS depending on a board). The application uses UART0.
- Wi-Fi credentials are needed when building the Wi-Fi boards. The SNTP server additionally requires a UTC-aligned 1 Hz PPS signal from the GNSS receiver.

See [the application README](src/u-blox_gnss_v4/README.md) for receiver timing assumptions and more detail.

## Build

Install CMake, the Raspberry Pi Pico SDK, and `pico-extras`. Set the SDK paths in your environment before configuring:

```bash
export PICO_SDK_PATH="$HOME/path/to/pico-sdk"
export PICO_EXTRAS_PATH="$HOME/path/to/pico-extras"
```

For `pico_w` and `pico2_w`, also provide `WIFI_SSID` and `WIFI_PASSWORD` at CMake configure time. The project embeds those values in the firmware, so do not commit them, share the resulting firmware, or publish a build directory containing your credentials.

```bash
export WIFI_SSID='your-wifi-name'
read -r -s -p 'Wi-Fi password: ' WIFI_PASSWORD; printf '\n'; export WIFI_PASSWORD
```

Configure and build the desired board from the project root. Use a separate build directory per board:

```bash
# Raspberry Pi Pico (RP2040)
cmake -S . -B build_pico -DPICO_BOARD=pico -DPICO_PLATFORM=rp2040 -DCMAKE_BUILD_TYPE=Release
cmake --build build_pico -j

# Raspberry Pi Pico-W (RP2040; provide Wi-Fi credentials first)
cmake -S . -B build_pico_w -DPICO_BOARD=pico_w -DPICO_PLATFORM=rp2040 -DCMAKE_BUILD_TYPE=Release
cmake --build build_pico_w -j

# Raspberry Pi Pico2 (RP2350)
cmake -S . -B build_pico2 -DPICO_BOARD=pico2 -DPICO_PLATFORM=rp2350 -DCMAKE_BUILD_TYPE=Release
cmake --build build_pico2 -j

# Raspberry Pi Pico2-W (RP2350; provide Wi-Fi credentials first)
cmake -S . -B build_pico2_w -DPICO_BOARD=pico2_w -DPICO_PLATFORM=rp2350 -DCMAKE_BUILD_TYPE=Release
cmake --build build_pico2_w -j
```

The firmware target is `u-blox_gnss_demo`; `pico_add_extra_outputs` also generates flashable output files. After configuring the four build directories, run `./build-all.sh` to build them without reconfiguring. Run `./rebuild-all.sh` to reconfigure and build all four boards; **this script deletes the contents of all four build directories first.**

For CLion, configure `PICO_SDK_PATH` and `PICO_EXTRAS_PATH` in the CMake profile environment. Set `PICO_BOARD` and `PICO_PLATFORM` in CMake options for that profile using the values above. Add the Wi-Fi credentials only to profiles targeting a W board, and treat their build directories and firmware as sensitive.

## Flash and test

To flash by USB, put the board into BOOTSEL mode, connect it to the computer, and copy the generated `u-blox_gnss_demo.uf2` for that board to its mounted USB drive. On Wi-Fi boards, check serial output over USB for connection and time-sync status.

The one-shot Linux SNTP test client sends a single request to a server IP and prints the request/response fields. Run it from a machine on the same subnet as the Pico SNTP server:

```bash
python3 src/u-blox_gnss_v4/tests/sntp_client.py <server-ip>
```

The client treats no response within one second as a dropped request. Check that the board started with GNSS detected, the receiver has a valid time fix, and PPS is being received before testing the server. Host calendar and SNTP protocol tests, and the RAM-placement check are documented in the [application README](src/u-blox_gnss_v4/README.md).

## Project layout

```text
common/                         Shared utilities and Pimoroni fonts
drivers/pimoroni/               Display Pack buttons, RGB LED, and ST7789 drivers
libraries/pimoroni/             Display, graphics, and font libraries
libraries/SparkFun/             Pico SDK port of the SparkFun u-blox GNSS library
resources/                      Timezone-data resources and generation tools
src/pico_display_28_demos/      Display Pack demo applications
src/u-blox_gnss_v4/              Clock application, tests, and application README
build-all.sh                    Build already-configured board build directories
rebuild-all.sh                  Reconfigure and rebuild all boards (destructive to build directories)
```

The layout follows the [Pimoroni Pico](https://github.com/pimoroni/pimoroni-pico) project, with the clock application and required third-party drivers and libraries included in this repository.
