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

The firmware target is `u-blox_gnss_demo`; `pico_add_extra_outputs` also generates flashable output files. After configuring the four build directories, run `./build-all.sh` to build them without reconfiguring. Run `./rebuild-all.sh` to reconfigure and build all four boards; if `WIFI_SSID`, `WIFI_PASSWORD`, or `TZ` is unset or empty, it prompts for that value. Password input is silent and the confirmation prints one `*` per character, so the password itself is hidden but its length remains visible. **This script deletes the contents of all four build directories first.** After each build it removes generated files containing the literal `WIFI_PASSWORD`; if scanning or removal fails, it reports an error and stops with a nonzero status.

If the script needs to prompt for SSID and you want prompted values to remain available in the current Bash session, run it as `source ./rebuild-all.sh`. Sourcing exports the values into that shell, so later sourced runs in the same shell reuse them; it does not persist them across terminal sessions. Sourcing still performs the full rebuild and deletes the build-directory contents, just like running the script normally.

The script passes `TZ` to CMake as a build-time value, but it does not currently change the timezone displayed by the firmware; the display uses the DHCP-provided timezone when available, otherwise its compiled-in fallback described above.

For CLion, configure `PICO_SDK_PATH` and `PICO_EXTRAS_PATH` in the CMake profile environment. Set `PICO_BOARD` and `PICO_PLATFORM` in CMake options for that profile using the values above. Add the Wi-Fi credentials only to profiles targeting a W board, and treat their build directories and firmware as sensitive.

## Flash and test

To flash by USB, put the board into BOOTSEL mode, connect it to the computer, and copy the generated `u-blox_gnss_demo.uf2` for that board to its mounted USB drive. On Wi-Fi boards, check serial output over USB for connection and time-sync status.

The one-shot Linux SNTP test client sends a single request to a server IP and prints the request/response fields. Run it from a machine on the same subnet as the Pico SNTP server:

```bash
python3 src/u-blox_gnss_v4/tests/sntp_client.py <server-ip>
```

The client treats no response within one second as a dropped request. Check that the board started with GNSS detected, the receiver has a valid time fix, and PPS is being received before testing the server. Host calendar and SNTP protocol tests, and the RAM-placement check are documented in the [application README](src/u-blox_gnss_v4/README.md).

## How it is organized

The project layout follows the [Pimoroni Pico](https://github.com/pimoroni/pimoroni-pico) project layout, with the clock application and required third-party drivers and libraries included in this repository.

+ [CMakeLists.txt](CMakeLists.txt) — top-level build configuration, board/Wi-Fi setup, SDK checks, and shared compiler settings.
+ [common/](common/) — shared Pimoroni buses, I²C helpers, fonts, and pin definitions.
+ [drivers/](drivers/) — ST7789 display, buttons, debouncer, and RGB LED drivers.
+ [libraries/](libraries/) — graphics/fonts and a Pico-port of the SparkFun u-blox GNSS library.
+ [src/u-blox_gnss_v4/](src/u-blox_gnss_v4/) — the clock application and its tests.
+ [src/pico_display_28_demos/](src/pico_display_28_demos/) — smaller display-library demos.
+ [resources/](resources/) — tooling, and a generated CSV of POSIX timezone strings.
+ [rebuild-all.sh](rebuild-all.sh) — reconfigures and builds all four board variants; it destructively removes each build directory.

## Main entry points

The firmware entry point is gnss_demo_pvt.cpp:

* `setup()` initializes USB stdio, the display, Wi-Fi if applicable, PPS monitoring, and GNSS.
* `loop()` processes NAV-PVT packets, correlates them with PPS pulses, updates the SNTP role, and redraws the display.
* `main()` calls setup() once, then repeats loop() indefinitely.
* The executable is named `u-blox_gnss_demo` and is built from [src/u-blox_gnss_v4/CMakeLists.txt](src/u-blox_gnss_v4/CMakeLists.txt).

## Important runtime modules are:

* [gnss_navpvt.cpp](src/u-blox_gnss_v4/gnss_navpvt.cpp) — configures the GNSS UART and extracts position/time from UBX NAV-PVT messages.
* [gnss_pps.cpp](src/u-blox_gnss_v4/gnss_pps.cpp) — monitors the PPS GPIO using PIO on the second core and preserves timing snapshots.
* [lwip_sntp_server_conn.cpp](src/u-blox_gnss_v4/lwip_sntp_server_conn.cpp) — receives local-subnet UDP/123 requests and applies PPS-derived clock validity.
* [sntp_server_protocol.cpp](src/u-blox_gnss_v4/sntp_server_protocol.cpp) — validates requests and constructs SNTP packets.
* [lwip_sntp_client_conn.cpp](src/u-blox_gnss_v4/lwip_sntp_client_conn.cpp) — fallback lwIP SNTP client and monotonic time anchor.
* [callendar.cpp](src/u-blox_gnss_v4/callendar.cpp) — Gregorian calendar, Unix conversion, and POSIX timezone/DST handling.
* [gnss_display.cpp](src/u-blox_gnss_v4/gnss_display.cpp) — ST7789 clock rendering, position fields, startup states, and palette buttons.

## Short reading path

* [README.md](README.md) — hardware modes and build workflow.
* [src/u-blox_gnss_v4/CMakeLists.txt](src/u-blox_gnss_v4/CMakeLists.txt) — which sources and SDK libraries form the firmware.
* [gnss_demo_pvt.cpp](src/u-blox_gnss_v4/gnss_demo_pvt.cpp) — startup and overall control flow.
* [gnss_navpvt.cpp](src/u-blox_gnss_v4/gnss_navpvt.cpp) and [gnss_pps.cpp](src/u-blox_gnss_v4/gnss_pps.cpp) — time sources and synchronization.
* [lwip_sntp_server_conn.cpp](src/u-blox_gnss_v4/lwip_sntp_server_conn.cpp) and [lwip_sntp_client_conn.cpp](src/u-blox_gnss_v4/lwip_sntp_client_conn.cpp) — network modes.
* [callendar.cpp](src/u-blox_gnss_v4/callendar.cpp) and [gnss_display.cpp](src/u-blox_gnss_v4/gnss_display.cpp) — time conversion and presentation.
* [src/u-blox_gnss_v4/tests/](src/u-blox_gnss_v4/tests/) — protocol, calendar, timezone, formatting, and placement checks.

## Known Issues:

| # | Severity | File | Lines | Vulnerability | Confidence | Status |
|---|----------|------|-------|---------------|------------|--------|
| 1 | 🟡 MEDIUM | `src/u-blox_gnss_v4/lwip_sntp_client_conn.cpp` | 109-118 | Unauthenticated fallback SNTP can set the clock from a forged response or an attacker-controlled server supplied through DHCP. | 8/10 | Open |

**What a fix could look like:** The strongest simple option is to disable fallback SNTP as a source of system time and use GNSS time only. If fallback is needed, configure a trusted server rather than accepting one from DHCP, and make fallback explicitly opt-in. That reduces exposure to a malicious DHCP server, but **does not stop a local attacker from spoofing SNTP traffic**. Timestamp plausibility checks and limiting large clock changes can reduce the impact, but they are not authentication.

Cryptographic protection would require an authenticated time protocol such as NTS; that may be impractical with the current lwIP SNTP client and Pico resource constraints. No changes have been made.
