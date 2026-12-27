# u-blox GNSS PVT Display Demo

The PVT demo displays the latest NAV-PVT timestamp in local ISO 8601 form (`YYYY-MM-DDThh:mm:ss±hh:mm`), a large
centered local-time clock, and latitude, longitude, and mean-sea-level altitude on a Pimoroni Pico Display Pack 2.8. The
original serial output remains enabled.

On Pico W and Pico 2 W, the display requests the POSIX timezone string from DHCP option 100 and uses it when the
server provides a valid value. On Pico and Pico 2, or when DHCP omits the option or supplies an invalid value, the
display uses the built-in `TZ_STRING` fallback (`CET-1CEST,M3.5.0,M10.5.0/3`). Standard/DST abbreviations, UTC
offsets, and `M`, `J`, or numeric transition rules are supported. The date line's numeric UTC offset has minute
precision; offset seconds are omitted, while their sign is preserved. An invalid configured timezone passed directly to
the formatter falls back to UTC. This rule-based conversion does not use a timezone database, so historical timezone
changes are not represented.

`NormalizedTimestamp::dayOfWeek` reports the weekday of the normalized local date as a `DayOfWeek` enum (`Sunday`
through `Saturday`, numbered 0 through 6).

The demo executes ordinary application code from flash on all four Pico targets. The `gnss_pps.cpp` and
`gnss_navpvt.cpp` code, the SparkFun GNSS/UART implementation, and the linked Pico SDK and C/C++ runtime dependencies
used by the GNSS timing path are copied to RAM during startup. This placement uses the SDK's default linker layout and
does not move the display or Wi-Fi application code into RAM. `tests/check_gnss_ram_placement.py` checks the resulting
ELF/map placement after each board build.

Run the check with the board name and its linked ELF, for example:

```sh
python3 src/u-blox_gnss_v4/tests/check_gnss_ram_placement.py pico2_w build_pico2_w/src/u-blox_gnss_v4/u-blox_gnss_demo.elf
```

Connect the GNSS module to UART0 using TX GP0 and RX GP1: Pico GP0/TX to the module RX, Pico GP1/RX to the module TX,
and connect ground. The demo uses USB for standard I/O.

The display uses the existing ST7789 SPI configuration from the Pico Display 2.8 example. A standalone host formatting
test can be run with:

```sh
g++ -std=c++17 -Wall -Wextra -Werror src/u-blox_gnss_v4/gnss_display_format.cpp src/u-blox_gnss_v4/tests/gnss_display_format_test.cpp -o build_pico2/gnss_display_format_test
build_pico2/gnss_display_format_test
```