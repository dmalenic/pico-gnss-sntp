# u-blox GNSS PVT Display Demo

The PVT demo displays the latest NAV-PVT timestamp in local ISO 8601 form (`YYYY-MM-DDThh:mm:ss±hh:mm`), a large
centered local-time clock, and latitude, longitude, and mean-sea-level altitude on a Pimoroni Pico Display Pack 2.8. The
original serial output remains enabled.

On Pico-W and Pico2-W, the display requests the POSIX timezone string from DHCP option 100 and uses it when the
server provides a valid value. On Pico and Pico 2, or when DHCP omits the option or supplies an invalid value, the
display uses the built-in `TZ_STRING` fallback (`CET-1CEST,M3.5.0,M10.5.0/3`). Standard/DST abbreviations, UTC
offsets, and `M`, `J`, or numeric transition rules are supported. The date line's numeric UTC offset has minute
precision; offset seconds are omitted, while their sign is preserved. An invalid configured timezone passed directly to
the formatter falls back to UTC. This rule-based conversion does not use a timezone database, so historical timezone
changes are not represented.

On the Wi-Fi boards, if GNSS initialization fails, the demo starts the lwIP SNTP client and displays UTC time converted
with the same timezone rules; GNSS operation is unchanged when the receiver is available. DHCP-provided NTP server
option 42 takes precedence over the DNS fallback `pool.ntp.org`. The displayed clock remains unset until the first
valid SNTP reply, then advances from the monotonic hardware timer between SNTP updates. lwIP's SNTP callbacks use
32-bit Unix seconds, so the client clock cannot represent dates after the 2106 Unix-time rollover, even though the
calendar conversion routines support later Gregorian years. When the client starts, it logs the currently configured
server IP address or reports that DNS/DHCP resolution is pending. While running, it checks the configured server every
100 ms and logs the address once it becomes available, and again if the configured address changes. The first SNTP
request event also logs the actual destination IP used for that request. In client mode, the display shows the configured
server address (or `NTP pending` before resolution) in the longitude row; this updates independently of clock
synchronization, while GNSS mode continues to show longitude there.

When GNSS initialization succeeds on Pico-W or Pico2-W, the demo instead starts a primary SNTP server on UDP port 123;
the client is not started in this mode. Replies are sent only to valid client-mode SNTP requests from the Wi-Fi
interface's IPv4 subnet. The server requires a fully resolved NAV-PVT sample, and a qualified PPS edge, and drops
requests if no qualified PPS has arrived within 1.2 seconds. It keeps its last time anchor during a PPS outage, but
does not serve from it; a valid NAV-PVT sample associated with a resumed PPS sequence re-establishes the clock.
The clock associates each NAV-PVT timestamp with either the latest PPS edge, or the immediately preceding edge, choosing
the matching second whose inferred sample-to-receive latency is at most 800 ms. This also handles negative fractional
corrections, which normalize to a time just before the reported second and can arrive just after its PPS edge. The NAV-PVT
output rate remains 1 Hz. GNSS module absence at the startup keeps the server inactive and retains the SNTP client
fallback.

SNTP request/response outcomes are queued by `sntp_event_log.cpp` in a synchronized 64-entry circular buffer; the
client and server callbacks do not print packet logs directly. Each main-loop pass prints at most one event, including
its UTC timestamp (or `unavailable` until a valid clock exists), counterparty IP address, outcome, and whether that
entry filled the queue. If only one slot remains, the next packet event is replaced with a buffer-full marker, and
further events are dropped while the queue is full. Wi-Fi radio initialization and station connection live in the
separate `wifi_conn.cpp` module; the SNTP client configures its DHCP NTP fallback before the connection begins.

`NormalizedTimestamp::dayOfWeek` reports the weekday of the normalized local date as a `DayOfWeek` enum (`Sunday`
through `Saturday`, numbered 0 through 6).

The demo executes ordinary application code from flash on all four Pico targets. The `gnss_pps.cpp` and
`gnss_navpvt.cpp` code, the SparkFun GNSS/UART implementation, and the linked Pico SDK and C/C++ runtime dependencies
used by the GNSS timing path are copied to RAM during a startup. This placement uses the SDK's default linker layout and
does not move the display or Wi-Fi application code into RAM. `tests/check_gnss_ram_placement.py` checks the resulting
ELF/map placement after each board build.

Run the check with the board name and its linked ELF, for example:

```sh
python3 src/u-blox_gnss_v4/tests/check_gnss_ram_placement.py pico2_w build_pico2_w/src/u-blox_gnss_v4/u-blox_gnss_demo.elf
```

Connect the GNSS module's TX to Pico GP1/RX and its RX to Pico GP0/TX (UART0), and connect the grounds. In the tested
setup, Pico VSYS powers the NEO-F10N board's 5V input; when the Pico is powered over USB, VSYS is approximately the USB
input voltage minus the protection-diode drop. For other GNSS boards, use a supply within the board's specified input
range. Connect the GNSS board's PPS output to Pico GP2.

When using the NEO-F10N board's UART pins instead of its USB connector, SparkFun recommends cutting the `USB-TX` and
`USB-RX` jumpers to prevent UART contention. See the [SparkFun hardware guide](https://docs.sparkfun.com/SparkFun_u-blox_NEO-F10N/hardware_overview/).

On RP2350 A2 boards affected by Erratum E9 (Pull-down lock-up), the workaround may require an 8.2 kΩ or smaller
pull-down resistor from GP2 to ground, in parallel with the PPS connection. Check that the GNSS board's PPS output can
drive this additional load; later RP2350 revisions may not need the workaround.

The demo uses Pico USB for standard I/O.

The display uses the existing ST7789 SPI configuration from the Pico Display 2.8 example. Standalone host calendar,
timezone, SNTP-client-clock, and SNTP-server protocol tests can be run with:

```sh
g++ -std=c++17 -Wall -Wextra -Werror src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/tests/gnss_calendar_range_test.cpp -o build_pico2/gnss_calendar_range_test
build_pico2/gnss_calendar_range_test
g++ -std=c++17 -Wall -Wextra -Werror -Wno-missing-field-initializers -Wno-format-truncation -DCURRENT_TARGET_PICO_W -Isrc/u-blox_gnss_v4/tests/display_fakes -Isrc/u-blox_gnss_v4/tests/fakes -Isrc/u-blox_gnss_v4 src/u-blox_gnss_v4/gnss_display.cpp src/u-blox_gnss_v4/gnss_display_format.cpp src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/lwip_dhcp_timezone.cpp src/u-blox_gnss_v4/tests/gnss_display_timezone_test.cpp -o build_pico2/gnss_display_timezone_wifi_test
build_pico2/gnss_display_timezone_wifi_test
g++ -std=c++17 -Wall -Wextra -Werror -Wno-missing-field-initializers -Wno-format-truncation -Isrc/u-blox_gnss_v4/tests/display_fakes -Isrc/u-blox_gnss_v4/tests/fakes -Isrc/u-blox_gnss_v4 src/u-blox_gnss_v4/gnss_display.cpp src/u-blox_gnss_v4/gnss_display_format.cpp src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/lwip_dhcp_timezone.cpp src/u-blox_gnss_v4/tests/gnss_display_timezone_test.cpp -o build_pico2/gnss_display_timezone_nonwifi_test
build_pico2/gnss_display_timezone_nonwifi_test
g++ -std=c++17 -Wall -Wextra -Werror -DCURRENT_TARGET_PICO_W -DWIFI_SSID=\\"host\\" -DWIFI_PASSWORD=\\"host\\" -Isrc/u-blox_gnss_v4/tests/fakes src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/lwip_sntp_client_conn.cpp src/u-blox_gnss_v4/wifi_conn.cpp src/u-blox_gnss_v4/tests/callendar_sntp_test.cpp -o build_pico2/callendar_sntp_test
build_pico2/callendar_sntp_test
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/u-blox_gnss_v4/tests/fakes src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/sntp_event_log.cpp src/u-blox_gnss_v4/tests/sntp_event_log_test.cpp -o build_pico2/sntp_event_log_test
build_pico2/sntp_event_log_test
g++ -std=c++17 -Wall -Wextra -Werror -DCURRENT_TARGET_PICO_W -Isrc/u-blox_gnss_v4/tests/fakes -Isrc/u-blox_gnss_v4 src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/sntp_event_log.cpp src/u-blox_gnss_v4/lwip_sntp_client_observer.cpp src/u-blox_gnss_v4/tests/lwip_sntp_client_observer_test.cpp -o build_pico2/lwip_sntp_client_observer_test
build_pico2/lwip_sntp_client_observer_test
g++ -std=c++17 -Wall -Wextra -Werror src/u-blox_gnss_v4/callendar.cpp src/u-blox_gnss_v4/sntp_server_protocol.cpp src/u-blox_gnss_v4/tests/sntp_server_test.cpp -o build_pico2/sntp_server_test
build_pico2/sntp_server_test
```

After loading the firmware on a Wi-Fi board with a GNSS module, and a UTC-aligned 1 Hz PPS signal, send one request
from a Linux host on the same subnet with `python3 src/u-blox_gnss_v4/tests/sntp_client.py <server-ip>`. The client
prints its request and response timestamps and fields, or reports a dropped request after one second.