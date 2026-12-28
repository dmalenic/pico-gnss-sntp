#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#
"""
Send one SNTP client request to a server and print its request and response fields.

Usage example:
```bash
export IP_ADDR=<your module IP address>
(python sntp_client.py $IP_ADDR & ) ; ( python sntp_client.py $IP_ADDR & ) ; (python sntp_client.py $IP_ADDR & ) ; ( python sntp_client.py $IP_ADDR & ) ; ( sleep 1 && echo "")
```
"""

import argparse
import datetime
import ipaddress
import socket
import struct
import sys
import time

NTP_PORT = 123
NTP_PACKET_SIZE = 48
NTP_UNIX_EPOCH_OFFSET = 2208988800
NTP_ERA_SECONDS = 1 << 32


def ntp_timestamp(unix_time):
    unix_seconds = int(unix_time)
    fraction = int((unix_time - unix_seconds) * NTP_ERA_SECONDS)
    return (unix_seconds + NTP_UNIX_EPOCH_OFFSET) & 0xFFFFFFFF, fraction & 0xFFFFFFFF


def decode_timestamp(packet, offset, reference_unix_time):
    ntp_seconds, fraction = struct.unpack_from("!II", packet, offset)
    reference_ntp_seconds = int(reference_unix_time) + NTP_UNIX_EPOCH_OFFSET
    current_era = reference_ntp_seconds // NTP_ERA_SECONDS
    unix_candidates = [
        ntp_seconds + (current_era + era_delta) * NTP_ERA_SECONDS - NTP_UNIX_EPOCH_OFFSET
        for era_delta in (-1, 0, 1)
    ]
    unix_seconds = min(unix_candidates, key=lambda candidate: abs(candidate - reference_unix_time))
    microseconds = (fraction * 1_000_000) >> 32
    timestamp = datetime.datetime.fromtimestamp(
        unix_seconds + fraction / NTP_ERA_SECONDS, datetime.timezone.utc
    )
    return ntp_seconds, fraction, microseconds, timestamp.isoformat(timespec="microseconds")


def describe_timestamp(label, packet, offset, reference_unix_time):
    seconds, fraction, microseconds, utc = decode_timestamp(packet, offset, reference_unix_time)
    print(
        f"  {label}: ntp_seconds=0x{seconds:08x}, fraction=0x{fraction:08x}, "
        f"microseconds={microseconds}, utc={utc}"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("server_ip", type=ipaddress.IPv4Address, help="IPv4 address of the SNTP server")
    parser.add_argument("--port", type=int, default=NTP_PORT, help="server UDP port (default: 123)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    request = bytearray(NTP_PACKET_SIZE)
    request[0] = (4 << 3) | 3  # LI=0, version 4, client mode
    request[2] = 6  # poll interval exponent
    request[3] = (-20) & 0xFF
    sent_unix_time = time.time()
    struct.pack_into("!II", request, 40, *ntp_timestamp(sent_unix_time))

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
        client.settimeout(1.0)
        started = time.monotonic()
        client.sendto(request, (str(args.server_ip), args.port))
        print(f"Request sent at {datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='microseconds')}")
        print("Request fields:")
        print("  leap_indicator=0, version=4, mode=3 (client), stratum=0, poll=6, precision=-20")
        describe_timestamp("transmit", request, 40, sent_unix_time)

        try:
            response, address = client.recvfrom(2048)
        except socket.timeout:
            print("No response received within 1 second; assuming the request was dropped.")
            return 1

    received_unix_time = time.time()
    print(
        f"Response received at {datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='microseconds')} "
        f"from {address[0]}:{address[1]} after {time.monotonic() - started:.6f} seconds"
    )
    if len(response) < NTP_PACKET_SIZE:
        print(f"Malformed response: received {len(response)} bytes; expected at least {NTP_PACKET_SIZE}.")
        return 2

    leap_indicator = response[0] >> 6
    version = (response[0] >> 3) & 0x07
    mode = response[0] & 0x07
    precision = struct.unpack_from("!b", response, 3)[0]
    root_delay = struct.unpack_from("!i", response, 4)[0] / 65536.0
    root_dispersion = struct.unpack_from("!I", response, 8)[0] / 65536.0
    reference_id = response[12:16].decode("ascii", errors="replace")
    print("Response fields:")
    print(
        f"  leap_indicator={leap_indicator}, version={version}, mode={mode}, stratum={response[1]}, "
        f"poll={struct.unpack_from('!b', response, 2)[0]}, precision={precision}"
    )
    print(f"  root_delay={root_delay:.6f} seconds, root_dispersion={root_dispersion:.6f} seconds")
    print(f"  reference_id={reference_id!r}")
    describe_timestamp("reference", response, 16, received_unix_time)
    describe_timestamp("originate", response, 24, received_unix_time)
    describe_timestamp("receive", response, 32, received_unix_time)
    describe_timestamp("transmit", response, 40, received_unix_time)

    expected_originate = request[40:48]
    if response[24:32] != expected_originate:
        print("Warning: response originate timestamp does not match this request.")
    if mode != 4:
        print("Warning: response mode is not server mode (4).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
