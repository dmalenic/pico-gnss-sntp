#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#
"""Create a CSV of zoneinfo location names and timezone strings."""

import argparse
import csv
import io
import os
import struct
import subprocess
import sys
from pathlib import Path


_TZIF_HEADER_SIZE = 44
_TZIF_VERSIONS_WITH_FOOTER = {b"2", b"3", b"4"}


def _read_tzif_header(data, offset):
    if offset + _TZIF_HEADER_SIZE > len(data):
        raise ValueError("truncated TZif header")
    if data[offset:offset + 4] != b"TZif":
        raise ValueError("invalid TZif header")

    version = data[offset + 4:offset + 5]
    counts = struct.unpack_from(">6I", data, offset + 20)
    return version, counts


def _tzif_block_end(data, offset, counts, time_size):
    gmt_count, standard_count, leap_count, time_count, type_count, char_count = counts
    block_size = (
        time_count * time_size
        + time_count
        + type_count * 6
        + char_count
        + leap_count * (time_size + 4)
        + standard_count
        + gmt_count
    )
    end = offset + block_size
    if end > len(data):
        raise ValueError("truncated TZif data block")
    return end


def _timezone_string_from_tzif(data):
    version, first_counts = _read_tzif_header(data, 0)
    if version not in _TZIF_VERSIONS_WITH_FOOTER:
        raise ValueError(f"unsupported TZif version {version!r}; expected v2, v3, or v4")

    second_header_offset = _tzif_block_end(
        data, _TZIF_HEADER_SIZE, first_counts, 4
    )
    second_version, second_counts = _read_tzif_header(data, second_header_offset)
    if second_version != version:
        raise ValueError("inconsistent TZif header versions")

    second_block_offset = second_header_offset + _TZIF_HEADER_SIZE
    footer_offset = _tzif_block_end(data, second_block_offset, second_counts, 8)
    footer = data[footer_offset:]
    if len(footer) < 2 or footer[0:1] != b"\n" or footer[-1:] != b"\n":
        raise ValueError("missing or malformed TZif POSIX footer")

    timezone_string = footer[1:-1]
    if b"\n" in timezone_string:
        raise ValueError("malformed TZif POSIX footer")
    try:
        return timezone_string.decode("ascii")
    except UnicodeDecodeError as error:
        raise ValueError("TZif POSIX footer is not ASCII") from error


def _read_timezone_string(path):
    data = path.read_bytes()
    if data.startswith(b"TZif"):
        return _timezone_string_from_tzif(data)

    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError as error:
        raise ValueError("unsupported binary timezone file") from error
    if "\0" in text:
        raise ValueError("unsupported binary timezone file")
    return text


def _serialize_csv_row(row):
    output = io.StringIO(newline="")
    csv.writer(
        output, quoting=csv.QUOTE_ALL, lineterminator="\r\n"
    ).writerow(row)
    return output.getvalue()[:-2]


def _sort_csv_rows(rows):
    serialized_rows = [
        _serialize_csv_row(row).encode("utf-8") for row in rows
    ]
    if not serialized_rows:
        return []

    try:
        sorted_records = subprocess.run(
            ["sort", "-z"],
            input=b"\0".join(serialized_rows) + b"\0",
            stdout=subprocess.PIPE,
            check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError) as error:
        raise ValueError(f"system sort failed: {error}") from error

    sorted_records = sorted_records.split(b"\0")
    if sorted_records[-1] == b"":
        sorted_records.pop()

    rows = []
    for record in sorted_records:
        csv_record = record.decode("utf-8")
        parsed_rows = list(csv.reader(io.StringIO(csv_record, newline="")))
        if len(parsed_rows) != 1:
            raise ValueError("system sort returned a malformed CSV record")
        rows.append(tuple(parsed_rows[0]))
    return rows


def build_zone_rows(zoneinfo_root):
    """Return sorted (parent-directory/city, timezone-string) rows."""
    root = Path(zoneinfo_root)
    if not root.is_dir():
        raise NotADirectoryError(f"zoneinfo directory does not exist: {root}")

    rows = []
    for current_directory, directories, filenames in os.walk(root, followlinks=False):
        current_path = Path(current_directory)
        directories[:] = sorted(
            name for name in directories
            if not (current_path / name).is_symlink()
        )
        if current_path == root:
            continue
        for filename in sorted(filenames):
            city_path = current_path / filename
            if not city_path.is_file():
                continue
            try:
                timezone_string = _read_timezone_string(city_path)
            except (OSError, ValueError) as error:
                raise ValueError(f"cannot read {city_path}: {error}") from error
            location = f"{current_path.name}/{filename}"
            rows.append((location, timezone_string))

    return _sort_csv_rows(rows)


def write_zones_csv(zoneinfo_root, output_path):
    rows = build_zone_rows(zoneinfo_root)
    with Path(output_path).open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.writer(
            csv_file, quoting=csv.QUOTE_ALL, lineterminator=os.linesep
        )
        writer.writerows(rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--zoneinfo-dir",
        default="/usr/share/zoneinfo",
        help="zoneinfo directory to read (default: %(default)s)",
    )
    parser.add_argument(
        "--output",
        default="zones.csv",
        help="CSV output path (default: %(default)s)",
    )
    args = parser.parse_args(argv)

    try:
        write_zones_csv(args.zoneinfo_dir, args.output)
    except (OSError, ValueError) as error:
        print(f"zoneinfo_to_csv.py: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())