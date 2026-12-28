# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić
#
import csv
import subprocess
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from zoneinfo_to_csv import build_zone_rows, write_zones_csv


def make_tzif(version, footer):
    counts = (0, 0, 0, 0, 1, 4)
    header = b"TZif" + version + (b"\0" * 15) + struct.pack(">6I", *counts)
    block = b"\0" * 6 + b"UTC\0"
    return header + block + header + block + b"\n" + footer.encode("ascii") + b"\n"


class ZoneinfoToCsvTests(unittest.TestCase):
    def setUp(self):
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name) / "zoneinfo"
        self.root.mkdir()

    def tearDown(self):
        self.temporary_directory.cleanup()

    def test_recurses_and_reads_symlinked_city_files(self):
        (self.root / "RootZone").write_text("ignored", encoding="utf-8")
        city_directory = self.root / "America"
        nested_directory = city_directory / "Argentina"
        nested_directory.mkdir(parents=True)
        source = city_directory / "Buenos_Aires"
        source.write_text("timezone data", encoding="utf-8")
        (nested_directory / "Buenos_Aires").symlink_to(source)

        self.assertEqual(
            [
                ("America/Buenos_Aires", "timezone data"),
                ("Argentina/Buenos_Aires", "timezone data"),
            ],
            build_zone_rows(self.root),
        )

    def test_writes_csv_quoting_and_multiline_text_verbatim(self):
        city = self.root / "Example"
        city.mkdir()
        timezone_string = 'line,\r\n"one"\rline two\n'
        (city / "City").write_text(timezone_string, encoding="utf-8")
        (city / "Other").write_text("another zone", encoding="utf-8")
        output = Path(self.temporary_directory.name) / "zones.csv"

        write_zones_csv(self.root, output)

        self.assertEqual(
            b'"Example/City","line,\r\n""one""\rline two\n"\n'
            b'"Example/Other","another zone"\n',
            output.read_bytes(),
        )
        with output.open(encoding="utf-8", newline="") as csv_file:
            self.assertEqual(
                [
                    ["Example/City", timezone_string],
                    ["Example/Other", "another zone"],
                ],
                list(csv.reader(csv_file)),
            )

    def test_uses_windows_line_endings_without_translating_field_contents(self):
        city = self.root / "Example"
        city.mkdir()
        timezone_string = "line\r\nline two\n"
        (city / "City").write_text(timezone_string, encoding="utf-8")
        output = Path(self.temporary_directory.name) / "zones.csv"

        with patch("zoneinfo_to_csv.os.linesep", "\r\n"):
            write_zones_csv(self.root, output)

        self.assertEqual(
            b'"Example/City","line\r\nline two\n"\r\n',
            output.read_bytes(),
        )

    def test_sorts_complete_csv_rows_like_system_sort(self):
        america = self.root / "America"
        nested_africa = america / "Africa"
        europe_africa = self.root / "Europe" / "Africa"
        nested_africa.mkdir(parents=True)
        europe_africa.mkdir(parents=True)
        (america / "Local").write_text("local", encoding="utf-8")
        (nested_africa / "Accra").write_text("zulu", encoding="utf-8")
        (europe_africa / "Accra").write_text("africa", encoding="utf-8")
        output = Path(self.temporary_directory.name) / "zones.csv"

        write_zones_csv(self.root, output)

        generated_csv = output.read_bytes()
        sorted_csv = subprocess.run(
            ["sort"], input=generated_csv, capture_output=True, check=True
        ).stdout
        self.assertEqual(sorted_csv, generated_csv)
        with output.open(encoding="utf-8", newline="") as csv_file:
            self.assertEqual(
                [
                    ["Africa/Accra", "africa"],
                    ["Africa/Accra", "zulu"],
                    ["America/Local", "local"],
                ],
                list(csv.reader(csv_file)),
            )

    def test_reads_posix_footer_from_tzif(self):
        city = self.root / "America"
        city.mkdir()
        (city / "New_York").write_bytes(
            make_tzif(b"3", "EST5EDT,M3.2.0,M11.1.0")
        )

        self.assertEqual(
            [("America/New_York", "EST5EDT,M3.2.0,M11.1.0")],
            build_zone_rows(self.root),
        )

    def test_preserves_empty_tzif_footer_as_empty_string(self):
        city = self.root / "Etc"
        city.mkdir()
        (city / "Empty").write_bytes(make_tzif(b"2", ""))

        self.assertEqual([("Etc/Empty", "")], build_zone_rows(self.root))

    def test_rejects_malformed_tzif(self):
        city = self.root / "Etc"
        city.mkdir()
        (city / "Broken").write_bytes(b"TZif3")

        with self.assertRaises(ValueError):
            build_zone_rows(self.root)


if __name__ == "__main__":
    unittest.main()