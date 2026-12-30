#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić

import os
import pty
import subprocess
import tempfile
import time
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "capture_serial.sh"


class CaptureSerialCommTest(unittest.TestCase):
    def setUp(self):
        self.stderr_buffer = ""

    def run_script(self, *args, cwd):
        return subprocess.run(
            [str(SCRIPT), *args],
            cwd=cwd,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=5,
            check=False,
        )

    def wait_for(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.02)
        self.fail("condition was not met before timeout")

    def test_requires_two_nonempty_arguments(self):
        with tempfile.TemporaryDirectory() as directory:
            invalid_args = ((), ("/dev/null",), ("/dev/null", "out", "extra"), ("", "out"), ("/dev/null", ""))
            for args in invalid_args:
                with self.subTest(args=args):
                    result = self.run_script(*args, cwd=directory)
                    self.assertEqual(result.returncode, 2)
                    self.assertIn("Usage:", result.stderr)

    def test_reports_invalid_output_path(self):
        with tempfile.TemporaryDirectory() as directory:
            result = self.run_script("/dev/null", str(Path(directory) / "missing" / "capture.log"), cwd=directory)
            self.assertEqual(result.returncode, 1)
            self.assertIn("Cannot open output file", result.stderr)

    def test_delayed_device_capture_and_reconnect(self):
        with tempfile.TemporaryDirectory(prefix="serial capture ") as directory:
            root = Path(directory)
            device = root / "serial port"
            output = root / "capture output.log"
            output.write_bytes(b"existing\n")
            process = subprocess.Popen(
                [str(SCRIPT), str(device), str(output)],
                cwd=root,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
            )
            master_one = slave_one = master_two = slave_two = None
            try:
                self.wait_for(lambda: self.read_stderr(process).count("does not exist") >= 1)
                time.sleep(1.1)
                self.assertEqual(self.read_stderr(process).count("does not exist"), 1)
                self.assertFalse((root / "2").exists())

                master_one, slave_one = pty.openpty()
                first_slave_path = os.ttyname(slave_one)
                os.symlink(first_slave_path, device)
                os.close(slave_one)
                slave_one = None
                os.write(master_one, b"first connection\n")
                self.wait_for(lambda: b"first connection\n" in output.read_bytes())

                device.unlink()
                os.close(master_one)
                master_one = None
                self.wait_for(lambda: self.read_stderr(process).count("does not exist") >= 2)
                time.sleep(1.1)
                self.assertEqual(self.read_stderr(process).count("does not exist"), 2)

                master_two, slave_two = pty.openpty()
                second_slave_path = os.ttyname(slave_two)
                os.symlink(second_slave_path, device)
                os.close(slave_two)
                slave_two = None
                os.write(master_two, b"second connection\n")
                self.wait_for(lambda: b"second connection\n" in output.read_bytes())
                self.assertTrue(output.read_bytes().startswith(b"existing\n"))
            finally:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2)
                for descriptor in (master_one, slave_one, master_two, slave_two):
                    if descriptor is not None:
                        os.close(descriptor)
                process.stderr.close()

    def read_stderr(self, process):
        import select

        ready, _, _ = select.select([process.stderr], [], [], 0)
        if ready:
            self.stderr_buffer += os.read(process.stderr.fileno(), 4096).decode(errors="replace")
        return self.stderr_buffer


if __name__ == "__main__":
    unittest.main()