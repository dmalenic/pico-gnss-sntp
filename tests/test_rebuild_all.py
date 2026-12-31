#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Damir Maleničić

import json
import os
import pty
import re
import select
import signal
import shutil
import subprocess
import tempfile
import time
import unittest
from contextlib import contextmanager
from unittest import mock
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "rebuild-all.sh"
BOARDS = ("pico", "pico_w", "pico2", "pico2_w")
VARIABLES = ("WIFI_SSID", "WIFI_PASSWORD", "TZ")
FAKE_CMAKE = r'''#!/usr/bin/env python3
import json
import os
import signal
import sys
import time
from pathlib import Path

is_build = len(sys.argv) > 1 and sys.argv[1] == "--build"
if is_build:
    board = Path.cwd().name[len("build_"):]
else:
    board = next(arg.split("=", 1)[1] for arg in sys.argv[1:]
                 if arg.startswith("-DPICO_BOARD="))

entry = {
    "operation": "build" if is_build else "configure",
    "board": board,
    "stale_cache_before_configure": (
        not is_build and (Path.cwd() / "CMakeCache.txt").exists()
    ),
    "environment_matches": all(
        os.environ.get(name) == os.environ.get("TEST_EXPECT_" + name)
        for name in ("WIFI_SSID", "WIFI_PASSWORD", "TZ")
    ),
}
with open(os.environ["FAKE_CMAKE_LOG"], "a", encoding="utf-8") as log:
    log.write(json.dumps(entry) + "\n")

if not is_build and os.environ.get("FAKE_CMAKE_NO_PASSWORD_ARTIFACT") != "1":
    (Path.cwd() / "fake-cmake-cache.txt").write_text(
        "WIFI_PASSWORD=" + os.environ["WIFI_PASSWORD"] + "\n",
        encoding="utf-8",
    )
if not is_build and os.environ.get("FAKE_CMAKE_CREATE_UNREMOVABLE") == "1":
    restricted_directory = Path.cwd() / "restricted"
    restricted_directory.mkdir()
    (restricted_directory / "password.txt").write_text(
        "WIFI_PASSWORD=" + os.environ["WIFI_PASSWORD"] + "\n",
        encoding="utf-8",
    )
    restricted_directory.chmod(0o555)

pid_file = os.environ.get("FAKE_CMAKE_PID_FILE")
if pid_file:
    Path(pid_file).write_text(str(os.getpid()), encoding="utf-8")
if os.environ.get("FAKE_CMAKE_IGNORE_SIGTERM") == "1":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)

output_bytes = int(os.environ.get("FAKE_CMAKE_OUTPUT_BYTES", "0"))
output_marker = os.environ.get("FAKE_CMAKE_OUTPUT_MARKER")
if output_bytes and output_marker and not Path(output_marker).exists():
    Path(output_marker).write_text("written", encoding="utf-8")
    sys.stdout.write("X" * output_bytes)
    sys.stdout.flush()

sleep_seconds = float(os.environ.get("FAKE_CMAKE_SLEEP_SECONDS", "0"))
if sleep_seconds:
    time.sleep(sleep_seconds)

if (os.environ.get("FAKE_CMAKE_FAIL_BOARD") == board and
        os.environ.get("FAKE_CMAKE_FAIL_OPERATION") == entry["operation"]):
    sys.exit(17)
'''


class RebuildAllTest(unittest.TestCase):
    def make_project(self, initial_values, expected_values, fail_board=None, fail_operation=None):
        temporary_directory = tempfile.TemporaryDirectory(prefix="rebuild all tests ")
        root = Path(temporary_directory.name)
        shutil.copy2(SCRIPT, root / "rebuild-all.sh")

        fake_bin = root / "fake-bin"
        fake_bin.mkdir()
        fake_cmake = fake_bin / "cmake"
        fake_cmake.write_text(FAKE_CMAKE, encoding="utf-8")
        fake_cmake.chmod(0o755)

        log_path = root / "cmake-calls.jsonl"
        environment = os.environ.copy()
        for name in VARIABLES:
            environment.pop(name, None)
        environment.update(initial_values)
        environment.update({"TEST_EXPECT_" + name: value for name, value in expected_values.items()})
        if fail_board is not None:
            environment["FAKE_CMAKE_FAIL_BOARD"] = fail_board
            environment["FAKE_CMAKE_FAIL_OPERATION"] = fail_operation
        environment["FAKE_CMAKE_LOG"] = str(log_path)
        environment["PATH"] = str(fake_bin) + os.pathsep + environment.get("PATH", "")
        return temporary_directory, root, log_path, environment

    def assert_builds_received_values(self, root, log_path, runs=1):
        entries = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual(len(entries), len(BOARDS) * 2 * runs)
        self.assertTrue(all(entry["environment_matches"] for entry in entries))
        self.assertEqual(
            [entry["board"] for entry in entries if entry["operation"] == "configure"],
            list(BOARDS) * runs,
        )
        self.assertEqual(
            [entry["board"] for entry in entries if entry["operation"] == "build"],
            list(BOARDS) * runs,
        )
        for board in BOARDS:
            self.assertFalse((root / ("build_" + board) / "fake-cmake-cache.txt").exists())

    def run_noninteractive(self, root, environment):
        command = ["bash", str(root / "rebuild-all.sh")]
        process = subprocess.Popen(
            command,
            cwd=root,
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )
        try:
            stdout, stderr = process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            self.terminate_process_group(process)
            process.communicate()
            raise
        return subprocess.CompletedProcess(command, process.returncode, stdout, stderr)

    @staticmethod
    def terminate_process_group(process):
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            pass
        # The group may outlive its leader if a child ignores SIGTERM.
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if process.poll() is None:
            process.wait()

    @contextmanager
    def interactive_process(self, root, environment, command=None):
        master, slave = pty.openpty()
        process = None
        try:
            if command is None:
                command = ["bash", str(root / "rebuild-all.sh")]
            process = subprocess.Popen(
                command,
                cwd=root,
                env=environment,
                stdin=slave,
                stdout=slave,
                stderr=slave,
                close_fds=True,
                start_new_session=True,
            )
            os.close(slave)
            slave = None
            yield process, master, bytearray()
        except BaseException:
            if process is not None:
                self.terminate_process_group(process)
            raise
        finally:
            if process is not None and process.poll() is None:
                self.terminate_process_group(process)
            if slave is not None:
                os.close(slave)
            os.close(master)

    def wait_for_prompt(self, process, master, output, prompt, occurrence):
        prompt = prompt.encode()
        deadline = time.monotonic() + 5
        while output.count(prompt) < occurrence:
            if process.poll() is not None:
                self.fail("script exited before displaying prompt " + prompt.decode())
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                self.fail("timed out waiting for prompt " + prompt.decode())
            ready, _, _ = select.select([master], [], [], remaining)
            if not ready:
                self.fail("timed out waiting for prompt " + prompt.decode())
            try:
                output.extend(os.read(master, 4096))
            except OSError:
                self.fail("terminal closed before displaying prompt " + prompt.decode())

    def finish_interactive(self, process, master, output):
        deadline = time.monotonic() + 10
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise subprocess.TimeoutExpired(process.args, 10, output=bytes(output))
            ready, _, _ = select.select([master], [], [], min(remaining, 0.05))
            if not ready:
                if process.poll() is not None:
                    break
                continue
            try:
                chunk = os.read(master, 4096)
            except OSError:
                if process.poll() is not None:
                    break
                continue
            if not chunk:
                if process.poll() is not None:
                    break
                continue
            output.extend(chunk)
        return_code = process.wait(timeout=max(0, deadline - time.monotonic()))
        return return_code, output.decode(errors="replace")

    def assert_process_terminated(self, pid):
        deadline = time.monotonic() + 3
        proc_stat = Path("/proc") / str(pid) / "stat"
        while time.monotonic() < deadline:
            try:
                stat = proc_stat.read_text(encoding="utf-8")
            except FileNotFoundError:
                return
            state = stat.rsplit(")", 1)[1].strip().split()[0]
            if state in ("Z", "X"):
                return
            time.sleep(0.05)
        self.fail(f"fake CMake process {pid} is still running")

    def test_preconfigured_values_are_exported_to_each_board_build(self):
        values = {
            "WIFI_SSID": "preconfigured network",
            "WIFI_PASSWORD": "private pass",
            "TZ": "UTC0",
        }
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        with temporary_directory:
            result = self.run_noninteractive(root, environment)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertNotRegex(result.stdout, r"(?m)^Wi-Fi SSID: ")
            self.assertNotRegex(result.stdout, r"(?m)^Wi-Fi password: ")
            self.assertNotRegex(result.stdout, r"(?m)^Timezone string: ")
            self.assertNotIn("source ./rebuild-all.sh", result.stdout + result.stderr)
            self.assertIn("Using Wi-Fi password (masked): " + "*" * len(values["WIFI_PASSWORD"]), result.stdout)
            self.assertNotIn(values["WIFI_PASSWORD"], result.stdout)
            self.assert_builds_received_values(root, log_path)

    def test_password_prompt_without_ssid_does_not_show_sourcing_hint(self):
        expected = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(
            {"WIFI_SSID": expected["WIFI_SSID"]}, expected
        )
        with temporary_directory:
            result = self.run_noninteractive(root, environment)
            self.assertEqual(result.returncode, 1)
            self.assertIn("Wi-Fi password", result.stderr)
            self.assertNotIn("source ./rebuild-all.sh", result.stdout + result.stderr)
            self.assertFalse(log_path.exists())

    def test_prompts_retry_empty_values_and_mask_password(self):
        expected = {
            "WIFI_SSID": "home network",
            "WIFI_PASSWORD": "P@ss $\\word!",
            "TZ": "CET-1CEST,M3.5.0,M10.5.0/3",
        }
        temporary_directory, root, log_path, environment = self.make_project({}, expected)
        with temporary_directory:
            with self.interactive_process(root, environment) as (process, master, output):
                prompts_seen = {}
                responses = (
                    ("Wi-Fi SSID: ", b"\n"),
                    ("Wi-Fi SSID: ", (expected["WIFI_SSID"] + "\n").encode()),
                    ("Wi-Fi password: ", b"\n"),
                    ("Wi-Fi password: ", (expected["WIFI_PASSWORD"] + "\n").encode()),
                    ("Timezone string: ", b"\n"),
                    ("Timezone string: ", (expected["TZ"] + "\n").encode()),
                )
                for prompt, response in responses:
                    prompts_seen[prompt] = prompts_seen.get(prompt, 0) + 1
                    self.wait_for_prompt(process, master, output, prompt, prompts_seen[prompt])
                    os.write(master, response)
                return_code, terminal_output = self.finish_interactive(process, master, output)

            self.assertEqual(return_code, 0, terminal_output)
            self.assertEqual(len(re.findall(r"(?m)^Wi-Fi SSID: ", terminal_output)), 2)
            self.assertEqual(len(re.findall(r"(?m)^Wi-Fi password: ", terminal_output)), 2)
            self.assertEqual(len(re.findall(r"(?m)^Timezone string: ", terminal_output)), 2)
            self.assertIn("Wi-Fi password (masked): " + "*" * len(expected["WIFI_PASSWORD"]), terminal_output)
            self.assertNotIn(expected["WIFI_PASSWORD"], terminal_output)
            self.assertIn("cannot be empty", terminal_output)
            self.assert_builds_received_values(root, log_path)

    def test_eof_at_each_prompt_aborts_before_creating_build_directories(self):
        cases = (
            ({}, "Wi-Fi SSID: "),
            ({"WIFI_SSID": "network"}, "Wi-Fi password: "),
            ({"WIFI_SSID": "network", "WIFI_PASSWORD": "secret"}, "Timezone string: "),
        )
        for initial_values, prompt in cases:
            with self.subTest(prompt=prompt):
                expected = {
                    "WIFI_SSID": "network",
                    "WIFI_PASSWORD": "secret",
                    "TZ": "UTC0",
                }
                temporary_directory, root, log_path, environment = self.make_project(initial_values, expected)
                with temporary_directory:
                    with self.interactive_process(root, environment) as (process, master, output):
                        self.wait_for_prompt(process, master, output, prompt, 1)
                        os.write(master, b"\x04")
                        return_code, terminal_output = self.finish_interactive(process, master, output)

                    self.assertEqual(return_code, 1, terminal_output)
                    self.assertIn("no input received", terminal_output)
                    if prompt == "Wi-Fi SSID: ":
                        self.assertIn("source ./rebuild-all.sh", terminal_output)
                    self.assertFalse(log_path.exists())
                    self.assertFalse(any((root / ("build_" + board)).exists() for board in BOARDS))

    def test_sourcing_preserves_prompted_values_and_caller_state(self):
        expected = {
            "WIFI_SSID": "home network",
            "WIFI_PASSWORD": "private pass",
            "TZ": "UTC0",
        }
        temporary_directory, root, log_path, environment = self.make_project({}, expected)
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'initial_pwd=$PWD; source "$REBUILD_SCRIPT"; first_status=$?; '
            'source "$REBUILD_SCRIPT"; second_status=$?; '
            'printf "FIRST_STATUS=%s\\nSECOND_STATUS=%s\\nCALLER_PWD=%s\\n" '
            '"$first_status" "$second_status" "$PWD"; '
            'if declare -F _rebuild_all_main >/dev/null; then printf "HELPERS_LEAKED=yes\\n"; '
            'else printf "HELPERS_LEAKED=no\\n"; fi; '
            'printf "INITIAL_PWD=%s\\n" "$initial_pwd"'
        )
        with temporary_directory:
            with self.interactive_process(root, environment, ["bash", "-c", command]) as \
                    (process, master, output):
                for prompt, value in (
                    ("Wi-Fi SSID: ", expected["WIFI_SSID"]),
                    ("Wi-Fi password: ", expected["WIFI_PASSWORD"]),
                    ("Timezone string: ", expected["TZ"]),
                ):
                    self.wait_for_prompt(process, master, output, prompt, 1)
                    os.write(master, (value + "\n").encode())
                return_code, terminal_output = self.finish_interactive(process, master, output)

            self.assertEqual(return_code, 0, terminal_output)
            self.assertEqual(len(re.findall(r"(?m)^Wi-Fi SSID: ", terminal_output)), 1)
            self.assertEqual(len(re.findall(r"(?m)^Wi-Fi password: ", terminal_output)), 1)
            self.assertEqual(len(re.findall(r"(?m)^Timezone string: ", terminal_output)), 1)
            self.assertIn("FIRST_STATUS=0", terminal_output)
            self.assertIn("SECOND_STATUS=0", terminal_output)
            self.assertIn("CALLER_PWD=" + str(root), terminal_output)
            self.assertIn("INITIAL_PWD=" + str(root), terminal_output)
            self.assertIn("HELPERS_LEAKED=no", terminal_output)
            self.assertNotIn("remain available in this Bash session", terminal_output)
            self.assert_builds_received_values(root, log_path, runs=2)

    def test_sourced_prompt_failure_returns_to_caller(self):
        expected = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project({}, expected)
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'initial_pwd=$PWD; source "$REBUILD_SCRIPT"; source_status=$?; '
            'printf "SOURCE_STATUS=%s\\nCALLER_PWD=%s\\n" "$source_status" "$PWD"; '
            'if declare -F _rebuild_all_main >/dev/null; then printf "HELPERS_LEAKED=yes\\n"; '
            'else printf "HELPERS_LEAKED=no\\n"; fi; printf "AFTER_SOURCE\\n"'
        )
        with temporary_directory:
            with self.interactive_process(root, environment, ["bash", "-c", command]) as \
                    (process, master, output):
                self.wait_for_prompt(process, master, output, "Wi-Fi SSID: ", 1)
                os.write(master, b"\x04")
                return_code, terminal_output = self.finish_interactive(process, master, output)

            self.assertEqual(return_code, 0, terminal_output)
            self.assertIn("SOURCE_STATUS=1", terminal_output)
            self.assertIn("AFTER_SOURCE", terminal_output)
            self.assertIn("CALLER_PWD=" + str(root), terminal_output)
            self.assertIn("HELPERS_LEAKED=no", terminal_output)
            self.assertFalse(log_path.exists())
            self.assertFalse(any((root / ("build_" + board)).exists() for board in BOARDS))

    def test_sourced_build_failure_returns_status_and_cleans_password_artifact(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(
            values, values, fail_board="pico", fail_operation="build"
        )
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'initial_pwd=$PWD; source "$REBUILD_SCRIPT"; source_status=$?; '
            'printf "SOURCE_STATUS=%s\\nCALLER_PWD=%s\\n" "$source_status" "$PWD"; '
            'printf "AFTER_SOURCE\\n"'
        )
        with temporary_directory:
            result = subprocess.run(
                ["bash", "-c", command], cwd=root, env=environment,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, timeout=10, check=False,
            )

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("SOURCE_STATUS=2", result.stdout)
            self.assertIn("AFTER_SOURCE", result.stdout)
            self.assertIn("CALLER_PWD=" + str(root), result.stdout)
            entries = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
            self.assertEqual([(entry["board"], entry["operation"]) for entry in entries],
                             [("pico", "configure"), ("pico", "build")])
            self.assertFalse((root / "build_pico" / "fake-cmake-cache.txt").exists())

    def test_sourced_rebuild_does_not_follow_cdpath(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        other_directory = root / "cdpath-target"
        unrelated_build_directory = other_directory / "build_pico"
        unrelated_build_directory.mkdir(parents=True)
        sentinel = unrelated_build_directory / "sentinel"
        sentinel.write_text("keep this file", encoding="utf-8")
        environment["CDPATH"] = str(other_directory)
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'initial_pwd=$PWD; source "$REBUILD_SCRIPT"; source_status=$?; '
            'printf "SOURCE_STATUS=%s\\nCALLER_PWD=%s\\n" "$source_status" "$PWD"'
        )

        with temporary_directory:
            result = subprocess.run(
                ["bash", "-c", command], cwd=root, env=environment,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, timeout=10, check=False,
            )

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("SOURCE_STATUS=0", result.stdout)
            self.assertIn("CALLER_PWD=" + str(root), result.stdout)
            self.assertTrue(sentinel.exists(), "CDPATH target was unexpectedly cleared")
            self.assert_builds_received_values(root, log_path)

    def test_sourced_rebuild_succeeds_with_inherited_failglob_and_empty_directories(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        for board in BOARDS:
            (root / ("build_" + board)).mkdir()
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'shopt -s failglob; source "$REBUILD_SCRIPT"; source_status=$?; '
            'shopt -q failglob; failglob_status=$?; '
            'printf "SOURCE_STATUS=%s\\nFAILGLOB_STATUS=%s\\n" '
            '"$source_status" "$failglob_status"'
        )

        with temporary_directory:
            result = subprocess.run(
                ["bash", "-c", command], cwd=root, env=environment,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, timeout=10, check=False,
            )

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("SOURCE_STATUS=0", result.stdout)
            self.assertIn("FAILGLOB_STATUS=0", result.stdout)
            self.assert_builds_received_values(root, log_path)

    def test_sourced_rebuild_clears_stale_cache_with_globignore_and_failglob(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        (root / "build_pico").mkdir()
        (root / "build_pico" / "CMakeCache.txt").write_text(
            "STALE_CACHE=1\n", encoding="utf-8"
        )
        environment["REBUILD_SCRIPT"] = str(root / "rebuild-all.sh")
        command = (
            'GLOBIGNORE=CMakeCache.txt; export GLOBIGNORE; shopt -s failglob; '
            'source "$REBUILD_SCRIPT"; source_status=$?; '
            'printf "SOURCE_STATUS=%s\\nGLOBIGNORE=%s\\n" "$source_status" "$GLOBIGNORE"'
        )

        with temporary_directory:
            result = subprocess.run(
                ["bash", "-c", command], cwd=root, env=environment,
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, timeout=10, check=False,
            )

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("SOURCE_STATUS=0", result.stdout)
            self.assertIn("GLOBIGNORE=CMakeCache.txt", result.stdout)
            entries = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
            configure_entries = [entry for entry in entries if entry["operation"] == "configure"]
            self.assertEqual(len(configure_entries), len(BOARDS))
            self.assertFalse(configure_entries[0]["stale_cache_before_configure"])
            self.assert_builds_received_values(root, log_path)

    def test_interactive_process_start_failure_closes_both_pty_descriptors(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, _, environment = self.make_project(values, values)

        with temporary_directory:
            master, slave = pty.openpty()
            try:
                with mock.patch("pty.openpty", return_value=(master, slave)), \
                        mock.patch("subprocess.Popen", side_effect=FileNotFoundError("missing")):
                    with self.assertRaises(FileNotFoundError):
                        with self.interactive_process(root, environment):
                            self.fail("interactive process unexpectedly started")

                for descriptor in (master, slave):
                    try:
                        os.fstat(descriptor)
                    except OSError:
                        continue
                    self.fail(f"PTY descriptor {descriptor} remained open")
            finally:
                for descriptor in (master, slave):
                    try:
                        os.close(descriptor)
                    except OSError:
                        pass

    def test_noninteractive_timeout_terminates_fake_cmake_descendant(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, _, environment = self.make_project(values, values)
        pid_file = root / "fake-cmake.pid"
        environment["FAKE_CMAKE_PID_FILE"] = str(pid_file)
        environment["FAKE_CMAKE_SLEEP_SECONDS"] = "30"

        with temporary_directory:
            with self.assertRaises(subprocess.TimeoutExpired):
                self.run_noninteractive(root, environment)

            self.assertTrue(pid_file.exists(), "fake CMake did not start before timeout")
            self.assert_process_terminated(int(pid_file.read_text(encoding="utf-8")))

    def test_interactive_timeout_propagates_after_process_cleanup(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, _, environment = self.make_project(values, values)
        pid_file = root / "fake-cmake.pid"
        environment["FAKE_CMAKE_PID_FILE"] = str(pid_file)
        environment["FAKE_CMAKE_IGNORE_SIGTERM"] = "1"
        environment["FAKE_CMAKE_SLEEP_SECONDS"] = "30"

        with temporary_directory:
            with self.interactive_process(root, environment) as (process, master, output):
                with self.assertRaises(subprocess.TimeoutExpired) as timeout:
                    self.finish_interactive(process, master, output)
                self.assertEqual(timeout.exception.timeout, 10)

            self.assertIsNotNone(process.poll(), "timed-out process group was not terminated")
            self.assertTrue(pid_file.exists(), "fake CMake did not start before timeout")
            self.assert_process_terminated(int(pid_file.read_text(encoding="utf-8")))

    def test_interactive_output_is_drained_while_process_runs(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        output_marker = root / "large-output-written"
        environment["FAKE_CMAKE_OUTPUT_BYTES"] = str(1024 * 1024)
        environment["FAKE_CMAKE_OUTPUT_MARKER"] = str(output_marker)

        with temporary_directory:
            with self.interactive_process(root, environment) as (process, master, output):
                return_code, terminal_output = self.finish_interactive(process, master, output)

            self.assertEqual(return_code, 0, terminal_output[-1000:])
            self.assertGreaterEqual(terminal_output.count("X"), 1024 * 1024)
            self.assertTrue(output_marker.exists())
            self.assert_builds_received_values(root, log_path)

    def test_cleanup_without_password_matches_succeeds(self):
        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        environment["FAKE_CMAKE_NO_PASSWORD_ARTIFACT"] = "1"

        with temporary_directory:
            result = self.run_noninteractive(root, environment)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assert_builds_received_values(root, log_path)

    def test_cleanup_failure_returns_nonzero_as_unprivileged_user(self):
        if os.geteuid() == 0:
            self.skipTest("permission-denied cleanup must run without root privileges")

        values = {"WIFI_SSID": "network", "WIFI_PASSWORD": "secret", "TZ": "UTC0"}
        temporary_directory, root, log_path, environment = self.make_project(values, values)
        environment["FAKE_CMAKE_CREATE_UNREMOVABLE"] = "1"
        restricted_directory = root / "build_pico" / "restricted"

        with temporary_directory:
            try:
                result = self.run_noninteractive(root, environment)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("Could not clean all generated files containing WIFI_PASSWORD", result.stderr)
                self.assertTrue((restricted_directory / "password.txt").exists())
                entries = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
                self.assertEqual([(entry["board"], entry["operation"]) for entry in entries],
                                 [("pico", "configure"), ("pico", "build")])
            finally:
                if restricted_directory.exists():
                    restricted_directory.chmod(0o755)


if __name__ == "__main__":
    unittest.main()