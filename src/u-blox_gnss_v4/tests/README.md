# Tests and test utilities

This directory contains test code and test-only support files for the GNSS demo. The C++ files exercise calendar conversion, SNTP client/server behavior, and event logging; `fakes/` provides host substitutes for Pico and lwIP interfaces. `check_gnss_ram_placement.py` checks a built firmware ELF, and `sntp_client.py` is a Linux one-shot SNTP test client. These are not production application modules.

The standalone host-test commands and the SNTP client invocation are documented in the [GNSS demo README](../README.md).

The C++ test programs use `assert` for checks, and some assertions call the code under test. When `NDEBUG` is defined, those expressions are removed, so a test can silently stop exercising behavior as well as stop checking results. Build and run these tests with assertions enabled; do not use a Release configuration or pass `-DNDEBUG`.