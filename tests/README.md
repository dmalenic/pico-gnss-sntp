# Tests

This directory contains Python integration tests for the repository's serial-capture and rebuild scripts. These files are test code, not part of the firmware or production application. The rebuild-script tests use a fake CMake executable and temporary build directories; they do not delete or configure the project's real build directories.

Run the tests from the project root with:

```sh
python3 -m unittest discover -s tests
```

The tests use Python's `unittest` assertions; the C/C++ `NDEBUG` macro does not disable them.