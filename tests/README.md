# Tests

This directory contains Python integration tests for the repository's serial-capture script. These files are test code, not part of the firmware or production application.

Run the tests from the project root with:

```sh
python3 -m unittest discover -s tests
```

The tests use Python's `unittest` assertions; the C/C++ `NDEBUG` macro does not disable them.