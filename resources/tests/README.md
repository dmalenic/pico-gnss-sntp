# Tests

This directory contains Python unit tests for the timezone-data-to-CSV utility in `resources`. These files are test code, not part of the firmware or production application.

Run the tests from the `resources` directory with:

```sh
python3 -m unittest discover -s tests
```

The tests use Python's `unittest` assertions; the C/C++ `NDEBUG` macro does not disable them.