# Tests

This directory contains test code for the SparkFun u-blox GNSS port:

- `host/` contains the host UART test and Pico API mocks.
- `pico/` contains a Pico consumer used to check that the port can be built and linked with the Pico SDK.

Build and run the host test from the project root with:

```sh
cmake -S libraries/SparkFun/SparkFun_u-blox_GNSS_v4-port/tests/host -B build/sparkfun-gnss-host-tests -DCMAKE_BUILD_TYPE=Debug
cmake --build build/sparkfun-gnss-host-tests
./build/sparkfun-gnss-host-tests/gnss_uart_host_test
```

The host C++ test uses `assert` for its checks. Build C++ tests with assertions enabled: when `NDEBUG` is defined, `assert` expressions are removed, including any calls placed inside those expressions. Do not use a Release configuration or pass `-DNDEBUG` for assertion-based tests.

The Pico consumer is a build/link check rather than a host test. Its CMake project requires `PICO_SDK_PATH`; see `pico/CMakeLists.txt` for that prerequisite.