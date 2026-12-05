# Native unit tests

The ESP-NOW parser regression tests are a standalone CTest project. Configure and run them with a host C compiler:

```powershell
cmake -S test -B build-unit-tests -G Ninja
cmake --build build-unit-tests
ctest --test-dir build-unit-tests --output-on-failure
```

The tests cover interleaved fragments from multiple AIR MAC addresses, sequence gaps, 32-bit sequence wraparound, and parser-table capacity.

`db_espnow_v2_test` covers legacy envelope byte compatibility, authenticated v2 payloads
through the maximum payload size, malformed envelopes and buffers, and atomic RTCM bundle
round trips and rejection cases. This test requires host mbedtls headers and the
`mbedcrypto` library; CMake reports a clear configuration error if either is missing.
Install the host dependency with `brew install mbedtls` on macOS or
`apt install libmbedtls-dev` on Debian/Ubuntu. These are host-test dependencies;
firmware builds use ESP-IDF's bundled mbedtls.

On macOS with Homebrew mbedtls, select the SDK explicitly if the default SDK does
not link on the host:

```sh
cmake -S test -B build-unit-tests -G Ninja -DCMAKE_OSX_SYSROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX15.4.sdk
cmake --build build-unit-tests
ctest --test-dir build-unit-tests --output-on-failure
```

After configuring the firmware with ESP-IDF, the same workflow is available as
a project target:

```powershell
cmake --build build --target db_esp32_unit_tests
```

This target creates a separate native test build below `build/unit-tests`, then
builds and runs it with CTest. A host C compiler is required.

The serial-read error contract is exercised against both driver backends using
the production wrapper and injected driver results:

```sh
python3 -m unittest discover -s test -p test_serial_read_contract.py
```

This requires a host C compiler with AddressSanitizer and UBSan support.

## F9 rover emulator

`f9_rover_emulator.py` receives raw RTCM from the AIR output and generates native
UBX GPS packets for INAV's normal UBLOX driver. It supports serial adapters and
board-free TCP operation. See [the setup and test guide](F9_ROVER_EMULATOR.md).

# RTCM link range test (hardware, two laptops)

Moved to [field_tests/rtcm_dropout](../field_tests/rtcm_dropout/README.md): the `rtcm_range.py` tool, its two test
profiles and the field results. It loads `rtk_emulator.py` from this folder.
