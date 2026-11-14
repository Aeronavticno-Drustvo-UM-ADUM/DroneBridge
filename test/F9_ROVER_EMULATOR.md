# F9 rover emulator

`f9_rover_emulator.py` lets a PC stand in for a u-blox F9 rover receiver. It
reads raw RTCM3 corrections from the AIR receiver and sends native UBX GPS data
to INAV. It does not use MAVLink `GPS_INPUT` and does not require an ESP32.
This is useful for exercising the INAV GPS/RTK path and the DroneBridge AIR
correction output independently.

## Wiring

Use two separate USB-to-3.3 V TTL UART adapters:

```text
AIR receiver RTCM TX (TTL-A) ──> PC adapter RX
INAV GPS UART TX (TTL-B)     ──> PC adapter RX
PC adapter TX                ──> INAV GPS UART RX
All signal grounds           ──> common GND
```

Cross TX and RX at each UART connection and connect a common ground. The AIR
side is read-only: connect its RTCM output to the PC adapter RX; do not connect
the PC TX to the AIR receiver. The INAV side is bidirectional because the
emulator sends UBX navigation messages and receives INAV UBX configuration
requests. Use 3.3 V logic levels, not 5 V TTL. Each UART RX pin must have only
one active TX driver. Do not connect the AIR RTCM stream and the emulator TX
to the same RX pin.

## Install and run with hardware

Python 3 is required. Install `pyserial` only when using serial ports:

```sh
python3 -m pip install pyserial
python3 test/f9_rover_emulator.py \
  --inav-port /dev/cu.usbserial-INAV \
  --rtcm-port /dev/cu.usbserial-AIR \
  --baud 115200 --rtcm-baud 115200 --fix auto --duration 60
```

On Windows, use the assigned COM port names, for example `--inav-port
COM5 --rtcm-port COM6`. The same serial device cannot be selected for both
connections. Stop with Ctrl+C or use `--duration` to stop automatically.

The INAV GPS provider should be **UBLOX**, with the GPS UART set to **115200**
and **auto-config enabled** so INAV can request the supported UBX message
configuration. Disable **auto-baud** and select the matching explicit baud
rate. The emulator can respond to supported UBX configuration requests; it
does not change the physical UART baud rate dynamically or claim full INAV
auto-baud support. Check the selected GPS UART baud matches `--baud`.

## Run without a board (INAV SITL)

Connect to an existing INAV SITL UART TCP server. A local TCP listener can
inject raw RTCM3 bytes from another process:

```sh
python3 test/f9_rover_emulator.py \
  --inav-tcp 127.0.0.1:5762 \
  --rtcm-listen 127.0.0.1:15770 \
  --fix auto --duration 60
```

Configure the INAV simulation's GPS UART 3 TCP endpoint to listen on port
5762; the emulator initiates that connection. Use the simulation's GPS port,
not its MSP connection (often port 5760). The emulator does not change INAV
firmware or write INAV settings. `--rtcm-listen` accepts one RTCM producer at
a time and binds only to loopback addresses. Connect a producer to port 15770
and write raw RTCM3 bytes. For example, `nc 127.0.0.1 15770 < corrections.rtcm`
can replay a file. A serial RTCM source is also optional in SITL mode using
`--rtcm-port`.
TCP-only operation uses Python's standard library and needs no `pyserial`.

## Emulator settings

The default trajectory is stationary at latitude 46°, longitude 14°, and
300 m MSL. Use `--lat`, `--lon`, `--alt-msl`, `--north`, `--east`, and `--down`
to set location and NED velocity. `--rate-hz` sets the UBX navigation update
rate initially; INAV auto-configuration may override it. `--fix` accepts
`nofix`, `3d`, `float`, `fixed`, and `auto`; `auto`
uses recent valid RTCM input to simulate correction-dependent fix quality.
The generated position and motion remain synthetic and independent of the
content of RTCM; this tool does not perform RTK positioning. The correction
timeout is controlled by `--correction-timeout-s`.

The process writes one compact JSON status line per second, including protocol
counters, and uses monotonic time for scheduling. Reads are limited to 4096
bytes at a time. Pending INAV output is bounded; a stalled output or full queue
stops with an error instead of silently truncating UBX packets. TCP connection
attempts have a three-second timeout and disconnects stop the run. No firmware
is flashed and no INAV firmware settings are changed. UBX configuration
requests from INAV receive emulator responses only; they do not write settings
to a real INAV target or receiver.

## Smoke check

The core protocol can be loaded and its basic packet scheduling checked without
hardware or optional dependencies:

```sh
python3 test/f9_rover_emulator.py --self-test
```

Run the protocol and local TCP transport regression tests with:

```sh
python3 -m unittest discover -s test -p test_f9_rover_emulator.py -v
```

To test the emulator against an existing native INAV SITL executable, run:

```sh
python3 test/f9_inav_sitl_test.py --binary /path/to/inav_10.0.0_SITL
```

That test creates a new temporary simulation EEPROM, configures its normal
UBLOX GPS driver with auto-configuration enabled, and checks the moving GPS fix
through MSP. It uses localhost TCP ports 15860–15867 by default; select another
range with `--base-port`. The INAV repository, installed firmware, real
flight-controller settings, and connected serial devices are untouched.

This tool implements the INAV-facing F9 protocol subset, not a complete receiver:
MON-VER/GNSS/RF polls, NAV-PVT/SAT/SIG, relevant CFG-VALSET commands, and legacy
configuration acknowledgements. Configuration lives only in emulator RAM.
Unsupported commands receive no response or NAK as appropriate. Serial auto-baud
and real RF measurements are not emulated. GPS time uses a configurable core
assumption of an 18-second GPS–UTC offset.
