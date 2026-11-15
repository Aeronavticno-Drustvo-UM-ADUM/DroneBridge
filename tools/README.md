# Profile tool

`dbctl.py` validates profiles, prepares private factory NVS, builds target-specific
firmware, backs up/checks a device before flashing, and manages firmware through
an independent USB/UART JSON console.

See [commissioning and test-day debugging](../docs/COMMISSIONING.md) for setup,
wiring, secrets, preservation of existing NVS, factory provisioning and staged
acceptance checks.

```sh
python tools/dbctl.py --help
python tools/dbctl.py validate profiles/base-c3-dualuart.json
python -m unittest discover -s test -p test_profile_tool.py -v
```

Do not run firmware builds concurrently: the existing frontend build directory is
shared. All generated factory NVS and full-flash backups contain private data;
keep output under the ignored `build/` directory or a protected location.

# Serial console

`dbconsole.py` connects to a running unit's UART (or its USB log) to watch the traffic and read or change settings.
It needs `pyserial` and `pymavlink`.

```sh
python tools/dbconsole.py /dev/cu.usbserial-1130 monitor          # live table of all MAVLink traffic
python tools/dbconsole.py /dev/cu.usbserial-1130 params           # all settings of the connected unit
python tools/dbconsole.py /dev/cu.usbserial-1130 set serial_timeout 10
python tools/dbconsole.py /dev/cu.usbserial-1130 shell            # interactive prompt
python tools/dbconsole.py /dev/cu.usbmodem11201 log --reset       # USB log incl. boot
python -m unittest discover -s test -p test_dbconsole.py -v       # tests against simulated units
```

Wire the adapter in place of the flight controller (adapter RX to ESP TX, adapter TX to ESP RX, GND). Watching works in
every serial mode; settings need MAVLink mode (proto 4). Before it reads or writes a setting the tool claims MAVLink
system id 77 with a heartbeat, so only the connected unit answers: requests on an air unit's UART also go over the
radio, and the far unit would otherwise answer or apply a change too. Text settings (SSID, passwords, ESP-NOW secret,
IP addresses) are not available over MAVLink; use the web page or `mgmt` (management console, `mgmt_mode` 1 or 2).

## Console window

`dbconsole_gui.py` is a desktop window for the unit you are plugged into (needs `PySide6` and `pyserial`):

```sh
python tools/dbconsole_gui.py
```

Pick the unit's USB port and press Connect. The log works on every unit with a USB console; diagnostics (live
counters for every stage: serial in, RTCM in/valid/skipped, radio queued/sent/failed/received, RTK output), all
settings including text ones, and reboot use the management console, so the unit needs `mgmt_mode` 1. Opening an
ESP32's USB port on macOS can restart the unit, so stay connected while you watch.
Tests: `QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p "test_dbconsole*.py"`.
