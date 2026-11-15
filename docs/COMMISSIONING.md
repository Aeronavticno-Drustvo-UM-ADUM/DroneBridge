# DroneBridge profile commissioning and field debugging

Use ESP-IDF **5.4.4**. The host tool uses Python 3.10+ and the standard library;
only management serial access needs `pyserial` (already provided by the IDF
Python environment on the development bench). This workflow does not implement
OTA, ESP32-C5 support, or support for a newer IDF release.

The profiles describe desired settings. A successful `validate` or `build` does
not mean that those settings are running on a connected device. Use `config`,
reboot, and `readback`/`status` to commission an existing device. The normal
firmware flash preserves NVS, so compiled defaults do not replace saved settings.

## Device profiles and wiring

The recommended base uses two UARTs, leaving USB for management. The legacy
USB RTCM profile preserves the existing bench wiring. New base UART wiring has
to be tested physically before treating that path as commissioned.

| Profile | Target | Main data | Dedicated RTCM | Management |
| --- | --- | --- | --- | --- |
| `base-c3-dualuart.json` | ESP32-C3 | UART1 TX0/RX1, MAVLink, 115200 | UART0 RX20, 115200, raw RTCM3 input; TX21 unused | USB |
| `air-c6-uart.json` | ESP32-C6 | UART1 TX19/RX20, MAVLink, 115200 | UART0 TX16, 115200, raw RTCM3 output | USB |
| `base-c3-uart.json` | ESP32-C3 | UART1 TX5/RX4, raw RTCM3, 115200 | None | USB |
| `base-c3-usb-rtcm.json` | ESP32-C3 | USB raw RTCM3, protocol 6 | None | OFF |
| `monitor-c3-usb.json` | ESP32-C3 | USB MAVLink | None | OFF |
| `monitor-c3-usb-uart-mgmt.json` | ESP32-C3 | USB MAVLink | None | UART0 TX21/RX20, 115200 |

The AIR profile enables `espnow_air2air=1` so rover AIR-originated MAVLink can
reach the plane AIR receiver. Verify the expected source/destination IDs at the
flight controller; enabling reception is not proof of correct message routing.
Monitor profiles use `monitor_rx_all=1` to observe GND-originated traffic while
suppressing local control/RTCM execution.

All examples use channel 6, ESP-NOW v2, the same `link_group` and the same link
secret environment reference. Keep these matched when cloning profiles for more
devices. `link_group` is an operator label; the actual shared secret determines
the encrypted group. `identity.rover_sysid=11` and `identity.plane_sysid=21`
document the external devices and do not reconfigure their MAVLink system IDs.
Configure those IDs on the rover/flight controller as appropriate.

The examples request `build.phy="lr250k"` and matching runtime
`espnow_phy=1`. The firmware supports `0` for the SDK default, `1` for LR
250 kbit/s and `2` for LR 500 kbit/s. A profile with inconsistent or unsupported
PHY settings is rejected. Applying and rebooting a profile requests that rate;
verify the applied PHY in device status and actual radio traffic. A successful
build alone is not evidence of the active over-air rate. Monitor profiles enable
`monitor_rx_all=1` so they can receive other GND-originated packets without
executing those packets as local control/RTCM traffic.

Connect 3.3 V UART logic and common ground. Each RX must have one TX driver.
For the default base connect GNSS TX to C3 GPIO20; for AIR connect GPIO16 TX to
the rover GNSS RTCM RX. AIR GPIO19 TX goes to flight-controller telemetry RX,
and GPIO20 RX receives its telemetry TX. Do not connect an adapter's VCC to an
already powered board. GPIO availability also depends on the actual board;
the validator rejects known flash/USB/reserved pins but cannot inspect wiring.

## Environment and private secrets

On the project's Windows installation, open PowerShell and load the configured
IDF environment:

```powershell
. C:\Espressif\tools\Microsoft.v5.4.4.PowerShell_profile.ps1
python tools/dbctl.py validate profiles/base-c3-dualuart.json
```

On this Mac the installed environment uses Python 3.12. Put that environment
before a newer Homebrew Python when sourcing IDF:

```sh
export PATH="$HOME/.espressif/python_env/idf5.4_py3.12_env/bin:/opt/homebrew/opt/python@3.12/libexec/bin:/opt/homebrew/bin:$PATH"
source "$HOME/esp/v5.4.4/esp-idf/export.sh"
python tools/dbctl.py validate profiles/air-c6-uart.json
```

No secret is included in the example profiles. Set `DB_FIELD_LINK_SECRET` to
43 Base64URL characters generated from secure randomness (for example Python's
`secrets.token_urlsafe(32)`), and `DB_DEVICE_ADMIN_PASSWORD` to a private 8–63-byte
Wi-Fi administrator password. Every member of the radio group must receive the
same link secret. Do not generate a new link secret when updating just one
member of an existing group; obtain the existing secret from its private backup.
Do not put real secrets in a command line, repository file, issue, or log.

For persistent local use, copy a profile into an ignored/private directory and
replace its references with private files:

```json
"secrets": {
  "espnow_secret": {"file": "/private/path/link-secret.txt"},
  "wifi_pass": {"file": "/private/path/admin-password.txt"}
}
```

Relative secret paths resolve against the profile's directory. Files must have
mode `600` or stricter on POSIX, and the tool removes only the final line ending.
Use restrictive ACLs for secret files on Windows. Validation and building do not
resolve secrets; preparing factory NVS and applying configuration do. Errors and
printed management replies redact secret fields. Secret values are deliberately
excluded from readback, so secret readback cannot prove two devices match; the
radio test below checks that the commissioned members communicate.

## Build and preserve an existing device

Run commands from the project root. Use the exact profile for the connected
chip. Builds use an isolated SDK configuration and directory under
`build/profiles/<name>`; they do not change the root `sdkconfig`. Do not run two
firmware builds concurrently: the existing frontend build uses a shared
`frontend/build` directory even when firmware build directories differ.

```sh
python tools/dbctl.py validate profiles/air-c6-uart.json
python tools/dbctl.py build profiles/air-c6-uart.json
python tools/dbctl.py flash profiles/air-c6-uart.json --port /dev/cu.usbmodem11201
```

Use the currently enumerated port, not a stale port from this example. Close
serial monitors, GCS applications and previous trace commands before flashing or
opening management. `--output PATH` overrides the profile's artifact directory;
use the same override for `build`, `prepare` and `flash`. Choose a fresh output
directory if build-time transport or target choices change.

Before writing, `flash` checks the verified build manifest and image hashes,
queries the actual chip and flash size, reads **all physical flash** into a
private backup, verifies the backup length, and compares the installed binary
partition table with the built table. A chip or partition mismatch aborts the
write. Firmware writes are checked for overlap with NVS. The tool never performs
a whole-chip erase. A blank device requires the factory option below.

Backups are under the selected output's `backups/<timestamp>/flash.bin` with a
SHA-256 manifest. The backup includes secrets and other namespaces; keep it
private and do not commit it. Copy it to a protected location before a test day.
An ordinary firmware flash does not apply the profile's runtime settings.

For a device running management-capable firmware, read its state first, then
stage, save, verify non-secret readback and reboot:

```sh
python tools/dbctl.py status profiles/air-c6-uart.json --port /dev/cu.usbmodem11201
python tools/dbctl.py readback profiles/air-c6-uart.json --port /dev/cu.usbmodem11201
python tools/dbctl.py config profiles/air-c6-uart.json --port /dev/cu.usbmodem11201 --reboot
python tools/dbctl.py readback profiles/air-c6-uart.json --port /dev/cu.usbmodem11201
python tools/dbctl.py status profiles/air-c6-uart.json --port /dev/cu.usbmodem11201
```

`config_set` stages a complete candidate configuration. `config_save` validates
and writes it to the settings namespace; unrelated namespaces remain intact.
The active transport changes only after reboot. `config_get` reports the staged
configuration, and indicates whether it is pending and saved. The host verifies
the saved non-secret values before asking for reboot. After the device reboots,
run readback/status again to verify the active endpoint. If changing management
transport, make the final follow-up through the newly configured port/baud.
`--baud` overrides the profile's `mgmt_baud` for connecting to an existing device.

A legacy device with management OFF cannot be updated through DBCTL. Use its
REST/web configuration or the explicitly destructive factory provisioning path.
Native USB used for raw RTCM or MAVLink data cannot also carry management. The
monitor example with UART management needs a separate 3.3 V USB–TTL adapter;
pass that adapter's port to `status`, `readback`, `config` and `trace`.

## Factory provisioning is different from a settings update

Use this only for a new device or an intentional replacement of **all NVS
namespaces**, after preserving its full backup. It removes any other saved NVS
state, including Wi-Fi/BT or application keys not included in the profile.

```sh
python tools/dbctl.py prepare profiles/base-c3-dualuart.json
python tools/dbctl.py build profiles/base-c3-dualuart.json
python tools/dbctl.py flash profiles/base-c3-dualuart.json --port BASE_PORT --factory-provision-nvs
```

`prepare` uses the official IDF 5.4.4 NVS generator to produce `nvs.csv` and a
0x6000-byte `nvs.bin`. Both contain resolved secrets and are owner-only files in
an owner-only output directory. These are factory images, not a safe way to edit
one key in existing NVS. The factory flag still performs the full backup and
partition checks before writing. Delete unneeded generated secret artifacts
according to the operator's local data handling policy.

The current legacy USB bench path can be provisioned with
`profiles/base-c3-usb-rtcm.json`, but that profile deliberately has management
OFF. Do not expect a DBCTL response on its USB data port.

## Test-day acceptance, one stage at a time

1. **Before radio testing**, identify ports and labels for BASE, AIR, monitor,
   flight controller and the GNSS adapters. Save the selected profiles, firmware
   revision, target, non-secret readback and wiring diagram. Confirm common
   ground, logic voltage, pin direction, baud and MAVLink IDs. Prevent motor
   actuation using the normal bench procedure.
2. **GNSS base output → GND input:** verify that the real GNSS base emits
   CRC-valid RTCM3 at the configured baud. On the dual-UART base confirm its TX
   is wired to GPIO20 RX. Watch the base's `serial_rx`/`rtcm_input` and
   `rtcm_valid` counters. Raw bytes without valid frames point to baud, signal
   integrity, protocol, or base configuration. The main UART remains MAVLink;
   injecting raw RTCM into its RX is not the dual-UART path.
3. **GND validation → radio submission:** valid correction input should advance
   `radio_queued` then `radio_submitted`, with `radio_queue_drop` remaining
   stable. A callback success means the local Wi-Fi driver completed its send;
   broadcast callback success does not prove AIR reception. Compare actual
   receiver counters as the next step.
4. **Radio → AIR accepted data:** on AIR compare `radio_rx_accepted` against
   `radio_rx_rejected`, and check channel/group/version consistency if traffic
   does not arrive. A channel mismatch, wrong secret, incompatible envelope,
   authentication failure or replay rejection must not be counted as accepted
   data. Use current accepted traffic to establish the receiver path.
5. **AIR → rover RTCM input:** `rtcm_output` should advance without output drops.
   Observe AIR GPIO16 using the receive-only adapter and compare CRC-valid
   frames with those emitted by the base. A positive queue or UART-driver
   acceptance count is not evidence that the GNSS receiver actually consumed
   the correction. Check GNSS correction age, differential/fix status and the
   receiver's RTCM message acceptance counters when available.
6. **Rover navigation → flight controller:** confirm the rover's navigation
   output reaches the configured flight-controller GPS input and that the
   controller reports a plausible satellite count, position, GPS age and fix.
   Do not equate an emulated GNSS test with a live RTK fix. Verify a real base
   coordinate and antenna setup before using position for navigation.
7. **Flight controller → AIR → monitor:** verify MAVLink from the flight
   controller on AIR RX20, then through the radio and the monitor's data USB.
   Check `mav_valid`, `mav_unknown`, `mav_invalid`, and the custom
   `pvt_13000_seen`/`pvt_13000_valid` counters. Seeing bytes or an unknown custom
   ID is not sufficient evidence of payload validation. Confirm expected
   messages and IDs at the final consumer.
8. **Repeat after reboot and under load:** restart devices in different orders,
   reconnect USB management, and repeat a sustained stream with the expected
   real message rates. Record correction age, stage/drop deltas and heap.
   Do not change several pins, baud rates and radio settings at once; identify
   the first stage that stops advancing, fix that stage, and repeat the same
   test. Keep the previous full backup until the new configuration passes.

Capture periodic diagnostic snapshots through management independently of data:

```sh
python tools/dbctl.py trace profiles/air-c6-uart.json --port AIR_PORT --duration 60 --interval 1 > air-trace.jsonl
python tools/dbctl.py trace profiles/base-c3-dualuart.json --port BASE_PORT --duration 60 --interval 1 > base-trace.jsonl
```

Each sample contains a host timestamp and a redacted status snapshot. The final
JSON object reports the sample count. `age_ms=null` means a stage has never been
observed since boot; increasing age while upstream counters advance locates a
stalled stage. Counts/bytes and maximum observed unit size are local stage
metrics, not proof of end-to-end delivery. Use two terminals for concurrent BASE
and AIR traces, with one process per management port. Use short intervals only
when they do not interfere with the test's serial/CPU load.

For the legacy USB-base bench test, the base management endpoint is OFF. Observe
its source and the AIR/rover outputs directly; do not report missing BASE
management counters as a data-path failure. The physical UART0 RX20 base path
remains unverified until it is wired and exercised with a real serial source.

## Management protocol and troubleshooting

The request/response framing is one UTF-8 JSON object per line:

```text
DBCTL {"id":1,"cmd":"hello"}
DBCTL {"id":1,"ok":true,"target":"esp32c6",...}
```

Supported firmware commands are `hello`, `status`, `config_get`, `config_set`,
`config_save`, and `reboot`. `config_set` takes a `params` object. The host ignores
unrelated logs, malformed lines and stale IDs, bounds receive storage, and
requires a matching successful response. It does not send configuration over
MAVLink and does not expose string parameters as MAVLink parameters.

A timeout usually means management is OFF, the wrong port/baud was selected,
another program owns the port, or USB is built for data. A rejected configuration
requires reviewing the profile's target, reserved pins, UART allocation and build
choices; raw device error payloads are intentionally not printed because they
may contain secret input. Use the redacted readback and a local firmware log to
investigate further. Dedicated RTCM cannot share UART0 with management or a UART console. Management
can share an existing UART0 console only with the exact console pins and baud;
the supplied UART-management monitor profile shares the UART0 console this way.
A disabled console (`build.console: none`) is rejected: the managed esp-now
component always compiles a debug console that needs UART or USB. UART1 cannot
simultaneously be main data and management. USB console
and USB data cannot share USB Serial/JTAG.

Run the host regression suite without hardware:

```sh
python -m unittest discover -s test -p test_profile_tool.py -v
```
