# ADUM ESP-NOW link (on DroneBridge for ESP32)

Our additions to upstream DroneBridge (branch `master+mst`, tracks github.com/DroneBridge/ESP32). Everything ADUM-specific
lives in this folder; upstream files stay unchanged so upstream updates merge cleanly.

| Path | Content |
|---|---|
| `docker/Dockerfile` | build image `adum-idf:5.4.4` = `espressif/idf:v5.4.4` + Node.js (frontend build) |
| `tools/build_fw.sh` | build firmware in the container; build dirs `build/<variant>/` (repo `sdkconfig` untouched) |
| `tools/flash_node.py` | flash firmware + per-node NVS settings; restart a node |
| `tools/link_test.py` | link test with fake traffic (fake RTCM in GPS_RTCM_DATA, fake ADUM_GPS_PVT, heartbeats) |
| `nodes/nodes.toml` | per-node DroneBridge settings (NVS keys of `db_params.csv`) and board USB serial numbers |
| `nodes/secret.local` | ESP-NOW link secret, git-ignored, generated on first flash (or env `ADUM_ESPNOW_SECRET`) |
| `results/` | test runs (git-ignored): `link_test/<UTC>/summary.json`, `frames.csv` |

## Build, flash, test
```sh
adum/tools/build_fw.sh c3_usb                       # ESP32-C3, data port = native USB (bench)
python3 adum/tools/flash_node.py gnd                # firmware + settings; also: robot, aircraft
python3 adum/tools/flash_node.py robot --nvs-only   # settings only
python3 adum/tools/flash_node.py gnd --reset        # restart into the firmware
uv run adum/tools/link_test.py --duration 300 [--spread] [--reset]
```
Variants: `c3_usb` (data over native USB, `config_defaults/sdkconfig.defaults.USBSerial`), `c3_uart` (data on UART1, pins
`gpio_tx`/`gpio_rx` in NVS).

## Topology (since 2026-12-25)
PC -USB- `gnd` (dongle, plain `c3_usb`, the only GND node) -ESP-NOW- AIR nodes: `base`, `robot`, `aircraft`, ...
- Base RTCM goes base -> robot directly (AIR-to-AIR, `espnow_air2air = 1` on both); it does not need the dongle or the PC.
- Host tools open `gnd` by default. Base tunnel (4101) and base log go over the radio; the base's own USB port still gives
  its log, the base tunnel and received telemetry, but not the rover tunnel (nodes accept tunnel requests only from the GND node).
- USB on the base is needed only for flashing.
- `c3_base` (receiver on GPIO1/0) = pinout of the former single-board base, no node uses it now.

## Node ids and link reports
Id = MAVLink system id, `id` in `nodes.toml`, stored in the node NVS (`adum_id`): written by a flash with settings, not by `--fw-only`.

| Id | Nodes |
|---|---|
| 1-99 | aircraft: no `id` entry, adopted from the autopilot heartbeat |
| 101-149 | robots / rovers (`robot` = 101, `robot2` = 102) |
| 201-219 | bases (`base` = 201) |
| 250 | PC dongle; 255 = ground software on the PC |

Add a robot: new `[nodes.robot2]` with its own `usb_serial` and `id = 102`, flash; select it with `gnss_tunnel.py --rover robot2`,
`walk_log.py --robot robot2`. Every node reports every 2 s how it receives every other node (`LK` lines, component `adum_node`).

## Monitor page (`adum/tools/adum_gui.py`)
```sh
uv run adum/tools/adum_gui.py      # opens http://127.0.0.1:8027 (this PC only); Ctrl-C ends; --http-port, --no-browser, --self-test
```
One card each for dongle, base, airplane and every robot, plus the radio links. Shows all nodes of `nodes.toml` and any other node
heard; device type from the id ranges above, so a new robot appears by itself. Owns the dongle USB port: other tools (also flashing the
dongle) fail with "Device or resource busy" while it runs. Reconnects after the dongle was unplugged. Exit code 1 = page port in use.
Base controls (buttons on the base card, each with a confirmation): survey, stored position, known position, rover profile = the
`adum_ctl.py` commands below, same limits and answers. Survey and known position replace the stored position. Commands and answers are also
printed on the console.
A card gets a **red outline** when the device is unusable: no contact, dongle unplugged, old values, receiver silent or not found, no position, no
corrections sent (base) or arriving (robot), no autopilot heartbeat. Not for missing RTK or a single missing satellite system, and not for a
device that was never heard since the monitor started.
`Restart GPS` (base and every robot, yes/no question first) restarts the GNSS receiver, not the ESP: hot start, stored settings and position stay
(`tools/gnss_restart.py`). Not offered for the airplane (its receiver belongs to the autopilot); refused while diagnostics runs.

**Radio channel** (since 2026-12-25): all nodes share one channel, so base -> robot traffic counts as well. Every node reports every 2 s (`NU` line,
`components/adum_node/adum_node.h`) the airtime of all ESP-NOW frames it sent and heard, its own share, the 0.1 s peak, how long its packets waited
for a free channel, and packets dropped inside the node. 50 % = somebody is sending half of the time; 100 % cannot be reached in practice.
- Shown value = highest measurement of any node, at least the sum of all senders. Warning from 30 %, red from 50 % (ASSUMPTION, tune with field data).
- Frames of ordinary Wi-Fi are not in the percentage, only in the waiting time. `Collision risk` = two nodes that do not hear each other.
- The calculation assumes the speed in `CONFIG_ADUM_NODE_RATE_KBPS` (1000 = ESP-NOW default). It does **not** set the radio speed: when changing to
  LR (500 / 250) change both on all nodes; the preamble time of LR is an ASSUMPTION.
- Broadcasts have no acknowledge and no repetition: a collided packet is lost even on a nearly empty channel.

Problems the base reports (since 2026-12-25):
- `Problem`: a correction type (position, GPS, Galileo, BeiDou) is missing for 20 s. The base reads its receiver settings back; if they are OK it
  keeps sending the rest and does **not** restart.
- `Set up again`: the base had to set up its receiver by itself, with count and reason. Only when the receiver was silent or sent no NAV-PVT for 5 s,
  had lost its settings, or a set-up step failed; no usable corrections flow in these cases anyway.

### Diagnostics page (second tab, `adum/tools/gnss_diag.py`)
Satellites of the base and all robots side by side: verdict, sky plot, C/N0 per signal, antenna and RF state, and the C/N0 difference for the
same satellites (reference = base). For checking a rover and for comparing receivers and antennas. Uses the GNSS tunnel; corrections keep
flowing, base commands are refused meanwhile. Start is refused while an airplane is armed.
- u-blox (X20P, F9P): only polled, nothing changes in the receiver.
- Without a new complete satellite list the last one stays for 30 s, dimmed and marked with its age.
- **UM626N: position output (NAV-PVT) stops during the run** (NMEA output, RAM only; set-up about 20 s). Stop or Ctrl-C sends the chip reset
  `$RESET,1,h00` and checks that NAV-PVT returns (bench 2026-12-25: 0.7 s, position after a few seconds). If the page reports an error or the
  program was killed: power cycle the receiver. `$RESET,0,h00` restarts the tracking only and keeps the NMEA output.
- Verdict limits: median C/N0 per band >= 35 dB-Hz good, < 25 dB-Hz bad (as `rover_ant_check.py`); robots also need RTK FIXED for GOOD.

Every run is recorded to `adum/results/gnss_diag/<UTC>[_title]/` (git-ignored):

| File | Content |
|---|---|
| `session.json` | title, notes, antennas, receiver model + firmware + enabled signals, node settings, software commit, description and unit of every column |
| `epochs.csv`, `signals.csv`, `rf.csv` | per second: solution; every satellite signal; antenna, interference, gain |
| `events.csv` | state changes, set-up commands and replies, operator notes |
| `telemetry.csv` | all status lines of all nodes (correction age, radio links, base state) and the base log |
| `raw_<id>.bin`, `raw_<id>_index.csv`, `tx.csv` | every receiver byte with arrival time; every byte sent |
| `summary.json` | per receiver: RTK shares, time to first FIXED, C/N0 per signal, difference to the reference; `gnss_diag.py summary <dir>` recomputes it |

Each row has `utc` (PC clock) and `t_s` (seconds since start, monotonic; use it for time differences). Comparing: antennas on the same receiver model
at the same time; receiver brands mainly by RTK results, their C/N0 values may be computed differently.

## Reading the tools
On a terminal all tools print plain words. Start with `uv run adum/tools/robot_telem.py`: live screen with every robot, base and radio
link (Ctrl-C ends, last view stays). Coded lines for debugging or scripts: `robot_telem.py --lines`, `gnss_tunnel.py --lines`,
`usb_log.py --full`; `gnss_tunnel.py` and `usb_log.py` also print them when the output is redirected (`rtcm_outage.py --fix-log`
needs that). Recorded files keep their format. `flash_node.py --verbose` shows commands and esptool output; `build_fw.sh` writes its output
to `adum/build/<variant>.log`. Wording and decoding: `tools/telem_view.py`.
RSSI words (ASSUMPTION, own field tests): good >= -70 dBm, ok >= -80, weak >= -88, else bad.

## Base start-up time
No fixed delay: the base is configured ~3 s after boot and goes to `READY` (RTCM on) as soon as the X20P has a satellite solution.
Until then `adum_ctl.py status` shows `WAIT-SAT` (receiver OK, no RTCM, no receiver reset, no time limit).
- ESP restart with the X20P still powered and tracking: no satellite wait.
- X20P power cycle: it must find satellites again. Measured indoors 2026-12-25: `READY` ~47 s after base boot. Outdoors not measured;
  expected shorter, but not zero.
- `WAIT-SAT` for more than ~2 min: check antenna, cable, sky view.

## Remote control (`adum/tools/adum_ctl.py`, through the dongle)
```sh
uv run adum/tools/adum_ctl.py links                  # RSSI + loss, every receiver x sender
uv run adum/tools/adum_ctl.py status                 # state, profile, position accuracy, satellites, RTCM frames per 2 s
uv run adum/tools/adum_ctl.py survey [--max-time 300 --accuracy 1]   # old position is replaced only when it succeeds
uv run adum/tools/adum_ctl.py fix                    # back to the stored position (also stops a survey)
uv run adum/tools/adum_ctl.py fix-at LAT LON HEIGHT  # known point: deg, deg, ellipsoidal height m; replaces the stored one
uv run adum/tools/adum_ctl.py profile f9p|um626n|full# X20P signals for the rover type
```
`restart` restarts the X20P (asks first, `--yes` skips). `BS` line: `x<P|G|E|C|R>` = missing corrections, `n<count><s|p|c|f>` = set-ups by itself.
Profile `full` = both rover types at once (GPS L1/L2C/L5, Galileo E1/E5a, BeiDou B1I/B2a).
Selections survive a base restart. Refused while a GNSS tunnel is open. Profiles: `[profiles.*]` in `nodes/rtk_base.toml`.

## RTK base station
- Variant `c3_base_air` (node `base`, receiver on TX GPIO10 / RX GPIO8 like the rover; `c3_base` = same on GPIO1/0): configures the X20P, surveys (<= 5 m or 120 s with observations), fixes the base and
  stores the position in the ESP NVS (namespace `adum_rtk`); receiver writes stay in RAM.
- Next boots skip the survey and use the stored position ("using stored base position").
- `flash_node.py base --fw-only`: firmware update, stored position kept.
- `flash_node.py base --resurvey` (= `--nvs-only`): rewrites NVS, erases the stored position, new survey at next boot.
  Required after moving the base: no automatic distance check.

## GNSS UART tunnel (configure base X20P / robot UM626N from the PC)
Variants `c3_base`, `c3_base_air`, `c3_rover`, `c3_rover_p01` (receiver pins TX 0 / RX 1, robot2) and `c6_rover` (ESP32-C6, receiver pins TX 19 / RX 20; code `components/adum_rtk_base/adum_gnss_tunnel.[ch]`, used by both, Kconfig `ADUM_GNSS_TUNNEL*`). The PC talks
MAVLink SERIAL_CONTROL (126, device GPS1) to the dongle (`gnd`) USB port; `target_component` selects the receiver: 220 = base X20P
(gnd -> ESP-NOW -> base), 221 = robot UM626N (gnd -> ESP-NOW -> robot). First request with flag EXCLUSIVE enters
passthrough, a request without it or 30 s without requests leaves it (node UART baud restored). Meanwhile the base pauses
its own config/verify sequence (task clock frozen) and keeps forwarding RTCM; the robot keeps writing RTCM to the rover
(same task, never interleaved), pauses its TX probe and keeps sending telemetry.
```sh
uv run adum/tools/gnss_tunnel.py                     # dongle USB port from nodes.toml; Ctrl-C ends
#   rfc2217://localhost:4101 = base X20P, rfc2217://localhost:4102 = robot UM626N (--raw: socket://)
#   --fixed-baud: ignore the client's baud (rfc2217 clients default to 9600 bd if they do not set one)
uv run adum/tools/gnss_tunnel.py --self-test         # offline check, no hardware
```
The tool owns the USB port and prints robot STATUSTEXT and ESP log lines (do not run `robot_telem.py`/`usb_log.py`
at the same time). After the tunnel the base resumes where it stopped; tunnel changes to the X20P stay until the base
monitor sees a problem (no NAV-PVT/bytes 5 s, RTCM low) or the next boot: the new session then verifies and rewrites the
`rtk_base.toml` keys. No retransmission over ESP-NOW: tunnel bytes to/from the
robot can be lost on a weak link.

Clients (fixme repo): `esp32/tools/base_setup.py --config <copy with url = "rfc2217://localhost:4101"> --show`
(url only from TOML). Rover: any pyserial `rfc2217://localhost:4102` client at 115200; `um626n/scripts/um626cmd.py`
receives nothing over the tunnel (same as its parked rfc2217 issue with uartstream).
Bench 2026-12-21 (indoor, 1 m): base `--show` OK (0.5 s, 0 drop); rover NAV-PVT 10 Hz through the tunnel, probe
`$CFGNMEA*00` -> `$Fail,1*3F`; `CFGMSG,0,3` no reply (rover in binary output); idle exit 30.7 s on both nodes.
Outdoor 2026-12-21: RTCM keeps flowing during base and rover tunnels (robot `RL` 8 frames/2 s, 0 CRC). The host tool
exits if the USB port drops.

## Field tests (outdoor)
```sh
uv run adum/tools/walk_log.py          # live status per 2 s (RTK mode, hAcc, RTCM age per type + frames, RSSI, distance
                                       # to base, warnings); type a note + Enter = MARK; Ctrl-C ends
#   -> adum/results/rtk_rover/walk_<UTC>/: raw.bin, telemetry.jsonl, status.csv, events.log, esp.log, summary.json
uv run adum/tools/gnss_tunnel.py base --fixed-baud > <dir>/tunnel.log &   # then, while it runs:
uv run adum/tools/rtcm_outage.py --lead 30 --outage 30 --cycles 3 --after 30 --fix-log <dir>/tunnel.log
#   X20P RTCM output off/on (RAM); on-phase extends until the rover is FIX again; restores on Ctrl-C/SIGTERM
uv run adum/tools/rover_ant_check.py --label <antenna> [--duration 30]   # needs gnss_tunnel.py running (rover 4102)
#   UM626N antenna check: rover UART1 -> NMEA in RAM (NAV-PVT stops until rover power cycle); ANTSTAT, CN0 per
#   signal, SV, HDOP, GST -> adum/results/rover_ant/<label>_<UTC>/: raw.bin, summary.json (report 2026-12-24 in docs/)
```
Both own the dongle USB (walk_log directly, rtcm_outage through the tunnel): never run them at the same time.

## ESP32-C3 USB facts (found 2026-12-21)
- Boards: ESP32-C3 rev 0.4, 4 MB embedded flash; firmware image header says 2 MB (upstream default), works.
- On the USB-Serial/JTAG port, DTR/RTS drive reset and GPIO9. RTS=1 with DTR=0 = reset. Linux raises
  both on open (no reset); then clear RTS first, then DTR (`link_test.open_port`, `usb_log.py`). Clearing DTR first resets
  the chip (pyserial's dtr=False/rts=False before open does that).
- After the ROM USB bootloader ran, an RTS reset leaves the chip in download mode (`waiting for download`).
  Restart with a watchdog reset: `esptool --before default-reset --after watchdog-reset chip-id` (used by
  `flash_node.py --reset` and `link_test.py --reset`). No BOOT button needed as long as the firmware keeps USB alive
  (c3_usb variant does).
- The bootloader log appears on the USB port at boot; the app log goes to UART0 (`CONFIG_ESP_CONSOLE_UART`).

## DroneBridge behaviour seen on the bench
- GND (sysid of the GCS heartbeat, compid 68) sends its own HEARTBEAT to the GCS port.
- AIR (sysid adopted from the local autopilot heartbeat, compid 68) sends HEARTBEAT and RADIO_STATUS over the air to
  the GND side; the local AIR port gets neither.
- RADIO_STATUS with `rep_rssi_dbm=1`: `rssi`/`noise` are int8 dBm sent as uint8 (233 = -23 dBm).
