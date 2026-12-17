# Profile tool

`dbctl.py` validates profiles, prepares private factory NVS, builds target-specific
firmware, backs up/checks a device before flashing, and manages firmware through
an independent USB/UART JSON console.

See [commissioning and test-day debugging](../docs/COMMISSIONING.md) for setup,
wiring, secrets, preservation of existing NVS, factory provisioning and staged
acceptance checks.

```sh
python tools/dbctl.py --help
python tools/dbctl.py validate profiles/base-rtk-c3.json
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

# Robot control window

`robot_gui.py` drives and watches an INAV robot through the DroneBridge ground unit on USB (needs `PySide6`,
`pymavlink`, `pyserial`; all are in `~/venv-mav`). `robot_link.py` is the same link without a window.

```sh
~/venv-mav/bin/python tools/robot_gui.py /dev/cu.usbmodem1134101
~/venv-mav/bin/python tools/robot_link.py /dev/cu.usbmodem1134101 status
~/venv-mav/bin/python tools/robot_link.py /dev/cu.usbmodem1134101 set 9 2000 500    # CH9 = 2000 us for 0.5 s
QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p test_robot_gui.py -v
```

Nothing is streamed continuously. Every command sets RC channels on the robot for a limited time (INAV ADUM
commands 61300/61301, see INAV `lib/main/MAVLink/ADUM_DIALECT.md`), on top of the pilot's RC link:

- Drive: hold W/A/S/D or the arrows. Each packet lasts 400 ms and is repeated every 150 ms only while a key is
  held, and a released key is released on the robot at once. Lost packets, a lost window focus or a crashed PC
  stop the robot within 0.4 s.
- Claw: a click is one pulse (500 ms); hold Q/E to keep it moving.
- ARM and modes hold their aux channel while the window's 1 Hz heartbeat reaches the robot; 3 s without it, the
  pilot's switches apply again.
- Space or Esc is STOP: every channel back to the pilot. DISARM also sends the standard MAVLink disarm.
- The pilot's transmitter wins: moving a commanded stick or switch drops every command for 2 s, and an RC
  failsafe drops everything for good. Without the pilot's RC link the robot refuses all commands.

GPS: the window shows the robot's GPS from its ADUM_GPS_PVT messages (robot INAV `mavlink_adum_gps_pvt = ON`):
fix (green RTK fixed, orange RTK float/DGPS, red no 3D fix), satellites and pDOP, horizontal/vertical/speed
accuracy, the update rate, and the last 60 s (share of time in RTK fixed and RTK, min/avg/max horizontal
accuracy). Without ADUM_GPS_PVT it falls back to standard GPS_RAW_INT (no RTK state).

GPS map + log tab: the track in metres around the robot (no map tiles, works offline; wheel zoom, drag, double
click = fit), coloured by fix type, with the receiver's accuracy circle and the CEP95 circle of the last 60 s. Next to
it: fix and accuracy now, time per fix type, time to first 3D / RTK float / RTK fixed, RTK fixed losses, the scatter
of the last 60 s (CEP50, CEP95, 2DRMS, standard deviation; the real precision only while standing still) and the
reported horizontal accuracy of the last 120 s. "Start log" writes every ADUM_GPS_PVT solution to `logs/gps_*.csv`, the
track to `logs/gps_*.gpx` (Google Earth, QGIS) and, if ticked, all received MAVLink to `logs/gps_*.tlog` (Mission
Planner / QGC replay); `--log` starts it at connect. Positions travel in 1e-7 degrees, about 1 cm, so scatter below
about 1 cm is rounding. Code: `gps_track.py` (statistics, logging), `gps_widgets.py` (tab); tests
`QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p test_gps_track.py -v`.

Mission tab: waypoints for INAV NAV WP, sent with the standard MAVLink mission protocol through the ground unit.
- Make points: "Point at robot" (its RTK position), shapes from the last point or the robot (line, square,
  rectangle, zigzag, circle, figure 8; size, width, lanes, curve step, start direction, turn right/left), or the map
  tool: "click adds point" (right click removes) or "draw path". A drawn path keeps only its bends (tolerance, default
  5 cm), never two points closer than 1.5 x nav_wp_radius, and can split long straight stretches. Undo, Save / Load
  (`logs/missions/*.json`).
- How sparse: INAV drives straight to each point and counts it reached inside `nav_wp_radius`. Straight stretches need
  only their ends, curves a point every 0.5 - 1 m; points closer than 1.5 x the radius are reached at once. The tab
  warns about that, more than 120 points, and a first point beyond `nav_wp_max_safe_distance`. Set the tab's radius to
  the robot's `nav_wp_radius` (cm / 100).
- "Send to robot" (disarmed only) replaces the robot's mission and reads it back; "Read back", "Clear on robot". The
  mission lives in the FC's RAM (gone after a reboot).
- "Start mission" (armed, 3D fix, the points sent): optionally drives forward a few cm to find the heading (needed
  without a compass, INAV `ahrs_gps_yaw_dist_cm` > 0), then holds CH7 = 1500 (MANUAL blocks NAV WP) and CH12 = NAV WP
  on, and checks that the robot reports AUTO / mission active; otherwise switches NAV WP off and says why. "Pause" =
  NAV WP off. STOP releases everything (CH12 rests at 1500 = off). The robot's current point is shown on the map.
- Code: `mission.py` (geometry, checks, files, protocol), `mission_widgets.py` (tab); channels in `robot_gui.json`
  "mission"; tests `QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p test_mission.py -v`.

Watch only: untick "Heartbeat (robot control)" to stop the GCS heartbeat and all commands, e.g. to watch the GPS
with the ESP32 ground unit (`/dev/cu.usbserial-594E0022891`, 460800). The robot has no RC receiver, so its RC link
is that heartbeat: without it the robot cannot arm, and an armed robot disarms (failsafe) after about 2 s.
`--sysid N` picks the robot (default 2, the robot INAV's `mavlink_sysid`; the plane INAV is 11); other vehicles on
the same radio are ignored. `rtk_dashboard.py` and `robot_link.py` use the same default.

Channel numbers and values are in `robot_gui.json`, in INAV's Receiver tab order (1 Roll, 2 Pitch, 3 Yaw,
4 Throttle, 5 = AUX1). Check them against the robot's Modes tab and servo mixer before driving. "Throttle stop =
pilot's CH now" takes the stop value from the pilot's throttle while nothing is commanded.

# RTK dashboard

`rtk_dashboard.py` runs in a terminal on the DroneBridge base's USB port (profile `monitor-c3`, MAVLink on
USB). It sends RTK corrections up as GPS_RTCM_DATA and shows what comes back: the base and robot heartbeats, the
robot's arm state and battery, its GPS from ADUM_GPS_PVT (fix incl. RTK float/fixed, satellites, accuracy, rate,
whether corrections are used, the last 60 s), the RTCM sent (frames, bytes/s, message types) and STATUSTEXT. It
never sends a GCS heartbeat, so it can not act as the robot's RC link.

```sh
~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101                        # synthetic RTCM (path test)
~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101 --base /dev/cu.usbserial-XXXX   # real base receiver
~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101 --file base.rtcm       # replay a recording
~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101 --no-rtcm --once       # one snapshot, no RTCM
~/venv-mav/bin/python -m unittest discover -s test -p test_rtk_dashboard.py -v
```

The synthetic source (RTCM 1005 + filler once a second) only proves the path; it gives no RTK fix. On the AIR the
management `status` shows `rtcm_output` advancing.
