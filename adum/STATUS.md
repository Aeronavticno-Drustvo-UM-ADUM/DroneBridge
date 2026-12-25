# STATUS (2026-12-25)

## Context
- ADUM ESP-NOW link: base (GND) → robot (AIR) RTCM; robot computer → aircraft (AIR, INAV) ADUM_GPS_PVT (inav `lib/main/MAVLink/adum.xml`, msg 13000); telemetry robot/aircraft → GS.
- Role: comms engineer (ESP firmware/config, link). GNSS/antenna/FC out of scope, except owner-requested base X20P config and rover readout for link checks.
- Branch `master+mst` = upstream master `74e3c61` + `adum/` + `components/adum_rtk_base/` (incl. shared `adum_gnss_tunnel.[ch]`) + `components/adum_rtk_rover/` + guarded hooks in `main/main.c`, `main/db_serial.c`, `main/db_esp_now.c` and `main/db_esp32_control.c`. No `ground_station_RTK` code.
- Rules: short functional tests (≤15 s captures); long/statistics runs only at milestone end. Mission = range: fix the link at range, never shorten it.

## Active item: outdoor test with base + robot 101 (UM626N) + robot2 102 (F9P), profile `full`
Done criterion: both robots RTK FIXED with `full`; time to FIXED noted per robot, for robot 101 also compared with profile `um626n`.
1. `uv run adum/tools/adum_gui.py`; base antenna in its final place, then **Survey** (stored position is an indoor one, 39 m accuracy).
2. Wait for base READY with 4 correction types; check that both robots show corrections "arriving".
3. Note time to RTK FIXED for each robot. Expectation: robot2 slower (only GPS dual-band with the X20P: L1/L2C; Galileo and BeiDou L1 only).
4. Diagnostics run, all receivers ticked, antenna names filled in (recorded to `adum/results/gnss_diag/`); note the channel use during the run.
5. Move the robots apart: watch channel use, lost packets, "Collision risk" (robots not hearing each other).
Unknown before the test: RTK of the UM626N with GPS L2C also in RTCM 1074; F9P RTK with this base; limits 30 / 50 % channel use (ASSUMPTION).

## Results 2026-12-25 (indoor bench, all 4 nodes on ESP32-C3, commit of this date)
- robot2: first board ESP32-C6 lost 12-30 % of its sent packets at -33 dBm (cause unknown: board, C6 + firmware, or supply), replaced by a C3: 0 %.
  F9P on GPIO0 (ESP TX) / GPIO1 (ESP RX), both directions confirmed (restart confirmed by the F9P).
- Base profile `full` (id 3) active and stored: RTCM 1074 = L1CA+L2C+L5, 1124 = B1I+B2a, 1094 = Galileo. GPS message can exceed 180 B = 2 radio
  packets: seen on hardware, robot2 0 CRC errors, 0 incomplete in the last captures; robot 101 not counted separately.
- Base no longer restarts its set-up when a correction type is missing (was: 4 s pause every ~24 s without Galileo); it reports it. Set-up by itself
  only when the receiver is silent, sends no NAV-PVT, lost its settings or a step failed; reported with count and reason.
- Restart GPS (base, robots; yes/no question) works on base and robot2; robot 101 done by the owner, message not recorded.
- Channel use, 4 nodes, normal operation: 2.8-3.5 %, peak 24 % in 0.1 s, wait 0.4-0.9 ms, 0 drops. Speed 1 Mbit/s fits the measured waiting time.
- Not tested: diagnostics with the C3 of robot2, page after losing satellite lists (30 s hold) on hardware, aircraft node.

## Next items (in order)
1. ESP-NOW range fix. Done criterion: rover RTK FIXED with ≥ 95 % RTCM frames delivered at mission range (outdoor). Data 2026-12-21: ≤ 36 m ~100 %; 44-45 m RSSI -84..-91 dBm → 75-88 % frames, age up to 4 s, still FIXED; morning at robot range (same RSSI band) never FIXED. Options: RTCM packet repetition + dedup on robot (2x ≈ +0.5 kB/s, airtime ok), LR PHY 250/500 kbit/s (needs explicit `esp_wifi_config_espnow_rate`, all 3 nodes together; now 11B 1 Mbit/s default, "LR Mode is set" log misleading), antennas. Airtime now ~3 % (measured, 4 nodes), 250 kbit/s ~12 %. LR: also set `CONFIG_ADUM_NODE_RATE_KBPS`.
2. Base recovery bug (step f failed every ~40 s for ~38 min, "no matching RTCM 1005"): probable cause = base reset the X20P on every retry while it had no satellites. Fix 2026-12-25: state `WAIT-SAT`, waits without reset or time limit while NAV-PVT arrives. HW: wait entered at 0 satellites, no reset, remote command accepted in it. WAIT-SAT -> READY by itself ~47 s after base boot (indoor, 11 satellites), RTCM 8 frames/2 s at the robot. Item closed; reopen if it recurs.
3. Hand-over to GNSS/FC owner (not own work, inform owner): (a) during an RTCM gap UM626N keeps FIXED ~55 s while height drifts ~1-1.5 mm/s, vAcc does not show it (fixme `um626n/docs/UM626N_reference.md` §13.2); (b) UM626N gives no correction age (`lastCorrectionAge` 0, `diffSoln` unreliable) → robot node `RA` age must reach the FC (ADUM_GPS_PVT interface decision) to gate landings.

## Results 2026-12-21 (outdoor, base + rover ~0-45 m)
- Verdict to owner: not yet cleared for landings (items 1 + 3; real aircraft path robot computer → aircraft → INAV, flight, long runs, reference-point accuracy all untested).
- Base resurveyed outside 14:58 (accuracy 2.9 m, survey valid after 1 s). Base RTCM quality 14:52 (`rtcm_quality.py` via tunnel 4101): 18.1 dual-band sats, L1 CN0 46/40/44 dB-Hz, GPS lock<32 s 14 % (> 5 % limit: base antenna spot). Capture `adum/results/rtk_rover/base_quality/`.
- Base config = fixme UM626N profile (SP6, B1C off, B1I in 1124); `rtk_base_cfg_gen.h` matches `rtk_base.toml`.
- Walk `walk_20261221T145548Z`: FIXED whole walk to 45 m, hAcc 0.015-0.05 m, flip of robot ~15:03:20 → only hAcc 2-3x for ~20 s.
- RTCM outage standing (`outage_20261221T152018Z`, 90 s): FIXED held 53-57 s, then FLOAT (hAcc 0.07 m); re-FIXED 7-10 s after RTCM back (= fixme §13.2).
- RTCM outage moving (`outage_moving_20261221T152529Z`, 3 × 30 s): FIXED in 110/110 status lines, hAcc ≤ 0.117 m, vAcc ≤ 0.131 m (self-reported; peaks while RTCM on → movement/shading).
- Bandwidth: base → robot 531 B/s (4 RTCM frames/s), robot → base 200 B/s (STATUSTEXT 2.2/s, HEARTBEAT 2/s, RADIO_STATUS 0.9/s).
- Tunnels: rover (4102) and base (4101) both used with RTCM flowing (RL f8 c0 during passthrough) → former item "tunnel RTCM check" done.
- `l` explained: GND counts robot→base ESP-NOW seq gaps (`main/db_esp_now.c:354`), cumulative; jumps to ≈ robot packet count after a base restart (new peer starts at seq 0). Real losses only at range (-73 dBm: ~1 per few s).

## Results 2026-12-24 (outdoor, UM626N rover, antenna A/B, `adum/tools/rover_ant_check.py`, 30 s each, 15:38-15:42 UTC)
- Robot GNSS back to UM626N (owner). Median CN0 all signals: F9P antenna 41, original repaired 37, patch 34 dB-Hz; L5-band 37-40 / 34-35 / 29-30. ANTSTAT 0,0 all. Verdict: F9P antenna best (L1+L5, owner: L5 supported), repaired original usable (repair OK, L5 band 3-5 dB below F9P antenna), patch weakest. Report `adum/docs/rover_antenna_ab_20261224.md`, data `adum/results/rover_ant/`.
- Base X20P lost all satellites 15:34:01 (session restarts, step f fail); cause unknown (antenna moved? or item 2).

## Current system
Robot 101 = UM626N, robot2 102 = ZED-F9P (HPG 1.32, rover profile of `f9p_rover_cfg.py`, set 2026-12-23, not read back since; if RTK fails check it with that tool, 10 Hz NAV-PVT + HPPOSLLH/STATUS/RELPOSNED, 115200). Base profile `full` (NVS), plan 6. All four nodes flashed 2026-12-25 with the firmware of the last code commit.

| Node | Board | Firmware | Function |
|---|---|---|---|
| gnd (GND, PC dongle, id 250) | C3 `F0:9E:9E:AD:6D:94` (former base) | `c3_usb` | USB <-> ESP-NOW |
| base (AIR, id 201) | C3 `1C:DB:D4:EA:EC:08` | `c3_base_air` | X20P on UART1 GPIO10/8 (115200, auto-baud), RAM config `adum/nodes/rtk_base.toml`; position stored in NVS `adum_rtk/base_pos` (indoor survey, 39 m: new survey needed outdoors; moved antenna → `flash_node.py base --resurvey`); CRC-valid RTCM → GPS_RTCM_DATA → ESP-NOW (1005/1074/1094/1124 at 1 Hz). USB = data port + ESP log; GNSS tunnel compid 220 |
| robot (AIR, id 101) | C3 `1C:DB:D4:EA:CC:D0` | `c3_rover` | GPS_RTCM_DATA → reassembly, CRC24Q, stale 2 s → UART0 TX=GPIO10/RX=8 115200 → UM626N (binary NAV-PVT mode); NAV-PVT parsed (10 Hz); STATUSTEXT RV/RP/RA/RL/RT every 2 s → base. UART1 = MAVLink to robot computer (pins 21/20 ASSUMPTION, owner to confirm). Console USB; GNSS tunnel compid 221 |
| robot2 (AIR, id 102) | C3 `F0:9E:9E:AD:E0:2C` | `c3_rover_p01` | as robot, receiver ZED-F9P on UART0 TX=GPIO0/RX=GPIO1; UART1 pins 21/20 ASSUMPTION, nothing wired |

Telemetry lines: `RV` fix/carrSoln (FIX/FLT/NONE)/d=diffSoln (unreliable)/sv/hAcc/vAcc m/pDOP/PVT age s/PVT Hz; `RP` lat/lon deg, hMSL m; `RA` per RTCM type age of last frame sent to rover s; `RL` per 2 s: frames, crc, incomplete, stale, uart_full, q_full, max gap s, ra/rg RSSI dBm (robot rx / base rx), l base lost pkts (cumulative); `RT` TX probe sent/replies/last reply, uptime s.
Tools (`adum/tools/`, one port owner at a time): `f9p_rover_cfg.py [--apply]` (rover F9P config via tunnel 4102), `flash_node.py <node> [--fw-only|--nvs-only|--resurvey|--reset]`, `build_fw.sh <variant>` (one at a time), `usb_log.py`, `robot_telem.py`, `walk_log.py` (field test: live status line + raw/jsonl/status.csv/events.log, notes via Enter), `rtcm_rx_check.py`, `gnss_tunnel.py` (owns base USB; 4101 base X20P, 4102 rover; use `--fixed-baud` with tools that open at another baud), `rtcm_outage.py` (needs tunnel; X20P RTCM off/on in RAM: `--lead --outage --cycles --after --fix-log tunnel.log`, restores on Ctrl-C/SIGTERM). Base RTCM quality: fixme `esp32/tools/rtcm_quality.py rfc2217://localhost:4101`.

## Parked
- `RL` ra/rg/l = robot <-> dongle; base -> robot RSSI is in the robot `LK` line.
- Tunnel replies from the robot are still dropped when its radio queue is briefly full (base: fixed with a 50 ms wait).
- Old C6 board of robot2 (`F0:F5:BD:07:68:7C`, variant `c6_rover`, id 102 stored): keep unpowered, id clash. Flash backups in `adum/results/flash_backup/`.
- Base: first Galileo satellite only after ~14 min indoors while robot 101 tracked 6: check the base antenna / place outdoors.
- With F9P: rover TX probe (`$CFGNMEA`, Unicore) never gets a reply (expected, u-blox); `RV` STATUSTEXT truncated at 50 chars when there is no fix (age/Hz fields lost).
- F9P `CFG_NAVSPG_CONSTR_DGNSSTO` = 60 s vs robot stale limit 2 s; option: lower it. Optional: RXM-RTCM on UART1, drop unused HPPOSLLH/STATUS/RELPOSNED.
- Robot telemetry is a 2 s snapshot: short events (flip, brief FLOAT) fall between samples. Option: robot sends worst-of-2 s (min sv, max hAcc, any non-FIX).
- `l` first-packet artefact after base restart: fix option = first-packet init in `main/db_esp_now.c` (upstream code, guarded hook), not applied.
- `gnss_tunnel.py` restarted while old instance still alive → "Address already in use" in serve threads, process keeps running without TCP ports: wait for old one to exit.
- `um626cmd.py` (fixme) over rfc2217: uartstream2 only 2/8 replies; over the tunnel 0 bytes, while a plain pyserial rfc2217 client gets everything.
- Rover `CFGMSG,0,3` gives no reply in binary output mode (probe `$CFGNMEA*00` → `$Fail` does).
- `gnss_tunnel.py` exits on base USB drop ("readiness to read but returned no data", seen once, base not reset); no reconnect.
- Tunnel SERIAL_CONTROL also reaches the aircraft node → INAV; ASSUMPTION: INAV ignores msg 126.
- GPS_RTCM_DATA fragments: 2 per frame seen on HW; 3-4 only tested offline.
- ESP-NOW queue-full drops (DroneBridge warning only) not counted by base.
- Base auto-baud: nmea-only/ubx-only/silent receiver not HW-tested; corrupt-NVS path untested.
- `flash_node.py --fw-only` still generates the NVS image (unused).
- uartstream (pio) flash overwrites NVS: afterwards use full `flash_node.py <node>`, not `--fw-only`.
