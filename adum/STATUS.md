# STATUS (2026-12-21)

## Context
- ADUM ESP-NOW link: base (GND) → robot (AIR) RTCM; robot computer → aircraft (AIR, INAV) ADUM_GPS_PVT (inav `lib/main/MAVLink/adum.xml`, msg 13000); telemetry robot/aircraft → GS.
- Role: comms engineer (ESP firmware/config, link). GNSS/antenna/FC out of scope, except owner-requested base X20P config and rover readout for link checks.
- Branch `master+mst` = upstream master `74e3c61` + `adum/` + `components/adum_rtk_base/` + `components/adum_rtk_rover/` + guarded hooks in `main/main.c` (both) and `main/db_serial.c` (rover, msg 233). No `ground_station_RTK` code.
- Rules: short functional tests (≤15 s captures); long/statistics runs only at milestone end.
- Open ideas: F3 link health (`ADUM_LINK_STATUS` 13003), F4 aircraft drops RTCM before INAV port, GNSS config tunnel via SERIAL_CONTROL.

## Active item: outdoor RTK test (robot outside, DroneBridge)
Done criterion: `uv run adum/tools/robot_telem.py base` shows RV carr `FLT`/`FIX` with RA ages ≤ ~1 s, RL 0 errors.
Pre-check 2026-12-21 ~12:10 UTC (both ready):
- Base: BASE READY, fixType 5, numSV 18 (rising after restart), stored position 46.5617683/16.1397823 (acc 5.16 m), RTCM 1005/1074/1094/1124 1 Hz, 432 B/s forwarded, 0 dropped. Antenna at window.
- Robot: `c3_rover` (source c145e9f), corrections RA ≤ 0.5 s, RL 0 errors, TX probe 21/21 answered; rover 3D d1 sv14 indoors. New patch antenna (old one: ANTSTAT 1,0 = open circuit → replaced; outside with new: ANTSTAT 0,0, 14 used, L1-band CN0 median 29–36 dB-Hz).
Report: `adum/docs/rover_no_sats_20261221.md` (rover antenna fault, all checks). Cause section to update: old antenna open circuit.
Work rule: owner watching → report after every tool step; bench-verify every path/diagnostic before hardware goes out of reach.

## Next items (in order, after the done criterion)
1. Base recovery bug: after base ESP restart with X20P still powered, step f failed every ~40 s for ~38 min ("no matching RTCM 1005"); fresh firmware boot recovered at once. Diag lines added (uncommitted, `components/adum_rtk_base/adum_rtk_base.c` verify_fixed: NAV-PVT fix/numSV/tAcc + RTCM types on failure). Reproduce: restart base ESP only (`flash_node.py base --reset`), keep X20P powered.
2. Base-reported lost packets `l` 1505 in 450 s with robot 1 m away, while all frames/telemetry arrive: find what GND counts.
3. Base satellites 8–22 at window; outside antenna if RTK slow.

## Current system
| Node | Board | Firmware | Function |
|---|---|---|---|
| base (GND) | C3 `F0:9E:9E:AD:6D:94` | `c3_base` | X20P on UART1 GPIO1/0 (115200, auto-baud), RAM config `adum/nodes/rtk_base.toml`, position in NVS `adum_rtk/base_pos` (6.32 m survey, window antenna; moved antenna → `flash_node.py base --resurvey`), BASE READY 2–3.4 s from boot; CRC-valid RTCM → GPS_RTCM_DATA → ESP-NOW (1005/1074/1094/1124 at 1 Hz, ~425 B/s). USB = data port + ESP log |
| robot (AIR) | C3 `1C:DB:D4:EA:CC:D0` | `c3_rover` | GPS_RTCM_DATA → reassembly, CRC24Q, stale 2 s → UART0 TX=GPIO10/RX=8 115200 → UM626N; rover NAV-PVT parsed (10 Hz); STATUSTEXT RV/RP/RA/RL every 2 s → base. UART1 = MAVLink to robot computer (pins 21/20 ASSUMPTION, owner to confirm). Console USB |

Telemetry lines: `RV` fix/carrSoln/d=diffSoln (unreliable, §13.6)/sv/hAcc/vAcc m/pDOP/PVT age s/PVT Hz; `RP` lat/lon deg, hMSL m; `RA` per RTCM type age of last frame sent to rover s (UM626N reports no correction age); `RL` per 2 s: frames, crc, incomplete, stale, uart_full, q_full, max gap s, ra/rg RSSI dBm (robot rx / base rx), l base lost pkts; `RT` TX probe sent/replies/last reply, uptime s.
Tools: `flash_node.py <node> [--fw-only|--nvs-only|--resurvey]`, `build_fw.sh <variant>` (one variant at a time: builds share `frontend/build`), `usb_log.py`, `robot_telem.py`, `rtcm_rx_check.py`.
Commits: base f91476b..e41b329, F2 540eb88, robot telemetry 90d1c2e, TX probe + diffSoln/RSSI c145e9f.

## Parked
- GPS_RTCM_DATA fragment path (>180 B) untested on HW (frames so far ≤144 B); 720 B frame = 4 full fragments, rover treats fragment id 3 as last.
- ESP-NOW queue-full drops (DroneBridge warning only) not counted by base.
- Base auto-baud: nmea-only/ubx-only/silent receiver not HW-tested; corrupt-NVS path untested; obs-seconds survey after cold power cycle not re-tested (expected ~80 s).
- `flash_node.py --fw-only` still generates the NVS image (unused).
- `um626cmd.py` over rfc2217 (uartstream2): commands applied but only 2/8 replies seen.
- Robot flash with uartstream (pio) overwrites NVS: after it use full `flash_node.py robot`, not `--fw-only`.
