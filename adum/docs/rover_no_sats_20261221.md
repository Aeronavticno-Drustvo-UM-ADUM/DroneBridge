# Robot UM626N rover: no RTK, then no satellites (2026-12-21)

All times UTC, 2026-12-21.

## Result

- Rover (UM626N) went from 3D fix with 20-22 SV (bench, 10:50) to 0 SV outdoors (10:58 onward). ANTSTAT changed 0,0 -> 1,0.
- Cause: old rover antenna (ANTSTAT 1,0 = open circuit); new antenna works (see Resolution). Link chain, rover config and robot firmware are not the cause.
- Cold reset sent ~11:40 (owner request). Result: 0 satellites in view at 15, 30, 60 s and ~2.5 min after the reset (before: 11 weak); ANTSTAT 1,0; GGA quality 0, time cleared.

## System

- Base: ESP32-C3 (DroneBridge GND, c3_base) + u-blox ZED-X20P, antenna at a window. Config: fixme `base_setup.toml` UM626N profile (signal plan 6, BDS B1C off, RTCM 1005/1074/1094/1124 MSM4 at 1 Hz). Stored position 46.5617683 N, 16.1397823 E, 233.30 m ellipsoidal, survey 6.32 m.
- Robot: ESP32-C3 (DroneBridge AIR, c3_rover, commits 540eb88, 90d1c2e, c145e9f) + MicoAir MA-RTK-AIR-626 (Unicore UM626N, FW R2000R2.3.1.0Build9560) on rover UART1 (ESP TX GPIO10 / RX GPIO8, 115200).

## Timeline

| Time | Setup | Observation |
|---|---|---|
| ~10:2x | Bench, indoors | RTCM 1005/1074/1094/1124 at 1 Hz to rover UART, 0 CRC/stale/drops. 3D fix, carrSoln NONE (expected indoors). |
| 10:30-10:34 | Outdoors #1 (robot uptime 132-280 s) | 3D fix, carr NONE, 12-18 SV, hAcc 9.4 -> 1.5 m. Corrections age 0.1-0.8 s per type, 0 link errors. No RTK in ~5.5 min (2026-12-20, same base config: FIXED in 3-10 s, 20-22 SV). |
| 10:40-10:50 | Bench checks | See below. |
| 10:58-11:04 | Outdoors #2 (c3_rover, uptime 151-426 s, incl. owner-triggered rover reboot) | NAV-PVT fixType 0, numSV 0, hAcc 0, diffSoln 0, 10 Hz. Corrections age <=1 s, 0 CRC/stale/drops, RSSI -82..-86 dBm both directions, base-reported lost packets 47 -> 116 (no RTCM frame or telemetry line missed). TX probes all answered. |
| after #2 | Bench, uartstream firmware (sends nothing unless commanded), rover power cycled, nothing sent at boot | fixType 0, numSV 0 after 60 s. No rover restart in 60 s (continuous iTOW). Config read = 2026-12-20 snapshot (CFGSYS h35055, CFGNAV 100,100, CFGPRT 1 h81 / 2 h80, message table); only LSF and AIDINFO assistance flag differ. ANTSTAT 1,0. GSV: 1 SV (GPS 32, el 28 deg, 19 dB-Hz); GSA none used. |
| 11:36-11:39 | Outdoors #3 (uartstream, no corrections) | ANTSTAT 1,0; GGA quality 0, 0 used. 11 SV in view constant over 60 s; L1 CN0 drifting down ~3-5 dB; no fix. |
| ~11:40 | Cold reset `$RESET,0,hFF` (clears ephemeris, almanac, position/time, nav params, iono; keeps saved config) | 0 satellites in view at 15, 30, 60 s and ~2.5 min after the reset (before: 11 weak); ANTSTAT 1,0; GGA quality 0, time cleared |

### Bench checks 10:40-10:50

- TX probe: robot sends `$CFGNMEA*00` (wrong checksum) every 30 s; rover answered `$Fail,1*3F` every time within ~0.1 s -> robot TX reaches rover UART1.
- RTCM content (pyrtcm): 1074 GPS 9 SV L1C+L5Q, 1094 GAL 6 SV E1C+E5aQ, 1124 BDS 12 SV B1I(2I)+B2a(5P) = same signal set as the working 2026-12-20 setup.
- Rover CN0 on bench (GSV, indoors, uartstream): see table below. ANTSTAT 0,0.
- After rover power cycle with corrections: 3D fix, 20-22 SV, hAcc 3.2-5.5 m, diffSoln=1 from first epoch (rover applied corrections; diffSoln only sticks once set), carr NONE indoors.

## CN0 comparison (dB-Hz, median unless noted)

| Signal | Bench indoors 2026-12-21 | Outdoors 2026-12-20 (ref, §13.8) | Outdoors #3 2026-12-21 (range, SV count) |
|---|---|---|---|
| GPS L1 | 26 | 36 (9 SV) | 17-25 (4 SV) |
| GPS L5 | 23 | 35 (5 SV) | 28-31 (3 SV) |
| GAL E1 | 21 | 36 (6 SV) | 16-24 (2 SV) |
| GAL E5a | 23 | 34 (6 SV) | 28-29 (1 SV) |
| BDS B1I | 30 | 33 (9 SV) | 18-27 (4 SV) |
| BDS B2a | 23 | 39 (7 SV) | 25-28 (2 SV) |

Weather today: cloudy/rainy (owner). Not evaluated as a cause.

## Rover config persistence

- `$CFGSAVE` / `$CFGCLR` never sent to rover (none in git history since 2026-10-17 or in logs). All config commands RAM only; a power cycle restores MicoAir's delivered config (NAV-PVT output returns).

## Conclusions

- Link chain base -> ESP-NOW -> robot -> rover UART1 verified end to end (frames, TX probe replies, RTCM content, diffSoln after fresh boot).
- Rover config unchanged vs 2026-12-20; not modified persistently.
- Firmware not the cause of zero satellites: same state with uartstream (nothing sent) after power-up.
- Change between 10:50 (bench 3D fix, 20-22 SV, ANTSTAT 0,0) and 10:58 (outdoors, 0 SV): rover signal reception collapsed and ANTSTAT changed 0,0 -> 1,0. Cause not determined.

## Open / not verified

- ANTSTAT field meaning: not documented in local Unicore docs (UFirebird II protocol spec R1.1, UM621 manual searched). "Antenna fault signature" is an empirical label from 2026-12-20 (fixme `um626n/docs/UM626N_reference.md` §12), not a documented one.
- Longer acquisition after the cold reset (> 2.5 min) not checked.
- One unexplained switch from NMEA back to UBX-only output (normally needs a power cycle); owner asked whether he power cycled, unanswered. Owner power cycle vs rover restart not verified.
- X20P base antenna at window vs outside: not compared.

## Resolution (2026-12-21 ~11:55-12:00)

- ANTSTAT meaning (UFirebird I spec via web, not yet checked against the UFirebird II spec): 0,0 normal active antenna; 0,1 short circuit; 1,0 open circuit or passive antenna (no LNA current); 1,1 detection hardware fault.
- Old antenna: ANTSTAT 1,0 = open circuit -> rover saw no powered LNA. **Cause: old rover antenna / cable / connector.**
- New patch antenna (active LNA): ANTSTAT 0,0. Outside: standalone fix, 14 SV used, HDOP 0.96; CN0 median GPS L1 36, L5 32, GAL E1 34, E5a 27, BDS B1I 29, B2a 31 dB-Hz (yesterday's reference 33-39).

## Data paths

- DroneBridge `adum/results/rtk_rover/`: `f2_first.log`, `txprobe_bench.log`, `rtcm_content/`, `telem_20261221T*`.
- fixme `um626n/results/um626n/`: `robot_nmea_20261221.bin`, `robot_all_20261221.bin`, `um626n_config_20261221_robot.toml`, `robot_out_20261221.bin`, `robot_out_trend_20261221.bin`.
