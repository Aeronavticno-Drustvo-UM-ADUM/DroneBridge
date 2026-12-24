# UM626N rover antenna check and A/B comparison (2026-12-24)

All times UTC, 2026-12-24. Follow-up to [rover_no_sats_20261221.md](rover_no_sats_20261221.md) (old rover antenna open circuit, ANTSTAT 1,0).

## Result

| Antenna | Verdict | Basis (outdoor, 30 s each) |
|---|---|---|
| **F9P antenna** | **Best. First choice for the UM626N rover.** | Highest CN0 on all 6 signals, median all signals 41 dB-Hz; L5 band (L5/E5a/B2a) 37-40 dB-Hz, 70-100 % of samples >= 35 dB-Hz; 24 SV used. Supports L5 (owner). |
| **Original, repaired** | **Repair successful. Usable as spare.** | ANTSTAT 0,0 indoors and outdoors (was 1,0). L1 band 0-2 dB below F9P antenna, L5 band 3-5 dB below; median 37 dB-Hz. RTK FIXED reached with it (15:33, single-frequency corrections). |
| **Patch** | **Weakest. Use only if nothing else is available.** | 3-8 dB below F9P antenna on every signal; L5 band 29-30 dB-Hz, only 13-33 % >= 35 dB-Hz; median 34 dB-Hz. |

- ANTSTAT `0,0` (active antenna OK) in every sentence for all three antennas.
- Limits: one 30 s capture per antenna, satellites move between runs (differences of 1-2 dB are within run-to-run variation). No RTK comparison (base lost all satellites at 15:34, see Base). No cable-wiggle test of the repaired antenna.

## System

- Robot: ESP32-C3 `1C:DB:D4:EA:CC:D0`, `c3_rover`; receiver MicoAir MA-RTK-AIR-626 (Unicore UM626N), confirmed by Unicore `$Fail`/`$OK` replies. STATUS.md listed a ZED-F9P since 2026-12-23; the owner had put the UM626N back.
- Access: `gnss_tunnel.py --fixed-baud` on the base USB, rover at `rfc2217://localhost:4102` (base ESP -> ESP-NOW -> robot -> rover UART1). Works without a base GNSS fix.
- Readout: rover UART1 switched to NMEA in RAM (`$CFGMSG` GGA, GST, GSV, ANTSTAT on; GLL, GSA, RMC off; `$CFGPRT,1,h0,115200,,h83`). NAV-PVT stops until a rover power cycle; nothing saved.
- Tool: [adum/tools/rover_ant_check.py](../tools/rover_ant_check.py) `--label <antenna> --duration 30`: checksum-valid sentences only; per signal SV count, CN0 min/p10/median/p90/max, share >= 35 and < 25 dB-Hz; ANTSTAT, GGA quality, SV used, HDOP, GST std dev. Output `summary.json` + `raw.bin`.

## Timeline

| Time | Setup | Observation |
|---|---|---|
| 15:13 | Robot USB only, indoors, patch antenna | Robot ESP up; rover UART: 502 UBX ok, 0 checksum fail in 10 s (~10 Hz NAV-PVT). Antenna status not reachable over robot USB (log only). |
| 15:14 | Indoors, patch, via tunnel | ANTSTAT 0,0 (139/139). GPS PRN 18 33, PRN 5 29-30 dB-Hz; no GAL/BDS; no fix. |
| 15:17 | Indoors, original repaired, same spot, rover power cycled | ANTSTAT 0,0 (218/218). GPS PRN 18 28/35, PRN 5 25 dB-Hz; no fix. Same as patch at this spot. |
| ~15:2x | Outdoors, base resurvey `flash_node.py base --resurvey` | Survey done 27 s after boot, accuracy 4.91 m, 46.5617452 N 16.1399714 E (~14.5 m E, 2.6 m S of the 2026-12-21 position). RTCM 1005/1074/1094/1124 at 1 Hz, 0 errors, 0 dropped. |
| 15:33-15:34 | Outdoors, original repaired, with RTCM | Robot: 3D, 20 SV, RTCM 8 frames/2 s, 0 CRC. NMEA 30 s: GGA FIXED 246, FLOAT 10, DGPS 43 of 299; 18-20 SV used; ANTSTAT 0,0 (298/298). |
| 15:34:01 | Base | X20P fixType 0, numSV 0; RTCM stops; base sessions restart and fail step f ("no matching RTCM 1005"). RSSI at the same time -73 -> -48 dBm (setup moved). |
| 15:38-15:42 | Outdoors, no RTCM, rover powered throughout, antennas swapped at the same position | A/B comparison below. |

Indoor CN0 (1-2 GPS satellites) does not separate the antennas: the 2026-12-21 bench spot gave 20-22 SV with the old antenna; today's indoor spot was worse for both.

## A/B comparison (outdoor, 30 s, 10 Hz, same position)

Median CN0 [dB-Hz] (share >= 35 dB-Hz):

| Signal | F9P antenna 15:41:57 | Original repaired 15:38:13 | Patch 15:40:27 |
|---|---|---|---|
| GPS L1 | 42 (78 %) | 42 (78 %) | 39 (77 %) |
| GPS L5 | **40 (100 %)** | 35 (67 %) | 30 (33 %) |
| GAL E1 | **44 (67 %)** | 42 (67 %) | 36 (56 %) |
| GAL E5a | **40 (80 %)** | 35 (59 %) | 29 (25 %) |
| BDS B1I | **42 (89 %)** | 40 (89 %) | 36 (67 %) |
| BDS B2a | **37 (70 %)** | 34 (34 %) | 30 (13 %) |
| **All signals** | **41** | 37 | 34 |

p10 / p90 CN0 [dB-Hz]:

| Signal | F9P antenna | Original repaired | Patch |
|---|---|---|---|
| GPS L1 | 18 / 46 | 15 / 45 | 24 / 45 |
| GPS L5 | 38 / 44 | 33 / 39 | 10 / 37 |
| GAL E1 | 28 / 46 | 32 / 45 | 26 / 42 |
| GAL E5a | 28 / 42 | 22 / 37 | 22 / 37 |
| BDS B1I | 27 / 48 | 27 / 45 | 31 / 42 |
| BDS B2a | 23 / 42 | 26 / 37 | 21 / 36 |

| Overall | F9P antenna | Original repaired | Patch |
|---|---|---|---|
| ANTSTAT 0,0 | 296/296 | 300/300 | 296/296 |
| SV in view GPS/GAL/BDS (L1 band) | 9/6/9 | 9/6/9 | 9/6/9 |
| SV used (median) | 24 | 22 | 23 |
| HDOP (median) | 0.59 | 0.65 | 0.59 |
| GST std dev lat/lon/alt [m] | 1.21/0.96/1.87 | 0.89/0.83/1.28 | 1.58/1.22/2.19 |
| GGA quality | 1 (standalone) | 2 (DGPS) | 1 (standalone) |

- Position std dev is not comparable for the original (DGPS mode, though no RTCM arrived; reason not checked). Between the two standalone runs the F9P antenna is better.
- GPS L1 low tail (min 6-17 dB-Hz, 10-22 % < 25 dB-Hz) appears with all three antennas: likely one low-elevation satellite (GSV elevation field empty, not verified).
- Patch BDS B2a max 79 dB-Hz is not physical (one corrupted sentence with a valid checksum); medians unaffected.

## Base

- Base X20P is still on the **F9P signal profile** (`adum/nodes/rtk_base.toml`, commit `105e29c`): GPS L2C on, GPS L5 / GAL E5a / BDS B2a off. With the UM626N rover only the L1 band (L1, E1, B1I) is common, so RTK runs single-frequency. Needed: UM626N profile (l2c off; l5, e5a, b2a on; tested 2026-12-20), applied in firmware (`gen_rtk_base_cfg.py`, build `c3_base`, `flash_node.py base --fw-only`). A tunnel (RAM) change is overwritten at the next base session start.
- Base X20P lost all satellites at 15:34:01 and did not recover while observed (until ~15:42). Cause unknown: base antenna disturbed when the setup was moved, or the known base recovery bug (STATUS item 2).

## Open

- RTK comparison of the antennas with the base on the UM626N profile.
- Cable-wiggle / longer (3-5 min) run of the repaired antenna.
- Base 0 SV at 15:34 not explained.
- Rover left in NMEA output mode: power cycle restores NAV-PVT.

## Data paths

DroneBridge `adum/results/rover_ant/` (git-ignored):
- `f9p_ant_20261224T154157Z/`, `um626_orig_repaired_20261224T153813Z/`, `patch_20261224T154027Z/`: `summary.json`, `raw.bin`.
- `early_checks_20261224/`: robot USB log (15:13), indoor captures (15:14 patch, 15:17 original), outdoor captures (15:33, 15:34), tunnel logs with robot telemetry and base log, base resurvey log.
