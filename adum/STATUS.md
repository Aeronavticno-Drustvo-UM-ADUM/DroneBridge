# STATUS (2026-12-21)

## Context
- ADUM ESP-NOW link: base (GND) → robot (AIR) RTCM; robot computer → aircraft (AIR, INAV) ADUM_GPS_PVT (inav `lib/main/MAVLink/adum.xml`, msg 13000); telemetry robot/aircraft → GS.
- Role: comms engineer (ESP firmware/config, link). GNSS/antenna/FC out of scope, except owner-requested base X20P config and rover readout for link checks.
- Branch `master+mst` = upstream master `74e3c61` + `adum/` + `components/adum_rtk_base/` (incl. shared `adum_gnss_tunnel.[ch]`) + `components/adum_rtk_rover/` + guarded hooks in `main/main.c` and `main/db_serial.c`. No `ground_station_RTK` code.
- Rules: short functional tests (≤15 s captures); long/statistics runs only at milestone end. Mission = range: fix the link at range, never shorten it.

## Active item: none (owner picks from Next items)

## Next items (in order)
1. ESP-NOW range fix (owner: mission is range; outdoor at robot range RSSI -84..-91 dBm, 10-35 % RTCM frames lost, 0 CRC, rover never FIXED): RTCM packet repetition + dedup, LR PHY rate 250/500 kbit/s, antennas.
2. Tunnel: verify RTCM keeps flowing (robot `RL` c0, frames continue) during a base and a rover tunnel; needs base READY (antenna outside). Bench 2026-12-21 passed everything else (`adum/README.md` "GNSS UART tunnel").
3. Base recovery bug: after base ESP restart with X20P still powered, step f failed every ~40 s for ~38 min ("no matching RTCM 1005"); fresh firmware boot recovered at once. Diag lines in `verify_fixed` (fe717c4). Reproduce: `flash_node.py base --reset`, X20P kept powered.
4. Base-reported lost packets `l` 1505 in 450 s with robot 1 m away while all frames/telemetry arrive: find what GND counts.

## Current system
| Node | Board | Firmware | Function |
|---|---|---|---|
| base (GND) | C3 `F0:9E:9E:AD:6D:94` | `c3_base` d53da5e | X20P on UART1 GPIO1/0 (115200, auto-baud), RAM config `adum/nodes/rtk_base.toml`; NVS rewritten 2026-12-21 13:37 → new survey running indoors (obs=0), position stored in NVS `adum_rtk/base_pos` when valid (moved antenna → `flash_node.py base --resurvey`); CRC-valid RTCM → GPS_RTCM_DATA → ESP-NOW (1005/1074/1094/1124 at 1 Hz, ~425 B/s). USB = data port + ESP log; GNSS tunnel compid 220 |
| robot (AIR) | C3 `1C:DB:D4:EA:CC:D0` | `c3_rover` d53da5e | GPS_RTCM_DATA → reassembly, CRC24Q, stale 2 s → UART0 TX=GPIO10/RX=8 115200 → UM626N (binary NAV-PVT mode); NAV-PVT parsed (10 Hz); STATUSTEXT RV/RP/RA/RL/RT every 2 s → base. UART1 = MAVLink to robot computer (pins 21/20 ASSUMPTION, owner to confirm). Console USB; GNSS tunnel compid 221 |

Telemetry lines: `RV` fix/carrSoln/d=diffSoln (unreliable)/sv/hAcc/vAcc m/pDOP/PVT age s/PVT Hz; `RP` lat/lon deg, hMSL m; `RA` per RTCM type age of last frame sent to rover s; `RL` per 2 s: frames, crc, incomplete, stale, uart_full, q_full, max gap s, ra/rg RSSI dBm (robot rx / base rx), l base lost pkts; `RT` TX probe sent/replies/last reply, uptime s.
Tools: `flash_node.py <node> [--fw-only|--nvs-only|--resurvey|--reset]`, `build_fw.sh <variant>` (one at a time), `usb_log.py`, `robot_telem.py`, `rtcm_rx_check.py`, `gnss_tunnel.py` (owns base USB; 4101 base X20P, 4102 rover).

## Parked
- `um626cmd.py` (fixme) over rfc2217: uartstream2 only 2/8 replies; over the tunnel 0 bytes, while a plain pyserial rfc2217 client gets everything.
- Rover `CFGMSG,0,3` gives no reply in binary output mode (probe `$CFGNMEA*00` → `$Fail` does).
- `gnss_tunnel.py` exits on base USB drop ("readiness to read but returned no data", seen once, base not reset); no reconnect.
- Tunnel SERIAL_CONTROL also reaches the aircraft node → INAV; ASSUMPTION: INAV ignores msg 126.
- Rover RX now read until empty each loop (d53da5e), also in normal operation.
- GPS_RTCM_DATA fragment path (>180 B) untested on HW (frames so far ≤144 B); rover treats fragment id 3 as last.
- ESP-NOW queue-full drops (DroneBridge warning only) not counted by base.
- Base auto-baud: nmea-only/ubx-only/silent receiver not HW-tested; corrupt-NVS path untested.
- `flash_node.py --fw-only` still generates the NVS image (unused).
- uartstream (pio) flash overwrites NVS: afterwards use full `flash_node.py <node>`, not `--fw-only`.
