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

## RTK base station
- Variant `c3_base` (node `base`): configures the X20P, surveys (<= 5 m or 120 s with observations), fixes the base and
  stores the position in the ESP NVS (namespace `adum_rtk`); receiver writes stay in RAM.
- Next boots skip the survey and use the stored position ("using stored base position").
- `flash_node.py base --fw-only`: firmware update, stored position kept.
- `flash_node.py base --resurvey` (= `--nvs-only`): rewrites NVS, erases the stored position, new survey at next boot.
  Required after moving the base: no automatic distance check.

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
