# RTCM dropout test

This test measures how many RTK correction frames (RTCM3) cross the DroneBridge ESP-NOW link, second by second,
while one board is carried around. It needs no GNSS: a laptop plays the base F9P, and every frame carries a
running number. The receiver can therefore count lost, late and duplicate frames without a shared clock.

```
sender laptop:   rtcm_range.py tx --USB--> sender XIAO C3   (profiles/base-c3-xiao-usb-rtcm.json, raw RTCM in)
                                                ))) ESP-NOW LR 250k, ch 6 )))
receiver laptop: rtcm_range.py rx <--USB-- receiver XIAO C3 (profiles/air-c3-xiao-usb-test.json, #233 out on USB)
```

`tx` sends the field base's epoch (1005, 1074, 1084, 1094, 1124, 1230, about 720 B) 3 times a second, paced
like the F9P's 115200 baud UART.

## Files

| Path | What |
|---|---|
| `rtcm_range.py` | `tx` (sender), `rx` (receiver), `self-test`. Loads `../../test/rtk_emulator.py`, or a copy next to it. |
| `profiles/base-c3-xiao-usb-rtcm.json` | Sender: XIAO ESP32-C3, GND mode, raw RTCM in on USB (protocol 6) |
| `profiles/air-c3-xiao-usb-test.json` | Receiver: XIAO ESP32-C3, AIR mode, received RTCM out on USB as MAVLink GPS_RTCM_DATA |
| `results/2026-12-05_walk/` | First walk: receiver log `rover.csv` and the plot `report.html` |

Both profiles use the same radio settings and link group (`field-link-1`) as the robot. The robot AIR also
receives the sender's broadcast.

## Flash the two boards

Secrets are not in the profiles. Make a private copy under `build/private/` (git-ignored) whose `secrets`
point to files:

```json
"secrets": {"espnow_secret": {"file": "link-secret.txt"}, "wifi_pass": {"file": "admin-password.txt"}}
```

Then build, and flash directly (erase, firmware and NVS together; management is off on these profiles):

```sh
python tools/dbctl.py prepare build/private/air-c3-xiao-usb-test.json
python tools/dbctl.py build   build/private/air-c3-xiao-usb-test.json
O=build/profiles/air-c3-xiao-usb-test
esptool.py --chip esp32c3 --port PORT -b 460800 write_flash -e --flash_mode dio --flash_freq 80m --flash_size 2MB \
  0x0 $O/firmware/bootloader/bootloader.bin 0x8000 $O/firmware/partition_table/partition-table.bin \
  0x9000 $O/nvs.bin 0x10000 $O/firmware/db_esp32.bin 0x190000 $O/firmware/www.bin
```

Do the same with `base-c3-xiao-usb-rtcm` for the sender.

## Run

Requires Python 3 with `pip install pymavlink pyserial`.

```sh
python field_tests/rtcm_dropout/rtcm_range.py tx SENDER_PORT   --log base.csv    # sender laptop, start first
python field_tests/rtcm_dropout/rtcm_range.py rx RECEIVER_PORT --log rover.csv   # receiver laptop
```

- Type a note and press Enter in either window (for example `50m`); it is logged with the time. At the end, `rx`
  prints the loss between notes.
- On start, `rx` drops about 1 s of frames that the receiver buffered while its port was closed. Otherwise the
  jump from those old frames to the live ones would count as a large fake loss.
- Don't restart `tx` mid-run: that resets the running number. `rx` detects it, logs "tx restart" and starts
  counting again.
- Keep both laptops awake and on mains power. A sleeping laptop looks like a dropout.

On the sender laptop only `rtcm_range.py` and `test/rtk_emulator.py` are needed, both in the same folder.

## Results

### 2026-12-05 walk (15:24–15:30, 354 s, receiver carried, sender stationary)

**620 of 6372 frames lost (9.7 %). There was no second without frames, and nothing came late or duplicated.**

| Minute | Received | Lost | Loss |
|---|---|---|---|
| 15:24 | 210 | 0 | 0.0 % |
| 15:25 | 1080 | 0 | 0.0 % |
| 15:26 | 1055 | 26 | 2.4 % |
| 15:27 | 943 | 125 | 11.7 % |
| 15:28 | 830 | 261 | 23.9 % (furthest point) |
| 15:29 | 892 | 189 | 17.5 % |
| 15:30 | 725 | 19 | 2.6 % |

Every second still delivered at least 4 frames. The longest run of seconds at 50 % loss or more lasted 4 s.
The sender ran steadily at 18.0 frames/s (6372 frames over 354 s), so its own log was not needed.

**Meaning for an F9P RTK rover:** the fix would have held. The rover uses the newest correction it has, and a
lost epoch only makes the correction age grow. At about 25 % loss, roughly 3 of 4 epochs still arrive, and the
correction age stays around 1 s. The accuracy cost at that age is millimetres. Rough guide (typical F9P
behaviour, not measured here):

| Gap with no corrections | Effect |
|---|---|
| < ~5 s | No visible effect, stays RTK fixed |
| ~10–30 s | Error slowly grows, may fall back to float (decimetres) on a moving rover |
| > 60 s | Default DGNSS timeout (CFG-NAVSPG-CONSTR_DGNSSTO), back to standalone GNSS at about 1–2 m |

Caveats: this measures radio delivery, not GNSS. On the robot, antenna height and its body blocking the signal
will change the range. The distance at each point was not recorded on this walk.

Open `results/2026-12-05_walk/report.html` in a browser for the plot: per-second columns you can scroll and zoom.
