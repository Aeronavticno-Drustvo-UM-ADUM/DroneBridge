
[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]

<br />
<div align="center">
   <img src="wiki/DroneBridgeLogo_text.png" alt="DroneBridge logo" width="400">
   <h1>DroneBridge for ESP32</h1>
</div>

A firmware for the popular ESP32 modules from Espressif Systems. Probably the cheapest way to
communicate with your drone, UAV, UAS, ground-based vehicle or whatever you may call them.

It also allows for a fully transparent serial to WiFi pass-through link with variable packet size
(As of release v2.0 no continuous stream of data is required anymore in MAVLink and transparent mode).

DroneBridge for ESP32 is a telemetry/low data rate-only solution. There is no support for cameras connected to the ESP32 
since it does not support video encoding.

![DroneBridge for ESP32 concept](wiki/db_ESP32_setup.png)

## Features
-   Bidirectional: serial-to-WiFi, serial-to-WiFi Long-Range (LR), serial-to-ESP-NOW link, Bluetooth LE
-   Support for **MAVLink**, **MSP**, **LTM** or **any other payload** using transparent option
-   Affordable: ~7€
-   Up to **150m range** using standard WiFi
-   Up to **1km of range** using ESP-NOW or Wi-Fi LR Mode - sender & receiver must be ESP32 with LR-Mode enabled
-   **Fully encrypted** in all modes including ESP-NOW broadcasts secured using AES-GCM 256 bit!
-   Weight: <8 g
-   Supported by: QGroundControl, Mission Planner, mwptools, impload etc.
-   Easy to set up: Power connection + UART connection to flight controller
-   Fully configurable through an easy-to-use web interface
-   Parsing of LTM & MSPv2 for more reliable connection and less packet loss
-   Parsing of MAVLink with the injection of Radio Status packets for the display of RSSI in the GCS
-   Fully transparent telemetry down-link option
-   Reliable, low latency

<div align="center">
    <img src="wiki/DB_ESP32_NOW_Illistration.png" alt="DroneBridge with connectionless ESP-NOW protocol support for increased range of 1km or more.">
    <div>DroneBridge for ESP32 can be used to control drone swarms at a low cost.</div>
</div>
<br />
<div>
DroneBridge for ESP32 supports ESP-NOW LR, enabling ranges of more than 1km with external receiving antennas.<br />The number of drones is only limited by the channel capacity and the ESP32s processing power. All data is encrypted using AES256-GCM.
</div>

## Drone Light Show Edition (DLSE)
![DragonDroneShow](https://github.com/user-attachments/assets/979ba184-3fab-4bdf-a315-61321d533b82)

Special version that is optimised to work for Drone Shows using [Skybrush](https://skybrush.io/)    
Check [drone-bridge.com](https://drone-bridge.com) to get the latest release!

-   Support for Skybrush
-   Remote Power Management (sleep, wakeup) of the show drone
-   Lots of additional checks to improve safety and reliability
-   [Open Source Commercial Support Suite](https://github.com/DroneBridge/DLSECommercialSupportSuite) to help you flash, manage & maintain your drones efficiently. Script your own tools following the given examples using the DLSE API.
-   Over The Air (OTA) Updates for the ESP32
-   WiFi6 (OFDMA) & 5GHz support on supported ESP32 chips
-   ESP32-C3, ESP32-C5 & ESP32-C6

## Hardware

**Officially supported and tested boards:**  
Do the project and yourself a favour and use one of the officially supported and tested boards below.   
These boards are very affordable, have everything you need, and are also very compact. Perfect for use on any drone. 

**[You can find more info on how to get the official boards here!](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/hardware-and-wiring#officially-supported-boards)**

![Official Board DroneBridge for ESP32 featuring the ESP32C6](wiki/officialboard.webp)

[For further info please check the wiki!](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/hardware-and-wiring)

## Installation/Flashing using precompiled binaries

[It is recommended that you use the official online flashing tool!](https://drone-bridge.com/flasher/)

In any other case, there are multiple ways how to flash the firmware.  
**[For further info please check the wiki!](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/installation)**

## Wiring

1.  Connect the UART of the ESP32 to a 3.3V UART of your flight controller. It is not recommended to use the ESP32s pins that are marked with TX & RX since they often are connected to the internal serial ouput. Go for any other pin instead!
2.  Set the flight controller port to the desired protocol.

**Check out the manufacturer datasheet! Only some modules can take more than 3.3V. Follow the recommendations by the ESP32 board manufacturer for powering the device**  
**[For further info please check the wiki!](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/hardware-and-wiring)**

## Configuration
1.  Connect to the WiFi `DroneBridge ESP32` with password `dronebridge`
2.  In your browser type: `dronebridge.local` (Chrome: `http://dronebridge.local`) or `192.168.2.1` into the address bar.
 **You might need to disable the cellular connection to force the browser to use the WiFi connection**
3.  Configure as you please and hit `save`

![DroneBridge for ESP32 web interface](wiki/dbesp32_webinterface.png)

**[For further info please check the wiki!](https://dronebridge.gitbook.io/docs/dronebridge-for-esp32/configuration)**

### Serial forwarding timeout

`serial_timeout` (MAVLink `SERIAL_T_OUT_MS`) controls the serial-to-radio flush timeout in milliseconds for both transparent and MAVLink modes. Valid values are `1` to `65535`; the firmware default is `20` ms. Both loops read the configured value on each polling cycle, including the value loaded from NVS. MAVLink parameter changes take effect on the next cycle without a reboot. Saving through the web interface keeps its existing save-and-reboot behavior.

This setting does not change the UART driver read timeout or the `trans_pack_size` packet-size limit. Timeout comparisons use FreeRTOS ticks and remain subject to the configured tick resolution and task scheduling. Transparent mode flushes after a serial-read idle period. MAVLink mode retains its existing serial-read idle timeout behavior. Increasing the timeout can reduce packet overhead but increases forwarding latency.

Regression checks need no ESP32 hardware. Activate this project's ESP-IDF environment with the RISC-V compiler and QEMU installed, then run python test/test_serial_timeout.py. The check executes both production loop bodies with mocked UART, radio and scheduler ticks, including live timeout changes, boundary values, packet-size flushing and tick wraparound. It also verifies that the former fixed 20 ms behavior fails. Explicit tool paths can be supplied with --cc and --qemu.

### RTCM in → MAVLink (RTK base on a ground station)

Serial protocol `6` (web interface: "RTCM in → MAVLink (RTK base)", MAVLink parameter `SERIAL_TEL_PROTO = 6`) turns a ground station into an RTK correction sender without a PC. Wire the RTCM3 output of a GNSS base (e.g. u-blox F9P UART1 TX) to the ESP32 RX. DroneBridge then:

- reads the raw byte stream and extracts complete RTCM3 frames. A frame is only accepted with a valid CRC-24Q and a plausible RTCM 3 message number (1001-1299 or 4001-4095), so UBX, NMEA and line noise on the same port are skipped,
- wraps every frame into MAVLink `GPS_RTCM_DATA` (#233) messages following the MAVLink fragmentation rules (up to 180 bytes per message, up to 4 fragments, larger frames as consecutive messages). They are sent with the fixed MAVLink system id 67 and component id 68, so they never appear to come from a vehicle or a ground control station,
- packs and sends them like the MAVLink serial mode (packet size and serial read timeout apply),
- never writes anything back to the serial port. Leave the ESP32 TX unconnected.

When the input stays quiet for the serial read timeout while the framer still waits for the rest of a frame, it checks whether a complete valid frame already starts later in its buffer. If so, the frame start it waited on was false (e.g. a corrupted byte) and the real frames behind it are sent immediately instead of being held back.

In this mode the ground station does not parse MAVLink on its serial port. To leave it, use the web interface (short press on the boot button for access point mode). The framer and splitter are unit tested on the host (`test/db_rtcm_test.c`, incl. a fuzz test, run it with `RTCM_FUZZ_ROUNDS=300000` for a long run). `test/rtcm_stress.py` stress tests the complete link on hardware.

### ESP-NOW RTCM v2 (experimental)

The opt-in `espnow_v2` setting (REST API/web interface; MAVLink numeric parameter `ESPNOW_V2`) selects the authenticated DroneBridge v2 ESP-NOW envelope. It defaults to `0` (disabled) and takes effect after reboot. Configure the setting on both GND and AIR units. This custom envelope is not the raw GPESPY RTC1 protocol.

With v2 enabled, the GND unit in serial protocol `6` converts each complete, CRC-valid RTCM3 frame into all of its standard MAVLink 2 `GPS_RTCM_DATA` (#233) fragments, then places the entire fragment bundle in one ESP-NOW packet of at most 1470 bytes. The completed bundle is queued for immediate transmission, independently of `trans_pack_size` and `serial_timeout`. The AIR unit in MAVLink mode accepts v2 bundles only when v2 is enabled; it continues to accept legacy ESP-NOW packets regardless. It validates the whole bundle and RTCM CRC before writing the original complete frame once to the configured RTCM UART. Invalid bundles are dropped. If validation succeeds but the dedicated RTCM UART is inactive, the validated original #233 bundle is forwarded to the flight-controller serial port. RTCM3 frames up to the protocol maximum of 1029 bytes are supported.

V2 is intended for a controlled comparison with the existing #233 forwarding path. It does not add retries, forward error correction, or a delivery guarantee. To compare paths, manually set the mode and reboot both units between runs while keeping wiring, stream, baud rate, RF conditions, frame sizes, and byte rate the same. `test/rtcm_v2_bench.py` sends unique CRC-valid synthetic RTCM3 frames and compares exact frames at the AIR raw RTCM UART; its type 1074 payload is test data, not valid GNSS corrections. For example, run `python3 test/rtcm_v2_bench.py --self-test` for its hardware-free framing check, then perform one run per mode:

```sh
python3 test/rtcm_v2_bench.py --gnd /dev/ttyUSB0 --air /dev/ttyUSB1 --mode legacy --count 1000 --rate 5000 --payload-length 150 --json legacy.json
python3 test/rtcm_v2_bench.py --gnd /dev/ttyUSB0 --air /dev/ttyUSB1 --mode v2 --count 1000 --rate 5000 --payload-length 150 --json v2.json
```

Connect the GND adapter to the ground unit's RTCM input and the AIR adapter to the AIR unit's raw RTCM output UART. Set serial protocol `6` on GND, enable RTK UART output on AIR, and configure AIR MAVLink mode. `--rate` is input RTCM frame bytes per second; test the 1029-byte boundary with `--payload-length 1023`. The tool does not configure, reboot, or flash devices. It reports exact matches, losses, duplicate/corrupt/unexpected frames, observed latency and the longest interval between valid AIR frames. Install `pyserial` for hardware runs (`python3 -m pip install pyserial`).

### RTK GPS output (air units)

Builds made with `config_defaults/sdkconfig.defaults.RTCMAir` (`CONFIG_DB_RTCM_UART`, system console on USB/JTAG) can drive an RTK GNSS receiver on the air side, e.g. a u-blox F9P rover:

```
idf.py -D SDKCONFIG_DEFAULTS="config_defaults/sdkconfig.defaults.RTCMAir" set-target esp32c6
```

MAVLink `GPS_RTCM_DATA` (#233) received from a ground unit or GCS is re-assembled (same rules as ArduPilot: a lost fragment drops the incomplete block, it never produces a corrupted one) and written as raw RTCM to UART0, TX only. Wire that pin to the receiver's RTCM input (F9P: RX2) and enable RTCM3 input on that receiver port. While the output is active the flight controller never receives #233; all other MAVLink is forwarded as usual. #233 from other air units is dropped.

| Setting (web / MAVLink) | Default | Meaning |
|---|---|---|
| `rtcm_en` / `RTCM_EN` | on in RTCMAir builds | enable the output |
| `rtcm_gpio_tx` / `RTCM_TX_PIN` | default UART0 TX of the chip (ESP32-C6: 16, ESP32-C3: 21) | TX pin to the receiver |
| `rtcm_baud` / `RTCM_BAUD` | 115200 | must match the receiver's RTCM input port |

At boot the TX pin is checked: it must be a valid output, not a USB or flash pin and not used by the main serial UART (move the flight controller UART to other pins, e.g. TX 18 / RX 19 on a C6). Otherwise the output stays off and the USB log says why. Writing never blocks: if the UART cannot keep up, complete blocks are dropped and counted. The USB log prints the output statistics every 10 s.

## Use with QGroundControl, Mission Planner or any other GCS

![QGroundControl](https://docs.qgroundcontrol.com/master/assets/connected_vehicle.C1qygcZV.jpg)

-   The ESP will auto-send data to all connected devices via UDP to port 14550. QGroundControl should auto-connect using UDP
-   Connect via **TCP on port 5760** or **UDP on port 14550** to the ESP32 to send & receive data with a GCS of your choice. 
-   **In case of a UDP connection the GCS must send at least one packet (e.g. MAVLink heart beat etc.) to the UDP port of the ESP32 to register as an endpoint. Add ESP32 as an UDP target in the GCS**
-   Manually add a UDP target using the web interface

## Further Support

For questions or general chatting regarding DroneBridge for ESP32 please visit the Discord channel  
<div>
<a href="https://discord.gg/pqmHJNArE3">
<img src="wiki/discord-logo-blue.png" width="200px">
</a>
</div>

[contributors-shield]: https://img.shields.io/github/contributors/DroneBridge/ESP32.svg?style=for-the-badge
[contributors-url]: https://github.com/DroneBridge/ESP32/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/DroneBridge/ESP32.svg?style=for-the-badge
[forks-url]: https://github.com/DroneBridge/ESP32/network/members
[stars-shield]: https://img.shields.io/github/stars/DroneBridge/ESP32.svg?style=for-the-badge
[stars-url]: https://github.com/DroneBridge/ESP32/stargazers
[issues-shield]: https://img.shields.io/github/issues/DroneBridge/ESP32.svg?style=for-the-badge
[issues-url]: https://github.com/DroneBridge/ESP32/issues
