#!/usr/bin/env python3
"""DroneBridge serial console: watch what goes over a DroneBridge UART and read or change the unit's settings.

Wire a 3.3 V USB-TTL adapter to the unit's serial port instead of the flight controller or ground control station:
adapter RX to the ESP32 TX pin, adapter TX to the ESP32 RX pin, GND to GND. Settings use the MAVLink parameter
protocol, so the unit has to be in MAVLink serial mode (proto 4). Watching works in every mode.

  python tools/dbconsole.py PORT monitor              live view of all MAVLink traffic (default)
  python tools/dbconsole.py PORT params               list all settings of the connected unit
  python tools/dbconsole.py PORT get serial_timeout   read one setting (web name or MAVLink name)
  python tools/dbconsole.py PORT set serial_timeout 10
  python tools/dbconsole.py PORT shell                prompt with all of the above while traffic is counted
  python tools/dbconsole.py PORT log                  USB log of a unit with a USB console
  python tools/dbconsole.py PORT mgmt status          management console (mgmt_mode USB or UART)

Requires pyserial and pymavlink (pip install pyserial pymavlink).

Why the tool sends a heartbeat first: everything that arrives on an air unit's UART is also sent over the radio, and
by default every DroneBridge unit uses MAVLink system id 1. A plain request would be answered, and a parameter change
applied, by the far unit too. So before any setting is read or written, the tool sends a flight-controller heartbeat
with its own system id (77 unless --sysid). A unit takes its system id only from heartbeats on its own serial port, so
the connected unit becomes 77 while the far unit keeps its id, and all requests are addressed to 77. The connected
unit keeps id 77 until it hears the next heartbeat of a real flight controller or GCS, or until it reboots.
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import queue
import struct
import sys
import threading
import time

try:
    import serial
except ImportError:  # pragma: no cover - reported in main()
    serial = None
try:
    from pymavlink.dialects.v20 import ardupilotmega as mavlink
except ImportError:  # pragma: no cover - reported in main()
    mavlink = None

DB_COMPID = 68                  # MAV_COMP_ID_TELEMETRY_RADIO, used by every DroneBridge unit
RTCM_SYSID = 67                 # system id of the GPS_RTCM_DATA a DroneBridge ground unit generates
ADUM_GPS_PVT_ID = 13000
ADUM_GPS_PVT_CRC_EXTRA = 116
BOOL = {0: "off", 1: "on"}

# web/REST name, MAVLink name, type, min, max, value names. Mirrors main/db_parameters.c.
PARAMS = [
    ("esp32_mode", "SYS_ESP32_MODE", "u8", 1, 6, {1: "Wi-Fi AP", 2: "Wi-Fi client", 3: "AP long range",
                                                 4: "ESP-NOW AIR", 5: "ESP-NOW GND", 6: "Bluetooth"}),
    ("wifi_chan", "WIFI_AP_CHANNEL", "u8", 1, 13, None),
    ("wifi_en_gn", "WIFI_EN_GN", "u8", 0, 1, BOOL),
    ("ant_use_ext", "RADIO_EN_EXT_ANT", "u8", 0, 1, BOOL),
    ("baud", "SERIAL_BAUD", "i32", 1200, 5000000, None),
    ("gpio_tx", "SERIAL_TX_PIN", "u8", 0, 255, None),
    ("gpio_rx", "SERIAL_RX_PIN", "u8", 0, 255, None),
    ("gpio_rts", "SERIAL_RTS_PIN", "u8", 0, 255, None),
    ("gpio_cts", "SERIAL_CTS_PIN", "u8", 0, 255, None),
    ("rts_thresh", "SERIAL_RTS_THRES", "u8", 0, 127, None),
    ("proto", "SERIAL_TEL_PROTO", "u8", 1, 6, {1: "MSP/LTM", 4: "MAVLink", 5: "transparent", 6: "RTCM in"}),
    ("trans_pack_size", "SERIAL_PACK_SIZE", "u16", 16, 65535, None),
    ("serial_timeout", "SERIAL_T_OUT_MS", "u16", 1, 65535, None),
    ("ltm_per_packet", "SERIAL_LTM_PACK", "u8", 1, 255, None),
    ("radio_dis_onarm", "RADIO_DIS_ON_ARM", "u8", 0, 1, BOOL),
    ("udp_client_port", "WIFI_UDP_CPORT", "u16", 0, 65535, None),
    ("rep_rssi_dbm", "RADIO_RSSI_DBM", "u8", 0, 1, BOOL),
    ("espnow_air2air", "ESPNOW_AIR2AIR", "u8", 0, 1, BOOL),
    ("rtcm_en", "RTCM_EN", "u8", 0, 1, BOOL),
    ("rtcm_gpio_tx", "RTCM_TX_PIN", "u8", 0, 255, None),
    ("rtcm_baud", "RTCM_BAUD", "i32", 1200, 5000000, None),
    ("espnow_v2", "ESPNOW_V2", "u8", 0, 1, BOOL),
    ("rtcm_gpio_rx", "RTCM_RX_PIN", "u8", 0, 255, None),
    ("mgmt_mode", "MGMT_MODE", "u8", 0, 2, {0: "off", 1: "USB", 2: "UART"}),
    ("mgmt_uart", "MGMT_UART", "u8", 0, 2, None),
    ("mgmt_gpio_rx", "MGMT_RX_PIN", "u8", 0, 255, None),
    ("mgmt_gpio_tx", "MGMT_TX_PIN", "u8", 0, 255, None),
    ("mgmt_baud", "MGMT_BAUD", "i32", 1200, 5000000, None),
    ("espnow_phy", "ESPNOW_PHY", "u8", 0, 2, {0: "SDK default", 1: "LR 250 kbit/s", 2: "LR 500 kbit/s"}),
    ("monitor_rx_all", "MONITOR_RX_ALL", "u8", 0, 1, BOOL),
]
BY_WEB = {p[0]: p for p in PARAMS}
BY_MAV = {p[1]: p for p in PARAMS}
APPLIES_AT_ONCE = {"serial_timeout"}
# Settings that can cut you off from the unit or break the radio link after the reboot.
RISKY = {"esp32_mode", "wifi_chan", "baud", "gpio_tx", "gpio_rx", "gpio_rts", "gpio_cts", "proto", "espnow_v2",
         "espnow_phy", "mgmt_mode"}
MAV_TYPE_OF = {"u8": 1, "u16": 3, "i32": 6}            # MAV_PARAM_TYPE_UINT8 / UINT16 / INT32
KIND_OF_MAV_TYPE = {1: "u8", 2: "i8", 3: "u16", 4: "i16", 5: "u32", 6: "i32", 9: "f32"}


class ConsoleError(Exception):
    """An error with a message meant for the person at the console."""


def x25_crc(data: bytes, crc: int = 0xFFFF) -> int:
    """Return the MAVLink X.25 CRC of data, continuing from crc."""
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def find_param(name: str) -> tuple | None:
    """Find a setting by its web name (gpio_tx) or MAVLink name (SERIAL_TX_PIN), ignoring case."""
    return BY_WEB.get(name.lower()) or BY_MAV.get(name.upper())


def value_to_wire(kind: str, value: int) -> bytes:
    """Store an integer bit for bit in the 4-byte float field, as DroneBridge expects (MAVLink bytewise encoding)."""
    if kind == "u8":
        return struct.pack("<Bxxx", value)
    if kind == "u16":
        return struct.pack("<Hxx", value)
    if kind == "i32":
        return struct.pack("<i", value)
    raise ConsoleError(f"cannot write a setting of type {kind}")


def value_from_wire(raw: bytes, mav_type: int) -> int | float:
    """Read the value from the 4 raw bytes of a PARAM_VALUE float field (bytewise encoding)."""
    kind = KIND_OF_MAV_TYPE.get(mav_type, "f32")
    fmt = {"u8": "<Bxxx", "i8": "<bxxx", "u16": "<Hxx", "i16": "<hxx", "u32": "<I", "i32": "<i", "f32": "<f"}[kind]
    return struct.unpack(fmt, raw)[0]


def describe_value(name: str, value) -> str:
    """Return a value with its meaning, e.g. '4 (MAVLink)' for proto."""
    param = find_param(name)
    names = param[5] if param else None
    if names and value in names:
        return f"{value} ({names[value]})"
    return str(value)


def parse_int(text: str) -> int:
    """Parse a whole number given in decimal or 0x hex; on/off/true/false map to 1/0."""
    lowered = text.strip().lower()
    if lowered in ("on", "true", "yes"):
        return 1
    if lowered in ("off", "false", "no"):
        return 0
    try:
        return int(lowered, 0)
    except ValueError:
        raise ConsoleError(f"'{text}' is not a whole number") from None


class FrameSplitter:
    """Cuts MAVLink 1 and 2 frames out of a byte stream and checks their CRC.

    Frames of message ids the dialect does not know (other than ADUM_GPS_PVT) cannot be CRC checked; they are
    passed on as unchecked. A start byte whose frame fails the CRC check is treated as noise and the search goes on
    one byte later, so a broken frame never hides the frames after it.
    """

    def __init__(self, crc_extra: dict[int, int]):
        """crc_extra maps message ids to their CRC_EXTRA byte."""
        self.crc_extra = crc_extra
        self.buffer = bytearray()
        self.noise_bytes = 0
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[tuple[bytes, int, bool]]:
        """Add received bytes; return complete frames as (frame, message id, CRC checked)."""
        self.buffer += data
        frames = []
        while True:
            start = -1
            for i, byte in enumerate(self.buffer):
                if byte in (0xFD, 0xFE):
                    start = i
                    break
            if start < 0:
                self.noise_bytes += len(self.buffer)
                self.buffer.clear()
                break
            if start:
                self.noise_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < 2:
                break
            v2 = self.buffer[0] == 0xFD
            header = 10 if v2 else 6
            if len(self.buffer) < header:
                break
            if v2 and self.buffer[2] & ~0x01:
                self._skip()        # unknown incompatibility flag: not a frame we can read
                continue
            length = header + self.buffer[1] + 2 + (13 if v2 and self.buffer[2] & 0x01 else 0)
            if len(self.buffer) < length:
                break
            frame = bytes(self.buffer[:length])
            msgid = (frame[7] | frame[8] << 8 | frame[9] << 16) if v2 else frame[5]
            extra = self.crc_extra.get(msgid)
            if extra is None:
                # Cannot check the CRC. Accept it only if the next frame starts right after it, so noise that looks
                # like a frame start never swallows the real frame behind it.
                if len(self.buffer) == length:
                    break               # decide when the next byte arrives
                if self.buffer[length] not in (0xFD, 0xFE):
                    self._skip()
                    continue
                frames.append((frame, msgid, False))
                del self.buffer[:length]
                continue
            end = header + frame[1]
            crc = x25_crc(frame[1:end] + bytes([extra]))
            if frame[end] != (crc & 0xFF) or frame[end + 1] != (crc >> 8):
                self.crc_errors += 1
                self._skip()
                continue
            frames.append((frame, msgid, True))
            del self.buffer[:length]
        return frames

    def _skip(self) -> None:
        """Drop one byte (a false start byte) and count it as noise."""
        del self.buffer[:1]
        self.noise_bytes += 1


def frame_payload(frame: bytes) -> bytes:
    """Return the payload of a MAVLink 1 or 2 frame."""
    header = 10 if frame[0] == 0xFD else 6
    return frame[header:header + frame[1]]


def frame_source(frame: bytes) -> tuple[int, int]:
    """Return (system id, component id) of a frame."""
    return (frame[5], frame[6]) if frame[0] == 0xFD else (frame[3], frame[4])


def decode_adum_gps_pvt(payload: bytes) -> dict:
    """Decode ADUM_GPS_PVT (#13000), ADUM dialect v2 (59 bytes, last two = corr_age in 0.1 s, 0 = not available).
    Units as in u-blox NAV-PVT: degrees * 1e7, mm, mm/s. Shorter payloads (57-byte older senders, MAVLink 2 trimmed
    zeros) are zero-filled."""
    data = payload.ljust(59, b"\0")
    (time_usec, lat, lon, alt_msl, alt_ell, vel_n, vel_e, vel_d, heading, h_acc, v_acc, s_acc, pdop, fix,
     sats, flags, corr_age) = struct.unpack("<QiiiiiiiiIIIHBBBH", data[:59])
    return {"lat": lat / 1e7, "lon": lon / 1e7, "alt_msl_m": alt_msl / 1000, "fix": fix, "sats": sats,
            "h_acc_m": h_acc / 1000, "v_acc_m": v_acc / 1000, "speed_mps": (vel_n ** 2 + vel_e ** 2) ** 0.5 / 1000,
            "flags": flags, "time_usec": time_usec, "corr_age_s": corr_age / 10 if corr_age else None}


def summarize(msg, frame: bytes) -> str:
    """One short line about the content of a decoded message, for the monitor table."""
    name = msg.get_type()
    try:
        if name == "HEARTBEAT":
            if frame_source(frame)[1] == DB_COMPID:
                return "DroneBridge unit"
            armed = "ARMED" if msg.base_mode & 0x80 else "disarmed"
            return f"type {msg.type} autopilot {msg.autopilot} {armed} mode {msg.custom_mode}"
        if name == "RADIO_STATUS":
            sign = lambda v: v - 256 if v > 127 else v
            return (f"rssi {msg.rssi} ({sign(msg.rssi)}) remote {msg.remrssi} ({sign(msg.remrssi)}) "
                    f"noise {msg.noise}/{msg.remnoise} rx errors {msg.rxerrors}")
        if name == "GPS_RTCM_DATA":
            source = "from DroneBridge ground unit" if frame_source(frame)[0] == RTCM_SYSID else ""
            return f"{msg.len} B, {'fragment ' + str((msg.flags >> 1) & 3) if msg.flags & 1 else 'whole'} {source}"
        if name == "GPS_RAW_INT":
            return f"fix {msg.fix_type} sats {msg.satellites_visible} eph {msg.eph} lat {msg.lat / 1e7:.7f} lon {msg.lon / 1e7:.7f}"
        if name == "ATTITUDE":
            to_deg = 57.29578
            return f"roll {msg.roll * to_deg:.1f} pitch {msg.pitch * to_deg:.1f} yaw {msg.yaw * to_deg:.1f}"
        if name == "SYS_STATUS":
            return f"battery {msg.voltage_battery / 1000:.2f} V  load {msg.load / 10:.0f} %"
        if name == "STATUSTEXT":
            return msg.text
        if name == "PARAM_VALUE":
            return f"{msg.param_id} = {describe_value(msg.param_id, value_from_wire(frame_payload(frame).ljust(4, b'\0')[:4], msg.param_type))}"
        if name == "GLOBAL_POSITION_INT":
            return f"lat {msg.lat / 1e7:.7f} lon {msg.lon / 1e7:.7f} rel alt {msg.relative_alt / 1000:.1f} m"
    except (AttributeError, struct.error, ValueError):
        return ""
    return ""


class Counter:
    """Count and rate of one message type from one sender."""

    def __init__(self):
        """Start empty."""
        self.count = 0
        self.bytes = 0
        self.times = collections.deque(maxlen=4000)
        self.last = 0.0
        self.summary = ""

    def add(self, now: float, size: int, summary: str) -> None:
        """Record one message."""
        self.count += 1
        self.bytes += size
        self.times.append((now, size))
        self.last = now
        if summary:
            self.summary = summary

    def rate(self, now: float, window: float = 5.0) -> tuple[float, float]:
        """Messages per second and bytes per second over the last window seconds."""
        recent = [(t, s) for t, s in self.times if now - t <= window]
        if not recent:
            return 0.0, 0.0
        span = min(window, max(1.0, now - self.times[0][0]))
        return len(recent) / span, sum(s for _, s in recent) / span


class Link:
    """Owns the serial port: a reader thread counts every frame; requests wait for matching replies."""

    def __init__(self, port: str, baud: int, sysid: int, tlog: str | None = None):
        """Open the port without toggling DTR/RTS (that would reset a board on its USB port)."""
        self.ser = open_quiet(port, baud, timeout=0.05)
        self.port_name, self.baud = port, baud
        self.sysid = sysid
        self.mav = mavlink.MAVLink(None, srcSystem=sysid, srcComponent=1)
        self.mav.robust_parsing = True
        crc_extra = {msgid: cls.crc_extra for msgid, cls in mavlink.mavlink_map.items()}
        crc_extra[ADUM_GPS_PVT_ID] = ADUM_GPS_PVT_CRC_EXTRA
        self.splitter = FrameSplitter(crc_extra)
        self.counters: dict[tuple, Counter] = collections.defaultdict(Counter)
        self.lock = threading.Lock()
        self.started = time.monotonic()
        self.total_bytes = 0
        self.byte_times = collections.deque(maxlen=20000)
        self.statustext = collections.deque(maxlen=20)
        self.waiters: list[tuple] = []
        self.stop = threading.Event()
        self.tlog = open(tlog, "ab") if tlog else None
        self.claimed = False
        self.heartbeat_thread = None
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def close(self) -> None:
        """Stop the threads and close the port and the recording."""
        self.stop.set()
        self.reader.join(timeout=1)
        if self.heartbeat_thread:
            self.heartbeat_thread.join(timeout=1.5)
        self.ser.close()
        if self.tlog:
            self.tlog.close()

    def _read_loop(self) -> None:
        """Read the port until stopped and hand every frame to _handle."""
        while not self.stop.is_set():
            try:
                data = self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError) as exc:
                with self.lock:
                    self.statustext.append(f"[serial error: {exc}]")
                time.sleep(0.5)
                continue
            if not data:
                continue
            now = time.monotonic()
            with self.lock:
                self.total_bytes += len(data)
                self.byte_times.append((now, len(data)))
                frames = self.splitter.feed(data)
            for frame, msgid, checked in frames:
                self._handle(now, frame, msgid, checked)

    def _handle(self, now: float, frame: bytes, msgid: int, checked: bool) -> None:
        """Count one frame, decode what can be decoded and wake up a waiting request."""
        if self.tlog:
            self.tlog.write(struct.pack(">Q", int(time.time() * 1e6)) + frame)
        src = frame_source(frame)
        msg = None
        if msgid == ADUM_GPS_PVT_ID and checked:
            pvt = decode_adum_gps_pvt(frame_payload(frame))
            name = "ADUM_GPS_PVT"
            summary = (f"fix {pvt['fix']} sats {pvt['sats']} hAcc {pvt['h_acc_m']:.3f} m "
                       f"lat {pvt['lat']:.7f} lon {pvt['lon']:.7f} {pvt['speed_mps']:.1f} m/s"
                       + (f" corr age {pvt['corr_age_s']:.1f} s" if pvt["corr_age_s"] is not None else ""))
        elif checked:
            try:
                msg = self.mav.decode(bytearray(frame))
                name, summary = msg.get_type(), summarize(msg, frame)
            except Exception:       # pymavlink raises several types for malformed payloads
                name, summary = f"#{msgid} (undecodable)", ""
        else:
            name, summary = f"#{msgid} (unknown id, CRC not checked)", ""
        with self.lock:
            self.counters[(name, src[0], src[1])].add(now, len(frame), summary)
            if name == "STATUSTEXT" and summary:
                self.statustext.append(f"{time.strftime('%H:%M:%S')} {src[0]}/{src[1]}: {summary}")
            for waiter in list(self.waiters):
                match, box = waiter
                if msg is not None and match(msg, frame):
                    box.put((msg, frame))

    def wait_for(self, match, send, timeout: float, retries: int = 2):
        """Send with send() and wait until a received message satisfies match(msg, frame); retry on timeout."""
        box: queue.Queue = queue.Queue()
        waiter = (match, box)
        with self.lock:
            self.waiters.append(waiter)
        try:
            for _ in range(retries + 1):
                send()
                try:
                    return box.get(timeout=timeout)
                except queue.Empty:
                    continue
            return None
        finally:
            with self.lock:
                self.waiters.remove(waiter)

    def write(self, msg) -> None:
        """Pack and send one MAVLink message."""
        self.ser.write(msg.pack(self.mav))

    def claim(self) -> None:
        """Make the connected unit use our system id (see the module docstring) and keep it that way."""
        if self.claimed:
            return
        self.claimed = True
        self._send_heartbeat()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self.heartbeat_thread.start()
        time.sleep(0.3)     # the unit adopts the id when it parses the heartbeat

    def _send_heartbeat(self) -> None:
        """A disarmed, standby flight-controller heartbeat; the unit adopts its system id."""
        self.write(mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_GENERIC, mavlink.MAV_AUTOPILOT_GENERIC,
                                                     0, 0, mavlink.MAV_STATE_STANDBY, 3))

    def _heartbeat_loop(self) -> None:
        """Repeat the heartbeat every second while connected."""
        while not self.stop.wait(1.0):
            try:
                self._send_heartbeat()
            except (serial.SerialException, OSError):
                pass

    def _from_unit(self, msg, frame) -> bool:
        """True for messages from the claimed unit."""
        return frame_source(frame) == (self.sysid, DB_COMPID)

    def get_param(self, mav_name: str) -> tuple[int | float, int] | None:
        """Read one setting by MAVLink name; returns (value, MAVLink type) or None if the unit did not answer."""
        self.claim()
        match = lambda m, f: m.get_type() == "PARAM_VALUE" and self._from_unit(m, f) and m.param_id == mav_name
        send = lambda: self.write(mavlink.MAVLink_param_request_read_message(
            self.sysid, DB_COMPID, mav_name.encode(), -1))
        reply = self.wait_for(match, send, timeout=1.0)
        if reply is None:
            return None
        msg, frame = reply
        return value_from_wire(frame_payload(frame).ljust(4, b"\0")[:4], msg.param_type), msg.param_type

    def list_params(self) -> dict[str, tuple]:
        """Read all settings the unit reports; missing ones are asked for one by one."""
        self.claim()
        found: dict[str, tuple] = {}
        box: queue.Queue = queue.Queue()
        match = lambda m, f: m.get_type() == "PARAM_VALUE" and self._from_unit(m, f)
        waiter = (match, box)
        with self.lock:
            self.waiters.append(waiter)
        try:
            self.write(mavlink.MAVLink_param_request_list_message(self.sysid, DB_COMPID))
            deadline = time.monotonic() + 4.0
            expected = None
            while time.monotonic() < deadline:
                try:
                    msg, frame = box.get(timeout=0.6)
                except queue.Empty:
                    if found:
                        break
                    continue
                expected = msg.param_count
                found[msg.param_id] = (value_from_wire(frame_payload(frame).ljust(4, b"\0")[:4], msg.param_type),
                                       msg.param_type)
                if expected and len(found) >= expected:
                    break
        finally:
            with self.lock:
                self.waiters.remove(waiter)
        if not found:
            return found        # nobody answered: do not ask 30 times more
        for p in PARAMS:
            if p[1] not in found and (expected is None or len(found) < expected):
                got = self.get_param(p[1])
                if got is not None:
                    found[p[1]] = got
        return found

    def set_param(self, param: tuple, value: int) -> int | float | None:
        """Write one setting; returns the value the unit reports back, or None if it rejected the value."""
        self.claim()
        web, mav_name, kind = param[0], param[1], param[2]
        raw = value_to_wire(kind, value)
        as_float = struct.unpack("<f", raw)[0]
        if struct.pack("<f", as_float) != raw:
            raise ConsoleError("this value cannot be sent bit for bit as a MAVLink float")
        match = lambda m, f: m.get_type() == "PARAM_VALUE" and self._from_unit(m, f) and m.param_id == mav_name
        send = lambda: self.write(mavlink.MAVLink_param_set_message(
            self.sysid, DB_COMPID, mav_name.encode(), as_float, MAV_TYPE_OF[kind]))
        reply = self.wait_for(match, send, timeout=1.0, retries=1)
        if reply is None:
            return None
        msg, frame = reply
        return value_from_wire(frame_payload(frame).ljust(4, b"\0")[:4], msg.param_type)

    def snapshot(self) -> dict:
        """Everything the monitor shows, as plain data (used by the text table and the GUI)."""
        now = time.monotonic()
        with self.lock:
            recent = [(t, n) for t, n in self.byte_times if now - t <= 5.0]
            span = min(5.0, max(1.0, now - self.started))
            rows = []
            for (name, sysid, compid), c in self.counters.items():
                rate, brate = c.rate(now)
                rows.append({"name": name, "sysid": sysid, "compid": compid, "rate": round(rate, 2),
                             "byte_rate": round(brate), "count": c.count, "ago": round(now - c.last, 1),
                             "summary": c.summary, "dronebridge": compid == DB_COMPID})
            rows.sort(key=lambda r: (-r["rate"], r["name"]))
            return {"port": self.port_name, "baud": self.baud, "uptime": round(now - self.started),
                    "claimed": self.claimed, "sysid": self.sysid, "total_bytes": self.total_bytes,
                    "byte_rate": round(sum(n for _, n in recent) / span), "crc_errors": self.splitter.crc_errors,
                    "noise_bytes": self.splitter.noise_bytes, "rows": rows, "texts": list(self.statustext)}

    def table(self) -> str:
        """The monitor view as text."""
        s = self.snapshot()
        up = s["uptime"]
        lines = [f"DroneBridge console  {s['port']} @ {s['baud']}   up {up // 60:02d}:{up % 60:02d}   "
                 f"{'id ' + str(s['sysid']) + ' claimed' if s['claimed'] else 'listening only'}",
                 f"bytes in {s['total_bytes']}  ({s['byte_rate']} B/s)   CRC errors {s['crc_errors']}   "
                 f"noise bytes {s['noise_bytes']}",
                 "",
                 f"{'message':<34} {'from':>8} {'per s':>6} {'B/s':>6} {'count':>7} {'ago':>6}  content"]
        for r in s["rows"]:
            label = r["name"] + ("  [DroneBridge]" if r["dronebridge"] and r["name"] != "HEARTBEAT" else "")
            lines.append(f"{label[:34]:<34} {str(r['sysid']) + '/' + str(r['compid']):>8} {r['rate']:6.1f} "
                         f"{r['byte_rate']:6.0f} {r['count']:7d} {r['ago']:5.1f}s  {r['summary'][:70]}")
        if not s["rows"]:
            lines.append("(nothing received yet: check wiring (adapter RX to ESP TX), baud rate and that the unit runs)")
        if s["texts"]:
            lines += ["", "status texts:"] + ["  " + t for t in s["texts"][-5:]]
        return "\n".join(lines)


def print_params(link: Link) -> None:
    """Print every setting of the connected unit with its web name and meaning."""
    found = link.list_params()
    if not found:
        raise ConsoleError(no_answer_help())
    print(f"{'web name':<17} {'MAVLink name':<18} value")
    for p in PARAMS:
        if p[1] in found:
            print(f"{p[0]:<17} {p[1]:<18} {describe_value(p[1], found[p[1]][0])}")
    for name, (value, _) in sorted(found.items()):
        if name not in BY_MAV:
            print(f"{'':<17} {name:<18} {value}")
    print("\nText settings (SSID, passwords, ESP-NOW secret, IP addresses) are not available over MAVLink; "
          "use the web page or the management console.")


def no_answer_help() -> str:
    """Explain why a unit may not answer setting requests."""
    return ("The unit did not answer. Check: it runs in MAVLink serial mode (proto 4; RTCM mode 6 does not read "
            "MAVLink), adapter TX goes to the ESP RX pin, the baud rate matches, and nothing else (flight "
            "controller) drives the ESP RX pin at the same time.")


def do_get(link: Link, name: str) -> None:
    """Print one setting."""
    param = find_param(name)
    mav_name = param[1] if param else name.upper()
    got = link.get_param(mav_name)
    if got is None:
        raise ConsoleError(f"{mav_name}: no answer. " + no_answer_help())
    print(f"{param[0] if param else mav_name} = {describe_value(mav_name, got[0])}")


def check_setting(name: str, text: str) -> tuple[tuple, int]:
    """Find a setting and check a new value against its range and allowed values; returns (param, value)."""
    param = find_param(name)
    if not param:
        raise ConsoleError(f"unknown setting '{name}'. Run 'params' to see all names. Text settings can only be "
                           "changed on the web page or the management console.")
    value = parse_int(str(text))
    if not param[3] <= value <= param[4]:
        raise ConsoleError(f"{param[0]} must be {param[3]} to {param[4]}")
    if param[5] and param[5] is not BOOL and value not in param[5]:
        raise ConsoleError(f"{param[0]} must be one of " + ", ".join(f"{k} ({v})" for k, v in param[5].items()))
    return param, value


def apply_setting(link: Link, param: tuple, value: int) -> str:
    """Write a checked setting over MAVLink and return what happened, in words. Raises ConsoleError on failure."""
    before = link.get_param(param[1])
    stored = link.set_param(param, value)
    if stored is None:
        raise ConsoleError(f"{param[0]}: the unit did not confirm. It rejects values it does not allow "
                           "(for example a pin it cannot use) without an answer. " +
                           ("" if before is not None else no_answer_help()))
    old = f" (was {describe_value(param[1], before[0])})" if before is not None else ""
    if stored != value:
        raise ConsoleError(f"the unit stored {stored}, not {value}")
    when = "now" if param[0] in APPLIES_AT_ONCE else "after a reboot (power cycle)"
    return (f"{param[0]} = {describe_value(param[1], stored)}{old}. Saved to flash, takes effect {when}. "
            "Wait 2 s before you power it off: the unit confirms before it finishes writing the flash.")


def do_set(link: Link, name: str, text: str, assume_yes: bool) -> None:
    """Write one setting after checking its range, and report what the unit stored."""
    param, value = check_setting(name, text)
    if param[0] in RISKY and not assume_yes:
        print(f"Changing {param[0]} can cut you off from this unit or break the radio link after the reboot.")
        if input("Continue? [y/N] ").strip().lower() not in ("y", "yes"):
            print("Not changed.")
            return
    print(apply_setting(link, param, value))


def run_monitor(link: Link, duration: float | None, plain: bool) -> None:
    """Show the live table until Ctrl-C (or for duration seconds)."""
    end = time.monotonic() + duration if duration else None
    try:
        while end is None or time.monotonic() < end:
            text = link.table()
            if plain:
                print(text + "\n")
                time.sleep(5)
            else:
                sys.stdout.write("\x1b[H\x1b[2J" + text + "\n\n(Ctrl-C to stop)\n")
                sys.stdout.flush()
                time.sleep(1)
    except KeyboardInterrupt:
        print()


SHELL_HELP = """commands:
  stats              traffic table once          watch [seconds]   live traffic table (Ctrl-C ends)
  params             all settings                get NAME          one setting
  set NAME VALUE     change a setting            names             all setting names
  texts              recent STATUSTEXT messages  quit"""


def run_shell(link: Link) -> None:
    """Prompt for commands while the reader keeps counting traffic."""
    print(f"DroneBridge console on {link.port_name} @ {link.baud}. Type 'help'.")
    while True:
        try:
            line = input("db> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if not line:
            continue
        cmd, *args = line.split()
        try:
            if cmd in ("quit", "exit", "q"):
                return
            if cmd == "help":
                print(SHELL_HELP)
            elif cmd == "stats":
                print(link.table())
            elif cmd == "watch":
                run_monitor(link, float(args[0]) if args else None, plain=False)
            elif cmd == "params":
                print_params(link)
            elif cmd == "get" and len(args) == 1:
                do_get(link, args[0])
            elif cmd == "set" and len(args) == 2:
                do_set(link, args[0], args[1], assume_yes=False)
            elif cmd == "names":
                for p in PARAMS:
                    print(f"  {p[0]:<17} {p[1]:<18} {p[3]}..{p[4]}" + (f"  {p[5]}" if p[5] else ""))
            elif cmd == "texts":
                with link.lock:
                    print("\n".join(link.statustext) or "(none)")
            else:
                print("unknown command or wrong arguments. " + SHELL_HELP)
        except ConsoleError as exc:
            print(f"error: {exc}")


def run_log(port: str, baud: int, reset: bool, grep: str | None) -> None:
    """Print a unit's text log (USB console) with the arrival time; errors and warnings are marked."""
    ser = open_quiet(port, baud, timeout=0.2)
    if reset:
        ser.rts = True
        time.sleep(0.1)
        ser.rts = False
    color = sys.stdout.isatty()
    pending = b""
    try:
        while True:
            pending += ser.read(max(1, ser.in_waiting))
            while b"\n" in pending:
                raw, pending = pending.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if grep and grep.lower() not in line.lower():
                    continue
                stamp = time.strftime("%H:%M:%S")
                if color and (line.startswith("E (") or "Guru" in line or "panic" in line):
                    line = f"\x1b[31m{line}\x1b[0m"
                elif color and line.startswith("W ("):
                    line = f"\x1b[33m{line}\x1b[0m"
                print(f"{stamp} {line}")
    except KeyboardInterrupt:
        print()
    finally:
        ser.close()


def mgmt_request(ser, command: str, params: dict | None, sequence: int, timeout: float = 5.0) -> dict:
    """Send one management console request (one 'DBCTL {json}' line) and return the matching reply."""
    request = {"id": sequence, "cmd": command}
    if params is not None:
        request["params"] = params
    ser.write(b"DBCTL " + json.dumps(request, separators=(",", ":")).encode() + b"\n")
    buffer = b""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        buffer += ser.read(max(1, ser.in_waiting))
        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)
            marker = line.find(b"DBCTL ")
            if marker < 0:
                continue
            try:
                reply = json.loads(line[marker + 6:])
            except ValueError:
                continue
            if isinstance(reply, dict) and reply.get("id") == sequence:
                if reply.get("ok") is not True:
                    raise ConsoleError(f"the unit refused: {reply.get('error', 'no reason given')}")
                return reply
    raise ConsoleError("no answer from the management console. It must be enabled (mgmt_mode 1 = USB, "
                       "2 = UART) and this must be its port; close other programs using the port.")


STAGE_LABELS = [
    ("serial_rx", "serial port in"), ("serial_error", "serial port errors"),
    ("mav_valid", "MAVLink from serial"), ("mav_unknown", "other MAVLink from serial"),
    ("mav_invalid", "bad MAVLink from serial"),
    # Valid = unsigned, CRC good, payload 1..59 bytes. Firmware before the radio_pvt_* counters counted PVT from the
    # radio in pvt_13000_* too; now pvt_13000_* is the serial port only.
    ("pvt_13000_seen", "ADUM_GPS_PVT from serial"), ("pvt_13000_valid", "ADUM_GPS_PVT from serial, valid"),
    ("rtcm_input", "RTCM bytes in"), ("rtcm_valid", "RTCM frames valid"), ("rtcm_skipped", "RTCM junk skipped"),
    ("radio_queued", "radio: queued"), ("radio_queue_drop", "radio: queue full, dropped"),
    ("radio_submitted", "radio: sent"), ("radio_submit_fail", "radio: send refused"),
    ("radio_tx_callback_ok", "radio: send done"), ("radio_tx_callback_fail", "radio: send failed"),
    ("radio_callback_timeout", "radio: send done never came"),
    ("task_start_fail", "tasks that failed to start (must be 0)"),
    ("radio_rx_accepted", "radio: received"), ("radio_rx_rejected", "radio: rejected"),
    ("radio_rx_queue_drop", "radio: received but dropped (queue full)"),
    ("radio_mav_valid", "MAVLink from radio"), ("radio_mav_unknown", "other MAVLink from radio"),
    ("radio_mav_invalid", "bad MAVLink from radio"),
    ("radio_pvt_13000_seen", "ADUM_GPS_PVT from radio"), ("radio_pvt_13000_valid", "ADUM_GPS_PVT from radio, valid"),
    ("rtcm_output", "RTK output written"), ("rtcm_output_drop", "RTK output dropped"),
]
MODE_NAMES = PARAMS[0][5]


def format_status(reply: dict, previous: dict | None, seconds: float) -> str:
    """Render a management 'status' reply as a table; with a previous reply, also show per-second rates."""
    up = int(reply.get("uptime_ms", 0) / 1000)
    lines = [f"{MODE_NAMES.get(reply.get('radio_mode'), reply.get('radio_mode'))}  channel {reply.get('channel')}  "
             f"up {up // 3600}:{up // 60 % 60:02d}:{up % 60:02d}  free heap {reply.get('free_heap')}  "
             f"RTK GPS output {'active' if reply.get('rtcm_uart_active') else 'not active (normal on a GND)'}",
             f"last start: {reply.get('reset_reason', '?')}  lowest free heap {reply.get('min_free_heap', '?')}  "
             f"largest free block {reply.get('largest_free_block', '?')}  "
             f"stack never used: radio {reply.get('stack_free_radio', '?')} control {reply.get('stack_free_control', '?')}  "
             f"queue peaks: send {reply.get('send_queue_peak', '?')}/{reply.get('send_queue_size', '?')} "
             f"receive {reply.get('rx_queue_peak', '?')}/{reply.get('rx_queue_size', '?')}",
             "",
             f"{'stage':<28} {'count':>9} {'per s':>7} {'bytes':>11} {'B/s':>8} {'last':>8}"]
    stages = reply.get("stages", {})
    before = (previous or {}).get("stages", {})
    for key, label in STAGE_LABELS:
        s = stages.get(key)
        if not s:
            continue
        if not s.get("count") and key not in ("rtcm_input", "radio_submitted", "radio_rx_accepted"):
            continue
        b = before.get(key, {})
        rate = (s["count"] - b.get("count", s["count"])) / seconds if previous else 0.0
        brate = (s["bytes"] - b.get("bytes", s["bytes"])) / seconds if previous else 0.0
        age = s.get("age_ms")
        last = "never" if age is None else (f"{age / 1000:.1f}s" if age < 100000 else f"{age // 60000}min")
        bad = key.endswith(("drop", "fail", "error", "invalid", "rejected", "skipped")) and rate > 0
        mark = " <-" if bad else ""
        lines.append(f"{label:<28} {s['count']:>9} {rate:>7.1f} {s['bytes']:>11} {brate:>8.0f} {last:>8}{mark}")
    types = reply.get("rtcm_types") or []
    if types:
        lines += ["", f"{'RTCM type':<10} {'count':>8} {'last B':>7} {'min-max B':>11} {'last':>8}"]
        for t in types:
            lines.append(f"{t['type']:<10} {t['count']:>8} {t['last_bytes']:>7} "
                         f"{str(t['min_bytes']) + '-' + str(t['max_bytes']):>11} {t['age_ms'] / 1000:>7.1f}s")
    lines += ["", "Counters are what this unit itself saw; 'radio: send done' is not proof the far unit got it."]
    return "\n".join(lines)


def run_mgmt(port: str, baud: int, args: list[str]) -> None:
    """Management console commands: status, watch, config, set key=value..., save, reboot, hello."""
    if not args:
        raise ConsoleError("mgmt needs a command: status, watch, config, set key=value ..., save, reboot, hello")
    ser = open_quiet(port, baud, timeout=0.2)
    try:
        cmd = args[0]
        if cmd == "hello" or (cmd == "status" and "--json" in args):
            print(json.dumps(mgmt_request(ser, cmd, None, 1), indent=2))
        elif cmd == "status":
            print(format_status(mgmt_request(ser, "status", None, 1), None, 1.0))
        elif cmd == "watch":
            interval = float(args[1]) if len(args) > 1 else 1.0
            previous, sequence, last = None, 1, time.monotonic()
            try:
                while True:
                    reply = mgmt_request(ser, "status", None, sequence)
                    now = time.monotonic()
                    sys.stdout.write("\x1b[H\x1b[2J" + format_status(reply, previous, max(0.1, now - last)) +
                                     "\n\n(Ctrl-C to stop)\n")
                    sys.stdout.flush()
                    previous, last, sequence = reply, now, sequence + 1
                    time.sleep(interval)
            except KeyboardInterrupt:
                print()
        elif cmd == "config":
            reply = mgmt_request(ser, "config_get", None, 1)
            for key, value in sorted(reply.get("config", {}).items()):
                print(f"  {key:<17} {describe_value(key, value) if isinstance(value, int) else value}")
            if reply.get("pending"):
                print("Staged changes waiting: run 'mgmt save' and 'mgmt reboot'.")
        elif cmd == "set":
            changes = {}
            for item in args[1:]:
                if "=" not in item:
                    raise ConsoleError(f"'{item}' should look like name=value")
                key, text = item.split("=", 1)
                try:
                    changes[key] = parse_int(text)
                except ConsoleError:
                    changes[key] = text        # text settings (ssid, ap_ip, ...)
            mgmt_request(ser, "config_set", changes, 1)
            print("Checked and staged. Run 'mgmt save', then 'mgmt reboot' to apply.")
        elif cmd == "save":
            mgmt_request(ser, "config_save", None, 1)
            print("Saved. Run 'mgmt reboot' to apply.")
        elif cmd == "reboot":
            mgmt_request(ser, "reboot", None, 1)
            print("Rebooting.")
        else:
            raise ConsoleError(f"unknown mgmt command '{cmd}'")
    finally:
        ser.close()


def open_quiet(port: str, baud: int, timeout: float = 0.1):
    """Open a serial port exclusively and without toggling DTR/RTS on purpose.

    Exclusive: macOS and Linux let two programs open the same port, and then each one gets only part of the bytes.
    A second DroneBridge tool (or esptool) on the same port now fails with 'port busy' instead.
    """
    ser = serial.Serial(port=None, baudrate=baud, timeout=timeout, write_timeout=2, exclusive=True)
    ser.dtr = False
    ser.rts = False
    ser.port = port
    try:
        ser.open()
    except serial.SerialException as exc:
        if "exclusively lock" in str(exc):
            raise ConsoleError(f"{port} is in use by another program (another console window, dbflash, esptool or "
                               "idf.py monitor). Close that first.") from None
        raise
    return ser


class UsbConsole:
    """A unit's USB console port: collects the text log and carries management console requests.

    One reader thread owns the port. Lines with a 'DBCTL ' reply go to the waiting request, all other lines go to the
    log. After a reset the USB port disappears for a moment; the reader opens it again by itself.
    """

    def __init__(self, port: str, baud: int = 115200):
        """Open the port and start reading."""
        self.port_name, self.baud = port, baud
        self.ser = open_quiet(port, baud)
        self._flush_device_line()
        self.log = collections.deque(maxlen=5000)       # (index, wall time, text)
        self.next_index = 0
        self.replies: dict[int, dict] = {}
        self.cond = threading.Condition()
        self.sequence = 0
        self.connected = True
        self.stop = threading.Event()
        self.write_lock = threading.Lock()
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _flush_device_line(self) -> None:
        """End any half line in the unit's console input, so the first request starts on a fresh line."""
        try:
            self.ser.write(b"\n")
        except (serial.SerialException, OSError):
            pass

    def close(self) -> None:
        """Stop reading and close the port."""
        self.stop.set()
        self.reader.join(timeout=1)
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass

    def _add(self, text: str) -> None:
        """Append one log line."""
        with self.cond:
            self.log.append((self.next_index, time.strftime("%H:%M:%S"), text))
            self.next_index += 1

    def _read_loop(self) -> None:
        """Read lines until stopped; reopen the port after it vanished (board reset)."""
        pending = b""
        while not self.stop.is_set():
            try:
                if not self.connected:
                    self.ser = open_quiet(self.port_name, self.baud)
                    self._flush_device_line()
                    self.connected = True
                    self._add("[port open again]")
                data = self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError, ConsoleError):
                if self.connected:
                    self._add("[port lost: the board resets or the cable is out; waiting for it]")
                self.connected = False
                try:
                    self.ser.close()
                except (serial.SerialException, OSError):
                    pass
                time.sleep(0.5)
                continue
            pending += data
            while b"\n" in pending:
                raw, pending = pending.split(b"\n", 1)
                marker = raw.find(b"DBCTL ")
                if marker >= 0:
                    try:
                        reply = json.loads(raw[marker + 6:])
                    except ValueError:
                        reply = None
                    if isinstance(reply, dict) and isinstance(reply.get("id"), (int, float)):
                        with self.cond:
                            self.replies[int(reply["id"])] = reply
                            self.cond.notify_all()
                        continue
                self._add(raw.decode("utf-8", "replace").rstrip("\r"))

    def lines_since(self, index: int) -> tuple[list, int]:
        """Log lines with an index of at least index, and the index of the next line."""
        with self.cond:
            return [line for line in self.log if line[0] >= index], self.next_index

    def ask(self, command: str, params: dict | None = None, attempts: int = 4, timeout: float = 2.0) -> dict:
        """request() with retries: a board that restarted when its port was opened needs a few seconds."""
        for attempt in range(attempts):
            try:
                return self.request(command, params, timeout)
            except ConsoleError:
                if attempt == attempts - 1:
                    raise
        raise ConsoleError("no answer")

    def request(self, command: str, params: dict | None = None, timeout: float = 4.0) -> dict:
        """Send one management request and return its reply; ConsoleError if refused or unanswered."""
        with self.cond:
            self.sequence += 1
            sequence = self.sequence
        request = {"id": sequence, "cmd": command}
        if params is not None:
            request["params"] = params
        line = b"DBCTL " + json.dumps(request, separators=(",", ":")).encode() + b"\n"
        deadline = time.monotonic() + timeout
        while True:     # the port vanishes for a moment when the board restarts; wait for it to come back
            if self.connected:
                try:
                    with self.write_lock:
                        self.ser.write(line)
                    break
                except (serial.SerialException, OSError):
                    pass
            if time.monotonic() >= deadline:
                raise ConsoleError("the unit's USB port is gone (board restarting or cable out)")
            time.sleep(0.1)
        with self.cond:
            while sequence not in self.replies:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise ConsoleError("no answer from the management console. It must be on (mgmt_mode 1 = USB) "
                                       "and this must be the unit's USB port.")
                self.cond.wait(left)
            reply = self.replies.pop(sequence)
        if reply.get("ok") is not True:
            raise ConsoleError(f"the unit refused: {reply.get('error', 'no reason given')}")
        return reply


def param_meta() -> list[dict]:
    """The setting table for the desktop GUI."""
    return [{"web": p[0], "mav": p[1], "kind": p[2], "min": p[3], "max": p[4],
             "names": {str(k): v for k, v in p[5].items()} if p[5] else None,
             "risky": p[0] in RISKY, "now": p[0] in APPLIES_AT_ONCE} for p in PARAMS]


class Session:
    """State behind the desktop GUI: at most one MAVLink UART connection and one USB console connection."""

    def __init__(self, sysid: int):
        """No connections yet."""
        self.sysid = sysid
        self.uart: Link | None = None
        self.usb: UsbConsole | None = None
        self.lock = threading.Lock()

    def ports(self) -> list[dict]:
        """Serial ports of this computer, USB adapters first."""
        from serial.tools import list_ports
        found = []
        for p in list_ports.comports():
            if p.vid is None:       # Bluetooth headsets, debug console: not a USB serial port
                continue
            found.append({"device": p.device, "description": p.description or "", "vid": p.vid})
        found.sort(key=lambda p: (p["vid"] is None, p["device"]))
        return found

    def connect(self, kind: str, port: str, baud: int) -> dict:
        """Open a UART (MAVLink) or USB (log and management) connection, closing the previous one of that kind."""
        self.disconnect(kind)
        with self.lock:
            if kind == "uart":
                self.uart = Link(port, baud, self.sysid)
            elif kind == "usb":
                self.usb = UsbConsole(port, baud)
            else:
                raise ConsoleError("kind must be uart or usb")
        return self.state()

    def disconnect(self, kind: str) -> dict:
        """Close one connection."""
        with self.lock:
            old = self.uart if kind == "uart" else self.usb
            if kind == "uart":
                self.uart = None
            else:
                self.usb = None
        if old:
            old.close()
        return self.state()

    def state(self) -> dict:
        """Which connections are open."""
        return {"uart": {"port": self.uart.port_name, "baud": self.uart.baud} if self.uart else None,
                "usb": {"port": self.usb.port_name, "baud": self.usb.baud,
                        "connected": self.usb.connected} if self.usb else None}

    def need_uart(self) -> Link:
        """The UART connection, or a clear error."""
        if not self.uart:
            raise ConsoleError("connect the unit's MAVLink UART first (Connections, UART)")
        return self.uart

    def need_usb(self) -> UsbConsole:
        """The USB connection, or a clear error."""
        if not self.usb:
            raise ConsoleError("connect the unit's USB port first (Connections, USB)")
        return self.usb

    def read_settings(self, source: str) -> dict:
        """Current settings from the unit, over MAVLink ('uart') or the management console ('usb')."""
        if source == "uart":
            found = self.need_uart().list_params()
            if not found:
                raise ConsoleError(no_answer_help())
            return {"source": "uart", "values": {BY_MAV[k][0]: v[0] for k, v in found.items() if k in BY_MAV}}
        reply = self.need_usb().request("config_get")
        return {"source": "usb", "values": reply.get("config", {}), "pending": reply.get("pending", False)}

    def write_setting(self, source: str, name: str, value) -> dict:
        """Change one setting; over USB text settings are allowed and the change is staged and saved."""
        if source == "uart":
            param, number = check_setting(name, value)
            return {"message": apply_setting(self.need_uart(), param, number)}
        param = find_param(name)
        if param:
            _, value = check_setting(name, value)
        usb = self.need_usb()
        usb.request("config_set", {name: value})
        usb.request("config_save")
        return {"message": f"{name} saved. Reboot the unit to apply it.", "reboot": True}


def main(argv: list[str] | None = None) -> int:
    """Parse the command line and run the chosen command."""
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["gui"]:
        import dbconsole_gui
        return dbconsole_gui.main(argv[1:])
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter,
                                     epilog=__doc__.split("\n\n", 1)[1])
    parser.add_argument("port", help="serial port, e.g. /dev/cu.usbserial-1130 or COM5")
    parser.add_argument("command", nargs="?", default="monitor",
                        choices=["monitor", "params", "get", "set", "shell", "log", "mgmt"])
    parser.add_argument("args", nargs="*", help="NAME [VALUE] for get/set, a command for mgmt")
    parser.add_argument("--baud", type=int, default=115200, help="baud rate of the port (default 115200)")
    parser.add_argument("--sysid", type=int, default=77, help="MAVLink system id the tool claims (default 77)")
    parser.add_argument("--yes", action="store_true", help="do not ask before risky changes")
    parser.add_argument("--tlog", help="also record every MAVLink frame to this .tlog file (Mission Planner format)")
    parser.add_argument("--plain", action="store_true", help="monitor: print a table every 5 s instead of redrawing")
    parser.add_argument("--duration", type=float, help="monitor: stop after this many seconds")
    parser.add_argument("--reset", action="store_true", help="log: reset the board first to see the boot log")
    parser.add_argument("--grep", help="log: only lines containing this text")
    args = parser.parse_args(argv)
    if serial is None:
        print("Install pyserial: pip install pyserial", file=sys.stderr)
        return 2
    try:
        if args.command == "log":
            run_log(args.port, args.baud, args.reset, args.grep)
            return 0
        if args.command == "mgmt":
            run_mgmt(args.port, args.baud, args.args)
            return 0
        if mavlink is None:
            print("Install pymavlink: pip install pymavlink", file=sys.stderr)
            return 2
        if not 1 <= args.sysid <= 254 or args.sysid in (RTCM_SYSID,):
            raise ConsoleError("--sysid must be 1..254 and not 67")
        link = Link(args.port, args.baud, args.sysid, args.tlog)
        try:
            if args.command == "monitor":
                run_monitor(link, args.duration, args.plain)
            elif args.command == "params":
                print_params(link)
            elif args.command == "get":
                if len(args.args) != 1:
                    raise ConsoleError("usage: get NAME")
                do_get(link, args.args[0])
            elif args.command == "set":
                if len(args.args) != 2:
                    raise ConsoleError("usage: set NAME VALUE")
                do_set(link, args.args[0], args.args[1], args.yes)
            elif args.command == "shell":
                run_shell(link)
        finally:
            link.close()
    except ConsoleError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except serial.SerialException as exc:
        print(f"error: cannot use {args.port}: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
