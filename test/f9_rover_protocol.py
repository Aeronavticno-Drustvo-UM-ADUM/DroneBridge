"""Bounded UBX/RTCM3 protocol core for a PC-side u-blox F9 rover emulator."""

from __future__ import annotations

import datetime as _datetime
import math
import struct

UBX_SYNC = b"\xb5\x62"
UBX_MAX_PAYLOAD = 8192
RTCM3_PREAMBLE = 0xD3
RTCM3_MAX_PAYLOAD = 1023
GPS_EPOCH = _datetime.datetime(1980, 1, 6, tzinfo=_datetime.timezone.utc)
GPS_UTC_OFFSET_SECONDS = 18  # Simulation assumption; adjustable on F9Rover construction.


def ubx_frame(msg_class: int, msg_id: int, payload: bytes = b"") -> bytes:
    """Build a UBX frame with a validated payload length and checksum."""
    if not 0 <= msg_class <= 255 or not 0 <= msg_id <= 255:
        raise ValueError("UBX class and id must be bytes")
    if len(payload) > UBX_MAX_PAYLOAD:
        raise ValueError("UBX payload exceeds the configured parser bound")
    body = bytes((msg_class, msg_id)) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for byte in body:
        a = (a + byte) & 0xFF
        b = (b + a) & 0xFF
    return UBX_SYNC + body + bytes((a, b))


class UbxParser:
    """Parse a byte stream into checksum-verified UBX frames with bounded buffering."""

    def __init__(self, max_payload: int = UBX_MAX_PAYLOAD):
        """Create a UBX parser whose accepted payload size is capped."""
        if not isinstance(max_payload, int) or not 0 <= max_payload <= 0xFFFF:
            raise ValueError("max_payload must be an integer from 0 to 65535")
        self.max_payload = max_payload
        self.buffer = bytearray()
        self.bad_crc = 0
        self.discarded_bytes = 0

    def _drain(self) -> list[tuple[int, int, bytes]]:
        """Extract all complete frames and discard malformed stream prefixes."""
        frames: list[tuple[int, int, bytes]] = []
        while True:
            start = self.buffer.find(UBX_SYNC)
            if start < 0:
                keep = 1 if self.buffer.endswith(UBX_SYNC[:1]) else 0
                self.discarded_bytes += len(self.buffer) - keep
                if keep:
                    self.buffer[:] = self.buffer[-1:]
                else:
                    self.buffer.clear()
                return frames
            if start:
                self.discarded_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < 6:
                return frames
            length = self.buffer[4] | (self.buffer[5] << 8)
            if length > self.max_payload:
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            frame_len = length + 8
            if len(self.buffer) < frame_len:
                return frames
            body = self.buffer[2:6 + length]
            a = b = 0
            for byte in body:
                a = (a + byte) & 0xFF
                b = (b + a) & 0xFF
            if self.buffer[6 + length] != a or self.buffer[7 + length] != b:
                self.bad_crc += 1
                self.discarded_bytes += 1
                del self.buffer[0]
                continue
            frames.append((self.buffer[2], self.buffer[3], bytes(self.buffer[6:6 + length])))
            del self.buffer[:frame_len]

    def feed(self, data: bytes) -> list[tuple[int, int, bytes]]:
        """Feed arbitrary bytes and return complete verified (class, id, payload) tuples."""
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise TypeError("data must be bytes-like")
        frames: list[tuple[int, int, bytes]] = []
        view = memoryview(data)
        # Small chunks keep temporary/parser storage bounded even for large serial reads.
        for offset in range(0, len(view), 1024):
            self.buffer.extend(view[offset:offset + 1024])
            frames.extend(self._drain())
        return frames


def crc24q(data: bytes) -> int:
    """Calculate the CRC-24Q checksum used by RTCM3."""
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


class _RtcmParser:
    """Extract valid RTCM3 frames while bounding its rolling input buffer."""

    def __init__(self):
        """Create an empty RTCM3 stream parser."""
        self.buffer = bytearray()
        self.valid = 0
        self.bad_crc = 0
        self.bytes_seen = 0

    def feed(self, data: bytes) -> list[bytes]:
        """Feed bytes and return RTCM3 frames whose CRC-24Q is valid."""
        self.bytes_seen += len(data)
        frames: list[bytes] = []
        view = memoryview(data)
        for offset in range(0, len(view), 512):
            self.buffer.extend(view[offset:offset + 512])
            while True:
                start = self.buffer.find(RTCM3_PREAMBLE)
                if start < 0:
                    self.buffer.clear()
                    break
                if start:
                    del self.buffer[:start]
                if len(self.buffer) < 3:
                    break
                if self.buffer[1] & 0xFC:
                    del self.buffer[0]
                    continue
                payload_len = ((self.buffer[1] & 3) << 8) | self.buffer[2]
                total_len = payload_len + 6
                if len(self.buffer) < total_len:
                    break
                frame = bytes(self.buffer[:total_len])
                if crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big"):
                    self.valid += 1
                    frames.append(frame)
                    del self.buffer[:total_len]
                else:
                    self.bad_crc += 1
                    del self.buffer[0]
        return frames


class F9Rover:
    """Emulate the INAV-facing UBX rover surface and track incoming RTCM3 corrections."""

    _VALSET_WIDTHS = {
        0x20910007: 1, 0x20910016: 1, 0x20910346: 1,
        0x2091002A: 1, 0x2091001B: 1, 0x20910043: 1,
        0x2091005C: 1, 0x209100BB: 1, 0x209100CA: 1,
        0x209100C0: 1, 0x209100AC: 1, 0x209100B1: 1,
        0x20110011: 1, 0x20110021: 1,
        0x10310020: 1, 0x10310005: 1, 0x10310021: 1,
        0x10310007: 1, 0x10310022: 1, 0x1031000D: 1,
        0x1031000F: 1, 0x10310024: 1, 0x10310012: 1,
        0x10310014: 1, 0x10310025: 1, 0x10310018: 1,
        0x30210001: 2, 0x30210002: 2,
    }
    _MESSAGE_KEYS = {0x07: 0x20910007, 0x35: 0x20910016, 0x43: 0x20910346}

    def __init__(self, lat_deg: float = 46.0, lon_deg: float = 14.0,
                 alt_msl_m: float = 300.0, north_mps: float = 0.0,
                 east_mps: float = 0.0, down_mps: float = 0.0,
                 rate_hz: float = 10.0, fix_mode: str = "3d",
                 correction_timeout_s: float = 3.0, satellites: int = 18,
                 geoid_separation_m: float = 45.0, fixed_delay_s: float = 5.0,
                 gps_utc_offset_s: int = GPS_UTC_OFFSET_SECONDS):
        """Create a simulated rover with validated position, motion, fix, and timing values."""
        vals = (lat_deg, lon_deg, alt_msl_m, north_mps, east_mps, down_mps,
                rate_hz, correction_timeout_s, geoid_separation_m, fixed_delay_s)
        if not isinstance(gps_utc_offset_s, int) or not 0 <= gps_utc_offset_s <= 60:
            raise ValueError("gps_utc_offset_s must be an integer from 0 to 60")
        if not all(math.isfinite(float(value)) for value in vals):
            raise ValueError("all numeric inputs must be finite")
        if not -90 <= lat_deg <= 90 or not -180 <= lon_deg <= 180:
            raise ValueError("latitude or longitude is out of range")
        if not 0.1 <= rate_hz <= 40 or correction_timeout_s <= 0 or fixed_delay_s < 0:
            raise ValueError("rate and correction timing are out of range")
        i32_mm_limit = 2_147_483.647
        if (abs(alt_msl_m) > i32_mm_limit or abs(alt_msl_m + geoid_separation_m) > i32_mm_limit
                or any(abs(speed) > i32_mm_limit for speed in (north_mps, east_mps, down_mps))
                or math.hypot(north_mps, east_mps) > i32_mm_limit):
            raise ValueError("altitude and velocity must fit signed millimeter UBX fields")
        if not isinstance(satellites, int) or not 0 <= satellites <= 64:
            raise ValueError("satellites must be an integer from 0 to 64")
        if fix_mode not in {"nofix", "3d", "float", "fixed", "auto"}:
            raise ValueError("fix_mode must be nofix, 3d, float, fixed, or auto")
        self.lat_deg, self.lon_deg, self.alt_msl_m = lat_deg, lon_deg, alt_msl_m
        self.north_mps, self.east_mps, self.down_mps = north_mps, east_mps, down_mps
        self.rate_hz, self.fix_mode = rate_hz, fix_mode
        self.correction_timeout_s = correction_timeout_s
        self.fixed_delay_s = fixed_delay_s
        self.satellites, self.geoid_separation_m = satellites, geoid_separation_m
        self.gps_utc_offset_s = gps_utc_offset_s
        self._utc_anchor_mono: float | None = None
        self._utc_anchor_time: _datetime.datetime | None = None
        self._ubx = UbxParser()
        self._rtcm = _RtcmParser()
        self._last_rtcm: float | None = None
        self._first_rtcm: float | None = None
        self._next_emit: float | None = None
        self._trajectory_start: float | None = None
        self._emit_pvt = True
        self._emit_sat = False
        self._emit_sig = True
        self._cfg = {key: 0 for key in self._VALSET_WIDTHS}
        self._cfg[0x20910007] = 1
        self._cfg[0x20910346] = 1
        self._cfg[0x30210001] = max(1, round(1000.0 / rate_hz))
        self._cfg[0x30210002] = 1
        self.stats = {"rtcm_valid": 0, "rtcm_bad_crc": 0, "rtcm_bytes": 0,
                      "ubx_bad_crc": 0, "config_accepted": 0, "config_rejected": 0}

    def _ack(self, msg_class: int, msg_id: int, accepted: bool) -> bytes:
        """Build a UBX ACK or NAK referring to the received command."""
        return ubx_frame(0x05, 0x01 if accepted else 0x00, bytes((msg_class, msg_id)))

    def _ver_payload(self) -> bytes:
        """Build MON-VER with realistic F9P firmware and constellation capability extensions."""
        sw = b"HPG 1.32 (c3ddbd)".ljust(30, b"\0")
        hw = b"00190000\0\0"
        ext = [b"FWVER=HPG 1.32".ljust(30, b"\0"),
               b"PROTVER=27.12".ljust(30, b"\0"),
               b"MOD=ZED-F9P".ljust(30, b"\0"),
               b"GPS;GAL;BDS;GLO".ljust(30, b"\0")]
        return sw + hw + b"".join(ext)

    def _gnss_payload(self) -> bytes:
        """Build INAV's MON-GNSS v0 layout: version, masks, concurrency, and reserved bytes."""
        # INAV's structure is version, supported, default, enabled, maxConcurrent, reserved[3].
        return bytes((0, 0x0F, 0x0D, 0x0D, 4, 0, 0, 0))

    def _fix(self, now: float) -> tuple[int, int]:
        """Return UBX fix type and carrier solution for the configured correction state."""
        mode = self.fix_mode
        if mode == "auto":
            recent = self._last_rtcm is not None and now - self._last_rtcm <= self.correction_timeout_s
            if not recent:
                mode = "3d"
            elif self._first_rtcm is not None and now - self._first_rtcm >= self.fixed_delay_s:
                mode = "fixed"
            else:
                mode = "float"
        if mode == "nofix":
            return 0, 0
        if mode == "float":
            return 3, 1
        if mode == "fixed":
            return 3, 2
        return 3, 0

    def _elapsed(self, now: float) -> float:
        """Return seconds since the first emitted position, clamped against backward time."""
        if self._trajectory_start is None:
            self._trajectory_start = now
        return max(0.0, now - self._trajectory_start)

    def _position(self, now: float) -> tuple[float, float]:
        """Integrate configured north/east velocity over elapsed simulated time."""
        elapsed = self._elapsed(now)
        latitude = self.lat_deg + (self.north_mps * elapsed / 111_320.0)
        cos_lat = max(1e-6, abs(math.cos(math.radians(self.lat_deg))))
        longitude = self.lon_deg + (self.east_mps * elapsed / (111_320.0 * cos_lat))
        return max(-90.0, min(90.0, latitude)), ((longitude + 180.0) % 360.0) - 180.0

    def _utc_time(self, now: float, utc_time: _datetime.datetime | None) -> _datetime.datetime:
        """Resolve supplied UTC or derive a stable UTC clock from the first monotonic sample."""
        if utc_time is not None:
            when = utc_time
            if when.tzinfo is None:
                when = when.replace(tzinfo=_datetime.timezone.utc)
            return when.astimezone(_datetime.timezone.utc)
        if self._utc_anchor_mono is None:
            self._utc_anchor_mono = now
            self._utc_anchor_time = _datetime.datetime.now(_datetime.timezone.utc)
        assert self._utc_anchor_time is not None
        return self._utc_anchor_time + _datetime.timedelta(seconds=max(0.0, now - self._utc_anchor_mono))

    def _gps_tow_ms(self, now: float, utc_time: _datetime.datetime | None) -> int:
        """Convert resolved UTC to GPS milliseconds of week using the configured leap offset."""
        gps_time = self._utc_time(now, utc_time) + _datetime.timedelta(seconds=self.gps_utc_offset_s)
        return int((gps_time - GPS_EPOCH).total_seconds() * 1000) % (604800 * 1000)

    def _nav_pvt(self, now: float, utc_time: _datetime.datetime | None) -> bytes:
        """Build a minimally valid 92-byte NAV-PVT message for the simulated rover state."""
        when = self._utc_time(now, utc_time)
        fix_type, carrier = self._fix(now)
        valid = 0x07
        flags = 0x01 if fix_type >= 2 else 0
        flags |= 0x02 if carrier else 0
        flags |= (carrier & 3) << 6
        flags2 = 0
        gspeed = math.hypot(self.north_mps, self.east_mps)
        heading = math.degrees(math.atan2(self.east_mps, self.north_mps)) % 360.0
        payload = bytearray(92)
        itow = self._gps_tow_ms(now, when)
        struct.pack_into("<I", payload, 0, itow)
        struct.pack_into("<HBBBBBB", payload, 4, when.year, when.month, when.day,
                         when.hour, when.minute, when.second, valid)
        struct.pack_into("<I", payload, 12, 50)  # tAcc ns
        struct.pack_into("<i", payload, 16, when.microsecond * 1000)
        struct.pack_into("<BBBB", payload, 20, fix_type, flags, flags2, 0)
        payload[23] = max(0, min(255, self.satellites if fix_type else 0))
        latitude, longitude = self._position(now)
        altitude_msl_mm = round((self.alt_msl_m - self.down_mps * self._elapsed(now)) * 1000)
        altitude_ellipsoid_mm = altitude_msl_mm + round(self.geoid_separation_m * 1000)
        altitude_msl_mm = max(-0x80000000, min(0x7FFFFFFF, altitude_msl_mm))
        altitude_ellipsoid_mm = max(-0x80000000, min(0x7FFFFFFF, altitude_ellipsoid_mm))
        struct.pack_into("<iiii", payload, 24, round(longitude * 1e7),
                         round(latitude * 1e7), altitude_ellipsoid_mm, altitude_msl_mm)
        h_acc_mm = 500 if carrier == 2 else 1000
        v_acc_mm = 1000 if carrier == 2 else 1500
        struct.pack_into("<II", payload, 40, h_acc_mm, v_acc_mm)
        struct.pack_into("<iii", payload, 48, round(self.north_mps * 1000),
                         round(self.east_mps * 1000), round(self.down_mps * 1000))
        struct.pack_into("<i", payload, 60, round(gspeed * 1000))
        struct.pack_into("<i", payload, 64, round(heading * 1e5))
        struct.pack_into("<II", payload, 68, 100, 1000)
        struct.pack_into("<H", payload, 76, 100)
        payload[78] = 0
        payload[79] = 0
        struct.pack_into("<II", payload, 80, 0, 0)
        struct.pack_into("<HH", payload, 84, 0, 0)
        return ubx_frame(0x01, 0x07, bytes(payload))

    def _nav_sat(self, now: float, utc_time: _datetime.datetime | None = None) -> bytes:
        """Build a compact NAV-SAT v1 response containing simulated satellites."""
        count = self.satellites
        p = bytearray(struct.pack("<IBBH", self._gps_tow_ms(now, utc_time), 1, count, 0))
        for i in range(count):
            gnss = (0, 2, 3, 6)[i % 4]
            sv = (i % 32) + 1
            p.extend(struct.pack("<BBBBhhI", gnss, sv, 30 + i % 25, 45 + i % 8,
                                 (i * 31) % 360, (i % 7) - 3, 0x00000003))
        return ubx_frame(0x01, 0x35, bytes(p))

    def _nav_sig(self, now: float, utc_time: _datetime.datetime | None = None) -> bytes:
        """Build a compact NAV-SIG v0 response with one signal record per satellite."""
        count = self.satellites
        p = bytearray(struct.pack("<IBBH", self._gps_tow_ms(now, utc_time), 0, count, 0))
        for i in range(count):
            p.extend(struct.pack("<BBBBhBBBBH4s", (0, 2, 3, 6)[i % 4], (i % 32) + 1,
                                 0, 0, (i % 7) - 3, 30 + i % 25, 5, 4, 1, 0x001D,
                                 b"\0" * 4))
        return ubx_frame(0x01, 0x43, bytes(p))

    def _set_valset(self, payload: bytes) -> bool:
        """Validate and apply supported RAM-only VALSET entries atomically."""
        if len(payload) < 4 or payload[0] not in (0, 1):
            return False
        layers = payload[1]
        header = 4
        if len(payload) < header or layers != 0x01 or payload[2] != 0 or payload[3] != 0:
            return False
        pos = header
        updates: dict[int, int] = {}
        while pos < len(payload):
            if len(payload) - pos < 5:
                return False
            key = int.from_bytes(payload[pos:pos + 4], "little")
            width = self._VALSET_WIDTHS.get(key)
            if width is None or len(payload) - pos < 4 + width:
                return False
            updates[key] = int.from_bytes(payload[pos + 4:pos + 4 + width], "little")
            pos += 4 + width
        if not updates:
            return False
        if any(key in (0x30210001, 0x30210002) and value == 0
               for key, value in updates.items()):
            return False
        candidate = dict(self._cfg)
        candidate.update(updates)
        if candidate[0x30210001] * candidate[0x30210002] <= 0:
            return False
        if not 0.1 <= 1000.0 / (candidate[0x30210001] * candidate[0x30210002]) <= 40:
            return False
        self._cfg.update(updates)
        self._apply_message_cfg()
        return True

    def _apply_message_cfg(self) -> None:
        """Update periodic NAV message output flags from UART1 VALSET keys."""
        self._emit_pvt = bool(self._cfg.get(0x20910007, 0))
        self._emit_sat = bool(self._cfg.get(0x20910016, 0))
        self._emit_sig = bool(self._cfg.get(0x20910346, 0))
        meas_ms = self._cfg.get(0x30210001, 0)
        nav_rate = self._cfg.get(0x30210002, 0)
        if meas_ms > 0 and nav_rate > 0:
            self.rate_hz = 1000.0 / (meas_ms * nav_rate)

    def _handle(self, msg_class: int, msg_id: int, payload: bytes, now: float,
                utc_time: _datetime.datetime | None) -> list[bytes]:
        """Respond to supported INAV polls and acknowledge supported configuration commands."""
        if (msg_class, msg_id) == (0x0A, 0x04) and not payload:
            return [ubx_frame(0x0A, 0x04, self._ver_payload())]
        if (msg_class, msg_id) == (0x0A, 0x28) and not payload:
            return [ubx_frame(0x0A, 0x28, self._gnss_payload())]
        if (msg_class, msg_id) == (0x0A, 0x38) and not payload:
            return [ubx_frame(0x0A, 0x38, bytes(24))]
        if msg_class == 0x01 and msg_id == 0x07 and not payload:
            return [self._nav_pvt(now, utc_time)]
        if msg_class == 0x01 and msg_id == 0x35 and not payload:
            return [self._nav_sat(now, utc_time)]
        if msg_class == 0x01 and msg_id == 0x43 and not payload:
            return [self._nav_sig(now, utc_time)]
        if msg_class != 0x06:
            return []
        accepted = False
        if msg_id == 0x8A:
            accepted = self._set_valset(payload)
        elif msg_id == 0x08 and len(payload) == 6:
            meas, nav, _ = struct.unpack("<HHH", payload)
            accepted = meas > 0 and nav > 0 and 0.1 <= 1000.0 / (meas * nav) <= 40
            if accepted:
                self._cfg[0x30210001] = meas
                self._cfg[0x30210002] = nav
                self.rate_hz = 1000.0 / (meas * nav)
        elif msg_id == 0x01 and len(payload) == 3:
            target_class, target_id, rate = payload
            key = self._MESSAGE_KEYS.get(target_id) if target_class == 0x01 else None
            accepted = key is not None
            if accepted:
                self._cfg[key] = rate
                self._apply_message_cfg()
        elif msg_id == 0x01 and len(payload) == 8:
            target_class, target_id = payload[:2]
            key = self._MESSAGE_KEYS.get(target_id) if target_class == 0x01 else None
            accepted = key is not None
            if accepted:
                self._cfg[key] = payload[3]
                self._apply_message_cfg()
        elif msg_id == 0x00 and len(payload) == 20:
            accepted = True  # CFG-PRT: accept UART port setup; model remains RAM-only.
        elif msg_id == 0x24 and len(payload) == 36:
            accepted = True  # CFG-NAV5: accepted legacy receiver navigation settings.
        elif msg_id == 0x16 and len(payload) == 8:
            accepted = True  # CFG-SBAS
        elif msg_id == 0x3E and len(payload) >= 4 and (len(payload) - 4) % 8 == 0:
            accepted = payload[0] == 0 and payload[3] == (len(payload) - 4) // 8
        if accepted:
            self.stats["config_accepted"] += 1
        else:
            self.stats["config_rejected"] += 1
        return [self._ack(msg_class, msg_id, accepted)]

    def feed_inav(self, data: bytes, now: float) -> list[bytes]:
        """Process bytes received from INAV and return UBX poll responses or ACK/NAK frames."""
        if not math.isfinite(now):
            raise ValueError("now must be finite monotonic seconds")
        frames = self._ubx.feed(data)
        self.stats["ubx_bad_crc"] = self._ubx.bad_crc
        replies: list[bytes] = []
        for msg_class, msg_id, payload in frames:
            replies.extend(self._handle(msg_class, msg_id, payload, now, None))
        return replies

    def feed_rtcm(self, data: bytes, now: float) -> None:
        """Validate incoming RTCM3 frames and update correction recency without estimating RTK."""
        if not math.isfinite(now):
            raise ValueError("now must be finite monotonic seconds")
        frames = self._rtcm.feed(data)
        self.stats["rtcm_bytes"] = self._rtcm.bytes_seen
        self.stats["rtcm_valid"] = self._rtcm.valid
        self.stats["rtcm_bad_crc"] = self._rtcm.bad_crc
        if frames:
            if self._last_rtcm is None or now - self._last_rtcm > self.correction_timeout_s:
                self._first_rtcm = now
            self._last_rtcm = now

    def poll(self, now: float, utc_time: _datetime.datetime | None = None) -> list[bytes]:
        """Produce due periodic NAV messages once per poll without replaying missed intervals."""
        if not math.isfinite(now):
            raise ValueError("now must be finite monotonic seconds")
        if utc_time is not None and not isinstance(utc_time, _datetime.datetime):
            raise TypeError("utc_time must be datetime or None")
        if self._next_emit is not None and now < self._next_emit:
            return []
        interval = 1.0 / self.rate_hz
        self._next_emit = now + interval
        frames = []
        if self._emit_pvt:
            frames.append(self._nav_pvt(now, utc_time))
        if self._emit_sat:
            frames.append(self._nav_sat(now, utc_time))
        if self._emit_sig:
            frames.append(self._nav_sig(now, utc_time))
        return frames
