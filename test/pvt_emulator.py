#!/usr/bin/env python3
"""Fake ADUM_GPS_PVT (#13000) stream: a robot driving a circle around a point (default: UM FERI, Maribor).

Sends MAVLink 2 ADUM_GPS_PVT frames, as the robot's INAV does, to a serial port:
  - the USB port of the ground unit (monitor-c3): GND -> radio -> every AIR -> its flight controller
    (the plane AIR forwards it to the plane INAV, robot_gui.py / rtk_dashboard.py on the same port do not see it)
  - or a USB-TTL adapter wired straight to an FC's MAVLink UART (use that UART's baud rate)

Modes (--mode):
  fixed   normal operation: RTK fixed, 1.4 cm horizontal accuracy, every frame sent
  float   RTK float, 14 cm horizontal accuracy, every frame sent
  lossy   RTK fixed, but only 60 % of the frames are sent (random loss, --delivery to change); dropped frames still
          use up a sequence number, so the receiver sees the gaps like after real radio loss

    ~/venv-mav/bin/python test/pvt_emulator.py /dev/cu.usbmodemXXXX
    ~/venv-mav/bin/python test/pvt_emulator.py /dev/cu.usbmodemXXXX --mode lossy
    ~/venv-mav/bin/python test/pvt_emulator.py /dev/cu.usbserial-XXXX --baud 230400 --radius 0 --mode float
    ~/venv-mav/bin/python test/pvt_emulator.py - --count 3          print 3 frames as hex, no port
Window with live settings: test/pvt_emulator_gui.py (same engine).

Message layout from INAV lib/main/MAVLink/adum.xml, ADUM dialect v2 (59-byte payload: the 57 base bytes plus the
corr_age extension, correction age in 0.1 s); CRC extra 116 (extensions do not change it). --corr-age sets it.
The plane INAV only uses the samples while they arrive every <200 ms and agree with its own GPS
(about 5 m and 3 m/s, gps_adum_rtk_pos_gate / vel_gate), so for a real acceptance test the plane must be near the
faked position. Needs pyserial.
"""
from __future__ import annotations

import argparse
import collections
import dataclasses
import math
import random
import struct
import sys
import threading
import time

MSG_ID = 13000
CRC_EXTRA = 116
PVT = struct.Struct("<Q8i3IH3BH")      # wire order: base fields by size (57 bytes), then the extension corr_age (59)

FLAG_TIME_VALID, FLAG_DIFF_CORRECTIONS, FLAG_HEADING_VALID = 1, 2, 4
# mode -> (GPS_FIX_TYPE, horizontal accuracy mm, vertical accuracy mm, satellites, default share of frames sent)
MODES = {"fixed": (6, 14, 20, 26, 1.0), "float": (5, 140, 250, 22, 1.0), "lossy": (6, 14, 20, 26, 0.6)}
FIX_NAMES = {3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}

FERI_LAT, FERI_LON = 46.55905, 15.63816    # UM FERI, Koroska cesta 46, Maribor (approximate)
FERI_ALT_MSL_M = 270.0
GEOID_SEPARATION_M = 47.0                  # ellipsoid minus MSL around Maribor (EGM96, approximate)
EARTH_RADIUS_M = 6378137.0
STALE_S = 0.2                              # the plane INAV's RTK_STALE_MS: no sample for this long = link lost
MAX_RATE_HZ = 50.0


def crc_x25(data: bytes, crc: int = 0xFFFF) -> int:
    """MAVLink CRC-16/MCRF4XX over data, continuing from crc."""
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def mavlink2_frame(payload: bytes, seq: int, sysid: int, compid: int) -> bytes:
    """Unsigned MAVLink 2 frame of ADUM_GPS_PVT with the full 59-byte payload (71 bytes in all).

    Not trimmed (MAVLink 2 senders may drop trailing zero bytes; receivers, and main/db_pvt.c, accept both).
    """
    header = struct.pack("<BBBBBBHB", len(payload), 0, 0, seq & 0xFF, sysid, compid, MSG_ID & 0xFFFF, MSG_ID >> 16)
    crc = crc_x25(bytes((CRC_EXTRA,)), crc_x25(header + payload))
    return b"\xFD" + header + payload + struct.pack("<H", crc)


def offset_to_latlon(lat0: float, lon0: float, north_m: float, east_m: float) -> tuple[float, float]:
    """Latitude/longitude (degrees) of a point north_m / east_m metres from (lat0, lon0); fine for a few km."""
    lat = lat0 + math.degrees(north_m / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


@dataclasses.dataclass
class Settings:
    """Everything that shapes the stream. A running emulator applies a change from its next frame on."""

    mode: str = "fixed"
    delivery: float = 1.0           # share of frames sent, 0..1 (0 = link completely lost)
    lat: float = FERI_LAT           # centre of the circle, degrees
    lon: float = FERI_LON
    alt: float = FERI_ALT_MSL_M     # m above MSL
    radius: float = 20.0            # m, 0 = stand still at the centre
    speed: float = 1.5              # m/s along the circle
    rate: float = 20.0              # frames per second (sent or dropped)
    sysid: int = 69                 # MAVLink sender id; anything but the plane INAV's own (11)
    compid: int = 220
    corr_age: float = 1.0           # s, age of the corrections in RTK modes (0 = not available)

    def check(self) -> None:
        """Raise ValueError for a value the stream can not use."""
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)}")
        if not 0.0 <= self.delivery <= 1.0:
            raise ValueError("delivery must be 0..1")
        if not (-90.0 <= self.lat <= 90.0 and -180.0 <= self.lon <= 180.0):
            raise ValueError("latitude -90..90, longitude -180..180")
        if not -500.0 <= self.alt <= 9000.0:
            raise ValueError("altitude -500..9000 m")
        if not (0.0 <= self.radius <= 5000.0 and 0.0 <= self.speed <= 100.0):
            raise ValueError("radius 0..5000 m, speed 0..100 m/s")
        if not 0.0 < self.rate <= MAX_RATE_HZ:
            raise ValueError(f"rate must be in (0, {MAX_RATE_HZ:g}] Hz")
        if not (1 <= self.sysid <= 255 and 0 <= self.compid <= 255):
            raise ValueError("sysid 1..255, compid 0..255")
        if not 0.0 <= self.corr_age <= 120.0:
            raise ValueError("correction age 0..120 s (0 = not available)")


def corr_age_ds(seconds: float) -> int:
    """corr_age field for an age in seconds: tenths of a second rounded up (minimum 1), 0 = not available,
    1200 for 120 s and older (adum.xml)."""
    if seconds <= 0:
        return 0
    return 1200 if seconds >= 120 else max(1, math.ceil(round(seconds * 10, 6)))


def pvt_payload(sol: dict, s: Settings, now_unix: float) -> bytes:
    """ADUM_GPS_PVT payload (59 bytes) for one solution, units as in adum.xml. Correction age only with corrections."""
    fix, h_acc, v_acc, sats, _ = MODES[s.mode]
    lat, lon = offset_to_latlon(s.lat, s.lon, sol["north"], sol["east"])
    flags = FLAG_TIME_VALID | (FLAG_DIFF_CORRECTIONS if fix >= 4 else 0) | (FLAG_HEADING_VALID if sol["moving"] else 0)
    alt_msl_mm = round(s.alt * 1000)
    return PVT.pack(int(now_unix * 1e6), round(lat * 1e7), round(lon * 1e7), alt_msl_mm,
                    alt_msl_mm + round(GEOID_SEPARATION_M * 1000), round(sol["vn"] * 1000), round(sol["ve"] * 1000), 0,
                    round(sol["course"] * 1e5) if sol["moving"] else 0, h_acc, v_acc, 50, 120, fix, sats, flags,
                    corr_age_ds(s.corr_age) if fix >= 4 else 0)


class Emulator:
    """Builds the ADUM_GPS_PVT stream frame by frame and hands sent frames to write(frame).

    Thread-safe: update() may be called from another thread (the window) while run() sends. The position moves by
    the time between frames, so changing radius or speed does not make it jump along the circle.
    """

    TRACK_LEN = 600     # positions kept for the window's track view (30 s at 20 Hz)

    def __init__(self, write=None, settings: Settings | None = None, seed: int | None = None):
        """write(frame) is called for every frame that is not dropped; it may raise to stop run()."""
        self.write = write
        self._settings = dataclasses.replace(settings) if settings else Settings()
        self._settings.check()
        self._lock = threading.Lock()
        self._rng = random.Random(seed)
        self._seq = 0
        self._angle = 0.0
        self._last_tick: float | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.reset_stats()

    def settings(self) -> Settings:
        """A copy of the current settings."""
        with self._lock:
            return dataclasses.replace(self._settings)

    def update(self, **changes) -> Settings:
        """Change settings (field=value); raises ValueError and keeps the old ones if a value is invalid."""
        with self._lock:
            new = dataclasses.replace(self._settings, **changes)
            new.check()
            self._settings = new
            return dataclasses.replace(new)

    def reset_stats(self) -> None:
        """Start the counters, the gap statistics and the track from zero."""
        with self._lock:
            self._stats = {"frames": 0, "sent": 0, "longest_gap": 0.0, "stale": 0, "last_sent": None,
                           "lat": self._settings.lat, "lon": self._settings.lon, "course": 0.0, "moving": False,
                           "error": None}
            self._track: collections.deque = collections.deque(maxlen=self.TRACK_LEN)
            self._sent_times: collections.deque = collections.deque()

    def stats(self, now: float | None = None) -> dict:
        """Counters, current position, sent frames per second over the last second, current gap and the track."""
        now = time.monotonic() if now is None else now
        with self._lock:
            out = dict(self._stats)
            while self._sent_times and now - self._sent_times[0] > 1.0:
                self._sent_times.popleft()
            out["sent_per_s"] = len(self._sent_times)
            out["current_gap"] = None if out["last_sent"] is None else now - out["last_sent"]
            out["track"] = list(self._track)
            out["running"] = self.running
        return out

    @property
    def running(self) -> bool:
        """True while the send thread runs."""
        return self._thread is not None and self._thread.is_alive()

    def _solution(self, s: Settings, dt: float) -> dict:
        """Advance along the circle by dt seconds; position (m) and velocity (m/s) north/east, course in degrees."""
        if s.radius <= 0 or s.speed <= 0:
            return {"north": 0.0, "east": 0.0, "vn": 0.0, "ve": 0.0, "course": 0.0, "moving": False}
        self._angle = (self._angle + s.speed / s.radius * dt) % (2 * math.pi)
        a = self._angle
        vn, ve = -s.speed * math.sin(a), s.speed * math.cos(a)
        return {"north": s.radius * math.cos(a), "east": s.radius * math.sin(a), "vn": vn, "ve": ve,
                "course": math.degrees(math.atan2(ve, vn)) % 360.0, "moving": True}

    def tick(self, now: float | None = None) -> bytes | None:
        """Build the next frame; drop it with probability 1 - delivery, otherwise write it. Returns the sent frame."""
        now = time.monotonic() if now is None else now
        with self._lock:
            s = self._settings
            dt = 0.0 if self._last_tick is None else min(now - self._last_tick, 1.0)
            self._last_tick = now
            sol = self._solution(s, dt)
            frame = mavlink2_frame(pvt_payload(sol, s, time.time()), self._seq, s.sysid, s.compid)
            self._seq += 1
            send = self._rng.random() < s.delivery
            st = self._stats
            st["frames"] += 1
            st["lat"], st["lon"] = offset_to_latlon(s.lat, s.lon, sol["north"], sol["east"])
            st["course"], st["moving"] = sol["course"], sol["moving"]
            if send:
                if st["last_sent"] is not None:
                    gap = now - st["last_sent"]
                    st["longest_gap"] = max(st["longest_gap"], gap)
                    st["stale"] += gap >= STALE_S
                st["sent"] += 1
                st["last_sent"] = now
                self._sent_times.append(now)
            self._track.append((sol["north"], sol["east"], send))
        if send and self.write is not None:
            self.write(frame)
        return frame if send else None

    def run(self, count: int = 0, report=None) -> None:
        """Send at the configured rate until stop() or count frames (0 = no limit); report(stats) once a second.

        A write error stops the loop and is kept in stats()['error'].
        """
        self._stop.clear()
        self._last_tick = None
        next_t = last_report = time.monotonic()
        done = 0
        while not self._stop.is_set() and (not count or done < count):
            try:
                self.tick()
            except Exception as exc:        # port unplugged, write timeout: shown to the user, loop ends
                with self._lock:
                    self._stats["error"] = f"{type(exc).__name__}: {exc}"
                return
            done += 1
            now = time.monotonic()
            if report is not None and now - last_report >= 1.0:
                report(self.stats(now))
                last_report = now
            next_t += 1.0 / self.settings().rate
            if next_t < now - 1.0:          # fell far behind (machine asleep): do not send a burst to catch up
                next_t = now
            self._stop.wait(max(0.0, next_t - time.monotonic()))

    def start(self) -> None:
        """Run in a background thread (does nothing if already running)."""
        if self.running:
            return
        with self._lock:
            self._stats["error"] = None
        self._thread = threading.Thread(target=self.run, daemon=True, name="pvt-emulator")
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        """Stop the background thread and wait for it."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None


def open_port(port: str, baud: int):
    """Open the serial port with DTR on and RTS off.

    An ESP32's USB Serial/JTAG port stops taking data from the PC after a few hundred bytes while DTR is off (measured
    on the XIAO C3 ground unit: write timeout after 11 frames). RTS stays off: RTS on with DTR off resets the chip.
    """
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.write_timeout, ser.timeout = port, baud, 1.0, 0.1
    ser.dtr, ser.rts = True, False
    ser.open()
    return ser


class Drain:
    """Reads and discards everything the port delivers, counting the bytes.

    Needed on a DroneBridge ground unit's USB port: the unit writes everything it receives over the radio to USB. If
    nobody reads it, the unit's USB send buffer fills, every write there waits, the unit stops taking our frames and
    the PC side ends in a write timeout.
    """

    def __init__(self, ser):
        """Start reading ser in a background thread."""
        self.ser = ser
        self.bytes = 0
        self._times: collections.deque = collections.deque()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True, name="pvt-drain")
        self._thread.start()

    def _run(self) -> None:
        """Read until stopped or the port fails (the sender reports that failure)."""
        while not self._stop.is_set():
            try:
                data = self.ser.read(4096)
            except Exception:           # port closed or unplugged: nothing left to drain
                return
            if data:
                with self._lock:
                    self.bytes += len(data)
                    self._times.append((time.monotonic(), len(data)))

    def bytes_per_s(self) -> int:
        """Bytes received over the last second."""
        now = time.monotonic()
        with self._lock:
            while self._times and now - self._times[0][0] > 1.0:
                self._times.popleft()
            return sum(n for _, n in self._times)

    def stop(self) -> None:
        """Stop reading (call before closing the port)."""
        self._stop.set()
        self._thread.join(1.0)


def describe(stats: dict) -> str:
    """One status line."""
    share = stats["sent"] / max(stats["frames"], 1)
    return (f"sent {stats['sent']}/{stats['frames']} ({share:.0%})  {stats['sent_per_s']}/s  longest gap "
            f"{stats['longest_gap'] * 1000:.0f} ms  gaps >= 200 ms {stats['stale']}  "
            f"{stats['lat']:.7f} {stats['lon']:.7f}")


def parse_args(argv: list[str]):
    """Command line options."""
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("port", help="serial port, or - to print frames as hex")
    p.add_argument("--baud", type=int, default=115200, help="baud rate (ignored by USB ports), default 115200")
    p.add_argument("--mode", choices=list(MODES), default="fixed", help="fixed (default), float or lossy")
    p.add_argument("--delivery", type=float, default=None,
                   help="share of frames sent, 0..1; default 1.0, or 0.6 in lossy mode")
    p.add_argument("--seed", type=int, default=None, help="random seed, to repeat the same loss pattern")
    p.add_argument("--lat", type=float, default=FERI_LAT, help=f"centre latitude, default {FERI_LAT} (FERI)")
    p.add_argument("--lon", type=float, default=FERI_LON, help=f"centre longitude, default {FERI_LON} (FERI)")
    p.add_argument("--alt", type=float, default=FERI_ALT_MSL_M, help="altitude above MSL in m, default 270")
    p.add_argument("--radius", type=float, default=20.0, help="circle radius in m, 0 = stand still; default 20")
    p.add_argument("--speed", type=float, default=1.5, help="ground speed in m/s, default 1.5")
    p.add_argument("--rate", type=float, default=20.0, help="frames per second, default 20 (what INAV expects)")
    p.add_argument("--sysid", type=int, default=69, help="MAVLink system id of the sender, default 69")
    p.add_argument("--compid", type=int, default=220, help="MAVLink component id, default 220 (GPS)")
    p.add_argument("--corr-age", type=float, default=1.0,
                   help="age of the RTK corrections in s (corr_age), 0 = not available; default 1.0")
    p.add_argument("--count", type=int, default=0, help="stop after this many frames, 0 = run until Ctrl+C")
    args = p.parse_args(argv)
    delivery = MODES[args.mode][4] if args.delivery is None else args.delivery
    settings = Settings(mode=args.mode, delivery=delivery, lat=args.lat, lon=args.lon, alt=args.alt,
                        radius=args.radius, speed=args.speed, rate=args.rate, sysid=args.sysid, compid=args.compid,
                        corr_age=args.corr_age)
    try:
        settings.check()
    except ValueError as exc:
        p.error(str(exc))
    return args, settings


def main(argv: list[str]) -> int:
    """Send until Ctrl+C or --count frames; one status line per second on stderr."""
    args, settings = parse_args(argv)
    ser = None if args.port == "-" else open_port(args.port, args.baud)
    write = (lambda frame: print(frame.hex())) if ser is None else ser.write
    drain = None if ser is None else Drain(ser)
    emu = Emulator(write, settings, seed=args.seed)
    fix, h_acc = MODES[settings.mode][0], MODES[settings.mode][1]
    print(f"ADUM_GPS_PVT mode {settings.mode} ({FIX_NAMES[fix]}, hAcc {h_acc / 10:g} cm, {settings.delivery:.0%} sent)"
          f" at {settings.rate:g} Hz, sysid {settings.sysid}/{settings.compid}, centre {settings.lat:.6f} "
          f"{settings.lon:.6f}, radius {settings.radius:g} m, {settings.speed:g} m/s -> {args.port}", file=sys.stderr)
    try:
        emu.run(args.count, report=None if ser is None else (lambda st: print(describe(st), file=sys.stderr)))
    except KeyboardInterrupt:
        pass
    finally:
        if ser is not None:
            drain.stop()
            ser.close()
    st = emu.stats()
    print(("ERROR " + st["error"] + "\n" if st["error"] else "") + describe(st), file=sys.stderr)
    return 1 if st["error"] else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
