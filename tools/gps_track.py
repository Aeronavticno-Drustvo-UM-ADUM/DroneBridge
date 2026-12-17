"""GPS track, precision statistics and logging for the robot's ADUM_GPS_PVT solutions (no GUI code).

GpsTrack   keeps the recent solutions, converts them to local metres (east/north around a reference point) and
           computes: time spent in each fix type, time to first 3D / RTK float / RTK fixed, RTK fixed losses, and the
           scatter of the position over a window (CEP50, CEP95, 2DRMS, standard deviation east/north/up). The scatter
           is the real precision only while the robot stands still.
GpsLogger  writes every solution to a CSV file and, when stopped, the track as GPX (opens in Google Earth, QGIS,
           gpx.studio). It can also record all received MAVLink as a .tlog (Mission Planner / QGC can replay it).
"""
from __future__ import annotations

import collections
import csv
import datetime as dt
import json
import math
import struct
import threading
import time
from pathlib import Path
from xml.sax.saxutils import escape

EARTH_RADIUS_M = 6378137.0
MAX_GAP_S = 1.0          # longer gaps between solutions do not count as time in a fix type
FIX_ORDER = (0, 1, 2, 3, 4, 5, 6)
FIX_NAMES = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed", 7: "static",
             8: "PPP"}


def to_local(lat: float, lon: float, ref_lat: float, ref_lon: float) -> tuple[float, float]:
    """East and north metres of a position from a reference point (flat earth, fine for a few km)."""
    east = math.radians(lon - ref_lon) * EARTH_RADIUS_M * math.cos(math.radians(ref_lat))
    north = math.radians(lat - ref_lat) * EARTH_RADIUS_M
    return east, north


def percentile(sorted_values: list[float], fraction: float) -> float:
    """Linear-interpolated percentile of an already sorted, non-empty list."""
    if len(sorted_values) == 1:
        return sorted_values[0]
    position = fraction * (len(sorted_values) - 1)
    low = int(math.floor(position))
    high = min(low + 1, len(sorted_values) - 1)
    return sorted_values[low] + (sorted_values[high] - sorted_values[low]) * (position - low)


class GpsTrack:
    """Recent solutions of one robot with fix-type timing and precision statistics. Thread safe."""

    def __init__(self, max_points: int = 36000):
        """:param max_points: solutions kept for the map (36000 = 1 h at 10 Hz)"""
        self.lock = threading.Lock()
        self.points: collections.deque = collections.deque(maxlen=max_points)  # (t, lat, lon, alt, fix, h_acc_cm)
        self.clear()

    def clear(self) -> None:
        """Forget the track and all statistics; the next solution starts a new session."""
        with self.lock:
            self.points.clear()
            self.ref: tuple[float, float] | None = None
            self.start: float | None = None
            self.last_t: float | None = None
            self.last_fix: int | None = None
            self.time_in_fix: dict[int, float] = collections.defaultdict(float)
            self.first: dict[str, float] = {}
            self.fixed_losses = 0
            self.count = 0

    def add(self, now: float, pvt: dict) -> None:
        """Add one decoded ADUM_GPS_PVT solution (robot_link.decode_pvt) received at monotonic time now."""
        fix = int(pvt["fix"])
        with self.lock:
            self.count += 1
            if self.start is None:
                self.start = now
            if self.last_t is not None and self.last_fix is not None:
                gap = now - self.last_t
                if 0 < gap <= MAX_GAP_S:
                    self.time_in_fix[self.last_fix] += gap
                if self.last_fix == 6 and fix != 6:
                    self.fixed_losses += 1
            self.last_t, self.last_fix = now, fix
            for name, minimum in (("3D", 3), ("RTK float", 5), ("RTK fixed", 6)):
                if fix >= minimum and fix not in (7, 8) and name not in self.first:
                    self.first[name] = now - self.start
            if fix < 3 or (pvt["lat"] == 0 and pvt["lon"] == 0):
                return      # no position to draw
            if self.ref is None:
                self.ref = (pvt["lat"], pvt["lon"])
            self.points.append((now, pvt["lat"], pvt["lon"], pvt.get("alt_msl_m", 0.0), fix, pvt.get("h_acc_cm")))

    def local_points(self) -> list[tuple[float, float, int, float | None]]:
        """All positions as (east m, north m, fix, h_acc cm) from the reference point."""
        with self.lock:
            if self.ref is None:
                return []
            ref = self.ref
            points = list(self.points)
        return [(*to_local(lat, lon, *ref), fix, h_acc) for _, lat, lon, _, fix, h_acc in points]

    def precision(self, now: float, window_s: float = 60.0, min_fix: int = 3) -> dict | None:
        """
        Scatter of the positions of the last window_s seconds with at least min_fix, around their mean.

        :return: n, mean lat/lon, std east/north/up (m), CEP50, CEP95, 2DRMS and max distance (m); None below 5 points
        """
        with self.lock:
            recent = [p for p in self.points if now - p[0] <= window_s and p[4] >= min_fix]
        if len(recent) < 5:
            return None
        mean_lat = sum(p[1] for p in recent) / len(recent)
        mean_lon = sum(p[2] for p in recent) / len(recent)
        mean_alt = sum(p[3] for p in recent) / len(recent)
        local = [to_local(p[1], p[2], mean_lat, mean_lon) for p in recent]
        n = len(local)
        std_e = math.sqrt(sum(e * e for e, _ in local) / n)
        std_n = math.sqrt(sum(no * no for _, no in local) / n)
        std_u = math.sqrt(sum((p[3] - mean_alt) ** 2 for p in recent) / n)
        distances = sorted(math.hypot(e, no) for e, no in local)
        return {"n": n, "window_s": window_s, "min_fix": min_fix, "mean_lat": mean_lat, "mean_lon": mean_lon,
                "std_e_m": std_e, "std_n_m": std_n, "std_u_m": std_u,
                "cep50_m": percentile(distances, 0.5), "cep95_m": percentile(distances, 0.95),
                "drms2_m": 2 * math.sqrt(std_e ** 2 + std_n ** 2), "max_m": distances[-1]}

    def accuracy_series(self, now: float, window_s: float = 120.0) -> list[tuple[float, float, int]]:
        """(seconds ago, reported horizontal accuracy cm, fix) of the last window_s seconds, oldest first."""
        with self.lock:
            return [(now - t, h_acc, fix) for t, _, _, _, fix, h_acc in self.points
                    if now - t <= window_s and h_acc is not None]

    def summary(self, now: float) -> dict:
        """Session totals: solutions, duration, share of time per fix type, time to first fix types, losses."""
        with self.lock:
            total = sum(self.time_in_fix.values())
            shares = {FIX_NAMES[f]: 100 * self.time_in_fix[f] / total for f in FIX_ORDER if self.time_in_fix.get(f)} \
                if total > 0 else {}
            return {"count": self.count, "session_s": 0.0 if self.start is None else now - self.start,
                    "shares": shares, "first": dict(self.first), "fixed_losses": self.fixed_losses,
                    "points": len(self.points), "ref": self.ref}


class _TlogFile:
    """File object for pymavlink's logfile that can be closed safely while the reader thread writes to it."""

    def __init__(self, path: Path):
        self.lock = threading.Lock()
        self.file = open(path, "wb")
        self.bytes = 0

    def write(self, data: bytes) -> None:
        """Called by pymavlink for every received message (8-byte timestamp + frame), and for sent ones."""
        with self.lock:
            if self.file is not None:
                self.file.write(data)
                self.bytes += len(data)

    def flush(self) -> None:
        """Flush to disk."""
        with self.lock:
            if self.file is not None:
                self.file.flush()

    def close(self) -> None:
        """Close the file; later writes are ignored."""
        with self.lock:
            if self.file is not None:
                self.file.close()
                self.file = None


CSV_FIELDS = ["pc_time_utc", "pc_time_s", "gps_time_utc", "fix", "fix_name", "corrections", "sats", "lat", "lon",
              "alt_msl_m", "alt_ell_m", "h_acc_cm", "v_acc_cm", "s_acc_cms", "pdop", "speed_mps", "heading_deg",
              "vel_n_mps", "vel_e_mps", "vel_d_mps", "flags", "corr_age_s"]


def gps_time_text(pvt: dict) -> str:
    """UTC time of the solution from the receiver, '' if the robot marks it invalid."""
    if not pvt.get("flags", 0) & 1 or not pvt.get("time_usec"):
        return ""
    return dt.datetime.fromtimestamp(pvt["time_usec"] / 1e6, dt.timezone.utc).isoformat(timespec="milliseconds")


class GpsLogger:
    """CSV of every solution, GPX of the track, optional .tlog of all MAVLink (received and, through sent(), sent),
    and in a session also a text file of events and a copy of every mission sent. Thread safe."""

    def __init__(self):
        self.lock = threading.Lock()
        self.csv_file = None
        self.writer = None
        self.events_file = None
        self.directory: Path | None = None
        self.paths: dict[str, Path] = {}
        self.gpx_points: list = []
        self.rows = 0
        self.tlog: _TlogFile | None = None
        self.connection = None
        self.last_flush = 0.0

    @property
    def active(self) -> bool:
        """True while logging."""
        return self.csv_file is not None

    def start(self, directory: Path, connection=None, name: str | None = None, session: bool = False) -> dict[str, Path]:
        """
        Start a new log.

        :param directory: where the files go; with session=True a new folder session_YYYYMMDD_HHMMSS inside it
        :param connection: pymavlink connection to record as .tlog too, or None
        :param name: base file name without session, default gps_YYYYMMDD_HHMMSS
        :param session: one folder with gps.csv, gps.gpx, mavlink.tlog, events.txt (and mission copies)
        :return: paths of the files that will be written (csv, gpx, tlog, events)
        """
        self.stop()
        if session:
            directory = directory / (name or time.strftime("session_%Y%m%d_%H%M%S"))
            names = {"csv": "gps.csv", "gpx": "gps.gpx", "tlog": "mavlink.tlog", "events": "events.txt"}
        else:
            base = name or time.strftime("gps_%Y%m%d_%H%M%S")
            names = {"csv": f"{base}.csv", "gpx": f"{base}.gpx", "tlog": f"{base}.tlog"}
        directory.mkdir(parents=True, exist_ok=True)
        with self.lock:
            self.directory = directory
            self.paths = {"csv": directory / names["csv"], "gpx": directory / names["gpx"]}
            self.csv_file = open(self.paths["csv"], "w", newline="", encoding="utf-8")
            self.writer = csv.DictWriter(self.csv_file, fieldnames=CSV_FIELDS)
            self.writer.writeheader()
            self.gpx_points = []
            self.rows = 0
            if session:
                self.paths["events"] = directory / names["events"]
                self.events_file = open(self.paths["events"], "a", encoding="utf-8")
            if connection is not None:
                self.paths["tlog"] = directory / names["tlog"]
                self.tlog = _TlogFile(self.paths["tlog"])
                self.connection = connection
                connection.logfile = self.tlog
            return dict(self.paths)

    def sent(self, frame: bytes) -> None:
        """Record one sent MAVLink frame in the .tlog (robot_link sent listener), like pymavlink records received ones."""
        tlog = self.tlog
        if tlog is not None:
            tlog.write(struct.pack(">Q", int(time.time() * 1e6)) + frame)

    def event(self, text: str) -> None:
        """One line in events.txt (session logs only), with the PC time."""
        with self.lock:
            if self.events_file is None:
                return
            stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
            self.events_file.write(f"{stamp}  {text}\n")
            self.events_file.flush()

    def save_mission(self, points_latlon: list[tuple[float, float]]) -> Path | None:
        """Copy of a mission sent to the robot (JSON, see mission.py) in the log folder; None when not logging."""
        with self.lock:
            directory = self.directory if self.csv_file is not None else None
        if directory is None:
            return None
        path = directory / time.strftime("mission_%H%M%S.json")
        data = {"format": "dronebridge-robot-mission", "version": 1, "note": "sent to the robot",
                "points": [[round(lat, 7), round(lon, 7)] for lat, lon in points_latlon]}
        path.write_text(json.dumps(data, indent=1))
        return path

    def add(self, now: float, wall: float, pvt: dict) -> None:
        """Log one decoded solution (a robot_link pvt listener)."""
        with self.lock:
            if self.writer is None:
                return
            row = {"pc_time_utc": dt.datetime.fromtimestamp(wall, dt.timezone.utc).isoformat(timespec="milliseconds"),
                   "pc_time_s": f"{wall:.3f}", "gps_time_utc": gps_time_text(pvt), "fix": pvt["fix"],
                   "fix_name": pvt["fix_name"], "corrections": int(bool(pvt.get("flags", 0) & 2)),
                   "sats": "" if pvt.get("sats") is None else pvt["sats"],
                   "lat": f"{pvt['lat']:.8f}", "lon": f"{pvt['lon']:.8f}"}
            for key in ("alt_msl_m", "alt_ell_m", "h_acc_cm", "v_acc_cm", "s_acc_cms", "pdop", "speed_mps",
                        "heading_deg", "vel_n_mps", "vel_e_mps", "vel_d_mps"):
                value = pvt.get(key)
                row[key] = "" if value is None else f"{value:.3f}"
            row["flags"] = pvt.get("flags", 0)
            row["corr_age_s"] = "" if pvt.get("corr_age_s") is None else f"{pvt['corr_age_s']:.1f}"
            self.writer.writerow(row)
            self.rows += 1
            if pvt["fix"] >= 3 and not (pvt["lat"] == 0 and pvt["lon"] == 0):
                self.gpx_points.append((wall, pvt))
            if now - self.last_flush >= 1.0:
                self.last_flush = now
                self.csv_file.flush()
                if self.tlog is not None:
                    self.tlog.flush()

    def stop(self) -> dict[str, Path]:
        """Stop logging, write the GPX file; returns the paths written ({} if nothing was running)."""
        with self.lock:
            if self.csv_file is None:
                return {}
            if self.connection is not None:
                self.connection.logfile = None
                self.connection = None
            if self.tlog is not None:
                self.tlog.close()
                self.tlog = None
            if self.events_file is not None:
                self.events_file.close()
                self.events_file = None
            self.csv_file.close()
            self.csv_file = None
            self.writer = None
            write_gpx(self.paths["gpx"], self.gpx_points)
            paths = dict(self.paths)
            self.gpx_points = []
            return paths


def gpx_fix(fix: int) -> str:
    """GPX <fix> value for a MAVLink GPS fix type (GPX knows none|2d|3d|dgps|pps; RTK counts as dgps)."""
    return {2: "2d", 3: "3d", 4: "dgps", 5: "dgps", 6: "dgps"}.get(fix, "none")


def write_gpx(path: Path, points: list) -> None:
    """Write (wall time, decoded PVT) points as one GPX 1.1 track; the fix type is in each point's description."""
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             '<gpx version="1.1" creator="DroneBridge robot_gui" xmlns="http://www.topografix.com/GPX/1/1">',
             f'<trk><name>{escape(path.stem)}</name><trkseg>']
    for wall, p in points:
        stamp = dt.datetime.fromtimestamp(wall, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
        desc = f"{p['fix_name']}" + (f", hAcc {p['h_acc_cm']:.1f} cm" if p.get("h_acc_cm") is not None else "")
        point = [f'<trkpt lat="{p["lat"]:.8f}" lon="{p["lon"]:.8f}">', f"<ele>{p.get('alt_msl_m', 0.0):.3f}</ele>",
                 f"<time>{stamp}</time>", f"<desc>{escape(desc)}</desc>", f"<fix>{gpx_fix(p['fix'])}</fix>"]
        if p.get("sats") is not None:
            point.append(f"<sat>{p['sats']}</sat>")
        if p.get("pdop") is not None:
            point.append(f"<pdop>{p['pdop']:.2f}</pdop>")
        point.append("</trkpt>")
        lines.append("".join(point))
    lines += ["</trkseg></trk>", "</gpx>", ""]
    path.write_text("\n".join(lines), encoding="utf-8")
