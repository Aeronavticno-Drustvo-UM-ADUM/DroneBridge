"""Waypoint missions for the INAV robot: make points (shapes, drawn paths, recorded positions), check them, and send /
read them over MAVLink (standard mission protocol) through the DroneBridge ground unit.

Points are planned in local metres (east, north) around a reference position (the robot's GPS position) and sent as
latitude / longitude. INAV drives a straight line to each point and counts it as reached inside nav_wp_radius, so:
  - straight stretches need only their end points (corners),
  - curves need a point every 0.5 - 1 m,
  - two points closer than about 1.5 x nav_wp_radius are reached at once (the robot skips the second).

INAV details (inav src/main/mavlink/mavlink_mission.c):
  - upload only while disarmed, up to 120 waypoints (NAV_MAX_WAYPOINTS on the H743)
  - frame MAV_FRAME_GLOBAL_RELATIVE_ALT_INT: an absolute-altitude first item would be taken as QGC's home and dropped
  - after the last point the robot stops its motors (NAV_AUTO_WP_DONE in navigation_rover_boat.c)
"""
from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

import gps_track

MAX_WAYPOINTS = 120
FRAME_GLOBAL_RELATIVE_ALT_INT = 6
CMD_NAV_WAYPOINT = 16
MISSION_TYPE_MISSION = 0
MISSION_RESULTS = {0: "accepted", 1: "error", 2: "unsupported frame", 3: "unsupported", 4: "no space (too many points)",
                   5: "invalid", 6: "invalid param1", 7: "invalid param2", 8: "invalid param3", 9: "invalid param4",
                   10: "invalid latitude", 11: "invalid longitude", 12: "invalid altitude", 13: "invalid sequence",
                   14: "denied (robot armed?)", 15: "operation cancelled"}
SHAPES = ("line", "square", "rectangle", "zigzag", "circle", "figure 8")


# -- geometry ------------------------------------------------------------------------------------------------------
def to_latlon(east: float, north: float, ref_lat: float, ref_lon: float) -> tuple[float, float]:
    """Local metres around (ref_lat, ref_lon) to latitude / longitude in degrees (inverse of gps_track.to_local)."""
    lat = ref_lat + math.degrees(north / gps_track.EARTH_RADIUS_M)
    lon = ref_lon + math.degrees(east / (gps_track.EARTH_RADIUS_M * math.cos(math.radians(ref_lat))))
    return lat, lon


def rotate(points: list[tuple[float, float]], heading_deg: float) -> list[tuple[float, float]]:
    """Turn shape points given as (right, forward) metres so that 'forward' points along heading_deg (0 = north,
    90 = east). Returns (east, north)."""
    h = math.radians(heading_deg)
    return [(r * math.cos(h) + f * math.sin(h), -r * math.sin(h) + f * math.cos(h)) for r, f in points]


def _arc(cx: float, cy: float, radius: float, start: float, sweep: float, spacing: float) -> list[tuple[float, float]]:
    """Points on a circle arc (angles in radians, counter-clockwise positive), about spacing metres apart, without the
    start point."""
    steps = max(4, math.ceil(abs(sweep) * radius / max(spacing, 0.05)))
    return [(cx + radius * math.cos(start + sweep * i / steps), cy + radius * math.sin(start + sweep * i / steps))
            for i in range(1, steps + 1)]


def shape_points(kind: str, size_m: float, spacing_m: float = 0.75, width_m: float | None = None,
                 lanes: int = 4, heading_deg: float = 0.0, turn: str = "right") -> list[tuple[float, float]]:
    """Waypoints of a shape that starts at the robot (0, 0), which is not included, facing heading_deg.

    kind: line (size ahead), square (side size), rectangle (size ahead x width), zigzag (lanes of size length,
    width apart), circle (diameter size, touching the robot), figure 8 (two circles of diameter size).
    Straight shapes get only their corners; circles one point every spacing_m. turn: 'right' or 'left' first.
    Returns (east, north) metres relative to the robot. The closed shapes end back at the robot.
    """
    if size_m <= 0:
        raise ValueError("size must be above 0")
    side = 1.0 if turn == "right" else -1.0
    width = size_m if width_m is None else width_m
    if kind == "line":
        local = [(0.0, size_m)]
    elif kind in ("square", "rectangle"):
        w = size_m if kind == "square" else width
        local = [(0.0, size_m), (side * w, size_m), (side * w, 0.0), (0.0, 0.0)]
    elif kind == "zigzag":
        if lanes < 1:
            raise ValueError("zigzag needs at least 1 lane")
        local, x = [], 0.0
        for lane in range(lanes):
            far = size_m if lane % 2 == 0 else 0.0
            local.append((x, far))
            if lane < lanes - 1:
                x += side * width
                local.append((x, far))
    elif kind == "circle":
        r = size_m / 2
        # centre to the side of the robot: the robot starts on the circle, driving forward along it
        local = _arc(side * r, 0.0, r, math.pi if side > 0 else 0.0, -side * 2 * math.pi, spacing_m)
    elif kind == "figure 8":
        r = size_m / 2
        local = _arc(side * r, 0.0, r, math.pi if side > 0 else 0.0, -side * 2 * math.pi, spacing_m)
        local += _arc(-side * r, 0.0, r, 0.0 if side > 0 else math.pi, side * 2 * math.pi, spacing_m)
    else:
        raise ValueError(f"unknown shape {kind!r}, one of {', '.join(SHAPES)}")
    return rotate(local, heading_deg)


def _point_line_distance(p, a, b) -> float:
    """Distance of point p from the segment a-b (metres)."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def simplify(points: list[tuple[float, float]], tolerance_m: float) -> list[tuple[float, float]]:
    """Ramer-Douglas-Peucker: the fewest points whose straight lines stay within tolerance_m of the drawn path.
    First and last point are kept."""
    if len(points) < 3:
        return list(points)
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        first, last = stack.pop()
        worst, index = 0.0, -1
        for i in range(first + 1, last):
            d = _point_line_distance(points[i], points[first], points[last])
            if d > worst:
                worst, index = d, i
        if index >= 0 and worst > tolerance_m:
            keep[index] = True
            stack += [(first, index), (index, last)]
    return [p for p, k in zip(points, keep) if k]


def split_long(points: list[tuple[float, float]], max_spacing_m: float,
               start: tuple[float, float] | None = None) -> list[tuple[float, float]]:
    """Add points on straight stretches longer than max_spacing_m (0 = leave them). start: where the robot is, so the
    first stretch is split too."""
    if max_spacing_m <= 0 or not points:
        return list(points)
    out: list[tuple[float, float]] = []
    previous = start if start is not None else points[0]
    for p in (points if start is not None else points[1:]):
        length = math.hypot(p[0] - previous[0], p[1] - previous[1])
        parts = max(1, math.ceil(length / max_spacing_m - 1e-9))
        for i in range(1, parts + 1):
            out.append((previous[0] + (p[0] - previous[0]) * i / parts, previous[1] + (p[1] - previous[1]) * i / parts))
        previous = p
    return out if start is not None else [points[0]] + out


def drop_close(points: list[tuple[float, float]], min_spacing_m: float,
               start: tuple[float, float] | None = None) -> list[tuple[float, float]]:
    """Remove points closer than min_spacing_m to the point before them (the last point is always kept)."""
    out: list[tuple[float, float]] = []
    previous = start
    for i, p in enumerate(points):
        last = i == len(points) - 1
        if previous is not None and math.hypot(p[0] - previous[0], p[1] - previous[1]) < min_spacing_m:
            if last and out:
                out[-1] = p          # keep the end of the path, drop the point just before it
            continue
        out.append(p)
        previous = p
    return out


def path_to_waypoints(drawn: list[tuple[float, float]], tolerance_m: float = 0.05, max_spacing_m: float = 0.0,
                      min_spacing_m: float = 0.3) -> list[tuple[float, float]]:
    """Waypoints from a hand-drawn path: straight where the path is straight (tolerance_m), corners kept, points
    on curves as dense as the drawing needs but not closer than min_spacing_m; optionally split long stretches."""
    points = simplify(drawn, tolerance_m)
    points = split_long(points, max_spacing_m)
    return drop_close(points, min_spacing_m)


def path_length(points: list[tuple[float, float]], start: tuple[float, float] | None = None) -> float:
    """Driven length in metres from start (if given) through all points."""
    chain = ([start] if start is not None else []) + list(points)
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(chain, chain[1:]))


def check(points: list[tuple[float, float]], wp_radius_m: float, robot: tuple[float, float] | None = None,
          safe_distance_m: float = 100.0) -> list[str]:
    """Problems INAV would have with these points (empty list = fine)."""
    problems = []
    if not points:
        return ["no points"]
    if len(points) > MAX_WAYPOINTS:
        problems.append(f"{len(points)} points, INAV takes at most {MAX_WAYPOINTS}")
    chain = ([robot] if robot is not None else []) + list(points)
    close = [i for i, (a, b) in enumerate(zip(chain, chain[1:]))
             if math.hypot(b[0] - a[0], b[1] - a[1]) < 1.5 * wp_radius_m]
    if close:
        first = close[0] + (0 if robot is not None else 1)
        problems.append(f"{len(close)} point(s) closer than 1.5 x nav_wp_radius ({1.5 * wp_radius_m:.2f} m) to the one"
                        f" before (first: point {first + 1}): the robot counts them reached at once")
    if robot is not None and math.hypot(points[0][0] - robot[0], points[0][1] - robot[1]) > safe_distance_m:
        problems.append(f"first point more than nav_wp_max_safe_distance ({safe_distance_m:.0f} m) away: INAV will not arm")
    return problems


# -- files ---------------------------------------------------------------------------------------------------------
def save(path: Path, points_latlon: list[tuple[float, float]], note: str = "") -> None:
    """Write a mission file (JSON: latitude / longitude in degrees, 1e-7 precision)."""
    data = {"format": "dronebridge-robot-mission", "version": 1, "note": note,
            "points": [[round(lat, 7), round(lon, 7)] for lat, lon in points_latlon]}
    path.write_text(json.dumps(data, indent=1))


def load(path: Path) -> list[tuple[float, float]]:
    """Read a mission file written by save()."""
    data = json.loads(path.read_text())
    if data.get("format") != "dronebridge-robot-mission":
        raise ValueError("not a robot mission file")
    points = [(float(lat), float(lon)) for lat, lon in data["points"]]
    for lat, lon in points:
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError(f"bad position {lat}, {lon}")
    return points


# -- MAVLink mission protocol --------------------------------------------------------------------------------------
class MissionError(Exception):
    """A mission transfer failed (message for the person)."""


class MissionClient:
    """Upload, read back and clear the robot's mission with the standard MAVLink mission protocol, over a
    robot_link.RobotLink. Every call blocks (run it in a thread) and retries lost messages: the radio may drop some."""

    def __init__(self, link, step_timeout_s: float = 1.5, retries: int = 6):
        self.link = link
        self.step_timeout_s = step_timeout_s
        self.retries = retries
        self.cond = threading.Condition()
        self.inbox: list = []
        self.busy = threading.Lock()

    def _on_message(self, msg) -> None:
        """Listener on the link (reader thread): keep the mission protocol messages."""
        if msg.get_type() in ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK", "MISSION_COUNT", "MISSION_ITEM_INT"):
            with self.cond:
                self.inbox.append(msg)
                self.cond.notify_all()

    def _wait(self, kinds: tuple[str, ...], timeout: float):
        """Next received message of one of kinds, or None after timeout seconds."""
        deadline = time.monotonic() + timeout
        with self.cond:
            while True:
                for i, msg in enumerate(self.inbox):
                    if msg.get_type() in kinds:
                        return self.inbox.pop(i)
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)

    def _target(self) -> tuple[int, int]:
        """System and component id of the robot."""
        if self.link.target_system is None:
            raise MissionError("robot not heard yet")
        return self.link.target_system, self.link.target_component

    def _session(self):
        """Context: listen on the link for the duration of one transfer."""
        client = self

        class Session:
            def __enter__(self):
                if not client.busy.acquire(blocking=False):
                    raise MissionError("another mission transfer is running")
                with client.cond:
                    client.inbox.clear()
                client.link.msg_listeners.append(client._on_message)

            def __exit__(self, *exc):
                try:
                    client.link.msg_listeners.remove(client._on_message)
                except ValueError:
                    pass
                client.busy.release()
                return False
        return Session()

    def upload(self, points_latlon: list[tuple[float, float]], progress=None) -> None:
        """Send the points as the robot's mission (replaces the old one). progress(sent, total) is called per item.
        Raises MissionError with the robot's reason when it refuses."""
        if not points_latlon:
            raise MissionError("no points")
        if len(points_latlon) > MAX_WAYPOINTS:
            raise MissionError(f"at most {MAX_WAYPOINTS} points")
        mav = self.link.conn.mav
        system, component = self._target()
        count = len(points_latlon)
        with self._session():
            def send_count():
                self.link._send(mav.mission_count_send, system, component, count, MISSION_TYPE_MISSION)
            send_count()
            last_sent = send_count
            tries = 0
            while True:
                msg = self._wait(("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"), self.step_timeout_s)
                if msg is None:
                    tries += 1
                    if tries > self.retries:
                        raise MissionError("no answer from the robot (link? DroneBridge? robot MAVLink port?)")
                    last_sent()
                    continue
                tries = 0
                if msg.get_type() == "MISSION_ACK":
                    if msg.type == 0:
                        return
                    raise MissionError(f"robot refused: {MISSION_RESULTS.get(msg.type, msg.type)}")
                seq = msg.seq
                if not 0 <= seq < count:
                    raise MissionError(f"robot asked for item {seq} of {count}")
                lat, lon = points_latlon[seq]

                def send_item(seq=seq, lat=lat, lon=lon):
                    self.link._send(mav.mission_item_int_send, system, component, seq, FRAME_GLOBAL_RELATIVE_ALT_INT,
                                    CMD_NAV_WAYPOINT, 0, 1, 0.0, 0.0, 0.0, 0.0, round(lat * 1e7), round(lon * 1e7),
                                    0.0, MISSION_TYPE_MISSION)
                send_item()
                last_sent = send_item
                if progress:
                    progress(seq + 1, count)

    def download(self, progress=None) -> list[tuple[float, float]]:
        """Read the robot's mission back: list of (lat, lon) of its waypoints."""
        mav = self.link.conn.mav
        system, component = self._target()
        with self._session():
            count = None
            for _ in range(self.retries + 1):
                self.link._send(mav.mission_request_list_send, system, component, MISSION_TYPE_MISSION)
                msg = self._wait(("MISSION_COUNT",), self.step_timeout_s)
                if msg is not None:
                    count = msg.count
                    break
            if count is None:
                raise MissionError("no answer from the robot")
            points: list[tuple[float, float]] = []
            for seq in range(count):
                for _ in range(self.retries + 1):
                    self.link._send(mav.mission_request_int_send, system, component, seq, MISSION_TYPE_MISSION)
                    msg = self._wait(("MISSION_ITEM_INT",), self.step_timeout_s)
                    if msg is not None and msg.seq == seq:
                        break
                else:
                    raise MissionError(f"item {seq} not received")
                points.append((msg.x / 1e7, msg.y / 1e7))
                if progress:
                    progress(seq + 1, count)
            self.link._send(mav.mission_ack_send, system, component, 0, MISSION_TYPE_MISSION)
            return points

    def clear(self) -> None:
        """Delete the robot's mission."""
        mav = self.link.conn.mav
        system, component = self._target()
        with self._session():
            for _ in range(self.retries + 1):
                self.link._send(mav.mission_clear_all_send, system, component, MISSION_TYPE_MISSION)
                msg = self._wait(("MISSION_ACK",), self.step_timeout_s)
                if msg is not None:
                    if msg.type == 0:
                        return
                    raise MissionError(f"robot refused: {MISSION_RESULTS.get(msg.type, msg.type)}")
            raise MissionError("no answer from the robot")


def same_points(a: list[tuple[float, float]], b: list[tuple[float, float]]) -> bool:
    """True if two point lists are equal at the 1e-7 degree level MAVLink carries."""
    return len(a) == len(b) and all(round(x[0] * 1e7) == round(y[0] * 1e7) and round(x[1] * 1e7) == round(y[1] * 1e7)
                                    for x, y in zip(a, b))
