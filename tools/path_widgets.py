"""Path tab of robot_gui.py: set the ADUM path field, obstacles and aircraft over MAVLink, fetch the planned path and
watch the rover drive it. Temporary, for testing.

The robot side is INAV src/main/mavlink/mavlink_adum_path.h (ADUM fork, adum_path = ON):
  - here -> robot: COMMAND_INT command 61310, param1 = action (1 corner, 2 obstacle, 3 clear obstacles, 4 aircraft,
    5 clear aircraft, 6 goal, 7 send all, 8 save, 9 plan now, 10 local test mode on/off, 11 local field: param2/3 =
    size x/y m, x/y = rover start mm). frame 0: x/y = lat/lon degE7, param4 = heading.
    frame 1: x/y = field mm, param4 = field angle.
  - robot -> here: DEBUG_FLOAT_ARRAY "path_stat" (2 Hz), "path_obs" and "path_dots" (after every plan).

The map is north-up: field points are turned into metres north and east of field corner 1.
In the robot's local test mode (INAV adum_path local on, no GPS) the field is measured from the arming point instead:
the map then has the rover's forward direction at arming (+x) up and +y to the left, and the antenna is not shown.
Everything is then placed at field x / y (click the map), and "Plan from x / y" plans from a field point.
"""
from __future__ import annotations

import collections
import math
import threading
import time

from PySide6 import QtCore, QtGui, QtWidgets

CMD_ADUM_PATH = 61310
ANSWER_TIMEOUT_S = 1.0          # no COMMAND_ACK after this: the command or its answer was lost on the radio.
                                # Nothing is sent again by itself: the user sends it again.
FRAME_GPS, FRAME_FIELD = 0, 1
ACTION = {"corner": 1, "obstacle": 2, "clear_obstacles": 3, "aircraft": 4, "clear_aircraft": 5, "goal": 6,
          "send": 7, "save": 8, "plan": 9, "local": 10, "local_field": 11}
CM_PER_E7 = 1.113195            # INAV: cm per 1e-7 degree of latitude
PLAN_STATUS = ["idle", "running", "OK", "bad config", "start blocked", "goal blocked", "no path", "route too long",
               "no smooth path", "path too long"]
TRIGGER = ["off", "no field", "no goal", "waiting for EKF (READY, or armed in local mode)", "planned"]
DRIVE = ["off", "waiting", "DRIVING", "TURNING", "PARKED", "NO PATH", "STOPPED"]
ACK = {0: "accepted", 1: "temporarily rejected", 2: "denied (armed or adum_path OFF)", 3: "unsupported",
       4: "failed (no field, list full or bad numbers)"}


class PathData:
    """What the robot sent last: status, obstacles and path dots. Filled from the reader thread."""

    def __init__(self):
        """Start empty."""
        self.lock = threading.Lock()
        self.status: list[float] | None = None
        self.status_time = 0.0
        self.obstacles: dict[int, tuple] = {}
        self.obstacle_rev: dict[int, int] = {}      # scene revision each obstacle came with (newer INAV only)
        self.obstacle_count = 0
        self.obstacles_time = 0.0
        self.config: list[float] | None = None     # "path_cfg": the 4 corner settings (newer INAV only)
        self.config_time = 0.0
        self.dots: dict[int, tuple[float, float]] = {}
        self.dot_count = 0
        self.dots_plan = -1
        self.last_ack: tuple[float, int] | None = None
        self.ack_count = 0              # COMMAND_ACKs of path commands so far: a new one answers the command in flight
        self.boot_us: int | None = None     # robot uptime from path_stat; going backwards = it rebooted
        self.reboots = 0

    def on_message(self, msg) -> None:
        """MAVLink listener (reader thread): keep the path messages and the ADUM path COMMAND_ACKs."""
        kind = msg.get_type()
        if kind == "COMMAND_ACK" and msg.command == CMD_ADUM_PATH:
            with self.lock:
                self.last_ack = (time.monotonic(), msg.result)
                self.ack_count += 1
            return
        if kind != "DEBUG_FLOAT_ARRAY":
            return
        data = list(msg.data)
        if not all(math.isfinite(v) for v in data[:3]):
            return      # not from this firmware: the counters are always numbers
        with self.lock:
            if msg.name == "path_stat":
                boot_us = int(getattr(msg, "time_usec", 0) or 0)
                if self.boot_us is not None and boot_us and boot_us + 2_000_000 < self.boot_us:
                    self.reboots += 1
                if boot_us:
                    self.boot_us = boot_us
                self.status = data
                self.status_time = time.monotonic()
                # A newer plan (data[0]), or a plan without dots (data[4]): the route drawn so far is old.
                if int(data[0]) != self.dots_plan or not data[4] > 0:
                    self.dots = {}
                    self.dot_count = 0
            elif msg.name == "path_obs":
                first, count = int(data[0]), int(data[1])
                rev = int(data[37]) if len(data) > 37 and math.isfinite(data[37]) else 0
                if first == 0:
                    self.obstacles = {}
                    self.obstacle_rev = {}
                self.obstacle_count = count
                self.obstacles_time = time.monotonic()
                for i in range(7):
                    if first + i < count:
                        self.obstacles[first + i] = tuple(data[2 + 5 * i:7 + 5 * i])
                        self.obstacle_rev[first + i] = rev
            elif msg.name == "path_cfg":
                self.config = data
                self.config_time = time.monotonic()
            elif msg.name == "path_dots":
                plan, first, count = int(data[0]), int(data[1]), int(data[2])
                if plan != self.dots_plan or first == 0:
                    self.dots = {}
                    self.dots_plan = plan
                self.dot_count = count
                for i in range(18):
                    if first + i < count:
                        self.dots[first + i] = (data[3 + 2 * i], data[4 + 2 * i])


def pieces_of_route(dots: list) -> list[list[tuple[float, float]]]:
    """Split the route where a dot is missing (None) or not a number, so no line joins across a gap."""
    pieces, piece = [], []
    for dot in dots:
        if dot is None or not finite(*dot):
            if piece:
                pieces.append(piece)
            piece = []
        else:
            piece.append(dot)
    if piece:
        pieces.append(piece)
    return pieces


def split_e7(degrees_e7: int) -> tuple[float, float]:
    """Degrees x 10^7 -> (high, low) the way INAV packs them into path_stat (C division and remainder)."""
    high = int(degrees_e7 / 10000)
    return float(high), float(degrees_e7 - high * 10000)


class Field:
    """The robot's field from path_stat: corner 1 and the x / y directions, to turn GPS into field metres."""

    def __init__(self, status: list[float]):
        """Read the field part of a path_stat array (indexes 18-27)."""
        self.size_x, self.size_y = status[18], status[19]
        self.x_north, self.x_east, self.y_north, self.y_east = status[20:24]
        self.lat_e7 = int(status[24]) * 10000 + int(status[25])
        self.lon_e7 = int(status[26]) * 10000 + int(status[27])

    @classmethod
    def local(cls, size_x: float, size_y: float) -> "Field":
        """A local test field the way INAV makes it: x = forward at arming (drawn up), y = left."""
        status = [0.0] * 28
        status[18:24] = [size_x, size_y, 1.0, 0.0, 0.0, -1.0]
        return cls(status)

    @classmethod
    def north_east(cls, lat_deg: float, lon_deg: float) -> "Field":
        """A plain map frame at a GPS point: x = metres north, y = metres east, no size (GPS setup view)."""
        status = [0.0] * 28
        status[20:24] = [1.0, 0.0, 0.0, 1.0]
        status[24:28] = [*split_e7(round(lat_deg * 1e7)), *split_e7(round(lon_deg * 1e7))]
        return cls(status)

    def from_gps(self, lat_deg: float, lon_deg: float) -> tuple[float, float]:
        """GPS degrees -> field x, y in metres, the way INAV does it."""
        north = (round(lat_deg * 1e7) - self.lat_e7) * CM_PER_E7 / 100
        east = (round(lon_deg * 1e7) - self.lon_e7) * CM_PER_E7 * math.cos(self.lat_e7 * 1e-7 * math.pi / 180) / 100
        return north * self.x_north + east * self.x_east, north * self.y_north + east * self.y_east

    def to_north_east(self, x: float, y: float) -> tuple[float, float]:
        """Field x, y -> metres north and east of corner 1 (the axes are at right angles)."""
        return x * self.x_north + y * self.y_north, x * self.x_east + y * self.y_east

    def heading_of(self, field_angle_deg: float) -> float:
        """A field angle (from x toward y) -> compass heading, clockwise from north."""
        a = math.radians(field_angle_deg)
        north, east = self.to_north_east(math.cos(a), math.sin(a))
        return math.degrees(math.atan2(east, north)) % 360


def field_from_corners(corners: dict[int, tuple[float, float]]) -> tuple[Field | None, float, str]:
    """The field INAV would make from 4 GPS corners {0..3: (lat, lon)}: (field, corner 3 miss in m, problem).

    Same rules as adumPathFieldFromCorners: every edge at least 0.5 m, all turns the same way (no crossed or
    concave field); x from corner 1 to 2, y toward corner 4 at a right angle, sizes = mean of opposite edges.
    """
    if any(i not in corners for i in range(4)):
        return None, 0.0, "needs all 4 corners"
    frame = Field.north_east(*corners[0])
    north, east = zip(*(frame.from_gps(*corners[i]) for i in range(4)))
    turn_sign = 0.0
    for i in range(4):
        nxt, after = (i + 1) % 4, (i + 2) % 4
        edge_n, edge_e = north[nxt] - north[i], east[nxt] - east[i]
        if math.hypot(edge_n, edge_e) < 0.5:
            return None, 0.0, f"edge {i + 1}-{nxt + 1} is shorter than 0.5 m"
        turn = edge_n * (east[after] - east[nxt]) - edge_e * (north[after] - north[nxt])
        if i == 0:
            turn_sign = turn
        if turn == 0 or (turn > 0) != (turn_sign > 0):
            return None, 0.0, "corners are crossed or not in order around the field"
    edge12 = math.hypot(north[1], east[1])
    x_n, x_e = north[1] / edge12, east[1] / edge12
    along = north[3] * x_n + east[3] * x_e
    y_n, y_e = north[3] - along * x_n, east[3] - along * x_e
    y_len = math.hypot(y_n, y_e)
    if y_len < 0.5:
        return None, 0.0, "corner 4 is on the line through corners 1 and 2"
    y_n, y_e = y_n / y_len, y_e / y_len
    size_x = (edge12 + math.hypot(north[2] - north[3], east[2] - east[3])) / 2
    size_y = (math.hypot(north[3], east[3]) + math.hypot(north[2] - north[1], east[2] - east[1])) / 2
    miss = math.hypot(north[2] - (size_x * x_n + size_y * y_n), east[2] - (size_x * x_e + size_y * y_e))
    status = [0.0] * 28
    status[18:24] = [size_x, size_y, x_n, x_e, y_n, y_e]
    status[24:28] = [*split_e7(frame.lat_e7), *split_e7(frame.lon_e7)]
    return Field(status), miss, ""


def has_readback(status: list[float] | None) -> bool:
    """True when the robot's INAV sends the read-back fields (scene revision, sizes; path_cfg). Older INAV sends
    zeros there; the robot radius (data[42]) is never 0 in newer INAV."""
    return bool(status) and len(status) > 45 and math.isfinite(status[42]) and status[42] > 0


def corners_of_config(config: list[float] | None) -> dict[int, tuple[float, float]]:
    """The corner settings in a path_cfg array as {0..3: (lat, lon) degrees}; unset corners are left out."""
    out = {}
    if not config or len(config) < 16:
        return out
    for i in range(4):
        values = config[4 * i:4 * i + 4]
        if finite(*values):
            lat_e7 = int(values[0]) * 10000 + int(values[1])
            lon_e7 = int(values[2]) * 10000 + int(values[3])
            out[i] = (lat_e7 * 1e-7, lon_e7 * 1e-7)
    return out


def distance_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    """Ground distance between two (lat, lon) points in metres (flat earth, fine within a field)."""
    north = (b[0] - a[0]) * 1e7 * CM_PER_E7 / 100
    east = (b[1] - a[1]) * 1e7 * CM_PER_E7 * math.cos(math.radians(a[0])) / 100
    return math.hypot(north, east)


def same_rect(a: tuple, b: tuple, place_m: float = 0.05, size_m: float = 0.01, angle_deg: float = 1.0,
              period: float = 180.0) -> bool:
    """True when two rectangles (x, y, length, width, angle) are the same within the given tolerances. Positions
    sent as GPS are turned into field metres twice (here and on the robot), hence 5 cm. An obstacle looks the
    same every 180 degrees; for the aircraft (nose) pass period=360."""
    if not (finite(*a) and finite(*b)):
        return False
    turn = abs((a[4] - b[4] + period / 2) % period - period / 2)
    return (math.hypot(a[0] - b[0], a[1] - b[1]) <= place_m and abs(a[2] - b[2]) <= size_m
            and abs(a[3] - b[3]) <= size_m and turn <= angle_deg)


def scrolling(widget: QtWidgets.QWidget, sideways: bool = False) -> QtWidgets.QScrollArea:
    """The widget in a scroll area that only scrolls when the window is too small for it (sideways too, if
    asked: for text that cannot wrap)."""
    area = QtWidgets.QScrollArea()
    area.setWidgetResizable(True)
    area.setFrameShape(QtWidgets.QFrame.NoFrame)
    area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded if sideways else QtCore.Qt.ScrollBarAlwaysOff)
    area.setWidget(widget)
    return area


def finite(*values) -> bool:
    """True when every value is a normal number (not NaN or infinity)."""
    return all(math.isfinite(v) for v in values)


def field_of(status: list[float] | None) -> Field | None:
    """The field of a path_stat array, or None when it has none or its numbers are not usable."""
    if not status or status[17] != 1:
        return None
    if not finite(*status[18:28]) or not (status[18] > 0 and status[19] > 0):
        return None
    return Field(status)


def rect_corners(x, y, length, width, angle_deg):
    """The 4 corners of a rectangle given by centre, size and field angle, in field metres."""
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    out = []
    for dl, dw in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        lx, ly = dl * length / 2, dw * width / 2
        out.append((x + lx * c - ly * s, y + lx * s + ly * c))
    return out


def grid_step(span_m: float, lines: int = 10) -> float:
    """A round grid spacing in metres that puts at most about `lines` lines across span_m."""
    for step in (0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20, 50, 100, 200):
        if span_m / step <= lines:
            return step
    return 500.0


# Colours of the map, also used by its legend.
COLORS = {
    "field": "#444444", "grid": "#e6e6e6", "obstacle": "#c03a3a", "keepout": "#d64545", "aircraft": "#28407a",
    "goal": "#8a2be2", "route": "#2e9e4f", "rover": "#000000", "antenna": "#d98a1c", "start": "#777777",
    "preview": "#e07b00",
}


class PathMap(QtWidgets.QWidget):
    """North-up drawing of the field, obstacles, aircraft, goal, planned path, rover (EKF) and antenna (GPS).

    Drawn from what the robot reports. Dashed orange is a preview of what this window would send (local field from
    the boxes, the item in the Add form); it is not on the robot yet. Without a field from the robot the local field
    from the boxes is drawn instead, so the layout can be checked before anything is sent.
    """

    def __init__(self, parent=None):
        """Empty map; on_click(x, y) is called with field metres when the map is clicked."""
        super().__init__(parent)
        self.setMinimumSize(280, 280)
        self.field: Field | None = None
        self.status: list[float] | None = None
        self.local = False
        self.obstacles: list[tuple] = []
        self.dots: list[tuple[float, float] | None] = []     # None: not received
        self.antenna: tuple[float, float] | None = None
        self.robot_radius = 0.10        # INAV adum_path_robot_radius, metres (drawing only)
        self.margin = 0.06              # INAV adum_path_margin, metres (drawing only)
        self.show_keepout = True
        self.preview_field: Field | None = None
        self.preview_start: tuple[float, float] | None = None
        self.preview_item: tuple | None = None     # (kind, x, y, length, width, angle)
        self.gps_setup = False          # robot in GPS mode without a field: show the corner setup view
        self.gps_corners: dict[int, tuple[float, float]] = {}     # corners sent from this window, (lat, lon)
        self.antenna_gps: tuple[float, float] | None = None       # antenna (lat, lon), also without a field
        # Per corner: "sending" (no answer yet), "set" (robot accepted, not saved), "saved", "failed" (refused),
        # "noanswer" (maybe set, maybe not), "lost" (robot rebooted before Save). No state counts as set.
        self.corner_state: dict[int, str] = {}
        self._setup_frame: Field | None = None
        self.on_click = None
        self._scale = 1.0
        self._origin = QtCore.QPointF(0, 0)

    # ---- geometry -------------------------------------------------------------------------------------------
    def frame(self) -> Field | None:
        """The frame the map is drawn in: the robot's field; in GPS setup the field from the corners sent here
        (or a plain north / east frame); else the preview from the local field boxes."""
        if self.field:
            return self.field
        if self.gps_setup:
            return self.corner_field()[0] or self._setup_frame
        return self.preview_field

    def corner_field(self) -> tuple[Field | None, float, str]:
        """The field the corners sent from this window make (GPS setup only)."""
        if not self.gps_setup:
            return None, 0.0, ""
        return field_from_corners(self.confirmed_corners())

    def confirmed_corners(self) -> dict[int, tuple[float, float]]:
        """The corners the robot accepted (set or saved)."""
        return {i: c for i, c in self.gps_corners.items() if self.corner_state.get(i, "set") in ("set", "saved")}

    def _corner_legend(self) -> list[tuple[str, str, str]]:
        """Legend lines for the corner states on the map."""
        names = {"sending": ("start", "corner sent, waiting for the robot"),
                 "set": ("preview", "corner set on the robot (not saved yet)"),
                 "saved": ("preview", "corner set and saved on the robot"),
                 "failed": ("keepout", "corner NOT set: the robot refused it"),
                 "noanswer": ("keepout", "corner: no answer, maybe not set - send it again"),
                 "lost": ("keepout", "corner gone: robot rebooted before Save")}
        present = {self.corner_state.get(i, "set") for i in self.gps_corners}
        return [("ringfill" if k == "saved" else "ring", names[k][0], names[k][1]) for k in names if k in present]

    def _robot_local_start(self) -> tuple[float, float] | None:
        """Where the robot puts the rover at arming in local mode, or None."""
        st = self.status
        if self.local and st and len(st) >= 40 and finite(*st[38:40]):
            return st[38], st[39]
        return None

    def _preview_field_shown(self) -> bool:
        """True when the local field from the boxes differs from what the robot uses, so it is drawn dashed."""
        if not self.preview_field or self.gps_setup:
            return False
        if not self.field:
            return True
        if not self.local:
            return False        # GPS field: the local boxes are another frame
        return (abs(self.preview_field.size_x - self.field.size_x) > 0.005
                or abs(self.preview_field.size_y - self.field.size_y) > 0.005)

    def _preview_start_shown(self) -> bool:
        """True when the rover start from the boxes is worth drawing (dashed) next to the robot's."""
        if not self.preview_start or self.gps_setup or not (self.local or not self.field):
            return False
        robot = self._robot_local_start()
        return not robot or abs(robot[0] - self.preview_start[0]) > 0.005 or abs(robot[1] - self.preview_start[1]) > 0.005

    def _layout(self) -> None:
        """Fit the field (plus 0.5 m) into the widget, leaving room for the edge labels."""
        f = self.frame()
        corners = [f.to_north_east(x, y) for x, y in ((0, 0), (f.size_x, 0), (f.size_x, f.size_y), (0, f.size_y))]
        if self._preview_field_shown() and f is not self.preview_field:
            p = self.preview_field
            corners += [f.to_north_east(x, y) for x, y in ((p.size_x, 0), (p.size_x, p.size_y), (0, p.size_y))]
        corners += [f.to_north_east(x, y) for x, y in self._extra_points() if abs(x) < 1000 and abs(y) < 1000]
        norths = [n for n, _ in corners]
        easts = [e for _, e in corners]
        span = max(max(norths) - min(norths), max(easts) - min(easts)) + 1.0
        self._scale = (min(self.width(), self.height()) - 60) / span
        mid_n, mid_e = (max(norths) + min(norths)) / 2, (max(easts) + min(easts)) / 2
        self._origin = QtCore.QPointF(self.width() / 2 - mid_e * self._scale, self.height() / 2 + mid_n * self._scale)

    def _antenna_xy(self) -> tuple[float, float] | None:
        """The antenna in the drawn frame: from the robot's field, or from the corner field in GPS setup."""
        if self.antenna:
            return self.antenna
        f = self.frame()
        if self.gps_setup and self.antenna_gps and f:
            return f.from_gps(*self.antenna_gps)
        return None

    def _extra_points(self) -> list[tuple[float, float]]:
        """Frame points besides the field that should be on screen: antenna, rover and the corners sent here."""
        f, st = self.frame(), self.status
        points = []
        antenna = self._antenna_xy()
        if antenna:
            points.append(antenna)
        if st and finite(st[6], st[7]):
            points.append((st[6], st[7]))
        if self.gps_setup:
            points += [f.from_gps(*c) for c in self.gps_corners.values()]
        return points

    def to_screen(self, x: float, y: float) -> QtCore.QPointF:
        """Field metres -> widget pixels (north up, east right)."""
        north, east = self.frame().to_north_east(x, y)
        return QtCore.QPointF(self._origin.x() + east * self._scale, self._origin.y() - north * self._scale)

    def to_field(self, point: QtCore.QPointF) -> tuple[float, float]:
        """Widget pixels -> field metres."""
        east = (point.x() - self._origin.x()) / self._scale
        north = (self._origin.y() - point.y()) / self._scale
        f = self.frame()
        return north * f.x_north + east * f.x_east, north * f.y_north + east * f.y_east

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt name
        """A click hands the field point to on_click."""
        if self.frame() and self.on_click and not self.gps_setup:
            self.on_click(*self.to_field(event.position()))

    # ---- drawing helpers ------------------------------------------------------------------------------------
    def _polygon(self, painter, points, pen, brush=None) -> None:
        """Draw a closed polygon given in field metres."""
        painter.setPen(pen)
        painter.setBrush(brush or QtCore.Qt.NoBrush)
        painter.drawPolygon(QtGui.QPolygonF([self.to_screen(x, y) for x, y in points]))

    @staticmethod
    def _pen(color: str, width: float = 1, dashed: bool = False) -> QtGui.QPen:
        """A pen of a map colour name or hex colour."""
        pen = QtGui.QPen(QtGui.QColor(COLORS.get(color, color)), width)
        if dashed:
            pen.setStyle(QtCore.Qt.DashLine)
        return pen

    @staticmethod
    def _fill(color: str, alpha: int) -> QtGui.QColor:
        """A see-through fill of a map colour."""
        c = QtGui.QColor(COLORS.get(color, color))
        c.setAlpha(alpha)
        return c

    def _text(self, painter, point: QtCore.QPointF, text: str, color: str = "field", size: int = 9,
              bold: bool = False) -> None:
        """Text centred on a widget point, on a light backing so it stays readable over lines."""
        font = painter.font()
        font.setPointSize(size)
        font.setBold(bold)
        painter.setFont(font)
        metrics = QtGui.QFontMetricsF(font)
        lines = text.split("\n")
        w = max(metrics.horizontalAdvance(line) for line in lines) + 6
        h = metrics.height() * len(lines) + 2
        box = QtCore.QRectF(point.x() - w / 2, point.y() - h / 2, w, h)
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor(255, 255, 255, 190))
        painter.drawRoundedRect(box, 3, 3)
        painter.setPen(QtGui.QColor(COLORS.get(color, color)))
        painter.drawText(box, QtCore.Qt.AlignCenter, text)

    def _outward(self, point: QtCore.QPointF, centre: QtCore.QPointF, pixels: float) -> QtCore.QPointF:
        """A point moved `pixels` further away from the centre."""
        d = point - centre
        length = math.hypot(d.x(), d.y()) or 1.0
        return point + QtCore.QPointF(d.x() / length * pixels, d.y() / length * pixels)

    def _arrow(self, painter, start: QtCore.QPointF, end: QtCore.QPointF) -> None:
        """A line with an arrow head at end (pen already set)."""
        painter.drawLine(start, end)
        a = math.atan2(end.y() - start.y(), end.x() - start.x())
        for side in (-1, 1):
            b = a + math.pi + side * 0.45
            painter.drawLine(end, end + QtCore.QPointF(8 * math.cos(b), 8 * math.sin(b)))

    def _cross(self, painter, centre: QtCore.QPointF, size: float = 6) -> None:
        """An X mark (pen already set)."""
        painter.drawLine(centre + QtCore.QPointF(-size, -size), centre + QtCore.QPointF(size, size))
        painter.drawLine(centre + QtCore.QPointF(-size, size), centre + QtCore.QPointF(size, -size))

    def _rover_shape(self, painter, x: float, y: float, angle_deg: float, color: str, dashed: bool) -> None:
        """The rover to scale: its circle (adum_path_robot_radius) and a heading line."""
        painter.setPen(self._pen(color, 2, dashed))
        painter.setBrush(QtCore.Qt.NoBrush)
        r = max(self.robot_radius * self._scale, 4)
        centre = self.to_screen(x, y)
        painter.drawEllipse(centre, r, r)
        if math.isfinite(angle_deg):
            a = math.radians(angle_deg)
            reach = max(self.robot_radius * 1.6, 8 / self._scale)
            self._arrow(painter, centre, self.to_screen(x + reach * math.cos(a), y + reach * math.sin(a)))

    def _rect_item(self, painter, rect: tuple, color: str, label: str, dashed: bool = False,
                   nose: bool = False, keepout: bool = False) -> None:
        """An obstacle or aircraft rectangle with its keep-out zone, label and size."""
        x, y, length, width, angle = rect
        if keepout and self.show_keepout:
            grow = self.robot_radius + self.margin
            self._polygon(painter, rect_corners(x, y, length + 2 * grow, width + 2 * grow, angle),
                          self._pen("keepout", 1, True), self._fill("keepout", 25))
        self._polygon(painter, rect_corners(x, y, length, width, angle), self._pen(color, 2 if nose else 1, dashed),
                      None if dashed else self._fill(color, 90))
        if nose:
            a = math.radians(angle)
            painter.setPen(self._pen(color, 2, dashed))
            self._arrow(painter, self.to_screen(x, y),
                        self.to_screen(x + length / 2 * math.cos(a), y + length / 2 * math.sin(a)))
        small = min(length, width) * self._scale < 34
        text = label if small else f"{label}\n{length:.2f} x {width:.2f} m"
        self._text(painter, self.to_screen(x, y) + (QtCore.QPointF(0, -14) if small else QtCore.QPointF(0, 0)),
                   text, color, 8)

    def _legend(self, painter, entries: list[tuple[str, str, str]]) -> None:
        """A key in the top-left corner: (kind of mark, colour, text)."""
        font = painter.font()
        font.setPointSize(8)
        font.setBold(False)
        painter.setFont(font)
        metrics = QtGui.QFontMetricsF(font)
        row = metrics.height() + 3
        w = max(metrics.horizontalAdvance(t) for _, _, t in entries) + 38
        box = QtCore.QRectF(6, 6, w, row * len(entries) + 8)
        painter.setPen(QtGui.QColor("#cccccc"))
        painter.setBrush(QtGui.QColor(255, 255, 255, 220))
        painter.drawRoundedRect(box, 4, 4)
        for i, (mark, color, text) in enumerate(entries):
            cy = box.top() + 4 + row * i + row / 2
            sample = QtCore.QRectF(box.left() + 8, cy - 5, 18, 10)
            mid = sample.center()
            if mark == "fill":
                painter.setPen(self._pen(color, 1))
                painter.setBrush(self._fill(color, 90))
                painter.drawRect(sample)
            elif mark == "dash":
                painter.setPen(self._pen(color, 1.5, True))
                painter.setBrush(self._fill(color, 25) if color == "keepout" else QtCore.Qt.NoBrush)
                painter.drawRect(sample)
            elif mark == "line":
                painter.setPen(self._pen(color, 2))
                painter.drawLine(sample.left(), mid.y(), sample.right(), mid.y())
            elif mark == "cross":
                painter.setPen(self._pen(color, 2))
                self._cross(painter, mid, 4)
            elif mark == "circle":
                painter.setPen(self._pen(color, 2))
                painter.setBrush(QtCore.Qt.NoBrush)
                painter.drawEllipse(mid, 5, 5)
            elif mark in ("ring", "ringfill"):
                painter.setPen(self._pen(color, 2))
                painter.setBrush(self._fill(color, 110) if mark == "ringfill" else QtGui.QColor("#ffffff"))
                painter.drawEllipse(mid, 5, 5)
            elif mark == "dot":
                painter.setPen(QtCore.Qt.NoPen)
                painter.setBrush(QtGui.QColor(COLORS[color]))
                painter.drawEllipse(mid, 4, 4)
            elif mark == "diamond":
                painter.setPen(self._pen(color, 2))
                painter.setBrush(QtCore.Qt.NoBrush)
                painter.drawPolygon(QtGui.QPolygonF([mid + QtCore.QPointF(0, -5), mid + QtCore.QPointF(5, 0),
                                                     mid + QtCore.QPointF(0, 5), mid + QtCore.QPointF(-5, 0)]))
            painter.setPen(QtGui.QColor("#333333"))
            painter.drawText(QtCore.QPointF(box.left() + 32, cy + metrics.ascent() / 2 - 1), text)

    def _scale_bar(self, painter, step: float) -> None:
        """A bar one grid step long in the bottom-left corner."""
        pixels = step * self._scale
        y = self.height() - 14
        painter.setPen(self._pen("field", 2))
        painter.drawLine(QtCore.QPointF(12, y), QtCore.QPointF(12 + pixels, y))
        for x in (12, 12 + pixels):
            painter.drawLine(QtCore.QPointF(x, y - 4), QtCore.QPointF(x, y + 4))
        label = f"{step:g} m  (grid)"
        font = painter.font()
        font.setPointSize(8)
        painter.setFont(font)
        painter.drawText(QtCore.QPointF(18 + pixels, y + 4), label)

    # ---- paint ----------------------------------------------------------------------------------------------
    def paintEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Draw the field with grid, sizes and axes, then everything on it, then the legend."""
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.fillRect(self.rect(), QtGui.QColor("#fafafa"))
        if self.gps_setup and not self.corner_field()[0]:
            self._paint_gps_setup(painter)
            return
        f = self.frame()
        if not f:
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, "no field yet: set the 4 corners or a local field")
            return
        self._layout()
        st = self.status
        from_robot = self.field is not None
        legend: list[tuple[str, str, str]] = []
        if self.gps_setup:
            self._text(painter, QtCore.QPointF(self.width() / 2, self.height() - 34),
                       f"field from the 4 corners sent here; the robot does not report it yet"
                       f"   (corner 3 is {self.corner_field()[1]:.2f} m off a perfect rectangle)", "preview", 9)

        # Field: grid, outline, sizes, corner names and the x / y axes.
        step = grid_step(max(f.size_x, f.size_y))
        painter.setPen(self._pen("grid", 1))
        k = step
        while k < f.size_x - 1e-6:
            painter.drawLine(self.to_screen(k, 0), self.to_screen(k, f.size_y))
            k += step
        k = step
        while k < f.size_y - 1e-6:
            painter.drawLine(self.to_screen(0, k), self.to_screen(f.size_x, k))
            k += step
        corners = [(0, 0), (f.size_x, 0), (f.size_x, f.size_y), (0, f.size_y)]
        self._polygon(painter, corners, self._pen("field" if from_robot else "preview", 2, not from_robot))
        legend.append(("line" if from_robot else "dash", "field" if from_robot else "preview",
                       "field (robot)" if from_robot else
                       "field from the corners sent here" if self.gps_setup else "field preview (boxes, not sent)"))
        centre = self.to_screen(f.size_x / 2, f.size_y / 2)
        if not self.gps_setup:      # in GPS setup the rings of the corners sent here carry the numbers
            for (cx, cy), name in zip(corners, ("1 (0,0)", "2", "3", "4")):
                self._text(painter, self._outward(self.to_screen(cx, cy), centre, 16), name, "field", 8)
        # Dimension arrows just outside the two edges from corner 1: the +x / +y direction and the size.
        self._dimension(painter, (0, 0), (f.size_x, 0), centre, f"+x  {f.size_x:.2f} m")
        self._dimension(painter, (0, 0), (0, f.size_y), centre, f"+y  {f.size_y:.2f} m")
        if from_robot and self._preview_field_shown():
            p = self.preview_field
            self._polygon(painter, [(0, 0), (p.size_x, 0), (p.size_x, p.size_y), (0, p.size_y)],
                          self._pen("preview", 2, True))
            self._text(painter, self.to_screen(p.size_x, p.size_y / 2) + QtCore.QPointF(0, -12),
                       f"boxes {p.size_x:.2f} x {p.size_y:.2f} m (not sent)", "preview", 8)
            legend.append(("dash", "preview", "local field in the boxes (not sent)"))

        # Obstacles and aircraft (with the keep-out the planner adds), goal, route.
        shown = [(i, o) for i, o in enumerate(self.obstacles) if finite(*o)]
        for i, o in shown:
            self._rect_item(painter, o, "obstacle", f"#{i + 1}", keepout=True)
        if shown:
            legend.append(("fill", "obstacle", f"obstacle ({len(shown)})"))
        aircraft = st[28:33] if st and finite(*st[28:33]) else None
        if aircraft:
            self._rect_item(painter, tuple(aircraft), "aircraft", "aircraft", nose=True, keepout=True)
            legend.append(("fill", "aircraft", "aircraft (arrow = nose)"))
        if (shown or aircraft) and self.show_keepout:
            legend.append(("dash", "keepout", f"keep-out: rover {self.robot_radius:.2f} + margin {self.margin:.2f} m"))
        pieces = pieces_of_route(self.dots)
        painter.setPen(self._pen("route", 2))
        for piece in pieces:
            if len(piece) > 1:
                painter.drawPolyline(QtGui.QPolygonF([self.to_screen(x, y) for x, y in piece]))
        if any(len(p) > 1 for p in pieces):
            legend.append(("line", "route", "planned route"))
        if st and finite(st[9], st[10]):
            p = self.to_screen(st[9], st[10])
            painter.setPen(self._pen("goal", 2.5))
            self._cross(painter, p, 7)
            self._text(painter, p + QtCore.QPointF(0, 16), "goal", "goal", 8)
            legend.append(("cross", "goal", "goal"))

        # Rover start (local mode), antenna (GPS), rover (EKF), and the item the Add form would send.
        start = self._robot_local_start()
        if start:
            self._start_mark(painter, start, False)
            legend.append(("diamond", "start", "rover at arming (local)"))
        if self._preview_start_shown():
            self._start_mark(painter, self.preview_start, True)
            legend.append(("diamond", "preview", "rover at arming in the boxes (not sent)"))
        if self.gps_setup:
            for i, corner in sorted(self.gps_corners.items()):
                self._corner_mark(painter, self.to_screen(*f.from_gps(*corner)), i)
            legend += self._corner_legend()
        antenna = self._antenna_xy()
        if antenna:
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(QtGui.QColor(COLORS["antenna"]))
            painter.drawEllipse(self.to_screen(*antenna), 4, 4)
            legend.append(("dot", "antenna", "antenna (GPS)"))
        if st and finite(st[6], st[7]):
            self._rover_shape(painter, st[6], st[7], st[8], "rover", False)
            legend.append(("circle", "rover", f"rover (EKF), radius {self.robot_radius:.2f} m"))
        if self.preview_item:
            self._preview(painter, self.preview_item)
            legend.append(("dash", "preview", f"{self.preview_item[0]} in the Add form (not sent)"))
        if not self.local:
            self._north_arrow(painter)
        self._scale_bar(painter, step)
        self._legend(painter, legend)

    def _north_arrow(self, painter) -> None:
        """An N arrow in the top-right corner (the map is north-up)."""
        top = QtCore.QPointF(self.width() - 24, 40)
        painter.setPen(self._pen("field", 2))
        self._arrow(painter, top + QtCore.QPointF(0, 26), top)
        self._text(painter, top + QtCore.QPointF(0, -10), "N", "field", 9, True)

    def _corner_mark(self, painter, point: QtCore.QPointF, index: int) -> None:
        """A corner sent from this window: a ring with its number, coloured by what the robot answered."""
        state = self.corner_state.get(index, "set")
        color = {"sending": "start", "failed": "keepout", "noanswer": "keepout", "lost": "keepout"}.get(state,
                                                                                                         "preview")
        painter.setPen(self._pen(color, 2, state == "sending"))
        painter.setBrush(self._fill("preview", 110) if state == "saved" else QtGui.QColor(255, 255, 255, 220))
        painter.drawEllipse(point, 9, 9)
        mark = {"failed": "!", "lost": "!", "noanswer": "?"}.get(state, "")
        self._text(painter, point, str(index + 1) + mark, color, 8, True)

    def _paint_gps_setup(self, painter) -> None:
        """GPS mode, no field on the robot yet: a north-up map in metres with the antenna and the corners sent
        from this window, joined in order, with their distances."""
        ref = self.gps_corners.get(0) or next((self.gps_corners[i] for i in sorted(self.gps_corners)), None) \
            or self.antenna_gps
        if not ref:
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter,
                             "GPS mode: the robot has no field and no antenna position yet\n"
                             "(robot GPS needs a 3D fix; then walk the antenna to each corner and press Set = antenna)")
            return
        self._setup_frame = Field.north_east(*ref)
        f = self._setup_frame
        points = {i: f.from_gps(*c) for i, c in self.gps_corners.items()}
        antenna = f.from_gps(*self.antenna_gps) if self.antenna_gps else None
        every = list(points.values()) + ([antenna] if antenna else [])
        norths, easts = [n for n, _ in every], [e for _, e in every]
        span = max(max(norths) - min(norths), max(easts) - min(easts), 10.0) + 4.0
        self._scale = (min(self.width(), self.height()) - 60) / span
        mid_n, mid_e = (max(norths) + min(norths)) / 2, (max(easts) + min(easts)) / 2
        self._origin = QtCore.QPointF(self.width() / 2 - mid_e * self._scale, self.height() / 2 + mid_n * self._scale)

        # Grid over the whole widget, in metres from the reference point.
        step = grid_step(span)
        painter.setPen(self._pen("grid", 1))
        east_lo = (0 - self._origin.x()) / self._scale
        east_hi = (self.width() - self._origin.x()) / self._scale
        north_lo = (self._origin.y() - self.height()) / self._scale
        north_hi = self._origin.y() / self._scale
        k = math.floor(east_lo / step) * step
        while k <= east_hi:
            painter.drawLine(self.to_screen(north_lo, k), self.to_screen(north_hi, k))
            k += step
        k = math.floor(north_lo / step) * step
        while k <= north_hi:
            painter.drawLine(self.to_screen(k, east_lo), self.to_screen(k, east_hi))
            k += step

        # Corners in order 1-2-3-4-1 where both ends are set, with the edge lengths.
        painter.setPen(self._pen("preview", 2, True))
        for i in range(4):
            j = (i + 1) % 4
            if i in points and j in points and (j != 0 or len(points) == 4):
                a, b = self.to_screen(*points[i]), self.to_screen(*points[j])
                painter.drawLine(a, b)
                length = math.hypot(points[j][0] - points[i][0], points[j][1] - points[i][1])
                self._text(painter, (a + b) / 2, f"{length:.2f} m", "preview", 8)
                painter.setPen(self._pen("preview", 2, True))
        for i, point in sorted(points.items()):
            self._corner_mark(painter, self.to_screen(*point), i)
        legend = self._corner_legend()
        if antenna:
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(QtGui.QColor(COLORS["antenna"]))
            c = self.to_screen(*antenna)
            painter.drawEllipse(c, 5, 5)
            self._text(painter, c + QtCore.QPointF(0, 16), "antenna", "antenna", 8)
            legend.append(("dot", "antenna", "antenna (GPS)"))

        # North arrow, what is missing, scale and key.
        self._north_arrow(painter)
        confirmed = self.confirmed_corners()
        missing = [str(i + 1) for i in range(4) if i not in confirmed]
        problem = self.corner_field()[2] if not missing else ""
        note = (f"GPS mode, no field on the robot yet. Corners still to set: {', '.join(missing)}" if missing
                else f"These corners do not make a field: {problem}")
        self._text(painter, QtCore.QPointF(self.width() / 2, self.height() - 34), note,
                   "preview" if missing else "keepout", 9, True)
        self._scale_bar(painter, step)
        if legend:
            self._legend(painter, legend)

    def _dimension(self, painter, a: tuple[float, float], b: tuple[float, float], centre: QtCore.QPointF,
                   label: str) -> None:
        """An arrow from field point a to b, drawn 14 px outside that field edge, with a label at its middle."""
        pa, pb = self.to_screen(*a), self.to_screen(*b)
        dx, dy = pb.x() - pa.x(), pb.y() - pa.y()
        length = math.hypot(dx, dy) or 1.0
        nx, ny = dy / length, -dx / length
        mid = QtCore.QPointF((pa.x() + pb.x()) / 2, (pa.y() + pb.y()) / 2)
        if (mid.x() - centre.x()) * nx + (mid.y() - centre.y()) * ny < 0:
            nx, ny = -nx, -ny           # point away from the field
        shift = QtCore.QPointF(nx * 14, ny * 14)
        painter.setPen(self._pen("field", 1.5))
        self._arrow(painter, pa + shift, pb + shift)
        self._text(painter, mid + QtCore.QPointF(nx * 28, ny * 28), label, "field", 9, True)

    def _start_mark(self, painter, point: tuple[float, float], dashed: bool) -> None:
        """The rover at arming in local mode: its circle facing +x, marked with a diamond."""
        self._rover_shape(painter, point[0], point[1], 0.0, "preview" if dashed else "start", dashed)
        c = self.to_screen(*point)
        painter.setPen(self._pen("preview" if dashed else "start", 2))
        painter.drawPolygon(QtGui.QPolygonF([c + QtCore.QPointF(0, -5), c + QtCore.QPointF(5, 0),
                                             c + QtCore.QPointF(0, 5), c + QtCore.QPointF(-5, 0)]))

    def _preview(self, painter, item: tuple) -> None:
        """The obstacle, aircraft or goal the Add form would send, dashed orange."""
        kind, x, y, length, width, angle = item
        if not finite(x, y, length, width, angle):
            return
        if kind == "goal":
            p = self.to_screen(x, y)
            painter.setPen(self._pen("preview", 2, True))
            self._cross(painter, p, 7)
            self._text(painter, p + QtCore.QPointF(0, 16), "new goal", "preview", 8)
        else:
            self._rect_item(painter, (x, y, length, width, angle), "preview", f"new {kind}", dashed=True,
                            nose=kind == "aircraft", keepout=True)


class PathPanel(QtWidgets.QWidget):
    """Path tab: map on the left, field / obstacle / plan controls and the robot's path status on the right."""

    def __init__(self, get_link, say, parent=None):
        """get_link() -> RobotLink or None; say(text, color) writes to the message log."""
        super().__init__(parent)
        self.get_link = get_link
        self.say = say
        self.data = PathData()
        self.listening_link = None
        self.queue: collections.deque = collections.deque()    # path commands waiting to be sent, one at a time
        self.inflight: dict | None = None                       # the command sent, waiting for the robot's answer
        self.seen_reboots = 0
        self.was_local = False
        self.local_field_shown = False      # the local field boxes are filled from the robot once
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.map = PathMap()
        self.map.on_click = self._clicked
        layout.addWidget(self.map, 3)
        # Right: "Setup" (what to send) and "Robot has" (what the robot reports, checked), each scrolling,
        # so the window fits small screens.
        self.side_tabs = QtWidgets.QTabWidget()
        self.side_tabs.setFocusPolicy(QtCore.Qt.NoFocus)
        setup_page = QtWidgets.QWidget()
        side = QtWidgets.QVBoxLayout(setup_page)
        have_page = QtWidgets.QWidget()
        have = QtWidgets.QVBoxLayout(have_page)
        self.side_tabs.addTab(scrolling(setup_page), "Setup")
        self.side_tabs.addTab(scrolling(have_page, sideways=True), "Robot has")
        layout.addWidget(self.side_tabs, 2)

        local_box = QtWidgets.QGroupBox("Local test mode: no GPS, field from the arming point (disarmed)")
        local_layout = QtWidgets.QVBoxLayout(local_box)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._button("Local ON", lambda: self.set_local(True)))
        row.addWidget(self._button("Local OFF", lambda: self.set_local(False)))
        row.addWidget(self._button("Save", self.save))
        local_layout.addLayout(row)
        # The local field: its size, and where the rover centre stands when armed (facing +x, +y to its left).
        local_form = QtWidgets.QFormLayout()
        self.local_size_x, self.local_size_y = self._spin(0.1, 30, 3.0, " m"), self._spin(0.1, 30, 2.0, " m")
        size_row = QtWidgets.QHBoxLayout()
        size_row.addWidget(self.local_size_x)
        size_row.addWidget(self.local_size_y)
        local_form.addRow("field size x, y", size_row)
        self.local_start_x, self.local_start_y = self._spin(0, 30, 0.3, " m"), self._spin(0, 30, 0.3, " m")
        start_row = QtWidgets.QHBoxLayout()
        start_row.addWidget(self.local_start_x)
        start_row.addWidget(self.local_start_y)
        local_form.addRow("rover at arming x, y", start_row)
        local_layout.addLayout(local_form)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._button("Set local field", self.set_local_field))
        row.addWidget(self._button("Show robot's", self.show_local_field))
        local_layout.addLayout(row)
        side.addWidget(local_box)

        self.corner_box = corner_box = QtWidgets.QGroupBox("Field corners (disarmed; walk the antenna to each corner)")
        row = QtWidgets.QHBoxLayout(corner_box)
        self.corner = QtWidgets.QComboBox()
        self.corner.addItems(["corner 1 (0,0)", "corner 2 (+x)", "corner 3", "corner 4 (+y)"])
        row.addWidget(self.corner)
        row.addWidget(self._button("Set = antenna", self.set_corner))
        row.addWidget(self._button("Forget drawn", self.forget_corners))
        row.addWidget(self._button("Save", self.save))
        side.addWidget(corner_box)

        add_box = QtWidgets.QGroupBox("Add (click the map to fill x / y)")
        form = QtWidgets.QFormLayout(add_box)
        self.kind = QtWidgets.QComboBox()
        self.kind.addItems(["obstacle", "aircraft", "goal"])
        form.addRow("what", self.kind)
        self.source = QtWidgets.QComboBox()
        self.source.addItems(["at the antenna (GPS)", "at field x / y"])
        form.addRow("where", self.source)
        self.x, self.y = self._spin(-1000, 1000, 0.0, " m"), self._spin(-1000, 1000, 0.0, " m")   # firmware limit
        xy = QtWidgets.QHBoxLayout()
        xy.addWidget(self.x)
        xy.addWidget(self.y)
        form.addRow("field x, y", xy)
        self.length, self.width = self._spin(0.01, 20, 0.5, " m"), self._spin(0.01, 20, 0.3, " m")
        form.addRow("length", self.length)
        form.addRow("width", self.width)
        self.angle = self._spin(-360, 360, 0.0, " deg")
        form.addRow("angle (field, x toward y; aircraft: nose)", self.angle)
        form.addRow(self._button("Send", self.add))
        side.addWidget(add_box)

        actions = QtWidgets.QGridLayout()
        actions.addWidget(self._button("Clear obstacles", self.clear_obstacles), 0, 0)
        actions.addWidget(self._button("Clear aircraft", self.clear_aircraft), 0, 1)
        actions.addWidget(self._button("Plan from antenna (disarmed)", self.plan_from_antenna), 1, 0)
        actions.addWidget(self._button("Plan from x / y (disarmed)", self.plan_from_xy), 1, 1)
        actions.addWidget(self._button("Read all from the robot", self.read_all), 2, 0, 1, 2)
        side.addLayout(actions)

        # How the map draws the rover and the space the planner keeps free (INAV settings, not sent from here).
        draw_box = QtWidgets.QGroupBox("Map drawing (from the robot when it reports them; else type INAV's values)")
        draw_row = QtWidgets.QHBoxLayout(draw_box)
        self.robot_radius = self._spin(0.01, 1.0, 0.10, " m")
        self.robot_radius.setToolTip("adum_path_robot_radius: circle around the rover centre that holds the whole rover")
        self.margin = self._spin(0.0, 1.0, 0.06, " m")
        self.margin.setToolTip("adum_path_margin: free space the path keeps between the rover circle and obstacles")
        self.keepout = QtWidgets.QCheckBox("keep-out")
        self.keepout.setChecked(True)
        self.keepout.setFocusPolicy(QtCore.Qt.NoFocus)
        self.keepout.setToolTip("Dashed zone around obstacles and the aircraft that the rover centre stays out of")
        draw_row.addWidget(QtWidgets.QLabel("rover radius"))
        draw_row.addWidget(self.robot_radius)
        draw_row.addWidget(QtWidgets.QLabel("margin"))
        draw_row.addWidget(self.margin)
        draw_row.addWidget(self.keepout)
        side.addWidget(draw_box)

        # Redraw the previews as soon as a box changes, not only at the next refresh.
        for spin in (self.local_size_x, self.local_size_y, self.local_start_x, self.local_start_y, self.x, self.y,
                     self.length, self.width, self.angle, self.robot_radius, self.margin):
            spin.valueChanged.connect(self._update_preview)
        self.kind.currentIndexChanged.connect(self._update_preview)
        self.source.currentIndexChanged.connect(self._update_preview)
        self.keepout.toggled.connect(self._update_preview)
        self._update_preview()

        side.addStretch(1)

        # "Robot has": read everything, the checks against what this window sent, the obstacle list, the status.
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self._button("Read all from the robot", self.read_all))
        self.readback_age = QtWidgets.QLabel("-")
        top.addWidget(self.readback_age, 1)
        have.addLayout(top)
        self.checks_label = QtWidgets.QLabel("-")
        self.checks_label.setTextFormat(QtCore.Qt.RichText)
        self.checks_label.setWordWrap(True)
        self.checks_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        have.addWidget(self.checks_label)
        self.obstacle_table = QtWidgets.QTableWidget(0, 7)
        self.obstacle_table.setHorizontalHeaderLabels(["#", "x m", "y m", "length", "width", "angle", "sent here"])
        self.obstacle_table.verticalHeader().setVisible(False)
        self.obstacle_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.obstacle_table.setFocusPolicy(QtCore.Qt.NoFocus)
        self.obstacle_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.obstacle_table.setMinimumHeight(120)
        have.addWidget(self.obstacle_table)
        self.status_label = QtWidgets.QLabel("-")
        self.status_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.status_label.setStyleSheet("font-family: Menlo, monospace")
        self.status_label.setWordWrap(True)
        have.addWidget(self.status_label)
        have.addStretch(1)
        # What this window sent and the robot accepted, to check against what the robot reports.
        self.expected_obstacles: list[tuple] = []
        self.expected_aircraft: tuple | None = None
        self.expected_goal: tuple[float, float] | None = None

    def _button(self, text: str, slot) -> QtWidgets.QPushButton:
        """A push button that does not take the keyboard focus (the drive keys stay with the window)."""
        button = QtWidgets.QPushButton(text)
        button.setFocusPolicy(QtCore.Qt.NoFocus)
        button.clicked.connect(slot)
        return button

    def _spin(self, low: float, high: float, value: float, suffix: str) -> QtWidgets.QDoubleSpinBox:
        """A number box with 2 decimals."""
        spin = QtWidgets.QDoubleSpinBox(minimum=low, maximum=high, value=value, decimals=2, suffix=suffix)
        spin.setSingleStep(0.05)
        return spin

    def _clicked(self, x: float, y: float) -> None:
        """A map click fills field x / y and switches 'where' to the field point."""
        if not finite(x, y):
            return
        self.x.setValue(x)
        self.y.setValue(y)
        self.source.setCurrentIndex(1)

    def _update_preview(self, *_args) -> None:
        """Hand the boxes to the map: local field, rover start, the Add form's item, rover size and margin."""
        m = self.map
        st = m.status
        robot_sizes = has_readback(st) and finite(st[42], st[43])
        if robot_sizes:     # the robot reports its planner sizes: draw with those, show them in the boxes
            for box, value in ((self.robot_radius, st[42]), (self.margin, st[43])):
                if abs(box.value() - value) > 0.0005:
                    box.blockSignals(True)
                    box.setValue(value)
                    box.blockSignals(False)
        self.robot_radius.setEnabled(not robot_sizes)
        self.margin.setEnabled(not robot_sizes)
        m.robot_radius = self.robot_radius.value()
        m.margin = self.margin.value()
        m.show_keepout = self.keepout.isChecked()
        m.preview_field = Field.local(self.local_size_x.value(), self.local_size_y.value())
        m.preview_start = (self.local_start_x.value(), self.local_start_y.value())
        kind = self.kind.currentText()
        size = (self.length.value(), self.width.value(), self.angle.value())
        if self.source.currentIndex() == 1:
            m.preview_item = (kind, self.x.value(), self.y.value(), *size)
        elif m.antenna and m.field:
            m.preview_item = (kind, *m.antenna, *size)
        else:
            m.preview_item = None        # at the antenna, but no antenna position yet
        m.update()

    def _antenna(self):
        """The robot's latest ADUM_GPS_PVT as (lat, lon) degrees, or None if it is old or has no 3D fix."""
        link = self.get_link()
        pvt = link.adum.get(13000) if link else None
        if not pvt or time.monotonic() - pvt[0] > 3.0 or pvt[1]["fix"] < 3:
            return None
        return pvt[1]["lat"], pvt[1]["lon"]

    def _field(self) -> Field | None:
        """The field from the latest status, or None."""
        with self.data.lock:
            st = self.data.status
        return field_of(st)

    def command(self, action: str, frame: int = FRAME_FIELD, p2: float = 0, p3: float = 0, p4: float = 0,
                x: int = 0, y: int = 0, on_done=None, label: str | None = None) -> bool:
        """Queue one ADUM path COMMAND_INT. Commands go out once each, one at a time: each waits for the robot's
        answer (COMMAND_ACK, which does not say which command it answers) before the next is sent.
        on_done(result) gets the MAV_RESULT, or None when no answer came in time. False = not connected."""
        link = self.get_link()
        if not link or link.target_system is None:
            self.say("path: not connected to a robot", "#d64545")
            return False
        self.queue.append({"action": action, "args": (frame, p2, p3, p4, int(x), int(y)), "on_done": on_done,
                           "label": label or action})
        self._pump()
        return True

    def _send_now(self, cmd: dict) -> None:
        """Put the command on the radio and remember what to wait for."""
        link = self.get_link()
        if not link or link.target_system is None:
            self._finish(cmd, None, "not connected any more")
            return
        frame, p2, p3, p4, x, y = cmd["args"]
        with self.data.lock:
            cmd["ack_at"] = self.data.ack_count
            cmd["obstacles_at"] = self.data.status[5] if self.data.status else None
        cmd["sent"] = time.monotonic()
        self.inflight = cmd
        link._send(link.conn.mav.command_int_send, link.target_system, link.target_component, frame, CMD_ADUM_PATH,
                   0, 0, ACTION[cmd["action"]], p2, p3, p4, x, y, 0)
        self.say(f"path: sent {cmd['label']}")

    def _finish(self, cmd: dict, result: int | None, why: str = "") -> None:
        """The command is done: tell the log and its caller."""
        self.inflight = None
        if result is None:
            self.say(f"path: {cmd['label']}: NO ANSWER from the robot{' (' + why + ')' if why else ''}"
                     " - it may not have arrived: send it again", "#d64545")
        else:
            self.say(f"path: {cmd['label']}: robot answered {ACK.get(result, result)}",
                     "#2e9e4f" if result == 0 else "#d64545")
        if cmd["on_done"]:
            cmd["on_done"](result)

    def _pump(self) -> None:
        """Check the command in flight (answer or no answer) and send the next one. Called often by refresh."""
        cmd = self.inflight
        if cmd:
            with self.data.lock:
                acks, last = self.data.ack_count, self.data.last_ack
                st = self.data.status
            now = time.monotonic()
            if acks > cmd["ack_at"]:
                self._finish(cmd, last[1])
            elif (cmd["action"] == "obstacle" and st and cmd["obstacles_at"] is not None
                  and st[5] > cmd["obstacles_at"]):
                self._finish(cmd, 0)        # the obstacle count went up: it arrived, only the answer was lost
            elif now - cmd["sent"] > ANSWER_TIMEOUT_S:
                self._finish(cmd, None, "check the obstacle count before adding it again"
                             if cmd["action"] == "obstacle" else "")
        if not self.inflight and self.queue:
            self._send_now(self.queue.popleft())

    def set_corner(self) -> None:
        """Corner N = where the antenna is now."""
        antenna = self._antenna()
        if not antenna:
            self.say("path: no antenna position (no 3D fix or no ADUM_GPS_PVT)", "#d64545")
            return
        index = self.corner.currentIndex()

        def done(result, index=index, antenna=antenna):
            """The robot's answer decides how the corner is drawn (unless a newer send of it replaced it)."""
            if self.map.gps_corners.get(index) == antenna:
                self.map.corner_state[index] = "set" if result == 0 else "noanswer" if result is None else "failed"
                self.map.update()

        if self.command("corner", FRAME_GPS, index + 1, 0, 0, round(antenna[0] * 1e7), round(antenna[1] * 1e7),
                        on_done=done, label=f"corner {index + 1}"):
            self.map.gps_corners[index] = antenna       # drawn until the robot reports the field
            self.map.corner_state[index] = "sending"
            self.corner.setCurrentIndex((index + 1) % 4)    # next corner, ready for the next walk
            self.map.update()

    def save(self) -> None:
        """Save the robot's path settings (corners, local field) so they survive a reboot."""
        def done(result):
            """Corners the robot had accepted are now saved."""
            if result == 0:
                for i, state in self.map.corner_state.items():
                    if state == "set":
                        self.map.corner_state[i] = "saved"
                self.map.update()
        self.command("save", on_done=done)

    def forget_corners(self) -> None:
        """Remove the corners drawn from this window (the robot keeps what it has)."""
        self.map.gps_corners.clear()
        self.map.corner_state.clear()
        self.map.update()

    def add(self) -> None:
        """Send the obstacle, aircraft or goal from the form, at the antenna or at field x / y. What the robot
        accepts is remembered, to check it against what the robot reports."""
        kind = self.kind.currentText()
        length, width, angle = self.length.value(), self.width.value(), self.angle.value()
        if self.source.currentIndex() == 1:
            x, y = round(self.x.value(), 3), round(self.y.value(), 3)
            self.command(kind, FRAME_FIELD, length, width, angle, round(x * 1000), round(y * 1000),
                         on_done=lambda r: self._added(r, kind, (x, y, length, width, angle)))
            return
        if self.was_local:
            self.say("path: local test mode has no GPS: pick 'at field x / y' (or click the map)", "#d64545")
            return
        antenna, field = self._antenna(), self._field()
        if not antenna or not field:
            self.say("path: needs the antenna position and the field (corners)", "#d64545")
            return
        x, y = field.from_gps(*antenna)
        # GPS frame takes a compass heading: turn the field angle into one
        self.command(kind, FRAME_GPS, length, width, field.heading_of(angle),
                     round(antenna[0] * 1e7), round(antenna[1] * 1e7),
                     on_done=lambda r: self._added(r, kind, (x, y, length, width, angle)))

    def _added(self, result: int | None, kind: str, rect: tuple) -> None:
        """Remember an accepted obstacle, aircraft or goal (field metres) for the checks."""
        if result != 0:
            return
        if kind == "obstacle":
            self.expected_obstacles.append(rect)
        elif kind == "aircraft":
            self.expected_aircraft = rect
            self.expected_goal = None          # the robot drops a fixed goal when the aircraft is set
        else:
            self.expected_goal = rect[:2]

    def clear_obstacles(self) -> None:
        """Clear the robot's obstacles."""
        self.command("clear_obstacles", on_done=lambda r: r == 0 and self.expected_obstacles.clear())

    def clear_aircraft(self) -> None:
        """Clear the robot's aircraft."""
        def done(result):
            """Nothing expected any more."""
            if result == 0:
                self.expected_aircraft = None
        self.command("clear_aircraft", on_done=done)

    def set_local(self, on: bool) -> None:
        """Local test mode on or off. Changing the mode clears the robot's obstacles, aircraft and goal."""
        changes = on != self.was_local

        def done(result):
            """The robot cleared its scene: so does the list of what to expect."""
            if result == 0 and changes:
                self.expected_obstacles.clear()
                self.expected_aircraft = None
                self.expected_goal = None
        self.command("local", FRAME_FIELD, 1 if on else 0, on_done=done)

    def read_all(self) -> None:
        """Ask the robot for everything: status, corner settings, obstacles and path (no sending by itself)."""
        self.command("send", label="read all")

    def _checks(self, st: list[float] | None) -> list[str]:
        """Lines (HTML) comparing what the robot reports with what this window sent; green ok, red not."""
        ok, bad, info = "#2e9e4f", "#d64545", "#666666"

        def line(color, text):
            """One coloured line."""
            return f'<span style="color:{color}">{text}</span>'

        out = []
        if not st:
            return [line(bad, "no status from the robot yet: press Read all")]
        readback = has_readback(st)
        local = bool(len(st) > 35 and st[35])
        out.append(line(info, ("LOCAL test mode" if local else "GPS mode")
                        + ("" if readback else " - this INAV sends no corner settings or list revision (older firmware)")))

        # Corners: the robot's settings against what was sent from here.
        if not local:
            with self.data.lock:
                config, config_time = self.data.config, self.data.config_time
            robot = corners_of_config(config)
            if readback and config is None:
                out.append(line(bad, "corners: not read yet - press Read all"))
            elif readback:
                for i in range(4):
                    sent = self.map.gps_corners.get(i)
                    have = robot.get(i)
                    if not have:
                        out.append(line(bad, f"corner {i + 1}: NOT SET on the robot"))
                    elif sent:
                        d = distance_m(sent, have)
                        out.append(line(ok if d < 0.02 else bad, f"corner {i + 1}: robot has {have[0]:.7f}, "
                                        f"{have[1]:.7f} - {'same as sent' if d < 0.02 else f'{d:.2f} m from sent'}"))
                    else:
                        out.append(line(info, f"corner {i + 1}: robot has {have[0]:.7f}, {have[1]:.7f}"
                                        " (not sent from this window)"))
            field = field_of(st)
            out.append(line(ok if field else bad, f"field: {st[18]:.2f} x {st[19]:.2f} m" if field else
                            "field: NONE - the 4 corners do not make a field"))
        else:
            out.append(line(info, f"local field: {st[36]:.2f} x {st[37]:.2f} m, rover at arming "
                                  f"x {st[38]:.2f} y {st[39]:.2f}"))

        # Obstacles: complete and current, and each one sent from here found.
        with self.data.lock:
            count, have = self.data.obstacle_count, dict(self.data.obstacles)
            revs = dict(self.data.obstacle_rev)
        robot_count = int(st[5]) if finite(st[5]) else 0
        complete = count == robot_count and all(i in have for i in range(robot_count))
        current = not readback or all(revs.get(i) == int(st[40]) for i in range(robot_count))
        if robot_count == 0:
            out.append(line(info, "obstacles: none on the robot"))
        elif complete and current:
            out.append(line(ok, f"obstacles: list complete, {robot_count} of {robot_count}"
                            + (f" (revision {int(st[40])})" if readback else "")))
        else:
            out.append(line(bad, f"obstacles: robot has {robot_count}, this window has "
                            f"{sum(1 for i in range(robot_count) if i in have)}"
                            + ("" if current else ", some from an older list") + " - press Read all"))
        listed = [have[i] for i in range(robot_count) if i in have]
        for n, rect in enumerate(self.expected_obstacles):
            found = any(same_rect(rect, r) for r in listed)
            out.append(line(ok if found else bad, f"sent obstacle {n + 1} at x {rect[0]:.2f} y {rect[1]:.2f}: "
                            + ("on the robot" if found else "NOT on the robot")))

        # Aircraft and goal.
        aircraft = tuple(st[28:33]) if finite(*st[28:33]) else None
        if self.expected_aircraft:
            good = aircraft is not None and same_rect(self.expected_aircraft, aircraft, period=360.0)
            out.append(line(ok if good else bad, "aircraft: " + ("as sent" if good else
                            "NOT as sent" if aircraft else "NOT on the robot")))
        elif aircraft:
            out.append(line(info, f"aircraft: x {aircraft[0]:.2f} y {aircraft[1]:.2f} (not sent from here)"))
        goal = (st[9], st[10]) if finite(st[9], st[10]) else None
        fixed = readback and bool(st[41])
        kind = " (set by hand)" if fixed else " (behind the aircraft)" if readback else ""
        if self.expected_goal:
            good = goal is not None and math.hypot(goal[0] - self.expected_goal[0],
                                                   goal[1] - self.expected_goal[1]) < 0.05
            out.append(line(ok if good else bad, "goal: " + ("as sent" if good else "NOT as sent")
                            + (f", robot has x {goal[0]:.2f} y {goal[1]:.2f}{kind}" if goal else ", robot has none")))
        else:
            out.append(line(info, f"goal: x {goal[0]:.2f} y {goal[1]:.2f}{kind}" if goal else "goal: none"))
        if readback:
            out.append(line(info, f"planner: rover radius {st[42]:.3f} m, margin {st[43]:.3f} m, approach "
                                  f"{st[44]:.2f} m, at most {int(st[45])} rectangles (obstacles + aircraft)"))
        return out

    def _update_readback(self, st: list[float] | None) -> None:
        """Fill the 'Robot has' page: ages, checks and the obstacle table."""
        with self.data.lock:
            ages = [time.monotonic() - t for t in (self.data.status_time, self.data.obstacles_time,
                                                   self.data.config_time) if t]
            count = self.data.obstacle_count
            have = dict(self.data.obstacles)
        self.readback_age.setText("last data " + (f"{min(ages):.1f} s ago" if ages else "never"))
        self.checks_label.setText("<br>".join(self._checks(st)))
        rows = [(i, have[i]) for i in range(count) if i in have]
        self.obstacle_table.setRowCount(len(rows))
        for row, (i, rect) in enumerate(rows):
            sent = any(same_rect(e, rect) for e in self.expected_obstacles)
            cells = [str(i + 1)] + [f"{v:.3f}" if finite(v) else "-" for v in rect[:4]] + \
                    [f"{rect[4]:.1f}" if finite(rect[4]) else "-", "yes" if sent else ""]
            for col, text in enumerate(cells):
                self.obstacle_table.setItem(row, col, QtWidgets.QTableWidgetItem(text))
        # Size the table to its rows, so the page scrolls rather than the table.
        header = self.obstacle_table.horizontalHeader().height()
        self.obstacle_table.setFixedHeight(header + 4 + max(len(rows), 2) * self.obstacle_table.verticalHeader()
                                           .defaultSectionSize())

    def set_local_field(self) -> None:
        """Send the local field size and the rover's place at arming (disarmed; Save keeps it)."""
        if self.local_start_x.value() >= self.local_size_x.value() or \
                self.local_start_y.value() >= self.local_size_y.value():
            self.say("path: the rover must stand inside the field", "#d64545")
            return
        self.command("local_field", FRAME_FIELD, self.local_size_x.value(), self.local_size_y.value(), 0,
                     round(self.local_start_x.value() * 1000), round(self.local_start_y.value() * 1000))

    def show_local_field(self) -> None:
        """Fill the local field boxes with what the robot has now."""
        with self.data.lock:
            st = list(self.data.status) if self.data.status else None
        if not st or len(st) < 40 or not finite(*st[36:40]) or st[36] <= 0:
            self.say("path: the robot does not report its local field (older firmware?)", "#d64545")
            return
        self.local_size_x.setValue(st[36])
        self.local_size_y.setValue(st[37])
        self.local_start_x.setValue(st[38])
        self.local_start_y.setValue(st[39])
        self.local_field_shown = True

    def plan_from_antenna(self) -> None:
        """Plan now from the antenna (robot disarmed); the path comes back by itself."""
        antenna = self._antenna()
        if not antenna:
            self.say("path: no antenna position", "#d64545")
            return
        self.command("plan", FRAME_GPS, 0, 0, 0, round(antenna[0] * 1e7), round(antenna[1] * 1e7))

    def plan_from_xy(self) -> None:
        """Plan now from field x / y (robot disarmed); works without GPS, e.g. in local test mode."""
        self.command("plan", FRAME_FIELD, 0, 0, 0, round(self.x.value() * 1000), round(self.y.value() * 1000))

    def _listen(self) -> None:
        """Attach the message listener to the current link (again after a reconnect)."""
        link = self.get_link()
        if link is self.listening_link:
            return
        if link:
            link.msg_listeners.append(self.data.on_message)
        self.listening_link = link

    def refresh(self, _state: dict | None = None) -> None:
        """Copy the latest robot data into the map and the status text (called at 5 Hz by the window)."""
        self._listen()
        with self.data.lock:
            st = list(self.data.status) if self.data.status else None
            age = time.monotonic() - self.data.status_time
            # Only up to the latest counts: entries of a longer old list stay if a first chunk was lost.
            self.map.obstacles = [self.data.obstacles[i] for i in sorted(self.data.obstacles)
                                  if i < self.data.obstacle_count]
            # None where a dot has not arrived (lost chunk): the map does not draw a line across it.
            self.map.dots = [self.data.dots.get(i) for i in range(self.data.dot_count)]
            dots_have, dots_total = len(self.data.dots), self.data.dot_count
        self.map.status = st
        self.map.field = field_of(st)
        self.map.local = bool(st and len(st) > 35 and st[35])
        local = bool(st and len(st) > 35 and st[35])
        if st and not self.local_field_shown and len(st) >= 40 and finite(*st[36:40]) and st[36] > 0:
            self.show_local_field()     # once, so the boxes start with the robot's values
        antenna = None if local else self._antenna()      # the local field has no GPS
        if local and not self.was_local:
            self.source.setCurrentIndex(1)                # place things at field x / y
        self.was_local = local
        self.corner_box.setEnabled(not local)
        self.map.antenna = self.map.field.from_gps(*antenna) if antenna and self.map.field else None
        self.map.antenna_gps = antenna
        # GPS mode and no field on the robot: show the corner setup view instead of the local boxes.
        self.map.gps_setup = bool(st) and not local and self.map.field is None
        self._pump()
        if self.data.reboots > self.seen_reboots:
            self.seen_reboots = self.data.reboots
            lost = [i for i, state in self.map.corner_state.items() if state in ("set", "sending")]
            for i in lost:
                self.map.corner_state[i] = "lost"
            self.say("path: the robot rebooted" + (f": corners {', '.join(str(i + 1) for i in sorted(lost))} were "
                     "not saved and are gone - set them again" if lost else ""), "#d64545")
        self._update_preview()
        self._update_readback(st)
        if not st:
            self.status_label.setText("no path_stat from the robot (adum_path = ON? MAVLink 2? CLI closed?)")
            return

        def whole(value):
            """A float as a whole number, or '-' for NaN / infinity."""
            return str(int(value)) if math.isfinite(value) else "-"

        def name(table, value):
            """Table entry for a float index, or the number."""
            if not math.isfinite(value):
                return "-"
            i = int(value)
            return table[i] if 0 <= i < len(table) else str(i)

        def num(value, fmt="{:.2f}"):
            """A number, or '-' for NaN."""
            return "-" if math.isnan(value) else fmt.format(value)

        lines = [
            f"status age      {age:.1f} s   {'ARMED' if st[34] else 'disarmed'}"
            + ("   LOCAL TEST MODE (no GPS, field from the arming point)" if local else ""),
            "commands        " + (f"waiting for the answer to {self.inflight['label']}" if self.inflight
                                   else "nothing waiting")
            + (f", {len(self.queue)} queued" if self.queue else ""),
            f"plan            #{whole(st[0])}  {name(PLAN_STATUS, st[2])}, {whole(st[4])} dots "
            f"(have {dots_have}/{dots_total})",
            f"NAV WP trigger  {name(TRIGGER, st[1])}",
            f"drive           {name(DRIVE, st[3])}   speed setting {whole(st[33])} cm/s",
            f"obstacles       {whole(st[5])}   aircraft {'set' if finite(*st[28:33]) else 'not set'}",
            f"field           {num(st[18])} x {num(st[19])} m" + ("  (x = forward at arming, y = left)" if local else "")
            if self.map.field else "field           corners not set",
            f"local field     {num(st[36])} x {num(st[37])} m, rover at arming x {num(st[38])}  y {num(st[39])}"
            if len(st) >= 40 and st[36] > 0 else "local field     - (older firmware)",
            f"rover (EKF)     x {num(st[6])}  y {num(st[7])}  angle {num(st[8], '{:.0f}')}",
            f"antenna (GPS)   " + (f"x {self.map.antenna[0]:.2f}  y {self.map.antenna[1]:.2f}"
                                   if self.map.antenna else "-"),
            f"goal            x {num(st[9])}  y {num(st[10])}",
            f"speed           target {st[11]:.3f}  measured {st[12]:.3f} m/s",
            f"throttle / yaw  {whole(st[13])}  {st[14]:+.1f} deg/s",
            f"off path / left {st[15]:.3f} m  {st[16]:.2f} m",
        ]
        self.status_label.setText("\n".join(lines))
