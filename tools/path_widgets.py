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

import math
import threading
import time

from PySide6 import QtCore, QtGui, QtWidgets

CMD_ADUM_PATH = 61310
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
        self.obstacle_count = 0
        self.dots: dict[int, tuple[float, float]] = {}
        self.dot_count = 0
        self.dots_plan = -1
        self.last_ack: tuple[float, int] | None = None

    def on_message(self, msg) -> None:
        """MAVLink listener (reader thread): keep the path messages and the ADUM path COMMAND_ACKs."""
        kind = msg.get_type()
        if kind == "COMMAND_ACK" and msg.command == CMD_ADUM_PATH:
            with self.lock:
                self.last_ack = (time.monotonic(), msg.result)
            return
        if kind != "DEBUG_FLOAT_ARRAY":
            return
        data = list(msg.data)
        if not all(math.isfinite(v) for v in data[:3]):
            return      # not from this firmware: the counters are always numbers
        with self.lock:
            if msg.name == "path_stat":
                self.status = data
                self.status_time = time.monotonic()
                # A newer plan (data[0]), or a plan without dots (data[4]): the route drawn so far is old.
                if int(data[0]) != self.dots_plan or not data[4] > 0:
                    self.dots = {}
                    self.dot_count = 0
            elif msg.name == "path_obs":
                first, count = int(data[0]), int(data[1])
                if first == 0:
                    self.obstacles = {}
                self.obstacle_count = count
                for i in range(7):
                    if first + i < count:
                        self.obstacles[first + i] = tuple(data[2 + 5 * i:7 + 5 * i])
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


class Field:
    """The robot's field from path_stat: corner 1 and the x / y directions, to turn GPS into field metres."""

    def __init__(self, status: list[float]):
        """Read the field part of a path_stat array (indexes 18-27)."""
        self.size_x, self.size_y = status[18], status[19]
        self.x_north, self.x_east, self.y_north, self.y_east = status[20:24]
        self.lat_e7 = int(status[24]) * 10000 + int(status[25])
        self.lon_e7 = int(status[26]) * 10000 + int(status[27])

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


class PathMap(QtWidgets.QWidget):
    """North-up drawing of the field, obstacles, aircraft, goal, planned path, rover (EKF) and antenna (GPS)."""

    def __init__(self, parent=None):
        """Empty map; on_click(x, y) is called with field metres when the map is clicked."""
        super().__init__(parent)
        self.setMinimumSize(420, 420)
        self.field: Field | None = None
        self.status: list[float] | None = None
        self.obstacles: list[tuple] = []
        self.dots: list[tuple[float, float] | None] = []     # None: not received
        self.antenna: tuple[float, float] | None = None
        self.on_click = None
        self._scale = 1.0
        self._origin = QtCore.QPointF(0, 0)

    def _layout(self) -> None:
        """Fit the field (plus 0.5 m) into the widget."""
        corners = [self.field.to_north_east(x, y) for x, y in
                   ((0, 0), (self.field.size_x, 0), (self.field.size_x, self.field.size_y), (0, self.field.size_y))]
        norths = [n for n, _ in corners]
        easts = [e for _, e in corners]
        span = max(max(norths) - min(norths), max(easts) - min(easts)) + 1.0
        self._scale = (min(self.width(), self.height()) - 20) / span
        mid_n, mid_e = (max(norths) + min(norths)) / 2, (max(easts) + min(easts)) / 2
        self._origin = QtCore.QPointF(self.width() / 2 - mid_e * self._scale, self.height() / 2 + mid_n * self._scale)

    def to_screen(self, x: float, y: float) -> QtCore.QPointF:
        """Field metres -> widget pixels (north up, east right)."""
        north, east = self.field.to_north_east(x, y)
        return QtCore.QPointF(self._origin.x() + east * self._scale, self._origin.y() - north * self._scale)

    def to_field(self, point: QtCore.QPointF) -> tuple[float, float]:
        """Widget pixels -> field metres."""
        east = (point.x() - self._origin.x()) / self._scale
        north = (self._origin.y() - point.y()) / self._scale
        f = self.field
        return north * f.x_north + east * f.x_east, north * f.y_north + east * f.y_east

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt name
        """A click hands the field point to on_click."""
        if self.field and self.on_click:
            self.on_click(*self.to_field(event.position()))

    def _polygon(self, painter, points, pen, brush=None) -> None:
        """Draw a closed polygon given in field metres."""
        painter.setPen(pen)
        painter.setBrush(brush or QtCore.Qt.NoBrush)
        painter.drawPolygon(QtGui.QPolygonF([self.to_screen(x, y) for x, y in points]))

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Draw everything the robot sent."""
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        painter.fillRect(self.rect(), QtGui.QColor("#fafafa"))
        if not self.field:
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, "no field yet: set the 4 corners")
            return
        self._layout()
        f, st = self.field, self.status
        self._polygon(painter, [(0, 0), (f.size_x, 0), (f.size_x, f.size_y), (0, f.size_y)],
                      QtGui.QPen(QtGui.QColor("#444"), 2))
        painter.setPen(QtGui.QColor("#444"))
        painter.drawText(self.to_screen(0, 0) + QtCore.QPointF(4, -4), "1 (0,0)")
        painter.drawText(self.to_screen(f.size_x, 0) + QtCore.QPointF(4, -4), "2 (+x)")
        painter.drawText(self.to_screen(0, f.size_y) + QtCore.QPointF(4, -4), "4 (+y)")
        for x, y, length, width, angle in self.obstacles:
            if not finite(x, y, length, width, angle):
                continue
            self._polygon(painter, rect_corners(x, y, length, width, angle), QtGui.QPen(QtGui.QColor("#a33"), 1),
                          QtGui.QColor(214, 69, 69, 90))
        if st and finite(*st[28:33]):
            x, y, length, width, angle = st[28:33]
            self._polygon(painter, rect_corners(x, y, length, width, angle), QtGui.QPen(QtGui.QColor("#236"), 2),
                          QtGui.QColor(60, 100, 200, 90))
            a = math.radians(angle)
            painter.drawLine(self.to_screen(x, y), self.to_screen(x + length / 2 * math.cos(a),
                                                                  y + length / 2 * math.sin(a)))
        painter.setPen(QtGui.QPen(QtGui.QColor("#2e9e4f"), 2))
        for piece in pieces_of_route(self.dots):
            if len(piece) > 1:
                painter.drawPolyline(QtGui.QPolygonF([self.to_screen(x, y) for x, y in piece]))
        if st and finite(st[9], st[10]):
            p = self.to_screen(st[9], st[10])
            painter.setPen(QtGui.QPen(QtGui.QColor("#2e9e4f"), 2))
            painter.drawLine(p + QtCore.QPointF(-6, -6), p + QtCore.QPointF(6, 6))
            painter.drawLine(p + QtCore.QPointF(-6, 6), p + QtCore.QPointF(6, -6))
        if self.antenna:
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(QtGui.QColor("#d98a1c"))
            painter.drawEllipse(self.to_screen(*self.antenna), 4, 4)
        if st and finite(st[6], st[7], st[8]):
            x, y, a = st[6], st[7], math.radians(st[8])
            painter.setPen(QtGui.QPen(QtGui.QColor("#000"), 2))
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.drawEllipse(self.to_screen(x, y), 0.1 * self._scale, 0.1 * self._scale)
            painter.drawLine(self.to_screen(x, y), self.to_screen(x + 0.2 * math.cos(a), y + 0.2 * math.sin(a)))


class PathPanel(QtWidgets.QWidget):
    """Path tab: map on the left, field / obstacle / plan controls and the robot's path status on the right."""

    def __init__(self, get_link, say, parent=None):
        """get_link() -> RobotLink or None; say(text, color) writes to the message log."""
        super().__init__(parent)
        self.get_link = get_link
        self.say = say
        self.data = PathData()
        self.listening_link = None
        self.shown_ack = None
        self.was_local = False
        self.local_field_shown = False      # the local field boxes are filled from the robot once
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.map = PathMap()
        self.map.on_click = self._clicked
        layout.addWidget(self.map, 3)
        side = QtWidgets.QVBoxLayout()
        layout.addLayout(side, 2)

        local_box = QtWidgets.QGroupBox("Local test mode: no GPS, field from the arming point (disarmed)")
        local_layout = QtWidgets.QVBoxLayout(local_box)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._button("Local ON", lambda: self.command("local", FRAME_FIELD, 1)))
        row.addWidget(self._button("Local OFF", lambda: self.command("local", FRAME_FIELD, 0)))
        row.addWidget(self._button("Save", lambda: self.command("save")))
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
        row.addWidget(self._button("Save", lambda: self.command("save")))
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
        actions.addWidget(self._button("Clear obstacles", lambda: self.command("clear_obstacles")), 0, 0)
        actions.addWidget(self._button("Clear aircraft", lambda: self.command("clear_aircraft")), 0, 1)
        actions.addWidget(self._button("Plan from antenna (disarmed)", self.plan_from_antenna), 1, 0)
        actions.addWidget(self._button("Plan from x / y (disarmed)", self.plan_from_xy), 1, 1)
        actions.addWidget(self._button("Fetch path + obstacles", lambda: self.command("send")), 2, 0, 1, 2)
        side.addLayout(actions)

        self.status_label = QtWidgets.QLabel("-")
        self.status_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.status_label.setStyleSheet("font-family: Menlo, monospace")
        side.addWidget(self.status_label)
        side.addStretch(1)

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
                x: int = 0, y: int = 0) -> bool:
        """Send one ADUM path COMMAND_INT; the answer shows in the status when it arrives."""
        link = self.get_link()
        if not link or link.target_system is None:
            self.say("path: not connected to a robot", "#d64545")
            return False
        link._send(link.conn.mav.command_int_send, link.target_system, link.target_component, frame, CMD_ADUM_PATH,
                   0, 0, ACTION[action], p2, p3, p4, int(x), int(y), 0)
        self.say(f"path: sent {action}")
        return True

    def set_corner(self) -> None:
        """Corner N = where the antenna is now."""
        antenna = self._antenna()
        if not antenna:
            self.say("path: no antenna position (no 3D fix or no ADUM_GPS_PVT)", "#d64545")
            return
        self.command("corner", FRAME_GPS, self.corner.currentIndex() + 1, 0, 0,
                     round(antenna[0] * 1e7), round(antenna[1] * 1e7))

    def add(self) -> None:
        """Send the obstacle, aircraft or goal from the form, at the antenna or at field x / y."""
        kind = self.kind.currentText()
        length, width, angle = self.length.value(), self.width.value(), self.angle.value()
        if self.source.currentIndex() == 1:
            self.command(kind, FRAME_FIELD, length, width, angle,
                         round(self.x.value() * 1000), round(self.y.value() * 1000))
            return
        if self.was_local:
            self.say("path: local test mode has no GPS: pick 'at field x / y' (or click the map)", "#d64545")
            return
        antenna, field = self._antenna(), self._field()
        if not antenna or not field:
            self.say("path: needs the antenna position and the field (corners)", "#d64545")
            return
        # GPS frame takes a compass heading: turn the field angle into one
        self.command(kind, FRAME_GPS, length, width, field.heading_of(angle),
                     round(antenna[0] * 1e7), round(antenna[1] * 1e7))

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
            ack = self.data.last_ack
        self.map.status = st
        self.map.field = field_of(st)
        local = bool(st and len(st) > 35 and st[35])
        if st and not self.local_field_shown and len(st) >= 40 and finite(*st[36:40]) and st[36] > 0:
            self.show_local_field()     # once, so the boxes start with the robot's values
        antenna = None if local else self._antenna()      # the local field has no GPS
        if local and not self.was_local:
            self.source.setCurrentIndex(1)                # place things at field x / y
        self.was_local = local
        self.corner_box.setEnabled(not local)
        self.map.antenna = self.map.field.from_gps(*antenna) if antenna and self.map.field else None
        if ack and ack != self.shown_ack:
            self.shown_ack = ack
            self.say(f"path: robot answered {ACK.get(ack[1], ack[1])}", "#2e9e4f" if ack[1] == 0 else "#d64545")
        self.map.update()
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
