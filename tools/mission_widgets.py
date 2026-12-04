"""Mission tab of the robot window: make waypoints (point at the robot, shapes, click or draw on the map), check
them, send them to the robot, read them back, and start / pause the mission (NAV WP on its mode channel).

The map is the GPS tab's map in local metres around the robot (no tiles: RTK-level detail, works offline). Points are
kept as latitude / longitude, so they stay put while the map moves. See mission.py for INAV's rules.

Start (button "Start mission"), all through the timed channel commands of robot_link:
  1. optional "find heading": drive forward a few cm at low speed. A robot without a compass has no heading until it
     has moved (INAV setting ahrs_gps_yaw_dist_cm > 0), and INAV does not start NAV WP without one.
  2. hold the mode channel on a non-MANUAL value (MANUAL blocks NAV WP) and the NAV WP channel on.
  3. watch the robot: its heartbeat mode turns AUTO and MISSION_CURRENT 'active'; otherwise NAV WP is switched off
     again and the reason is shown.
Pause = NAV WP channel off. STOP (Space / Esc, robot tab) releases every channel: NAV WP rests at 1500 us = off.
"""
from __future__ import annotations

import math
import threading
import time
from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets

import gps_track
import gps_widgets
import mission

GREEN, RED, ORANGE, GREY = "#2e9e4f", "#d64545", "#d98a1c", "#888888"
WAYPOINT_COLOR = "#7b4fd1"
MISSION_DIR = Path(__file__).resolve().parents[1] / "logs" / "missions"


class MissionMap(gps_widgets.TrackMap):
    """The track map plus waypoints; tools: pan, click to add (right click removes), draw a path."""

    def __init__(self, track: gps_track.GpsTrack, parent=None):
        super().__init__(track, parent)
        self.waypoints: list[tuple[float, float]] = []   # local metres
        self.radius_m = 1.0
        self.active_index: int | None = None
        self.tool = "pan"
        self.stroke: list[tuple[float, float]] = []
        self.on_click = None        # callable(east, north)
        self.on_remove = None       # callable(index)
        self.on_stroke = None       # callable(list of (east, north))
        self.setToolTip("Wheel: zoom   drag: pan   double click: fit   (tool 'click': left adds, right removes;"
                        " tool 'draw': drag draws a path)")

    def from_screen(self, point: QtCore.QPointF) -> tuple[float, float]:
        """Widget pixels to local metres (inverse of to_screen)."""
        return (self.center[0] + (point.x() - self.width() / 2) * self.metres_per_px,
                self.center[1] - (point.y() - self.height() / 2) * self.metres_per_px)

    def fit(self) -> None:
        """Fit track and waypoints."""
        points = [(p[0], p[1]) for p in self.points] + self.waypoints
        if not points:
            return
        east = [p[0] for p in points]
        north = [p[1] for p in points]
        span = max(max(east) - min(east), max(north) - min(north), 0.5)
        self.center = ((max(east) + min(east)) / 2, (max(north) + min(north)) / 2)
        self.metres_per_px = span * 1.3 / max(min(self.width(), self.height()), 1)
        self.follow = False
        self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Pan, add / remove a point, or start a stroke, by tool."""
        if self.tool == "click" and self.track.ref:
            if event.button() == QtCore.Qt.RightButton:
                nearest = self._nearest(event.position())
                if nearest is not None and self.on_remove:
                    self.on_remove(nearest)
            elif self.on_click:
                self.on_click(*self.from_screen(event.position()))
            return
        if self.tool == "draw" and self.track.ref and event.button() == QtCore.Qt.LeftButton:
            self.stroke = [self.from_screen(event.position())]
            self.update()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Extend the stroke (points at least 2 px apart) or pan."""
        if self.tool == "draw" and self.stroke:
            p = self.from_screen(event.position())
            last = self.stroke[-1]
            if math.hypot(p[0] - last[0], p[1] - last[1]) >= 2 * self.metres_per_px:
                self.stroke.append(p)
                self.update()
            return
        if self.tool == "click":
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Finish the stroke."""
        if self.tool == "draw" and self.stroke:
            stroke, self.stroke = self.stroke, []
            if len(stroke) >= 2 and self.on_stroke:
                self.on_stroke(stroke)
            self.update()
            return
        super().mouseReleaseEvent(event)

    def _nearest(self, where: QtCore.QPointF) -> int | None:
        """Index of the waypoint within 15 px of where, or None."""
        best, index = 15.0, None
        for i, (e, n) in enumerate(self.waypoints):
            p = self.to_screen(e, n)
            d = math.hypot(p.x() - where.x(), p.y() - where.y())
            if d < best:
                best, index = d, i
        return index

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt name
        """The track map, then the route from the robot through the waypoints with their reach circles."""
        super().paintEvent(event)
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        color = QtGui.QColor(WAYPOINT_COLOR)
        route = ([self.points[-1][:2]] if self.points else []) + self.waypoints
        if len(route) >= 2:
            pen = QtGui.QPen(color, 2)
            painter.setPen(pen)
            for a, b in zip(route, route[1:]):
                painter.drawLine(self.to_screen(*a), self.to_screen(*b))
        fill = QtGui.QColor(color)
        fill.setAlpha(35)
        radius_px = self.radius_m / self.metres_per_px
        for i, (e, n) in enumerate(self.waypoints):
            p = self.to_screen(e, n)
            painter.setPen(QtGui.QPen(color, 1, QtCore.Qt.DashLine))
            painter.setBrush(fill)
            painter.drawEllipse(p, radius_px, radius_px)
            active = self.active_index == i
            painter.setPen(QtGui.QPen(QtGui.QColor(GREEN if active else WAYPOINT_COLOR), 2))
            painter.setBrush(QtGui.QColor("white"))
            painter.drawEllipse(p, 9 if active else 7, 9 if active else 7)
            painter.setPen(QtGui.QColor("black"))
            painter.drawText(QtCore.QRectF(p.x() - 10, p.y() - 8, 20, 16), QtCore.Qt.AlignCenter, str(i + 1))
        if self.stroke:
            painter.setPen(QtGui.QPen(QtGui.QColor(ORANGE), 2))
            for a, b in zip(self.stroke, self.stroke[1:]):
                painter.drawLine(self.to_screen(*a), self.to_screen(*b))
        painter.end()


class _Relay(QtCore.QObject):
    """Brings results of background transfers back to the window thread."""

    done = QtCore.Signal(object, object)     # callback, result
    failed = QtCore.Signal(str)
    progress = QtCore.Signal(str)


class MissionPanel(QtWidgets.QWidget):
    """Mission tab: map with waypoints on the left, making / sending / running on the right."""

    def __init__(self, track: gps_track.GpsTrack, config: dict, get_link, send, say, heartbeat_on, parent=None,
                 log_mission=None):
        """get_link() -> RobotLink or None; send(pairs, ms, quiet=False) -> bool sends one channel command;
        say(text, color) writes to the message log; heartbeat_on() -> bool (robot control enabled);
        log_mission(points) -> Path or None keeps a copy of every mission the robot accepted (session log)."""
        super().__init__(parent)
        self.log_mission = log_mission
        self.track = track
        self.config = config
        self.cfg = config["mission"]
        self.get_link = get_link
        self.send = send
        self.say = say
        self.heartbeat_on = heartbeat_on
        self.points: list[tuple[float, float]] = []      # lat, lon
        self.history: list[list[tuple[float, float]]] = []
        self.on_robot: list[tuple[float, float]] | None = None   # what the robot holds, read back
        self.busy = False
        self.relay = _Relay()
        self.relay.done.connect(lambda callback, result: callback(result))
        self.relay.failed.connect(self._transfer_failed)
        self.relay.progress.connect(lambda text: self.transfer_label.setText(text))
        self.run_phase: str | None = None
        self.run_timer = QtCore.QTimer(self, interval=150, timeout=self._run_step)

        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.map = MissionMap(track)
        self.map.radius_m = float(self.cfg["wp_radius_m"])
        self.map.on_click = self.add_local
        self.map.on_remove = self.remove_point
        self.map.on_stroke = self.add_stroke
        layout.addWidget(self.map, 3)

        side = QtWidgets.QWidget()
        controls = QtWidgets.QVBoxLayout(side)
        controls.addWidget(self._build_make())
        controls.addWidget(self._build_robot())
        controls.addWidget(self._build_run())
        controls.addStretch(1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(side)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(380)
        layout.addWidget(scroll, 2)
        self.update_points()

    # -- layout --------------------------------------------------------------------------------------------------
    def _button(self, text: str, slot, tip: str = "") -> QtWidgets.QPushButton:
        """A button that never takes keyboard focus (keys belong to the drive handler)."""
        button = QtWidgets.QPushButton(text)
        button.setFocusPolicy(QtCore.Qt.NoFocus)
        button.clicked.connect(slot)
        if tip:
            button.setToolTip(tip)
        return button

    def _spin(self, low: float, high: float, value: float, step: float, decimals: int = 2, suffix: str = ""):
        """A number box."""
        spin = QtWidgets.QDoubleSpinBox(minimum=low, maximum=high, value=value, singleStep=step, decimals=decimals)
        spin.setSuffix(suffix)
        spin.setFocusPolicy(QtCore.Qt.ClickFocus)
        return spin

    def _build_make(self) -> QtWidgets.QGroupBox:
        """Point at robot, map tool, shapes, drawn-path settings, undo / clear / save / load."""
        box = QtWidgets.QGroupBox("Make points")
        grid = QtWidgets.QGridLayout(box)
        row = 0
        grid.addWidget(self._button("Point at robot", self.add_at_robot,
                                    "Adds the robot's current GPS position (drive or carry it there first)"), row, 0)
        grid.addWidget(self._button("Undo", self.undo), row, 1)
        grid.addWidget(self._button("Clear", self.clear_points), row, 2)
        row += 1
        grid.addWidget(QtWidgets.QLabel("Map tool"), row, 0)
        self.tool = QtWidgets.QComboBox()
        self.tool.addItems(["pan / zoom", "click adds point", "draw path"])
        self.tool.setFocusPolicy(QtCore.Qt.NoFocus)
        self.tool.currentIndexChanged.connect(lambda i: setattr(self.map, "tool", ("pan", "click", "draw")[i]))
        grid.addWidget(self.tool, row, 1, 1, 2)
        row += 1
        grid.addWidget(QtWidgets.QLabel("Shape"), row, 0)
        self.shape = QtWidgets.QComboBox()
        self.shape.addItems(mission.SHAPES)
        self.shape.setCurrentText("square")
        self.shape.setFocusPolicy(QtCore.Qt.NoFocus)
        grid.addWidget(self.shape, row, 1)
        self.turn = QtWidgets.QComboBox()
        self.turn.addItems(["right", "left"])
        self.turn.setFocusPolicy(QtCore.Qt.NoFocus)
        self.turn.setToolTip("Which way the shape turns first")
        grid.addWidget(self.turn, row, 2)
        row += 1
        self.size = self._spin(0.5, 200, 3.0, 0.5, 1, " m")
        self.size.setToolTip("line: length; square: side; rectangle / zigzag: length; circle / figure 8: diameter")
        self.width_m = self._spin(0.2, 200, 1.0, 0.25, 2, " m")
        self.width_m.setToolTip("rectangle: width; zigzag: distance between lanes")
        grid.addWidget(QtWidgets.QLabel("Size / width"), row, 0)
        grid.addWidget(self.size, row, 1)
        grid.addWidget(self.width_m, row, 2)
        row += 1
        self.lanes = QtWidgets.QSpinBox(minimum=1, maximum=50, value=4)
        self.lanes.setToolTip("zigzag: number of lanes")
        self.lanes.setFocusPolicy(QtCore.Qt.ClickFocus)
        self.curve_spacing = self._spin(0.2, 10, 0.75, 0.25, 2, " m")
        self.curve_spacing.setToolTip("circle / figure 8: distance between points on the curve")
        grid.addWidget(QtWidgets.QLabel("Lanes / curve step"), row, 0)
        grid.addWidget(self.lanes, row, 1)
        grid.addWidget(self.curve_spacing, row, 2)
        row += 1
        self.direction = self._spin(0, 359.9, 0.0, 5, 1, " deg")
        self.direction.setWrapping(True)
        self.direction.setToolTip("Direction the shape starts in: 0 = north, 90 = east")
        grid.addWidget(QtWidgets.QLabel("Start direction"), row, 0)
        grid.addWidget(self.direction, row, 1)
        grid.addWidget(self._button("= robot heading", self.direction_from_robot), row, 2)
        row += 1
        grid.addWidget(self._button("Add shape", self.add_shape,
                                    "Starts at the last point (or at the robot when there are no points)"), row, 0, 1, 3)
        row += 1
        self.tolerance = self._spin(1, 100, 5, 1, 0, " cm")
        self.tolerance.setToolTip("Drawn path: points are only kept where the path bends more than this")
        self.max_spacing = self._spin(0, 50, 0, 0.5, 1, " m")
        self.max_spacing.setSpecialValueText("off")
        self.max_spacing.setToolTip("Drawn path: also split straight stretches longer than this (off = corners only)")
        grid.addWidget(QtWidgets.QLabel("Draw: bend / split"), row, 0)
        grid.addWidget(self.tolerance, row, 1)
        grid.addWidget(self.max_spacing, row, 2)
        row += 1
        grid.addWidget(self._button("Save…", self.save), row, 0)
        grid.addWidget(self._button("Load…", self.load), row, 1)
        grid.addWidget(self._button("Fit map", self.map.fit), row, 2)
        row += 1
        self.points_label = QtWidgets.QLabel(wordWrap=True)
        grid.addWidget(self.points_label, row, 0, 1, 3)
        return box

    def _build_robot(self) -> QtWidgets.QGroupBox:
        """Waypoint radius, send / read back / clear on the robot."""
        box = QtWidgets.QGroupBox("Robot (disarmed for sending)")
        grid = QtWidgets.QGridLayout(box)
        self.radius = self._spin(0.1, 10, float(self.cfg["wp_radius_m"]), 0.1, 2, " m")
        self.radius.setToolTip("Must equal nav_wp_radius on the robot (CLI: get nav_wp_radius, value in cm)")
        self.radius.valueChanged.connect(self._radius_changed)
        grid.addWidget(QtWidgets.QLabel("nav_wp_radius"), 0, 0)
        grid.addWidget(self.radius, 0, 1)
        grid.addWidget(self._button("Send to robot", self.upload, "Replaces the robot's mission, then reads it back"),
                       1, 0)
        grid.addWidget(self._button("Read back", self.download, "Shows what the robot holds now"), 1, 1)
        grid.addWidget(self._button("Clear on robot", self.clear_robot), 1, 2)
        self.transfer_label = QtWidgets.QLabel("-", wordWrap=True)
        grid.addWidget(self.transfer_label, 2, 0, 1, 3)
        self.robot_label = QtWidgets.QLabel("-", wordWrap=True)
        grid.addWidget(self.robot_label, 3, 0, 1, 3)
        return box

    def _build_run(self) -> QtWidgets.QGroupBox:
        """Find-heading drive, start and pause."""
        cfg = self.cfg
        box = QtWidgets.QGroupBox(f"Run (NAV WP on CH{cfg['channel']}, mode CH{cfg['mode_channel']}="
                                  f"{cfg['mode_us']})")
        grid = QtWidgets.QGridLayout(box)
        self.heading_drive = QtWidgets.QCheckBox("First drive forward to find the heading")
        self.heading_drive.setChecked(True)
        self.heading_drive.setFocusPolicy(QtCore.Qt.NoFocus)
        self.heading_drive.setToolTip("Needed without a compass: INAV gets the heading from the RTK track"
                                      " (ahrs_gps_yaw_dist_cm > 0), then NAV WP can start")
        grid.addWidget(self.heading_drive, 0, 0, 1, 3)
        self.drive_cm = self._spin(5, 200, float(cfg["heading_drive_cm"]), 5, 0, " cm")
        self.drive_speed = QtWidgets.QSpinBox(minimum=5, maximum=100, value=int(cfg["heading_drive_speed_pct"]))
        self.drive_speed.setSuffix(" % speed")
        self.drive_speed.setFocusPolicy(QtCore.Qt.ClickFocus)
        grid.addWidget(self.drive_cm, 1, 0)
        grid.addWidget(self.drive_speed, 1, 1)
        start = self._button("Start mission", self.start)
        start.setStyleSheet(f"background: {GREEN}; color: white; font-weight: bold")
        grid.addWidget(start, 2, 0)
        grid.addWidget(self._button("Pause (NAV WP off)", self.pause), 2, 1)
        self.run_label = QtWidgets.QLabel("STOP (Space / Esc) ends the mission at any time.", wordWrap=True)
        grid.addWidget(self.run_label, 3, 0, 1, 3)
        return box

    # -- points --------------------------------------------------------------------------------------------------
    def _ref(self):
        """The map's reference position (lat, lon) or None before the first 3D fix."""
        return self.track.ref

    def _robot_local(self) -> tuple[float, float] | None:
        """The robot's last position in local metres, or None."""
        points = self.track.local_points()
        return (points[-1][0], points[-1][1]) if points else None

    def _local(self) -> list[tuple[float, float]]:
        """The points in local metres around the map reference."""
        ref = self._ref()
        return [gps_track.to_local(lat, lon, *ref) for lat, lon in self.points] if ref else []

    def _set_points(self, points: list[tuple[float, float]]) -> None:
        """Replace the points (lat, lon), keeping one undo step."""
        self.history.append(list(self.points))
        del self.history[:-50]
        self.points = points
        self.update_points()

    def _need_position(self) -> bool:
        """True when there is a robot position to plan around; says so otherwise."""
        if self._ref() is None or self._robot_local() is None:
            self.say("mission: no robot position yet (needs a 3D fix from ADUM_GPS_PVT)", ORANGE)
            return False
        return True

    def add_local(self, east: float, north: float) -> None:
        """Append a point given in local metres (map click)."""
        ref = self._ref()
        if ref:
            self._set_points(self.points + [mission.to_latlon(east, north, *ref)])

    def add_at_robot(self) -> None:
        """Append the robot's current position."""
        if self._need_position():
            self.add_local(*self._robot_local())

    def remove_point(self, index: int) -> None:
        """Remove one point (map right click)."""
        self._set_points(self.points[:index] + self.points[index + 1:])

    def add_stroke(self, stroke: list[tuple[float, float]]) -> None:
        """Turn a drawn path into waypoints and append them."""
        ref = self._ref()
        if not ref:
            return
        min_spacing = max(0.2, 1.5 * self.radius.value())
        local = mission.path_to_waypoints(stroke, self.tolerance.value() / 100, self.max_spacing.value(), min_spacing)
        self._set_points(self.points + [mission.to_latlon(e, n, *ref) for e, n in local])
        self.say(f"mission: drawn path -> {len(local)} points (bend {self.tolerance.value():.0f} cm,"
                 f" at least {min_spacing:.2f} m apart)")

    def add_shape(self) -> None:
        """Append the chosen shape, starting at the last point or at the robot."""
        if not self._need_position():
            return
        local = self._local()
        start = local[-1] if local else self._robot_local()
        try:
            shape = mission.shape_points(self.shape.currentText(), self.size.value(), self.curve_spacing.value(),
                                         self.width_m.value(), self.lanes.value(), self.direction.value(),
                                         self.turn.currentText())
        except ValueError as exc:
            self.say(f"mission: {exc}", RED)
            return
        ref = self._ref()
        self._set_points(self.points + [mission.to_latlon(start[0] + e, start[1] + n, *ref) for e, n in shape])

    def direction_from_robot(self) -> None:
        """Use the robot's heading as the shape direction."""
        link = self.get_link()
        state = link.snapshot() if link else {}
        if state.get("yaw") is None:
            self.say("mission: no robot heading received", ORANGE)
            return
        self.direction.setValue(round(state["yaw"], 1) % 360)

    def undo(self) -> None:
        """Go back one change."""
        if self.history:
            self.points = self.history.pop()
            self.update_points()

    def clear_points(self) -> None:
        """Remove all points (the robot keeps its mission)."""
        if self.points:
            self._set_points([])

    def _radius_changed(self, value: float) -> None:
        """Redraw the reach circles and re-check."""
        self.map.radius_m = value
        self.update_points()

    def update_points(self) -> None:
        """Map, count, length and INAV problems of the current points."""
        local = self._local()
        self.map.waypoints = local
        self.map.update()
        if not self.points:
            self.points_label.setText("No points. Use 'Point at robot', a shape, or the map tool.")
            return
        robot = self._robot_local()
        problems = mission.check(local, self.radius.value(), robot) if local else []
        text = (f"{len(self.points)} points, {mission.path_length(local, robot):.1f} m to drive"
                + (" from the robot" if robot else ""))
        if self.on_robot is not None:
            text += "  (same as on the robot)" if mission.same_points(self.points, self.on_robot) else \
                "  (NOT sent yet)"
        if problems:
            text += "\n" + "\n".join("! " + p for p in problems)
        self.points_label.setText(text)
        self.points_label.setStyleSheet(f"color: {ORANGE}" if problems else "")

    # -- files ---------------------------------------------------------------------------------------------------
    def save(self) -> None:
        """Save the points to a mission file."""
        if not self.points:
            return
        MISSION_DIR.mkdir(parents=True, exist_ok=True)
        name = time.strftime("mission_%Y%m%d_%H%M%S.json")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save mission", str(MISSION_DIR / name), "*.json")
        if path:
            mission.save(Path(path), self.points)
            self.say(f"mission saved: {path}")

    def load(self) -> None:
        """Load points from a mission file."""
        MISSION_DIR.mkdir(parents=True, exist_ok=True)
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load mission", str(MISSION_DIR), "*.json")
        if not path:
            return
        try:
            self._set_points(mission.load(Path(path)))
        except (OSError, ValueError, KeyError) as exc:
            self.say(f"mission: {exc}", RED)
            return
        self.say(f"mission loaded: {len(self.points)} points from {path}")
        self.map.fit()

    # -- transfers -----------------------------------------------------------------------------------------------
    def _client(self) -> mission.MissionClient | None:
        """A mission client on the current link, or None (and a message)."""
        link = self.get_link()
        if link is None:
            self.say("mission: not connected", ORANGE)
            return None
        if self.busy:
            self.say("mission: a transfer is running", ORANGE)
            return None
        return mission.MissionClient(link)

    def _run_transfer(self, what: str, work, then) -> None:
        """Run work() in a thread; then(result) in the window thread, errors to the log."""
        self.busy = True
        self.transfer_label.setText(f"{what}…")
        self.transfer_label.setStyleSheet("")

        def body():
            try:
                result = work()
            except mission.MissionError as exc:
                self.relay.failed.emit(f"{what}: {exc}")
            except Exception as exc:  # noqa: BLE001 - shown to the person
                self.relay.failed.emit(f"{what}: {type(exc).__name__}: {exc}")
            else:
                self.relay.done.emit(then, result)
            finally:
                self.busy = False
        threading.Thread(target=body, daemon=True).start()

    def _transfer_failed(self, text: str) -> None:
        """Show a failed transfer."""
        self.transfer_label.setText(text)
        self.transfer_label.setStyleSheet(f"color: {RED}")
        self.say("mission: " + text, RED)

    def upload(self) -> None:
        """Send the points, then read them back to prove the robot holds exactly them."""
        local = self._local()
        if not self.points:
            self.say("mission: no points to send", ORANGE)
            return
        problems = mission.check(local, self.radius.value(), self._robot_local())
        if any("at most" in p or "will not arm" in p for p in problems):
            self.say("mission: not sent: " + "; ".join(problems), RED)
            return
        link = self.get_link()
        if link and link.snapshot().get("armed"):
            self.say("mission: INAV takes a new mission only while disarmed", ORANGE)
            return
        client = self._client()
        if client is None:
            return
        points = list(self.points)

        def work():
            client.upload(points, progress=lambda a, b: self.relay.progress.emit(f"sending {a}/{b}"))
            self.relay.progress.emit("reading back…")
            return client.download()

        def then(back):
            self.on_robot = back
            same = mission.same_points(points, back)
            self.transfer_label.setText(f"sent and read back: {len(back)} points, "
                                        + ("identical" if same else "DIFFERENT"))
            self.transfer_label.setStyleSheet(f"color: {GREEN if same else RED}")
            copy = self.log_mission(back) if self.log_mission else None
            self.say(f"mission: robot holds {len(back)} points" + ("" if same else " (NOT what was sent)")
                     + (f", copy in {copy.name}" if copy else ""), None if same else RED)
            self.update_points()
        self._run_transfer("send", work, then)

    def download(self) -> None:
        """Read the robot's mission and show it (replaces the points; Undo brings them back)."""
        client = self._client()
        if client is None:
            return

        def then(back):
            self.on_robot = back
            self.transfer_label.setText(f"robot holds {len(back)} points")
            self.transfer_label.setStyleSheet("")
            if back:
                self._set_points(back)
                self.map.fit()
            self.update_points()
        self._run_transfer("read back",
                           lambda: client.download(progress=lambda a, b: self.relay.progress.emit(f"reading {a}/{b}")),
                           then)

    def clear_robot(self) -> None:
        """Delete the robot's mission."""
        client = self._client()
        if client is None:
            return

        def then(_):
            self.on_robot = []
            self.transfer_label.setText("robot mission cleared")
            self.transfer_label.setStyleSheet("")
            self.update_points()
        self._run_transfer("clear", client.clear, then)

    # -- running -------------------------------------------------------------------------------------------------
    def _run_say(self, text: str, color: str | None = None) -> None:
        """Run status line and log."""
        self.run_label.setText(text)
        self.run_label.setStyleSheet(f"color: {color}" if color else "")
        self.say("mission: " + text, color)

    def start(self) -> None:
        """Check, optionally drive forward to find the heading, then switch NAV WP on and watch it start."""
        link = self.get_link()
        if link is None or not self.heartbeat_on():
            self._run_say("not connected, or watch only (heartbeat off)", ORANGE)
            return
        state = link.snapshot()
        if not state.get("armed"):
            self._run_say("arm the robot first (robot tab)", ORANGE)
            return
        if self.on_robot is None or not self.on_robot or not mission.same_points(self.points, self.on_robot):
            self._run_say("send the points first (the robot must hold exactly what the map shows)", ORANGE)
            return
        gps = state.get("gps") or {}
        if gps.get("fix", 0) < 3:
            self._run_say("no 3D fix", ORANGE)
            return
        self.run_start_pos = self._robot_local()
        self.run_since = time.monotonic()
        self.run_phase = "drive" if self.heading_drive.isChecked() else "switch"
        if self.run_phase == "drive":
            self._run_say(f"driving forward {self.drive_cm.value():.0f} cm to find the heading…")
        self.run_timer.start()
        self._run_step()

    def pause(self) -> None:
        """NAV WP off (hold the off value); the robot stays armed."""
        self._stop_run()
        if self.send([(int(self.cfg["channel"]), int(self.cfg["off_us"]))], 0):
            self._run_say("paused: NAV WP off")

    def _stop_run(self) -> None:
        """End the start sequence (not the mission)."""
        self.run_timer.stop()
        self.run_phase = None

    def _run_step(self) -> None:
        """One step of the start sequence (every 150 ms)."""
        cfg, thr, yaw = self.cfg, self.config["throttle"], self.config["yaw"]
        link = self.get_link()
        if link is None:
            self._stop_run()
            return
        now = time.monotonic()
        state = link.snapshot()
        if self.run_phase == "drive":
            here = self._robot_local()
            moved = math.hypot(here[0] - self.run_start_pos[0], here[1] - self.run_start_pos[1]) \
                if here and self.run_start_pos else 0.0
            if moved * 100 >= self.drive_cm.value() or now - self.run_since > 5.0:
                self.send([(thr["channel"], thr["stop_us"]), (yaw["channel"], yaw["center_us"])], 300, quiet=True)
                if moved * 100 < self.drive_cm.value():
                    self._run_say(f"moved only {moved * 100:.0f} cm in 5 s: not started (throttle? wheels?)", RED)
                    self._stop_run()
                    return
                self.run_phase = "switch"
            else:
                speed = self.drive_speed.value() / 100
                value = int(round(thr["stop_us"] + (thr["forward_us"] - thr["stop_us"]) * speed))
                self.send([(thr["channel"], value), (yaw["channel"], yaw["center_us"])], int(self.config["drive_ms"]),
                          quiet=True)
                return
        if self.run_phase == "switch":
            if self.send([(int(cfg["mode_channel"]), int(cfg["mode_us"])), (int(cfg["channel"]), int(cfg["on_us"]))], 0):
                self.run_phase = "wait"
                self.run_since = now
                self._run_say("NAV WP on, waiting for the robot…")
            else:
                self._stop_run()
            return
        if self.run_phase == "wait":
            mission_state = (state.get("mission") or {}).get("state")
            if state.get("mode") == "AUTO" or mission_state == "active":
                self._run_say("mission running", GREEN)
                self._stop_run()
            elif now - self.run_since > 3.0:
                self.send([(int(cfg["channel"]), int(cfg["off_us"]))], 0, quiet=True)
                self._run_say("NAV WP did not start; switched off again. Usual reasons: no heading (no compass and"
                              " ahrs_gps_yaw_dist_cm = 0), no home position (arm with a 3D fix), or the robot's"
                              " messages (see the log).", RED)
                self._stop_run()

    # -- display -------------------------------------------------------------------------------------------------
    def refresh(self, state: dict) -> None:
        """Robot position on the map and the robot's mission progress (window timer)."""
        self.map.set_data(self.track.local_points(), None)
        info = state.get("mission")
        if info is None:
            self.robot_label.setText("robot mission: - (no MISSION_CURRENT received)")
            self.map.active_index = None
        else:
            total = info.get("total")
            active = info["state"] == "active"
            self.map.active_index = info["seq"] if active else None
            self.robot_label.setText(f"robot mission: {info['state']}" +
                                     (f", point {info['seq'] + 1} of {total}" if active and total else
                                      (f", {total} points" if total is not None else "")))
            self.robot_label.setStyleSheet(f"color: {GREEN}" if active else "")
        if self.points and self._ref() and not self.map.waypoints:
            self.update_points()     # the first fix arrived after loading points
