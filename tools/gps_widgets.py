"""GPS tab of the robot window: track map in local metres, accuracy plot, fix and precision statistics, logging.

The map is drawn in metres around the robot (no map tiles): it works offline in the field and stays readable at
RTK level, where a tile map would be blurred. Colours: red no fix, blue 3D, orange DGPS / RTK float, green RTK fixed.
"""
from __future__ import annotations

import math
import time
from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets

import gps_track

FIX_COLORS = {0: "#d64545", 1: "#d64545", 2: "#d64545", 3: "#3b78c4", 4: "#d98a1c", 5: "#d98a1c", 6: "#2e9e4f",
              7: "#888888", 8: "#888888"}
LOG_DIR = Path(__file__).resolve().parents[1] / "logs"
MAX_DRAWN_POINTS = 6000


def fix_color(fix: int) -> QtGui.QColor:
    """Display colour of a fix type."""
    return QtGui.QColor(FIX_COLORS.get(fix, "#888888"))


def nice_step(value: float) -> float:
    """1, 2 or 5 times a power of ten, at least value."""
    if value <= 0:
        return 1.0
    power = 10 ** math.floor(math.log10(value))
    for factor in (1, 2, 5, 10):
        if factor * power >= value:
            return factor * power
    return 10 * power


def metres_text(value: float) -> str:
    """Distance with a readable unit."""
    if value < 0.01:
        return f"{value * 1000:.0f} mm"
    if value < 1:
        return f"{value * 100:.0f} cm" if value >= 0.1 else f"{value * 100:.1f} cm"
    if value < 1000:
        return f"{value:.0f} m" if value >= 10 else f"{value:.1f} m"
    return f"{value / 1000:.1f} km"


class TrackMap(QtWidgets.QWidget):
    """Track in local metres: wheel zooms, drag pans, double click fits; 'follow' keeps the robot in the middle."""

    def __init__(self, track: gps_track.GpsTrack, parent=None):
        super().__init__(parent)
        self.track = track
        self.setMinimumSize(320, 320)
        self.metres_per_px = 0.05
        self.center = (0.0, 0.0)        # local metres shown in the middle
        self.follow = True
        self.precision: dict | None = None
        self.drag_from: QtCore.QPointF | None = None
        self.points: list = []
        self.setMouseTracking(True)
        self.setToolTip("Wheel: zoom   drag: pan (stops follow)   double click: fit the whole track")

    def set_data(self, points: list, precision: dict | None) -> None:
        """New track points (east, north, fix, h_acc cm) and the precision of the last window."""
        self.points = points
        self.precision = precision
        if self.follow and points:
            self.center = (points[-1][0], points[-1][1])
        self.update()

    def fit(self) -> None:
        """Zoom and pan so the whole track is visible."""
        if not self.points:
            return
        east = [p[0] for p in self.points]
        north = [p[1] for p in self.points]
        span = max(max(east) - min(east), max(north) - min(north), 0.2)
        self.center = ((max(east) + min(east)) / 2, (max(north) + min(north)) / 2)
        self.metres_per_px = span * 1.2 / max(min(self.width(), self.height()), 1)
        self.follow = False
        self.update()

    def to_screen(self, east: float, north: float) -> QtCore.QPointF:
        """Local metres to widget pixels (north up)."""
        return QtCore.QPointF(self.width() / 2 + (east - self.center[0]) / self.metres_per_px,
                              self.height() / 2 - (north - self.center[1]) / self.metres_per_px)

    def wheelEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Zoom by a factor of 1.25 per wheel step."""
        steps = event.angleDelta().y() / 120
        self.metres_per_px = min(max(self.metres_per_px * (0.8 ** steps), 0.0005), 500.0)
        self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Start panning."""
        self.drag_from = event.position()

    def mouseMoveEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Pan with the mouse; stops following the robot."""
        if self.drag_from is None:
            return
        delta = event.position() - self.drag_from
        self.drag_from = event.position()
        self.center = (self.center[0] - delta.x() * self.metres_per_px, self.center[1] + delta.y() * self.metres_per_px)
        self.follow = False
        self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802 - Qt name
        """End panning."""
        self.drag_from = None

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Fit the track."""
        self.fit()

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Grid, track, precision circle, the robot with its accuracy circle, scale and legend."""
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        palette = self.palette()
        painter.fillRect(self.rect(), palette.color(QtGui.QPalette.Base))
        text_color = palette.color(QtGui.QPalette.Text)
        grid_color = QtGui.QColor(text_color)
        grid_color.setAlpha(40)

        # grid every 'step' metres, about 80 px apart
        step = nice_step(80 * self.metres_per_px)
        painter.setPen(QtGui.QPen(grid_color, 1))
        half_w = self.width() / 2 * self.metres_per_px
        half_h = self.height() / 2 * self.metres_per_px
        e = math.floor((self.center[0] - half_w) / step) * step
        while e <= self.center[0] + half_w:
            x = self.to_screen(e, 0).x()
            painter.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, self.height()))
            e += step
        n = math.floor((self.center[1] - half_h) / step) * step
        while n <= self.center[1] + half_h:
            y = self.to_screen(0, n).y()
            painter.drawLine(QtCore.QPointF(0, y), QtCore.QPointF(self.width(), y))
            n += step

        points = self.points
        if len(points) > MAX_DRAWN_POINTS:     # keep the newest points complete, thin out the older ones
            keep = MAX_DRAWN_POINTS // 2
            older = points[:-keep]
            stride = max(1, len(older) // keep)
            points = older[::stride] + points[-keep:]
        painter.setPen(QtCore.Qt.NoPen)
        for east, north, fix, _ in points:
            painter.setBrush(fix_color(fix))
            painter.drawEllipse(self.to_screen(east, north), 2.0, 2.0)

        if self.precision and self.track.ref:
            mean = gps_track.to_local(self.precision["mean_lat"], self.precision["mean_lon"], *self.track.ref)
            radius = self.precision["cep95_m"] / self.metres_per_px
            painter.setBrush(QtCore.Qt.NoBrush)
            painter.setPen(QtGui.QPen(text_color, 1, QtCore.Qt.DashLine))
            painter.drawEllipse(self.to_screen(*mean), radius, radius)
            centre = self.to_screen(*mean)
            painter.drawLine(centre + QtCore.QPointF(-5, 0), centre + QtCore.QPointF(5, 0))
            painter.drawLine(centre + QtCore.QPointF(0, -5), centre + QtCore.QPointF(0, 5))

        if self.points:
            east, north, fix, h_acc = self.points[-1]
            where = self.to_screen(east, north)
            if h_acc is not None:
                radius = h_acc / 100 / self.metres_per_px
                color = fix_color(fix)
                fill = QtGui.QColor(color)
                fill.setAlpha(50)
                painter.setPen(QtGui.QPen(color, 1))
                painter.setBrush(fill)
                painter.drawEllipse(where, radius, radius)
            painter.setPen(QtGui.QPen(text_color, 2))
            painter.setBrush(fix_color(fix))
            painter.drawEllipse(where, 6, 6)
        else:
            painter.setPen(text_color)
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, "no position yet (needs a 3D fix)")

        # scale bar, north and legend
        painter.setPen(QtGui.QPen(text_color, 2))
        bar_px = step / self.metres_per_px
        y = self.height() - 16
        painter.drawLine(QtCore.QPointF(12, y), QtCore.QPointF(12 + bar_px, y))
        painter.drawLine(QtCore.QPointF(12, y - 4), QtCore.QPointF(12, y + 4))
        painter.drawLine(QtCore.QPointF(12 + bar_px, y - 4), QtCore.QPointF(12 + bar_px, y + 4))
        painter.drawText(QtCore.QPointF(16 + bar_px, y + 5), metres_text(step))
        painter.drawText(QtCore.QPointF(self.width() - 20, 20), "N")
        painter.drawLine(QtCore.QPointF(self.width() - 16, 46), QtCore.QPointF(self.width() - 16, 26))
        x = 12
        for name, fix in (("no fix", 1), ("3D", 3), ("DGPS/float", 5), ("fixed", 6)):
            painter.setPen(QtCore.Qt.NoPen)
            painter.setBrush(fix_color(fix))
            painter.drawEllipse(QtCore.QPointF(x + 4, 14), 4, 4)
            painter.setPen(text_color)
            painter.drawText(QtCore.QPointF(x + 12, 18), name)
            x += 14 + painter.fontMetrics().horizontalAdvance(name) + 10
        if self.precision:
            painter.drawText(QtCore.QPointF(12, 36), f"dashed: CEP95 of the last {self.precision['window_s']:.0f} s")
        painter.end()


class AccuracyPlot(QtWidgets.QWidget):
    """Reported horizontal accuracy of the last 120 s on a log scale (1 cm .. 100 m), coloured by fix type."""

    WINDOW_S = 120.0

    def __init__(self, parent=None):
        super().__init__(parent)
        self.series: list = []
        self.setMinimumHeight(130)

    def set_data(self, series: list) -> None:
        """(seconds ago, h_acc cm, fix) samples."""
        self.series = series
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802 - Qt name
        """Axis lines at 1 cm, 10 cm, 1 m, 10 m, 100 m and the samples."""
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        palette = self.palette()
        painter.fillRect(self.rect(), palette.color(QtGui.QPalette.Base))
        text_color = palette.color(QtGui.QPalette.Text)
        grid_color = QtGui.QColor(text_color)
        grid_color.setAlpha(50)
        left, top, bottom = 44, 8, self.height() - 18
        right = self.width() - 8

        def y_of(cm: float) -> float:
            value = min(max(cm, 1.0), 10000.0)
            return bottom - (math.log10(value) / 4) * (bottom - top)

        for cm, label in ((1, "1 cm"), (10, "10 cm"), (100, "1 m"), (1000, "10 m"), (10000, "100 m")):
            y = y_of(cm)
            painter.setPen(QtGui.QPen(grid_color, 1))
            painter.drawLine(QtCore.QPointF(left, y), QtCore.QPointF(right, y))
            painter.setPen(text_color)
            painter.drawText(QtCore.QPointF(2, y + 4), label)
        painter.drawText(QtCore.QPointF(left, self.height() - 3), f"-{self.WINDOW_S:.0f} s")
        painter.drawText(QtCore.QPointF(right - 24, self.height() - 3), "now")
        painter.setPen(QtCore.Qt.NoPen)
        for ago, h_acc, fix in self.series:
            x = right - (ago / self.WINDOW_S) * (right - left)
            painter.setBrush(fix_color(fix))
            painter.drawEllipse(QtCore.QPointF(x, y_of(h_acc)), 1.8, 1.8)
        painter.end()


def duration_text(seconds: float | None) -> str:
    """mm:ss or h:mm:ss."""
    if seconds is None:
        return "-"
    seconds = int(seconds)
    return f"{seconds // 3600}:{seconds % 3600 // 60:02d}:{seconds % 60:02d}" if seconds >= 3600 else \
        f"{seconds // 60}:{seconds % 60:02d}"


def stats_text(summary: dict, precision: dict | None, precision_fixed: dict | None) -> dict[str, str]:
    """Text of the statistics rows."""
    first = summary["first"]
    shares = "  ".join(f"{name} {pct:.0f} %" for name, pct in summary["shares"].items()) or "-"

    def scatter(p: dict | None) -> str:
        if p is None:
            return "- (needs 5 solutions)"
        return (f"CEP50 {metres_text(p['cep50_m'])}  CEP95 {metres_text(p['cep95_m'])}  2DRMS {metres_text(p['drms2_m'])}"
                f"  (n {p['n']})")

    rows = {"session": f"{duration_text(summary['session_s'])}, {summary['count']} solutions, "
                       f"{summary['points']} with position",
            "shares": shares,
            "first": "  ".join(f"{name} {duration_text(first[name]) if name in first else '-'}"
                               for name in ("3D", "RTK float", "RTK fixed")),
            "losses": str(summary["fixed_losses"]),
            "scatter": scatter(precision),
            "scatter_fixed": scatter(precision_fixed),
            "std": "-" if precision is None else
                   f"east {metres_text(precision['std_e_m'])}  north {metres_text(precision['std_n_m'])}"
                   f"  up {metres_text(precision['std_u_m'])}  max {metres_text(precision['max_m'])}"}
    return rows


class GpsPanel(QtWidgets.QWidget):
    """The GPS tab: map on the left, numbers, accuracy plot and logging on the right."""

    def __init__(self, track: gps_track.GpsTrack, logger: gps_track.GpsLogger, say, parent=None):
        """
        :param say: function(text, color=None) that writes a line into the window's message log
        """
        super().__init__(parent)
        self.track = track
        self.logger = logger
        self.say = say
        self.connection_getter = lambda: None
        self.latest: dict | None = None
        layout = QtWidgets.QHBoxLayout(self)
        self.map = TrackMap(track)
        layout.addWidget(self.map, 3)
        side = QtWidgets.QVBoxLayout()
        layout.addLayout(side, 2)

        self.fix_label = QtWidgets.QLabel("-")
        self.fix_label.setStyleSheet("font-weight: bold; font-size: 18px")
        side.addWidget(self.fix_label)
        self.now_label = QtWidgets.QLabel("-")
        self.now_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        side.addWidget(self.now_label)

        grid = QtWidgets.QGridLayout()
        self.rows: dict[str, QtWidgets.QLabel] = {}
        titles = [("session", "Session"), ("shares", "Time in fix"), ("first", "Time to first"),
                  ("losses", "RTK fixed lost"), ("scatter", "Scatter 60 s, 3D+"), ("scatter_fixed", "Scatter 60 s, fixed"),
                  ("std", "Std dev 60 s")]
        for i, (key, title) in enumerate(titles):
            grid.addWidget(QtWidgets.QLabel(title + ":"), i, 0, QtCore.Qt.AlignTop)
            label = QtWidgets.QLabel("-")
            label.setWordWrap(True)
            label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            grid.addWidget(label, i, 1)
            self.rows[key] = label
        side.addLayout(grid)
        hint = QtWidgets.QLabel("Scatter = how far the positions spread around their mean: the real precision only "
                                "while the robot stands still. Accuracy = what the receiver estimates.")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #888888")
        side.addWidget(hint)
        side.addWidget(QtWidgets.QLabel("Reported horizontal accuracy, last 120 s:"))
        self.plot = AccuracyPlot()
        side.addWidget(self.plot)

        view_row = QtWidgets.QHBoxLayout()
        self.follow_box = QtWidgets.QCheckBox("Follow robot")
        self.follow_box.setChecked(True)
        self.follow_box.toggled.connect(self._set_follow)
        view_row.addWidget(self.follow_box)
        view_row.addWidget(QtWidgets.QPushButton("Fit track", clicked=self.map.fit))
        view_row.addWidget(QtWidgets.QPushButton("Clear track + stats", clicked=self.clear))
        side.addLayout(view_row)
        place_row = QtWidgets.QHBoxLayout()
        place_row.addWidget(QtWidgets.QPushButton("Copy position", clicked=self.copy_position))
        place_row.addWidget(QtWidgets.QPushButton("Open in OpenStreetMap", clicked=self.open_osm))
        side.addLayout(place_row)

        log_row = QtWidgets.QHBoxLayout()
        self.log_button = QtWidgets.QPushButton("Start log", clicked=self.toggle_log)
        self.tlog_box = QtWidgets.QCheckBox("also .tlog (all MAVLink)")
        self.tlog_box.setChecked(True)
        log_row.addWidget(self.log_button)
        log_row.addWidget(self.tlog_box)
        log_row.addWidget(QtWidgets.QPushButton("Open log folder", clicked=self.open_folder))
        side.addLayout(log_row)
        self.log_label = QtWidgets.QLabel(f"logs go to {LOG_DIR}")
        self.log_label.setWordWrap(True)
        self.log_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        side.addWidget(self.log_label)
        side.addStretch(1)
        for widget in self.findChildren(QtWidgets.QAbstractButton):
            widget.setFocusPolicy(QtCore.Qt.ClickFocus)     # keep W/A/S/D and Space for the robot window

    def _set_follow(self, on: bool) -> None:
        """Follow the robot on the map."""
        self.map.follow = on
        self.map.update()

    def clear(self) -> None:
        """Start a new track and new statistics (the log keeps running)."""
        self.track.clear()
        self.say("GPS track and statistics cleared")

    def copy_position(self) -> None:
        """Latest position as 'lat, lon' to the clipboard."""
        if self.latest:
            text = f"{self.latest['lat']:.8f}, {self.latest['lon']:.8f}"
            QtWidgets.QApplication.clipboard().setText(text)
            self.say(f"copied {text}")

    def open_osm(self) -> None:
        """Show the latest position in the browser (OpenStreetMap)."""
        if self.latest and self.latest["fix"] >= 3:
            lat, lon = self.latest["lat"], self.latest["lon"]
            QtGui.QDesktopServices.openUrl(QtCore.QUrl(
                f"https://www.openstreetmap.org/?mlat={lat:.7f}&mlon={lon:.7f}#map=19/{lat:.7f}/{lon:.7f}"))
        else:
            self.say("no position yet (needs a 3D fix)")

    def open_folder(self) -> None:
        """Open the log folder in Finder / Explorer."""
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(LOG_DIR)))

    def toggle_log(self) -> None:
        """Start or stop logging."""
        if self.logger.active:
            directory = self.logger.directory
            paths = self.stop_log()
            self.log_label.setText("saved: " + "  ".join(p.name for p in paths.values()) + f"  in {directory}")
            return
        connection = self.connection_getter() if self.tlog_box.isChecked() else None
        paths = self.logger.start(LOG_DIR, connection, session=True)
        self.log_button.setText("Stop log")
        self.log_label.setText(f"logging to {self.logger.directory}")
        self.say(f"logging to {self.logger.directory}: " + ", ".join(p.name for p in paths.values()))

    def stop_log(self) -> dict:
        """Stop logging if it runs; returns the files written."""
        if not self.logger.active:
            return {}
        rows = self.logger.rows
        paths = self.logger.stop()
        self.log_button.setText("Start log")
        self.say(f"log saved ({rows} solutions): " + ", ".join(str(p) for p in paths.values()))
        return paths

    def refresh(self, gps: dict | None) -> None:
        """Update everything from the track and the link snapshot's 'gps' entry (call a few times a second)."""
        now = time.monotonic()
        if gps is not None and gps.get("source") == "ADUM_GPS_PVT":
            self.latest = gps
            fix = gps["fix"]
            corrections = "corrections in use" if gps.get("flags", 0) & 2 else "no corrections"
            if gps.get("corr_age_s") is not None:
                corrections += f" ({gps['corr_age_s']:.1f} s old)"
            self.fix_label.setText(f"{gps['fix_name']}   {gps['sats'] if gps.get('sats') is not None else '-'} sats")
            self.fix_label.setStyleSheet(f"font-weight: bold; font-size: 18px; color: {FIX_COLORS.get(fix, '#888888')}")
            h_acc, v_acc = gps.get("h_acc_cm"), gps.get("v_acc_cm")
            pdop = f"  pDOP {gps['pdop']:.2f}" if gps.get("pdop") is not None else ""
            self.now_label.setText(
                f"accuracy h {metres_text(h_acc / 100) if h_acc is not None else '-'}"
                f"  v {metres_text(v_acc / 100) if v_acc is not None else '-'}{pdop}\n"
                f"{corrections}, {gps['rate_hz']:.1f} Hz\n"
                f"{gps['lat']:.8f}, {gps['lon']:.8f}  {gps.get('alt_msl_m', 0):.2f} m MSL")
        elif gps is None:
            self.fix_label.setText("no GPS data")
            self.fix_label.setStyleSheet("font-weight: bold; font-size: 18px; color: #888888")
        precision = self.track.precision(now)
        precision_fixed = self.track.precision(now, min_fix=6)
        for key, text in stats_text(self.track.summary(now), precision, precision_fixed).items():
            self.rows[key].setText(text)
        self.map.set_data(self.track.local_points(), precision)
        self.follow_box.blockSignals(True)
        self.follow_box.setChecked(self.map.follow)
        self.follow_box.blockSignals(False)
        self.plot.set_data(self.track.accuracy_series(now, AccuracyPlot.WINDOW_S))
        if self.logger.active:
            tlog = f", tlog {self.logger.tlog.bytes // 1024} kB" if self.logger.tlog else ""
            self.log_label.setText(f"logging: {self.logger.rows} solutions{tlog} -> {self.logger.paths['csv'].name}")
