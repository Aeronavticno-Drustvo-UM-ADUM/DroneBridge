#!/usr/bin/env python3
"""Window for the fake ADUM_GPS_PVT stream (pvt_emulator.py): pick a port, start, and change everything live.

Start:  ~/venv-mav/bin/python test/pvt_emulator_gui.py
Needs:  PySide6, pyserial

Every setting applies to the next frame while the stream runs (press Enter or leave the field). Changing the mode
also sets the share of frames sent to that mode's default (lossy 60 %, otherwise 100 %); change it afterwards if
you want another value. The track shows the last 30 s: green = sent, red = dropped.
"""
from __future__ import annotations

import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pvt_emulator as pe  # noqa: E402

try:
    from PySide6 import QtCore, QtGui, QtWidgets
except ImportError:  # pragma: no cover - reported in main()
    QtCore = QtGui = QtWidgets = None

BAUDS = ["9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600"]
ESPRESSIF_VID = 0x303A
GREEN, RED, ORANGE, BLUE, GREY = "#2e9d4f", "#d64545", "#d98a1c", "#2f6fd6", "#9a9a9a"
MODE_TEXT = {"fixed": "fixed: RTK fixed, 1.4 cm, all frames",
             "float": "float: RTK float, 14 cm, all frames",
             "lossy": "lossy: RTK fixed, 1.4 cm, 60 % of frames"}


def parse_latlon(text: str) -> tuple[float, float]:
    """'46.55905, 15.63816' or '46.55905 15.63816' (as copied from a map or the INAV Configurator) -> (lat, lon)."""
    parts = [p for p in re.split(r"[,;\s]+", text.strip()) if p]
    if len(parts) != 2:
        raise ValueError("centre: enter latitude and longitude, e.g. 46.55905, 15.63816")
    return float(parts[0]), float(parts[1])


def list_ports() -> list[tuple[str, str, bool]]:
    """(device, description, is an ESP32 USB port) of every USB serial port."""
    from serial.tools import list_ports as lp
    return [(p.device, p.description or "", p.vid == ESPRESSIF_VID) for p in lp.comports() if p.vid is not None]


class TrackView(QtWidgets.QWidget if QtWidgets else object):
    """Top-down view in metres around the centre: the circle, recent positions and the current one with its course."""

    def __init__(self):
        """Empty view."""
        super().__init__()
        self.setMinimumSize(320, 320)
        self.track: list[tuple[float, float, bool]] = []
        self.radius = 0.0
        self.course = 0.0
        self.moving = False

    def set_data(self, track: list, radius: float, course: float, moving: bool) -> None:
        """New positions (north m, east m, sent) and the circle; repaints."""
        self.track, self.radius, self.course, self.moving = track, radius, course, moving
        self.update()

    def paintEvent(self, event) -> None:
        """Draw circle, cross, scale, track dots and the current position."""
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor("#fbfbfb"))
        w, h = self.width(), self.height()
        cx, cy = w / 2, h / 2
        extent = max(self.radius * 1.25, 5.0)                       # metres from centre to the nearest edge
        scale = (min(w, h) / 2 - 12) / extent                       # pixels per metre

        def xy(north: float, east: float) -> QtCore.QPointF:
            """Screen point of a position (north up, east right)."""
            return QtCore.QPointF(cx + east * scale, cy - north * scale)

        p.setPen(QtGui.QPen(QtGui.QColor("#dddddd"), 1))
        p.drawLine(QtCore.QPointF(cx, 8), QtCore.QPointF(cx, h - 8))
        p.drawLine(QtCore.QPointF(8, cy), QtCore.QPointF(w - 8, cy))
        if self.radius > 0:
            p.setPen(QtGui.QPen(QtGui.QColor(GREY), 1, QtCore.Qt.DashLine))
            p.drawEllipse(QtCore.QPointF(cx, cy), self.radius * scale, self.radius * scale)
        p.setPen(QtGui.QColor("#555555"))
        p.drawText(10, 18, "N ↑")
        p.drawText(10, h - 10, f"radius {self.radius:g} m" if self.radius > 0 else "standing still")
        p.setPen(QtCore.Qt.NoPen)
        for north, east, sent in self.track:
            p.setBrush(QtGui.QColor(GREEN if sent else RED))
            p.drawEllipse(xy(north, east), 2.5, 2.5)
        if self.track:
            north, east, _ = self.track[-1]
            here = xy(north, east)
            p.setBrush(QtGui.QColor(BLUE))
            p.drawEllipse(here, 6, 6)
            if self.moving:
                a = math.radians(self.course)
                p.setPen(QtGui.QPen(QtGui.QColor(BLUE), 2))
                p.drawLine(here, QtCore.QPointF(here.x() + 22 * math.sin(a), here.y() - 22 * math.cos(a)))
        p.end()


class MainWindow(QtWidgets.QMainWindow if QtWidgets else object):
    """Port, stream settings, live counters and the track view."""

    def __init__(self):
        """Build the window around one emulator; nothing is sent until Start."""
        super().__init__()
        self.setWindowTitle("ADUM_GPS_PVT emulator")
        self.resize(980, 620)
        self.ser = None
        self.drain = None       # reads what the unit sends back, so its USB never backs up
        self.emu = pe.Emulator(self._write)
        self.error_shown = None

        # Connection row
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.port.setMinimumWidth(280)
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDS)
        self.baud.setCurrentText("115200")
        self.baud.setToolTip("Ignored by the ground unit's USB port; use the FC UART's baud for a USB-TTL adapter")
        rescan = QtWidgets.QPushButton("Rescan")
        rescan.clicked.connect(self.rescan)
        self.start_button = QtWidgets.QPushButton("Start")
        self.start_button.setMinimumWidth(110)
        self.start_button.clicked.connect(self.toggle)
        conn = QtWidgets.QGroupBox("Port: ground unit USB (radio to every AIR) or USB-TTL on an FC UART")
        row = QtWidgets.QHBoxLayout(conn)
        row.addWidget(self.port, 1)
        row.addWidget(rescan)
        row.addWidget(self.baud)
        row.addWidget(self.start_button)

        # Settings
        s = self.emu.settings()
        self.mode = QtWidgets.QComboBox()
        for key, text in MODE_TEXT.items():
            self.mode.addItem(text, key)
        self.mode.currentIndexChanged.connect(self.mode_changed)
        self.delivery = self._spin(0, 100, 0, 100 * s.delivery, " %", 5)
        self.delivery.setToolTip("Share of frames sent; the rest is dropped at random. 0 % = link lost")
        self.rate = self._spin(1, pe.MAX_RATE_HZ, 1, s.rate, " Hz", 1)
        self.rate.setToolTip("Frames per second, sent or dropped. The plane INAV expects 20 Hz; "
                             "200 ms without a frame = RTK link lost")
        self.centre = QtWidgets.QLineEdit(f"{s.lat:.7f}, {s.lon:.7f}")
        self.centre.setToolTip("Paste 'lat, lon', e.g. from the INAV Configurator GPS tab, then press Enter")
        self.centre.editingFinished.connect(self.apply)
        feri = QtWidgets.QPushButton("FERI")
        feri.setToolTip("UM FERI, Maribor")
        feri.clicked.connect(self.set_feri)
        centre_row = QtWidgets.QHBoxLayout()
        centre_row.addWidget(self.centre, 1)
        centre_row.addWidget(feri)
        self.alt = self._spin(-500, 9000, 1, s.alt, " m", 1)
        self.radius = self._spin(0, 5000, 1, s.radius, " m", 5)
        self.radius.setToolTip("0 = stand still at the centre (for INAV to accept the data, stand at the plane)")
        self.speed = self._spin(0, 100, 1, s.speed, " m/s", 0.5)
        self.sysid = self._spin(1, 255, 0, s.sysid, "", 1)
        self.sysid.setToolTip("MAVLink system id of the sender; anything but the plane INAV's own id")
        self.compid = self._spin(0, 255, 0, s.compid, "", 1)
        self.corr_age = self._spin(0, 120, 1, s.corr_age, " s", 0.5)
        self.corr_age.setToolTip("Age of the RTK corrections (corr_age, sent in RTK modes); 0 = not available")
        form_box = QtWidgets.QGroupBox("Stream (changes apply at once)")
        form = QtWidgets.QFormLayout(form_box)
        form.addRow("Mode", self.mode)
        form.addRow("Frames sent", self.delivery)
        form.addRow("Rate", self.rate)
        form.addRow("Centre lat, lon", centre_row)
        form.addRow("Altitude MSL", self.alt)
        form.addRow("Circle radius", self.radius)
        form.addRow("Speed", self.speed)
        form.addRow("System id", self.sysid)
        form.addRow("Component id", self.compid)
        form.addRow("Correction age", self.corr_age)

        # Counters
        self.values: dict[str, QtWidgets.QLabel] = {}
        stats_box = QtWidgets.QGroupBox("Counters")
        grid = QtWidgets.QFormLayout(stats_box)
        for key, label in (("state", "State"), ("fix", "Sending"), ("sent", "Sent / built"), ("rate", "Sent per second"),
                           ("gap", "Since last sent"), ("longest", "Longest gap"), ("stale", "Gaps ≥ 200 ms"),
                           ("pos", "Position"), ("course", "Course"), ("rx", "Received (radio → PC)")):
            value = QtWidgets.QLabel("-")
            value.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            self.values[key] = value
            grid.addRow(label, value)
        self.values["stale"].setToolTip("Each one is a moment the plane INAV reports the RTK link as lost")
        reset = QtWidgets.QPushButton("Reset counters")
        reset.clicked.connect(self.emu.reset_stats)
        grid.addRow(reset)

        self.view = TrackView()
        left = QtWidgets.QVBoxLayout()
        left.addWidget(form_box)
        left.addWidget(stats_box)
        left.addStretch(1)
        body = QtWidgets.QHBoxLayout()
        body.addLayout(left)
        body.addWidget(self.view, 1)
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addWidget(conn)
        layout.addLayout(body, 1)
        self.setCentralWidget(central)
        self.statusBar().showMessage("Choose the port and press Start. Settings can be changed while sending.")

        self.rescan()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        self.refresh()

    def _spin(self, low: float, high: float, decimals: int, value: float, suffix: str, step: float):
        """A number field that applies its value on Enter, focus loss or the arrows (not on every keystroke)."""
        box = QtWidgets.QDoubleSpinBox()
        box.setRange(low, high)
        box.setDecimals(decimals)
        box.setSingleStep(step)
        box.setSuffix(suffix)
        box.setValue(value)
        box.setKeyboardTracking(False)
        box.valueChanged.connect(self.apply)
        return box

    def _write(self, frame: bytes) -> None:
        """Send one frame (called from the emulator thread)."""
        self.ser.write(frame)

    def rescan(self) -> None:
        """Fill the port list; preselect the first ESP32 USB port if nothing is chosen yet."""
        current = self.port.currentText()
        self.port.clear()
        try:
            ports = list_ports()
        except Exception as exc:        # pyserial missing or the OS refused: shown, list stays empty
            self.statusBar().showMessage(f"Port list failed: {exc}")
            return
        for device, description, _ in ports:
            self.port.addItem(device)
            self.port.setItemData(self.port.count() - 1, description, QtCore.Qt.ToolTipRole)
        esp = [d for d, _, is_esp in ports if is_esp]
        self.port.setCurrentText(current or (esp[0] if esp else ""))

    def mode_changed(self) -> None:
        """New mode: take its default share of frames sent, then apply everything."""
        default = pe.MODES[self.mode.currentData()][4]
        self.delivery.blockSignals(True)
        self.delivery.setValue(100 * default)
        self.delivery.blockSignals(False)
        self.apply()

    def set_feri(self) -> None:
        """Centre on FERI."""
        self.centre.setText(f"{pe.FERI_LAT:.7f}, {pe.FERI_LON:.7f}")
        self.apply()

    def apply(self) -> None:
        """Hand every field to the emulator; an invalid value is reported and the old settings stay."""
        try:
            lat, lon = parse_latlon(self.centre.text())
            s = self.emu.update(mode=self.mode.currentData(), delivery=self.delivery.value() / 100,
                                rate=self.rate.value(), lat=lat, lon=lon, alt=self.alt.value(),
                                radius=self.radius.value(), speed=self.speed.value(),
                                sysid=int(self.sysid.value()), compid=int(self.compid.value()),
                                corr_age=self.corr_age.value())
        except ValueError as exc:
            self.statusBar().showMessage(f"Not applied: {exc}")
            return
        self.statusBar().showMessage(f"Applied: {s.mode}, {s.delivery:.0%} sent, {s.rate:g} Hz, centre "
                                     f"{s.lat:.7f} {s.lon:.7f}, radius {s.radius:g} m, sysid {s.sysid}")

    def toggle(self) -> None:
        """Start sending on the chosen port, or stop and close it."""
        if self.emu.running:
            self.stop()
            return
        port = self.port.currentText().strip()
        if not port:
            self.statusBar().showMessage("Choose a port first.")
            return
        try:
            self.ser = pe.open_port(port, int(self.baud.currentText()))
        except Exception as exc:        # busy, unplugged, no permission
            QtWidgets.QMessageBox.warning(self, "ADUM_GPS_PVT emulator", f"Cannot open {port}: {exc}")
            return
        self.error_shown = None
        self.drain = pe.Drain(self.ser)
        self.emu.start()
        self.port.setEnabled(False)
        self.baud.setEnabled(False)
        self.start_button.setText("Stop")
        self.statusBar().showMessage(f"Sending to {port}.")

    def stop(self) -> None:
        """Stop the stream and release the port."""
        self.emu.stop()
        if self.drain is not None:
            self.drain.stop()
            self.drain = None
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:           # already gone (unplugged)
                pass
            self.ser = None
        self.port.setEnabled(True)
        self.baud.setEnabled(True)
        self.start_button.setText("Start")

    def refresh(self) -> None:
        """Counters, track view, and the error of a stream that stopped by itself."""
        st = self.emu.stats()
        s = self.emu.settings()
        if st["error"] and not st["running"] and self.ser is not None:
            self.stop()
            self.statusBar().showMessage(f"Stopped: {st['error']}")
        fix, h_acc = pe.MODES[s.mode][0], pe.MODES[s.mode][1]
        v = self.values
        v["state"].setText("sending" if st["running"] else "stopped")
        v["state"].setStyleSheet(f"color: {GREEN if st['running'] else GREY}; font-weight: bold")
        v["fix"].setText(f"{pe.FIX_NAMES[fix]}, hAcc {h_acc / 10:g} cm, {s.delivery:.0%} of {s.rate:g} Hz, "
                         f"sysid {s.sysid}")
        share = st["sent"] / max(st["frames"], 1)
        v["sent"].setText(f"{st['sent']} / {st['frames']}  ({share:.0%})")
        v["rate"].setText(f"{st['sent_per_s']}")
        gap = st["current_gap"]
        if gap is None or not st["running"]:
            v["gap"].setText("-")
            v["gap"].setStyleSheet("")
        else:
            v["gap"].setText(f"{gap * 1000:.0f} ms")
            v["gap"].setStyleSheet(f"color: {RED}" if gap >= pe.STALE_S else "")
        v["longest"].setText(f"{st['longest_gap'] * 1000:.0f} ms")
        v["longest"].setStyleSheet(f"color: {ORANGE}" if st["longest_gap"] >= pe.STALE_S else "")
        v["stale"].setText(str(st["stale"]))
        v["stale"].setStyleSheet(f"color: {RED}" if st["stale"] else "")
        v["pos"].setText(f"{st['lat']:.7f}, {st['lon']:.7f}")
        v["course"].setText(f"{st['course']:.0f}°, {s.speed:g} m/s" if st["moving"] else "standing still")
        drain = self.drain
        v["rx"].setText("-" if drain is None else f"{drain.bytes_per_s()} B/s, {drain.bytes / 1024:.0f} KiB in all")
        self.view.set_data(st["track"], s.radius if s.speed > 0 else 0.0, st["course"], st["moving"])

    def closeEvent(self, event) -> None:
        """Stop sending when the window closes."""
        self.stop()
        super().closeEvent(event)


def main() -> int:
    """Start the window."""
    if QtWidgets is None:
        print("The window needs PySide6: pip install PySide6", file=sys.stderr)
        return 2
    try:
        import serial  # noqa: F401
    except ImportError:
        print("Install pyserial: pip install pyserial", file=sys.stderr)
        return 2
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setApplicationName("ADUM_GPS_PVT emulator")
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
