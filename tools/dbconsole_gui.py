#!/usr/bin/env python3
"""DroneBridge console as a desktop window: diagnostics, settings, log and reboot of the unit you are plugged into,
plus flashing any board with a profile and a status table of all boards.

Start:  python tools/dbconsole_gui.py        (or: python tools/dbconsole.py gui)
Needs:  pip install PySide6 pyserial

Connect the unit's own USB port. The log works on every unit with a USB console. Diagnostics, settings (including
text settings such as the SSID) and reboot use the unit's management console, so the unit needs mgmt_mode 1 (USB).
The MAVLink tab listens to a second port that carries MAVLink (the ground unit's USB port, e.g. monitor-c3, or a
USB-TTL adapter on a UART) and shows every message type with its sender, rate and content. It only listens.
All serial work is done by dbconsole.py; this file is only the window.
"""
from __future__ import annotations

import argparse
import collections
import html
import re
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dbconsole  # noqa: E402
import dbflash  # noqa: E402
from dbconsole import ConsoleError  # noqa: E402

try:
    from PySide6 import QtCore, QtGui, QtWidgets
except ImportError:  # pragma: no cover - reported in main()
    QtCore = QtGui = QtWidgets = None

BAUDS = ["9600", "19200", "38400", "57600", "115200", "230400", "460800", "921600"]
TEXT_SECRETS = {"wifi_pass", "espnow_secret"}
BAD_STAGES = ("drop", "fail", "error", "invalid", "rejected", "skipped")
RED = "#d64545"
ORANGE = "#d98a1c"


def describe_error(exc: BaseException) -> str:
    """A message for a person: ConsoleError text as is, anything else with its type."""
    if isinstance(exc, ConsoleError):
        return str(exc)
    return f"{type(exc).__name__}: {exc}"


class Async(QtCore.QObject if QtCore else object):
    """Runs slow calls (serial requests) in a thread and hands the result back to the window's thread."""

    finished = QtCore.Signal(object, object, object) if QtCore else None

    def __init__(self):
        """Connect the result signal to the delivery slot."""
        super().__init__()
        self.finished.connect(self._deliver)

    def run(self, work, on_done, on_error=None) -> None:
        """Call work() in a thread; then on_done(result) or on_error(exception) in the window's thread."""
        def target():
            """Thread body."""
            try:
                result = (True, work())
            except Exception as exc:        # every failure is shown to the user
                result = (False, exc)
            self.finished.emit(on_done, on_error, result)
        threading.Thread(target=target, daemon=True).start()

    def _deliver(self, on_done, on_error, result) -> None:
        """Runs in the window's thread."""
        ok, value = result
        if ok:
            on_done(value)
        elif on_error:
            on_error(value)


def fixed_font() -> "QtGui.QFont":
    """The system monospace font."""
    return QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont)


def table(headers: list[str]) -> "QtWidgets.QTableWidget":
    """A read-only table with the given column titles."""
    t = QtWidgets.QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().setVisible(False)
    t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
    t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
    t.setAlternatingRowColors(True)
    t.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
    t.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)
    return t


def cell(text, right: bool = False, color: str | None = None, bold: bool = False) -> "QtWidgets.QTableWidgetItem":
    """One table cell."""
    item = QtWidgets.QTableWidgetItem(str(text))
    if right:
        item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
    if color:
        item.setForeground(QtGui.QBrush(QtGui.QColor(color)))
    if bold:
        font = item.font()
        font.setBold(True)
        item.setFont(font)
    return item


class ConnectionBox(QtWidgets.QGroupBox if QtWidgets else object):
    """Port and baud selection with a connect button, for one kind of connection."""

    def __init__(self, window: "MainWindow", kind: str, title: str, hint: str):
        """kind is 'uart' or 'usb'."""
        super().__init__(title)
        self.window, self.kind = window, kind
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.port.setMinimumWidth(260)
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDS)
        self.baud.setCurrentText("115200")
        self.button = QtWidgets.QPushButton("Connect")
        self.button.clicked.connect(self.toggle)
        self.state = QtWidgets.QLabel("not connected")
        self.state.setToolTip(hint)
        row = QtWidgets.QHBoxLayout(self)
        row.addWidget(self.port, 1)
        row.addWidget(self.baud)
        row.addWidget(self.button)
        row.addWidget(self.state)

    def set_ports(self, ports: list[dict]) -> None:
        """Fill the port list, keeping the current choice."""
        current = self.port.currentText()
        self.port.clear()
        for p in ports:
            self.port.addItem(p["device"])
            self.port.setItemData(self.port.count() - 1, p["description"], QtCore.Qt.ToolTipRole)
        if current:
            self.port.setCurrentText(current)

    def toggle(self) -> None:
        """Connect, or disconnect if connected."""
        session = self.window.session
        try:
            if (session.uart if self.kind == "uart" else session.usb) is not None:
                session.disconnect(self.kind)
            else:
                port = self.port.currentText().strip()
                if not port:
                    raise ConsoleError("choose a port")
                session.connect(self.kind, port, int(self.baud.currentText()))
        except Exception as exc:
            self.window.error(f"{self.title()}: {describe_error(exc)}")
        self.refresh()
        self.window.connections_changed()

    def refresh(self) -> None:
        """Show the connection state."""
        conn = self.window.session.uart if self.kind == "uart" else self.window.session.usb
        self.button.setText("Disconnect" if conn else "Connect")
        self.port.setEnabled(conn is None)
        self.baud.setEnabled(conn is None)
        if conn is None:
            self.state.setText("not connected")
        elif self.kind == "usb" and not conn.connected:
            self.state.setText("waiting for the board…")
        else:
            self.state.setText(f"connected {conn.baud}")


class SettingsTab(QtWidgets.QWidget if QtWidgets else object):
    """All settings of the unit with editors and an Apply button per row."""

    def __init__(self, window: "MainWindow"):
        """Build the tab."""
        super().__init__()
        self.window = window
        self.meta = {p["web"]: p for p in dbconsole.param_meta()}
        self.read_button = QtWidgets.QPushButton("Read from unit")
        self.read_button.clicked.connect(self.read)
        self.reboot_button = QtWidgets.QPushButton("Reboot unit")
        self.reboot_button.setToolTip("Restart the unit so that saved settings take effect")
        self.reboot_button.clicked.connect(self.reboot)
        self.note = QtWidgets.QLabel("Apply checks the value on the unit and saves it. The unit uses saved settings "
                                     "after a reboot.")
        self.grid = QtWidgets.QTableWidget(0, 5)
        self.grid.setHorizontalHeaderLabels(["Setting", "MAVLink name", "Current", "New value", ""])
        self.grid.setColumnHidden(1, True)
        self.grid.verticalHeader().setVisible(False)
        self.grid.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.grid.horizontalHeader().setSectionResizeMode(3, QtWidgets.QHeaderView.Stretch)
        top = QtWidgets.QHBoxLayout()
        top.addStretch(1)
        top.addWidget(self.read_button)
        top.addWidget(self.reboot_button)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.note)
        layout.addWidget(self.grid, 1)
        self.source = "usb"

    def read(self) -> None:
        """Read all settings in the background."""
        self.read_button.setEnabled(False)
        self.window.status("reading settings…")
        self.window.worker.run(lambda: self.window.session.read_settings(self.source), self.show_settings,
                               self.read_failed)

    def read_failed(self, exc: BaseException) -> None:
        """Show why reading did not work."""
        self.read_button.setEnabled(True)
        self.window.error(describe_error(exc))

    def show_settings(self, result: dict) -> None:
        """Fill the table: numeric settings first, in firmware order, then text settings (USB only)."""
        self.read_button.setEnabled(True)
        values = result["values"]
        names = [p for p in self.meta if p in values] + sorted(k for k in values if k not in self.meta)
        self.grid.setRowCount(len(names))
        for row, name in enumerate(names):
            meta = self.meta.get(name)
            value = values[name]
            current = dbconsole.describe_value(name, value) if meta else ("(hidden)" if name in TEXT_SECRETS
                                                                          else value)
            self.grid.setItem(row, 0, cell(name, bold=bool(meta and meta["risky"])))
            self.grid.setItem(row, 1, cell(meta["mav"] if meta else "(text)"))
            self.grid.setItem(row, 2, cell(current))
            editor = self.make_editor(name, meta, value)
            self.grid.setCellWidget(row, 3, editor)
            apply = QtWidgets.QPushButton("Apply")
            apply.clicked.connect(lambda _=False, n=name, e=editor: self.apply(n, e))
            self.grid.setCellWidget(row, 4, apply)
        self.grid.resizeColumnsToContents()
        pending = " Changes are staged on the unit: reboot to apply them." if result.get("pending") else ""
        self.window.status(f"{len(names)} settings read.{pending}")

    def make_editor(self, name: str, meta: dict | None, value) -> "QtWidgets.QWidget":
        """A dropdown for named values, a number box for numbers, a text field for text settings."""
        if meta and meta["names"]:
            box = QtWidgets.QComboBox()
            for key, label in meta["names"].items():
                box.addItem(f"{key}  {label}", int(key))
            index = box.findData(value)
            if index >= 0:
                box.setCurrentIndex(index)
            return box
        if meta:
            spin = QtWidgets.QSpinBox()
            spin.setRange(meta["min"], meta["max"])
            if isinstance(value, int):
                spin.setValue(value)
            return spin
        line = QtWidgets.QLineEdit("" if name in TEXT_SECRETS else str(value))
        if name in TEXT_SECRETS:
            line.setEchoMode(QtWidgets.QLineEdit.Password)
            line.setPlaceholderText("type a new value to change it")
        return line

    def apply(self, name: str, editor: "QtWidgets.QWidget") -> None:
        """Write one setting after asking about risky ones."""
        if isinstance(editor, QtWidgets.QComboBox):
            value = editor.currentData()
        elif isinstance(editor, QtWidgets.QSpinBox):
            value = editor.value()
        else:
            value = editor.text()
            if name in TEXT_SECRETS and not value:
                self.window.error(f"type the new {name} first")
                return
        meta = self.meta.get(name)
        if meta and meta["risky"]:
            answer = QtWidgets.QMessageBox.question(
                self, "Change this setting?",
                f"Changing {name} can cut you off from this unit or break the radio link after the reboot.\n\n"
                f"Set {name} to {value}?")
            if answer != QtWidgets.QMessageBox.Yes:
                return
        shown = "(hidden)" if name in TEXT_SECRETS else value
        self.window.status(f"writing {name} = {shown}…")
        self.window.worker.run(lambda: self.window.session.write_setting(self.source, name, value),
                               lambda r: self.applied(name, r), lambda e: self.window.error(describe_error(e)))

    def applied(self, name: str, result: dict) -> None:
        """Report a written setting and read the table again."""
        self.window.status(result["message"])
        QtWidgets.QMessageBox.information(self, "Setting written", result["message"])
        self.read()

    def reboot(self) -> None:
        """Reboot the unit over the management console."""
        if QtWidgets.QMessageBox.question(self, "Reboot?", "Reboot the unit now?") != QtWidgets.QMessageBox.Yes:
            return
        self.window.worker.run(lambda: self.window.session.need_usb().request("reboot"),
                               lambda _: self.window.status("Rebooting."),
                               lambda e: self.window.error(describe_error(e)))


class DiagnosticsTab(QtWidgets.QWidget if QtWidgets else object):
    """The unit's own counters for every stage of the path, from the management console (USB)."""

    def __init__(self, window: "MainWindow"):
        """Build the tab."""
        super().__init__()
        self.window = window
        self.header = QtWidgets.QLabel("Connect the unit's USB port (management console on, mgmt_mode 1).")
        self.pause = QtWidgets.QCheckBox("Pause")
        self.stages = table(["Stage", "Count", "Per s", "Bytes", "B/s", "Last"])
        self.types = table(["RTCM type", "Count", "Last bytes", "Min–max bytes", "Last"])
        self.types.setMaximumHeight(200)
        note = QtWidgets.QLabel("Counters are what this unit itself saw. 'radio: send done' does not prove the "
                                "far unit received it.")
        note.setWordWrap(True)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.header, 1)
        top.addWidget(self.pause)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.stages, 1)
        layout.addWidget(self.types)
        layout.addWidget(note)
        self.previous = None
        self.previous_time = 0.0
        self.busy = False

    def poll(self) -> None:
        """Ask for a new status unless one is on its way."""
        if self.busy or self.pause.isChecked() or self.window.session.usb is None:
            return
        self.busy = True
        self.window.worker.run(lambda: self.window.session.usb.request("status", timeout=2.5), self.show,
                               self.failed)

    def failed(self, exc: BaseException) -> None:
        """Show the problem in the header."""
        self.busy = False
        self.header.setText(describe_error(exc))

    @staticmethod
    def rtk_text(reply: dict) -> str:
        """What the dedicated RTCM UART does on this unit."""
        if reply.get("rtcm_input_active"):
            return "RTK corrections in on UART0 (base station input)"
        if reply.get("rtcm_uart_active"):
            return "RTK GPS output active on UART0 (to the rover GPS)"
        return "no dedicated RTK UART"

    def show(self, reply: dict) -> None:
        """Fill both tables; rates come from the difference to the previous status."""
        import time
        self.busy = False
        now = time.monotonic()
        seconds = max(0.1, now - self.previous_time)
        before = (self.previous or {}).get("stages", {})
        up = int(reply.get("uptime_ms", 0) / 1000)
        mode = dbconsole.MODE_NAMES.get(reply.get("radio_mode"), reply.get("radio_mode"))
        self.header.setText(f"{mode}   channel {reply.get('channel')}   up {up // 3600}:{up // 60 % 60:02d}:"
                            f"{up % 60:02d}   free heap {reply.get('free_heap')} B   {self.rtk_text(reply)}")
        stages = reply.get("stages", {})
        shown = [(k, label) for k, label in dbconsole.STAGE_LABELS if k in stages]
        self.stages.setRowCount(len(shown))
        for row, (key, label) in enumerate(shown):
            s, b = stages[key], before.get(key)
            rate = (s["count"] - b["count"]) / seconds if b else 0.0
            brate = (s["bytes"] - b["bytes"]) / seconds if b else 0.0
            age = s.get("age_ms")
            last = "never" if age is None else (f"{age / 1000:.1f} s" if age < 100000 else f"{age // 60000} min")
            color = RED if key.endswith(BAD_STAGES) and rate > 0 else ("gray" if not s["count"] else None)
            self.stages.setItem(row, 0, cell(label, color=color))
            self.stages.setItem(row, 1, cell(s["count"], right=True, color=color))
            self.stages.setItem(row, 2, cell(f"{rate:.1f}", right=True, color=color))
            self.stages.setItem(row, 3, cell(s["bytes"], right=True, color=color))
            self.stages.setItem(row, 4, cell(f"{brate:.0f}", right=True, color=color))
            self.stages.setItem(row, 5, cell(last, right=True, color=color))
        self.stages.resizeColumnsToContents()
        types = reply.get("rtcm_types") or []
        self.types.setRowCount(len(types))
        for row, t in enumerate(types):
            self.types.setItem(row, 0, cell(t["type"]))
            self.types.setItem(row, 1, cell(t["count"], right=True))
            self.types.setItem(row, 2, cell(t["last_bytes"], right=True))
            self.types.setItem(row, 3, cell(f"{t['min_bytes']}–{t['max_bytes']}", right=True))
            self.types.setItem(row, 4, cell(f"{t['age_ms'] / 1000:.1f} s", right=True))
        self.types.resizeColumnsToContents()
        self.previous, self.previous_time = reply, now


class MavlinkTab(QtWidgets.QWidget if QtWidgets else object):
    """Every MAVLink message type on the MAVLink port: sender, rate, bytes and the latest content. Listen only."""

    def __init__(self, window: "MainWindow"):
        """Build the tab."""
        super().__init__()
        self.window = window
        self.header = QtWidgets.QLabel("Connect a MAVLink port above (ground unit USB, e.g. monitor-c3, or a USB-TTL "
                                       "adapter on a UART). This tab only listens and sends nothing.")
        self.header.setWordWrap(True)
        self.pause = QtWidgets.QCheckBox("Pause")
        self.messages = table(["Message", "System/comp", "Per s", "B/s", "Count", "Last", "Content"])
        self.messages.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeToContents)
        self.messages.horizontalHeader().setSectionResizeMode(6, QtWidgets.QHeaderView.Stretch)
        self.texts = QtWidgets.QPlainTextEdit()
        self.texts.setReadOnly(True)
        self.texts.setFont(fixed_font())
        self.texts.setMaximumHeight(110)
        self.texts.setPlaceholderText("STATUSTEXT messages appear here.")
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.header, 1)
        top.addWidget(self.pause)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.messages, 1)
        layout.addWidget(self.texts)

    def refresh(self) -> None:
        """Show the link's current message table (rates over the last seconds)."""
        link = self.window.session.uart
        if link is None or self.pause.isChecked():
            return
        snap = link.snapshot()
        errors = snap["crc_errors"]
        self.header.setText(f"{snap['port']}   {snap['byte_rate']} B/s in   {len(snap['rows'])} message types   "
                            f"CRC errors {errors}   noise bytes {snap['noise_bytes']}   listening only")
        self.header.setStyleSheet(f"color: {RED}" if errors else "")
        rows = snap["rows"]
        self.messages.setRowCount(len(rows))
        for i, r in enumerate(rows):
            stale = r["ago"] > 5
            color = "gray" if stale else ("#3b7dd8" if r["dronebridge"] else None)
            name = r["name"] + ("  (DroneBridge)" if r["dronebridge"] else "")
            self.messages.setItem(i, 0, cell(name, color=color, bold=r["name"] == "ADUM_GPS_PVT"))
            self.messages.setItem(i, 1, cell(f"{r['sysid']}/{r['compid']}", color=color))
            self.messages.setItem(i, 2, cell(f"{r['rate']:.1f}", right=True, color=color))
            self.messages.setItem(i, 3, cell(r["byte_rate"], right=True, color=color))
            self.messages.setItem(i, 4, cell(r["count"], right=True, color=color))
            self.messages.setItem(i, 5, cell(f"{r['ago']:.1f} s", right=True, color=color))
            self.messages.setItem(i, 6, cell(r["summary"], color=color))
        texts = "\n".join(snap["texts"][-50:])
        if texts != self.texts.toPlainText():
            self.texts.setPlainText(texts)
            self.texts.verticalScrollBar().setValue(self.texts.verticalScrollBar().maximum())


class LogTab(QtWidgets.QWidget if QtWidgets else object):
    """The unit's text log from its USB port."""

    def __init__(self, window: "MainWindow"):
        """Build the tab."""
        super().__init__()
        self.window = window
        self.view = QtWidgets.QPlainTextEdit()
        self.view.setReadOnly(True)
        self.view.setFont(fixed_font())
        self.view.setMaximumBlockCount(5000)
        self.view.setPlaceholderText("Connect the unit's USB port to see its log.")
        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText("show only lines containing… (e.g. RTCM, ESPNOW, E ()")
        self.filter.textChanged.connect(self.render)
        self.follow = QtWidgets.QCheckBox("Follow")
        self.follow.setChecked(True)
        clear = QtWidgets.QPushButton("Clear")
        clear.clicked.connect(self.clear)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.filter, 1)
        top.addWidget(self.follow)
        top.addWidget(clear)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.view, 1)
        self.lines = collections.deque(maxlen=5000)
        self.next_index = 0

    def clear(self) -> None:
        """Forget the shown lines."""
        self.lines.clear()
        self.view.clear()

    def poll(self) -> None:
        """Fetch new lines from the USB connection."""
        usb = self.window.session.usb
        if usb is None:
            return
        new, self.next_index = usb.lines_since(self.next_index)
        if not new:
            return
        self.lines.extend(new)
        wanted = self.filter.text().lower()
        for line in new:
            if not wanted or wanted in line[2].lower():
                self.view.appendHtml(self.html_line(line))
        if self.follow.isChecked():
            bar = self.view.verticalScrollBar()
            bar.setValue(bar.maximum())

    def render(self) -> None:
        """Show all kept lines again with the current filter."""
        wanted = self.filter.text().lower()
        self.view.clear()
        self.view.appendHtml("<br>".join(self.html_line(l) for l in self.lines if not wanted or wanted in l[2].lower()))

    @staticmethod
    def html_line(line: tuple) -> str:
        """One log line as HTML: errors red, warnings orange, notes from this tool gray."""
        _, stamp, text = line
        safe = html.escape(text)
        if text.startswith("E (") or "Guru" in text or "panic" in text.lower():
            safe = f'<span style="color:{RED}">{safe}</span>'
        elif text.startswith("W ("):
            safe = f'<span style="color:{ORANGE}">{safe}</span>'
        elif text.startswith("[port"):
            safe = f'<span style="color:gray">{safe}</span>'
        return f'<span style="color:gray">{stamp}</span> {safe}'



ACTIONS = [("flash", "Flash firmware, keep the board's settings"),
           ("fresh", "Flash firmware and write the profile's settings (first setup, role change)"),
           ("config", "Write the profile's settings to the running board, then reboot (needs USB console)"),
           ("check", "Compare the board's settings with the profile (needs USB console)")]
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


class SecretsDialog(QtWidgets.QDialog if QtWidgets else object):
    """Asks for the secrets a step needs; can save them to the private secrets file."""

    def __init__(self, parent, missing: list[str]):
        """missing are the variable names still needed."""
        super().__init__(parent)
        self.setWindowTitle("Secrets needed")
        form = QtWidgets.QFormLayout(self)
        form.addRow(QtWidgets.QLabel("This step writes settings that include secrets. They are not shown or logged."))
        self.fields = {}
        for name in missing:
            field = QtWidgets.QLineEdit()
            field.setEchoMode(QtWidgets.QLineEdit.Password)
            form.addRow(dbflash.SECRET_NAMES[name], field)
            self.fields[name] = field
        self.save = QtWidgets.QCheckBox(f"Save in {dbflash.SECRETS_FILE} (only you can read it)")
        form.addRow(self.save)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        form.addRow(buttons)

    def values(self) -> dict:
        """The typed values."""
        return {name: field.text() for name, field in self.fields.items()}


class FlashTab(QtWidgets.QWidget if QtWidgets else object):
    """Choose a profile and a board, then flash, write settings or compare; and a status table of all boards."""

    def __init__(self, window: "MainWindow"):
        """Build the tab."""
        super().__init__()
        self.window = window
        self.profiles = dbflash.load_profiles()
        self.profile = QtWidgets.QComboBox()
        for p in self.profiles:
            self.profile.addItem(p["_path"].stem)
        self.profile_info = QtWidgets.QLabel()
        self.profile.currentIndexChanged.connect(self.show_profile)
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.action = QtWidgets.QComboBox()
        for _, label in ACTIONS:
            self.action.addItem(label)
        self.start = QtWidgets.QPushButton("Start")
        self.start.clicked.connect(self.run)
        self.stop = QtWidgets.QPushButton("Stop")
        self.stop.setEnabled(False)
        self.stop.clicked.connect(self.stop_process)
        self.output = QtWidgets.QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setFont(fixed_font())
        self.output.setMaximumBlockCount(20000)
        self.output.setPlaceholderText("Output of build, flash and settings steps appears here.")
        self.boards_button = QtWidgets.QPushButton("Show all boards")
        self.boards_button.setToolTip("Asks every connected ESP32 who it is. On macOS this can restart boards.")
        self.boards_button.clicked.connect(self.show_boards)
        self.boards = table(["Port", "Chip", "Firmware", "Role", "Ch", "RTK", "Up", "RTCM valid", "Sent", "Failed",
                             "Dropped", "Received", "RTK out"])
        self.boards.setMaximumHeight(170)
        form = QtWidgets.QFormLayout()
        form.addRow("Profile", self.profile)
        form.addRow("", self.profile_info)
        form.addRow("Board (its USB port)", self.port)
        form.addRow("Do", self.action)
        buttons = QtWidgets.QHBoxLayout()
        buttons.addWidget(self.start)
        buttons.addWidget(self.stop)
        buttons.addStretch(1)
        buttons.addWidget(self.boards_button)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(form)
        layout.addLayout(buttons)
        layout.addWidget(self.boards)
        layout.addWidget(self.output, 1)
        self.process = None
        self.show_profile()

    def set_ports(self, ports: list[dict]) -> None:
        """Fill the board list (ESP32 USB ports first)."""
        current = self.port.currentText()
        self.port.clear()
        for p in ports:
            self.port.addItem(p["device"])
        esp = [p["device"] for p in ports if p.get("vid") == dbflash.ESPRESSIF_VID]
        self.port.setCurrentText(current or (esp[0] if esp else ""))

    def selected_profile(self) -> dict:
        """The chosen profile."""
        return self.profiles[self.profile.currentIndex()]

    def show_profile(self) -> None:
        """Describe the chosen profile."""
        if self.profiles:
            p = self.selected_profile()
            self.profile_info.setText(dbflash.describe_profile(p) + (f"\n{p['notes']}" if p.get("notes") else ""))
            self.profile_info.setWordWrap(True)

    def say(self, text: str) -> None:
        """Add a line to the output."""
        self.output.appendPlainText(text)

    def run(self) -> None:
        """Start the chosen action after a confirmation."""
        if not self.profiles:
            self.window.error("no profiles found in profiles/")
            return
        action = ACTIONS[self.action.currentIndex()][0]
        profile, port = self.selected_profile(), self.port.currentText().strip()
        if not port:
            self.window.error("choose the board's USB port")
            return
        usb = self.window.session.usb
        same_port = usb is not None and usb.port_name == port
        if action == "check":
            self.say(f"\nComparing {port} with {profile['_path'].stem}…")
            self.window.worker.run(lambda: dbflash.compare_settings(profile, port, usb if same_port else None),
                                   lambda diffs: self.show_diffs(profile, port, diffs),
                                   lambda e: self.say(f"failed: {describe_error(e)}"))
            return
        verb = {"flash": "Flash the firmware of", "fresh": "Flash the firmware AND replace all settings of",
                "config": "Replace all settings of"}[action]
        question = (f"{verb} the board on {port}?\n\nProfile {profile['_path'].stem}:\n{dbflash.describe_profile(profile)}"
                    + ("\n\nThe board's current settings (pins, role, key) are replaced." if action != "flash" else ""))
        if QtWidgets.QMessageBox.question(self, "Start?", question) != QtWidgets.QMessageBox.Yes:
            return
        env = QtCore.QProcessEnvironment.systemEnvironment()
        if action in dbflash.NEEDS_SECRETS:
            secrets = dbflash.known_secrets()
            missing = [n for n in dbflash.SECRET_NAMES if n not in secrets]
            if missing:
                dialog = SecretsDialog(self, missing)
                if dialog.exec() != QtWidgets.QDialog.Accepted:
                    return
                typed = dialog.values()
                if not all(typed.values()):
                    self.window.error("all secrets are needed for this step")
                    return
                if dialog.save.isChecked():
                    dbflash.save_secrets(typed)
                secrets.update(typed)
            for name, value in secrets.items():
                env.insert(name, value)
        if same_port:
            self.window.session.disconnect("usb")       # the flasher needs the port
            self.window.usb_box.refresh()
            self.window.connections_changed()
            self.say(f"(console disconnected from {port} for this step)")
        try:
            script = dbflash.dbctl_script(dbflash.steps(action, profile, port))
        except SystemExit as exc:
            self.window.error(str(exc))
            return
        self.process = QtCore.QProcess(self)
        self.process.setProcessEnvironment(env)
        self.process.setProcessChannelMode(QtCore.QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self.read_output)
        self.process.finished.connect(lambda code, _status: self.finished(action, port, code))
        self.say(f"\n=== {ACTIONS[self.action.currentIndex()][1]}: {profile['_path'].stem} -> {port} ===")
        if action in ("flash", "fresh"):
            self.say("Builds only rebuild changed files; the first build of a profile takes a few minutes.")
        self.start.setEnabled(False)
        self.stop.setEnabled(True)
        self.process.start(dbflash.SHELL, ["-c", script])

    def read_output(self) -> None:
        """Show new output of the running step."""
        text = bytes(self.process.readAllStandardOutput()).decode("utf-8", "replace")
        text = ANSI.sub("", text).replace("\r\n", "\n").rstrip("\n")
        if text:
            self.say(text)
            bar = self.output.verticalScrollBar()
            bar.setValue(bar.maximum())

    def finished(self, action: str, port: str, code: int) -> None:
        """Report the result."""
        self.start.setEnabled(True)
        self.stop.setEnabled(False)
        if code == 0:
            done = {"flash": "Flashed; the board kept its settings and restarts.",
                    "fresh": "Flashed with the profile's settings; the board restarts.",
                    "config": "Settings written, checked and the board restarts."}[action]
            self.say(f"=== OK: {done} ===")
            self.window.status(done)
        else:
            self.say(f"=== FAILED (exit code {code}): see the lines above ===")
            self.window.status("The step failed; see the Flash tab output.")
        self.process = None

    def stop_process(self) -> None:
        """Stop the running step after a warning."""
        if not self.process:
            return
        if QtWidgets.QMessageBox.question(
                self, "Stop?", "Stop now? If it is writing the flash, the board will not start until it is flashed "
                "again (that always works).") == QtWidgets.QMessageBox.Yes:
            self.process.kill()

    def show_diffs(self, profile: dict, port: str, diffs: list) -> None:
        """Print the comparison."""
        if not diffs:
            self.say(f"{port} matches {profile['_path'].stem} (secrets are not compared).")
            return
        self.say(f"{len(diffs)} difference(s):   setting: profile -> board")
        for key, wanted, actual in diffs:
            self.say(f"  {key}: {wanted} -> {actual}")

    def show_boards(self) -> None:
        """Ask every ESP32 USB port for its status, in the background."""
        ports = [p["device"] for p in dbflash.list_ports() if p["esp"]]
        if not ports:
            self.window.error("no ESP32 USB port found")
            return
        self.boards_button.setEnabled(False)
        self.window.status("asking all boards…")
        session = self.window.session

        def work():
            """Reuse the console's connection for its port, open the others briefly."""
            usb = session.usb
            return [dbflash.board_status(p, usb if usb and usb.port_name == p else None) for p in ports]

        def done(rows):
            """Fill the table."""
            self.boards_button.setEnabled(True)
            self.boards.setRowCount(len(rows))
            keys = ["port", "chip", "firmware", "role", "channel", "rtk", "uptime_s", "rtcm_valid", "radio_sent",
                    "radio_failed", "radio_dropped", "received", "rtk_out"]
            for r, b in enumerate(rows):
                for c, key in enumerate(keys):
                    if "error" in b and c == 1:
                        self.boards.setItem(r, c, cell(b["error"], color="gray"))
                        self.boards.setSpan(r, 1, 1, len(keys) - 1)
                        break
                    value = b.get(key, "")
                    if key == "uptime_s" and value != "":
                        value = f"{value // 60}:{value % 60:02d}"
                    bad = key in ("radio_failed", "radio_dropped") and value
                    self.boards.setItem(r, c, cell(value, right=c >= 7, color=RED if bad else None))
            self.window.status(f"{len(rows)} board(s) checked.")

        self.window.worker.run(work, done, lambda e: (self.boards_button.setEnabled(True),
                                                      self.window.error(describe_error(e))))


class MainWindow(QtWidgets.QMainWindow if QtWidgets else object):
    """The console window for one unit."""

    def __init__(self, sysid: int = 77):
        """Build the window and start the refresh timers."""
        super().__init__()
        self.setWindowTitle("DroneBridge Console")
        self.resize(1050, 740)
        self.session = dbconsole.Session(sysid)
        self.worker = Async()
        self.usb_box = ConnectionBox(self, "usb", "Unit", "The ESP32's own USB port. Diagnostics, settings and "
                                     "reboot need mgmt_mode 1 (management console on USB).")
        self.uart_box = ConnectionBox(self, "uart", "MAVLink (listen only)",
                                      "A port that carries MAVLink: the ground unit's USB port (monitor-c3; baud does "
                                      "not matter on USB) or a USB-TTL adapter on a UART (its baud). Nothing is sent.")
        self.uart_box.port.setMinimumWidth(200)
        rescan = QtWidgets.QPushButton("Rescan ports")
        rescan.clicked.connect(self.rescan)
        self.unit = QtWidgets.QLabel("")
        boxes = QtWidgets.QHBoxLayout()
        boxes.addWidget(self.usb_box, 1)
        boxes.addWidget(self.uart_box, 1)
        boxes.addWidget(rescan)
        self.tabs = QtWidgets.QTabWidget()
        self.diagnostics = DiagnosticsTab(self)
        self.settings = SettingsTab(self)
        self.log = LogTab(self)
        self.flash = FlashTab(self)
        self.mavlink = MavlinkTab(self)
        self.tabs.addTab(self.diagnostics, "Diagnostics")
        self.tabs.addTab(self.mavlink, "MAVLink")
        self.tabs.addTab(self.settings, "Settings")
        self.tabs.addTab(self.log, "Log")
        self.tabs.addTab(self.flash, "Flash && boards")
        central = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(central)
        layout.addLayout(boxes)
        layout.addWidget(self.unit)
        layout.addWidget(self.tabs, 1)
        self.setCentralWidget(central)
        self.statusBar().showMessage("Choose the unit's USB port and connect.")
        self.rescan()
        self.fast = QtCore.QTimer(self)
        self.fast.timeout.connect(self.log.poll)
        self.fast.start(300)
        self.slow = QtCore.QTimer(self)
        self.slow.timeout.connect(self.tick_slow)
        self.slow.start(1000)

    def rescan(self) -> None:
        """Refresh the port list; preselect the first ESP32 USB port."""
        try:
            ports = self.session.ports()
        except Exception as exc:
            self.error(describe_error(exc))
            return
        self.usb_box.set_ports(ports)
        self.uart_box.set_ports(ports)
        self.flash.set_ports(ports)
        esp = [p["device"] for p in ports if p.get("vid") == 0x303A]      # Espressif USB Serial/JTAG
        if self.session.usb is None and esp and not self.usb_box.port.currentText():
            self.usb_box.port.setCurrentText(esp[0])

    def connections_changed(self) -> None:
        """After connecting, ask the unit who it is and show its settings and counters."""
        if self.session.uart is not None and self.session.usb is None:
            self.tabs.setCurrentWidget(self.mavlink)
        if self.session.usb is None:
            self.unit.setText("")
            return
        self.unit.setText("asking the unit…")
        self.status("Connected. On macOS, opening an ESP32's USB port can restart the unit, so its counters may "
                    "start from zero. Stay connected while you watch.")
        self.worker.run(self.hello, self.show_unit,
                        lambda e: self.unit.setText("Log only: the management console does not answer "
                                                    "(set mgmt_mode 1 on this unit for diagnostics and settings)."))

    def hello(self) -> dict:
        """Ask the unit who it is; a unit that just restarted needs a moment, so try three times."""
        return self.session.need_usb().ask("hello")

    def show_unit(self, hello: dict) -> None:
        """Show chip and firmware, then load the settings."""
        self.unit.setText(f"{hello.get('target', '?').upper()}   firmware {hello.get('firmware', '?')}   "
                          f"build {hello.get('build', '?')}   ESP-IDF {hello.get('idf', '?')}")
        self.settings.read()

    def tick_slow(self) -> None:
        """Connection label and diagnostics."""
        self.usb_box.refresh()
        self.uart_box.refresh()
        if self.tabs.currentWidget() is self.diagnostics:
            self.diagnostics.poll()
        elif self.tabs.currentWidget() is self.mavlink:
            self.mavlink.refresh()

    def status(self, text: str) -> None:
        """Message in the status bar."""
        self.statusBar().showMessage(text)

    def error(self, text: str) -> None:
        """Show an error in the status bar and as a dialog."""
        self.statusBar().showMessage(text)
        QtWidgets.QMessageBox.warning(self, "DroneBridge Console", text)

    def closeEvent(self, event) -> None:
        """Close the ports when the window closes."""
        self.session.disconnect("usb")
        self.session.disconnect("uart")
        super().closeEvent(event)


def main(argv: list[str] | None = None) -> int:
    """Start the window."""
    parser = argparse.ArgumentParser(description="DroneBridge console window")
    parser.add_argument("--sysid", type=int, default=77, help="MAVLink system id the tool claims (default 77)")
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    if QtWidgets is None:
        print("The window needs PySide6: pip install PySide6", file=sys.stderr)
        return 2
    if dbconsole.serial is None:
        print("Install pyserial: pip install pyserial", file=sys.stderr)
        return 2
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setApplicationName("DroneBridge Console")
    window = MainWindow(args.sysid)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
