#!/usr/bin/env python3
"""Robot control window: telemetry of an INAV robot and drive / claw / arm / mode commands over MAVLink,
through the DroneBridge ground unit on USB.

Start:  ~/venv-mav/bin/python tools/robot_gui.py /dev/cu.usbserial-594E0022891   (ESP32 ground unit, 460800 baud)
Needs:  PySide6, pymavlink, pyserial

Nothing is a continuous stream. Every command sets RC channels on the robot for a limited time
(robot_link.py, INAV fc/adum_rc_command.c):
  - Drive (W/S/A/D or arrows, or hold the buttons): each packet lasts drive_ms (400 ms) and is repeated every
    repeat_ms (150 ms) only while a key is held. Lost packets or a crashed PC stop the robot within 0.4 s.
  - Claw: a click is one pulse (pulse_ms); Q/E held repeat it like driving.
  - Arm and modes: held on the robot while this window's 1 Hz heartbeat arrives; 3 s without it, they end.
  - Space or Esc = STOP: every channel back to the pilot at once. The pilot's transmitter always wins:
    moving a commanded stick or switch drops all commands for 2 s.
Channel numbers and values come from robot_gui.json (INAV Receiver tab order: 1 Roll 2 Pitch 3 Yaw 4 Throttle 5 AUX1).
GPS tab: track map in metres, fix type and accuracy, precision (CEP50/CEP95/2DRMS), time to fix.
Mission tab: make waypoints, send / read back, start and pause NAV WP (mission_widgets.py).
Path tab: ADUM path field corners, obstacles and aircraft (at the antenna or a map click), plan, fetch and watch the
planned path drive (path_widgets.py, INAV adum_path = ON). Temporary, for testing.
Logging (default, --no-log turns it off): every connection writes logs/session_<time>/ with mavlink.tlog (everything
received and sent, timestamped; QGC / Mission Planner / pymavlink read it), gps.csv + gps.gpx (every ADUM_GPS_PVT
solution), events.txt (every line of the message window) and a mission_<time>.json for every mission sent.
"""
from __future__ import annotations

import argparse
import html
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gps_track  # noqa: E402
import robot_link  # noqa: E402

try:
    from PySide6 import QtCore, QtGui, QtWidgets
    import gps_widgets  # noqa: E402  (needs PySide6)
    import mission_widgets  # noqa: E402  (needs PySide6)
    import path_widgets  # noqa: E402  (needs PySide6)
except ImportError:  # pragma: no cover - reported in main()
    QtCore = QtGui = QtWidgets = gps_widgets = mission_widgets = path_widgets = None

DEFAULT_CONFIG = Path(__file__).resolve().parent / "robot_gui.json"
# NAV WP on CH12 (INAV aux 3 28 7 1700 2100); CH7 1500 is neither MANUAL nor HEADING HOLD (MANUAL blocks NAV WP)
DEFAULT_MISSION = {"channel": 12, "on_us": 2000, "off_us": 1000, "mode_channel": 7, "mode_us": 1500,
                   "wp_radius_m": 1.0, "heading_drive_cm": 30, "heading_drive_speed_pct": 30}
SITL_PORT = "tcp:127.0.0.1:5764"
GREEN, RED, ORANGE, GREY = "#2e9e4f", "#d64545", "#d98a1c", "#888888"
DRIVE_KEYS = {
    QtCore.Qt.Key_W: "fwd", QtCore.Qt.Key_Up: "fwd",
    QtCore.Qt.Key_S: "back", QtCore.Qt.Key_Down: "back",
    QtCore.Qt.Key_A: "left", QtCore.Qt.Key_Left: "left",
    QtCore.Qt.Key_D: "right", QtCore.Qt.Key_Right: "right",
    QtCore.Qt.Key_Q: "claw_close", QtCore.Qt.Key_E: "claw_open",
} if QtCore else {}


def load_config(path: Path) -> dict:
    """Read the channel map and check every command in it once, so a typo shows at start, not while driving."""
    config = json.loads(path.read_text())
    arm, thr, yaw, claw = config["arm"], config["throttle"], config["yaw"], config["claw"]
    drive_ms = int(config["drive_ms"])
    robot_link.check_channel_command([(arm["channel"], arm["on_us"])], 0)
    robot_link.check_channel_command([(thr["channel"], thr[k]) for k in ("stop_us",)] +
                                     [(yaw["channel"], yaw["center_us"])], drive_ms)
    for key in ("forward_us", "reverse_us"):
        robot_link.check_channel_command([(thr["channel"], thr[key])], drive_ms)
    for key in ("right_us", "left_us"):
        robot_link.check_channel_command([(yaw["channel"], yaw[key])], drive_ms)
    for key in ("open_us", "close_us"):
        robot_link.check_channel_command([(claw["channel"], claw[key])], int(claw["pulse_ms"]))
    for mode in config.get("modes", []):
        robot_link.check_channel_command([(mode["channel"], mode["us"])], 0)
    for button in config.get("buttons", []):
        robot_link.check_channel_command([(button["channel"], button["us"])], int(button["ms"]))
    m = config.setdefault("mission", dict(DEFAULT_MISSION))
    for key, value in DEFAULT_MISSION.items():
        m.setdefault(key, value)
    robot_link.check_channel_command([(m["mode_channel"], m["mode_us"]), (m["channel"], m["on_us"])], 0)
    robot_link.check_channel_command([(m["channel"], m["off_us"])], 0)
    if m["channel"] <= 4 or m["mode_channel"] <= 4:
        raise ValueError("mission: NAV WP and mode channels must be aux channels (5 or higher)")
    if not 0.1 <= float(m["wp_radius_m"]) <= 10:
        raise ValueError("mission: wp_radius_m 0.1 .. 10")
    if not 50 <= int(config["repeat_ms"]) < drive_ms:
        raise ValueError("repeat_ms must be at least 50 and shorter than drive_ms")
    return config


def scale(center: int, end: int, fraction: float) -> int:
    """A value between center (fraction 0) and end (fraction 1), in whole microseconds."""
    return int(round(center + (end - center) * max(0.0, min(1.0, fraction))))


class MainWindow(QtWidgets.QMainWindow if QtWidgets else object):
    """Connection bar, telemetry on the left, controls on the right, messages at the bottom."""

    def __init__(self, config: dict, config_path: Path, device: str | None, sysid: int | None = None,
                 log_on_connect: bool = False, streams: bool = False):
        super().__init__()
        self.log_on_connect = log_on_connect
        self.streams_on_connect = streams   # initial state of the 'Extra telemetry' box
        self.track = gps_track.GpsTrack()
        self.logger = gps_track.GpsLogger()
        self.sysid = sysid
        self.config = config
        self.config_path = config_path
        self.link: robot_link.RobotLink | None = None
        self.held: set[str] = set()          # drive/claw directions held right now
        self.drive_channels: set[int] = set()  # channels the last drive packet set
        self.commanded: dict[int, tuple[float, int]] = {}   # channel -> (until, value) as sent, for the table
        self.shown_texts = 0
        self.setWindowTitle("Robot control (DroneBridge + INAV)")
        # Open no bigger than the screen (minus menu bar and dock); every tab scrolls when the window is small.
        screen = QtWidgets.QApplication.primaryScreen()
        room = screen.availableGeometry() if screen else QtCore.QRect(0, 0, 1150, 760)
        self.resize(min(1150, room.width()), min(760, room.height()))

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.addLayout(self._build_connection(device))
        robot_page = QtWidgets.QWidget()
        body = QtWidgets.QHBoxLayout(robot_page)
        body.setContentsMargins(0, 0, 0, 0)
        body.addWidget(path_widgets.scrolling(self._build_telemetry()), 1)
        body.addWidget(path_widgets.scrolling(self._build_controls()), 1)
        self.log = QtWidgets.QPlainTextEdit(readOnly=True, maximumBlockCount=500)
        self.gps_panel = gps_widgets.GpsPanel(self.track, self.logger, self.say)
        self.gps_panel.connection_getter = lambda: self.link.conn if self.link else None
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setFocusPolicy(QtCore.Qt.NoFocus)
        self.tabs.addTab(robot_page, "Robot")
        self.tabs.addTab(self.gps_panel, "GPS map + log")
        self.mission_panel = mission_widgets.MissionPanel(self.track, config, lambda: self.link, self.send, self.say,
                                                          lambda: self.heartbeat_box.isChecked(),
                                                          log_mission=self.logger.save_mission)
        self.tabs.addTab(self.mission_panel, "Mission")
        self.path_panel = path_widgets.PathPanel(lambda: self.link, self.say)
        self.tabs.addTab(self.path_panel, "Path")
        self.log.setFocusPolicy(QtCore.Qt.NoFocus)
        self.log.setMinimumHeight(40)
        # Tabs above, messages below, with a handle to drag between them.
        split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        split.setChildrenCollapsible(False)
        split.addWidget(self.tabs)
        split.addWidget(self.log)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 0)
        split.setSizes([600, 110])
        root.addWidget(split, 1)

        self.repeat_timer = QtCore.QTimer(self, interval=int(config["repeat_ms"]), timeout=self.send_drive)
        self.ui_timer = QtCore.QTimer(self, interval=200, timeout=self.refresh)
        self.ui_timer.start()
        QtWidgets.QApplication.instance().applicationStateChanged.connect(self.app_state_changed)
        QtWidgets.QApplication.instance().installEventFilter(self)

    # -- layout ----------------------------------------------------------------------------------------------
    def _build_connection(self, device: str | None) -> "QtWidgets.QHBoxLayout":
        """Port picker and connect button."""
        bar = QtWidgets.QHBoxLayout()
        self.port = QtWidgets.QComboBox(editable=True)
        self.port.setMinimumWidth(320)
        self.refresh_ports()
        if device:
            self.port.setCurrentText(device)
        self.baud = QtWidgets.QComboBox(editable=True)
        self.baud.addItems(["460800", "115200", "230400", "921600"])   # 460800: ESP32 ground unit (monitor-esp32-uart0)
        rescan = QtWidgets.QPushButton("Rescan", clicked=self.refresh_ports)
        self.connect_button = QtWidgets.QPushButton("Connect", clicked=self.toggle_connection)
        self.heartbeat_box = QtWidgets.QCheckBox("Heartbeat (robot control)")
        self.heartbeat_box.setChecked(True)
        self.heartbeat_box.setToolTip("Off = watch only: no GCS heartbeat and no commands. The robot has no RC receiver,\n"
                                      "so without this heartbeat it cannot arm, and an armed robot disarms (failsafe) after 2 s.")
        self.heartbeat_box.toggled.connect(self.set_heartbeat)
        self.streams_box = QtWidgets.QCheckBox("Extra telemetry")
        self.streams_box.setChecked(self.streams_on_connect)
        self.streams_box.setToolTip("On = ask the robot for attitude (20 Hz), position and RC channels (10 Hz), VFR_HUD and\n"
                                    "more. That adds about 2-3 KB/s on the radio and the robot's UART and can cost GPS PVT rate.\n"
                                    "Off (default) = only what the robot sends by itself. Switching off, disconnecting and\n"
                                    "closing hand the rates back to the robot's defaults.")
        self.streams_box.toggled.connect(self.set_streams)
        self.link_label = QtWidgets.QLabel("not connected")
        for w in (self.port, self.baud, rescan, self.connect_button, self.heartbeat_box, self.streams_box):
            w.setFocusPolicy(QtCore.Qt.ClickFocus)
        bar.addWidget(QtWidgets.QLabel("Ground unit port:"))
        bar.addWidget(self.port)
        bar.addWidget(self.baud)
        bar.addWidget(rescan)
        bar.addWidget(self.connect_button)
        bar.addWidget(self.heartbeat_box)
        bar.addWidget(self.streams_box)
        bar.addWidget(self.link_label, 1)
        return bar

    def _build_telemetry(self) -> "QtWidgets.QWidget":
        """Status values and the RC channel bars."""
        box = QtWidgets.QGroupBox("Robot")
        layout = QtWidgets.QVBoxLayout(box)
        grid = QtWidgets.QGridLayout()
        self.values: dict[str, QtWidgets.QLabel] = {}
        rows = [("armed", "Armed"), ("mode", "Mode"), ("battery", "Battery"), ("attitude", "Attitude"),
                ("gps_fix", "GPS fix"), ("gps_sats", "Satellites / pDOP"), ("gps_acc", "Accuracy now"),
                ("gps_hist", "Last 60 s"), ("gps_upd", "GPS updates"), ("gps_pos", "Position"),
                ("speed", "Speed / course"), ("radio", "Link quality"),
                ("ack", "Last command")]
        for i, (key, title) in enumerate(rows):
            grid.addWidget(QtWidgets.QLabel(title + ":"), i, 0)
            label = QtWidgets.QLabel("-")
            label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            label.setFocusPolicy(QtCore.Qt.NoFocus)
            grid.addWidget(label, i, 1)
            self.values[key] = label
        self.values["armed"].setStyleSheet("font-weight: bold; font-size: 16px")
        layout.addLayout(grid)

        layout.addWidget(QtWidgets.QLabel("RC channels as the robot uses them (green = set by this window):"))
        bars = QtWidgets.QGridLayout()
        self.channel_bars = []
        for i in range(robot_link.CHANNEL_COUNT):
            name = {1: "Roll", 2: "Pitch", 3: "Yaw", 4: "Thr"}.get(i + 1, f"AUX{i - 3}")
            label = QtWidgets.QLabel(f"CH{i + 1} {name}")
            bar = QtWidgets.QProgressBar(minimum=900, maximum=2100, textVisible=True, format="-")
            bar.setMaximumHeight(16)
            bars.addWidget(label, i % 9, (i // 9) * 2)
            bars.addWidget(bar, i % 9, (i // 9) * 2 + 1)
            self.channel_bars.append((label, bar))
        layout.addLayout(bars)
        layout.addStretch(1)
        return box

    def _build_controls(self) -> "QtWidgets.QWidget":
        """STOP, arm, drive pad, claw, modes, extra buttons and a free channel command."""
        box = QtWidgets.QGroupBox("Commands")
        self.controls = box
        layout = QtWidgets.QVBoxLayout(box)
        cfg = self.config

        stop = self._button("STOP  (Space / Esc)", self.stop_all)
        stop.setMinimumHeight(48)
        stop.setStyleSheet(f"background: {RED}; color: white; font-weight: bold; font-size: 16px")
        layout.addWidget(stop)

        arm_row = QtWidgets.QHBoxLayout()
        arm_row.addWidget(self._button(f"ARM (hold CH{cfg['arm']['channel']}={cfg['arm']['on_us']})", self.arm))
        arm_row.addWidget(self._button("DISARM", self.disarm))
        layout.addLayout(arm_row)

        drive = QtWidgets.QGroupBox(f"Drive: hold W A S D / arrows ({cfg['drive_ms']} ms per packet, "
                                    f"repeated every {cfg['repeat_ms']} ms while held)")
        pad = QtWidgets.QGridLayout(drive)
        for text, direction, row, col in (("Forward", "fwd", 0, 1), ("Left", "left", 1, 0), ("Back", "back", 1, 1),
                                          ("Right", "right", 1, 2)):
            pad.addWidget(self._hold_button(text, direction), row, col)
        self.speed = self._slider(30)
        self.turn = self._slider(30)
        pad.addWidget(QtWidgets.QLabel("Speed %"), 2, 0)
        pad.addWidget(self.speed, 2, 1, 1, 2)
        pad.addWidget(QtWidgets.QLabel("Turn %"), 3, 0)
        pad.addWidget(self.turn, 3, 1, 1, 2)
        stop_from_pilot = self._button("Throttle stop = pilot's CH now", self.take_stop_from_pilot)
        pad.addWidget(stop_from_pilot, 4, 0, 1, 2)
        self.stop_label = QtWidgets.QLabel()
        pad.addWidget(self.stop_label, 4, 2)
        self.show_stop_value()
        layout.addWidget(drive)

        claw = cfg["claw"]
        claw_box = QtWidgets.QGroupBox(f"Claw CH{claw['channel']}: click = {claw['pulse_ms']} ms pulse, hold Q/E to keep moving")
        claw_row = QtWidgets.QHBoxLayout(claw_box)
        claw_row.addWidget(self._button("Close (Q)", lambda: self.pulse(claw["channel"], claw["close_us"], claw["pulse_ms"])))
        claw_row.addWidget(self._button("Open (E)", lambda: self.pulse(claw["channel"], claw["open_us"], claw["pulse_ms"])))
        layout.addWidget(claw_box)

        modes = QtWidgets.QGroupBox("Mode (held while this window is connected)")
        mode_row = QtWidgets.QHBoxLayout(modes)
        for mode in cfg.get("modes", []):
            mode_row.addWidget(self._button(mode["name"], lambda m=mode: self.hold(m["channel"], m["us"], m["name"])))
        mode_channels = sorted({m["channel"] for m in cfg.get("modes", [])})
        mode_row.addWidget(self._button("Pilot's switch", lambda: self.release_channels(mode_channels, "mode")))
        layout.addWidget(modes)

        if cfg.get("buttons"):
            extra = QtWidgets.QGroupBox("Actions")
            extra_row = QtWidgets.QHBoxLayout(extra)
            for b in cfg["buttons"]:
                extra_row.addWidget(self._button(b["name"], lambda b=b: self.pulse(b["channel"], b["us"], b["ms"])))
            layout.addWidget(extra)

        free = QtWidgets.QGroupBox("Channel set (ms 0 = hold, aux channels only; sticks max 2000 ms)")
        free_row = QtWidgets.QHBoxLayout(free)
        self.free_channel = self._spin(1, robot_link.CHANNEL_COUNT, 9)
        self.free_value = self._spin(1000, 2000, 1500)
        self.free_ms = self._spin(0, robot_link.MAX_AUX_MS, 500)
        for text, widget in (("CH", self.free_channel), ("us", self.free_value), ("ms", self.free_ms)):
            free_row.addWidget(QtWidgets.QLabel(text))
            free_row.addWidget(widget)
        free_row.addWidget(self._button("Send", self.send_free))
        free_row.addWidget(self._button("Release", lambda: self.release_channels([self.free_channel.value()], "channel")))
        layout.addWidget(free)
        layout.addStretch(1)
        return box

    def _button(self, text: str, slot) -> "QtWidgets.QPushButton":
        """A button that never takes keyboard focus, so keys always reach the drive handler."""
        button = QtWidgets.QPushButton(text)
        button.setFocusPolicy(QtCore.Qt.NoFocus)
        button.clicked.connect(slot)
        return button

    def _hold_button(self, text: str, direction: str) -> "QtWidgets.QPushButton":
        """A drive button that acts while pressed, like its key."""
        button = QtWidgets.QPushButton(text)
        button.setFocusPolicy(QtCore.Qt.NoFocus)
        button.setMinimumHeight(40)
        button.pressed.connect(lambda: self.press(direction))
        button.released.connect(lambda: self.release(direction))
        return button

    def _slider(self, value: int) -> "QtWidgets.QSlider":
        """A 0-100 % slider without keyboard focus."""
        slider = QtWidgets.QSlider(QtCore.Qt.Horizontal, minimum=0, maximum=100, value=value)
        slider.setFocusPolicy(QtCore.Qt.NoFocus)
        return slider

    def _spin(self, low: int, high: int, value: int) -> "QtWidgets.QSpinBox":
        """A number field; click to edit, keys go back to driving afterwards."""
        spin = QtWidgets.QSpinBox(minimum=low, maximum=high, value=value)
        spin.setFocusPolicy(QtCore.Qt.ClickFocus)
        return spin

    # -- connection ------------------------------------------------------------------------------------------
    def refresh_ports(self) -> None:
        """List serial ports (DroneBridge ground unit first) plus the SITL MAVLink port."""
        from serial.tools import list_ports
        current = self.port.currentText()
        # USB-UART bridges first: the ESP32 ground unit (monitor-esp32-uart0) sits behind one
        ports = sorted(list_ports.comports(), key=lambda p: ("usbserial" not in p.device, p.device))
        self.port.clear()
        for p in ports:
            if p.device.startswith("/dev/cu.") or not p.device.startswith("/dev/tty."):
                self.port.addItem(p.device)
        self.port.addItem(SITL_PORT)
        if current:
            self.port.setCurrentText(current)

    def toggle_connection(self) -> None:
        """Open or close the MAVLink link."""
        if self.link:
            self.stop_all()
            self.gps_panel.stop_log()
            self.link.close()
            self.link = None
            self.connect_button.setText("Connect")
            self.say("disconnected")
            return
        try:
            self.link = robot_link.RobotLink(self.port.currentText().strip(), int(self.baud.currentText()),
                                             target_system=self.sysid, heartbeat=self.heartbeat_box.isChecked(),
                                             streams=self.streams_box.isChecked())
        except Exception as exc:  # noqa: BLE001 - shown to the person, not raised
            self.say(f"cannot open {self.port.currentText()}: {exc}", RED)
            return
        self.shown_texts = 0
        self.link.pvt_listeners.append(self.on_pvt)
        self.link.sent_listeners.append(self.logger.sent)       # sent frames into the .tlog while logging
        self.connect_button.setText("Disconnect")
        if self.log_on_connect and not self.logger.active:
            self.gps_panel.toggle_log()
        self.say(f"connected to {self.port.currentText()} at {self.baud.currentText()}, waiting for the robot's heartbeat")
        self.setFocus()

    def set_heartbeat(self, on: bool) -> None:
        """Robot control on/off: the GCS heartbeat is the robot's RC link, the commands need it."""
        self.controls.setEnabled(on)
        if not on:
            self.stop_all()
        if self.link:
            self.link.heartbeat_enabled = on
        self.say("heartbeat ON: robot control" if on else
                 "heartbeat OFF: watch only. The robot cannot arm; if armed it disarms (failsafe) in about 2 s", None if on else ORANGE)
        self.setFocus()

    def set_streams(self, on: bool) -> None:
        """Extra telemetry on/off: ask the robot for the rates in robot_link.STREAMS, or hand them back."""
        if self.link:
            self.link.set_streams(on)
        self.say("extra telemetry ON: attitude, position, RC channels asked from the robot" if on else
                 "extra telemetry OFF: only what the robot sends by itself")
        self.setFocus()

    def closeEvent(self, event) -> None:  # noqa: N802 - Qt name
        """STOP before the window goes away; a running GPS log is saved."""
        self.gps_panel.stop_log()
        if self.link:
            self.stop_all()
            time.sleep(0.05)
            self.link.close()
        super().closeEvent(event)

    def on_pvt(self, now: float, wall: float, pvt: dict) -> None:
        """Every ADUM_GPS_PVT solution of the robot (reader thread): into the track and, while logging, the log."""
        self.track.add(now, pvt)
        self.logger.add(now, wall, pvt)

    # -- commands --------------------------------------------------------------------------------------------
    def say(self, text: str, color: str | None = None) -> None:
        """One line in the message log."""
        stamp = time.strftime("%H:%M:%S")
        line = html.escape(f"{stamp}  {text}")
        self.log.appendHtml(f'<span style="color:{color}">{line}</span>' if color else line)
        self.logger.event({RED: "ERROR ", ORANGE: "WARN  "}.get(color, "") + text)   # events.txt while logging

    def send(self, pairs: list[tuple[int, int]], duration_ms: int, quiet: bool = False) -> bool:
        """Send one channel command; False (and a message) if not connected or not valid."""
        if not self.link:
            if not quiet:
                self.say("not connected", ORANGE)
            return False
        if not self.heartbeat_box.isChecked():
            if not quiet:
                self.say("watch only (heartbeat off): command not sent", ORANGE)
            return False
        try:
            self.link.set_channels(pairs, duration_ms)
        except Exception as exc:  # noqa: BLE001 - shown to the person
            self.say(f"not sent: {exc}", RED)
            return False
        now = time.monotonic()
        for channel, value in pairs:
            if value:
                self.commanded[channel] = (now + (duration_ms / 1000 if duration_ms else 1e9), value)
            else:
                self.commanded.pop(channel, None)
        return True

    def stop_all(self) -> None:
        """STOP: forget held keys, end a mission start sequence, and every channel goes back to the pilot."""
        self.mission_panel._stop_run()
        self.held.clear()
        self.repeat_timer.stop()
        self.drive_channels.clear()
        self.commanded.clear()
        if self.link:
            self.link.release_all()
            self.say("STOP: all channels back to the pilot", ORANGE)

    def arm(self) -> None:
        """Hold the arm channel; INAV arms through its normal checks (see the messages for blockers)."""
        arm = self.config["arm"]
        if self.send([(arm["channel"], arm["on_us"])], 0):
            self.say(f"ARM: holding CH{arm['channel']} = {arm['on_us']}")

    def disarm(self) -> None:
        """Release everything and send the standard MAVLink disarm."""
        self.mission_panel._stop_run()
        self.held.clear()
        self.repeat_timer.stop()
        self.commanded.clear()
        if self.link:
            self.link.disarm()
            self.say("DISARM sent", ORANGE)

    def hold(self, channel: int, value: int, name: str) -> None:
        """Hold an aux channel (mode switch) while connected."""
        if self.send([(channel, value)], 0):
            self.say(f"{name}: holding CH{channel} = {value}")

    def pulse(self, channel: int, value: int, ms: int) -> None:
        """One timed value, e.g. the claw for 0.5 s."""
        if self.send([(channel, value)], int(ms)):
            self.say(f"CH{channel} = {value} for {ms} ms")

    def release_channels(self, channels: list[int], what: str) -> None:
        """Give some channels back to the pilot (three per packet)."""
        for i in range(0, len(channels), 3):
            if not self.send([(c, 0) for c in channels[i:i + 3]], 0):
                return
        self.say(f"{what}: CH{', CH'.join(map(str, channels))} back to the pilot")

    def send_free(self) -> None:
        """The free channel command row."""
        channel, value, ms = self.free_channel.value(), self.free_value.value(), self.free_ms.value()
        if self.send([(channel, value)], ms):
            self.say(f"CH{channel} = {value} " + ("held" if ms == 0 else f"for {ms} ms"))
        self.setFocus()

    def take_stop_from_pilot(self) -> None:
        """Use the throttle the pilot's transmitter gives right now as the drive stop value."""
        state = self.link.snapshot() if self.link else {}
        rc = state.get("rc")
        ch = self.config["throttle"]["channel"]
        if not rc or len(rc) < ch or ch in self.commanded:
            self.say("no pilot throttle value (not connected, or the channel is commanded right now)", ORANGE)
            return
        self.config["throttle"]["stop_us"] = int(rc[ch - 1])
        self.show_stop_value()
        self.say(f"throttle stop = {rc[ch - 1]} us (this session; edit robot_gui.json to keep it)")

    def show_stop_value(self) -> None:
        """Show the throttle stop value in use."""
        self.stop_label.setText(f"stop = {self.config['throttle']['stop_us']} us")

    # -- held keys -------------------------------------------------------------------------------------------
    def press(self, direction: str) -> None:
        """A drive/claw key or button went down."""
        if direction in self.held:
            return
        self.held.add(direction)
        self.send_drive()
        self.repeat_timer.start()

    def release(self, direction: str) -> None:
        """A drive/claw key or button went up: send the new state at once, so the robot stops now."""
        self.held.discard(direction)
        self.send_drive()
        if not self.held:
            self.repeat_timer.stop()

    def drive_pairs(self) -> list[tuple[int, int]]:
        """Channel values for the held keys; keys pressed in opposite directions cancel."""
        thr, yaw, claw = self.config["throttle"], self.config["yaw"], self.config["claw"]
        speed, turn = self.speed.value() / 100, self.turn.value() / 100
        pairs = []
        forward = ("fwd" in self.held) - ("back" in self.held)
        if forward:
            pairs.append((thr["channel"], scale(thr["stop_us"], thr["forward_us" if forward > 0 else "reverse_us"], speed)))
        right = ("right" in self.held) - ("left" in self.held)
        if right:
            pairs.append((yaw["channel"], scale(yaw["center_us"], yaw["right_us" if right > 0 else "left_us"], turn)))
        grip = ("claw_open" in self.held) - ("claw_close" in self.held)
        if grip:
            pairs.append((claw["channel"], claw["open_us" if grip > 0 else "close_us"]))
        return pairs

    def send_drive(self) -> None:
        """Send the held drive state; channels no longer held are released (value 0) at once."""
        pairs = self.drive_pairs()
        active = {c for c, _ in pairs}
        released = [(c, 0) for c in sorted(self.drive_channels - active)]
        self.drive_channels = active
        message = pairs + released
        if not message:
            self.repeat_timer.stop()
            return
        for i in range(0, len(message), 3):
            self.send(message[i:i + 3], int(self.config["drive_ms"]), quiet=True)

    def eventFilter(self, obj, event) -> bool:  # noqa: N802 - Qt name
        """Keys anywhere in the window drive the robot, except while a number field is being edited."""
        if event.type() in (QtCore.QEvent.KeyPress, QtCore.QEvent.KeyRelease):
            focus = QtWidgets.QApplication.focusWidget()
            editing = isinstance(focus, (QtWidgets.QAbstractSpinBox, QtWidgets.QComboBox, QtWidgets.QLineEdit))
            key = event.key()
            if key in (QtCore.Qt.Key_Space, QtCore.Qt.Key_Escape) and event.type() == QtCore.QEvent.KeyPress:
                if not event.isAutoRepeat():
                    self.stop_all()
                    if editing:
                        focus.clearFocus()
                return True
            if key in DRIVE_KEYS and not editing:
                if not event.isAutoRepeat():
                    (self.press if event.type() == QtCore.QEvent.KeyPress else self.release)(DRIVE_KEYS[key])
                return True
        return False

    def app_state_changed(self, state) -> None:
        """Window lost focus (keys may be released elsewhere): stop driving at once."""
        if state != QtCore.Qt.ApplicationActive and self.held:
            self.held.clear()
            self.send_drive()
            self.repeat_timer.stop()
            self.say("window lost focus: drive keys released", ORANGE)

    # -- display ---------------------------------------------------------------------------------------------
    def show_gps(self, gps: dict | None) -> None:
        """Fill the GPS rows; the fix is green for RTK fixed, orange for float/DGPS, red without a 3D fix."""
        rows, color = gps_rows(gps)
        for key, text in rows.items():
            self.values[key].setText(text)
        self.values["gps_fix"].setStyleSheet(f"font-weight: bold; color: {color}" if color else "font-weight: bold")

    def refresh(self) -> None:
        """Copy the newest telemetry into the window (5 Hz)."""
        if not self.link:
            self.link_label.setText("not connected")
            self.link_label.setStyleSheet(f"color: {GREY}")
            return
        s = self.link.snapshot()
        age = s.get("link_age")
        if age is None and s.get("ground_unit"):
            self.link_label.setText("ground unit OK, robot not heard (rover powered? same link secret? UART baud?)")
            self.link_label.setStyleSheet(f"color: {ORANGE}")
        elif age is None:
            self.link_label.setText("no heartbeat from the robot yet (and no DroneBridge unit: wrong port or baud?)")
            self.link_label.setStyleSheet(f"color: {ORANGE}")
        elif age > 2.5:
            self.link_label.setText(f"ROBOT LINK LOST ({age:.0f} s)")
            self.link_label.setStyleSheet(f"color: {RED}; font-weight: bold")
        else:
            self.link_label.setText(f"robot sysid {s.get('target')} ({s.get('vehicle', '?')}), {s['rx_frames']} frames")
            self.link_label.setStyleSheet(f"color: {GREEN}")

        armed = s.get("armed")
        self.values["armed"].setText("-" if armed is None else ("ARMED" if armed else "disarmed"))
        self.values["armed"].setStyleSheet(f"font-weight: bold; font-size: 16px; color: {RED if armed else GREEN}")
        self.values["mode"].setText(f"{s.get('inav_mode') or '-'}   (MAVLink {s.get('mode', '-')})")
        if s.get("voltage") is not None:
            current = s.get("current")
            battery = s.get("battery")
            self.values["battery"].setText(f"{s['voltage']:.2f} V" + (f"  {current:.1f} A" if current is not None else "") +
                                           (f"  {battery} %" if battery is not None else ""))
        if s.get("yaw") is not None:
            self.values["attitude"].setText(f"roll {s['roll']:+.1f}  pitch {s['pitch']:+.1f}  heading {s['yaw']:.1f} deg")
        self.show_gps(s.get("gps"))
        if self.tabs.currentWidget() is self.gps_panel or self.logger.active:
            self.gps_panel.refresh(s.get("gps"))
        if self.tabs.currentWidget() is self.mission_panel or self.mission_panel.run_phase:
            self.mission_panel.refresh(s)
        if self.tabs.currentWidget() is self.path_panel:
            self.path_panel.refresh(s)
        if s.get("speed") is not None:
            self.values["speed"].setText(f"{s['speed']:.2f} m/s, {s['heading']} deg")
        radio = [f"RC RSSI {s['rssi']} %" if s.get("rssi") is not None else None,
                 f"DroneBridge {s['radio_rssi']}/{s['radio_remrssi']}" if s.get("radio_rssi") is not None else None]
        self.values["radio"].setText("  ".join(r for r in radio if r) or "-")
        ack = s.get("last_ack")
        if ack:
            ok = ack["result"] == "ACCEPTED"
            name = {robot_link.CMD_CHANNEL_SET: "channel set", robot_link.CMD_RELEASE_ALL: "release all",
                    robot_link.CMD_ARM_DISARM: "arm/disarm"}.get(ack["command"], str(ack["command"]))
            self.values["ack"].setText(f"{name}: {ack['result']} {ack['reason'] if not ok else ''} ({ack['age']:.1f} s ago)")
            self.values["ack"].setStyleSheet(f"color: {GREEN if ok else RED}")

        now = time.monotonic()
        rc = s.get("rc") or []
        for i, (label, bar) in enumerate(self.channel_bars):
            value = rc[i] if i < len(rc) else 0
            bar.setValue(min(max(value, 900), 2100) if value else 900)
            bar.setFormat(str(value) if value else "-")
            mine = (i + 1) in self.commanded and self.commanded[i + 1][0] > now
            label.setStyleSheet(f"color: {GREEN}; font-weight: bold" if mine else "")

        texts = s["statustext"]
        for t, severity, text in texts[self.shown_texts:]:
            self.say(f"robot: {text}", RED if severity <= 3 else (ORANGE if severity == 4 else None))
        self.shown_texts = len(texts)


def cm(value) -> str:
    """Accuracy in cm, or '-'; metres above 1 m."""
    if value is None:
        return "-"
    return f"{value / 100:.2f} m" if value >= 100 else f"{value:.1f} cm"


def gps_rows(g: dict | None) -> tuple[dict, str]:
    """Text of the GPS rows and the fix colour, from a link snapshot's "gps" entry."""
    if not g:
        return {k: "-" for k in ("gps_fix", "gps_sats", "gps_acc", "gps_hist", "gps_upd", "gps_pos")}, GREY
    fix = g["fix"]
    color = GREEN if fix == 6 else ORANGE if fix in (4, 5) else (RED if fix < 3 else None)
    rows = {
        "gps_fix": g["fix_name"] + ("" if fix >= 3 else "  (no position)"),
        "gps_sats": f"{g['sats'] if g.get('sats') is not None else '-'} sats, pDOP "
                    f"{g['pdop']:.2f}" if g.get("pdop") is not None else f"{g.get('sats', '-')} sats",
        "gps_acc": f"horizontal {cm(g.get('h_acc_cm'))}, vertical {cm(g.get('v_acc_cm'))}"
                   + (f", speed {g['s_acc_cms']:.0f} cm/s" if g.get("s_acc_cms") is not None else ""),
        "gps_pos": f"{g['lat']:.7f}, {g['lon']:.7f}" + (f", {g['alt_msl_m']:.1f} m MSL" if "alt_msl_m" in g else ""),
    }
    if g["source"] == "ADUM_GPS_PVT":
        rows["gps_hist"] = (f"RTK fixed {g['pct_rtk_fixed']:.0f} %, RTK any {g['pct_rtk']:.0f} %, no fix {g['pct_no_3d']:.0f} %;"
                            f" horizontal {cm(g['h_acc_min_cm'])} / {cm(g['h_acc_avg_cm'])} / {cm(g['h_acc_max_cm'])}"
                            f" (min/avg/max, {g['window_s']:.0f} s)")
        rows["gps_upd"] = (f"{g['rate_hz']:.1f} Hz, last {g['age_s'] * 1000:.0f} ms ago (ADUM_GPS_PVT)"
                           + (f", corrections {g['corr_age_s']:.1f} s old" if g.get("corr_age_s") is not None else ""))
    else:
        rows["gps_hist"] = "- (robot does not send ADUM_GPS_PVT: set mavlink_adum_gps_pvt = ON)"
        rows["gps_upd"] = "standard GPS_RAW_INT telemetry"
    return rows, color


def main(argv: list[str] | None = None) -> int:
    """Start the window."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("device", nargs="?", help="port to preselect, e.g. /dev/cu.usbserial-594E0022891 (ESP32 ground unit, 460800) or " + SITL_PORT)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--sysid", type=int, default=robot_link.ROBOT_SYSID,
                    help=f"MAVLink system id of the robot (default {robot_link.ROBOT_SYSID}); other vehicles on the "
                         "radio are ignored")
    ap.add_argument("--no-log", action="store_true",
                    help="do not log automatically (default: every connection logs to logs/session_<time>/: "
                         "mavlink.tlog with everything received and sent, gps.csv, gps.gpx, events.txt, missions sent)")
    ap.add_argument("--streams", action="store_true",
                    help="start with 'Extra telemetry' on: ask the robot for attitude, position, RC channels and more "
                         "(default off: only what the robot sends by itself)")
    ap.add_argument("--log", action="store_true", help=argparse.SUPPRESS)   # old flag: logging is the default now
    a = ap.parse_args(argv)
    if QtWidgets is None:
        print("PySide6 is missing: pip install PySide6 pymavlink pyserial", file=sys.stderr)
        return 1
    try:
        config = load_config(a.config)
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        print(f"{a.config}: {exc}", file=sys.stderr)
        return 1
    app = QtWidgets.QApplication(sys.argv[:1])
    window = MainWindow(config, a.config, a.device, a.sysid, log_on_connect=not a.no_log, streams=a.streams)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
