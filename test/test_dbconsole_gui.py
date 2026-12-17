"""Smoke test of tools/dbconsole_gui.py: the real window, off screen, against simulated DroneBridge units.

Run: QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p test_dbconsole_gui.py -v
Skipped when PySide6 is not installed.
"""
import json
import os
import sys
import threading
import time
import tty
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from PySide6 import QtWidgets
except ImportError:
    QtWidgets = None

import dbconsole  # noqa: E402
from test_dbconsole import FakeLink  # noqa: E402


class FakeUsbConsole(threading.Thread):
    """A unit's USB console: prints log lines and answers DBCTL status/config_get/config_set/config_save."""

    def __init__(self, master: int):
        """master is the pty master file descriptor."""
        super().__init__(daemon=True)
        self.master = master
        self.stop = threading.Event()
        self.config = {"esp32_mode": 5, "serial_timeout": 20, "rtcm_en": 1, "ssid": "DroneBridge", "wifi_pass": "x"}
        self.saved = []
        self.count = 0

    def reply(self, request: dict) -> dict:
        """Answer one request like main/db_management.c."""
        cmd, out = request.get("cmd"), {"id": request.get("id"), "ok": True}
        if cmd == "hello":
            out.update({"target": "esp32c6", "idf": "v5.4.4", "firmware": "v2.2", "build": 22, "protocol": 1})
        elif cmd == "status":
            self.count += 18
            out.update({"uptime_ms": 61000, "free_heap": 120000, "radio_mode": 5, "channel": 6,
                        "rtcm_uart_active": False,
                        "stages": {"rtcm_input": {"count": self.count, "bytes": self.count * 119, "max_bytes": 713,
                                                  "age_ms": 50},
                                   "rtcm_valid": {"count": self.count, "bytes": self.count * 119, "max_bytes": 187,
                                                  "age_ms": 50},
                                   "radio_queue_drop": {"count": 0, "bytes": 0, "max_bytes": 0, "age_ms": None}},
                        "rtcm_types": [{"type": 1074, "count": self.count // 6, "last_bytes": 160, "min_bytes": 160,
                                        "max_bytes": 160, "age_ms": 40}]})
        elif cmd == "config_get":
            out.update({"config": {**self.config, "wifi_pass": "[redacted]"}, "pending": False})
        elif cmd == "config_set":
            self.config.update(request["params"])
        elif cmd == "config_save":
            self.saved.append(dict(self.config))
        return out

    def run(self) -> None:
        """Print a log line now and then and answer requests."""
        pending, last = b"", 0.0
        while not self.stop.is_set():
            if time.monotonic() - last > 0.2:
                os.write(self.master, b"I (1234) DB_RTCM_UART: RTCM input active\r\nW (1300) DB_ESPNOW: test warning\r\n")
                last = time.monotonic()
            try:
                pending += os.read(self.master, 1024)
            except BlockingIOError:
                time.sleep(0.01)
                continue
            except OSError:
                return
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                if line.startswith(b"DBCTL "):
                    os.write(self.master, b"DBCTL " + json.dumps(self.reply(json.loads(line[6:]))).encode() + b"\n")


@unittest.skipIf(QtWidgets is None, "PySide6 is not installed")
class GuiSmokeTest(unittest.TestCase):
    """Drive the window like a user would, with the Qt event loop running between steps."""

    @classmethod
    def setUpClass(cls):
        """One QApplication for all tests."""
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        """A simulated unit USB console on a pseudo terminal (and a UART pair the window must not need)."""
        import dbconsole_gui
        self.gui = dbconsole_gui
        self.uart_master, self.uart_slave = os.openpty()
        self.usb_master, self.usb_slave = os.openpty()
        for fd in (self.uart_slave, self.usb_slave):
            tty.setraw(fd)
        for fd in (self.uart_master, self.usb_master):
            os.set_blocking(fd, False)
        self.units = FakeLink(self.uart_master)
        self.usb = FakeUsbConsole(self.usb_master)
        self.units.start()
        self.usb.start()
        self.window = dbconsole_gui.MainWindow(77)
        self.window.error = lambda text: self.errors.append(text)     # no modal dialogs in the test
        self.errors = []
        QtWidgets.QMessageBox.information = staticmethod(lambda *a, **k: None)
        QtWidgets.QMessageBox.question = staticmethod(lambda *a, **k: QtWidgets.QMessageBox.Yes)

    def tearDown(self):
        """Close everything."""
        self.window.close()
        self.units.stop.set()
        self.usb.stop.set()
        for fd in (self.uart_master, self.uart_slave, self.usb_master, self.usb_slave):
            os.close(fd)

    def spin(self, seconds: float, until=None) -> None:
        """Run the event loop for a while, or until until() is true."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.app.processEvents()
            if until and until():
                return
            time.sleep(0.02)

    def connect(self, box, fd) -> None:
        """Type the port into a connection box and press Connect."""
        box.port.setCurrentText(os.ttyname(fd))
        box.toggle()
        self.assertEqual(self.errors, [])

    def test_unit_console(self):
        """Unit info and settings load on connect, log lines arrive, diagnostics fill, a text setting is written."""
        self.connect(self.window.usb_box, self.usb_slave)
        self.spin(2, lambda: "RTCM input active" in self.window.log.view.toPlainText())
        self.assertIn("RTCM input active", self.window.log.view.toPlainText())
        self.window.tabs.setCurrentWidget(self.window.diagnostics)
        stages = self.window.diagnostics.stages
        self.spin(4, lambda: stages.rowCount() >= 2 and float(stages.item(0, 2).text()) > 0)
        labels = [stages.item(r, 0).text() for r in range(stages.rowCount())]
        self.assertIn("RTCM bytes in", labels)
        self.assertGreater(float(stages.item(0, 2).text()), 0)
        self.assertIn("ESP32C6", self.window.unit.text())     # hello answered on connect
        tab = self.window.settings
        self.spin(5, lambda: tab.grid.rowCount() == len(self.usb.config))     # read automatically on connect
        rows = [tab.grid.item(r, 0).text() for r in range(tab.grid.rowCount())]
        self.assertEqual(tab.grid.item(rows.index("wifi_pass"), 2).text(), "(hidden)")
        editor = tab.grid.cellWidget(rows.index("ssid"), 3)
        editor.setText("db-test")
        tab.grid.cellWidget(rows.index("ssid"), 4).click()
        self.spin(5, lambda: self.usb.saved)
        self.assertEqual(self.usb.saved[-1]["ssid"], "db-test", self.errors)

    def test_mavlink_tab_listens(self):
        """The MAVLink port shows every message type with sender and rate, and the window sends nothing."""
        self.connect(self.window.uart_box, self.uart_slave)
        self.assertIs(self.window.tabs.currentWidget(), self.window.mavlink)      # opened by itself
        table = self.window.mavlink.messages

        def names():
            self.window.tick_slow()
            return {table.item(r, 0).text() for r in range(table.rowCount())}
        self.spin(5, lambda: {"HEARTBEAT", "ADUM_GPS_PVT"} <= names())
        self.assertTrue({"HEARTBEAT", "ADUM_GPS_PVT"} <= names(), names())
        row = [r for r in range(table.rowCount()) if table.item(r, 0).text() == "ADUM_GPS_PVT"][0]
        self.assertEqual(table.item(row, 1).text(), "11/1")
        self.assertIn("listening only", self.window.mavlink.header.text())
        self.assertFalse(self.window.session.uart.claimed)


if __name__ == "__main__":
    unittest.main()
