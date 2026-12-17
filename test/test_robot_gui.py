"""Tests of tools/robot_link.py command checks and tools/robot_gui.py drive logic (window off screen, fake link).

Run: QT_QPA_PLATFORM=offscreen python -m unittest discover -s test -p test_robot_gui.py -v
The window tests are skipped when PySide6 is not installed. The end-to-end test against INAV SITL is
inav/adum_tests/rc_command/sitl_test.py.
"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from PySide6 import QtCore, QtTest, QtWidgets
except ImportError:
    QtWidgets = None

import robot_link  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / "tools" / "robot_gui.json"


class CommandCheckTest(unittest.TestCase):
    """The client refuses what the robot would refuse, before anything is sent."""

    def test_rules(self):
        ok = robot_link.check_channel_command
        ok([(4, 1800), (3, 1500)], 400)
        ok([(6, 2000)], 0)
        ok([(4, 0)], 0)                                   # release needs no duration
        for pairs, ms in (([(4, 1800)], 0), ([(4, 1800)], 2001), ([(9, 1500)], 10001), ([(0, 1500)], 100),
                          ([(19, 1500)], 100), ([(9, 999)], 100), ([(9, 2001)], 100), ([(9, 1500), (9, 1600)], 100),
                          ([], 100), ([(5, 1500)] * 4, 100)):
            with self.subTest(pairs=pairs, ms=ms), self.assertRaises(ValueError):
                ok(pairs, ms)



class StreamsTest(unittest.TestCase):
    """Telemetry rate requests are opt-in, and handed back to the robot's defaults when switched off or closed."""

    def setUp(self):
        import pty
        import termios
        import tty
        from pymavlink.dialects.v20 import common
        self.common = common
        self.master, slave = pty.openpty()
        tty.setraw(self.master)
        tty.setraw(slave)
        self.slave_name = os.ttyname(slave)
        self.slave = slave
        self.robot = common.MAVLink(None, srcSystem=1, srcComponent=1)
        self.parser = common.MAVLink(None)
        self.parser.robust_parsing = True
        self.termios = termios
        # The robot side reads all the time (like a real port), so the link's writes never block
        import threading
        self.lock = threading.Lock()
        self.seen: list = []
        self.reading = True
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def tearDown(self):
        self.reading = False
        self.reader.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)

    def _read(self):
        """Collect every SET_MESSAGE_INTERVAL command the link writes as (msgid, interval_us)."""
        import select
        while self.reading:
            if not select.select([self.master], [], [], 0.05)[0]:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            for m in self.parser.parse_buffer(data) or []:
                if m.get_type() == "COMMAND_LONG" and m.command == robot_link.CMD_SET_MESSAGE_INTERVAL:
                    with self.lock:
                        self.seen.append((int(m.param1), m.param2))

    def pump(self, seconds: float) -> list:
        """Send robot heartbeats for SECONDS and return every COMMAND_LONG SET_MESSAGE_INTERVAL the link sent."""
        import time
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            hb = self.robot.heartbeat_encode(10, 0, 0, 0, 3).pack(self.robot)
            os.write(self.master, hb)
            time.sleep(0.05)
        return self.drain()

    def drain(self) -> list:
        """Return (and forget) the SET_MESSAGE_INTERVAL commands collected so far."""
        import time
        time.sleep(0.1)
        with self.lock:
            found, self.seen = self.seen, []
        return found

    def test_off_by_default_sends_no_requests(self):
        link = robot_link.RobotLink(self.slave_name, 115200, heartbeat=False)
        try:
            self.assertEqual(self.pump(1.0), [])
        finally:
            link.close()
        self.assertEqual(self.drain(), [])

    def test_on_then_close_hands_rates_back(self):
        import time
        link = robot_link.RobotLink(self.slave_name, 115200, heartbeat=False, streams=True)
        try:
            asked = self.pump(1.5)
        finally:
            link.close()
        released = self.drain()
        self.assertEqual({m for m, _ in asked}, set(robot_link.STREAMS))
        self.assertTrue(all(v != 0 for _, v in asked))
        self.assertEqual(released, [(m, 0.0) for m in robot_link.STREAMS])

    def test_switch_off_live_hands_rates_back(self):
        import time
        link = robot_link.RobotLink(self.slave_name, 115200, heartbeat=False, streams=True)
        try:
            self.pump(1.0)
            link.set_streams(False)
            after = self.pump(1.0)
            self.assertEqual(after, [(m, 0.0) for m in robot_link.STREAMS])
            self.assertEqual(self.pump(0.5), [])          # stays quiet after that
        finally:
            link.close()
        self.assertEqual(self.drain(), [])                # nothing more to hand back on close

class GpsQualityTest(unittest.TestCase):
    """ADUM_GPS_PVT decoding and the 60 s summary."""

    @staticmethod
    def payload(fix=6, sats=26, h_acc_mm=14, v_acc_mm=20, pdop=120):
        import struct
        return struct.pack("<QiiiiiiiiIIIHBBB", 0, 465192818, 161476774, 202000, 247000, 0, 0, 0, 0,
                           h_acc_mm, v_acc_mm, 50, pdop, fix, sats, 3)

    def test_decode(self):
        p = robot_link.decode_pvt(self.payload())
        self.assertEqual((p["fix_name"], p["sats"], p["h_acc_cm"], p["v_acc_cm"], p["pdop"]), ("RTK fixed", 26, 1.4, 2.0, 1.2))
        self.assertAlmostEqual(p["lat"], 46.5192818)
        unknown = robot_link.decode_pvt(self.payload(sats=255, h_acc_mm=0xFFFFFFFF, pdop=0xFFFF))
        self.assertEqual((unknown["sats"], unknown["h_acc_cm"], unknown["pdop"]), (None, None, None))

    def test_decode_dialect_v2_corr_age(self):
        """59-byte payload carries corr_age (0.1 s); 57-byte (older sender) and trimmed payloads read as unknown."""
        base = self.payload()
        self.assertEqual(robot_link.decode_pvt(base + (25).to_bytes(2, "little"))["corr_age_s"], 2.5)
        self.assertIsNone(robot_link.decode_pvt(base)["corr_age_s"])
        self.assertIsNone(robot_link.decode_pvt(base + b"\0\0")["corr_age_s"])
        trimmed = robot_link.decode_pvt(base[:20])                  # MAVLink 2 dropped trailing zero bytes
        self.assertEqual((trimmed["fix"], trimmed["h_acc_cm"], trimmed["corr_age_s"]), (0, 0.0, None))
        self.assertAlmostEqual(trimmed["lat"], 46.5192818)
        import dbconsole
        d = dbconsole.decode_adum_gps_pvt(base + (10).to_bytes(2, "little"))
        self.assertEqual((d["corr_age_s"], d["fix"], d["sats"]), (1.0, 6, 26))
        self.assertIsNone(dbconsole.decode_adum_gps_pvt(base)["corr_age_s"])

    def test_summary(self):
        q = robot_link.GpsQuality()
        self.assertIsNone(q.summary(100.0))
        for i in range(40):                       # 10 Hz for 4 s: first half RTK float, then fixed
            q.add(100 + i / 10, robot_link.decode_pvt(self.payload(fix=5 if i < 20 else 6, h_acc_mm=100 if i < 20 else 14)))
        s = q.summary(104.0)
        self.assertAlmostEqual(s["rate_hz"], 10.0, delta=0.6)
        self.assertEqual((s["pct_rtk"], s["pct_rtk_fixed"], s["h_acc_min_cm"], s["h_acc_max_cm"]), (100, 50, 1.4, 10.0))
        self.assertIsNone(q.summary(108.0))      # stale after 3 s


class FakeLink:
    """Records the commands the window sends."""

    def __init__(self):
        self.sent = []
        self.released = 0
        self.disarmed = 0

    def set_channels(self, pairs, duration_ms):
        robot_link.check_channel_command(pairs, duration_ms)
        self.sent.append((list(pairs), duration_ms))

    def release_all(self):
        self.released += 1

    def disarm(self):
        self.disarmed += 1

    def snapshot(self):
        return {"statustext": [], "rx_frames": 0, "rc": [1500, 1500, 1500, 1000] + [1000] * 14}

    def close(self):
        pass


@unittest.skipIf(QtWidgets is None, "PySide6 not installed")
class WindowTest(unittest.TestCase):
    """The real window with the shipped robot_gui.json and a fake link."""

    @classmethod
    def setUpClass(cls):
        import robot_gui
        cls.gui = robot_gui
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        self.config = self.gui.load_config(CONFIG)
        self.window = self.gui.MainWindow(self.config, CONFIG, None)
        self.link = FakeLink()
        self.window.link = self.link
        self.window.show()
        self.window.activateWindow()

    def tearDown(self):
        self.window.link = None
        self.window.close()

    def key(self, key, press=True):
        """One key event through the application, as a person typing would."""
        kind = QtCore.QEvent.KeyPress if press else QtCore.QEvent.KeyRelease
        event = QtGui_key_event(kind, key)
        QtWidgets.QApplication.sendEvent(self.window, event)

    def test_forward_then_release_stops_at_once(self):
        thr = self.config["throttle"]
        self.window.speed.setValue(50)
        self.key(QtCore.Qt.Key_W)
        pairs, ms = self.link.sent[-1]
        self.assertEqual(ms, self.config["drive_ms"])
        self.assertEqual(pairs, [(thr["channel"], (thr["stop_us"] + thr["forward_us"]) // 2)])
        self.assertTrue(self.window.repeat_timer.isActive())
        self.key(QtCore.Qt.Key_W, press=False)
        self.assertEqual(self.link.sent[-1][0], [(thr["channel"], 0)])   # released immediately
        self.assertFalse(self.window.repeat_timer.isActive())

    def test_turning_while_driving_only_touches_used_channels(self):
        thr, yaw = self.config["throttle"], self.config["yaw"]
        self.window.speed.setValue(100)
        self.window.turn.setValue(100)
        self.key(QtCore.Qt.Key_W)
        self.key(QtCore.Qt.Key_D)
        self.assertEqual(self.link.sent[-1][0], [(thr["channel"], thr["forward_us"]), (yaw["channel"], yaw["right_us"])])
        self.key(QtCore.Qt.Key_W, press=False)
        self.assertEqual(self.link.sent[-1][0], [(yaw["channel"], yaw["right_us"]), (thr["channel"], 0)])
        self.key(QtCore.Qt.Key_S)                         # reverse while turning
        self.assertIn((thr["channel"], thr["reverse_us"]), self.link.sent[-1][0])

    def test_repeat_resends_while_held(self):
        self.key(QtCore.Qt.Key_A)
        before = len(self.link.sent)
        QtTest.QTest.qWait(int(self.config["repeat_ms"] * 3.5))
        self.assertGreaterEqual(len(self.link.sent) - before, 2)
        self.key(QtCore.Qt.Key_A, press=False)

    def test_space_is_stop(self):
        self.key(QtCore.Qt.Key_W)
        self.key(QtCore.Qt.Key_Space)
        self.assertEqual(self.link.released, 1)
        self.assertFalse(self.window.held)
        self.assertFalse(self.window.repeat_timer.isActive())

    def test_claw_pulse_and_mode_hold(self):
        claw = self.config["claw"]
        self.window.pulse(claw["channel"], claw["open_us"], claw["pulse_ms"])
        self.assertEqual(self.link.sent[-1], ([(claw["channel"], claw["open_us"])], claw["pulse_ms"]))
        mode = self.config["modes"][0]
        self.window.hold(mode["channel"], mode["us"], mode["name"])
        self.assertEqual(self.link.sent[-1], ([(mode["channel"], mode["us"])], 0))

    def test_gps_rows(self):
        p = robot_link.decode_pvt(GpsQualityTest.payload())
        q = robot_link.GpsQuality()
        q.add(10.0, p)
        g = q.summary(10.1)
        g["source"] = "ADUM_GPS_PVT"
        rows, color = self.gui.gps_rows(g)
        self.assertEqual(color, self.gui.GREEN)
        self.assertIn("RTK fixed", rows["gps_fix"])
        self.assertIn("26 sats, pDOP 1.20", rows["gps_sats"])
        self.assertIn("horizontal 1.4 cm, vertical 2.0 cm", rows["gps_acc"])
        self.window.show_gps(g)
        self.assertEqual(self.window.values["gps_fix"].text(), rows["gps_fix"])
        self.assertEqual(self.gui.gps_rows(None)[1], self.gui.GREY)

    def test_watch_only_sends_nothing(self):
        self.window.heartbeat_box.setChecked(False)
        self.assertFalse(self.window.controls.isEnabled())
        before = len(self.link.sent)
        self.key(QtCore.Qt.Key_W)
        self.window.pulse(11, 2000, 500)
        self.assertEqual(len(self.link.sent), before)
        self.window.heartbeat_box.setChecked(True)
        self.assertTrue(self.window.controls.isEnabled())

    def test_focus_loss_releases_drive(self):
        thr = self.config["throttle"]
        self.key(QtCore.Qt.Key_W)
        self.window.app_state_changed(QtCore.Qt.ApplicationInactive)
        self.assertEqual(self.link.sent[-1][0], [(thr["channel"], 0)])
        self.assertFalse(self.window.held)


def QtGui_key_event(kind, key):
    """A key event without auto repeat."""
    from PySide6 import QtGui
    return QtGui.QKeyEvent(kind, key, QtCore.Qt.NoModifier)


class ConfigTest(unittest.TestCase):
    """A broken channel map is refused at start."""

    def test_bad_config_refused(self):
        if QtWidgets is None:
            self.skipTest("PySide6 not installed")
        import robot_gui
        config = json.loads(CONFIG.read_text())
        config["throttle"]["forward_us"] = 2500
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump(config, f)
        try:
            with self.assertRaises(ValueError):
                robot_gui.load_config(Path(f.name))
        finally:
            os.unlink(f.name)


if __name__ == "__main__":
    unittest.main()
