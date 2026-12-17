"""Tests of tools/gps_track.py (track statistics, CSV/GPX/tlog logging) and the GPS tab of tools/robot_gui.py.

Run: QT_QPA_PLATFORM=offscreen ~/venv-mav/bin/python -m unittest discover -s test -p test_gps_track.py -v
"""
import csv
import math
import os
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from PySide6 import QtWidgets
except ImportError:
    QtWidgets = None

import gps_track  # noqa: E402
import robot_link  # noqa: E402

LAT0, LON0 = 46.0569465, 14.5057515
CONFIG = Path(__file__).resolve().parents[1] / "tools" / "robot_gui.json"


def pvt(fix=6, east_m=0.0, north_m=0.0, h_acc_mm=14, sats=26, flags=3, alt_mm=300000):
    """A decoded ADUM_GPS_PVT solution at a local offset from LAT0/LON0."""
    lat = LAT0 + math.degrees(north_m / gps_track.EARTH_RADIUS_M)
    lon = LON0 + math.degrees(east_m / (gps_track.EARTH_RADIUS_M * math.cos(math.radians(LAT0))))
    payload = struct.pack("<QiiiiiiiiIIIHBBB", 1764288000 * 1000000, round(lat * 1e7), round(lon * 1e7), alt_mm,
                          alt_mm + 45000, 100, -200, 10, 0, h_acc_mm, 2 * h_acc_mm, 50, 110, fix, sats, flags)
    return robot_link.decode_pvt(payload)


class TrackTest(unittest.TestCase):
    """Fix timing, first-fix times, RTK fixed losses and the position scatter."""

    def test_fix_times_and_losses(self):
        track = gps_track.GpsTrack()
        fixes = [1] * 10 + [3] * 10 + [5] * 10 + [6] * 10 + [5] * 5 + [6] * 5    # 10 Hz
        for i, fix in enumerate(fixes):
            track.add(100 + i / 10, pvt(fix=fix))
        s = track.summary(105.0)
        self.assertEqual(s["count"], 50)
        self.assertAlmostEqual(s["first"]["3D"], 1.0)
        self.assertAlmostEqual(s["first"]["RTK float"], 2.0)
        self.assertAlmostEqual(s["first"]["RTK fixed"], 3.0)
        self.assertEqual(s["fixed_losses"], 1)
        self.assertAlmostEqual(s["shares"]["RTK fixed"], 100 * 1.4 / 4.9, places=3)
        self.assertEqual(s["points"], 40)              # no fix: no position on the map
        track.add(200.0, pvt(fix=6))                   # a long gap does not count as time in a fix type
        self.assertAlmostEqual(sum(track.time_in_fix.values()), 4.9, places=6)

    def test_precision_and_local(self):
        track = gps_track.GpsTrack()
        # 10 cm circle: lat/lon travel in 1e-7 deg (about 1.1 cm north, 0.8 cm east here), so smaller is quantised
        offsets = [(0.1 * math.cos(a), 0.1 * math.sin(a)) for a in [i * 2 * math.pi / 20 for i in range(20)]]
        for i, (e, n) in enumerate(offsets):
            track.add(10 + i / 10, pvt(east_m=e, north_m=n))
        p = track.precision(12.0)
        self.assertEqual(p["n"], 20)
        self.assertAlmostEqual(p["cep50_m"], 0.1, delta=0.008)        # all points 10 cm from the mean
        self.assertAlmostEqual(p["std_e_m"], 0.1 / math.sqrt(2), delta=0.008)
        self.assertLess(p["std_u_m"], 1e-9)
        local = track.local_points()
        self.assertAlmostEqual(local[5][0], offsets[5][0] - offsets[0][0], delta=0.008)   # 1e-7 deg rounding
        self.assertIsNone(track.precision(12.0, min_fix=7))
        self.assertIsNone(track.precision(100.0))     # outside the window
        self.assertEqual(len(track.accuracy_series(12.0)), 20)
        track.clear()
        self.assertEqual((track.summary(13.0)["count"], track.local_points()), (0, []))

    def test_percentile(self):
        self.assertEqual(gps_track.percentile([1.0], 0.95), 1.0)
        self.assertAlmostEqual(gps_track.percentile([0.0, 1.0, 2.0, 3.0], 0.5), 1.5)


class FakeConnection:
    """pymavlink connection stand-in: only the logfile attribute the logger sets."""

    logfile = None


class LoggerTest(unittest.TestCase):
    """CSV row per solution, GPX of the positions, tlog through the connection."""

    def test_csv_gpx_tlog(self):
        with tempfile.TemporaryDirectory() as directory:
            logger = gps_track.GpsLogger()
            connection = FakeConnection()
            paths = logger.start(Path(directory), connection, name="t")
            self.assertTrue(logger.active)
            self.assertIs(connection.logfile, logger.tlog)
            connection.logfile.write(b"\x00" * 8 + b"\xfdframe")
            logger.add(1.0, 1764288000.5, pvt(fix=1))
            logger.add(1.1, 1764288000.6, pvt(fix=6, east_m=0.5))
            written = logger.stop()
            self.assertFalse(logger.active)
            self.assertIsNone(connection.logfile)
            self.assertEqual(set(written), {"csv", "gpx", "tlog"})
            connection.logfile = None
            with open(paths["csv"], newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r["fix_name"] for r in rows], ["no fix", "RTK fixed"])
            self.assertEqual((rows[1]["corrections"], rows[1]["sats"], rows[1]["h_acc_cm"]), ("1", "26", "1.400"))
            self.assertTrue(rows[1]["gps_time_utc"].startswith("2025-11-28T"))
            gpx = ET.parse(paths["gpx"]).getroot()
            ns = {"g": "http://www.topografix.com/GPX/1/1"}
            points = gpx.findall(".//g:trkpt", ns)
            self.assertEqual(len(points), 1)                 # the no-fix solution has no position
            self.assertEqual(points[0].find("g:fix", ns).text, "dgps")
            self.assertIn("RTK fixed", points[0].find("g:desc", ns).text)
            self.assertEqual(Path(paths["tlog"]).read_bytes(), b"\x00" * 8 + b"\xfdframe")
            self.assertEqual(logger.stop(), {})              # stopping twice is harmless
            logger.add(2.0, 1764288001.0, pvt())             # after stop: ignored

    def test_session(self):
        """Session folder: received and sent frames in one tlog, events, mission copies; nothing after stop."""
        with tempfile.TemporaryDirectory() as directory:
            logger = gps_track.GpsLogger()
            connection = FakeConnection()
            paths = logger.start(Path(directory), connection, session=True)
            folder = logger.directory
            self.assertTrue(folder.name.startswith("session_"))
            self.assertEqual({p.name for p in paths.values()}, {"gps.csv", "gps.gpx", "mavlink.tlog", "events.txt"})
            connection.logfile.write(b"\x00" * 8 + b"\xfdrx")           # as pymavlink writes a received frame
            logger.sent(b"\xfdtx")
            logger.event("connected")
            copy = logger.save_mission([(46.1, 14.5), (46.2, 14.6)])
            self.assertEqual(copy.parent, folder)
            logger.stop()
            logger.sent(b"\xfdlate")
            logger.event("late")
            self.assertIsNone(logger.save_mission([(46.1, 14.5)]))
            tlog = (folder / "mavlink.tlog").read_bytes()
            self.assertEqual(tlog[:11], b"\x00" * 8 + b"\xfdrx")
            self.assertEqual(tlog[19:], b"\xfdtx")                      # 8-byte timestamp, then the sent frame
            self.assertEqual(len(tlog), 22)
            events = (folder / "events.txt").read_text().splitlines()
            self.assertEqual(len(events), 1)
            self.assertTrue(events[0].endswith("  connected"))


@unittest.skipIf(QtWidgets is None, "PySide6 not installed")
class GpsTabTest(unittest.TestCase):
    """The GPS tab renders with and without data and its log button starts and stops a log."""

    @classmethod
    def setUpClass(cls):
        import gps_widgets
        import robot_gui
        cls.widgets = gps_widgets
        cls.gui = robot_gui
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def test_panel_renders(self):
        window = self.gui.MainWindow(self.gui.load_config(CONFIG), CONFIG, None)
        try:
            panel = window.gps_panel
            self.assertEqual(window.tabs.count(), 4)          # Robot, GPS map + log, Mission, Path
            panel.refresh(None)
            panel.map.grab()
            quality = robot_link.GpsQuality()
            for i in range(30):
                p = pvt(fix=5 if i < 10 else 6, east_m=0.02 * i, north_m=0.01 * i, h_acc_mm=100 if i < 10 else 14)
                window.on_pvt(50 + i / 10, 1764288000 + i / 10, p)
                quality.add(50 + i / 10, p)
            gps = quality.summary(52.95)
            gps["source"] = "ADUM_GPS_PVT"
            panel.refresh(gps)
            self.assertIn("RTK fixed", panel.fix_label.text())
            self.assertIn("corrections in use", panel.now_label.text())
            self.assertEqual(len(panel.map.points), 30)
            panel.map.fit()
            self.assertFalse(panel.map.follow)
            self.assertFalse(panel.map.grab().isNull())
            self.assertFalse(panel.plot.grab().isNull())
        finally:
            window.close()

    def test_log_button(self):
        with tempfile.TemporaryDirectory() as directory:
            old = self.widgets.LOG_DIR
            self.widgets.LOG_DIR = Path(directory)
            window = self.gui.MainWindow(self.gui.load_config(CONFIG), CONFIG, None)
            try:
                panel = window.gps_panel
                panel.tlog_box.setChecked(False)
                panel.toggle_log()
                self.assertTrue(window.logger.active)
                window.on_pvt(1.0, 1764288000.0, pvt())
                panel.toggle_log()
                self.assertFalse(window.logger.active)
                sessions = list(Path(directory).iterdir())
                self.assertEqual(len(sessions), 1)
                self.assertTrue(sessions[0].name.startswith("session_"))
                self.assertEqual(sorted(p.name for p in sessions[0].iterdir()), ["events.txt", "gps.csv", "gps.gpx"])
            finally:
                window.close()
                self.widgets.LOG_DIR = old


if __name__ == "__main__":
    unittest.main()
