"""Tests of tools/mission.py (shapes, drawn paths, checks, files, MAVLink mission protocol against a simulated INAV)
and the Mission tab of tools/robot_gui.py.

Run: QT_QPA_PLATFORM=offscreen ~/venv-mav/bin/python -m unittest discover -s test -p test_mission.py -v
"""
import math
import os
import random
import sys
import tempfile
import threading
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from PySide6 import QtWidgets
except ImportError:
    QtWidgets = None

import gps_track  # noqa: E402
import mission  # noqa: E402

LAT0, LON0 = 46.5192, 16.1478
CONFIG = Path(__file__).resolve().parents[1] / "tools" / "robot_gui.json"


def dist(a, b):
    """Distance of two local points in metres."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


class GeometryTest(unittest.TestCase):
    """Shapes, rotation, drawn paths and the INAV checks."""

    def test_square_heading_and_turn(self):
        pts = mission.shape_points("square", 2.0, heading_deg=90, turn="right")     # facing east, turn right = south
        expected = [(2, 0), (2, -2), (0, -2), (0, 0)]
        for p, e in zip(pts, expected):
            self.assertAlmostEqual(p[0], e[0], places=9)
            self.assertAlmostEqual(p[1], e[1], places=9)
        left = mission.shape_points("square", 2.0, heading_deg=0, turn="left")
        self.assertAlmostEqual(left[1][0], -2.0)

    def test_circle_and_figure8(self):
        circle = mission.shape_points("circle", 4.0, spacing_m=0.5)
        self.assertAlmostEqual(circle[-1][0], 0.0, places=9)                          # closed: ends at the robot
        self.assertAlmostEqual(circle[-1][1], 0.0, places=9)
        steps = [dist(a, b) for a, b in zip([(0.0, 0.0)] + circle, circle)]
        self.assertTrue(all(0.4 < s <= 0.5 for s in steps), steps)
        self.assertGreater(circle[0][1], 0)                                           # starts forward (north)
        eight = mission.shape_points("figure 8", 4.0, spacing_m=0.5)
        self.assertGreater(max(p[0] for p in eight), 3.9)                             # one loop right ...
        self.assertLess(min(p[0] for p in eight), -3.9)                               # ... one loop left

    def test_zigzag_and_errors(self):
        z = mission.shape_points("zigzag", 5.0, width_m=1.0, lanes=3)
        self.assertEqual([(round(e, 6), round(n, 6)) for e, n in z], [(0, 5), (1, 5), (1, 0), (2, 0), (2, 5)])
        with self.assertRaises(ValueError):
            mission.shape_points("star", 2.0)
        with self.assertRaises(ValueError):
            mission.shape_points("line", 0)

    def test_drawn_path(self):
        # an L drawn with jitter: two straight legs -> corner + end, jitter below the tolerance is ignored
        rng = random.Random(1)
        leg1 = [(rng.uniform(-0.01, 0.01), y / 10) for y in range(0, 51)]
        leg2 = [(x / 10, 5 + rng.uniform(-0.01, 0.01)) for x in range(1, 41)]
        wps = mission.path_to_waypoints(leg1 + leg2, tolerance_m=0.05, min_spacing_m=0.3)
        self.assertEqual(len(wps), 3)
        self.assertLess(dist(wps[1], (0, 5)), 0.05)
        self.assertLess(dist(wps[2], (4, 5)), 0.05)
        split = mission.split_long([(0, 5), (4, 5)], 1.0, start=(0, 0))
        self.assertEqual(len(split), 9)
        self.assertTrue(all(dist(a, b) <= 1.0 + 1e-9 for a, b in zip([(0, 0)] + split, split)))

    def test_drop_close_keeps_end(self):
        self.assertEqual(mission.drop_close([(0, 0), (0.1, 0), (1, 0), (1.05, 0)], 0.3), [(0, 0), (1.05, 0)])

    def test_check(self):
        self.assertEqual(mission.check([(0, 3), (3, 3)], 1.0, robot=(0, 0)), [])
        close = mission.check([(0, 3), (0, 3.5)], 1.0, robot=(0, 0))
        self.assertTrue(any("closer than" in p and "point 2" in p for p in close))
        self.assertTrue(any("at most" in p for p in mission.check([(i * 3.0, 0) for i in range(121)], 1.0)))
        self.assertTrue(any("will not arm" in p for p in mission.check([(200, 0)], 1.0, robot=(0, 0))))

    def test_latlon_round_trip(self):
        lat, lon = mission.to_latlon(12.3, -4.5, LAT0, LON0)
        e, n = gps_track.to_local(lat, lon, LAT0, LON0)
        self.assertAlmostEqual(e, 12.3, places=6)
        self.assertAlmostEqual(n, -4.5, places=6)

    def test_files(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "m.json"
            pts = [(LAT0, LON0), (LAT0 + 1e-5, LON0 - 2e-5)]
            mission.save(path, pts)
            self.assertTrue(mission.same_points(mission.load(path), pts))
            path.write_text('{"format": "other"}')
            with self.assertRaises(ValueError):
                mission.load(path)


class _Msg:
    """A received MAVLink message stand-in."""

    def __init__(self, kind, **fields):
        self.kind = kind
        self.__dict__.update(fields)

    def get_type(self):
        return self.kind


class FakeInav:
    """INAV's mission protocol side (mavlink_mission.c rules that matter here), with optional message loss."""

    def __init__(self, link, loss=0.0, armed=False, seed=3):
        self.link = link
        self.loss = loss
        self.armed = armed
        self.rng = random.Random(seed)
        self.items = []
        self.receiving = None

    def deliver(self, msg):
        """Hand one message to the link's listeners (from another thread, like the reader), maybe losing it."""
        if self.rng.random() < self.loss:
            return
        threading.Timer(0.002, lambda: [f(msg) for f in list(self.link.msg_listeners)]).start()

    def receive(self, name, *args):
        """A message the PC sent (name of the pymavlink *_send function)."""
        if self.rng.random() < self.loss:
            return
        if name == "mission_count_send":
            count = args[2]
            if self.armed:
                self.deliver(_Msg("MISSION_ACK", type=14))
                return
            self.receiving = [None] * count
            self.deliver(_Msg("MISSION_REQUEST_INT", seq=0))
        elif name == "mission_item_int_send":
            seq, frame, command, autocontinue = args[2], args[3], args[4], args[6]
            if self.receiving is None:
                return
            assert frame == mission.FRAME_GLOBAL_RELATIVE_ALT_INT and command == 16 and autocontinue == 1
            self.receiving[seq] = (args[11], args[12])
            nxt = next((i for i, v in enumerate(self.receiving) if v is None), None)
            if nxt is None:
                self.items, self.receiving = list(self.receiving), None
                self.deliver(_Msg("MISSION_ACK", type=0))
            else:
                self.deliver(_Msg("MISSION_REQUEST_INT", seq=nxt))
        elif name == "mission_request_list_send":
            self.deliver(_Msg("MISSION_COUNT", count=len(self.items)))
        elif name == "mission_request_int_send":
            seq = args[2]
            x, y = self.items[seq]
            self.deliver(_Msg("MISSION_ITEM_INT", seq=seq, x=x, y=y))
        elif name == "mission_clear_all_send":
            self.items = []
            self.deliver(_Msg("MISSION_ACK", type=0))


class FakeLink:
    """robot_link.RobotLink stand-in: _send goes to the fake INAV."""

    def __init__(self, loss=0.0, armed=False):
        self.target_system, self.target_component = 1, 1
        self.msg_listeners = []
        self.inav = FakeInav(self, loss, armed)
        inav = self.inav

        class Mav:
            def __getattr__(self, name):
                return lambda *args: inav.receive(name, *args)

        class Conn:
            mav = Mav()
        self.conn = Conn()

    def _send(self, func, *args):
        func(*args)


class ProtocolTest(unittest.TestCase):
    """Upload / read back / clear, also with lost messages, and the refusal of an armed robot."""

    POINTS = [mission.to_latlon(e, n, LAT0, LON0) for e, n in mission.shape_points("square", 3.0)]

    def test_round_trip(self):
        link = FakeLink()
        client = mission.MissionClient(link, step_timeout_s=0.2)
        seen = []
        client.upload(self.POINTS, progress=lambda a, b: seen.append(a))
        self.assertEqual(seen[-1], 4)
        self.assertTrue(mission.same_points(client.download(), self.POINTS))
        client.clear()
        self.assertEqual(client.download(), [])
        self.assertEqual(link.msg_listeners, [])       # every transfer unregisters itself

    def test_lossy_link(self):
        link = FakeLink(loss=0.25)
        client = mission.MissionClient(link, step_timeout_s=0.1, retries=20)
        client.upload(self.POINTS)
        self.assertTrue(mission.same_points(client.download(), self.POINTS))

    def test_armed_refused(self):
        client = mission.MissionClient(FakeLink(armed=True), step_timeout_s=0.2)
        with self.assertRaisesRegex(mission.MissionError, "denied"):
            client.upload(self.POINTS)

    def test_no_answer(self):
        client = mission.MissionClient(FakeLink(loss=1.0), step_timeout_s=0.05, retries=2)
        with self.assertRaisesRegex(mission.MissionError, "no answer"):
            client.upload(self.POINTS)


@unittest.skipIf(QtWidgets is None, "PySide6 not installed")
class MissionTabTest(unittest.TestCase):
    """The tab builds points from shapes, the robot position and a drawn stroke, and renders."""

    @classmethod
    def setUpClass(cls):
        import robot_gui
        import robot_link
        cls.gui = robot_gui
        cls.link = robot_link
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def test_tab(self):
        import struct
        window = self.gui.MainWindow(self.gui.load_config(CONFIG), CONFIG, None)
        try:
            panel = window.mission_panel
            self.assertEqual(window.tabs.tabText(2), "Mission")
            panel.add_shape()                                   # no position yet: nothing happens
            self.assertEqual(panel.points, [])
            payload = struct.pack("<QiiiiiiiiIIIHBBB", 0, round(LAT0 * 1e7), round(LON0 * 1e7), 0, 0, 0, 0, 0, 0,
                                  14, 20, 50, 110, 6, 26, 3)
            window.on_pvt(1.0, 0.0, self.link.decode_pvt(payload))
            panel.shape.setCurrentText("square")
            panel.size.setValue(3.0)
            panel.add_shape()
            self.assertEqual(len(panel.points), 4)
            panel.add_at_robot()
            self.assertEqual(len(panel.points), 5)
            panel.map.tool = "draw"
            panel.add_stroke([(0.0, y / 10) for y in range(31)])
            self.assertEqual(len(panel.points), 7)               # a straight stroke = its start and end point
            panel.undo()
            self.assertEqual(len(panel.points), 5)
            panel.refresh({"mission": {"seq": 1, "total": 5, "state": "active"}})
            self.assertIn("point 2 of 5", panel.robot_label.text())
            panel.map.fit()
            self.assertFalse(panel.map.grab().isNull())
            panel.start()                                       # not connected: refused, nothing sent
            self.assertIn("not connected", panel.run_label.text())
        finally:
            window.close()


if __name__ == "__main__":
    unittest.main()
