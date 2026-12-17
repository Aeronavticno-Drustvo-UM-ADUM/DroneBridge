"""Tests of the robot window's Path tab drawing (tools/path_widgets.py): grid, previews, field frames, bad numbers.

Run: QT_QPA_PLATFORM=offscreen ~/venv-mav/bin/python -m unittest discover -s test -p test_path_widgets.py -v
"""
import math
import os
import sys
import time
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from PySide6 import QtWidgets
except ImportError:     # pragma: no cover - the GUI tests need PySide6
    QtWidgets = None

if QtWidgets:
    import path_widgets as pw  # noqa: E402

NAN = float("nan")


def status(local: bool = True, size=(3.0, 2.0), axes=(1.0, 0.0, 0.0, -1.0), start=(0.3, 0.3)) -> list[float]:
    """A path_stat array like INAV sends: a field, rover, goal and aircraft."""
    st = [NAN] * 58
    st[0:6] = [3, 4, 2, 0, 6, 2]
    st[6:11] = [0.3, 0.3, 0.0, 2.6, 1.6]
    st[11:17] = [0.0] * 6
    st[17:24] = [1, size[0], size[1], *axes]
    st[24:28] = [4655, 9050, 156, 3816]
    st[28:33] = [1.6, 0.6, 0.8, 0.5, 30]
    st[33:40] = [30, 0, 1 if local else 0, 3.0, 2.0, *start]
    return st


@unittest.skipIf(QtWidgets is None, "PySide6 missing")
class PathTabTest(unittest.TestCase):
    """The Path tab draws what the robot sent plus dashed previews of what the boxes would send."""

    @classmethod
    def setUpClass(cls):
        """One Qt application for all tests."""
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def panel(self, st=None, obstacles=None):
        """A Path tab with optional robot status and obstacles, refreshed once and sized."""
        p = pw.PathPanel(lambda: None, lambda *a: None)
        p.resize(1200, 800)
        if st is not None:
            with p.data.lock:
                p.data.status = st
                p.data.status_time = time.monotonic()
                for i, o in enumerate(obstacles or []):
                    p.data.obstacles[i] = o
                p.data.obstacle_count = len(obstacles or [])
        p.refresh()
        self.assertFalse(p.map.grab().isNull())     # paints without an exception
        return p

    def test_grid_step(self):
        """Round grid spacings, about 10 lines across the field at most."""
        self.assertEqual(pw.grid_step(0.8), 0.1)
        self.assertEqual(pw.grid_step(3.0), 0.5)
        self.assertEqual(pw.grid_step(9.0), 1)
        self.assertEqual(pw.grid_step(40.0), 5)
        self.assertEqual(pw.grid_step(900.0), 100)

    def test_local_field_frame(self):
        """The local field preview uses INAV's frame: x = forward (north on the map), y = left (west)."""
        f = pw.Field.local(3.0, 2.0)
        self.assertEqual((f.size_x, f.size_y), (3.0, 2.0))
        self.assertEqual(f.to_north_east(1, 0), (1, 0))
        self.assertEqual(f.to_north_east(0, 1), (0, -1))

    def test_preview_without_robot(self):
        """No robot data: the local field from the boxes is drawn, and map clicks still give field x / y."""
        p = self.panel()
        self.assertIsNone(p.map.field)
        self.assertTrue(p.map._preview_field_shown())
        p.local_size_x.setValue(4.0)
        self.assertEqual(p.map.frame().size_x, 4.0)       # follows the box at once
        p.map.grab()
        point = p.map.to_screen(1.25, 0.75)
        x, y = p.map.to_field(point)
        self.assertAlmostEqual(x, 1.25, places=6)
        self.assertAlmostEqual(y, 0.75, places=6)

    def test_preview_field_only_when_different(self):
        """In local mode the boxes are drawn dashed only when they differ from the robot's local field."""
        p = self.panel(status(local=True))
        self.assertFalse(p.map._preview_field_shown())
        self.assertFalse(p.map._preview_start_shown())
        p.local_size_y.setValue(2.5)
        p.local_start_x.setValue(0.5)
        self.assertTrue(p.map._preview_field_shown())
        self.assertTrue(p.map._preview_start_shown())
        p.map.grab()

    def test_gps_field_hides_local_preview(self):
        """With a GPS field (turned 30 degrees) the local boxes are another frame and are not drawn."""
        a = math.radians(30)
        axes = (math.cos(a), math.sin(a), -math.sin(a), math.cos(a))
        p = self.panel(status(local=False, size=(40.0, 25.0), axes=axes),
                       [(10.0, 8.0, 2.0, 1.0, 15.0), (30.0, 20.0, 0.5, 0.5, 0.0)])
        self.assertFalse(p.map._preview_field_shown())
        self.assertFalse(p.map._preview_start_shown())
        x, y = p.map.to_field(p.map.to_screen(12.0, 7.0))
        self.assertAlmostEqual(x, 12.0, places=6)
        self.assertAlmostEqual(y, 7.0, places=6)

    def test_add_form_preview(self):
        """The Add form's item is previewed at field x / y; 'at the antenna' without an antenna shows nothing."""
        p = self.panel(status())
        p.kind.setCurrentText("aircraft")
        p.source.setCurrentIndex(1)
        p.x.setValue(1.0)
        p.y.setValue(0.5)
        p.angle.setValue(90)
        self.assertEqual(p.map.preview_item, ("aircraft", 1.0, 0.5, 0.5, 0.3, 90.0))
        p.kind.setCurrentText("goal")
        p.map.grab()
        p.source.setCurrentIndex(0)
        self.assertIsNone(p.map.preview_item)

    def test_bad_numbers_are_skipped(self):
        """NaN obstacles, no rover and no goal still draw; drawing settings reach the map."""
        st = status()
        st[6:11] = [NAN] * 5
        p = self.panel(st, [(NAN, 1.0, 0.5, 0.3, 0.0), (1.0, 1.0, 0.2, 0.2, 0.0)])
        p.robot_radius.setValue(0.2)
        p.margin.setValue(0.0)
        p.keepout.setChecked(False)
        self.assertEqual((p.map.robot_radius, p.map.margin, p.map.show_keepout), (0.2, 0.0, False))
        p.map.grab()


    def test_field_from_corners_like_inav(self):
        """A 20 x 10 m field turned 30 degrees: sizes, axes and corner positions come out as INAV makes them."""
        a = math.radians(30)
        x_dir, y_dir = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
        corners = {i: gps(n, e) for i, (n, e) in enumerate(
            [(0, 0), (20 * x_dir[0], 20 * x_dir[1]), (20 * x_dir[0] + 10 * y_dir[0], 20 * x_dir[1] + 10 * y_dir[1]),
             (10 * y_dir[0], 10 * y_dir[1])])}
        field, miss, problem = pw.field_from_corners(corners)
        self.assertEqual(problem, "")
        self.assertAlmostEqual(field.size_x, 20.0, places=1)
        self.assertAlmostEqual(field.size_y, 10.0, places=1)
        self.assertLess(miss, 0.05)
        for i, (x, y) in enumerate([(0, 0), (20, 0), (20, 10), (0, 10)]):
            fx, fy = field.from_gps(*corners[i])
            self.assertAlmostEqual(fx, x, delta=0.05)
            self.assertAlmostEqual(fy, y, delta=0.05)

    def test_field_from_corners_refuses(self):
        """Missing, crossed and too-close corners make no field, with the reason."""
        good = {0: gps(0, 0), 1: gps(10, 0), 2: gps(10, 5), 3: gps(0, 5)}
        self.assertIsNone(pw.field_from_corners({0: good[0], 1: good[1]})[0])
        crossed = {**good, 2: good[3], 3: good[2]}
        self.assertIn("crossed", pw.field_from_corners(crossed)[2])
        close = {**good, 1: gps(0.2, 0)}
        self.assertIn("0.5 m", pw.field_from_corners(close)[2])

    def test_gps_setup_view(self):
        """GPS mode without a field: the setup view replaces the local boxes; sent corners are kept and drawn."""
        st = status(local=False)
        st[17] = 0
        p = self.panel(st)
        self.assertTrue(p.map.gps_setup)
        self.assertFalse(p.map._preview_field_shown())
        p.map.grab()                                   # no antenna, no corners: only the hint text
        antenna = [gps(3, 4)]
        p._antenna = lambda: antenna[0]
        self.fake_link(p, answer=0)                    # the robot accepts every corner
        p.corner.setCurrentIndex(0)
        for n, e in [(0, 0), (12, 0), (12, 8), (0, 8)]:
            antenna[0] = gps(n, e)
            p.set_corner()
        self.assertEqual(sorted(p.map.gps_corners), [0, 1, 2, 3])
        self.assertEqual(p.corner.currentIndex(), 0)   # moved on after each corner, round to 1 again
        p.refresh()
        field = p.map.frame()
        self.assertAlmostEqual(field.size_x, 12.0, places=1)
        self.assertAlmostEqual(field.size_y, 8.0, places=1)
        p.map.grab()
        p.forget_corners()
        self.assertEqual(p.map.gps_corners, {})
        st[17] = 1                                     # the robot reports its field: normal view again
        p.refresh()
        self.assertFalse(p.map.gps_setup)


    def fake_link(self, p, answer=None):
        """A connected robot that records path commands and, if answer is set, answers each with that result."""
        sent = []

        class Mav:
            def command_int_send(self, *args):
                sent.append(args)
                if answer is not None:
                    with p.data.lock:
                        p.data.last_ack = (time.monotonic(), answer)
                        p.data.ack_count += 1

        class Link:
            target_system, target_component = 2, 1
            conn = type("Conn", (), {"mav": Mav()})()
            msg_listeners = []

            def _send(self, fn, *args):
                fn(*args)
        link = Link()
        p.get_link = lambda: link
        return sent

    def corner_panel(self):
        """A GPS-mode panel with no field yet and an antenna position."""
        st = status(local=False)
        st[17] = 0
        p = self.panel(st)
        p._antenna = lambda: gps(1, 2)
        return p

    def test_corner_waits_for_the_robot(self):
        """A corner is 'sending' until the robot accepts it; only accepted corners make the field preview."""
        p = self.corner_panel()
        sent = self.fake_link(p)
        p.corner.setCurrentIndex(0)
        p.set_corner()
        self.assertEqual(len(sent), 1)
        self.assertEqual(p.map.corner_state[0], "sending")
        self.assertEqual(p.map.confirmed_corners(), {})
        with p.data.lock:                               # the answer arrives
            p.data.last_ack = (time.monotonic(), 0)
            p.data.ack_count += 1
        p.refresh()
        self.assertEqual(p.map.corner_state[0], "set")
        self.assertIn(0, p.map.confirmed_corners())

    def test_lost_corner_is_not_resent(self):
        """No answer: sent once only, then drawn as 'no answer' for the user to send again."""
        p = self.corner_panel()
        sent = self.fake_link(p)
        p.corner.setCurrentIndex(1)
        p.set_corner()
        for _ in range(3):
            if p.inflight:
                p.inflight["sent"] -= pw.ANSWER_TIMEOUT_S + 0.1     # time passes without an answer
            p.refresh()
        self.assertEqual(len(sent), 1)
        self.assertEqual(p.map.corner_state[1], "noanswer")
        self.assertNotIn(1, p.map.confirmed_corners())
        self.assertIsNone(p.inflight)
        p.map.grab()
        p.corner.setCurrentIndex(1)                     # the user sends it again
        p.set_corner()
        self.assertEqual(len(sent), 2)
        self.assertEqual(p.map.corner_state[1], "sending")

    def test_refused_corner(self):
        """An answer other than accepted (e.g. denied while armed) marks the corner as NOT set."""
        p = self.corner_panel()
        self.fake_link(p, answer=2)
        p.set_corner()
        p.refresh()
        self.assertEqual(p.map.corner_state[0], "failed")

    def test_commands_go_one_at_a_time(self):
        """A second command waits until the first is answered, so each answer belongs to one command."""
        p = self.corner_panel()
        sent = self.fake_link(p)
        p.corner.setCurrentIndex(0)
        p.set_corner()
        p.set_corner()
        self.assertEqual(len(sent), 1)
        self.assertEqual(len(p.queue), 1)
        with p.data.lock:
            p.data.ack_count += 1
            p.data.last_ack = (time.monotonic(), 0)
        p.refresh()
        self.assertEqual(len(sent), 2)
        self.assertEqual(p.map.corner_state[0], "set")
        self.assertEqual(p.map.corner_state[1], "sending")

    def test_obstacle_not_resent(self):
        """A lost obstacle answer is never resent (it would be added twice); a count that went up means it
        arrived."""
        p = self.corner_panel()
        sent = self.fake_link(p)
        p.source.setCurrentIndex(1)
        p.kind.setCurrentText("obstacle")
        p.add()
        p.inflight["sent"] -= pw.ANSWER_TIMEOUT_S + 0.1
        p.refresh()                                     # no answer: give up, do not resend
        self.assertEqual(len(sent), 1)
        self.assertIsNone(p.inflight)
        p.add()
        with p.data.lock:                               # the status shows one more obstacle
            p.data.status = list(p.data.status)
            p.data.status[5] += 1
            p.data.status_time = time.monotonic()
        p.refresh()
        self.assertIsNone(p.inflight)
        self.assertEqual(len(sent), 2)

    def test_reboot_loses_unsaved_corners(self):
        """Robot uptime going backwards: corners set but not saved are marked gone; saved ones stay."""
        p = self.corner_panel()
        self.fake_link(p, answer=0)
        p.corner.setCurrentIndex(0)
        p.set_corner()
        p.refresh()
        p.save()
        p.refresh()
        self.assertEqual(p.map.corner_state[0], "saved")
        p.set_corner()
        p.refresh()
        self.assertEqual(p.map.corner_state[1], "set")
        msg = type("M", (), {"get_type": lambda self: "DEBUG_FLOAT_ARRAY", "name": "path_stat",
                             "data": p.data.status, "time_usec": 500_000_000})()
        p.data.on_message(msg)
        msg.time_usec = 1_000_000                       # uptime back to 1 s: rebooted
        p.data.on_message(msg)
        p.refresh()
        self.assertEqual(p.map.corner_state[0], "saved")
        self.assertEqual(p.map.corner_state[1], "lost")


    def readback_panel(self, corners: dict, obstacles: list, rev: int = 7, obstacle_revs=None):
        """A GPS panel whose robot runs the read-back INAV: path_cfg with the given corners, obstacles, revision."""
        st = status(local=False, size=(12.0, 8.0))
        st[5] = len(obstacles)
        st[40:46] = [rev, 0, 0.10, 0.06, 0.30, 16]
        cfg = [NAN] * 58
        for i, (lat, lon) in corners.items():
            cfg[4 * i:4 * i + 4] = [*pw.split_e7(round(lat * 1e7)), *pw.split_e7(round(lon * 1e7))]
        cfg[16] = len(corners)
        p = self.panel(st)
        with p.data.lock:
            p.data.config, p.data.config_time = cfg, time.monotonic()
            p.data.obstacles = dict(enumerate(obstacles))
            p.data.obstacle_count = len(obstacles)
            p.data.obstacle_rev = {i: (obstacle_revs or {}).get(i, rev) for i in range(len(obstacles))}
        p.refresh()
        return p

    def test_config_corners_round_trip(self):
        """Corners packed like INAV's path_cfg come back to the same degrees; unset (NaN) corners are left out."""
        corners = {0: (46.6311456, 16.1791379), 2: (-33.8688000, 151.2093000)}
        cfg = [NAN] * 58
        for i, (lat, lon) in corners.items():
            cfg[4 * i:4 * i + 4] = [*pw.split_e7(round(lat * 1e7)), *pw.split_e7(round(lon * 1e7))]
        back = pw.corners_of_config(cfg)
        self.assertEqual(sorted(back), [0, 2])
        for i in corners:
            self.assertAlmostEqual(back[i][0], corners[i][0], places=7)
            self.assertAlmostEqual(back[i][1], corners[i][1], places=7)

    def test_readback_marker(self):
        """Older INAV sends zeros where the read-back fields are; the robot radius is never 0 in the new one."""
        self.assertFalse(pw.has_readback(status()))
        st = status()
        st[40:46] = [0, 0, 0.01, 0.025, 0.3, 16]
        self.assertTrue(pw.has_readback(st))

    def test_checks_find_missing_corner_and_obstacle(self):
        """Robot without corner 4 and without one obstacle sent from here: both reported NOT; the rest ok."""
        corners = {0: gps(0, 0), 1: gps(12, 0), 2: gps(12, 8)}
        p = self.readback_panel(corners, [(2.0, 3.0, 0.5, 0.3, 0.0)])
        p.map.gps_corners = {**corners, 3: gps(0, 8)}
        p.expected_obstacles = [(2.0, 3.0, 0.5, 0.3, 180.0), (6.0, 1.0, 0.3, 0.3, 0.0)]
        text = "\n".join(p._checks(p.data.status))
        self.assertIn("corner 1: robot has", text)
        self.assertIn("same as sent", text)
        self.assertIn("corner 4: NOT SET on the robot", text)
        self.assertIn("sent obstacle 1 at x 2.00 y 3.00: on the robot", text)    # 180 degrees = same box
        self.assertIn("sent obstacle 2 at x 6.00 y 1.00: NOT on the robot", text)
        self.assertIn("list complete, 1 of 1", text)
        self.assertEqual(p.obstacle_table.rowCount(), 1)

    def test_checks_old_or_partial_list(self):
        """A chunk from an older scene revision, or a missing chunk, makes the list not complete."""
        corners = {i: gps(n, e) for i, (n, e) in enumerate([(0, 0), (12, 0), (12, 8), (0, 8)])}
        p = self.readback_panel(corners, [(1.0, 1.0, 0.2, 0.2, 0.0), (2.0, 2.0, 0.2, 0.2, 0.0)],
                                obstacle_revs={1: 6})
        self.assertIn("some from an older list", "\n".join(p._checks(p.data.status)))
        with p.data.lock:
            del p.data.obstacles[1]
            p.data.obstacle_rev[1] = 7
        self.assertIn("this window has 1", "\n".join(p._checks(p.data.status)))

    def test_aircraft_nose_matters(self):
        """An obstacle turned 180 degrees is the same box; an aircraft turned 180 degrees is not."""
        a, b = (1.0, 1.0, 0.8, 0.5, 10.0), (1.0, 1.0, 0.8, 0.5, 190.0)
        self.assertTrue(pw.same_rect(a, b))
        self.assertFalse(pw.same_rect(a, b, period=360.0))

    def test_path_obs_revision_and_cfg_are_kept(self):
        """path_obs data[37] is stored per obstacle; path_cfg is kept as the config."""
        data = pw.PathData()
        obs = [0.0, 1.0, 1.0, 2.0, 0.3, 0.2, 5.0] + [0.0] * 30 + [9.0] + [0.0] * 20
        data.on_message(type("M", (), {"get_type": lambda s: "DEBUG_FLOAT_ARRAY", "name": "path_obs", "data": obs})())
        self.assertEqual(data.obstacle_rev, {0: 9})
        self.assertEqual(data.obstacles[0], (1.0, 2.0, 0.3, 0.2, 5.0))
        cfg = [1.0] * 17 + [0.0] * 41
        data.on_message(type("M", (), {"get_type": lambda s: "DEBUG_FLOAT_ARRAY", "name": "path_cfg", "data": cfg})())
        self.assertEqual(data.config, cfg)

    def test_robot_window_fits_a_laptop_screen(self):
        """The robot window needs at most 700 px of height, so it fits a 13-inch screen and full screen."""
        import robot_gui
        window = robot_gui.MainWindow(robot_gui.load_config(robot_gui.DEFAULT_CONFIG), robot_gui.DEFAULT_CONFIG, None)
        self.assertLessEqual(window.minimumSizeHint().height(), 700)
        self.assertLessEqual(window.minimumSizeHint().width(), 1200)
        window.close()


def gps(north_m: float, east_m: float) -> tuple[float, float]:
    """A GPS point north / east of FERI Maribor, metres to degrees the way INAV does it."""
    lat0, lon0 = 46.5590500, 15.6381600
    return lat0 + north_m / 111319.5, lon0 + east_m / (111319.5 * math.cos(math.radians(lat0)))


if __name__ == "__main__":
    unittest.main()
