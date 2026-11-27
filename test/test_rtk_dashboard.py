"""Host tests for tools/rtk_dashboard.py: display text and the RTCM upward path, without hardware."""
import argparse
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import rtk_dashboard  # noqa: E402
import rtk_emulator  # noqa: E402


class FakeLink:
    """Stands in for RobotLink: records every GPS_RTCM_DATA message the sender writes."""

    def __init__(self):
        self.sent = []
        self.conn = argparse.Namespace(mav=argparse.Namespace(gps_rtcm_data_send=self._record))

    def _record(self, flags, length, data):
        """Store one message like pymavlink would send it."""
        self.sent.append((flags, length, bytes(data[:length])))

    def _send(self, func, *args):
        """Same contract as RobotLink._send."""
        func(*args)


class DashboardTest(unittest.TestCase):
    """Display and RTCM statistics."""

    def test_render_without_data(self):
        """An empty snapshot shows the missing links instead of failing."""
        text = rtk_dashboard.render({"rx_frames": 0, "statustext": []}, None, "/dev/x", "12:00:00")
        self.assertIn("robot heartbeat      MISSING", text)
        self.assertIn("no GPS messages", text)
        self.assertIn("off (--no-rtcm)", text)

    def test_render_rtk_fixed(self):
        """ADUM_GPS_PVT values, the corrections flag and RTCM counters appear in the text."""
        state = {"link_age": 0.4, "ground_unit": True, "target": 1, "rx_frames": 50, "armed": False,
                 "vehicle": "rover", "mode": "MANUAL", "statustext": [(time.time(), 6, "hello")],
                 "gps": {"source": "ADUM_GPS_PVT", "fix": 6, "fix_name": "RTK fixed", "sats": 28, "pdop": 1.1,
                         "flags": 3, "h_acc_cm": 1.4, "v_acc_cm": 2.0, "s_acc_cms": 3.0, "lat": 46.05, "lon": 14.5,
                         "rate_hz": 10.0, "age_s": 0.1, "window_s": 60, "pct_rtk_fixed": 95, "pct_rtk": 100,
                         "pct_no_3d": 0, "h_acc_min_cm": 1.0, "h_acc_avg_cm": 1.5, "h_acc_max_cm": 3.0}}
        stats = rtk_dashboard.RtcmStats("test")
        stats.add(time.monotonic(), rtk_emulator.build_rtcm_1005(0, rtk_emulator.EXAMPLE_BASE_ECEF_M), 1)
        text = rtk_dashboard.render(state, stats.summary(time.monotonic()), "/dev/x", "12:00:00")
        self.assertIn("RTK fixed", text)
        self.assertIn("corrections used yes", text)
        self.assertIn("rate 10.0 Hz", text)
        self.assertIn("1005:1", text)
        self.assertIn("hello", text)

    def test_rtcm_file_reaches_link(self):
        """Frames of a replayed file are sent as GPS_RTCM_DATA and re-assemble to the same frames."""
        frames = [rtk_emulator.build_rtcm_1005(0, rtk_emulator.EXAMPLE_BASE_ECEF_M),
                  rtk_emulator.build_filler_frame(400, 1)]      # 400 bytes: fragmented
        with tempfile.NamedTemporaryFile(delete=False, suffix=".rtcm") as file:
            file.write(b"".join(frames))
        try:
            args = argparse.Namespace(file=file.name, base=None, base_baud=115200, interval=0.0, filler_bytes=600)
            link = FakeLink()
            stats = rtk_dashboard.RtcmStats("file")
            stop = threading.Event()
            worker = threading.Thread(target=rtk_dashboard.rtcm_loop, args=(link, args, stats, stop), daemon=True)
            worker.start()
            deadline = time.monotonic() + 2
            while stats.summary(time.monotonic())["frames"] < 4 and time.monotonic() < deadline:
                time.sleep(0.01)
            stop.set()
            worker.join(timeout=2)
        finally:
            os.unlink(file.name)
        summary = stats.summary(time.monotonic())
        self.assertGreaterEqual(summary["frames"], 4)
        self.assertEqual(summary["errors"], 0)
        reassembler = rtk_emulator.RtcmReassembler()
        blocks = [b for b in (reassembler.add(flags, data) for flags, _, data in link.sent) if b]
        self.assertEqual(blocks[:2], frames)


if __name__ == "__main__":
    unittest.main()
