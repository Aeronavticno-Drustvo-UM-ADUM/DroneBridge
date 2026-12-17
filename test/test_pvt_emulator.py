"""Tests of test/pvt_emulator.py (fake ADUM_GPS_PVT stream) and a smoke test of its window.

Run: python -m unittest discover -s test -p test_pvt_emulator.py -v
The frame check needs pymavlink (its CRC), the window test PySide6 and pyserial; each is skipped without them.
"""
import math
import os
import select
import struct
import sys
import time
import tty
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import pvt_emulator as pe  # noqa: E402

try:
    from pymavlink.generator.mavcrc import x25crc
except ImportError:
    x25crc = None
try:
    from PySide6 import QtWidgets
    import serial  # noqa: F401
except ImportError:
    QtWidgets = None


def split_frames(data: bytes) -> list[bytes]:
    """Cut a byte stream of unsigned MAVLink 2 frames into frames."""
    frames, i = [], 0
    while i < len(data):
        assert data[i] == 0xFD, f"no MAVLink 2 start at byte {i}"
        end = i + 12 + data[i + 1]
        frames.append(data[i:end])
        i = end
    return frames


def decode(frame: bytes) -> dict:
    """Header fields and the zero-filled ADUM_GPS_PVT payload of one frame."""
    payload = frame[10:-2].ljust(pe.PVT.size, b"\0")
    names = ("time_usec", "lat", "lon", "alt_msl", "alt_ell", "vel_n", "vel_e", "vel_d", "heading", "h_acc", "v_acc",
             "s_acc", "pdop", "fix", "sats", "flags", "corr_age")
    out = dict(zip(names, pe.PVT.unpack(payload)))
    out.update(seq=frame[4], sysid=frame[5], compid=frame[6], msgid=int.from_bytes(frame[7:10], "little"))
    return out


class EmulatorTest(unittest.TestCase):
    """Frame format, modes, loss and live settings changes of the engine."""

    def collect(self, settings: pe.Settings, ticks: int, seed: int = 1, dt: float = 0.05):
        """Run ticks frames with simulated time; returns (emulator, sent frames)."""
        sent = []
        emu = pe.Emulator(sent.append, settings, seed=seed)
        for i in range(ticks):
            emu.tick(now=i * dt)
        return emu, sent

    @unittest.skipIf(x25crc is None, "pymavlink not installed")
    def test_frame_crc_matches_pymavlink(self):
        """The CRC with extra 116 equals pymavlink's X.25 CRC over the same bytes."""
        _, sent = self.collect(pe.Settings(), 3)
        for frame in sent:
            crc = x25crc(frame[1:-2])
            crc.accumulate(bytes((pe.CRC_EXTRA,)))
            self.assertEqual(struct.unpack("<H", frame[-2:])[0], crc.crc)

    def test_frames_pass_dronebridge_pvt_check(self):
        """Every frame is what main/db_pvt.c accepts: dialect v2, 71 bytes, length 59, id 13000, CRC extra 116."""
        _, sent = self.collect(pe.Settings(radius=0.0), 3)
        for frame in sent:
            self.assertEqual((len(frame), frame[0], frame[1], frame[2], frame[7:10]), (71, 0xFD, 59, 0, b"\xc8\x32\x00"))
            crc = pe.crc_x25(bytes((pe.CRC_EXTRA,)), pe.crc_x25(frame[1:69]))
            self.assertEqual(frame[69:71], struct.pack("<H", crc))

    def test_correction_age(self):
        """corr_age in 0.1 s rounded up (min 1, 1200 from 120 s), only in RTK modes, 0 = not available."""
        for seconds, ds in ((0, 0), (0.01, 1), (1.0, 10), (1.04, 11), (2.5, 25), (119.95, 1200), (120, 1200)):
            self.assertEqual(pe.corr_age_ds(seconds), ds, seconds)
        _, sent = self.collect(pe.Settings(mode="float", corr_age=2.5), 1)
        self.assertEqual(decode(sent[0])["corr_age"], 25)
        with self.assertRaises(ValueError):
            pe.Settings(corr_age=121).check()

    def test_modes(self):
        """fixed / float / lossy give the documented fix type, accuracy and share of frames sent."""
        for mode, fix, h_acc, share in (("fixed", 6, 14, 1.0), ("float", 5, 140, 1.0), ("lossy", 6, 14, 0.6)):
            with self.subTest(mode=mode):
                emu, sent = self.collect(pe.Settings(mode=mode, delivery=pe.MODES[mode][4]), 2000)
                d = decode(sent[0])
                self.assertEqual((d["msgid"], d["fix"], d["h_acc"], d["sysid"]), (13000, fix, h_acc, 69))
                self.assertEqual(d["flags"], pe.FLAG_TIME_VALID | pe.FLAG_DIFF_CORRECTIONS | pe.FLAG_HEADING_VALID)
                self.assertAlmostEqual(len(sent) / 2000, share, delta=0.04)
                self.assertEqual(emu.stats()["sent"], len(sent))

    def test_dropped_frames_leave_sequence_gaps(self):
        """Lost frames use up their sequence number, like real radio loss."""
        _, sent = self.collect(pe.Settings(mode="lossy", delivery=0.6), 100)
        seqs = [decode(f)["seq"] for f in sent]
        self.assertEqual(seqs, sorted(seqs))
        self.assertGreater(seqs[-1] - seqs[0] + 1, len(seqs))

    def test_circle_and_standing_still(self):
        """Positions stay on the circle at the set radius; radius 0 stays at the centre without heading."""
        s = pe.Settings(radius=20.0, speed=2.0)
        _, sent = self.collect(s, 200)
        for frame in sent[::20]:
            d = decode(frame)
            north = math.radians(d["lat"] / 1e7 - s.lat) * pe.EARTH_RADIUS_M
            east = math.radians(d["lon"] / 1e7 - s.lon) * pe.EARTH_RADIUS_M * math.cos(math.radians(s.lat))
            self.assertAlmostEqual(math.hypot(north, east), 20.0, delta=0.05)
            self.assertAlmostEqual(math.hypot(d["vel_n"], d["vel_e"]), 2000, delta=2)
        _, still = self.collect(pe.Settings(radius=0.0), 5)
        d = decode(still[-1])
        self.assertEqual((d["lat"], d["lon"], d["vel_n"], d["vel_e"]), (round(s.lat * 1e7), round(s.lon * 1e7), 0, 0))
        self.assertFalse(d["flags"] & pe.FLAG_HEADING_VALID)

    def test_update_while_running_and_invalid_values(self):
        """update() changes the next frame; an invalid value raises and keeps the old settings."""
        sent = []
        emu = pe.Emulator(sent.append, seed=1)
        emu.tick(now=0.0)
        emu.update(mode="float", sysid=42)
        emu.tick(now=0.05)
        self.assertEqual((decode(sent[-1])["fix"], decode(sent[-1])["sysid"]), (5, 42))
        for bad in ({"delivery": 1.5}, {"rate": 0}, {"mode": "x"}, {"lat": 95}, {"sysid": 0}):
            with self.assertRaises(ValueError):
                emu.update(**bad)
        self.assertEqual(emu.settings().sysid, 42)

    def test_stale_gaps_are_counted(self):
        """Gaps of 200 ms or more between sent frames are counted (the plane INAV's link-lost moments)."""
        emu, _ = self.collect(pe.Settings(), 1)
        emu.update(delivery=0.0)
        for i in range(1, 6):
            emu.tick(now=i * 0.05)
        emu.update(delivery=1.0)
        emu.tick(now=0.3)
        st = emu.stats(now=0.3)
        self.assertEqual(st["stale"], 1)
        self.assertAlmostEqual(st["longest_gap"], 0.3, places=6)

    def test_write_error_stops_run(self):
        """A failing port ends run() and the error is kept for the window."""
        def broken(frame):
            """A port that was unplugged."""
            raise OSError("device gone")
        emu = pe.Emulator(broken)
        emu.run(count=5)
        self.assertIn("device gone", emu.stats()["error"])


@unittest.skipIf(QtWidgets is None, "PySide6 or pyserial not installed")
class DrainTest(unittest.TestCase):
    """The port is read while sending, like a ground unit that forwards radio traffic to USB."""

    def test_incoming_data_is_read_while_frames_go_out(self):
        """64 KiB pushed by the far side is all read; frames still arrive at the far side."""
        master, slave = os.openpty()
        tty.setraw(master)
        tty.setraw(slave)
        ser = pe.open_port(os.ttyname(slave), 115200)
        drain = pe.Drain(ser)
        emu = pe.Emulator(ser.write)
        try:
            emu.start()
            pushed, received = 0, b""
            end = time.monotonic() + 3.0
            while (pushed < 65536 or drain.bytes < pushed) and time.monotonic() < end:
                if pushed < 65536 and select.select([], [master], [], 0)[1]:
                    pushed += os.write(master, b"\x55" * 1024)
                if select.select([master], [], [], 0.01)[0]:
                    received += os.read(master, 4096)
            self.assertEqual((pushed, drain.bytes), (65536, 65536))
            self.assertGreaterEqual(received.count(b"\xfd\x3b"), 3)     # 0x3b = 59-byte payload
            self.assertIsNone(emu.stats()["error"])
        finally:
            emu.stop()
            drain.stop()
            ser.close()
            os.close(master)
            os.close(slave)


@unittest.skipIf(QtWidgets is None, "PySide6 or pyserial not installed")
class WindowTest(unittest.TestCase):
    """The real window, off screen, sending into a pseudo terminal."""

    def test_start_change_settings_stop(self):
        """Start on a pty, see frames arrive, switch to float with sysid 69, stop."""
        import pvt_emulator_gui as gui
        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        master, slave = os.openpty()
        tty.setraw(master)
        window = gui.MainWindow()
        try:
            window.port.setCurrentText(os.ttyname(slave))
            window.toggle()
            self.assertTrue(window.emu.running)

            def read_for(seconds: float) -> bytes:
                """Bytes written to the pty while the event loop runs."""
                data, end = b"", time.monotonic() + seconds
                while time.monotonic() < end:
                    app.processEvents()
                    if select.select([master], [], [], 0.02)[0]:
                        data += os.read(master, 4096)
                return data

            first = read_for(0.4)
            self.assertGreaterEqual(first.count(b"\xfd"), 4)
            window.mode.setCurrentIndex(window.mode.findData("float"))
            window.sysid.setValue(69)
            data = read_for(0.3)
            last = decode(split_frames(data[data.index(b"\xfd"):])[-1])
            self.assertEqual((last["fix"], last["h_acc"], last["sysid"]), (5, 140, 69))
            window.mode.setCurrentIndex(window.mode.findData("lossy"))
            self.assertEqual(window.delivery.value(), 60)
            window.refresh()
            self.assertIn("RTK fixed", window.values["fix"].text())
            window.toggle()
            self.assertFalse(window.emu.running)
        finally:
            window.close()
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
