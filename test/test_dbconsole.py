"""Test tools/dbconsole.py against simulated DroneBridge units on a virtual serial port (no hardware needed).

The simulated units follow the firmware rules in main/db_mavlink_msgs.c: a unit adopts the system id of a
flight-controller heartbeat that arrives on its own serial port, answers PARAM_REQUEST_LIST/READ and PARAM_SET when the
target matches its id (or 0) and component 68, sends values bytewise in the float field and stays silent when a value is
out of range. A second "far" unit sees every request as if it came over the radio: it never adopts heartbeats and keeps
id 1, so it must never answer or change once the tool has claimed its own id.

Run: python -m unittest discover -s test -p test_dbconsole.py -v   (needs pyserial and pymavlink)
"""
import io
import os
import struct
import sys
import threading
import time
import tty
import unittest
from contextlib import redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import dbconsole  # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

PIN_MAX = 30


class FakeUnit:
    """One simulated DroneBridge unit with the firmware's parameter rules."""

    def __init__(self, mode: int, local: bool):
        """mode is esp32_mode; local units take part in the serial heartbeat rule, far units do not."""
        self.local = local
        self.sysid = 1
        self.values = {p[1]: 0 for p in dbconsole.PARAMS}
        self.values.update({"SYS_ESP32_MODE": mode, "SERIAL_BAUD": 115200, "SERIAL_TX_PIN": 19, "SERIAL_RX_PIN": 20,
                            "SERIAL_TEL_PROTO": 4, "SERIAL_T_OUT_MS": 20, "SERIAL_PACK_SIZE": 576,
                            "WIFI_AP_CHANNEL": 6, "RTCM_BAUD": 115200, "MGMT_BAUD": 115200, "SERIAL_LTM_PACK": 2})
        self.mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=68)
        self.sets = 0

    def for_me(self, target_system: int, target_component: int) -> bool:
        """fmav_msg_is_for_me(): broadcast (0) or our id, for system and component."""
        return target_system in (0, self.sysid) and target_component in (0, 68)

    def value_msg(self, name: str, index: int):
        """PARAM_VALUE with the value stored bit for bit in the float field."""
        p = dbconsole.BY_MAV[name]
        as_float = struct.unpack("<f", dbconsole.value_to_wire(p[2], self.values[name]))[0]
        self.mav.srcSystem = self.sysid
        return mavlink.MAVLink_param_value_message(name.encode(), as_float, dbconsole.MAV_TYPE_OF[p[2]],
                                                   len(dbconsole.PARAMS), index)

    def handle(self, msg) -> list:
        """React to one message like handle_mavlink_message() does; returns the messages to send back."""
        t = msg.get_type()
        if t == "HEARTBEAT":
            if self.local and msg.autopilot != mavlink.MAV_AUTOPILOT_INVALID and msg.get_srcComponent() == 1:
                self.sysid = msg.get_srcSystem()
            return []
        if t == "PARAM_REQUEST_LIST" and self.for_me(msg.target_system, msg.target_component):
            return [self.value_msg(p[1], i) for i, p in enumerate(dbconsole.PARAMS)]
        if t == "PARAM_REQUEST_READ" and self.for_me(msg.target_system, msg.target_component):
            name = msg.param_id
            return [self.value_msg(name, 0)] if name in self.values else []
        if t == "PARAM_SET" and self.for_me(msg.target_system, msg.target_component):
            p = dbconsole.BY_MAV.get(msg.param_id)
            if not p:
                return []
            raw = struct.pack("<f", msg.param_value)
            value = struct.unpack({"u8": "<Bxxx", "u16": "<Hxx", "i32": "<i"}[p[2]], raw)[0]
            high = PIN_MAX if "PIN" in p[1] else p[4]
            if not p[3] <= value <= high:
                return []           # db_write_mavlink_parameter() fails: no answer
            self.values[p[1]] = value
            self.sets += 1
            return [self.value_msg(p[1], 0)]
        return []


class FakeLink(threading.Thread):
    """Serves a local and a far unit on the master side of a pseudo terminal, plus background traffic."""

    def __init__(self, master: int):
        """master is the pty master file descriptor."""
        super().__init__(daemon=True)
        self.master = master
        self.local = FakeUnit(4, local=True)
        self.far = FakeUnit(5, local=False)
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.stop = threading.Event()
        self.traffic = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)

    def send(self, unit: FakeUnit, msgs: list, delay: float = 0.0) -> None:
        """Write messages from a unit; the far unit answers later, as over the radio."""
        if delay:
            time.sleep(delay)
        for m in msgs:
            data = m.pack(unit.mav)
            while data:         # the pty buffer is small: wait for the reader instead of failing
                try:
                    data = data[os.write(self.master, data):]
                except BlockingIOError:
                    time.sleep(0.002)

    def put(self, data: bytes) -> None:
        """Write to the pty; drop the data when nobody reads it and the buffer is full."""
        try:
            os.write(self.master, data)
        except BlockingIOError:
            pass

    def background(self) -> None:
        """Typical traffic: an INAV heartbeat, RTCM corrections, an ADUM_GPS_PVT frame and a few noise bytes."""
        self.put(mavlink.MAVLink_heartbeat_message(1, 3, 0, 0, 3, 3).pack(self.traffic))
        rtcm = mavlink.MAVLink(None, srcSystem=67, srcComponent=68)
        self.put(mavlink.MAVLink_gps_rtcm_data_message(0, 25, bytes(range(25)) + bytes(155)).pack(rtcm))
        payload = struct.pack("<QiiiiiiiiIIIHBBB", 123, 465192818, 161476774, 202295, 243825, 0, 0, 0, 0, 14,
                              11, 50, 117, 3, 26, 0)
        header = bytes([0xFD, len(payload), 0, 0, 0, 11, 1]) + struct.pack("<I", 13000)[:3]
        crc = dbconsole.x25_crc(header[1:] + payload + bytes([116]))
        self.put(header + payload + struct.pack("<H", crc))
        self.put(b"\xfd\x05garbage")

    def run(self) -> None:
        """Answer requests and send background traffic until stopped."""
        last = 0.0
        while not self.stop.is_set():
            if time.monotonic() - last > 0.2:
                self.background()
                last = time.monotonic()
            try:
                data = os.read(self.master, 1024)
            except BlockingIOError:
                time.sleep(0.01)
                continue
            except OSError:
                return
            for msg in self.parser.parse_buffer(data) or []:
                if msg.get_type() == "BAD_DATA":
                    continue
                self.send(self.local, self.local.handle(msg))
                far = self.far.handle(msg)       # the same request also goes over the radio
                if far:
                    threading.Thread(target=self.send, args=(self.far, far, 0.03), daemon=True).start()


class ConsoleTest(unittest.TestCase):
    """End-to-end: tool on the slave side, simulated units on the master side."""

    def setUp(self):
        """Create the virtual serial port and start the simulated units."""
        self.master, slave = os.openpty()
        tty.setraw(slave)       # no echo: otherwise the fake would read its own traffic back until pyserial opens
        os.set_blocking(self.master, False)
        self.fake = FakeLink(self.master)
        self.fake.start()
        self.link = dbconsole.Link(os.ttyname(slave), 115200, 77)
        self.slave = slave

    def tearDown(self):
        """Stop everything."""
        self.link.close()
        self.fake.stop.set()
        self.fake.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)

    def test_claim_isolates_far_unit(self):
        """After the claim only the connected unit answers, and a change never reaches the far unit."""
        found = self.link.list_params()
        self.assertEqual(self.fake.local.sysid, 77)
        self.assertEqual(self.fake.far.sysid, 1)
        self.assertEqual(len(found), len(dbconsole.PARAMS))
        self.assertEqual(found["SYS_ESP32_MODE"][0], 4)      # the local AIR, never the far GND (5)
        self.assertEqual(found["SERIAL_BAUD"][0], 115200)
        param = dbconsole.find_param("serial_timeout")
        self.assertEqual(self.link.set_param(param, 10), 10)
        self.assertEqual(self.fake.local.values["SERIAL_T_OUT_MS"], 10)
        self.assertEqual(self.fake.far.values["SERIAL_T_OUT_MS"], 20)
        self.assertEqual(self.fake.far.sets, 0)

    def test_rejected_value_and_names(self):
        """A value the unit refuses gets no answer; web and MAVLink names both work."""
        self.assertIsNone(self.link.set_param(dbconsole.find_param("gpio_tx"), PIN_MAX + 1))
        self.assertEqual(self.link.get_param(dbconsole.find_param("SERIAL_TX_PIN")[1])[0], 19)
        self.assertEqual(self.link.get_param("SERIAL_BAUD")[0], 115200)
        with self.assertRaises(dbconsole.ConsoleError):
            dbconsole.do_set(self.link, "serial_timeout", "0", assume_yes=True)
        with self.assertRaises(dbconsole.ConsoleError):
            dbconsole.do_set(self.link, "no_such_setting", "1", assume_yes=True)
        with redirect_stdout(io.StringIO()) as out:
            dbconsole.do_set(self.link, "SERIAL_T_OUT_MS", "15", assume_yes=True)
        self.assertIn("serial_timeout = 15 (was 20)", out.getvalue())

    def test_monitor_table(self):
        """Traffic is counted per message and sender, custom ADUM_GPS_PVT is decoded, noise is counted."""
        time.sleep(1.2)
        table = self.link.table()
        self.assertIn("ADUM_GPS_PVT", table)
        self.assertIn("fix 3 sats 26 hAcc 0.014 m", table)
        self.assertIn("GPS_RTCM_DATA", table)
        self.assertIn("67/68", table)
        self.assertIn("HEARTBEAT", table)
        self.assertGreater(self.link.splitter.noise_bytes, 0)


class UnitTests(unittest.TestCase):
    """Pure helpers."""

    def test_wire_values(self):
        """Values survive the bytewise float encoding in both directions."""
        for kind, value, mav_type in (("u8", 200, 1), ("u16", 65535, 3), ("i32", 115200, 6), ("i32", 5000000, 6)):
            raw = dbconsole.value_to_wire(kind, value)
            self.assertEqual(struct.pack("<f", struct.unpack("<f", raw)[0]), raw)
            self.assertEqual(dbconsole.value_from_wire(raw, mav_type), value)

    def test_splitter_resync(self):
        """A false start byte and a frame with a broken CRC never hide the next good frame."""
        mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
        good = mavlink.MAVLink_heartbeat_message(1, 3, 0, 0, 3, 3).pack(mav)
        broken = bytearray(good)
        broken[-1] ^= 0xFF
        extra = {m: c.crc_extra for m, c in mavlink.mavlink_map.items()}
        splitter = dbconsole.FrameSplitter(extra)
        frames = []
        for chunk in (b"\xfd", bytes(broken), b"xx", good[:5], good[5:]):
            frames += splitter.feed(chunk)
        self.assertEqual([f for f, _, ok in frames if ok], [good])
        self.assertEqual(splitter.crc_errors, 1)
        # Noise that looks like the start of a frame with an unknown id must not swallow the good frame after it.
        fake_start = bytes([0xFD, 3, 0, 0, 0, 9, 9, 0x99, 0x99, 0x99, 1, 2, 3, 4, 5])
        splitter = dbconsole.FrameSplitter(extra)
        frames = splitter.feed(fake_start + good[:-3]) + splitter.feed(good[-3:])
        self.assertEqual([f for f, _, ok in frames if ok], [good])

    def test_far_unit_answers_without_claim(self):
        """Control for the isolation test: with the far unit's id (1) both units take the change."""
        master, slave = os.openpty()
        tty.setraw(slave)
        os.set_blocking(master, False)
        fake = FakeLink(master)
        fake.start()
        link = dbconsole.Link(os.ttyname(slave), 115200, 1)
        try:
            link.set_param(dbconsole.find_param("serial_timeout"), 33)
            time.sleep(0.3)
            self.assertEqual(fake.local.values["SERIAL_T_OUT_MS"], 33)
            self.assertEqual(fake.far.values["SERIAL_T_OUT_MS"], 33)
        finally:
            link.close()
            fake.stop.set()
            fake.join(timeout=1)
            os.close(master)
            os.close(slave)

    def test_parse_int(self):
        """Decimal, hex and on/off."""
        self.assertEqual(dbconsole.parse_int("0x10"), 16)
        self.assertEqual(dbconsole.parse_int("on"), 1)
        with self.assertRaises(dbconsole.ConsoleError):
            dbconsole.parse_int("ten")


if __name__ == "__main__":
    unittest.main()
