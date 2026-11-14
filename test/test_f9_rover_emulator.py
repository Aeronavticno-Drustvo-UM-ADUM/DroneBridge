"""Regression tests for the F9 rover emulator's UBX, RTCM, and TCP behavior."""

from __future__ import annotations

import datetime
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time
import unittest

REPO = Path(__file__).resolve().parents[1]
CLI = REPO / "test" / "f9_rover_emulator.py"
sys.path.insert(0, str(REPO / "test"))

from f9_rover_protocol import F9Rover, UbxParser, crc24q, ubx_frame
from f9_rover_emulator import OutboundQueue


def decode_one(packet: bytes) -> tuple[int, int, bytes]:
    """Decode exactly one checksum-valid UBX frame from a packet."""
    parser = UbxParser()
    frames = parser.feed(packet)
    if len(frames) != 1 or parser.buffer:
        raise AssertionError(f"expected one complete UBX frame, got {len(frames)}")
    return frames[0]


def make_rtcm_frame(payload: bytes) -> bytes:
    """Wrap payload bytes in an RTCM3 frame with its CRC-24Q checksum."""
    if len(payload) > 1023:
        raise ValueError("RTCM payload exceeds the protocol limit")
    body = bytes((0xD3, (len(payload) >> 8) & 3, len(payload) & 0xFF)) + payload
    return body + crc24q(body).to_bytes(3, "big")


def pvt(rover: F9Rover, now: float, utc: datetime.datetime | None = None) -> bytes:
    """Return the NAV-PVT payload emitted by the rover at a fixed monotonic time."""
    replies = rover.poll(now, utc)
    frames = [decode_one(reply) for reply in replies]
    for msg_class, msg_id, payload in frames:
        if (msg_class, msg_id) == (0x01, 0x07):
            return payload
    raise AssertionError("NAV-PVT was not emitted")


def gps_i_tow_ms(utc: datetime.datetime) -> int:
    """Convert a UTC epoch to modulo-week GPS iTOW milliseconds using the current 18-second offset."""
    gps_epoch = datetime.datetime(1980, 1, 6, tzinfo=datetime.timezone.utc)
    seconds = (utc.astimezone(datetime.timezone.utc) - gps_epoch).total_seconds() + 18
    return int((seconds % 604_800) * 1000)


class F9RoverProtocolTests(unittest.TestCase):
    """Check UBX message contents, receiver configuration, and correction state."""

    def test_unsupported_configuration_rates_are_nacked(self) -> None:
        """Unsupported rates and persistent layers are rejected without changing emulator state."""
        rover = F9Rover()
        for command in (
            ubx_frame(0x06, 0x08, struct.pack("<HHH", 1, 1, 1)),
            ubx_frame(0x06, 0x8A, b"\0\1\0\0" + struct.pack("<IH", 0x30210001, 1)),
            ubx_frame(0x06, 0x8A, b"\0\3\0\0" + struct.pack("<IH", 0x30210001, 100)),
        ):
            reply = rover.feed_inav(command, 1.0)
            self.assertEqual(decode_one(reply[0])[0:2], (0x05, 0x00))
            self.assertEqual(rover.rate_hz, 10.0)
        with self.assertRaises(ValueError):
            F9Rover(rate_hz=1e-300)

    def test_partial_writes_preserve_packet_order_and_detect_stalls(self) -> None:
        """A throttled transport cannot truncate or duplicate UBX prefixes or queue unbounded data."""
        class ThrottledStream:
            """Accept a small prefix per call, with a deliberate initial pause."""

            def __init__(self):
                """Initialize the simulated transport output and pause flag."""
                self.output = bytearray()
                self.paused = True

            def write(self, data):
                """Return a partial count or zero as a nonblocking serial driver does."""
                if self.paused:
                    self.paused = False
                    return 0
                self.output.extend(data[:3])
                return min(3, len(data))

        packets = [ubx_frame(0x0A, 0x04), ubx_frame(0x05, 0x01, b"\6\10")]
        queue = OutboundQueue(max_bytes=64, timeout_s=1.0)
        stream = ThrottledStream()
        queue.append_many(packets, 1.0)
        queue.flush(stream, 1.1)
        queue.flush(stream, 1.2)
        self.assertEqual(bytes(stream.output), b"".join(packets))
        self.assertEqual(queue.queued_bytes, 0)
        queue.append_many(packets, 2.0)
        with self.assertRaises(RuntimeError):
            queue.flush(stream, 3.1)
        with self.assertRaises(RuntimeError):
            OutboundQueue(max_bytes=1).append_many(packets, 1.0)

    def test_nav_pvt_encodes_position_motion_and_utc(self) -> None:
        """NAV-PVT carries MSL height, ellipsoid height, NED velocity, and course in UBX units."""
        rover = F9Rover(lat_deg=46.1234567, lon_deg=14.7654321, alt_msl_m=312.5,
                        north_mps=3.0, east_mps=4.0, down_mps=-1.25,
                        geoid_separation_m=47.0, satellites=21)
        utc = datetime.datetime(2026, 11, 14, 12, 34, 56, 789000,
                                tzinfo=datetime.timezone.utc)
        payload = pvt(rover, 123.456, utc)
        self.assertEqual(len(payload), 92)
        self.assertEqual(struct.unpack_from("<I", payload, 0)[0], gps_i_tow_ms(utc))
        self.assertEqual(struct.unpack_from("<HBBBBB", payload, 4), (2026, 11, 14, 12, 34, 56))
        self.assertEqual(payload[11] & 0x07, 0x07)
        self.assertEqual(payload[20], 3)
        self.assertEqual(payload[23], 21)
        self.assertEqual(struct.unpack_from("<i", payload, 24)[0], 147654321)
        self.assertEqual(struct.unpack_from("<i", payload, 28)[0], 461234567)
        self.assertEqual(struct.unpack_from("<i", payload, 32)[0], 359500)
        self.assertEqual(struct.unpack_from("<i", payload, 36)[0], 312500)
        self.assertEqual(struct.unpack_from("<iii", payload, 48), (3000, 4000, -1250))
        self.assertEqual(struct.unpack_from("<i", payload, 60)[0], 5000)
        self.assertEqual(struct.unpack_from("<i", payload, 64)[0], round(math.degrees(math.atan2(4, 3)) * 1e5))

    def test_poll_emits_at_rate_without_catching_up_in_bursts(self) -> None:
        """Polling emits at most one interval's messages and does not replay missed slots."""
        rover = F9Rover(rate_hz=10)
        first = rover.poll(1.0)
        self.assertTrue(first)
        self.assertEqual(rover.poll(1.01), [])
        self.assertTrue(rover.poll(1.1))
        self.assertTrue(rover.poll(5.0))
        self.assertEqual(rover.poll(5.001), [])

    def test_nav_pvt_utc_progresses_between_epochs(self) -> None:
        """Caller-supplied UTC epochs advance alongside iTOW without host-clock dependence."""
        rover = F9Rover(rate_hz=1.0)
        first_utc = datetime.datetime(2026, 11, 14, 23, 59, 59,
                                      tzinfo=datetime.timezone.utc)
        first = pvt(rover, 10.0, first_utc)
        second = pvt(rover, 11.0, first_utc + datetime.timedelta(seconds=1))
        self.assertEqual(struct.unpack_from("<I", second, 0)[0] - struct.unpack_from("<I", first, 0)[0], 1000)
        self.assertEqual(struct.unpack_from("<I", first, 0)[0], gps_i_tow_ms(first_utc))
        self.assertEqual(struct.unpack_from("<I", second, 0)[0], gps_i_tow_ms(first_utc + datetime.timedelta(seconds=1)))
        self.assertEqual(struct.unpack_from("<HBBBBB", first, 4)[:6], (2026, 11, 14, 23, 59, 59))
        self.assertEqual(struct.unpack_from("<HBBBBB", second, 4)[:6], (2026, 11, 15, 0, 0, 0))

    def test_position_advances_with_north_east_velocity(self) -> None:
        """Configured horizontal velocity advances reported latitude and longitude over time."""
        rover = F9Rover(lat_deg=46.0, lon_deg=14.0, north_mps=10.0, east_mps=5.0,
                        rate_hz=1.0)
        first = pvt(rover, 0.0)
        second = pvt(rover, 10.0)
        first_lon, first_lat = struct.unpack_from("<ii", first, 24)
        second_lon, second_lat = struct.unpack_from("<ii", second, 24)
        self.assertGreater(second_lat, first_lat)
        self.assertGreater(second_lon, first_lon)
        self.assertAlmostEqual((second_lat - first_lat) / 1e7, 100.0 / 111_320.0, places=6)

    def test_down_velocity_changes_reported_altitude(self) -> None:
        """Positive NED down velocity lowers both ellipsoid and mean-sea-level height over time."""
        rover = F9Rover(alt_msl_m=300.0, geoid_separation_m=45.0, down_mps=2.0,
                        rate_hz=1.0)
        first = pvt(rover, 0.0)
        second = pvt(rover, 4.0)
        self.assertEqual(struct.unpack_from("<i", second, 32)[0] -
                         struct.unpack_from("<i", first, 32)[0], -8000)
        self.assertEqual(struct.unpack_from("<i", second, 36)[0] -
                         struct.unpack_from("<i", first, 36)[0], -8000)

    def test_fix_flags_distinguish_3d_float_fixed_and_nofix(self) -> None:
        """Carrier solution lives in flags bits 6-7 while fixType remains 3D for RTK."""
        for mode, expected_carrier, expected_type in (
            ("3d", 0, 3), ("float", 1, 3), ("fixed", 2, 3), ("nofix", 0, 0)
        ):
            with self.subTest(mode=mode):
                payload = pvt(F9Rover(fix_mode=mode), 1.0)
                self.assertEqual(payload[20], expected_type)
                self.assertEqual((payload[21] >> 6) & 3, expected_carrier)
                if mode == "nofix":
                    self.assertEqual(payload[21] & 1, 0)
                    self.assertEqual(payload[23], 0)
                else:
                    self.assertEqual(payload[21] & 1, 1)

    def test_auto_fix_transitions_on_valid_rtcm_and_outage(self) -> None:
        """Valid RTCM promotes auto mode from 3D to float then fixed, and outage resets it."""
        rover = F9Rover(fix_mode="auto", correction_timeout_s=3.0, fixed_delay_s=2.0)
        frame = make_rtcm_frame(b"\x3e\xd0\x01\x02")
        self.assertEqual((pvt(rover, 0.0)[21] >> 6) & 3, 0)
        rover.feed_rtcm(frame, 1.0)
        self.assertEqual((pvt(rover, 1.0)[21] >> 6) & 3, 1)
        rover.feed_rtcm(frame, 2.0)
        self.assertEqual((pvt(rover, 3.0)[21] >> 6) & 3, 2)
        self.assertEqual((pvt(rover, 5.01)[21] >> 6) & 3, 0)
        rover.feed_rtcm(frame, 5.1)
        self.assertEqual((pvt(rover, 5.2)[21] >> 6) & 3, 1)
        self.assertEqual(rover.stats["rtcm_valid"], 3)

    def test_rtcm_crc_and_fragmented_input_are_checked(self) -> None:
        """The RTCM stream parser counts only valid frames and recovers after a bad CRC."""
        rover = F9Rover(fix_mode="auto")
        frame = make_rtcm_frame(b"\x00\x64\x01\x02")
        corrupt = frame[:-1] + bytes((frame[-1] ^ 0x80,))
        rover.feed_rtcm(b"noise" + corrupt[:5], 1.0)
        rover.feed_rtcm(corrupt[5:] + frame[:2], 1.1)
        rover.feed_rtcm(frame[2:], 1.2)
        self.assertEqual(rover.stats["rtcm_valid"], 1)
        self.assertGreaterEqual(rover.stats["rtcm_bad_crc"], 1)

    def test_monver_and_gnss_poll_responses(self) -> None:
        """MON-VER and MON-GNSS polls return plausible F9P identification payloads."""
        rover = F9Rover()
        replies = rover.feed_inav(ubx_frame(0x0A, 0x04) + ubx_frame(0x0A, 0x28), 10.0)
        frames = [decode_one(reply) for reply in replies]
        self.assertEqual([(cls, msg_id) for cls, msg_id, _ in frames], [(0x0A, 0x04), (0x0A, 0x28)])
        self.assertIn(b"HPG 1.32", frames[0][2])
        self.assertIn(b"PROTVER=27.12", frames[0][2])
        self.assertEqual(len(frames[0][2]), 40 + 4 * 30)

    def test_valset_widths_measurement_rate_and_message_outputs(self) -> None:
        """VALSET decodes one- and two-byte key types and applies UART message rates."""
        rover = F9Rover()
        # RAM layer, reserved bytes, NAV-PVT output rate, then 16-bit measurement interval.
        payload = bytes((0, 1, 0, 0)) + struct.pack("<IB", 0x20910007, 0)
        payload += struct.pack("<IH", 0x30210001, 50)
        reply = rover.feed_inav(ubx_frame(0x06, 0x8A, payload), 1.0)
        cls, msg_id, ack = decode_one(reply[0])
        self.assertEqual((cls, msg_id, ack), (0x05, 0x01, b"\x06\x8a"))
        self.assertEqual(rover.rate_hz, 20.0)
        output = [decode_one(packet) for packet in rover.poll(1.0)]
        self.assertNotIn((0x01, 0x07), [(cls, msg_id) for cls, msg_id, _ in output])
        self.assertEqual(rover.poll(1.01), [])
        self.assertEqual(rover.stats["config_accepted"], 1)

    def test_config_ack_ids_and_legacy_cfg_requests(self) -> None:
        """ACK and NAK payloads quote the received class/id for VALSET and legacy CFG commands."""
        rover = F9Rover()
        for msg_id, payload, accepted in (
            (0x08, struct.pack("<HHH", 100, 1, 1), True),
            (0x01, bytes((0x01, 0x07, 1)), True),
            (0x01, bytes((0x02, 0x07, 1)), False),
        ):
            replies = rover.feed_inav(ubx_frame(0x06, msg_id, payload), 1.0)
            cls, ack_id, ack = decode_one(replies[0])
            self.assertEqual((cls, ack_id, ack), (0x05, 0x01 if accepted else 0x00,
                                                   bytes((0x06, msg_id))))

    def test_cfg_rate_accounts_for_navigation_rate_multiplier(self) -> None:
        """UBX CFG-RATE measurement rate includes the navigation cycle multiplier."""
        rover = F9Rover(rate_hz=10.0)
        reply = rover.feed_inav(ubx_frame(0x06, 0x08, struct.pack("<HHH", 100, 2, 1)), 1.0)
        self.assertEqual(decode_one(reply[0]), (0x05, 0x01, b"\x06\x08"))
        self.assertEqual(rover.rate_hz, 5.0)

    def test_malformed_valset_is_atomic_and_rejected(self) -> None:
        """A malformed VALSET cannot partially alter message outputs or measurement rate."""
        rover = F9Rover(rate_hz=10.0)
        before = (rover.rate_hz, rover.poll(1.0))
        malformed = bytes((0, 1, 0, 0)) + struct.pack("<IB", 0x20910007, 0)
        malformed += struct.pack("<I", 0xDEADBEEF)
        reply = rover.feed_inav(ubx_frame(0x06, 0x8A, malformed), 2.0)
        self.assertEqual(decode_one(reply[0]), (0x05, 0x00, b"\x06\x8a"))
        self.assertEqual(rover.rate_hz, before[0])
        self.assertTrue(rover.poll(2.0))
        self.assertEqual(rover.stats["config_rejected"], 1)

    def test_zero_measurement_rate_is_nacked_without_state_change(self) -> None:
        """Legacy CFG-RATE and VALSET reject a zero measurement interval without mutation."""
        rover = F9Rover(rate_hz=10.0)
        commands = (
            (0x08, struct.pack("<HHH", 0, 1, 1)),
            (0x8A, bytes((0, 1, 0, 0)) + struct.pack("<IH", 0x30210001, 0)),
        )
        for msg_id, payload in commands:
            with self.subTest(msg_id=msg_id):
                reply = rover.feed_inav(ubx_frame(0x06, msg_id, payload), 1.0)
                self.assertEqual(decode_one(reply[0]), (0x05, 0x00, bytes((0x06, msg_id))))
                self.assertEqual(rover.rate_hz, 10.0)
        self.assertEqual(rover.stats["config_rejected"], 2)

    def test_ubx_fragmentation_checksum_recovery_and_buffer_bound(self) -> None:
        """UBX parsing tolerates split frames, rejects bad checksums, and caps retained data."""
        parser = UbxParser(max_payload=64)
        expected = ubx_frame(0x0A, 0x04, b"ver")
        self.assertEqual(parser.feed(expected[:3]), [])
        self.assertEqual(parser.feed(expected[3:]), [(0x0A, 0x04, b"ver")])
        bad = bytearray(expected)
        bad[-1] ^= 1
        recovered = ubx_frame(0x01, 0x07, b"")
        self.assertEqual(parser.feed(bytes(bad) + recovered), [(0x01, 0x07, b"")])
        self.assertGreaterEqual(parser.bad_crc, 1)
        self.assertEqual(parser.feed(b"x" * 100_000), [])
        self.assertLessEqual(len(parser.buffer), parser.max_payload + 8)

    def test_constructor_rejects_nonfinite_and_out_of_range_inputs(self) -> None:
        """Invalid coordinates, timing values, modes, and satellite counts fail immediately."""
        for kwargs in (
            {"lat_deg": 91}, {"lon_deg": -181}, {"rate_hz": 0},
            {"rate_hz": float("nan")}, {"north_mps": float("inf")},
            {"correction_timeout_s": 0}, {"fixed_delay_s": -1},
            {"satellites": 65}, {"fix_mode": "rtk"},
            {"alt_msl_m": 3_000_000}, {"north_mps": 3_000_000},
            {"east_mps": -3_000_000}, {"down_mps": 3_000_000},
            {"north_mps": 1_600_000, "east_mps": 1_600_000},
            {"rate_hz": 41},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                F9Rover(**kwargs)


class F9RoverTcpTests(unittest.TestCase):
    """Exercise the command-line emulator against a local fake INAV TCP endpoint."""

    def test_cli_tcp_sends_startup_poll_replies_and_periodic_pvt(self) -> None:
        """A loopback TCP INAV peer receives MON-VER config ACK and streamed NAV-PVT."""
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            server.bind(("127.0.0.1", 0))
        except PermissionError as exc:
            server.close()
            self.skipTest(f"sandbox disallows loopback TCP: {exc}")
        server.listen(1)
        server.settimeout(3.0)
        host, port = server.getsockname()
        output: list[bytes] = []
        errors: list[BaseException] = []

        def receive() -> None:
            """Accept the emulator TCP connection and collect a bounded response stream."""
            try:
                conn, _ = server.accept()
                with conn:
                    conn.settimeout(0.2)
                    # Emulate INAV's startup MON-VER poll and legacy CFG-RATE request.
                    conn.sendall(ubx_frame(0x0A, 0x04) +
                                 ubx_frame(0x06, 0x08, struct.pack("<HHH", 100, 1, 1)))
                    until = time.monotonic() + 2.0
                    while time.monotonic() < until:
                        try:
                            chunk = conn.recv(4096)
                        except socket.timeout:
                            continue
                        if not chunk:
                            break
                        output.append(chunk)
            except BaseException as exc:
                errors.append(exc)

        worker = threading.Thread(target=receive, daemon=True)
        worker.start()
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        process = subprocess.Popen(
            [sys.executable, str(CLI), "--inav-tcp", f"{host}:{port}",
             "--duration", "1.5", "--rate-hz", "10"],
            cwd=REPO, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        )
        try:
            worker.join(timeout=4.0)
            if worker.is_alive():
                self.fail("fake INAV server timed out waiting for emulator output")
            self.assertFalse(errors, errors)
            process.wait(timeout=3.0)
            self.assertEqual(process.returncode, 0, process.stderr.read().decode(errors="replace"))
            parser = UbxParser()
            frames = parser.feed(b"".join(output))
            identifiers = [(cls, msg_id) for cls, msg_id, _ in frames]
            self.assertIn((0x0A, 0x04), identifiers)
            self.assertIn((0x01, 0x07), identifiers)
            self.assertIn((0x05, 0x01), identifiers)
            self.assertIn((0x05, 0x01, b"\x06\x08"), frames)
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=2.0)
            if process.stderr is not None:
                process.stderr.close()
            server.close()


if __name__ == "__main__":
    unittest.main()
