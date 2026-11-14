#!/usr/bin/env python3
"""Compare raw RTCM delivery through manually selected legacy and v2 modes.

Hardware path: PC serial TX -> GND unit in protocol 6 -> ESP-NOW -> AIR unit
in MAVLink mode -> raw RTCM UART TX -> USB-UART RX on this PC. Frames are
CRC-valid RTCM3 containers with synthetic, test-only type 1074 payloads; they
are not GNSS corrections and must not be used for navigation.
"""

import argparse
import csv
import json
import math
import statistics
import sys
import threading
import time

try:
    import serial
except ImportError:
    serial = None

CRC24Q_POLY = 0x1864CFB
MAX_PAYLOAD = 1023
MARKER = b"DBV2"


def crc24q(data: bytes) -> int:
    """Calculate the RTCM3 CRC-24Q checksum for a byte string."""
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= CRC24Q_POLY
    return crc & 0xFFFFFF


def make_frame(sequence: int, payload_length: int) -> bytes:
    """Build a unique CRC-valid RTCM3 type 1074 frame with synthetic payload."""
    if not 10 <= payload_length <= MAX_PAYLOAD:
        raise ValueError("payload length must be between 10 and 1023 bytes")
    payload = bytearray(payload_length)
    payload[0:2] = (1074 << 4).to_bytes(2, "big")
    payload[2:6] = MARKER
    payload[6:10] = sequence.to_bytes(4, "big")
    for offset in range(10, payload_length):
        payload[offset] = (sequence * 31 + offset * 17) & 0xFF
    header = bytes((0xD3, (payload_length >> 8) & 0x03, payload_length & 0xFF))
    body = header + payload
    return body + crc24q(body).to_bytes(3, "big")


def parse_frames(buffer: bytearray) -> tuple[list[bytes], int]:
    """Extract complete RTCM3 frames and count CRC failures from a mutable buffer."""
    frames = []
    bad_crc = 0
    while True:
        start = buffer.find(0xD3)
        if start < 0:
            buffer.clear()
            break
        if start:
            del buffer[:start]
        if len(buffer) < 3:
            break
        if buffer[1] & 0xFC:
            del buffer[0]
            continue
        payload_length = ((buffer[1] & 0x03) << 8) | buffer[2]
        total = payload_length + 6
        if len(buffer) < total:
            break
        candidate = bytes(buffer[:total])
        expected = int.from_bytes(candidate[-3:], "big")
        if crc24q(candidate[:-3]) == expected:
            frames.append(candidate)
            del buffer[:total]
        else:
            bad_crc += 1
            del buffer[0]
    return frames, bad_crc


def self_test() -> None:
    """Check framing, CRC verification, parsing, and RTCM maximum frame size."""
    for size in (10, 180, 900, MAX_PAYLOAD):
        original = make_frame(size, size)
        assert int.from_bytes(original[3:5], "big") >> 4 == 1074
        buffer = bytearray(b"noise" + original[:5])
        parsed, errors = parse_frames(buffer)
        assert not parsed and errors == 0
        buffer.extend(original[5:])
        parsed, errors = parse_frames(buffer)
        assert parsed == [original] and errors == 0
        assert len(original) == size + 6
    damaged = bytearray(make_frame(1, 32))
    damaged[-1] ^= 1
    parsed, errors = parse_frames(damaged)
    assert not parsed and errors == 1


class BenchLedger:
    """Store bounded per-sequence send and receive observations for one run."""

    def __init__(self, count: int):
        """Initialize bounded run state for the requested frame count."""
        self.sent = {}
        self.received = {}
        self.corrupt = 0
        self.unknown = 0
        self.duplicates = 0
        self.valid_rx_times = []
        self.lock = threading.Lock()

    def add_received(self, frame: bytes, received_at: float) -> None:
        """Match one CRC-valid received frame and update delivery statistics."""
        payload = frame[3:-3]
        if len(payload) < 10 or payload[2:6] != MARKER:
            return
        sequence = int.from_bytes(payload[6:10], "big")
        with self.lock:
            sent = self.sent.get(sequence)
            if sent is None:
                self.unknown += 1
            elif sequence in self.received:
                self.duplicates += 1
            elif sent[0] == frame:
                self.valid_rx_times.append(received_at)
                self.received[sequence] = received_at
            else:
                self.corrupt += 1


class AirReader(threading.Thread):
    """Read and parse raw RTCM3 bytes from the AIR output adapter."""

    def __init__(self, port: str, baud: int, ledger: BenchLedger):
        """Create the serial receiver thread and its parser state."""
        super().__init__(daemon=True)
        self.connection = serial.Serial(port, baudrate=baud, timeout=0.1)
        self.ledger = ledger
        self.stopping = threading.Event()
        self.buffer = bytearray()
        self.bytes_received = 0
        self.error = None

    def run(self) -> None:
        """Continuously read bytes, validate complete frames, and record arrivals."""
        try:
            while not self.stopping.is_set():
                incoming = self.connection.read(min(4096, max(1, self.connection.in_waiting)))
                if not incoming:
                    continue
                self.bytes_received += len(incoming)
                self.buffer.extend(incoming)
                frames, errors = parse_frames(self.buffer)
                now = time.monotonic()
                with self.ledger.lock:
                    self.ledger.corrupt += errors
                for frame in frames:
                    self.ledger.add_received(frame, now)
        except Exception as error:
            self.error = repr(error)


def percentile(values: list[float], fraction: float) -> float | None:
    """Return a nearest-rank percentile in milliseconds, or None for no samples."""
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int((len(ordered) - 1) * fraction))]


def run_hardware(args: argparse.Namespace) -> dict:
    """Send synthetic frames over the configured serial link and summarize results."""
    if serial is None:
        raise RuntimeError("pyserial is required; install with: pip install pyserial")
    if args.count < 1 or args.count > 100000:
        raise ValueError("--count must be between 1 and 100000")
    if not math.isfinite(args.rate) or args.rate <= 0 or args.baud <= 0:
        raise ValueError("--rate and --baud must be finite positive values")
    if not 10 <= args.payload_length <= MAX_PAYLOAD:
        raise ValueError("--payload-length must be between 10 and 1023")
    if not math.isfinite(args.drain_seconds) or args.drain_seconds < 0:
        raise ValueError("--drain-seconds must be finite and nonnegative")
    ledger = BenchLedger(args.count)
    air = AirReader(args.air, args.baud, ledger)
    try:
        gnd = serial.Serial(args.gnd, baudrate=args.baud, timeout=0.1, write_timeout=5)
    except Exception:
        air.connection.close()
        raise
    air.start()
    try:
        frame_interval = (args.payload_length + 6) / args.rate
        deadline = time.monotonic()
        first_write_at = None
        last_write_at = None
        scheduled_end_at = None
        for sequence in range(args.count):
            frame = make_frame(sequence, args.payload_length)
            sent_at = time.monotonic()
            if first_write_at is None:
                first_write_at = sent_at
            with ledger.lock:
                ledger.sent[sequence] = (frame, sent_at)
            gnd.write(frame)
            last_write_at = time.monotonic()
            deadline += frame_interval
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                deadline = time.monotonic()
        scheduled_end_at = time.monotonic()
        gnd.flush()
        time.sleep(args.drain_seconds)
    finally:
        air.stopping.set()
        air.join(timeout=2)
        air.connection.close()
        gnd.close()
    if air.error:
        raise RuntimeError(f"AIR serial receiver failed: {air.error}")
    if last_write_at is None or first_write_at is None:
        raise RuntimeError("no RTCM frames were written")
    received_in_send_window = sorted(timestamp for timestamp in ledger.valid_rx_times
                                     if first_write_at <= timestamp <= last_write_at)
    gap_cursor = first_write_at
    longest_gap_seconds = 0.0
    for timestamp in received_in_send_window:
        longest_gap_seconds = max(longest_gap_seconds, timestamp - gap_cursor)
        gap_cursor = timestamp
    longest_gap_seconds = max(longest_gap_seconds, last_write_at - gap_cursor)
    sent_duration = max(0.0, scheduled_end_at - first_write_at)
    latencies = [(ledger.received[index] - stamp) * 1000 for index, (_, stamp) in ledger.sent.items()
                 if index in ledger.received]
    result = {
        "mode": args.mode,
        "count": args.count,
        "payload_length": args.payload_length,
        "frame_length": args.payload_length + 6,
        "rate_bytes_per_second": args.rate,
        "send_duration_seconds": sent_duration,
        "achieved_rate_bytes_per_second": ((args.count * (args.payload_length + 6) / sent_duration)
                                            if sent_duration > 0 else None),
        "delivered": len(ledger.received),
        "lost": args.count - len(ledger.received),
        "duplicates": ledger.duplicates,
        "corrupt": ledger.corrupt,
        "unknown": ledger.unknown,
        "latency_ms": {"min": min(latencies) if latencies else None,
                       "median": statistics.median(latencies) if latencies else None,
                       "p95": percentile(latencies, 0.95), "max": max(latencies) if latencies else None},
        "longest_valid_frame_gap_ms": longest_gap_seconds * 1000,
        "air_bytes_received": air.bytes_received,
    }
    return result


def main() -> int:
    """Parse arguments, run self-test or hardware bench, and emit requested results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="validate generated RTCM3 frames without hardware")
    parser.add_argument("--gnd", help="serial port connected to GND RTCM input UART")
    parser.add_argument("--air", help="serial port receiving raw RTCM from AIR output UART")
    parser.add_argument("--baud", type=int, default=115200, help="baud rate for both serial adapters")
    parser.add_argument("--count", type=int, default=1000, help="number of unique frames to send (max 100000)")
    parser.add_argument("--rate", type=float, default=5000, help="input byte rate, excluding UART framing overhead")
    parser.add_argument("--payload-length", type=int, default=150, help="synthetic RTCM payload size, 10..1023")
    parser.add_argument("--drain-seconds", type=float, default=2.0, help="wait for remaining AIR output after sending")
    parser.add_argument("--mode", choices=("legacy", "v2"), help="manual mode label for this run")
    parser.add_argument("--json", dest="json_path", help="write result JSON to this path")
    parser.add_argument("--csv", dest="csv_path", help="append one summary row to this path")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        print("RTCM v2 bench self-test passed (payload sizes 10, 180, 900, 1023)")
        return 0
    if not args.gnd or not args.air or not args.mode:
        parser.error("hardware mode requires --gnd, --air, and --mode")
    if not 10 <= args.payload_length <= MAX_PAYLOAD:
        parser.error("--payload-length must be between 10 and 1023")
    try:
        result = run_hardware(args)
    except (ValueError, RuntimeError, serial.SerialException if serial else RuntimeError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))
    if args.json_path:
        with open(args.json_path, "w", encoding="utf-8") as output:
            json.dump(result, output, indent=2)
            output.write("\n")
    if args.csv_path:
        with open(args.csv_path, "a", newline="", encoding="utf-8") as output:
            writer = csv.DictWriter(output, fieldnames=result.keys())
            if output.tell() == 0:
                writer.writeheader()
            writer.writerow(result)
    return 0 if result["lost"] == result["corrupt"] == result["duplicates"] == result["unknown"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
