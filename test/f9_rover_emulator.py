#!/usr/bin/env python3
"""Run an F9-style UBX rover emulator between RTCM and an INAV GPS port."""

from __future__ import annotations

import argparse
import collections
import ipaddress
import json
import logging
import math
import os
import signal
import socket
import sys
import time
from typing import Any

try:
    from f9_rover_protocol import F9Rover, UbxParser, ubx_frame
except ImportError:
    from test.f9_rover_protocol import F9Rover, UbxParser, ubx_frame


READ_LIMIT = 4096
MAX_QUEUED_BYTES = 256 * 1024
QUEUE_TIMEOUT_S = 5.0
CONNECT_TIMEOUT_S = 3.0
LOG = logging.getLogger("f9_rover_emulator")


class SerialPort:
    """Provide bounded nonblocking reads and writes over an optional pyserial port."""

    def __init__(self, device: str, baud: int):
        """Open a serial device without requiring pyserial for TCP-only use."""
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("serial support requires pyserial; install it with: python3 -m pip install pyserial") from exc
        self._timeout_exception = serial.SerialTimeoutException
        self._serial = serial.Serial(device, baudrate=baud, timeout=0, write_timeout=0)

    def read(self, size: int = READ_LIMIT) -> bytes:
        """Read at most size bytes without waiting for more input."""
        return self._serial.read(min(size, READ_LIMIT))

    def write(self, data: bytes) -> int:
        """Write as much queued data as the serial driver accepts immediately."""
        try:
            return self._serial.write(data)
        except self._timeout_exception as exc:
            raise RuntimeError("serial output stalled; stopping to avoid replaying a partial write") from exc

    def close(self) -> None:
        """Close the serial device."""
        self._serial.close()


class TcpStream:
    """Wrap a nonblocking TCP socket as a serial-like byte stream."""

    def __init__(self, sock: socket.socket):
        """Prepare an established socket for bounded nonblocking I/O."""
        self.sock = sock
        self.sock.setblocking(False)

    def read(self, size: int = READ_LIMIT) -> bytes:
        """Read at most size bytes, returning empty bytes when no data is ready."""
        try:
            data = self.sock.recv(min(size, READ_LIMIT))
        except BlockingIOError:
            return b""
        if not data:
            raise RuntimeError("TCP peer disconnected")
        return data

    def write(self, data: bytes) -> int:
        """Write a prefix of data without blocking."""
        try:
            return self.sock.send(data)
        except BlockingIOError:
            return 0

    def close(self) -> None:
        """Close the socket."""
        self.sock.close()


class OutboundQueue:
    """Keep complete protocol packets ordered while handling partial writes."""

    def __init__(self, max_bytes: int = MAX_QUEUED_BYTES, timeout_s: float = QUEUE_TIMEOUT_S):
        """Create a bounded FIFO queue with a maximum age for pending data."""
        self.max_bytes = max_bytes
        self.timeout_s = timeout_s
        self.items: collections.deque[tuple[bytes, float]] = collections.deque()
        self.offset = 0
        self.queued_bytes = 0

    def append_many(self, packets: list[bytes], now: float) -> None:
        """Queue packets in order, failing fast instead of silently dropping bytes."""
        for packet in packets:
            if not isinstance(packet, bytes) or not packet:
                raise RuntimeError("protocol returned an empty or non-bytes packet")
            if self.queued_bytes + len(packet) > self.max_bytes:
                raise RuntimeError("INAV output queue limit exceeded; receiver may not be draining data")
            self.items.append((packet, now))
            self.queued_bytes += len(packet)

    def flush(self, stream: Any, now: float) -> None:
        """Write queued bytes incrementally and fail if output stalls too long."""
        while self.items:
            packet, started = self.items[0]
            if now - started > self.timeout_s:
                raise RuntimeError("INAV output stalled for over %.1f seconds" % self.timeout_s)
            try:
                sent = stream.write(packet[self.offset:])
            except (BlockingIOError, TimeoutError):
                return
            if sent is None:
                sent = 0
            if sent < 0 or sent > len(packet) - self.offset:
                raise RuntimeError("transport returned an invalid write length")
            if sent == 0:
                return
            self.offset += sent
            self.queued_bytes -= sent
            if self.offset == len(packet):
                self.items.popleft()
                self.offset = 0


def parse_host_port(value: str) -> tuple[str, int]:
    """Parse HOST:PORT and bracketed IPv6 endpoint syntax."""
    if value.startswith("["):
        closing = value.find("]")
        if closing < 0 or value[closing + 1:closing + 2] != ":":
            raise argparse.ArgumentTypeError("IPv6 endpoints must use [address]:port")
        host, port_text = value[1:closing], value[closing + 2:]
    else:
        if value.count(":") != 1:
            raise argparse.ArgumentTypeError("endpoint must be HOST:PORT (bracket IPv6 addresses)")
        host, port_text = value.rsplit(":", 1)
    try:
        port = int(port_text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("port must be an integer") from exc
    if not host or not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError("endpoint requires a host and a port from 1 to 65535")
    return host, port


def validate_args(args: argparse.Namespace, parser: argparse.ArgumentParser) -> None:
    """Reject ambiguous endpoints, unsafe listeners, and invalid simulation values."""
    if bool(args.inav_port) == bool(args.inav_tcp):
        parser.error("choose exactly one of --inav-port or --inav-tcp")
    if args.rtcm_port and args.rtcm_listen:
        parser.error("choose at most one of --rtcm-port or --rtcm-listen")
    if args.inav_port and args.rtcm_port and os.path.realpath(args.inav_port) == os.path.realpath(args.rtcm_port):
        parser.error("INAV and RTCM cannot use the same serial device")
    if args.rtcm_listen:
        host, _ = args.rtcm_listen
        try:
            loopback = ipaddress.ip_address(host).is_loopback
        except ValueError:
            loopback = host.lower() == "localhost"
        if not loopback:
            parser.error("--rtcm-listen must bind to localhost or a loopback IP address")
    positive = {
        "rate": args.rate_hz,
        "correction timeout": args.correction_timeout_s,
        "INAV baud": args.baud,
        "RTCM baud": args.rtcm_baud,
    }
    if any(not math.isfinite(float(value)) or value <= 0 for value in positive.values()):
        parser.error("rate, correction timeout, and baud must be finite positive values")
    if not 0.1 <= args.rate_hz <= 40:
        parser.error("--rate-hz must be between 0.1 and 40 Hz")
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be a finite positive number")
    if not -90 <= args.lat <= 90 or not -180 <= args.lon <= 180:
        parser.error("latitude or longitude is outside its valid range")
    if not math.isfinite(args.alt_msl) or not math.isfinite(args.north) or not math.isfinite(args.east) or not math.isfinite(args.down):
        parser.error("altitude and velocity values must be finite")
    if not 0 <= args.satellites <= 64 or not math.isfinite(args.geoid_separation):
        parser.error("satellites must be 0..64 and geoid separation must be finite")
    if not math.isfinite(args.fixed_delay_s) or args.fixed_delay_s < 0:
        parser.error("--fixed-delay-s must be finite and nonnegative")


def connect_tcp(endpoint: tuple[str, int]) -> TcpStream:
    """Connect once with a bounded timeout and return a nonblocking stream."""
    host, port = endpoint
    sock = socket.create_connection((host, port), timeout=CONNECT_TIMEOUT_S)
    return TcpStream(sock)


def make_rtcm_listener(endpoint: tuple[str, int]) -> socket.socket:
    """Create a loopback-only TCP listener for raw RTCM input."""
    host, port = endpoint
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    server = socket.create_server((host, port), family=family, backlog=1, reuse_port=False)
    server.setblocking(False)
    return server


def open_transport(device: str | None, endpoint: tuple[str, int] | None, baud: int) -> Any:
    """Open the selected serial device or perform a bounded TCP connection."""
    if device:
        return SerialPort(device, baud)
    assert endpoint is not None
    return connect_tcp(endpoint)


def read_stream(stream: Any) -> bytes:
    """Read one bounded chunk and convert peer closure into a clear error."""
    return stream.read(READ_LIMIT)


def accept_rtcm_client(server: socket.socket, current: TcpStream | None) -> TcpStream | None:
    """Accept a local RTCM producer when no client is currently connected."""
    if current is not None:
        return current
    try:
        client, address = server.accept()
    except BlockingIOError:
        return None
    LOG.info("RTCM client connected from %s", address[0])
    return TcpStream(client)


def emit_state(rover: F9Rover, now: float, last_log: float) -> float:
    """Write a compact once-per-second JSON snapshot of emulator state."""
    if now - last_log < 1.0:
        return last_log
    state = {"time_monotonic": round(now, 3), "rate_hz": rover.rate_hz, "stats": rover.stats}
    LOG.info("%s", json.dumps(state, sort_keys=True, separators=(",", ":")))
    return now


def run_emulator(args: argparse.Namespace) -> None:
    """Run the bounded transport loop until duration expires or interrupted."""
    rover = F9Rover(
        lat_deg=args.lat, lon_deg=args.lon, alt_msl_m=args.alt_msl,
        north_mps=args.north, east_mps=args.east, down_mps=args.down,
        rate_hz=args.rate_hz, fix_mode=args.fix,
        correction_timeout_s=args.correction_timeout_s, satellites=args.satellites,
        geoid_separation_m=args.geoid_separation, fixed_delay_s=args.fixed_delay_s,
    )
    stop = False
    inav = None
    rtcm = None
    listener = None
    rtcm_client = None
    previous_int = None
    previous_term = None

    def request_stop(signum: int, frame: Any) -> None:
        """Mark the loop for orderly shutdown after the current bounded I/O cycle."""
        nonlocal stop
        stop = True

    try:
        inav = open_transport(args.inav_port, args.inav_tcp, args.baud)
        rtcm = open_transport(args.rtcm_port, None, args.rtcm_baud) if args.rtcm_port else None
        listener = make_rtcm_listener(args.rtcm_listen) if args.rtcm_listen else None
        queue = OutboundQueue()
        started = time.monotonic()
        last_log = started - 1.0
        previous_int = signal.signal(signal.SIGINT, request_stop)
        previous_term = signal.signal(signal.SIGTERM, request_stop)
        LOG.info("F9 rover emulator started; INAV=%s", args.inav_port or "%s:%d" % args.inav_tcp)
        while not stop:
            now = time.monotonic()
            if args.duration is not None and now - started >= args.duration:
                break
            data = read_stream(inav)
            if data:
                queue.append_many(rover.feed_inav(data, now), now)
            if rtcm is not None:
                data = read_stream(rtcm)
                if data:
                    rover.feed_rtcm(data, now)
            if listener is not None:
                rtcm_client = accept_rtcm_client(listener, rtcm_client)
                if rtcm_client is not None:
                    try:
                        data = read_stream(rtcm_client)
                    except RuntimeError:
                        rtcm_client.close()
                        rtcm_client = None
                    else:
                        if data:
                            rover.feed_rtcm(data, now)
            packets = rover.poll(now)
            queue.append_many(packets, now)
            queue.flush(inav, now)
            last_log = emit_state(rover, now, last_log)
            time.sleep(0.002)
    finally:
        if previous_int is not None:
            signal.signal(signal.SIGINT, previous_int)
        if previous_term is not None:
            signal.signal(signal.SIGTERM, previous_term)
        for stream in (inav, rtcm):
            if stream is not None:
                stream.close()
        if rtcm_client is not None:
            rtcm_client.close()
        if listener is not None:
            listener.close()


def make_parser() -> argparse.ArgumentParser:
    """Build the command-line interface and its safe defaults."""
    parser = argparse.ArgumentParser(description=__doc__)
    endpoint = parser.add_mutually_exclusive_group()
    endpoint.add_argument("--inav-port", help="INAV GPS UART serial device")
    endpoint.add_argument("--inav-tcp", type=parse_host_port, metavar="HOST:PORT", help="connect to an INAV SITL UART TCP endpoint")
    rtcm = parser.add_mutually_exclusive_group()
    rtcm.add_argument("--rtcm-port", help="serial device receiving raw RTCM3 bytes")
    rtcm.add_argument("--rtcm-listen", type=parse_host_port, metavar="HOST:PORT", help="loopback TCP server receiving raw RTCM3 bytes")
    parser.add_argument("--baud", type=int, default=115200, help="INAV UART baud rate (default: 115200)")
    parser.add_argument("--rtcm-baud", type=int, default=115200, help="RTCM serial baud rate (default: 115200)")
    parser.add_argument("--duration", type=float, help="stop after this many seconds")
    parser.add_argument("--fix", choices=("nofix", "3d", "float", "fixed", "auto"), default="3d")
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--lat", type=float, default=46.0, help="latitude in degrees")
    parser.add_argument("--lon", type=float, default=14.0, help="longitude in degrees")
    parser.add_argument("--alt-msl", type=float, default=300.0, help="altitude above mean sea level in metres")
    parser.add_argument("--north", type=float, default=0.0, help="north velocity in metres/second")
    parser.add_argument("--east", type=float, default=0.0, help="east velocity in metres/second")
    parser.add_argument("--down", type=float, default=0.0, help="down velocity in metres/second")
    parser.add_argument("--satellites", type=int, default=18)
    parser.add_argument("--geoid-separation", type=float, default=45.0, help="geoid separation in metres")
    parser.add_argument("--correction-timeout-s", type=float, default=3.0)
    parser.add_argument("--fixed-delay-s", type=float, default=5.0)
    parser.add_argument("--self-test", action="store_true", help="run a core smoke check and exit")
    return parser


def run_self_test() -> None:
    """Exercise protocol construction and scheduling without serial hardware."""
    encoded = ubx_frame(0x0A, 0x04)
    if UbxParser().feed(encoded) != [(0x0A, 0x04, b"")]:
        raise RuntimeError("UBX encode/parse smoke check failed")
    rover = F9Rover()
    now = time.monotonic()
    packets = rover.poll(now + 1.0)
    if not isinstance(packets, list) or any(not isinstance(packet, bytes) for packet in packets):
        raise RuntimeError("protocol smoke check returned an invalid packet collection")
    if not isinstance(rover.stats, dict) or rover.rate_hz <= 0:
        raise RuntimeError("protocol smoke check returned invalid state")
    print("F9 rover protocol smoke check passed")


def main(argv: list[str] | None = None) -> int:
    """Parse arguments, run the emulator, and report operational errors clearly."""
    parser = make_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        try:
            run_self_test()
        except Exception as exc:
            LOG.error("self-test failed: %s", exc)
            return 1
        return 0
    validate_args(args, parser)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s", datefmt="%H:%M:%S")
    try:
        run_emulator(args)
    except (OSError, RuntimeError, ValueError) as exc:
        LOG.error("emulator stopped: %s", exc)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
