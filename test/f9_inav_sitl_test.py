#!/usr/bin/env python3
"""Verify the F9 emulator against an existing, unmodified INAV SITL executable.

All configuration and EEPROM writes belong to a new temporary simulation directory.
No connected serial device, flight-controller firmware, or INAV source is changed.
"""

import argparse
import json
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time

from f9_rover_protocol import F9Rover


def connect_uart(port, process, timeout=10.0):
    """Connect to one simulated UART with a finite deadline, failing if SITL exits."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f"INAV SITL exited with status {process.returncode}")
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=0.2)
        except OSError:
            time.sleep(0.1)
    raise TimeoutError(f"INAV did not open simulated UART on TCP {port}")


def cli_command(connection, command, timeout=3.0):
    """Send one CLI command and wait for a complete prompt without an unbounded buffer."""
    connection.sendall(command.encode("ascii") + b"\r\n")
    output = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            data = connection.recv(4096)
        except socket.timeout:
            continue
        if not data:
            break
        output.extend(data)
        if len(output) > 65536:
            raise RuntimeError("Oversized INAV CLI response")
        if output.endswith(b"# "):
            text = output.decode("ascii", "replace")
            if any(token in text for token in ("### ERROR", "Unknown command", "Invalid name", "Invalid value")):
                raise RuntimeError(text)
            return text
    raise TimeoutError(f"INAV CLI did not finish {command!r}: {bytes(output)!r}")


def stop(process):
    """Stop only the simulation process started by this test, including an overdue process."""
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)


def msp_request(connection, command):
    """Read a checked MSP v1 response; return None on a short timeout."""
    connection.sendall(b"$M<" + bytes((0, command, command)))
    buffer = bytearray()
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        try:
            chunk = connection.recv(1024)
        except socket.timeout:
            continue
        if not chunk:
            return None
        buffer.extend(chunk)
        start = buffer.find(b"$M>")
        if start < 0 or len(buffer) < start + 6:
            continue
        length = buffer[start + 3]
        if len(buffer) < start + length + 6:
            continue
        body = buffer[start + 3:start + length + 5]
        check = 0
        for byte in body:
            check ^= byte
        if body[1] == command and check == buffer[start + length + 5]:
            return bytes(body[2:])
        return None
    return None


def run(binary, base_port, timeout):
    """Configure a temporary INAV instance and prove its normal UBLOX driver receives the emulated fix."""
    work = Path(tempfile.mkdtemp(prefix="dronebridge-f9-sitl-"))
    eeprom = work / "eeprom.bin"
    log_path = work / "inav.log"
    for port in range(base_port, base_port + 8):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", port))
    arguments = [str(binary), f"--path={eeprom}", f"--tcpbaseport={base_port}"]
    with log_path.open("wb") as log:
        process = subprocess.Popen(arguments, cwd=work, stdout=log, stderr=subprocess.STDOUT)
        try:
            # SITL's default MSP/CLI UART is UART2. This does not open a real serial device.
            with connect_uart(base_port + 1, process) as cli:
                cli.settimeout(0.2)
                cli_command(cli, "#")
                for command in (
                    "feature GPS",
                    "serial 0 1 115200 115200 0 115200",
                    "serial 1 1 115200 115200 0 115200",
                    "serial 2 2 115200 115200 0 115200",
                    "set gps_provider = UBLOX",
                    "set gps_auto_config = ON",
                    "set gps_auto_baud = OFF",
                    "set gps_min_sats = 6",
                    "set receiver_type = NONE",
                ):
                    cli_command(cli, command)
                saves_before = log_path.read_text(errors="replace").count("[EEPROM] Saved")
                cli.sendall(b"save\r\n")
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline and log_path.read_text(errors="replace").count("[EEPROM] Saved") <= saves_before:
                    time.sleep(0.05)
                if log_path.read_text(errors="replace").count("[EEPROM] Saved") <= saves_before:
                    raise RuntimeError("SITL did not save its temporary configuration")
        finally:
            stop(process)

        process = subprocess.Popen(arguments, cwd=work, stdout=log, stderr=subprocess.STDOUT)
        rover = F9Rover(lat_deg=46.1, lon_deg=14.2, alt_msl_m=300.0, north_mps=2.0)
        solutions = []
        try:
            with connect_uart(base_port + 2, process) as gps, connect_uart(base_port, process) as msp:
                gps.settimeout(0.001)
                msp.settimeout(0.02)
                deadline = time.monotonic() + timeout
                next_poll = time.monotonic()
                while time.monotonic() < deadline:
                    if process.poll() is not None:
                        raise RuntimeError("INAV SITL stopped unexpectedly")
                    now = time.monotonic()
                    try:
                        incoming = gps.recv(4096)
                    except socket.timeout:
                        incoming = None
                    if incoming == b"":
                        raise RuntimeError("INAV closed the GPS UART")
                    if incoming:
                        for reply in rover.feed_inav(incoming, now):
                            gps.sendall(reply)
                    for frame in rover.poll(now):
                        gps.sendall(frame)
                    if now >= next_poll:
                        raw = msp_request(msp, 106)  # MSP_RAW_GPS
                        if raw is not None and len(raw) >= 18:
                            fix, sats, lat, lon, alt, speed, course, hdop = struct.unpack("<BBiiHHHH", raw[:18])
                            if fix >= 2 and sats >= 6:
                                if abs(lat - 461000000) > 100000 or abs(lon - 142000000) > 1000:
                                    raise AssertionError(f"Unexpected decoded INAV coordinates: {lat}, {lon}")
                                if alt != 300 or abs(speed - 200) > 3:
                                    raise AssertionError(f"Unexpected INAV altitude/speed: {alt} m, {speed} cm/s")
                                solutions.append(lat)
                                if len(solutions) >= 5 and solutions[-1] > solutions[0]:
                                    break
                        next_poll = now + 0.2
                    time.sleep(0.002)
                if len(solutions) < 5 or solutions[-1] <= solutions[0]:
                    raise AssertionError(f"No advancing GPS fix from INAV; emulator stats: {rover.stats}")
                if rover.stats["config_accepted"] == 0:
                    raise AssertionError("INAV did not exercise automatic receiver configuration")
        finally:
            stop(process)
    return {"passed": True, "binary": str(binary), "auto_config": True, "fix_samples": len(solutions),
            "latitude_advance_deg_e7": solutions[-1] - solutions[0], "emulator_stats": rover.stats,
            "simulation_directory": str(work)}


def main():
    """Run only an explicitly supplied SITL binary, leaving all real hardware untouched."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True, help="existing native INAV SITL executable")
    parser.add_argument("--base-port", type=int, default=15860)
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    if not args.binary.is_file() or not 1024 <= args.base_port <= 65528 or not 1 <= args.timeout <= 120:
        parser.error("provide an existing executable, base port 1024..65528, and timeout 1..120 s")
    print(json.dumps(run(args.binary.resolve(), args.base_port, args.timeout), indent=2))


if __name__ == "__main__":
    main()
