#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Show the ESP log on a node's USB-Serial/JTAG port, dropping the MAVLink binary bytes mixed into it.

Usage: uv run adum/tools/usb_log.py <node|port> [--duration s] [--out file]
  node  name from adum/nodes/nodes.toml; port = a device path. gnd = PC dongle: shows the base log received over the radio
        (STATUSTEXT chunks, see RadioLog); base = the base's own USB port.
The port is opened with DTR and RTS low (default open would reset the C3 into the bootloader).
Lines are kept if they contain an ESP log header "I (12345) tag: ..."; text before it (binary noise) is dropped.
"""
import argparse
import glob
import re
import sys
import time
import tomllib
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parents[2]
LINE = re.compile(r"[IWEDV] \(\d+\) [\w.\-]+: .*")
ANSI = re.compile(r"\x1b\[[0-9;]*m")


BASE_LOG_COMPID = 220                                        # Kconfig ADUM_GNSS_TUNNEL_BASE_COMPID


class RadioLog:
    """Rebuild base log lines from chunked STATUSTEXT (components/adum_rtk_base rlog_send). Lines with a lost chunk are dropped."""

    def __init__(self):
        self.id, self.seq, self.txt, self.lost = 0, 0, "", 0

    def feed(self, compid: int, payload: bytes) -> bytes:
        """STATUSTEXT payload -> b"" or one complete line as newline-delimited text (same form as on the base USB port)."""
        pl = payload.ljust(54, b"\0")
        mid, seq = pl[51] | pl[52] << 8, pl[53]
        if compid != BASE_LOG_COMPID or not mid:
            return b""
        if seq == 0:
            self.id, self.seq, self.txt = mid, 0, ""
        if mid != self.id or seq != self.seq:
            if self.id:
                self.lost += 1
            self.id = 0                                      # skip the rest of this line
            return b""
        part = pl[1:51].split(b"\0")[0].decode("latin-1")
        self.txt += part
        self.seq += 1
        if len(part) == 50:
            return b""
        self.id = 0
        return b"\n" + self.txt.encode("latin-1") + b"\n"


def _nodes() -> dict:
    """[nodes.*] of nodes.toml."""
    return tomllib.load((ROOT / "adum" / "nodes" / "nodes.toml").open("rb"))["nodes"]


def node_id(name: str) -> int:
    """MAVLink system id of a node (nodes.toml `id`), 0 = not set."""
    nodes = _nodes()
    if name not in nodes:
        sys.exit(f"unknown node {name}; known: {list(nodes)}")
    return nodes[name].get("id", 0)


def node_names() -> dict:
    """{str(id): name} of all nodes with an id."""
    return {str(v["id"]): k for k, v in _nodes().items() if v.get("id")}


def resolve_port(arg: str) -> str:
    """Return the device path for a node name (nodes.toml usb_serial) or pass a path through."""
    if arg.startswith("/dev/"):
        return arg
    cfg = tomllib.load((ROOT / "adum" / "nodes" / "nodes.toml").open("rb"))
    hits = glob.glob(f"/dev/serial/by-id/*{cfg['nodes'][arg]['usb_serial']}*")
    if len(hits) != 1:
        sys.exit(f"node {arg}: found {len(hits)} ports")
    return hits[0]


def plain_words(text: str) -> str:
    """Routine base messages in words; "" = nothing worth showing (all counters fine). Other messages unchanged."""
    if m := re.match(r"stats (\d+) ms: RTCM (.*)", text):
        types = ", ".join(x.replace("=", " (") + "x)" for x in m.group(2).split() if "=" in x)
        return f"corrections in the last {int(m.group(1)) / 1000:.0f} s: {types or 'NONE'}"
    if text.startswith(("stats UBX", "stats NMEA")):
        return ""
    if m := re.match(r"stats \d+ B/s, checksum errors ubx=(\d+) rtcm=(\d+) nmea=(\d+) \(cumulative\), len errors (\d+), table overflow (\d+)", text):
        bad = sum(map(int, m.groups()))
        return f"damaged messages from the receiver since start: {bad}" if bad else ""
    if m := re.match(r"espnow fwd: .* dropped (\d+) \(>720 B\)", text):
        return f"{m.group(1)} corrections too large, not sent" if int(m.group(1)) else ""
    if m := re.match(r"NAV-PVT fixType=\d+ numSV=(\d+) hAcc=\d+ mm lat=(\S+) lon=(\S+) deg", text):
        return f"{m.group(1)} satellites, position {m.group(2)}, {m.group(3)} deg"
    if m := re.match(r"NAV-SVIN dur=(\d+) s obs=(\d+) meanAcc=([\d.]+) m", text):
        return f"survey running for {m.group(1)} s, {m.group(2)} measurements, accuracy so far {float(m.group(3)):.1f} m"
    return text


def readable(line: str) -> str:
    """"W (187123) rtk_base: text" -> "  3 min 07 s  WARNING  text" (time since the node started); "" = skip."""
    m = re.match(r"([IWEDV]) \((\d+)\) ([\w.\-]+): (.*)", line)
    if not m:
        return line
    text = plain_words(m.group(4))
    if not text:
        return ""
    s = int(m.group(2)) // 1000
    level = {"W": "\033[33mWARNING\033[0m  ", "E": "\033[31mERROR\033[0m    "}.get(m.group(1), "")
    tag = "" if m.group(3) == "rtk_base" else f"[{m.group(3)}] "
    return f"{s // 60:4d} min {s % 60:02d} s   {level}{tag}{text}"


def main() -> None:
    """Read the port, print/save the log lines."""
    from robot_telem import extract                          # here: robot_telem imports this module
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target")
    ap.add_argument("--duration", type=float, default=0, help="seconds (0 = until Ctrl-C)")
    ap.add_argument("--full", action="store_true", help="show the original log lines (always when redirected and in --out)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    if sys.stdout.isatty():
        print("Log (time since the node started), Ctrl-C to stop. The base reports every 10 s.", flush=True)
    # C3 USB-Serial/JTAG: the kernel raises DTR+RTS on open (no reset). Drop RTS first, then DTR: the other
    # order passes DTR=0/RTS=1 = chip reset (tested 2026-12-21).
    s = serial.Serial(resolve_port(a.target), 460800, timeout=0.2)
    s.rts = False
    s.dtr = False
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
    out = a.out.open("w") if a.out else None
    rx, buf = bytearray(), b""
    end = time.monotonic() + a.duration if a.duration else None
    try:
        while end is None or time.monotonic() < end:
            rx += s.read(4096)
            buf += extract(rx)[1]
            *lines, buf = buf.split(b"\n")
            buf = buf[-4096:]
            for raw in lines:
                m = LINE.search(ANSI.sub("", raw.decode("latin-1")).replace("\r", ""))
                if m:
                    line = "".join(c for c in m.group(0) if c.isprintable())
                    if shown := readable(line) if sys.stdout.isatty() and not a.full else line:
                        print(shown, flush=True)
                    if out:
                        out.write(line + "\n")
                        out.flush()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
