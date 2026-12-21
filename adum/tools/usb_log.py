#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Show the ESP log on a node's USB-Serial/JTAG port, dropping the MAVLink binary bytes mixed into it.

Usage: uv run adum/tools/usb_log.py <node|port> [--duration s] [--out file]
  node  name from adum/nodes/nodes.toml (e.g. base); port = a device path.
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


def resolve_port(arg: str) -> str:
    """Return the device path for a node name (nodes.toml usb_serial) or pass a path through."""
    if arg.startswith("/dev/"):
        return arg
    cfg = tomllib.load((ROOT / "adum" / "nodes" / "nodes.toml").open("rb"))
    hits = glob.glob(f"/dev/serial/by-id/*{cfg['nodes'][arg]['usb_serial']}*")
    if len(hits) != 1:
        sys.exit(f"node {arg}: found {len(hits)} ports")
    return hits[0]


def main() -> None:
    """Read the port, print/save the log lines."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target")
    ap.add_argument("--duration", type=float, default=0, help="seconds (0 = until Ctrl-C)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    # C3 USB-Serial/JTAG: the kernel raises DTR+RTS on open (no reset). Drop RTS first, then DTR: the other
    # order passes DTR=0/RTS=1 = chip reset (tested 2026-12-21).
    s = serial.Serial(resolve_port(a.target), 460800, timeout=0.2)
    s.rts = False
    s.dtr = False
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
    out = a.out.open("w") if a.out else None
    buf = b""
    end = time.monotonic() + a.duration if a.duration else None
    try:
        while end is None or time.monotonic() < end:
            buf += s.read(4096)
            *lines, buf = buf.split(b"\n")
            buf = buf[-4096:]
            for raw in lines:
                m = LINE.search(ANSI.sub("", raw.decode("latin-1")).replace("\r", ""))
                if m:
                    line = "".join(c for c in m.group(0) if c.isprintable())
                    print(line, flush=True)
                    if out:
                        out.write(line + "\n")
                        out.flush()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
