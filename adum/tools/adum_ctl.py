#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Remote control of ADUM nodes and link overview through the PC dongle (node gnd).

Usage: uv run adum/tools/adum_ctl.py links [--duration 8]              # RSSI + loss of every node pair
       uv run adum/tools/adum_ctl.py status                            # base state, profile, satellites
       uv run adum/tools/adum_ctl.py survey [--max-time 120] [--accuracy 5]   # new survey; ends at the accuracy or time limit
       uv run adum/tools/adum_ctl.py fix                               # use the stored position
       uv run adum/tools/adum_ctl.py fix-at LAT LON HEIGHT [--accuracy 0.1]   # deg, deg, ellipsoidal height [m]; stored
       uv run adum/tools/adum_ctl.py profile f9p|um626n                # receiver config for the rover type; stored
Options: --base <node> (default base, id from nodes.toml), --port <node|/dev/..> (default gnd), --wait <s> follow the base
until READY after a command (default 60 s, survey: max time + 120 s; 0 = off).
Owns the USB port: not together with gnss_tunnel.py / walk_log.py / robot_telem.py. Protocol: components/adum_rtk_base/adum_rtk_base.h
(COMMAND_INT / COMMAND_ACK), components/adum_node/adum_node.h (LK lines). Exit code 1 = refused, no answer or not READY in time.
"""
import argparse
import struct
import sys
import time
import tomllib
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gnss_tunnel import MSG_COMMAND_ACK, MSG_COMMAND_INT, MSG_STATUSTEXT, Packer, extract  # noqa: E402
from usb_log import ROOT, node_id, node_names, resolve_port  # noqa: E402

CMD, COMPID = 31010, 220                                     # MAV_CMD_USER_1, Kconfig ADUM_GNSS_TUNNEL_BASE_COMPID
ACT = {"survey": 1, "fix": 2, "fix-at": 3, "profile": 4}
RESULT = {0: "accepted", 1: "temporarily rejected (GNSS tunnel active)", 2: "denied (value out of range or no stored position)",
          3: "unsupported", 4: "failed (storage)"}


class Port:
    """Dongle port: yields decoded frames."""

    def __init__(self, target: str):
        self.ser = serial.Serial(resolve_port(target), 460800, timeout=0.05)
        self.ser.rts = False                                 # RTS before DTR, see usb_log.py (no reset)
        self.ser.dtr = False
        self.ser.reset_input_buffer()
        self.buf, self.pk = bytearray(), Packer()

    def frames(self) -> list:
        """Frames that arrived since the last call (waits <= 50 ms)."""
        self.buf += self.ser.read(4096)
        return extract(self.buf)[0]

    def texts(self) -> list:
        """(sysid, compid, text) of unchunked STATUSTEXT."""
        return [(s, c, pl.ljust(54, b"\0")[1:51].split(b"\0")[0].decode("latin-1")) for m, s, c, pl in self.frames()
                if m == MSG_STATUSTEXT and not any(pl.ljust(54, b"\0")[51:53])]


def parse_lk(text: str) -> list:
    """"LK 201:-45:0/24 ..." -> [(peer, rssi or None, lost, expected)]."""
    out = []
    for tok in text.split()[1:]:
        try:
            peer, rssi, cnt = tok.split(":")
            lost, exp = cnt.split("/")
            out.append((peer, None if rssi == "-" else int(rssi), int(lost), int(exp)))
        except ValueError:                                   # damaged line
            continue
    return out


def links(p: Port, dur: float) -> int:
    """Collect LK reports for dur seconds, print receiver x transmitter table."""
    t: dict = {}
    end = time.monotonic() + dur
    while time.monotonic() < end:
        for sysid, _c, txt in p.texts():
            if txt.startswith("LK"):
                rx = t.setdefault(str(sysid), {})
                for peer, rssi, lost, exp in parse_lk(txt):
                    e = rx.setdefault(peer, [[], 0, 0])
                    if rssi is not None:
                        e[0].append(rssi)
                    e[1] += lost
                    e[2] += exp
    if not t:
        print("no link reports (dongle or nodes without adum_node firmware?)")
        return 1
    names = node_names()
    cols = sorted({k for r in t.values() for k in r} | set(t))
    print("mean RSSI [dBm] / packets lost; row = receiver, column = sender")
    print(f"{'':16s}" + "".join(f"{names.get(c, '?') + ' ' + c:>18s}" for c in cols))
    for r in sorted(t):
        cells = []
        for c in cols:
            e = t[r].get(c)
            cells.append("-" if not e or not e[0] else f"{sum(e[0]) / len(e[0]):.0f} / {100 * e[1] / max(e[2], 1):.1f}%")
        print(f"{names.get(r, '?') + ' ' + r:16s}" + "".join(f"{x:>18s}" for x in cells))
    return 0


def command(p: Port, base: int, action: int, p2=0.0, p3=0.0, x=0, y=0, z=0.0) -> int:
    """Send one command (repeated until acknowledged, max 5 s). Return MAV_RESULT, or -1 without an answer."""
    pl = struct.pack("<ffffiifHBBBBB", action, p2, p3, 0.0, x, y, z, CMD, base, COMPID, 0, 0, 0)
    for _ in range(5):
        p.ser.write(p.pk.frame(MSG_COMMAND_INT, pl))
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            for m, s, c, a in p.frames():
                a = a.ljust(10, b"\0")
                if m == MSG_COMMAND_ACK and (s, c) == (base, COMPID) and struct.unpack_from("<H", a)[0] == CMD \
                        and struct.unpack_from("<i", a, 4)[0] == action:
                    return a[2]
    return -1


def follow(p: Port, base: int, timeout: float) -> bool:
    """Print base state changes until READY (after it left READY) or timeout."""
    t0, last, seen_busy = time.monotonic(), "", False
    while time.monotonic() - t0 < timeout:
        for s, c, txt in p.texts():
            if s != base or c != COMPID or not txt.startswith("BS"):
                continue
            state = txt.split()[1]
            if state != last or state == "SURVEY":
                print(f"{time.monotonic() - t0:6.1f} s  {txt}", flush=True)
            last = state
            seen_busy |= state != "READY"
            if state == "READY" and (seen_busy or time.monotonic() - t0 > 15):
                return True
    print(f"not READY within {timeout:.0f} s")
    return False


def main() -> None:
    """Parse arguments and run one action."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="gnd")
    ap.add_argument("--base", default="base")
    ap.add_argument("--wait", type=float)
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("links").add_argument("--duration", type=float, default=8)
    sp.add_parser("status")
    sp.add_parser("fix")
    a = sp.add_parser("survey")
    a.add_argument("--max-time", type=float, default=0, help="[s], 0 = rtk_base.toml")
    a.add_argument("--accuracy", type=float, default=0, help="[m], 0 = rtk_base.toml")
    a = sp.add_parser("fix-at")
    for n in ("lat", "lon", "height"):
        a.add_argument(n, type=float)
    a.add_argument("--accuracy", type=float, default=0.1, help="[m]")
    profiles = {k: v["id"] for k, v in tomllib.load((ROOT / "adum/nodes/rtk_base.toml").open("rb"))["profiles"].items()}
    sp.add_parser("profile").add_argument("name", choices=list(profiles))
    a = ap.parse_args()
    p = Port(a.port)
    if a.cmd == "links":
        sys.exit(links(p, a.duration))
    base = node_id(a.base)
    if not base:
        sys.exit(f"node {a.base} has no id in nodes.toml")
    if a.cmd == "status":
        end = time.monotonic() + 7
        while time.monotonic() < end:
            for s, c, txt in p.texts():
                if (s, c) == (base, COMPID) and txt.startswith("BS"):
                    print(f"{a.base} ({base}): {txt}")
                    return
        sys.exit(f"{a.base} ({base}): no status within 7 s")
    kw = {}
    if a.cmd == "survey":
        kw = {"p2": a.max_time, "p3": a.accuracy}
    elif a.cmd == "fix-at":
        kw = {"p2": a.accuracy, "x": round(a.lat * 1e7), "y": round(a.lon * 1e7), "z": a.height}
    elif a.cmd == "profile":
        kw = {"p2": profiles[a.name]}
    res = command(p, base, ACT[a.cmd], **kw)
    print(f"{a.base} ({base}) {a.cmd}: {'no answer' if res < 0 else RESULT.get(res, f'MAV_RESULT {res}')}")
    if res:
        sys.exit(1)
    wait = a.wait if a.wait is not None else (a.max_time or 120) + 120 if a.cmd == "survey" else 60
    if wait and not follow(p, base, wait):
        sys.exit(1)


if __name__ == "__main__":
    main()
