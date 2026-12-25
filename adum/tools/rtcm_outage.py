#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5", "pyubx2>=1.2"]
# ///
"""Intentional RTCM outage: switch the base X20P RTCM output off for N s (RAM layer), then back on.

Usage: uv run adum/tools/rtcm_outage.py [--url rfc2217://localhost:4101] [--lead 0] [--outage 90] [--cycles 1] [--after 60]
         [--fix-log tunnel.log]   (on-phase lasts >= --after and until the rover is FIX again)
Needs adum/tools/gnss_tunnel.py running with --fixed-baud (it owns the base USB port and logs robot telemetry).
Writes CFG_MSGOUT_RTCM_3X_TYPE{1005,1074,1094,1124}_UART2 = 0 to RAM, waits --outage s, writes them back to 1,
verifies by VALGET, then keeps the tunnel open --after s. Restore is attempted also on Ctrl-C / error.
Prints UTC timestamps of OFF / ON so they can be matched with the tunnel's robot telemetry log.
"""
import argparse
import signal
import time
from datetime import UTC, datetime
from pathlib import Path

import serial
from pyubx2 import POLL_LAYER_RAM, SET_LAYER_RAM, UBXMessage, UBXReader

KEYS = [f"CFG_MSGOUT_RTCM_3X_TYPE{t}_UART2" for t in (1005, 1074, 1094, 1124)]


def ts() -> str:
    return datetime.now(UTC).strftime("%H:%M:%S")


def setkeys(s, val: int) -> None:
    s.write(UBXMessage.config_set(SET_LAYER_RAM, 0, [(k, val) for k in KEYS]).serialize())


def getkeys(s, timeout: float = 4.0) -> dict | None:
    s.reset_input_buffer()
    s.write(UBXMessage.config_poll(POLL_LAYER_RAM, 0, KEYS).serialize())
    r = UBXReader(s, protfilter=2, quitonerror=0)
    end = time.time() + timeout
    while time.time() < end:
        try:
            _, m = r.read()
        except (UnicodeDecodeError, ValueError, OSError):
            continue
        if m is not None and m.identity == "CFG-VALGET":
            return {k: getattr(m, k, None) for k in KEYS}
    return None


def words(v: dict | None) -> str:
    """RTCM output keys in words."""
    if not v:
        return "no answer from the base receiver"
    on = [k.split("TYPE")[1].split("_")[0] for k, x in v.items() if x]
    return "all off" if not on else "all on" if len(on) == len(v) else f"only {', '.join(on)} on"


def last_carr(log: Path | None) -> str | None:
    """carrier solution (FIX/FLT/NONE) of the newest robot RV line in the gnss_tunnel log."""
    if log is None or not log.exists():
        return None
    for line in reversed(log.read_text(errors="replace").splitlines()[-60:]):
        p = line.split()
        if "RV" in p and len(p) > p.index("RV") + 2:
            return p[p.index("RV") + 2]
    return None


def restore(s) -> None:
    v, ok = None, False
    for _ in range(3):
        setkeys(s, 1)
        time.sleep(1.0)
        v = getkeys(s)
        if v and all(x == 1 for x in v.values()):
            ok = True
            break
    print(f"{ts()} corrections switched ON, receiver reports: {words(v)}{'' if ok else '  <-- CHECK'}", flush=True)


def wait(sec: float, label: str) -> None:
    end = time.time() + sec
    while time.time() < end:
        time.sleep(min(10, max(0, end - time.time())))
        print(f"{ts()} {label} {sec - max(0, end - time.time()):.0f}/{sec:.0f} s", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="rfc2217://localhost:4101")
    ap.add_argument("--lead", type=float, default=0.0, help="wait before the first outage [s]")
    ap.add_argument("--outage", type=float, default=90.0, help="RTCM off duration [s]")
    ap.add_argument("--cycles", type=int, default=1, help="number of off/on cycles")
    ap.add_argument("--after", type=float, default=60.0, help="minimum RTCM-on time after each outage [s]")
    ap.add_argument("--fix-log", type=Path, help="gnss_tunnel log: extend each on-phase until the rover is FIX again")
    ap.add_argument("--fix-timeout", type=float, default=300.0, help="max on-phase when waiting for FIX [s]")
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    s = serial.serial_for_url(a.url, baudrate=115200, timeout=0.2)
    print(f"{ts()} corrections before the test: {words(getkeys(s))}", flush=True)
    off = False
    try:
        if a.lead:
            wait(a.lead, "waiting before the first outage:")
        for c in range(1, a.cycles + 1):
            setkeys(s, 0)
            off = True
            print(f"{ts()} cycle {c} of {a.cycles}: corrections switched OFF", flush=True)
            time.sleep(1.5)
            print(f"{ts()} receiver reports: {words(getkeys(s))}", flush=True)
            wait(a.outage - 1.5, f"cycle {c}, corrections off:")
            restore(s)
            off = False
            t_on = time.time()
            wait(a.after, f"cycle {c}, corrections on:")
            while a.fix_log and last_carr(a.fix_log) != "FIX" and time.time() - t_on < a.fix_timeout:
                time.sleep(2)
            print(f"{ts()} cycle {c}: corrections on for {time.time() - t_on:.0f} s, robot RTK: {last_carr(a.fix_log) or 'unknown'}", flush=True)
    except KeyboardInterrupt:
        print(f"{ts()} interrupted", flush=True)
    finally:
        if off:
            restore(s)
    print(f"{ts()} done", flush=True)
    s.close()


if __name__ == "__main__":
    main()
