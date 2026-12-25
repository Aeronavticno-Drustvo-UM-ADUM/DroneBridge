#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Rover (UM626N) antenna assessment through the GNSS tunnel (gnss_tunnel.py must run, rover = port 4102).

Usage: uv run adum/tools/rover_ant_check.py --label <antenna> [--duration 30] [--url rfc2217://localhost:4102]
Switches the rover UART1 to NMEA (RAM only: GGA, GST, GSV, ANTSTAT; GLL/GSA/RMC off). NAV-PVT stops until a
rover power cycle. Records raw bytes and computes antenna metrics from checksum-valid sentences only:
ANTSTAT counts, per signal SV count and CN0 (min/p10/median/p90/max, share >= 35 and < 25 dB-Hz), fix quality,
SV used, HDOP, GST position std dev.
Output: adum/results/rover_ant/<label>_<UTC>/raw.bin, summary.json; stdout = summary table.
"""
import argparse
import collections
import json
import re
import statistics as st
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parents[2]
SETUP = ["CFGMSG,0,1,0", "CFGMSG,0,2,0", "CFGMSG,0,4,0", "CFGMSG,0,0,1", "CFGMSG,0,7,1", "CFGMSG,0,3,1",
         "CFGMSG,3,1,1", "CFGPRT,1,h0,115200,,h83"]
# NMEA 4.11 signal ids as seen from the UM626N (talker -> signal id -> name)
SIG = {"GP": {"1": "GPS L1", "8": "GPS L5"}, "GA": {"7": "GAL E1", "1": "GAL E5a"},
       "GB": {"1": "BDS B1I", "5": "BDS B2a", "3": "BDS B1C"}, "GQ": {"1": "QZS L1", "8": "QZS L5"},
       "GL": {"1": "GLO G1"}}
SENT = re.compile(rb"\$([A-Z]{2,8}),?([^*$\r\n]*)\*([0-9A-F]{2})")


def cmd(body: str) -> bytes:
    """Return a Unicore command line with NMEA XOR checksum over the body as typed."""
    cs = 0
    for c in body:
        cs ^= ord(c)
    return f"${body}*{cs:02X}\r\n".encode()


def valid_sentences(raw: bytes):
    """Yield (name, fields) for every sentence whose checksum matches; corrupted ones are skipped."""
    for m in SENT.finditer(raw):
        name, body, cs = m.group(1), m.group(2), int(m.group(3), 16)
        x = 0
        for b in name + (b"," + body if body else b""):
            x ^= b
        if x == cs:
            yield name.decode(), body.decode("ascii", "replace").split(",")


def pct(v, p):
    """Return the p-th percentile (nearest rank) of a non-empty list."""
    s = sorted(v)
    return s[min(len(s) - 1, max(0, round(p / 100 * (len(s) - 1))))]


def analyse(raw: bytes) -> dict:
    """Compute antenna metrics from the raw NMEA capture."""
    cn0 = collections.defaultdict(list)
    nsv = collections.defaultdict(list)
    ant = collections.Counter()
    qual = collections.Counter()
    used, hdop, gst = [], [], []
    counts = collections.Counter()
    for name, f in valid_sentences(raw):
        counts[name] += 1
        if name.endswith("GSV") and len(f) >= 4:
            sig = SIG.get(name[:2], {}).get(f[-1], f"{name[:2]} sig{f[-1]}")
            for i in range(3, len(f) - 4, 4):
                if f[i + 3].strip().isdigit():
                    cn0[sig].append(int(f[i + 3]))
            if f[0] == f[1] and f[2].isdigit():
                nsv[sig].append(int(f[2]))
        elif name == "ANTSTAT":
            ant[",".join(f[:2])] += 1
        elif name.endswith("GGA") and len(f) > 7:
            qual[f[5]] += 1
            if f[6].isdigit():
                used.append(int(f[6]))
            try:
                hdop.append(float(f[7]))
            except ValueError:
                pass
        elif name.endswith("GST") and len(f) > 7:
            try:
                gst.append((float(f[5]), float(f[6]), float(f[7])))
            except ValueError:
                pass
    sigs = {}
    for k in sorted(cn0):
        v = cn0[k]
        sigs[k] = {"sv_median": st.median(nsv[k]) if nsv[k] else None, "samples": len(v),
                   "cn0_min": min(v), "cn0_p10": pct(v, 10), "cn0_median": st.median(v), "cn0_p90": pct(v, 90),
                   "cn0_max": max(v), "pct_ge35": round(100 * sum(x >= 35 for x in v) / len(v), 1),
                   "pct_lt25": round(100 * sum(x < 25 for x in v) / len(v), 1)}
    allv = [x for v in cn0.values() for x in v]
    return {
        "antstat": dict(ant), "signals": sigs,
        "cn0_all_median": st.median(allv) if allv else None,
        "gga_quality": dict(qual),
        "sv_used_min_median_max": [min(used), st.median(used), max(used)] if used else None,
        "hdop_median": st.median(hdop) if hdop else None,
        "gst_std_lat_lon_alt_m_median": [round(st.median(g[i] for g in gst), 3) for i in range(3)] if gst else None,
        "sentences_valid": dict(counts),
    }


def main():
    """Configure rover NMEA output, capture for --duration s, write raw.bin + summary.json, print summary."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", required=True, help="antenna name, used in the output dir")
    ap.add_argument("--duration", type=float, default=30.0, help="capture time after setup [s]")
    ap.add_argument("--url", default="rfc2217://localhost:4102")
    a = ap.parse_args()
    t0 = datetime.now(timezone.utc)
    out = ROOT / "adum" / "results" / "rover_ant" / f"{a.label}_{t0:%Y%m%dT%H%M%SZ}"
    out.mkdir(parents=True, exist_ok=True)
    s = serial.serial_for_url(a.url, baudrate=115200, timeout=0.2)
    setup_rx = b""
    for b in SETUP:  # replies arrive 1-3 s late: 1.5 s spacing
        s.write(cmd(b))
        t = time.time()
        while time.time() - t < 1.5:
            setup_rx += s.read(4096)
    time.sleep(1.0)
    s.reset_input_buffer()
    rx = b""
    t = time.time()
    while time.time() - t < a.duration:
        rx += s.read(4096)
    s.close()
    (out / "raw.bin").write_bytes(rx)
    res = analyse(rx)
    res.update({"label": a.label, "start_utc": t0.isoformat(timespec="seconds"), "duration_s": a.duration,
                "bytes": len(rx), "setup_ok": setup_rx.count(b"$OK"), "setup_fail": setup_rx.count(b"$Fail"),
                "setup_cmds": SETUP})
    (out / "summary.json").write_text(json.dumps(res, indent=1))
    print(f"Antenna '{a.label}', {a.duration:.0f} s, receiver set-up: {res['setup_ok']} of {len(SETUP)} commands OK, {res['setup_fail']} refused")
    print("\nSignal strength CN0 [dB-Hz] (above 35 = good, below 25 = weak)")
    print(f"  {'signal':9s} {'satellites':>10s} {'typical':>8s} {'lowest':>7s} {'highest':>8s} {'good':>7s} {'weak':>7s}")
    for k, v in res["signals"].items():
        print(f"  {k:9s} {v['sv_median'] or '-':>10} {v['cn0_median']:>8} {v['cn0_min']:>7} {v['cn0_max']:>8} "
              f"{v['pct_ge35']:>5.0f} % {v['pct_lt25']:>5.0f} %")
    if not res["signals"]:
        print("  no satellite signals received")
    used, gst = res["sv_used_min_median_max"], res["gst_std_lat_lon_alt_m_median"]
    qual = {"0": "no position", "1": "standalone", "2": "differential", "4": "RTK fixed", "5": "RTK float"}
    print(f"\n  All signals      typical {res['cn0_all_median'] or '-'} dB-Hz")
    print(f"  Antenna status   {', '.join(f'{k} ({n} times)' for k, n in res['antstat'].items()) or 'not reported'}")
    print(f"  Position type    {', '.join(f'{qual.get(k, k)} ({n} times)' for k, n in res['gga_quality'].items()) or '-'}")
    print(f"  Satellites used  {f'{used[1]:.0f} typical, {used[0]} to {used[2]}' if used else '-'}")
    print(f"  HDOP             {res['hdop_median'] or '-'}")
    print(f"  Accuracy (1 sd)  {f'latitude {gst[0]} m, longitude {gst[1]} m, height {gst[2]} m' if gst else '-'}")
    print(f"\nFiles: {out}")


if __name__ == "__main__":
    main()
