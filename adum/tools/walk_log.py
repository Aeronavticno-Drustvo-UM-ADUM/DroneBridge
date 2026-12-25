#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Walk test logger: carry the rover around, watch a human-readable status line, log everything for later analysis.

Usage: uv run adum/tools/walk_log.py [node|port, default gnd = PC dongle] [--out dir] [--duration s]
  Type a note + Enter at any time (e.g. "at gate") -> stored as a MARK with time and position. Ctrl-C ends the test.

Reads the PC dongle USB port (DTR/RTS low, no reset; nothing else may hold the port, e.g. gnss_tunnel.py).
One status line per robot telemetry cycle (2 s):
  time | RTK mode | hAcc | satellites | RTCM age per type (s since last frame) + frames | link RSSI robot/base + rating | distance to base | warnings
Files in <out> (default adum/results/rtk_rover/walk_<UTC>/), written continuously (flushed per line):
  raw.bin          every byte received on the port
  telemetry.jsonl  every robot STATUSTEXT line, parsed (robot_telem.parse_line)
  esp.log          every ESP log text line from the base node
  status.csv       one row per status line (what the screen shows)
  events.log       mode changes, link outages, warnings, MARK notes
  summary.json     written at the end: time per RTK mode, link stats, max distance per mode
Link (DroneBridge ESP-NOW): RSSI base -> robot (RTCM path, from the robot's LK report; column
rssi_rtcm_dbm) and robot <-> PC dongle (rssi_robot_dbm / rssi_base_dbm), RTCM frames/CRC/incomplete/stale/gap at the robot, robot->base packets
lost (base seq-gap counter, per 2 s), rover UART / robot queue full. Not available: noise floor, base->robot packet loss.
RSSI rating ASSUMPTION (ESP-NOW 1 Mbit/s, own bench/outdoor experience): >= -70 good, -70..-80 ok, -80..-88 weak, < -88 bad.
Expected RTCM frames per 2 s cycle = 2 x number of RTCM types seen (ASSUMPTION: base outputs every type at 1 Hz).
"""
import argparse
import csv
import json
import math
import re
import sys
import threading
import time
from datetime import UTC, datetime
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
from adum_ctl import parse_lk
from robot_telem import PREFIXES, extract, parse_line
from usb_log import ANSI, LINE, node_id, resolve_port

ROOT = Path(__file__).resolve().parents[2]
NO_DATA_S = 5.0
BASE_PVT = re.compile(r"NAV-PVT fixType=(\d+) numSV=(\d+) hAcc=(\d+) mm lat=(-?[\d.]+) lon=(-?[\d.]+)")
G, Y, R, B, N = "\033[32m", "\033[33m", "\033[31m", "\033[1m", "\033[0m"
MODE_COLOR = {"FIXED": G, "FLOAT": Y}
CSV_COLS = ["utc", "t_s", "mode", "fix", "carr", "sv", "h_acc_m", "v_acc_m", "pdop", "pvt_hz", "lat_deg", "lon_deg",
            "hmsl_m", "dist_m", "rtcm_age_max_s", "rtcm_ages_s", "rtcm_frames", "rtcm_expected", "crc_fail", "incomplete", "stale",
            "max_gap_s", "rssi_rtcm_dbm", "rssi_robot_dbm", "rssi_base_dbm", "rssi_rating", "uart_full", "q_full", "to_base_lost", "gnd_lost_total", "robot_uptime_s", "warnings"]


def utc() -> str:
    return datetime.now(UTC).isoformat(timespec="milliseconds")


def rssi_rating(dbm) -> str:
    if dbm is None or dbm <= -127 or dbm >= 0:
        return "none"
    return "good" if dbm >= -70 else "ok" if dbm >= -80 else "weak" if dbm >= -88 else "bad"


def dist_m(lat1, lon1, lat2, lon2) -> float:
    """Horizontal distance [m], equirectangular (fine for < 10 km)."""
    k = math.pi / 180
    x = (lon2 - lon1) * k * math.cos((lat1 + lat2) / 2 * k)
    return 6371000.0 * math.hypot(x, (lat2 - lat1) * k)


def mode_of(rv: dict) -> str:
    if not rv or "carr" not in rv:
        return "NO-PVT"
    if rv["carr"] in ("FIX", "FIXED"):
        return "FIXED"
    if rv["carr"] in ("FLT", "FLOAT"):
        return "FLOAT"
    return "NO-RTK" if rv.get("fix") not in ("NONE", "NOFIX", None) else "NO-FIX"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", nargs="?", default="gnd", help="node name in nodes.toml or /dev path (default gnd)")
    ap.add_argument("--robot", help="robot node name (nodes.toml); default: the first robot heard")
    ap.add_argument("--base", default="base", help="base node name whose RSSI at the robot is shown")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--duration", type=float, default=0, help="seconds (0 = until Ctrl-C)")
    a = ap.parse_args()
    out = a.out or ROOT / "adum" / "results" / "rtk_rover" / f"walk_{datetime.now(UTC):%Y%m%dT%H%M%SZ}"
    out.mkdir(parents=True, exist_ok=True)
    s = serial.Serial(resolve_port(a.target), 460800, timeout=0.2)
    try:
        s.rts = False
        s.dtr = False
    except (OSError, serial.SerialException):
        pass
    raw = (out / "raw.bin").open("wb")
    jl = (out / "telemetry.jsonl").open("w")
    esp = (out / "esp.log").open("w")
    ev = (out / "events.log").open("w")
    sf = (out / "status.csv").open("w", newline="")
    cw = csv.DictWriter(sf, CSV_COLS)
    cw.writeheader()

    t0 = time.monotonic()

    def event(msg: str, color: str = "") -> None:
        line = f"{utc()[11:19]} {msg}"
        ev.write(f"{utc()} {msg}\n")
        ev.flush()
        print(f"{color}{B}>> {line}{N}", flush=True)

    notes: list = []
    threading.Thread(target=lambda: [notes.append(x.strip()) for x in sys.stdin], daemon=True).start()

    buf, text = bytearray(), b""
    robot, base_id = (node_id(a.robot) if a.robot else None), str(node_id(a.base))
    cur: dict = {}                  # latest parsed robot line per kind
    base_pos = None
    mode, mode_since = None, None
    mode_time = {}
    last_rx = None
    outage = False
    stats = {"cycles": 0, "rtcm_frames": 0, "rtcm_expected": 0, "crc_fail": 0, "incomplete": 0, "stale": 0, "uart_full": 0, "q_full": 0, "to_base_lost": 0, "_l_prev": None,
             "max_gap_s": 0.0, "rssi_robot_min": None, "rssi_base_min": None, "max_dist_m": {}, "outages": 0,
             "max_outage_s": 0.0, "marks": 0}
    end = t0 + a.duration if a.duration else None
    print(f"{B}walk_log{N}: {s.port} -> {out}\nType a note + Enter to mark a spot. Ctrl-C to stop.\n", flush=True)
    event("START")
    try:
        while end is None or time.monotonic() < end:
            data = s.read(4096)
            now = time.monotonic()
            while notes:
                n = notes.pop(0)
                rp = cur.get("RP", {})
                stats["marks"] += 1
                event(f"MARK '{n}' mode={mode} lat={rp.get('lat_deg')} lon={rp.get('lon_deg')}", Y)
            if data:
                raw.write(data)
                raw.flush()
                buf += data
                frames, rest = extract(buf)
                text = (text + rest)[-8192:]
                for sysid, _compid, _sev, t in frames:
                    if t.startswith("LK") and sysid == robot:
                        for peer, rssi, _lost, _exp in parse_lk(t):
                            if peer == base_id:
                                cur["rtcm_rssi"] = rssi
                        continue
                    if not t.startswith(PREFIXES):
                        continue
                    if robot is None:
                        robot = sysid
                        event(f"ROBOT id {robot}")
                    if sysid != robot:
                        continue
                    d = parse_line(t)
                    jl.write(json.dumps({"t_s": round(now - t0, 3), "utc": utc(), "sysid": sysid, "text": t, **d}) + "\n")
                    jl.flush()
                    if outage:
                        outage = False
                        gap = now - last_rx
                        stats["max_outage_s"] = max(stats["max_outage_s"], gap)
                        event(f"LINK BACK after {gap:.0f} s", G)
                    last_rx = now
                    cur[d["kind"]] = d
                    if d["kind"] == "RT":            # last line of a 2 s cycle -> status
                        show(cur, base_pos, now - t0, cw, sf, stats)
                        m = mode_of(cur.get("RV"))
                        if m != mode:
                            if mode is not None:
                                mode_time[mode] = mode_time.get(mode, 0) + now - mode_since
                                event(f"MODE {mode} -> {m}", MODE_COLOR.get(m, R))
                            mode, mode_since = m, now
                *lines, text = text.split(b"\n")
                for ln in lines:
                    mm = LINE.search(ANSI.sub("", ln.decode("latin-1")).replace("\r", ""))
                    if not mm:
                        continue
                    line = "".join(c for c in mm.group(0) if c.isprintable())
                    esp.write(f"{utc()} {line}\n")
                    esp.flush()
                    p = BASE_PVT.search(line)
                    if p:
                        base_pos = (float(p.group(4)), float(p.group(5)))
                    if line.startswith(("E ", "W ")):
                        event(f"BASE {line}", R)
            ref = last_rx if last_rx is not None else t0
            if not outage and now - ref > NO_DATA_S:
                outage = True
                stats["outages"] += 1
                event(f"NO DATA FROM ROBOT for {now - ref:.0f} s (link lost or robot off)", R)
    except KeyboardInterrupt:
        pass
    finally:
        now = time.monotonic()
        if mode is not None:
            mode_time[mode] = mode_time.get(mode, 0) + now - mode_since
        if outage and last_rx is not None:
            stats["max_outage_s"] = max(stats["max_outage_s"], now - last_rx)
        event("STOP")
        dur = now - t0
        tot = sum(mode_time.values()) or 1
        summary = {"port": s.port, "duration_s": round(dur, 1), "raw_bytes": raw.tell(),
                   "mode_time_s": {k: round(v, 1) for k, v in mode_time.items()},
                   "mode_time_pct": {k: round(100 * v / tot, 1) for k, v in mode_time.items()},
                   "rtcm_frames_pct": round(100 * stats["rtcm_frames"] / stats["rtcm_expected"], 1) if stats["rtcm_expected"] else None,
                   "base_pos_deg": base_pos, **{k: (round(v, 1) if isinstance(v, float) else v) for k, v in stats.items() if not k.startswith("_")}}
        (out / "summary.json").write_text(json.dumps(summary, indent=1))
        print(f"\n{B}done{N} {dur:.0f} s, modes " + ", ".join(f"{k} {v} %" for k, v in summary["mode_time_pct"].items())
              + f", RTCM frames {summary['rtcm_frames_pct']} % of expected, robot data outages {stats['outages']}"
              f" (max {stats['max_outage_s']:.0f} s)\nfiles: {out}", flush=True)


def show(cur: dict, base_pos, t_s: float, cw, sf, stats: dict) -> None:
    """Print + log one status line from the latest RV/RP/RA/RL/RT lines."""
    rv, rp, ra, rl, rt = (cur.get(k, {}) for k in ("RV", "RP", "RA", "RL", "RT"))
    m = mode_of(rv)
    ages = [v for v in ra.get("age_s", {}).values()]
    age_max = None if not ages else (99.9 if None in ages else max(ages))
    exp = 2 * len(ages)
    ages_txt = " ".join(f"{k}:{'>99' if v is None else f'{v:.1f}'}" for k, v in sorted(ra.get("age_s", {}).items())) or "-"
    frames = rl.get("frames")
    dist = None
    if base_pos and "lat_deg" in rp:
        dist = dist_m(base_pos[0], base_pos[1], rp["lat_deg"], rp["lon_deg"])
    rr, rb = rl.get("rssi_air_dbm"), rl.get("rssi_gnd_dbm")
    rc_rssi = cur.get("rtcm_rssi")
    worst = min((x for x in ((rc_rssi,) if rc_rssi is not None else (rr, rb)) if x is not None and -127 < x < 0), default=None)
    rating = rssi_rating(worst)
    warn = []
    if age_max is not None and age_max > 2.0:
        warn.append(f"RTCM old {age_max:.0f}s")
    if frames is not None and exp and frames < exp:
        warn.append(f"RTCM lost {exp - frames}")
    l_now, l_prev = rl.get("gnd_rx_lost"), stats["_l_prev"]
    lost = None if l_now is None or l_prev is None else (l_now - l_prev if l_now >= l_prev else l_now)
    stats["_l_prev"] = l_now if l_now is not None else l_prev
    if lost:
        stats["to_base_lost"] += lost
        warn.append(f"robot->base pkts lost {lost}")
    for k, lab in (("crc_fail", "CRC"), ("incomplete", "incomplete"), ("stale", "stale"), ("uart_full", "rover UART full"),
                   ("q_full", "robot queue full")):
        if rl.get(k):
            warn.append(f"{lab} {rl[k]}")
    if rv.get("pvt_hz", 10) < 5:
        warn.append(f"PVT {rv.get('pvt_hz')} Hz")
    # stats
    stats["cycles"] += 1
    if frames is not None and exp:
        stats["rtcm_frames"] += min(frames, exp)
        stats["rtcm_expected"] += exp
    for k in ("crc_fail", "incomplete", "stale", "uart_full", "q_full"):
        stats[k] += rl.get(k, 0) or 0
    stats["max_gap_s"] = max(stats["max_gap_s"], rl.get("max_gap_s", 0) or 0)
    for k, v in (("rssi_robot_min", rr), ("rssi_base_min", rb)):
        if v is not None and -127 < v < 0:
            stats[k] = v if stats[k] is None else min(stats[k], v)
    if dist is not None:
        stats["max_dist_m"][m] = round(max(stats["max_dist_m"].get(m, 0), dist), 1)
    # screen
    c = MODE_COLOR.get(m, R)
    rc = {"good": G, "ok": G, "weak": Y}.get(rating, R)
    hacc = f"{rv['h_acc_m']:.3f} m" if "h_acc_m" in rv else "-"
    print(f"{datetime.now():%H:%M:%S}  {c}{B}{m:7s}{N} hAcc {hacc:>9s}  sats {rv.get('sv', '-'):>2}  | "
          f"RTCM age s {ages_txt}, frames {frames if frames is not None else '-'}/{exp}  | "
          f"RSSI base->robot {rc_rssi} dongle {rr}/{rb} dBm {rc}{rating:4s}{N}  | "
          f"dist {f'{dist:.0f} m' if dist is not None else '-':>6s}"
          + (f"  {R}{', '.join(warn)}{N}" if warn else ""), flush=True)
    cw.writerow({"utc": utc(), "t_s": round(t_s, 1), "mode": m, "fix": rv.get("fix"), "carr": rv.get("carr"),
                 "sv": rv.get("sv"), "h_acc_m": rv.get("h_acc_m"), "v_acc_m": rv.get("v_acc_m"), "pdop": rv.get("pdop"),
                 "pvt_hz": rv.get("pvt_hz"), "lat_deg": rp.get("lat_deg"), "lon_deg": rp.get("lon_deg"),
                 "hmsl_m": rp.get("hmsl_m"), "dist_m": round(dist, 1) if dist is not None else None,
                 "rtcm_age_max_s": age_max, "rtcm_ages_s": ages_txt, "rtcm_frames": frames, "rtcm_expected": exp,
                 "crc_fail": rl.get("crc_fail"), "incomplete": rl.get("incomplete"), "stale": rl.get("stale"),
                 "max_gap_s": rl.get("max_gap_s"), "rssi_rtcm_dbm": rc_rssi, "rssi_robot_dbm": rr, "rssi_base_dbm": rb, "rssi_rating": rating, "uart_full": rl.get("uart_full"), "q_full": rl.get("q_full"), "to_base_lost": lost,
                 "gnd_lost_total": rl.get("gnd_rx_lost"), "robot_uptime_s": rt.get("uptime_s"), "warnings": "; ".join(warn)})
    sf.flush()


if __name__ == "__main__":
    main()
