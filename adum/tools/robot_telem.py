#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Read robot telemetry (MAVLink STATUSTEXT RV/RP/RA/RL from components/adum_rtk_rover) on the PC dongle (or base) USB port.

Usage: uv run adum/tools/robot_telem.py [node|port, default gnd = PC dongle] [--duration s] [--out dir]
The node writes everything it receives over the radio to its USB-Serial/JTAG port; the base log comes as STATUSTEXT chunks
(usb_log.RadioLog) through the dongle, or as plain ESP log text on the base's own port.
This tool extracts MAVLink 2 STATUSTEXT (msgid 253, CRC_EXTRA 83) lines with prefix RV/RP/RA/RL/RT (robot) and the
ESP log lines with tag rtk_base (base status); everything else is ignored. GPS_RTCM_DATA (233) is skipped.
Port opened with DTR/RTS low (no C3 reset), see usb_log.py. Output: stdout (one line per update),
<out>/raw.bin, telemetry.jsonl, base.log, summary.json. Default out: adum/results/rtk_rover/telem_<UTC>/.
Robot lines: RV fix/carrier/diffSoln/sv/hAcc/vAcc/pDOP/PVT age/PVT Hz; RP lat/lon/hMSL; RA age [s] per RTCM type; RL link counters + RSSI (ra air, rg gnd [dBm], l gnd rx lost);
RT UART TX probe (tx sent, rep replies, last reply text) + uptime.
"""
import argparse
import json
import re
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
from usb_log import ANSI, LINE, RadioLog, resolve_port  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
STATUSTEXT, CRC_EXTRA = 253, 83
PREFIXES = ("RV", "RP", "RA", "RL", "RT")
NODE_PREFIXES = ("LK", "BS")                                # link reports (all nodes), base status: printed, not robot data
WARN_S = 5.0
RADIO_LOG = RadioLog()
BASE_TAG = re.compile(r"^[IWEDV] \(\d+\) rtk_base: ")


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX as used by MAVLink."""
    for b in data:
        b ^= crc & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        crc = ((crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)) & 0xFFFF
    return crc


def extract(buf: bytearray):
    """Pull valid STATUSTEXT frames out of buf. Returns (frames [(sysid, compid, severity, text)], residue bytes).
    Bytes of a possibly incomplete frame at the end stay in buf."""
    frames, rest = [], bytearray()
    i = 0
    while i < len(buf):
        if buf[i] != 0xFD:
            rest.append(buf[i])
            i += 1
            continue
        if len(buf) - i < 12:                       # header(10) + crc(2) minimum: wait for more
            break
        ln, incompat = buf[i + 1], buf[i + 2]
        total = 10 + ln + 2 + (13 if incompat & 1 else 0)
        msgid = buf[i + 7] | buf[i + 8] << 8 | buf[i + 9] << 16
        if ln > 255 or incompat & ~1 or msgid > 0xFFFF:
            rest.append(buf[i]); i += 1; continue
        if len(buf) - i < total:
            if total <= 280 and msgid in (STATUSTEXT, 233):   # plausible frame still arriving (233 = skipped, not decoded)
                break
            rest.append(buf[i]); i += 1; continue
        body = bytes(buf[i + 1:i + 10 + ln])
        want = buf[i + 10 + ln] | buf[i + 11 + ln] << 8
        if msgid == STATUSTEXT and crc16(bytes([CRC_EXTRA]), crc16(body)) == want:
            pl = bytes(buf[i + 10:i + 10 + ln]).ljust(54, b"\0")
            text = pl[1:51].split(b"\0")[0].decode("latin-1")
            if any(pl[51:53]):                      # id != 0: chunk of a base log line -> back into the text stream
                rest += RADIO_LOG.feed(buf[i + 6], pl)
            else:
                frames.append((buf[i + 5], buf[i + 6], pl[0], text))
            i += total
            continue
        rest.append(buf[i]); i += 1
    del buf[:i]
    return frames, bytes(rest)


def parse_line(t: str) -> dict:
    """Parse one robot line into fields (best effort; raw text is always kept)."""
    p = t.split()
    d: dict = {"kind": p[0] if p else ""}
    try:
        if p[0] == "RV":
            if p[1] == "none":
                d["rx_bytes"] = int(p[2][3:])
            else:
                o = 3
                if re.match(r"d\d$", p[3]):
                    d["diff_soln"] = int(p[3][1:])
                    o = 4
                d.update(fix=p[1], carr=p[2], sv=int(p[o][2:]), h_acc_m=float(p[o + 1][1:]), v_acc_m=float(p[o + 2][1:]),
                         pdop=float(p[o + 3][1:]), pvt_age_s=float(p[o + 4][1:]), pvt_hz=int(p[o + 5][:-2]))
        elif p[0] == "RP":
            d.update(lat_deg=float(p[1]), lon_deg=float(p[2]), hmsl_m=float(p[3]))
        elif p[0] == "RA":
            d["age_s"] = {k: (None if v == ">99" else float(v)) for k, v in (x.split(":") for x in p[1:])}
        elif p[0] == "RT":
            for x in p[1:]:
                if x.startswith("last:"):
                    d["probe_last"] = x[5:]
                else:
                    m = re.match(r"([a-z]+)(\d+)$", x)
                    d[{"tx": "probe_tx", "rep": "probe_rep", "up": "uptime_s"}[m.group(1)]] = int(m.group(2))
        elif p[0] == "RL":
            for x in p[1:]:
                m = re.match(r"([a-z]+)(-?[\d.]+)$", x)
                d[{"f": "frames", "c": "crc_fail", "i": "incomplete", "s": "stale", "u": "uart_full", "q": "q_full",
                   "g": "max_gap_s", "up": "uptime_s", "ra": "rssi_air_dbm", "rg": "rssi_gnd_dbm",
                   "l": "gnd_rx_lost"}[m.group(1)]] = float(m.group(2)) if "." in m.group(2) else int(m.group(2))
    except (IndexError, ValueError, KeyError, AttributeError):
        d["parse_error"] = True
    return d


def main() -> None:
    """Read the port, print/save robot telemetry and base status."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", nargs="?", default="gnd")
    ap.add_argument("--duration", type=float, default=0, help="seconds (0 = until Ctrl-C)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    out = a.out or ROOT / "adum" / "results" / "rtk_rover" / f"telem_{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}"
    out.mkdir(parents=True, exist_ok=True)
    s = serial.Serial(resolve_port(a.target), 460800, timeout=0.2)
    try:                                            # RTS before DTR, see usb_log.py (no reset)
        s.rts = False
        s.dtr = False
    except (OSError, serial.SerialException):
        pass
    raw, jl, bl = (out / "raw.bin").open("wb"), (out / "telemetry.jsonl").open("w"), (out / "base.log").open("w")
    t0 = time.monotonic()
    end = t0 + a.duration if a.duration else None
    buf, text = bytearray(), b""
    counts = {k: 0 for k in PREFIXES}
    other_statustext = base_lines = 0
    last: dict = {}
    sysids: set = set()
    last_rx, max_gap, last_warn = None, 0.0, 0.0
    print(f"robot_telem: {s.port} -> {out}", flush=True)
    try:
        while end is None or time.monotonic() < end:
            data = s.read(4096)
            now = time.monotonic()
            if data:
                raw.write(data)
                buf += data
                frames, rest = extract(buf)
                text = (text + rest)[-8192:]
                for sysid, compid, sev, t in frames:
                    if t.startswith(NODE_PREFIXES):
                        jl.write(json.dumps({"t_s": round(now - t0, 3), "sysid": sysid, "text": t}) + "\n")
                        print(f"{now - t0:7.1f}s [{sysid}] {t}", flush=True)
                        continue
                    if not t.startswith(PREFIXES):
                        other_statustext += 1
                        continue
                    if last_rx is not None:
                        max_gap = max(max_gap, now - last_rx)
                    last_rx, last_warn = now, now
                    sysids.add(sysid)
                    d = parse_line(t)
                    counts[d["kind"]] += 1
                    last[d["kind"]] = d
                    rec = {"t_s": round(now - t0, 3), "utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                           "sysid": sysid, "text": t, **d}
                    jl.write(json.dumps(rec) + "\n")
                    jl.flush()
                    print(f"{now - t0:7.1f}s [{sysid}] {t}", flush=True)
                *lines, text = text.split(b"\n")
                for ln in lines:
                    m = LINE.search(ANSI.sub("", ln.decode("latin-1")).replace("\r", ""))
                    if m and BASE_TAG.match(m.group(0)):
                        line = "".join(c for c in m.group(0) if c.isprintable())
                        base_lines += 1
                        bl.write(f"{now - t0:.1f} {line}\n")
                        bl.flush()
                        print(f"{now - t0:7.1f}s BASE {line}", flush=True)
            ref = last_rx if last_rx is not None else t0
            if now - ref > WARN_S and now - last_warn > WARN_S:
                last_warn = now
                print(f"{now - t0:7.1f}s WARN telemetry age {now - ref:.0f} s (no robot STATUSTEXT)", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        dur = time.monotonic() - t0
        if last_rx is not None:
            max_gap = max(max_gap, time.monotonic() - last_rx)   # includes outage at the end
        summary = {"port": s.port, "duration_s": round(dur, 1), "robot_lines": counts, "other_statustext": other_statustext,
                   "base_lines": base_lines, "robot_sysids": sorted(sysids), "raw_bytes": raw.tell(),
                   "max_telemetry_gap_s": round(max_gap, 1) if last_rx is not None else None,
                   "probe_replies": last.get("RT", {}).get("probe_rep"), "probe_sent": last.get("RT", {}).get("probe_tx"),
                   "probe_last": last.get("RT", {}).get("probe_last"),
                   "rssi_air_dbm": last.get("RL", {}).get("rssi_air_dbm"), "rssi_gnd_dbm": last.get("RL", {}).get("rssi_gnd_dbm"),
                   "last": last}
        (out / "summary.json").write_text(json.dumps(summary, indent=1))
        print(f"done {dur:.0f} s: robot lines {sum(counts.values())} (max gap {summary['max_telemetry_gap_s']} s), "
              f"base lines {base_lines}, summary {out / 'summary.json'}", flush=True)


if __name__ == "__main__":
    main()
