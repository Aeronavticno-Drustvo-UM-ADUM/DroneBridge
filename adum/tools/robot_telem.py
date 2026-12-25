#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Live status of all nodes (robots, bases, radio links) in plain words; --lines prints the coded lines instead.

Reads robot telemetry (MAVLink STATUSTEXT RV/RP/RA/RL from components/adum_rtk_rover) on the PC dongle (or base) USB port.

Usage: uv run adum/tools/robot_telem.py [node|port, default gnd = PC dongle] [--duration s] [--out dir]
The node writes everything it receives over the radio to its USB-Serial/JTAG port; the base log comes as STATUSTEXT chunks
(usb_log.RadioLog) through the dongle, or as plain ESP log text on the base's own port.
This tool extracts MAVLink 2 STATUSTEXT (msgid 253, CRC_EXTRA 83) lines with prefix RV/RP/RA/RL/RT (robot) and the
ESP log lines with tag rtk_base (base status); everything else is ignored. GPS_RTCM_DATA (233) is skipped.
Port opened with DTR/RTS low (no C3 reset), see usb_log.py. Output: live screen (redirected: a text block every 10 s),
<out>/raw.bin, telemetry.jsonl, base.log, summary.json. Default out: adum/results/rtk_rover/telem_<UTC>/.
Coded lines (--lines and telemetry.jsonl): RV fix/carrier/diffSoln/sv/hAcc/vAcc/pDOP/PVT age/PVT Hz; RP lat/lon/hMSL; RA age [s] per RTCM type; RL link counters + RSSI (ra air, rg gnd [dBm], l gnd rx lost);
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
from telem_view import LiveView, Screen, parse_line  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
STATUSTEXT, CRC_EXTRA = 253, 83
PREFIXES = ("RV", "RP", "RA", "RL", "RT")
NODE_PREFIXES = ("LK", "NU", "BS")                          # link and channel reports (all nodes), base status: printed, not robot data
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


def main() -> None:
    """Read the port, print/save robot telemetry and base status."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", nargs="?", default="gnd")
    ap.add_argument("--duration", type=float, default=0, help="seconds (0 = until Ctrl-C)")
    ap.add_argument("--lines", action="store_true", help="print every coded telemetry line and the base log (for debugging)")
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
    view, screen = LiveView("ADUM live status"), None if a.lines else Screen()

    def coded(msg: str) -> None:
        """Print a coded line (--lines only)."""
        if a.lines:
            print(msg, flush=True)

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
                    view.feed(sysid, t, now)
                    if t.startswith(NODE_PREFIXES):
                        jl.write(json.dumps({"t_s": round(now - t0, 3), "sysid": sysid, "text": t}) + "\n")
                        coded(f"{now - t0:7.1f}s [{sysid}] {t}")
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
                    coded(f"{now - t0:7.1f}s [{sysid}] {t}")
                *lines, text = text.split(b"\n")
                for ln in lines:
                    m = LINE.search(ANSI.sub("", ln.decode("latin-1")).replace("\r", ""))
                    if m and BASE_TAG.match(m.group(0)):
                        line = "".join(c for c in m.group(0) if c.isprintable())
                        base_lines += 1
                        bl.write(f"{now - t0:.1f} {line}\n")
                        bl.flush()
                        coded(f"{now - t0:7.1f}s BASE {line}")
                        if line[0] in "EW":
                            view.event("base: " + line.split("rtk_base: ", 1)[1])
            if screen:
                screen.draw(view.lines(now), now)
            ref = last_rx if last_rx is not None else t0
            if now - ref > WARN_S and now - last_warn > WARN_S:
                last_warn = now
                coded(f"{now - t0:7.1f}s WARN telemetry age {now - ref:.0f} s (no robot STATUSTEXT)")
    except KeyboardInterrupt:
        pass
    finally:
        if screen:
            screen.close(view.lines(time.monotonic()))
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
        print(f"Recorded {dur:.0f} s. Longest time without robot data: {summary['max_telemetry_gap_s'] or '-'} s. Files: {out}", flush=True)


if __name__ == "__main__":
    main()
