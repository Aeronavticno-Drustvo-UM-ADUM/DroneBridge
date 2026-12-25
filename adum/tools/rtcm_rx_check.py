#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""Receive MAVLink GPS_RTCM_DATA on a node's USB port, reassemble the RTCM3 frames and check them.

Usage: uv run adum/tools/rtcm_rx_check.py <node|port> [--duration 15] [--out dir]
  node  name from adum/nodes/nodes.toml (e.g. robot); port = a device path.
Prints per RTCM type: count, rate/s, CRC fails; incomplete / out-of-order fragment sets; other MAVLink msgids; bytes/s;
largest gap between complete RTCM frames. Writes summary.json, rtcm.bin (CRC-valid frames) (default dir adum/results/rtcm_espnow/<UTC>/).
"""
import argparse
import json
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import link_test as lt  # noqa: E402  (Mav2Parser, crc24q, RtcmReassembler, open_port, resolve_ports, MSG_NAME)

ADUM = lt.ADUM


def check_frames(buf: bytes):
    """Yield (type|None, crc_ok) for the RTCM3 frame in buf (one reassembled GPS_RTCM_DATA message)."""
    if len(buf) < 6 or buf[0] != 0xD3:
        return None, False
    n = ((buf[1] & 3) << 8 | buf[2]) + 6
    if n != len(buf):
        return None, False
    ok = lt.crc24q(buf[:-3]) == int.from_bytes(buf[-3:], "big")
    return (buf[3] << 4 | buf[4] >> 4), ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("node")
    ap.add_argument("--duration", type=float, default=15.0, help="capture time [s]")
    ap.add_argument("--out", help="output dir (default adum/results/rtcm_espnow/<UTC>)")
    a = ap.parse_args()
    dev = a.node if a.node.startswith("/dev/") else lt.resolve_ports([a.node])[a.node]
    out = Path(a.out) if a.out else ADUM / "results" / "rtcm_espnow" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out.mkdir(parents=True, exist_ok=True)

    ser = lt.open_port(dev)
    parser, rea = lt.Mav2Parser(), lt.RtcmReassembler()
    cnt, crc_fail, bad_len = Counter(), Counter(), 0
    other, incomplete, ooo, nbytes, mav_bad = Counter(), 0, 0, 0, 0
    last_seq, last_frag = None, -1
    times, gaps_max, t_prev, gap_at = [], 0.0, None, 0.0
    rtcm_log = []
    raw = bytearray()   # CRC-valid reassembled RTCM3 frames, concatenated (for pyrtcm decoding)
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.duration:
        data = ser.read(4096)
        nbytes += len(data)
        now = time.monotonic() - t0
        for msgid, _sys, _comp, _seq, payload, crc_ok in parser.feed(data):
            if msgid != 233:
                other[lt.MSG_NAME.get(msgid, msgid)] += 1
                continue
            if crc_ok is False:
                mav_bad += 1
                continue
            p = payload.ljust(182, b"\0")
            flags = p[0]
            if flags & 1:   # fragment bookkeeping before the reassembler consumes it
                seq, frag = flags >> 3, (flags >> 1) & 3
                if seq != last_seq:
                    if last_seq is not None and rea.parts and frag == 0:
                        incomplete += 1   # previous set never completed
                    elif frag != 0:
                        ooo += 1          # new set that does not start at fragment 0
                elif frag != last_frag + 1:
                    ooo += 1
                last_seq, last_frag = seq, frag
            msg = rea.add(payload)
            if msg is None:
                continue
            typ, ok = check_frames(bytes(msg))
            if typ is None:
                bad_len += 1
                continue
            cnt[typ] += 1
            crc_fail[typ] += 0 if ok else 1
            if ok:
                raw += msg
            rtcm_log.append((round(now, 3), typ, len(msg), ok))
            if t_prev is not None and now - t_prev > gaps_max:
                gaps_max, gap_at = now - t_prev, t_prev
            t_prev = now
    ser.close()
    dur = a.duration
    total = sum(cnt.values())
    print(f"Corrections received in {dur:.0f} s: {total} messages ({nbytes / dur:.0f} bytes/s on the port)\n")
    print(f"  {'RTCM type':<10s} {'messages':>8s} {'per second':>11s} {'damaged':>8s}")
    for t in sorted(cnt):
        print(f"  {t:<10} {cnt[t]:>8} {cnt[t] / dur:>11.2f} {crc_fail[t]:>8}")
    print(f"\n  Incomplete {incomplete}, out of order {ooo}, wrong length {bad_len}, damaged radio messages {mav_bad}")
    print(f"  Longest gap {gaps_max:.2f} s (after {gap_at:.1f} s)")
    print(f"  Other messages: {', '.join(f'{k} {n}x' for k, n in other.items()) or 'none'}")
    summary = {"port": dev, "duration_s": dur, "rtcm_frames": total, "bytes_per_s": nbytes / dur,
               "per_type": {str(t): {"count": cnt[t], "rate_per_s": cnt[t] / dur, "crc_fail": crc_fail[t]} for t in sorted(cnt)},
               "incomplete_sets": incomplete, "out_of_order": ooo, "length_mismatch": bad_len, "mavlink_crc_fail": mav_bad,
               "max_gap_s": gaps_max, "max_gap_at_s": gap_at, "other_msgids": dict(other)}
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    (out / "rtcm_frames.json").write_text(json.dumps(rtcm_log))
    (out / "rtcm.bin").write_bytes(raw)
    print(f"\nFiles: {out}")


if __name__ == "__main__":
    main()
