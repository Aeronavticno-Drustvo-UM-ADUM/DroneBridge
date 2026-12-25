#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""ADUM ESP-NOW link test with fake traffic (no GNSS, no robot, no FC needed).

The PC plays every endpoint through each node's data port (bench: native USB of the C3):
  gnd    = GCS + base: HEARTBEAT 1 Hz (sysid 255/190), fake RTCM3 frames wrapped in GPS_RTCM_DATA
           (MAVLink fragmentation rules), one burst per second (or spread with --spread)
  robot  = robot MCU: HEARTBEAT 1 Hz (sysid 2/1), fake ADUM_GPS_PVT (msg 13000, 59 B) at --pvt-hz
  aircraft (optional) = INAV: HEARTBEAT 1 Hz (sysid 1/1)
Every port also receives. All ports share one PC clock, so latency = receive time - send time
(send time is embedded in the payload). Fake RTCM frames carry a valid CRC-24Q and are reassembled
and CRC-checked at the receiver (end-to-end integrity).

Usage:
  uv run adum/tools/link_test.py --duration 60
  uv run adum/tools/link_test.py --nodes gnd,robot --duration 300 --spread
Output: adum/results/link_test/<UTC>/ summary.json, frames.csv; summary table on stdout.
Exit code: 0 = all paths delivered with loss <= --max-loss, 1 = check failed, 2 = setup error.
"""
import argparse
import csv
import glob
import json
import random
import statistics
import struct
import subprocess
import sys
import threading
import time
import tomllib
from datetime import datetime, timezone
from pathlib import Path

import serial

ADUM = Path(__file__).resolve().parents[1]

# MAVLink CRC_EXTRA of the messages this tool builds or checks
CRC_EXTRA = {0: 50, 109: 185, 233: 35, 13000: 116}
MSG_NAME = {0: "HEARTBEAT", 109: "RADIO_STATUS", 233: "GPS_RTCM_DATA", 13000: "ADUM_GPS_PVT"}
IDENT = {"gnd": (255, 190), "robot": (2, 1), "aircraft": (1, 1)}   # (sysid, compid) the PC uses per port



# ---------------------------------------------------------------- MAVLink 2 framing
def x25(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX as used by MAVLink."""
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def mav2_frame(msgid: int, payload: bytes, seq: int, sysid: int, compid: int) -> bytes:
    """Build a MAVLink 2 frame (no signing), trailing zero bytes of the payload truncated."""
    p = payload.rstrip(b"\x00") or b"\x00"
    hdr = struct.pack("<BBBBBBB", len(p), 0, 0, seq & 0xFF, sysid, compid, msgid & 0xFF) + \
        struct.pack("<H", msgid >> 8)
    crc = x25(bytes([CRC_EXTRA[msgid]]), x25(hdr + p))
    return b"\xFD" + hdr + p + struct.pack("<H", crc)


class Mav2Parser:
    """Byte-wise MAVLink 2 parser; yields (msgid, sysid, compid, seq, payload, crc_ok|None)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xFD")
            if i < 0:
                self.buf.clear()
                return out
            del self.buf[:i]
            if len(self.buf) < 10:
                return out
            ln, incompat = self.buf[1], self.buf[2]
            total = 10 + ln + 2 + (13 if incompat & 1 else 0)
            if len(self.buf) < total:
                return out
            frame = bytes(self.buf[:total])
            msgid = frame[7] | frame[8] << 8 | frame[9] << 16
            crc_ok = None
            if msgid in CRC_EXTRA:
                crc = x25(bytes([CRC_EXTRA[msgid]]), x25(frame[1:10 + ln]))
                crc_ok = crc == struct.unpack_from("<H", frame, 10 + ln)[0]
                if not crc_ok:            # resync one byte further
                    del self.buf[:1]
                    continue
            del self.buf[:total]
            out.append((msgid, frame[5], frame[6], frame[4], frame[10:10 + ln], crc_ok))


# ---------------------------------------------------------------- fake payloads
def crc24q(data: bytes) -> int:
    """RTCM3 CRC-24Q."""
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def fake_rtcm(msg_type: int, size: int, counter: int, t_ns: int) -> bytes:
    """RTCM3 frame of total length `size` B: type (12 bit), counter u32, send time ns u64, filler, CRC-24Q."""
    body_len = size - 6
    body = struct.pack(">H", msg_type << 4) + struct.pack(">IQ", counter, t_ns)
    body += bytes(random.getrandbits(8) for _ in range(body_len - len(body)))
    head = bytes([0xD3, (body_len >> 8) & 0x03, body_len & 0xFF])
    return head + body + crc24q(head + body).to_bytes(3, "big")


def rtcm_to_mavlink(rtcm: bytes, seq_id: int) -> list[bytes]:
    """GPS_RTCM_DATA payloads (flags, len, data[180]) per the MAVLink fragmentation rules."""
    if len(rtcm) <= 180:
        return [bytes([0, len(rtcm)]) + rtcm.ljust(180, b"\0")]
    chunks = [rtcm[i:i + 180] for i in range(0, len(rtcm), 180)]
    if len(chunks) > 4:
        raise ValueError("RTCM > 720 B not supported by this test")
    if len(rtcm) % 180 == 0 and len(chunks) < 4:
        chunks.append(b"")
    return [bytes([1 | (n << 1) | ((seq_id & 0x1F) << 3), len(c)]) + c.ljust(180, b"\0")
            for n, c in enumerate(chunks)]


class RtcmReassembler:
    """Rebuild RTCM messages from GPS_RTCM_DATA payloads; returns complete messages."""

    def __init__(self):
        self.seq, self.parts = None, {}

    def add(self, payload: bytes):
        payload = payload.ljust(182, b"\0")
        flags, ln, data = payload[0], payload[1], payload[2:2 + payload[1]]
        if not flags & 1:
            return data
        seq, frag = flags >> 3, (flags >> 1) & 3
        if seq != self.seq:
            self.seq, self.parts = seq, {}
        self.parts[frag] = data
        n = len(self.parts)
        if all(k in self.parts for k in range(n)) and (ln < 180 or n == 4):
            msg = b"".join(self.parts[k] for k in range(n))
            self.parts = {}
            return msg
        return None


def fake_pvt(t_ns: int, counter: int) -> bytes:
    """ADUM_GPS_PVT payload (59 B, wire order); time_usec = PC send time, lat = counter."""
    return struct.pack("<Q11iHBBBH", t_ns // 1000, counter, 145_000_000, 300_000, 350_000, 10, 20, -5,
                       9_000_000, 14, 20, 50, 120, 6, 18, 3, 12)


def heartbeat(node: str) -> bytes:
    """HEARTBEAT payload: GCS for gnd, otherwise a generic autopilot in STANDBY (never armed)."""
    if node == "gnd":
        return struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3)        # MAV_TYPE_GCS, AUTOPILOT_INVALID
    return struct.pack("<IBBBBB", 0, 10 if node == "robot" else 1, 0, 0, 3, 3)   # STANDBY


# ---------------------------------------------------------------- endpoints
def open_port(dev: str) -> serial.Serial:
    """Open a node data port with DTR and RTS low.

    On the C3 USB-Serial/JTAG, DTR/RTS drive GPIO9 and reset (RTS=1 with DTR=0 = reset). Linux raises both on
    open (harmless); clearing RTS before DTR never passes the reset state, so the running firmware is left alone.
    """
    s = serial.Serial(dev, 460800, timeout=0.005, write_timeout=1)
    s.rts = False   # RTS first: DTR=0 with RTS=1 resets the chip (tested 2026-12-21)
    s.dtr = False
    return s


def reset_to_app(dev: str) -> None:
    """Restart the C3 into the firmware: esptool enters the ROM bootloader, then a watchdog reset.

    A plain RTS reset after the USB bootloader ran leaves the C3 in download mode ("waiting for download").
    """
    subprocess.run(["esptool", "--chip", "esp32c3", "--port", dev, "--before", "default-reset",
                    "--after", "watchdog-reset", "chip-id"], check=True, capture_output=True)


class Port:
    """One node data port: writer helpers, reader thread, receive log."""

    def __init__(self, node: str, dev: str, t0: int):
        self.node, self.t0 = node, t0
        self.ser = open_port(dev)
        self.ser.reset_input_buffer()
        self.seq = 0
        self.lock = threading.Lock()
        self.rx = []            # (t_recv_ns, msgid, sysid, compid, payload)
        self.rx_bytes = 0
        self.stop = False
        threading.Thread(target=self._reader, daemon=True).start()

    def send(self, msgid: int, payload: bytes):
        """Send one MAVLink frame from this port's PC identity."""
        self.send_many([(msgid, payload)])

    def send_many(self, msgs, sysid=None, compid=None):
        """Send several frames in one write call."""
        if sysid is None:
            sysid, compid = IDENT[self.node]
        data = b""
        with self.lock:
            for msgid, p in msgs:
                data += mav2_frame(msgid, p, self.seq, sysid, compid)
                self.seq += 1
            self.ser.write(data)

    def _reader(self):
        parser = Mav2Parser()
        while not self.stop:
            data = self.ser.read(self.ser.in_waiting or 1)
            if not data:
                continue
            t = time.monotonic_ns()
            self.rx_bytes += len(data)
            for msgid, sysid, compid, seq, payload, ok in parser.feed(data):
                self.rx.append((t, msgid, sysid, compid, payload))


def resolve_ports(nodes):
    """Map node name -> /dev/serial/by-id path via nodes.toml usb_serial."""
    cfg = tomllib.load((ADUM / "nodes" / "nodes.toml").open("rb"))["nodes"]
    out = {}
    for n in nodes:
        hits = glob.glob(f"/dev/serial/by-id/*{cfg[n]['usb_serial']}*") if cfg[n]["usb_serial"] else []
        if len(hits) != 1:
            sys.exit(f"node {n}: port not found ({hits})")
        out[n] = hits[0]
    return out


def pct(values, q):
    """q-quantile (0..1) of a list, None if empty."""
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, int(round(q * (len(s) - 1))))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nodes", default="gnd,robot", help="comma list of gnd,robot,aircraft")
    ap.add_argument("--duration", type=float, default=60, help="s")
    ap.add_argument("--pvt-hz", type=float, default=10)
    ap.add_argument("--rtcm", default="1005:25,1074:170,1094:160,1124:230",
                    help="type:size_B per second; sizes vary +-15 %%")
    ap.add_argument("--spread", action="store_true", help="spread RTCM messages over the second")
    ap.add_argument("--max-loss", type=float, default=1.0, help="%% per stream for pass")
    ap.add_argument("--reset", action="store_true", help="restart all nodes into the firmware before the test")
    ap.add_argument("--settle", type=float, default=1.0, help="s to wait for late frames")
    a = ap.parse_args()

    nodes = a.nodes.split(",")
    devs = resolve_ports(nodes)
    if a.reset:
        for d in devs.values():
            reset_to_app(d)
        time.sleep(4.0)          # boot + USB re-enumeration
    t0 = time.monotonic_ns()
    ports = {n: Port(n, d, t0) for n, d in devs.items()}
    rtcm_set = [(int(t), int(s)) for t, s in (x.split(":") for x in a.rtcm.split(","))]
    sent = []   # (stream, sender, counter, t_send_ns, size_B)
    stop = threading.Event()
    time.sleep(0.5)

    def hb_loop():
        while not stop.is_set():
            for n, p in ports.items():
                p.send(0, heartbeat(n))
            stop.wait(1.0)

    def rtcm_loop():
        if "gnd" not in ports:
            return
        counter, seq_id = 0, 0
        nxt = time.monotonic()
        while not stop.is_set():
            for mtype, size in rtcm_set:
                if stop.is_set():
                    break
                sz = max(12, int(size * random.uniform(0.85, 1.15)))
                t = time.monotonic_ns()
                frame = fake_rtcm(mtype, sz, counter, t)
                ports["gnd"].send_many([(233, p) for p in rtcm_to_mavlink(frame, seq_id)])
                sent.append((f"rtcm{mtype}", "gnd", counter, t, sz))
                counter += 1
                seq_id = (seq_id + 1) & 0x1F
                if a.spread:
                    stop.wait(1.0 / len(rtcm_set))
            nxt += 1.0
            stop.wait(max(0.0, nxt - time.monotonic()))

    def pvt_loop():
        if "robot" not in ports:
            return
        counter, period = 0, 1.0 / a.pvt_hz
        nxt = time.monotonic()
        while not stop.is_set():
            t = time.monotonic_ns()
            ports["robot"].send(13000, fake_pvt(t, counter))
            sent.append(("pvt", "robot", counter, t, 59))
            counter += 1
            nxt += period
            stop.wait(max(0.0, nxt - time.monotonic()))

    threads = [threading.Thread(target=f, daemon=True) for f in (hb_loop, rtcm_loop, pvt_loop)]
    for th in threads:
        th.start()
    print(f"Link test, {a.duration:.0f} s, nodes: {', '.join(devs)}")
    time.sleep(a.duration)
    stop.set()
    time.sleep(a.settle)
    for p in ports.values():
        p.stop = True

    # ------------------------------------------------ evaluate
    run_dir = ADUM / "results" / "link_test" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    run_dir.mkdir(parents=True, exist_ok=True)
    recv = {}         # (stream, receiver) -> {counter: (t_recv, ok)}
    other = {}        # receiver -> {(msgname, sysid, compid): count}
    radio = {}        # receiver -> list of RADIO_STATUS dicts
    for n, p in ports.items():
        reasm = RtcmReassembler()
        for t, msgid, sysid, compid, payload in p.rx:
            if msgid == 233 and (sysid, compid) == IDENT["gnd"]:
                msg = reasm.add(payload)
                if msg:
                    ok = len(msg) > 6 and crc24q(msg[:-3]) == int.from_bytes(msg[-3:], "big")
                    mtype = msg[3] << 4 | msg[4] >> 4
                    counter, = struct.unpack_from(">I", msg, 5)
                    recv.setdefault((f"rtcm{mtype}", n), {})[counter] = (t, ok)
            elif msgid == 13000 and (sysid, compid) == IDENT["robot"]:
                pl = payload.ljust(59, b"\0")
                counter = struct.unpack_from("<i", pl, 8)[0]
                recv.setdefault(("pvt", n), {})[counter] = (t, True)
            elif msgid == 109:
                pl = payload.ljust(9, b"\0")
                rxerr, fixed, rssi, remrssi, txbuf, noise, remnoise = struct.unpack("<HHBBBBB", pl)
                radio.setdefault(n, []).append(dict(rssi=rssi, remrssi=remrssi, noise=noise,
                                                    remnoise=remnoise, rxerrors=rxerr, fixed=fixed, txbuf=txbuf))
            key = (MSG_NAME.get(msgid, str(msgid)), sysid, compid)
            other.setdefault(n, {})
            other[n][key] = other[n].get(key, 0) + 1

    rows, ok_all = [], True
    with (run_dir / "frames.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stream", "sender", "receiver", "counter", "size_B", "t_send_ms", "latency_ms", "crc_ok"])
        streams = sorted({(s, snd) for s, snd, *_ in sent})
        for stream, snd in streams:
            items = [x for x in sent if x[0] == stream]
            for rcv in ports:
                if rcv == snd:
                    continue
                got = recv.get((stream, rcv), {})
                lat, bad = [], 0
                for _, _, c, ts, sz in items:
                    r = got.get(c)
                    l_ms = (r[0] - ts) / 1e6 if r else None
                    if r:
                        lat.append(l_ms)
                        bad += 0 if r[1] else 1
                    w.writerow([stream, snd, rcv, c, sz, f"{(ts - t0) / 1e6:.3f}",
                                f"{l_ms:.3f}" if l_ms is not None else "", r[1] if r else ""])
                loss = 100.0 * (1 - len(lat) / len(items)) if items else 0.0
                row = dict(stream=stream, sender=snd, receiver=rcv, sent=len(items), received=len(lat),
                           loss_pct=round(loss, 2), crc_bad=bad,
                           lat_p50_ms=pct(lat, .5), lat_p99_ms=pct(lat, .99), lat_max_ms=max(lat) if lat else None,
                           jitter_p99_p50_ms=(pct(lat, .99) - pct(lat, .5)) if lat else None)
                rows.append(row)
                ok_all &= loss <= a.max_loss and bad == 0

    radio_sum = {n: {k: round(statistics.mean(d[k] for d in v), 1) for k in v[0]} | {"count": len(v)}
                 for n, v in radio.items()}
    summary = dict(tool="link_test.py", utc=run_dir.name, duration_s=a.duration, nodes=devs,
                   pvt_hz=a.pvt_hz, rtcm=a.rtcm, spread=a.spread, max_loss_pct=a.max_loss, passed=ok_all,
                   streams=rows, radio_status_mean=radio_sum,
                   rx_frames={n: {f"{k[0]}@{k[1]}/{k[2]}": c for k, c in v.items()} for n, v in other.items()},
                   rx_bytes={n: p.rx_bytes for n, p in ports.items()},
                   outputs={"frames.csv": "per sent item and receiver: latency_ms empty = lost; t in ms since start"})
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=1))

    fmt = lambda v: "-" if v is None else f"{v:.1f}"
    print(f"\n{'data':10} {'path':16} {'sent':>6} {'arrived':>8} {'lost %':>7} {'damaged':>8}   delay [ms]: {'typical':>7} {'99 %':>6} {'longest':>8}")
    for r in rows:
        print(f"{r['stream']:10} {r['sender'] + ' -> ' + r['receiver']:16} {r['sent']:6d} {r['received']:8d} {r['loss_pct']:7.2f} {r['crc_bad']:8d}"
              f"               {fmt(r['lat_p50_ms']):>7} {fmt(r['lat_p99_ms']):>6} {fmt(r['lat_max_ms']):>8}")
    for n, v in radio_sum.items():
        rssi = [x - 256 if x > 127 else x for x in (v["rssi"], v["remrssi"])]     # int8 dBm sent as uint8
        print(f"Signal reported at {n}: {rssi[0]:.0f} dBm local, {rssi[1]:.0f} dBm remote")
    print(f"\nResult: {'PASS' if ok_all else 'FAIL'} (limit {a.max_loss} % lost)\nFiles: {run_dir}")
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
