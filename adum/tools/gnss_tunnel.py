#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""GNSS UART tunnel: PC tools talk to the base X20P and the robot UM626N through the PC dongle (node gnd).

Usage: uv run adum/tools/gnss_tunnel.py [node|port, default gnd] [--base-port 4101] [--rover-port 4102] [--raw]
       uv run adum/tools/gnss_tunnel.py --self-test

Opens the PC dongle USB port (node name from adum/nodes/nodes.toml or a /dev path; DTR/RTS low, no reset) and serves
  rfc2217://localhost:4101  -> base receiver  (SERIAL_CONTROL target_component 220, gnd -> ESP-NOW -> base node)
  rfc2217://localhost:4102  -> rover receiver (target_component 221, gnd -> ESP-NOW -> robot node)
(--raw: plain TCP, use socket://localhost:4101 instead). One client per port. While a client is connected the tool
sends a keep-alive every --keepalive s (the node leaves passthrough after 30 s without one), maps the client's baud to
the SERIAL_CONTROL baudrate field (--fixed-baud: ignore client baud, node keeps its baud) and sends flags=0 on client
disconnect (node restores its UART baud and resumes its own receiver handling). RTCM keeps flowing meanwhile.
It owns the USB port, so it also prints what robot_telem.py / usb_log.py would show: robot STATUSTEXT lines and ESP log
lines (--quiet: tunnel events only).

Example: base: python base_setup.py --port rfc2217://localhost:4101 --show
         rover: python um626cmd.py --port rfc2217://localhost:4102 'CFGMSG,0,3'
Protocol: components/adum_rtk_base/adum_gnss_tunnel.h. Over ESP-NOW there is no retransmission: a lost radio
packet loses tunnel bytes (bench at 1 m: rare; at range: expect losses).
"""
import argparse
import queue
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import serial
import serial.rfc2217

sys.path.insert(0, str(Path(__file__).resolve().parent))
from usb_log import ANSI, LINE, RadioLog, node_id, resolve_port  # noqa: E402
from telem_view import LiveView  # noqa: E402

MSG_SERIAL_CONTROL, MSG_STATUSTEXT, MSG_COMMAND_INT, MSG_COMMAND_ACK = 126, 253, 75, 77
CRC_EXTRA = {0: 50, 75: 158, 77: 143, 109: 185, 126: 220, 233: 35, 253: 83}   # HEARTBEAT, COMMAND_INT, COMMAND_ACK, RADIO_STATUS, SERIAL_CONTROL, GPS_RTCM_DATA, STATUSTEXT
DEV_GPS1 = 2                                                 # SERIAL_CONTROL_DEV_GPS1
FLAG_REPLY, FLAG_RESPOND, FLAG_EXCLUSIVE = 1, 2, 4
DATA_MAX = 70                                                # SERIAL_CONTROL data field [bytes]
SC_FMT = "<IHBBB70sBB"                                       # baudrate, timeout, device, flags, count, data, target sys/comp
NODES = {"base": 220, "rover": 221}                          # tunnel compids (Kconfig ADUM_GNSS_TUNNEL_*_COMPID)


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX as used by MAVLink."""
    for b in data:
        b ^= crc & 0xFF
        b = (b ^ (b << 4)) & 0xFF
        crc = ((crc >> 8) ^ (b << 8) ^ (b << 3) ^ (b >> 4)) & 0xFFFF
    return crc


class Packer:
    """MAVLink 2 frame builder for this PC (sysid/compid, own sequence)."""

    def __init__(self, sysid: int = 255, compid: int = 190):
        self.sysid, self.compid, self.seq = sysid, compid, 0

    def frame(self, msgid: int, payload: bytes) -> bytes:
        """Pack one MAVLink 2 frame (trailing zero bytes of the payload trimmed, as MAVLink 2 requires)."""
        payload = payload.rstrip(b"\0") or b"\0"
        hdr = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, self.seq, self.sysid, self.compid,
                          msgid & 0xFFFF, msgid >> 16)
        self.seq = (self.seq + 1) & 0xFF
        crc = crc16(bytes([CRC_EXTRA[msgid]]), crc16(hdr[1:] + payload))
        return hdr + payload + struct.pack("<H", crc)

    def serial_control(self, target_compid: int, flags: int, data: bytes = b"", baud: int = 0, target_sys: int = 0) -> bytes:
        """SERIAL_CONTROL request to a tunnel (device GPS1); data <= 70 B."""
        assert len(data) <= DATA_MAX
        return self.frame(MSG_SERIAL_CONTROL, struct.pack(SC_FMT, baud, 0, DEV_GPS1, flags, len(data), data.ljust(DATA_MAX, b"\0"),
                                                          target_sys, target_compid))


def extract(buf: bytearray):
    """Pull CRC-valid MAVLink 2 frames with known CRC_EXTRA out of buf. Returns (frames [(msgid, sysid, compid, payload)],
    non-frame bytes). An incomplete plausible frame at the end stays in buf."""
    frames, rest = [], bytearray()
    i = 0
    while i < len(buf):
        if buf[i] != 0xFD:
            rest.append(buf[i]); i += 1
            continue
        if len(buf) - i < 12:
            break
        ln, incompat = buf[i + 1], buf[i + 2]
        msgid = buf[i + 7] | buf[i + 8] << 8 | buf[i + 9] << 16
        total = 10 + ln + 2 + (13 if incompat & 1 else 0)
        if incompat & ~1 or msgid not in CRC_EXTRA:
            rest.append(buf[i]); i += 1
            continue
        if len(buf) - i < total:
            break
        want = buf[i + 10 + ln] | buf[i + 11 + ln] << 8
        if crc16(bytes([CRC_EXTRA[msgid]]), crc16(bytes(buf[i + 1:i + 10 + ln]))) == want:
            frames.append((msgid, buf[i + 5], buf[i + 6], bytes(buf[i + 10:i + 10 + ln])))
            i += total
            continue
        rest.append(buf[i]); i += 1
    del buf[:i]
    return frames, bytes(rest)


def decode_serial_control(payload: bytes) -> dict:
    """Decode a SERIAL_CONTROL payload (zero-extended)."""
    baud, _timeout, dev, flags, count, data, tsys, tcomp = struct.unpack(SC_FMT, payload.ljust(struct.calcsize(SC_FMT), b"\0")[:81])
    return {"baud": baud, "device": dev, "flags": flags, "data": data[:min(count, DATA_MAX)], "target_system": tsys,
            "target_component": tcomp}


def log(msg: str) -> None:
    """Timestamped console line."""
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


class Link:
    """Owns the base USB port: one reader thread, serialized writes, reply dispatch per tunnel compid."""

    def __init__(self, ser, packer: Packer, quiet: bool, lines: bool = True):
        self.ser, self.packer, self.quiet, self.lines = ser, packer, quiet, lines
        self.wlock = threading.Lock()
        self.sinks: dict[int, "Tunnel"] = {}
        self.stop = threading.Event()

    def send(self, frame: bytes) -> None:
        """Write one frame to the base node."""
        with self.wlock:
            self.ser.write(frame)

    def run(self) -> None:
        """Reader loop: dispatch SERIAL_CONTROL replies, print STATUSTEXT and ESP log lines."""
        buf, text, rlog = bytearray(), b"", RadioLog()
        view, said = LiveView(""), {}
        while not self.stop.is_set():
            data = self.ser.read(4096)
            if not data:
                continue
            buf += data
            frames, rest = extract(buf)
            text = (text + rest)[-8192:]
            for msgid, sysid, compid, pl in frames:
                if msgid == MSG_SERIAL_CONTROL:
                    sc = decode_serial_control(pl)
                    t = self.sinks.get(compid)
                    if t and t.target_sys in (0, sysid) and sc["flags"] & FLAG_REPLY and sc["device"] == DEV_GPS1:
                        t.on_reply(sc)
                elif msgid == MSG_STATUSTEXT and any(pl.ljust(54, b"\0")[51:53]):
                    text += rlog.feed(compid, pl)              # base log line chunk
                elif msgid == MSG_STATUSTEXT and not self.quiet:
                    txt = pl.ljust(54, b"\0")[1:51].split(b"\0")[0].decode("latin-1")
                    if self.lines:
                        log(f"[{sysid}:{compid}] {txt}")
                        continue
                    view.feed(sysid, txt, time.monotonic())
                    for node, sentence in view.headlines().items():
                        if said.get(node) != sentence:
                            said[node] = sentence
                            log(sentence)
            *lines, text = text.split(b"\n")
            for ln in lines:
                m = LINE.search(ANSI.sub("", ln.decode("latin-1")).replace("\r", ""))
                if m and (("gnss_tunnel" in m.group(0) if self.quiet else True) if self.lines else m.group(0)[0] in "EW"):
                    log("".join(c for c in m.group(0) if c.isprintable()))


class TunnelPort:
    """Virtual serial port for serial.rfc2217.PortManager: settings map to SERIAL_CONTROL requests."""

    def __init__(self, tunnel: "Tunnel"):
        self.t = tunnel
        self._baud = 0
        self.bytesize, self.parity, self.stopbits = 8, "N", 1
        self.rtscts = self.xonxoff = False
        self.rts = self.dtr = self.break_condition = False
        self.cts = self.dsr = self.cd = True
        self.ri = False
        self.name = f"gnss-tunnel-{tunnel.name}"

    @property
    def baudrate(self) -> int:
        return self._baud or 115200

    @baudrate.setter
    def baudrate(self, bd: int) -> None:
        self._baud = int(bd)
        self.t.set_baud(int(bd))

    def reset_input_buffer(self) -> None:
        self.t.drain_rx()

    def reset_output_buffer(self) -> None:
        pass


class SockWriter:
    """Socket with the write() method serial.rfc2217.PortManager expects (thread-safe sendall)."""

    def __init__(self, sock: socket.socket):
        self.sock, self.lock = sock, threading.Lock()

    def write(self, data: bytes) -> None:
        with self.lock:
            self.sock.sendall(data)


class Tunnel:
    """One node endpoint: TCP/RFC2217 server on one port, SERIAL_CONTROL requests/replies via Link."""

    def __init__(self, name: str, compid: int, link: Link, port: int, host: str, raw: bool, fixed_baud: bool,
                 keepalive_s: float, pace_s: float, target_sys: int):
        self.name, self.compid, self.link, self.port, self.host = name, compid, link, port, host
        self.raw, self.fixed_baud, self.keepalive_s, self.pace_s, self.target_sys = raw, fixed_baud, keepalive_s, pace_s, target_sys
        self.rx: queue.Queue[bytes] = queue.Queue()
        self.connected = threading.Event()
        self.baud = 0                 # baud to request (0 = node keeps its baud)
        self.last_reply = 0.0
        self.in_passthrough = False
        self.bytes_up = self.bytes_down = 0
        link.sinks[compid] = self

    def request(self, flags: int, data: bytes = b"", baud: int = 0) -> None:
        """Send one SERIAL_CONTROL request to the node."""
        self.link.send(self.link.packer.serial_control(self.compid, flags, data, baud, self.target_sys))

    def set_baud(self, bd: int) -> None:
        """Client changed the baud: forward unless --fixed-baud."""
        if self.fixed_baud:
            log(f"{self.name}: client baud {bd} ignored (--fixed-baud)")
            return
        self.baud = bd
        if self.connected.is_set():
            log(f"{self.name}: receiver UART baud -> {bd}")
            self.request(FLAG_EXCLUSIVE | FLAG_RESPOND, b"", bd)

    def on_reply(self, sc: dict) -> None:
        """Reply from the node (reader thread)."""
        self.last_reply = time.monotonic()
        excl = bool(sc["flags"] & FLAG_EXCLUSIVE)
        if excl != self.in_passthrough:
            self.in_passthrough = excl
            log(f"{self.name}: node {'entered' if excl else 'left'} passthrough")
        if sc["data"] and self.connected.is_set():
            self.bytes_down += len(sc["data"])
            self.rx.put(sc["data"])

    def drain_rx(self) -> None:
        """Drop buffered receiver bytes."""
        while not self.rx.empty():
            self.rx.get_nowait()

    def write(self, data: bytes) -> None:
        """Client bytes -> node in <= 70 B chunks, paced so the radio queues are not flooded."""
        for o in range(0, len(data), DATA_MAX):
            self.request(FLAG_EXCLUSIVE | FLAG_RESPOND, data[o:o + DATA_MAX])
            self.bytes_up += len(data[o:o + DATA_MAX])
            time.sleep(self.pace_s)

    def serve(self) -> None:
        """Accept clients one at a time, forever."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(1)
        while not self.link.stop.is_set():
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            log(f"{self.name}: client {addr[0]}:{addr[1]} connected")
            try:
                self.session(conn)
            except OSError as e:
                log(f"{self.name}: client error {e}")
            finally:
                self.connected.clear()
                self.request(0, b"", 0)        # flags=0: node leaves passthrough, restores its UART baud
                conn.close()
                log(f"{self.name}: client gone, exit sent (up {self.bytes_up} B, down {self.bytes_down} B)")
                self.drain_rx()

    def session(self, conn: socket.socket) -> None:
        """Run one client: socket -> node, node -> socket, keep-alive."""
        self.bytes_up = self.bytes_down = 0
        self.last_reply = time.monotonic()
        self.drain_rx()
        vport = TunnelPort(self)
        out = SockWriter(conn)
        mgr = None if self.raw else serial.rfc2217.PortManager(vport, out)
        self.connected.set()
        self.request(FLAG_EXCLUSIVE | FLAG_RESPOND, b"", self.baud)   # enter now (baud from a previous client, else keep)
        done = threading.Event()

        def down() -> None:
            """Node bytes -> client; keep-alive."""
            last_ka = last_warn = time.monotonic()
            while not done.is_set():
                try:
                    d = self.rx.get(timeout=0.05)
                    out.write(b"".join(mgr.escape(d)) if mgr else d)
                except queue.Empty:
                    pass
                except OSError:
                    done.set()
                    return
                if time.monotonic() - last_ka >= self.keepalive_s:
                    last_ka = time.monotonic()
                    self.request(FLAG_EXCLUSIVE | FLAG_RESPOND)
                    silent = time.monotonic() - self.last_reply
                    if silent > max(3 * self.keepalive_s, 3.0) and time.monotonic() - last_warn >= 5.0:
                        last_warn = time.monotonic()
                        log(f"{self.name}: WARN no reply from node for {silent:.0f} s")
                if mgr:
                    mgr.check_modem_lines()

        th = threading.Thread(target=down, daemon=True)
        th.start()
        try:
            while not done.is_set():
                d = conn.recv(1024)
                if not d:
                    break
                d = b"".join(mgr.filter(d)) if mgr else d
                if d:
                    self.write(d)
        finally:
            done.set()
            th.join(1)


def self_test() -> None:
    """Offline checks: pack/extract roundtrip in a noisy stream, trailing-zero trimming, baud mapping, RFC2217 baud."""
    p = Packer()
    data = bytes(range(70))
    f1 = p.serial_control(221, FLAG_EXCLUSIVE | FLAG_RESPOND, data, 38400)
    f2 = p.serial_control(220, 0)                                 # exit request
    stream = bytearray(b"I (123) rtk_base: hello\n\xfd\x01junk" + f1 + b"noise" + f2[:5])
    frames, rest = extract(stream)
    assert len(frames) == 1 and frames[0][0] == MSG_SERIAL_CONTROL and frames[0][1:3] == (255, 190), frames
    sc = decode_serial_control(frames[0][3])
    assert sc == {"baud": 38400, "device": DEV_GPS1, "flags": 6, "data": data, "target_system": 0, "target_component": 221}, sc
    assert b"rtk_base: hello" in rest and bytes(stream) == f2[:5]   # incomplete frame kept for the next read
    stream += f2[5:]
    frames, _ = extract(stream)
    sc = decode_serial_control(frames[0][3])
    assert sc["flags"] == 0 and sc["target_component"] == 220 and sc["data"] == b"", sc
    bad = bytearray(f1)
    bad[20] ^= 0xFF
    assert extract(bad)[0] == []                                  # CRC error rejected

    class FakeSer:
        """Fake base USB port: records written frames, then answers each request like the node would (empty reply)."""

        def __init__(self):
            self.out = bytearray()

        def write(self, b: bytes) -> None:
            self.out += b

    ser = FakeSer()
    link = Link(ser, p, quiet=True)
    t = Tunnel("rover", 221, link, 0, "127.0.0.1", False, False, 1.0, 0.0, 0)
    t.connected.set()
    vp = TunnelPort(t)
    vp.baudrate = 9600
    t.write(b"$CFGMSG,0,3*00\r\n" * 10)                            # 160 B -> 3 chunks
    frames, _ = extract(bytearray(ser.out))
    scs = [decode_serial_control(f[3]) for f in frames]
    assert scs[0]["baud"] == 9600 and len(scs) == 4 and [len(s["data"]) for s in scs[1:]] == [70, 70, 20], scs
    node = Packer(1, 221)                                         # node reply (compid 221) back through the reader path
    t.on_reply(decode_serial_control(node.frame(MSG_SERIAL_CONTROL, struct.pack(SC_FMT, 0, 0, DEV_GPS1, FLAG_REPLY | FLAG_EXCLUSIVE,
                                                                                3, b"$OK".ljust(70, b"\0"), 0, 0))[10:-2]))
    assert t.rx.get_nowait() == b"$OK" and t.in_passthrough
    # RFC2217: a client's SET_BAUDRATE subnegotiation reaches the virtual port
    a, b = socket.socketpair()
    try:
        ser.out.clear()
        mgr = serial.rfc2217.PortManager(vp, SockWriter(a))
        r = serial.rfc2217                                        # IAC/SB/SE/COM_PORT_OPTION/SET_BAUDRATE are 1-byte bytes
        sub = r.IAC + r.SB + r.COM_PORT_OPTION + r.SET_BAUDRATE + struct.pack(">I", 115200) + r.IAC + r.SE
        assert b"".join(mgr.filter(sub)) == b""
        frames, _ = extract(bytearray(ser.out))
        assert decode_serial_control(frames[-1][3])["baud"] == 115200, frames
    finally:
        a.close()
        b.close()
    # End to end over TCP: pyserial rfc2217:// client <-> Tunnel server <-> fake base USB port
    with socket.socket() as tmp:
        tmp.bind(("127.0.0.1", 0))
        port = tmp.getsockname()[1]
    ser.out.clear()
    t2 = Tunnel("base", 220, link, port, "127.0.0.1", False, False, 0.2, 0.0, 0)
    threading.Thread(target=t2.serve, daemon=True).start()
    time.sleep(0.2)
    cl = serial.serial_for_url(f"rfc2217://127.0.0.1:{port}", 38400, timeout=1)
    cl.write(b"\xb5\x62\x0a\x04\x00\x00\x0e\x34")                # UBX MON-VER poll
    time.sleep(0.3)
    t2.on_reply({"flags": FLAG_REPLY | FLAG_EXCLUSIVE, "data": b"\xb5\x62\xff", "device": DEV_GPS1})
    got = cl.read(3)
    cl.close()
    time.sleep(0.3)
    scs = [decode_serial_control(f[3]) for f in extract(bytearray(ser.out))[0] if f[2] == 190]
    assert got == b"\xb5\x62\xff", got
    assert any(sc["data"] == b"\xb5\x62\x0a\x04\x00\x00\x0e\x34" and sc["target_component"] == 220 for sc in scs), scs
    assert any(sc["baud"] == 38400 for sc in scs) and scs[-1]["flags"] == 0, scs   # client baud mapped; exit on disconnect
    assert sum(1 for sc in scs if sc["flags"] == FLAG_EXCLUSIVE | FLAG_RESPOND and not sc["data"]) >= 2  # enter + keep-alive
    print("self-test OK: pack/extract/CRC, chunking (70 B), baud mapping, reply dispatch, RFC2217 SET_BAUDRATE, "
          "TCP end-to-end (rfc2217 client write/read, keep-alive, exit on disconnect)")


def main() -> None:
    """Parse arguments, open the base USB port, serve both tunnels."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", nargs="?", default="gnd", help="node name in nodes.toml or /dev path (default gnd = PC dongle; base = direct USB, base receiver only)")
    ap.add_argument("--host", default="127.0.0.1", help="listen address (default 127.0.0.1)")
    ap.add_argument("--base-port", type=int, default=4101, help="TCP port for the base receiver (0 = off)")
    ap.add_argument("--rover-port", type=int, default=4102, help="TCP port for the rover receiver (0 = off)")
    ap.add_argument("--raw", action="store_true", help="plain TCP (socket://) instead of RFC2217")
    ap.add_argument("--fixed-baud", action="store_true", help="ignore client baud changes (node UART keeps its baud)")
    ap.add_argument("--keepalive", type=float, default=1.0, help="keep-alive interval while a client is connected [s]")
    ap.add_argument("--pace-ms", type=float, default=5.0, help="pause after each 70 B request to the node [ms]")
    ap.add_argument("--base", default="base", help="base node name behind --base-port (id from nodes.toml)")
    ap.add_argument("--rover", default="robot", help="rover node name behind --rover-port (id from nodes.toml)")
    ap.add_argument("--target-sys", type=int, help="override the node ids (0 = any node; for firmware without adum_id)")
    ap.add_argument("--lines", action="store_true", help="print the coded telemetry and full base log (always on when the output is\n"
                    "redirected: rtcm_outage.py --fix-log reads it)")
    ap.add_argument("--quiet", action="store_true", help="print tunnel events only (no robot STATUSTEXT / ESP log)")
    ap.add_argument("--self-test", action="store_true", help="offline self-test (no hardware), then exit")
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return
    ser = serial.Serial(resolve_port(a.target), 460800, timeout=0.05)
    try:                                            # RTS before DTR, see usb_log.py (no C3 reset)
        ser.rts = False
        ser.dtr = False
    except (OSError, serial.SerialException):
        pass
    link = Link(ser, Packer(), a.quiet, a.lines or not sys.stdout.isatty())
    log("GNSS tunnel running, Ctrl-C to stop")
    for name, port, node in (("base", a.base_port, a.base), ("rover", a.rover_port, a.rover)):
        if port:
            tsys = node_id(node) if a.target_sys is None else a.target_sys
            t = Tunnel(name, NODES[name], link, port, a.host, a.raw, a.fixed_baud, a.keepalive, a.pace_ms / 1000, tsys)
            threading.Thread(target=t.serve, daemon=True).start()
            log(f"{name} receiver (node {node}, id {tsys or 'any'}): connect to {'socket' if a.raw else 'rfc2217'}://{a.host}:{port}")
    try:
        link.run()
    except KeyboardInterrupt:
        pass
    finally:
        for t in link.sinks.values():
            if t.connected.is_set():
                t.request(0)
        link.stop.set()
        log("GNSS tunnel stopped")


if __name__ == "__main__":
    main()
