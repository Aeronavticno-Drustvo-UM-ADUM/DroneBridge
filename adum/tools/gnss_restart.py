"""Restart the GNSS receiver of a robot through its GNSS tunnel (used by adum_gui.py; the base has its own command, RB_ACT_RESTART).

u-blox: UBX-CFG-RST, hot start, software reset; done when NAV-STATUS shows a short time since start.
UM626N: $RESET,1,h00; done when it answered OK and sends NAV-PVT again (bench 2026-12-25: 0.7 s).
Settings stored in the receiver are used again; RTK has to be found again. Corrections keep flowing meanwhile.
"""
import struct
import threading
import time
from collections import Counter

from gnss_diag import FLAG_EXCLUSIVE, FLAG_RESPOND, UM_RESTORE, UM_UBX, Stream, ubx, unicore_cmd
from gnss_tunnel import decode_serial_control

ROVER_COMPID = 221                                           # Kconfig ADUM_GNSS_TUNNEL_ROVER_COMPID
UBLOX_RESET = ubx(0x06, 0x04, bytes([0, 0, 1, 0]))           # navBbrMask 0 = hot start, resetMode 1 = controlled software reset
POLL_STATUS = ubx(0x01, 0x03)
POLL_IDENTITY = ubx(0x0A, 0x04) + ubx(0x01, 0x21)            # MON-VER (220 B) and NAV-TIMEUTC (28 B, survives a lossy radio); neither is sent unasked
UBLOX_ANSWERS = ("UBX 0A-04", "UBX 01-21")
IDENTIFY_S, CONFIRM_S, POLL_S, KEEPALIVE_S = 5.0, 10.0, 0.7, 1.0
START_MARGIN_S = 1.5                                         # receiver start and radio delay when comparing times since start


class Restart:
    """One restart of robot rid. send(node id, compid, flags, data) as Monitor.send_tunnel; feed() gets the tunnel replies."""

    def __init__(self, rid: int, send):
        self.rid, self.send_request = rid, send
        self.stream, self.kinds, self.lock = Stream(), Counter(), threading.Lock()
        self.replied, self.since_start_s = False, None       # node answered; latest u-blox time since start

    def feed(self, rid: int, compid: int, payload: bytes) -> None:
        """SERIAL_CONTROL frame of any node."""
        if rid != self.rid or compid != ROVER_COMPID:
            return
        with self.lock:
            self.replied = True
            for kind, key, body in self.stream.feed(decode_serial_control(payload)["data"]):
                self.kinds[f"UBX {key[0]:02X}-{key[1]:02X}" if kind == "ubx" else str(key)] += 1
                if kind == "ubx" and key == (0x01, 0x03) and len(body) >= 16:
                    self.since_start_s = struct.unpack_from("<I", body, 12)[0] / 1e3

    def tx(self, data: bytes = b"") -> None:
        """Bytes to the receiver; empty = keep the tunnel open."""
        self.send_request(self.rid, ROVER_COMPID, FLAG_EXCLUSIVE | FLAG_RESPOND, data)

    def wait(self, seconds: float, until, poll: bytes = b"") -> bool:
        """Poll until until() is true; False after the time limit."""
        end, next_tx = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if until():
                return True
            if time.monotonic() >= next_tx:
                self.tx(poll)
                next_tx = time.monotonic() + (POLL_S if poll else KEEPALIVE_S)
            time.sleep(0.02)
        return until()

    def run(self) -> tuple[bool, str]:
        """Whole restart -> (confirmed, answer in words). OSError if the dongle is not connected."""
        try:
            return self.sequence()
        finally:
            for _ in range(3):                               # no acknowledge: repeat; else the node leaves by itself after 30 s
                try:
                    self.send_request(self.rid, ROVER_COMPID, 0, b"")
                except OSError:
                    break
                time.sleep(0.05)

    def sequence(self) -> tuple[bool, str]:
        """Identify, reset, confirm."""
        ublox = self.wait(IDENTIFY_S, lambda: any(self.kinds[k] for k in UBLOX_ANSWERS), POLL_IDENTITY)
        if not self.replied:
            return False, "the robot does not answer, nothing was restarted"
        seen = {k for k, n in self.kinds.items() if n}
        if ublox:
            return self.reset_ublox()
        if not seen:                                         # silent receiver of unknown type: each type ignores the command of the other
            self.tx(UBLOX_RESET)
            self.tx(unicore_cmd(UM_RESTORE))
            ok = self.wait(CONFIRM_S, lambda: any(self.kinds.values()))
            return ok, "restarted, the receiver sends data again" if ok else "restart sent, but the receiver stays silent: check its power and wiring"
        if any(k.startswith("UBX") and k not in UM_UBX for k in seen):
            return False, "the u-blox receiver sends data but answers no request, nothing was restarted: check the wire from the ESP to its RX"
        return self.reset_um626n()

    def reset_ublox(self) -> tuple[bool, str]:
        """u-blox: reset, then the time since its start must be shorter than the time since the command."""
        for _ in range(2):                                   # the command can be lost on the radio
            t0 = time.monotonic()
            self.tx(UBLOX_RESET)
            with self.lock:
                self.since_start_s = None
            if self.wait(CONFIRM_S / 2, lambda: self.since_start_s is not None
                         and self.since_start_s <= time.monotonic() - t0 + START_MARGIN_S, POLL_STATUS):
                return True, "restarted, u-blox runs again"
        with self.lock:
            age = self.since_start_s
        return False, ("restart sent, but not confirmed: " + ("the receiver sends no status" if age is None else f"the receiver reports it runs since {age:.0f} s"))

    def reset_um626n(self) -> tuple[bool, str]:
        """UM626N: reset, acknowledged with OK, then NAV-PVT again."""
        for _ in range(3):
            acks = self.kinds["OK"]
            self.tx(unicore_cmd(UM_RESTORE))
            if self.wait(CONFIRM_S / 5, lambda: self.kinds["OK"] > acks):
                before = self.kinds["UBX 01-07"]
                ok = self.wait(CONFIRM_S, lambda: self.kinds["UBX 01-07"] > before + 2)
                return ok, "restarted, UM626N sends its position again" if ok else "restarted, but no position data yet: check the card"
        return False, "restart sent, but not confirmed by the receiver"


def self_test() -> None:
    """Offline: both receiver types, a lost command, a dead RX wire, a silent receiver, a robot without answer."""
    global IDENTIFY_S, CONFIRM_S, POLL_S
    keep, (IDENTIFY_S, CONFIRM_S, POLL_S) = (IDENTIFY_S, CONFIRM_S, POLL_S), (0.5, 3.0, 0.1)

    class Fake:
        """Receiver model: ublox, um626n, deaf (u-blox with dead RX wire), silent, gone. Loses the first reset."""

        def __init__(self, model: str):
            self.model, self.resets, self.t0, self.left, self.got = model, 0, time.monotonic() - 500, 0, b""
            self.job = Restart(102, self.send)

        def send(self, rid: int, compid: int, flags: int, data: bytes) -> None:
            """One tunnel request."""
            if not flags & FLAG_EXCLUSIVE:
                self.left += 1
                return
            if self.model == "gone":
                return
            self.got += data
            um_reset, out = unicore_cmd(UM_RESTORE), b""
            if data in (UBLOX_RESET, um_reset):
                self.resets += 1
            if self.model == "ublox":
                if data == UBLOX_RESET and self.resets == 2:
                    self.t0 = time.monotonic()
                out = {POLL_IDENTITY: ubx(0x01, 0x21, bytes(20)),
                       POLL_STATUS: ubx(1, 3, bytes(12) + struct.pack("<I", int(1e3 * (time.monotonic() - self.t0))))}.get(data, b"")
            elif self.model == "um626n":
                out = (unicore_cmd("OK") if data == um_reset and self.resets == 2 else b"") + ubx(1, 7, bytes(92))
            elif self.model == "deaf":
                out = ubx(1, 7, bytes(92)) + ubx(1, 0x14, bytes(36))
            for o in range(0, max(1, len(out)), 70):
                d = out[o:o + 70]
                self.job.feed(rid, compid, struct.pack("<IHBBB70sBB", 0, 0, 0, 1, len(d), d.ljust(70, b"\0"), 0, 0))

    keepalive, results = globals()["KEEPALIVE_S"], {}
    globals()["KEEPALIVE_S"] = 0.05
    fakes = {m: Fake(m) for m in ("ublox", "um626n", "deaf", "silent", "gone")}
    threads = [threading.Thread(target=lambda m=m, f=f: results.update({m: f.job.run()})) for m, f in fakes.items()]
    for t in threads:
        t.start()
    for t in threads:
        t.join(30)
    IDENTIFY_S, CONFIRM_S, POLL_S = keep
    globals()["KEEPALIVE_S"] = keepalive
    assert results["ublox"][0] and fakes["ublox"].resets == 2 and b"$" not in fakes["ublox"].got, results
    assert results["um626n"][0] and fakes["um626n"].resets == 2 and UBLOX_RESET not in fakes["um626n"].got, results
    assert not results["deaf"][0] and "wire" in results["deaf"][1] and not fakes["deaf"].resets, results
    assert not results["silent"][0] and "silent" in results["silent"][1], results
    assert not results["gone"][0] and "does not answer" in results["gone"][1], results
    assert all(f.left == 3 for f in fakes.values()), {m: f.left for m, f in fakes.items()}
