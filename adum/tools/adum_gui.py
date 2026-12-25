#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""ADUM monitor: local web page with the live state of the PC dongle, base, robots, airplane and radio links, control of the base,
and GNSS diagnostics with recording.

Usage: uv run adum/tools/adum_gui.py [--port gnd|/dev/..] [--http-port 8027] [--no-browser]
       uv run adum/tools/adum_gui.py --self-test        # offline check, no hardware

Opens http://127.0.0.1:8027 in the browser; Ctrl-C ends. Only this PC can open the page.
Base controls: survey, stored position, known position, rover profile (same commands as adum_ctl.py), sent only after
confirmation in the page.
Diagnostics page: satellites and C/N0 of base and robots through the GNSS tunnel, recorded to adum/results/gnss_diag/ (gnss_diag.py).
On a UM626N robot this stops the position output during the run; Stop (or Ctrl-C) brings it back by a receiver reset.
Devices: every node of adum/nodes/nodes.toml, plus every other node heard on the radio (type from its id, see NODE_TYPES),
so additional robots appear by themselves.
Owns the dongle USB port: not together with the other tools (they get "Device or resource busy"). Reconnects by itself
after the dongle was unplugged. Decoding and wording: telem_view.py; page: adum_gui.html.
"""
import argparse
import fcntl
import json
import math
import os
import re
import struct
import sys
import termios
import threading
import time
import tomllib
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial

sys.path.insert(0, str(Path(__file__).resolve().parent))
from adum_ctl import ACT, CMD, COMPID, RESULT, command_payload, parse_ack  # noqa: E402
from gnss_diag import Diagnostics  # noqa: E402
from gnss_restart import Restart  # noqa: E402
from gnss_restart import self_test as restart_test  # noqa: E402
from gnss_tunnel import (DATA_MAX, DEV_GPS1, MSG_COMMAND_ACK, MSG_COMMAND_INT, MSG_SERIAL_CONTROL, MSG_STATUSTEXT, SC_FMT,  # noqa: E402
                         Packer, extract)
from telem_view import (  # noqa: E402
    ANSI_RE, BUSY_BAD_PCT, BUSY_WARN_PCT, G, LiveView, NO_CONTACT_S, R, Y,
    duration, rssi_words, usage_words)
from usb_log import ROOT, _nodes, resolve_port  # noqa: E402

PAGE = Path(__file__).with_name("adum_gui.html")
MSG_HEARTBEAT = 0
GCS_ID = 255                                                 # ground software on the PC, not a node
AUTOPILOT_COMPID, MODE_ARMED = 1, 0x80                       # MAV_COMP_ID_AUTOPILOT1, MAV_MODE_FLAG_SAFETY_ARMED
CMD_TRIES, ACK_WAIT_S = 5, 1.0                               # a command is repeated until the base acknowledges it
BODY_MAX = 4096                                              # largest accepted request [bytes]
# Accepted values, same limits as cmd_exec() in adum_rtk_base.c: key -> (min, max)
LIMITS = {"max_time_s": (1, 86400), "accuracy_m": (0.0001, 100), "lat_deg": (-90, 90), "lon_deg": (-180, 180), "height_m": (-999, 9999)}
RETRY_S = 1.0                                                # pause before the USB port is opened again
NODE_TYPES = {"airplane": range(1, 100), "robot": range(101, 150), "base": range(201, 220), "gnd": range(250, 251)}  # README "Node ids"
TYPE_ORDER = ["gnd", "base", "robot", "airplane", "unknown"]
STATUS_KIND = {"robot": "RV", "base": "BS"}                  # line that carries the main values of a node type
LEVEL = {G: "ok", Y: "warn", R: "bad"}


# rows that make a device unusable when they are red (level bad): red outline of its card
FATAL_ROWS = ("USB", "Status", "State", "GNSS receiver", "Position", "Corrections", "Autopilot")


def node_type(sysid: int) -> str:
    """Device type of a MAVLink system id. Nodes without id in nodes.toml (0) are airplanes: id adopted from the autopilot."""
    return "airplane" if not sysid else next((t for t, ids in NODE_TYPES.items() if sysid in ids), "unknown")


def row(label: str, text: str, level: str = "") -> dict:
    """One line of a device card."""
    return {"label": label, "text": text, "level": level}


def ansi_row(label: str, text: str) -> dict:
    """telem_view row (terminal colour codes) -> card row with level ok / warn / bad."""
    return row(label, ANSI_RE.sub("", text), next((LEVEL[c] for c in re.findall(r"\033\[\d+m", text) if c in LEVEL), ""))


def base_options() -> dict:
    """Choices of the base controls from rtk_base.toml: profile ids and survey defaults."""
    cfg = tomllib.loads((ROOT / "adum" / "nodes" / "rtk_base.toml").read_text())
    return {"profiles": {k: v["id"] for k, v in cfg["profiles"].items()},
            "survey": {"max_time_s": cfg["survey_in"]["max_time_s"], "accuracy_m": cfg["survey_in"]["accuracy_limit_m"]}}


def command_args(req: dict, profiles: dict) -> tuple[int, int, dict]:
    """Page request -> (base id, action, arguments of command_payload). ValueError with a message if anything is wrong."""
    def number(key: str) -> float:
        """Finite value within LIMITS."""
        v, (low, high) = req.get(key), LIMITS[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not low <= v <= high:
            raise ValueError(f"{key} must be a number from {low} to {high}, got {v}")
        return v

    base, action = req.get("base"), req.get("action")
    if type(base) is not int or node_type(base) != "base":
        raise ValueError(f"not a base id: {base}")
    if action == "survey":
        kw = {"p2": number("max_time_s"), "p3": number("accuracy_m")}
    elif action == "fix":
        kw = {}
    elif action == "fix-at":
        kw = {"p2": number("accuracy_m"), "x": round(number("lat_deg") * 1e7), "y": round(number("lon_deg") * 1e7), "z": number("height_m")}
        if kw["x"] == kw["y"] == 0:
            raise ValueError("latitude and longitude are both 0")
    elif action == "profile":
        if req.get("profile") not in profiles:
            raise ValueError(f"unknown profile {req.get('profile')}; known: {', '.join(profiles)}")
        kw = {"p2": profiles[req["profile"]]}
    else:
        raise ValueError(f"unknown action {action}")
    return base, ACT[action], kw


class Monitor:
    """Latest state of all nodes. feed() is called by the USB reader, snapshot() by the web server (locked)."""

    def __init__(self, nodes: dict, options: dict):
        self.nodes = nodes                                   # [nodes.*] of nodes.toml
        self.options = options                               # base_options()
        self.view = LiveView("")
        self.seen: dict[int, float] = {}                     # sysid -> time of the last frame
        self.armed: dict[int, tuple[float, bool]] = {}       # airplane sysid -> (time, armed) of the autopilot heartbeat
        self.usb_ok, self.usb_text = False, "not opened yet"
        self.lock = threading.Lock()
        self.ser, self.ser_lock, self.packer = None, threading.Lock(), Packer()
        self.acks: dict[tuple[int, int], int] = {}           # (base id, action) -> MAV_RESULT
        self.ack_event = threading.Condition(self.lock)
        self.busy = threading.Lock()                         # one command at a time
        self.diag = Diagnostics(self.send_tunnel)
        self.gps_restarted: dict[int, float] = {}            # sysid -> time of the last confirmed GPS restart from this page
        self.restarting: Restart | None = None               # running restart of a robot receiver

    def set_port(self, ser) -> None:
        """Port for sending; None before it is closed (waits for a write in progress)."""
        with self.ser_lock:
            self.ser = ser

    def send(self, msgid: int, payload: bytes) -> None:
        """Write one MAVLink message to the dongle. OSError if it is not connected."""
        with self.ser_lock:
            if self.ser is None:
                raise OSError("dongle not connected")
            self.ser.write(self.packer.frame(msgid, payload))

    def send_tunnel(self, sysid: int, compid: int, flags: int, data: bytes) -> None:
        """One GNSS tunnel request (<= 70 B); the node keeps the baud of its receiver port."""
        self.send(MSG_SERIAL_CONTROL, struct.pack(SC_FMT, 0, 0, DEV_GPS1, flags, len(data), data.ljust(DATA_MAX, b"\0"), sysid, compid))

    def command(self, base: int, action: int, kw: dict) -> tuple[bool, str]:
        """Send one base command until it is acknowledged (max 5 s). Return (accepted, answer in words)."""
        if not self.busy.acquire(blocking=False):
            return False, "not sent, another command is still running"
        try:
            with self.lock:
                self.acks.pop((base, action), None)
            for _ in range(CMD_TRIES):
                self.send(MSG_COMMAND_INT, command_payload(base, action, **kw))
                with self.ack_event:
                    if self.ack_event.wait_for(lambda: (base, action) in self.acks, ACK_WAIT_S):
                        res = self.acks.pop((base, action))
                        return res == 0, RESULT.get(res, f"refused, MAV_RESULT {res}")
            return False, "no answer from the base; it may still have received the command, check its state"
        except OSError as e:                                 # unplugged; serial.SerialException is an OSError
            return False, f"sending failed: {e}"
        finally:
            self.busy.release()

    def restart(self, req: dict) -> tuple[bool, str]:
        """Restart the GNSS receiver of a base or robot (confirmed on the page). ValueError if refused."""
        rid = req.get("id")
        if type(rid) is not int or node_type(rid) not in ("base", "robot"):
            raise ValueError(f"not a base or robot id: {rid}")
        if self.diag.rec is not None:
            raise ValueError("diagnostics is running, stop it first")
        ok, text = self.command(rid, ACT["restart"], {}) if node_type(rid) == "base" else self.restart_robot(rid)
        if ok:
            with self.lock:
                self.gps_restarted[rid] = time.monotonic()
        return ok, text

    def restart_robot(self, rid: int) -> tuple[bool, str]:
        """Restart the receiver of a robot through its tunnel -> (confirmed by the receiver, answer in words)."""
        if not self.busy.acquire(blocking=False):
            return False, "not sent, another command is still running"
        try:
            self.restarting = Restart(rid, self.send_tunnel)
            return self.restarting.run()
        except OSError as e:
            return False, f"sending failed: {e}"
        finally:
            self.restarting = None
            self.busy.release()

    def set_usb(self, ok: bool, text: str) -> None:
        """State of the dongle USB port."""
        with self.lock:
            self.usb_ok, self.usb_text = ok, text

    def feed(self, frames: list, now: float) -> None:
        """Decoded MAVLink frames [(msgid, sysid, compid, payload)]."""
        with self.lock:
            for msgid, sysid, compid, payload in frames:
                if sysid in (0, GCS_ID):
                    continue
                self.seen[sysid] = now
                if msgid == MSG_SERIAL_CONTROL:
                    self.diag.on_tunnel(sysid, compid, payload)
                    if self.restarting:
                        self.restarting.feed(sysid, compid, payload)
                elif msgid == MSG_STATUSTEXT:
                    self.diag.on_text(sysid, compid, payload)
                    pl = payload.ljust(54, b"\0")
                    if not any(pl[51:53]):                   # chunked text = base log, not shown
                        self.view.feed(sysid, pl[1:51].split(b"\0")[0].decode("latin-1"), now)
                elif msgid == MSG_COMMAND_ACK:
                    if ack := parse_ack(sysid, compid, payload):
                        self.acks[ack[:2]] = ack[2]
                        self.ack_event.notify_all()
                elif msgid == MSG_HEARTBEAT and compid == AUTOPILOT_COMPID and node_type(sysid) == "airplane":
                    self.armed[sysid] = (now, bool(payload.ljust(9, b"\0")[6] & MODE_ARMED))

    def devices(self) -> list[tuple[int, str, dict]]:
        """(sysid, name, nodes.toml entry) of configured and heard nodes; sysid 0 = airplane that was not heard yet."""
        out = [(c["id"], name, c) for name, c in self.nodes.items() if c.get("id")]
        known = {i for i, _n, _c in out}
        no_id = [(name, c) for name, c in self.nodes.items() if not c.get("id")]
        planes = [i for i in sorted(self.seen) if i not in known and node_type(i) == "airplane"]
        if len(no_id) == 1 and len(planes) == 1:             # unambiguous: the heard airplane is the configured one
            out.append((planes[0], *no_id[0]))
            known.add(planes[0])
        elif not planes:
            out += [(0, name, c) for name, c in no_id]
        return out + [(i, f"{node_type(i)} {i}", {}) for i in sorted(self.seen) if i not in known]

    def gnd_rows(self, now: float) -> list[dict]:
        """Card rows of the PC dongle."""
        heard = sum(now - t <= NO_CONTACT_S for i, t in self.seen.items() if node_type(i) != "gnd")
        return [row("USB", self.usb_text, "ok" if self.usb_ok else "bad"),
                row("Nodes heard", str(heard), "" if heard else "warn")]

    def airplane_rows(self, sysid: int, now: float) -> list[dict]:
        """Card rows of an airplane."""
        if sysid not in self.armed:
            return [row("Autopilot", "no heartbeat received", "warn")]
        t, armed = self.armed[sysid]
        if now - t > NO_CONTACT_S:
            return [row("Autopilot", f"no heartbeat for {duration(now - t)}", "bad")]
        return [row("Autopilot", "connected", "ok"), row("Motors", "ARMED" if armed else "disarmed", "warn" if armed else "")]

    def device(self, sysid: int, name: str, cfg: dict, now: float) -> dict:
        """One device card: contact ok / lost / never, rows with the values."""
        kind = node_type(sysid)
        d = {"type": kind, "id": sysid or None, "name": name, "contact": "never", "contact_text": "not heard", "rows": [], "old": False}
        if sysid in self.seen:
            age = now - self.seen[sysid]
            lost = age > NO_CONTACT_S
            d.update(contact="lost" if lost else "ok", contact_text=f"no contact for {duration(age)}" if lost else "connected", old=lost)
        elif cfg and not cfg.get("usb_serial"):
            d["contact_text"] = "no board assigned"
        if kind == "gnd":
            d["rows"] = self.gnd_rows(now)
            if not self.usb_ok:
                d.update(contact="lost", contact_text="not connected")
            d["old"] = False                                 # USB state is always current
        elif d["contact"] != "never":
            lines = self.view.nodes.get(sysid, {})
            if kind == "airplane":
                d["rows"] = self.airplane_rows(sysid, now)
            elif kind in STATUS_KIND:
                if STATUS_KIND[kind] not in lines:
                    d["rows"] = [row("Status", "no status received yet", "warn")]
                else:
                    age = now - lines[STATUS_KIND[kind]][0]
                    values = self.view.base_lines(lines["BS"][1]) if kind == "base" else self.view.robot_lines(lines)
                    d["rows"] = [ansi_row(k, v) for k, v in values]
                    if sysid in self.gps_restarted:
                        d["rows"].append(row("GPS restarted", f"{duration(now - self.gps_restarted[sysid])} ago"))
                    if kind == "base":
                        d["profile"] = lines["BS"][1]["profile"]
                    if age > NO_CONTACT_S:
                        d["old"] = True
                        d["rows"].insert(0, row("Status", f"values are {duration(age)} old", "bad"))
        in_run = self.diag.rec is not None and sysid in self.diag.receivers   # diagnostics stops the position of a UM626N on purpose
        d["fatal"] = d["contact"] == "lost" or any(r["level"] == "bad" and r["label"] in FATAL_ROWS
                                                   and not (in_run and r["label"] == "GNSS receiver") for r in d["rows"])
        return d

    def link_rows(self, names: dict, now: float) -> list[dict]:
        """Radio links as reported by the receivers."""
        out = []
        for (snd, rcv), (t, rssi, lost, expected) in sorted(self.view.links.items()):
            report_age = now - self.view.nodes.get(int(rcv), {}).get("LK", (t,))[0]
            if report_age > NO_CONTACT_S:                    # says nothing about the link itself
                rssi, text, level = None, "unknown, receiver does not report", ""
            elif rssi is None or now - t > NO_CONTACT_S:     # receiver reports, but no longer (or without) this sender
                rssi, text, level = None, "nothing received", "bad"
            else:
                text, colour = rssi_words(rssi)
                level = LEVEL[colour]
            out.append({"from": names.get(snd, f"node {snd}"), "to": names.get(rcv, f"node {rcv}"), "rssi_dbm": rssi, "text": text,
                        "level": level, "loss_pct": round(100 * lost / expected, 1) if rssi is not None and expected else None})
        return out

    def network_card(self, now: float) -> dict:
        """Channel use: number and level for the bar, rows as on the cards."""
        d = self.view.network(now)
        return {"busy_pct": round(d["busy_pct"], 1) if d else None, "peak_pct": round(min(100.0, d["peak_pct"]), 1) if d else None,
                "level": LEVEL[usage_words(d["busy_pct"])[1]] if d else "", "limits_pct": [BUSY_WARN_PCT, BUSY_BAD_PCT],
                "rows": [ansi_row(k, v) for k, v in self.view.network_rows(now)]}

    def diag_start(self, req: dict) -> str:
        """Start a diagnostics run on receivers that are in contact. ValueError with a message if refused."""
        if self.restarting:
            raise ValueError("a receiver is being restarted, try again in some seconds")
        now = time.monotonic()
        state = self.snapshot(now)
        nodes = {d["id"]: {"name": d["name"], "type": d["type"], "config": self.nodes.get(d["name"], {}), "status_at_start": d["rows"]}
                 for d in state["devices"] if d["type"] in STATUS_KIND and d["contact"] == "ok"}
        return self.diag.start(req, nodes, state["armed"])

    def snapshot(self, now: float) -> dict:
        """Everything the page shows."""
        with self.lock:
            found = sorted(self.devices(), key=lambda x: (TYPE_ORDER.index(node_type(x[0])), x[0]))
            return {"options": self.options, "diag_running": self.diag.rec is not None, "armed": any(a and now - t <= NO_CONTACT_S for t, a in self.armed.values()),
                    "devices": [self.device(i, name, cfg, now) for i, name, cfg in found],
                    "network": self.network_card(now),
                    "links": self.link_rows({str(i): name for i, name, _c in found if i}, now)}


# ---------------------------------------------------------------- USB port
def port_users(path: str) -> list[int]:
    """Process ids (own user) that have the port open."""
    real, pids = os.path.realpath(path), set()
    for fd in Path("/proc").glob("[0-9]*/fd/*"):
        try:
            if os.readlink(fd) == real:
                pids.add(int(fd.parts[2]))
        except OSError:                                      # process ended or belongs to somebody else
            continue
    return sorted(pids - {os.getpid()})


def open_port(target: str) -> serial.Serial:
    """Open the dongle port without resetting the C3 and lock it. Raises OSError with a message for the page."""
    try:
        path = resolve_port(target)
    except SystemExit as e:                                  # resolve_port ends CLI tools; here: wait for the dongle
        raise OSError("dongle not plugged in") from e
    if users := port_users(path):
        raise OSError(f"port used by another program (process {', '.join(map(str, users))})")
    ser = serial.Serial(path, 460800, timeout=0.2, write_timeout=1)
    try:
        fcntl.ioctl(ser.fileno(), termios.TIOCEXCL)          # later opens fail instead of silently sharing the data
        ser.rts = False                                      # RTS before DTR, see usb_log.py (no reset)
        ser.dtr = False
    except OSError:
        ser.close()
        raise
    return ser


def read_port(target: str, mon: Monitor) -> None:
    """Reader thread: USB port -> monitor, reopens the port after errors, runs until the program ends."""
    said = ""
    while True:
        try:
            with open_port(target) as ser:
                said = ""
                mon.set_usb(True, "connected")
                print("Dongle connected", flush=True)
                buf = bytearray()
                mon.set_port(ser)
                try:
                    while True:
                        buf += ser.read(ser.in_waiting or 1)
                        mon.feed(extract(buf)[0], time.monotonic())
                finally:
                    mon.set_port(None)
        except (OSError, termios.error) as e:                # serial.SerialException is an OSError
            mon.set_usb(False, str(e))
            if said != str(e):
                said = str(e)
                print(f"Dongle: {e}; retrying", flush=True)
        time.sleep(RETRY_S)


# ---------------------------------------------------------------- web server
class Handler(BaseHTTPRequestHandler):
    """GET / = page, GET /api/state = Monitor.snapshot() as JSON, POST /api/command = one base command (JSON, see command_args),
    GET /api/diag = Diagnostics.snapshot(), POST /api/diag/start | stop | note."""

    monitor: Monitor

    def do_GET(self) -> None:
        """Page and state."""
        if not self.local_host():
            self.send_error(403)
        elif self.path == "/":
            self.reply("text/html; charset=utf-8", PAGE.read_bytes())
        elif self.path == "/api/state":
            self.reply("application/json", json.dumps(self.monitor.snapshot(time.monotonic())).encode())
        elif self.path == "/api/diag":
            self.reply("application/json", json.dumps(self.monitor.diag.snapshot()).encode())
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        """Base commands and diagnostics control. Only from our own page: other web sites open in the browser must not control the base."""
        size = self.headers.get("Content-Length", "")
        if not self.local_host() or self.headers.get("Origin") != f"http://{self.headers['Host']}" \
                or self.headers.get("Content-Type") != "application/json":
            self.send_error(403)
        elif self.path not in ("/api/command", "/api/restart", "/api/diag/start", "/api/diag/stop", "/api/diag/note"):
            self.send_error(404)
        elif not size.isdecimal() or int(size) > BODY_MAX:
            self.send_error(413)
        else:
            try:
                req = json.loads(self.rfile.read(int(size)))
                if not isinstance(req, dict):
                    raise ValueError("request is not a JSON object")
                ok, text = self.act(req)
                print(f"{time.strftime('%H:%M:%S')} {self.path[5:]}: {json.dumps(req)} -> {text}", flush=True)
            except ValueError as e:                          # includes damaged JSON
                ok, text = False, f"not done: {e}"
            self.reply("application/json", json.dumps({"ok": ok, "text": text}).encode())

    def act(self, req: dict) -> tuple[bool, str]:
        """Carry out one checked request -> (done, answer in words). ValueError = refused."""
        mon = self.monitor
        if self.path == "/api/restart":
            return mon.restart(req)
        if self.path == "/api/diag/start":
            return True, mon.diag_start(req)
        if self.path == "/api/diag/stop":
            return True, mon.diag.stop()
        if self.path == "/api/diag/note":
            return True, mon.diag.note(req.get("text"))
        return mon.command(*command_args(req, mon.options["profiles"]))

    def local_host(self) -> bool:
        """False for other host names (web pages must not reach this server through DNS tricks)."""
        return self.headers.get("Host", "").rsplit(":", 1)[0] in ("127.0.0.1", "localhost")

    def reply(self, mime: str, body: bytes) -> None:
        """Send a complete answer."""
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_args) -> None:
        """No console line per request."""


# ---------------------------------------------------------------- self-test
def text_frame(sysid: int, text: str, compid: int = 68) -> bytes:
    """STATUSTEXT frame of a simulated node."""
    return Packer(sysid, compid).frame(MSG_STATUSTEXT, b"\x06" + text.encode().ljust(50, b"\0"))


class FakeBase:
    """Serial port stand-in: base 201 acknowledges the second copy of every command (the first one is lost)."""

    def __init__(self, mon: Monitor):
        self.mon, self.got = mon, []

    def write(self, data: bytes) -> None:
        """Record the frame, acknowledge every second one."""
        payload = extract(bytearray(data))[0][0][3].ljust(35, b"\0")
        self.got.append(payload)
        if len(self.got) % 2 == 0:
            action = int(struct.unpack_from("<f", payload)[0])
            ack = struct.pack("<HBBiBB", CMD, 0 if action != ACT["fix"] else 2, 0, action, GCS_ID, 190)
            self.mon.feed(extract(bytearray(Packer(201, COMPID).frame(MSG_COMMAND_ACK, ack)))[0], time.monotonic())


def test_commands() -> None:
    """Offline: request check, encoding, repetition until the ACK, refused and disconnected."""
    options = base_options()
    mon = Monitor({}, options)
    port = FakeBase(mon)
    mon.set_port(port)
    at = {"base": 201, "action": "fix-at", "lat_deg": 46.5, "lon_deg": -16.25, "height_m": 224.5, "accuracy_m": 0.5}
    assert mon.command(*command_args(at, options["profiles"])) == (True, "accepted")
    assert len(port.got) == 2 and port.got[0] == port.got[1]
    assert struct.unpack("<ffffiifHBBBBB", port.got[0]) == (3, 0.5, 0, 0, 465000000, -162500000, 224.5, CMD, 201, COMPID, 0, 0, 0)
    ok, text = mon.command(*command_args({"base": 201, "action": "fix"}, options["profiles"]))
    assert not ok and "no stored position" in text, text
    bad = [{**at, "base": 101}, {**at, "base": True}, {**at, "lat_deg": 91}, {**at, "height_m": None}, {**at, "lon_deg": float("nan")},
           {**at, "lat_deg": 0, "lon_deg": 0}, {"base": 201, "action": "reboot"}, {"base": 201, "action": "profile", "profile": "x"},
           {"base": 201, "action": "survey", "max_time_s": 0, "accuracy_m": 5}]
    for req in bad:
        try:
            command_args(req, options["profiles"])
        except ValueError:
            continue
        raise AssertionError(f"accepted: {req}")
    assert mon.restart({"id": 201}) == (True, "accepted") and struct.unpack_from("<f", port.got[-1])[0] == ACT["restart"]
    assert 201 in mon.gps_restarted
    for rid in (250, 7, "201", None):
        try:
            mon.restart({"id": rid})
        except ValueError:
            continue
        raise AssertionError(f"restart accepted: {rid}")
    mon.set_port(None)
    assert mon.restart({"id": 101}) == (False, "sending failed: dongle not connected") and 101 not in mon.gps_restarted
    assert mon.command(201, ACT["fix"], {}) == (False, "sending failed: dongle not connected")


def self_test() -> None:
    """Offline: simulated dongle, base, two robots and airplane -> snapshot; then contact loss."""
    mon = Monitor({"gnd": {"id": 250, "usb_serial": "x"}, "base": {"id": 201, "usb_serial": "x"},
                   "robot": {"id": 101, "usb_serial": "x"}, "aircraft": {"usb_serial": ""}}, base_options())
    test_commands()

    def cards(now: float) -> dict:
        """Cards by name."""
        return {d["name"]: d for d in mon.snapshot(now)["devices"]}

    c = cards(0)
    assert list(c) == ["gnd", "base", "robot", "aircraft"], list(c)
    assert c["aircraft"]["contact_text"] == "no board assigned" and c["robot"]["contact"] == "never"
    armed = Packer(7, AUTOPILOT_COMPID).frame(MSG_HEARTBEAT, bytes([0, 0, 0, 0, 1, 0, MODE_ARMED, 4, 3]))
    stream = bytearray(b"noise".join([
        text_frame(250, "LK 201:-45:0/24 101:-86:3/12"), text_frame(201, "BS READY um626n a0.02 sv18 r8", 220),
        text_frame(101, "RV 3D FIX d1 sv21 h0.014 v0.020 p1.1 a0.1 10Hz"), text_frame(101, "RA 1005:0.4 1074:0.4"),
        text_frame(101, "LK 201:-60:0/10"), text_frame(102, "RV 3D FLT d1 sv12 h0.300 v0.500 p2.0 a0.1 10Hz"), armed]))
    mon.feed(extract(stream)[0], 1.0)
    c = cards(2)
    assert [(d["type"], d["id"]) for d in c.values()] == [("gnd", 250), ("base", 201), ("robot", 101), ("robot", 102), ("airplane", 7)]
    assert {"label": "RTK", "text": "RTK FIXED (cm accuracy)", "level": "ok"} in c["robot"]["rows"], c["robot"]
    assert {"label": "RTK", "text": "RTK FLOAT (dm accuracy)", "level": "warn"} in c["robot 102"]["rows"]
    assert [c[n]["fatal"] for n in ("gnd", "base", "robot", "robot 102", "aircraft")] == [True, False, False, True, False], c   # no USB; 102: no corrections
    assert c["aircraft"]["rows"][1]["text"] == "ARMED" and c["base"]["rows"][0]["level"] == "ok"
    link = next(x for x in mon.snapshot(2)["links"] if (x["from"], x["to"]) == ("robot", "gnd"))
    assert (link["rssi_dbm"], link["loss_pct"], link["level"]) == (-86, 25.0, "warn"), link
    mon.feed(extract(bytearray(text_frame(250, "LK") + text_frame(101, "LK")))[0], 20.0)
    c, links = cards(21), {(x["from"], x["to"]): x["text"] for x in mon.snapshot(21)["links"]}
    assert c["base"]["contact"] == "lost" and c["base"]["old"]
    assert c["robot"]["contact"] == "ok" and c["robot"]["old"] and "20 s old" in c["robot"]["rows"][0]["text"], c["robot"]
    assert links["base", "gnd"] == "nothing received"
    assert c["base"]["fatal"] and c["robot"]["fatal"] and not c["aircraft"]["contact"] == "ok", c   # contact lost, old values
    assert "does not report" in {(x["from"], x["to"]): x["text"] for x in mon.snapshot(40)["links"]}["base", "gnd"]
    mon.feed(extract(bytearray(text_frame(101, "RV 3D FIX d1 sv21 h0.014 v0.020 p1.1 a42.0 0Hz")))[0], 50.0)
    assert cards(51)["robot"]["rows"][0]["text"].startswith("no new position for 42 s")
    assert "RTK" not in {r["label"] for r in cards(51)["robot"]["rows"]}
    assert mon.snapshot(51)["network"]["busy_pct"] is None
    mon.feed(extract(bytearray(b"".join([
        text_frame(250, "NU u20.00 p44.0 t1.00 w0.4/2.0 d0/0 r1000"), text_frame(250, "LK 201:-45:0/20 101:-50:4/20"),
        text_frame(101, "NU u12.50 p60.0 t21.00 w1.5/9.0 d3/0 r1000"), text_frame(101, "LK 250:-45:0/20"),
        text_frame(201, "NU u5.00 p10.0 t10.00 w0.1/0.2 d0/0 r1000"), text_frame(201, "LK 250:-45:0/20")])))[0], 55.0)
    net = mon.snapshot(56)["network"]
    rows = {r["label"]: r["text"] for r in net["rows"]}
    assert net["busy_pct"] == 32.0 and net["level"] == "warn" and net["peak_pct"] == 60.0, net   # sum of the senders > highest measurement
    assert rows["Lost on the radio"].startswith("5.0 %") and "robot 3" in rows["Lost in a node"], rows
    assert "robot and base" in rows["Collision risk"] and "gnd" not in rows["Collision risk"] and rows["Radio speed"] == "1 Mbit/s", rows
    mon.feed(extract(bytearray(text_frame(201, "BS READY full a39.15 sv18 r6 xE n2c", 220) + text_frame(101, "RA 1005:0.4 1074:0.4 1094:>99 1124:0.5")
                               + text_frame(102, "RA 1005:0.4 1074:9.0 1094:>99 1124:8.0")))[0], 60.0)
    mon.gps_restarted[201] = 20.0
    c = cards(61)
    assert {"label": "GPS restarted", "text": "41 s ago", "level": ""} in c["base"]["rows"], c["base"]
    assert (c["base"]["fatal"], c["robot 102"]["fatal"]) == (False, True), c   # Galileo missing is no fatal problem, no corrections is
    rows = {r["label"]: r for r in c["base"]["rows"]}
    assert "Galileo" in rows["Problem"]["text"] and rows["Problem"]["level"] == "warn" and rows["State"]["level"] == "ok", rows
    assert rows["Set up again"]["text"].startswith("2x by itself") and "lost its settings" in rows["Set up again"]["text"], rows
    robot, robot2 = ({r["label"]: r for r in c[n]["rows"]}["Corrections"] for n in ("robot", "robot 102"))
    assert robot["text"] == "arriving, but none for Galileo" and robot["level"] == "warn", robot
    assert robot2["text"].startswith("NOT ARRIVING, last ones 8 s") and robot2["level"] == "bad", robot2
    restart_test()
    print("self-test OK")


def main() -> None:
    """Parse arguments, start the USB reader and the web server."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="gnd", help="node name in nodes.toml or /dev path (default gnd = PC dongle)")
    ap.add_argument("--http-port", type=int, default=8027)
    ap.add_argument("--no-browser", action="store_true", help="do not open the page")
    ap.add_argument("--self-test", action="store_true", help="offline check (no hardware), then exit")
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return
    nodes = _nodes()
    if not a.port.startswith("/dev/") and a.port not in nodes:
        ap.error(f"unknown node {a.port}; known: {', '.join(nodes)}")
    Handler.monitor = Monitor(nodes, base_options())
    try:
        server = ThreadingHTTPServer(("127.0.0.1", a.http_port), Handler)
    except OSError as e:
        sys.exit(f"port {a.http_port}: {e.strerror}. Is the monitor already running? Else use --http-port")
    threading.Thread(target=read_port, args=(a.port, Handler.monitor), daemon=True).start()
    url = f"http://127.0.0.1:{a.http_port}"
    print(f"ADUM monitor: {url}   Ctrl-C to stop", flush=True)
    if not a.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        if Handler.monitor.diag.rec:
            print(f"\ndiagnostics {Handler.monitor.diag.stop()}")
        print("\nstopped")


if __name__ == "__main__":
    main()
