#!/usr/bin/env python3
"""MAVLink link to an INAV robot through the DroneBridge ground unit (or any MAVLink port), without any GUI.

Commands are ADUM RC channel commands (COMMAND_LONG 61300 / 61301, see INAV lib/main/MAVLink/ADUM_DIALECT.md):
the robot sets an RC channel to a value for a limited time on top of the pilot's RC link, so nothing keeps
running when packets are lost. Stick channels (CH1-CH4) last at most 2 s, aux channels may be held (duration 0)
while this tool's 2 Hz GCS heartbeat continues (a robot without RC receiver
uses that heartbeat as its RC link). The pilot's transmitter always wins.

  python tools/robot_link.py /dev/cu.usbserial-594E0022891 --baud 460800 status   telemetry once a second
  python tools/robot_link.py tcp:127.0.0.1:5764 set 9 2000 500       CH9 = 2000 us for 0.5 s (SITL UART5)
  python tools/robot_link.py PORT release                            give every channel back to the pilot

Needs pymavlink and pyserial.
"""
from __future__ import annotations

import argparse
import collections
import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dbconsole  # noqa: E402  (frame helpers shared with the DroneBridge console)

CMD_CHANNEL_SET = 61300
CMD_RELEASE_ALL = 61301
CMD_ARM_DISARM = 400            # MAV_CMD_COMPONENT_ARM_DISARM
CMD_SET_MESSAGE_INTERVAL = 511  # MAV_CMD_SET_MESSAGE_INTERVAL
ROBOT_SYSID = 2     # MAVLink system id of the robot's INAV (its mavlink_sysid); the plane INAV is 11
ADUM_GPS_PVT_ID, ADUM_GPS_PVT_CRC_EXTRA = 13000, 116
ADUM_AUX_CHANNELS_ID, ADUM_AUX_CHANNELS_CRC_EXTRA = 13002, 190

MAX_STICK_MS = 2000
MAX_AUX_MS = 10000
CHANNEL_COUNT = 18

# COMMAND_ACK result_param2 of the ADUM commands (adumRcCmdResult_e in INAV fc/adum_rc_command.h)
ACK_REASONS = {
    0: "ok",
    1: "bad channel",
    2: "bad value",
    3: "bad duration (sticks: 1-2000 ms, aux: 0-10000 ms)",
    4: "pilot RC link down / failsafe",
    5: "pilot took over (2 s lockout)",
    6: "no channel in command",
}
MAV_RESULTS = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED", 3: "UNSUPPORTED", 4: "FAILED",
               5: "IN_PROGRESS", 6: "CANCELLED"}
# INAV reports rover and multirotor modes with the ArduCopter numbers (mavlink_modes.c)
COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
                9: "LAND", 16: "POSHOLD", 17: "BRAKE", 18: "THROW"}
PLANE_MODES = {0: "MANUAL", 2: "STABILIZE", 4: "ACRO", 5: "FBWA", 6: "FBWB", 7: "CRUISE", 10: "AUTO", 11: "RTL",
               12: "LOITER", 13: "TAKEOFF", 15: "GUIDED", 26: "AUTOLAND"}
MISSION_STATES = {0: "unknown", 1: "no mission", 2: "not started", 3: "active", 4: "paused", 5: "complete"}
GPS_FIX = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed", 7: "static",
           8: "PPP"}
# Extra telemetry rates (Hz; -1 = off), asked from the robot only when streams are switched on (off by default: the
# link then only carries what INAV sends by itself). INAV takes MAV_CMD_SET_MESSAGE_INTERVAL for these, up to 50 Hz,
# keeps them until it reboots (also after this tool closes), and forgets them at every reboot, so they are asked
# again after one (and every STREAMS_REPEAT_S anyway). Switching streams off, disconnecting and closing send
# interval 0 for each of them, which hands every message back to INAV's own configured rate.
# ADUM_GPS_PVT is not in the list: INAV sends it once per GPS solution (10 Hz).
STREAMS = {
    30: 20,     # ATTITUDE: roll/pitch/yaw and the gyro rates (heading analysis)
    33: 10,     # GLOBAL_POSITION_INT: INAV's own position, velocity and heading
    65: 10,     # RC_CHANNELS: the commanded channels (throttle, yaw, modes, NAV WP)
    0: 2,       # HEARTBEAT: armed, mode
    42: 2,      # MISSION_CURRENT: mission progress
    74: 2,      # VFR_HUD: ground speed, heading, throttle
    1: 1,       # SYS_STATUS: battery, sensor health
    2: 1,       # SYSTEM_TIME: FC uptime, shows reboots in the log
    24: 1,      # GPS_RAW_INT: fallback when the robot sends no ADUM_GPS_PVT
    49: -1,     # GPS_GLOBAL_ORIGIN: not needed
    147: -1,    # BATTERY_STATUS: SYS_STATUS has the battery
    29: -1,     # SCALED_PRESSURE
    245: -1,    # EXTENDED_SYS_STATE
}
STREAMS_REPEAT_S = 20.0


def decode_pvt(payload: bytes) -> dict:
    """Decode an ADUM_GPS_PVT (13000) payload into SI-ish units; None for fields the sender marks unknown.

    ADUM dialect v2: 59 bytes, the last two are the extension corr_age (0.1 s; 0 = not available). Shorter payloads
    (older senders: 57 bytes, or MAVLink 2 trimmed trailing zeros) are zero-filled, as MAVLink 2 requires.
    """
    import struct
    (time_usec, lat, lon, alt_msl, alt_ell, vel_n, vel_e, vel_d, heading, h_acc, v_acc, s_acc, pdop, fix, sats,
     flags, corr_age) = struct.unpack("<QiiiiiiiiIIIHBBBH", payload.ljust(59, b"\0")[:59])
    unknown32 = 0xFFFFFFFF
    return {
        "fix": fix, "fix_name": GPS_FIX.get(fix, str(fix)), "sats": None if sats == 255 else sats,
        "lat": lat / 1e7, "lon": lon / 1e7, "alt_msl_m": alt_msl / 1000,
        "h_acc_cm": None if h_acc == unknown32 else h_acc / 10, "v_acc_cm": None if v_acc == unknown32 else v_acc / 10,
        "s_acc_cms": None if s_acc == unknown32 else s_acc / 10, "pdop": None if pdop == 0xFFFF else pdop / 100,
        "speed_mps": (vel_n ** 2 + vel_e ** 2) ** 0.5 / 1000, "flags": flags, "time_usec": time_usec,
        "alt_ell_m": alt_ell / 1000, "vel_n_mps": vel_n / 1000, "vel_e_mps": vel_e / 1000, "vel_d_mps": vel_d / 1000,
        "heading_deg": heading / 1e5 if flags & 4 else None,
        "corr_age_s": corr_age / 10 if corr_age else None,
    }


class GpsQuality:
    """Recent ADUM_GPS_PVT samples of the robot: the latest values, update rate and a 60 s summary."""

    WINDOW_S = 60.0

    def __init__(self):
        self.samples = collections.deque()      # (time, decoded PVT)

    def add(self, now: float, pvt: dict) -> None:
        """Store one received solution."""
        self.samples.append((now, pvt))
        while self.samples and now - self.samples[0][0] > self.WINDOW_S:
            self.samples.popleft()

    def summary(self, now: float) -> dict | None:
        """Latest solution plus rate, age and the last minute's accuracy and RTK share; None if nothing fresh."""
        if not self.samples or now - self.samples[-1][0] > 3:
            return None
        recent = [s for s in self.samples if now - s[0] <= self.WINDOW_S]
        last2 = [t for t, _ in recent if now - t <= 2.0]
        span = now - recent[0][0]
        h_accs = [p["h_acc_cm"] for _, p in recent if p["h_acc_cm"] is not None]
        latest = dict(self.samples[-1][1])
        latest.update({
            "age_s": now - self.samples[-1][0],
            "rate_hz": len(last2) / 2.0,
            "window_s": span,
            "h_acc_min_cm": min(h_accs) if h_accs else None,
            "h_acc_avg_cm": sum(h_accs) / len(h_accs) if h_accs else None,
            "h_acc_max_cm": max(h_accs) if h_accs else None,
            "pct_rtk_fixed": 100 * sum(1 for _, p in recent if p["fix"] == 6) / len(recent),
            "pct_rtk": 100 * sum(1 for _, p in recent if p["fix"] in (5, 6)) / len(recent),
            "pct_no_3d": 100 * sum(1 for _, p in recent if p["fix"] < 3) / len(recent),
        })
        return latest


def check_channel_command(pairs: list[tuple[int, int]], duration_ms: int) -> None:
    """Raise ValueError for a command the robot would refuse, so a typo never leaves the PC."""
    if not 1 <= len(pairs) <= 3:
        raise ValueError("1 to 3 channels per command")
    if not 0 <= duration_ms <= MAX_AUX_MS:
        raise ValueError(f"duration 0..{MAX_AUX_MS} ms")
    seen = set()
    for channel, value in pairs:
        if not 1 <= channel <= CHANNEL_COUNT or channel in seen:
            raise ValueError(f"channel {channel}: must be 1..{CHANNEL_COUNT}, once per command")
        seen.add(channel)
        if value != 0 and not 1000 <= value <= 2000:
            raise ValueError(f"CH{channel} value {value}: 1000..2000 us, or 0 to release")
        if value and channel <= 4 and not 1 <= duration_ms <= MAX_STICK_MS:
            raise ValueError(f"CH{channel} is a stick: 1..{MAX_STICK_MS} ms only, no hold")


class RobotLink:
    """One MAVLink connection: background reader, 2 Hz GCS heartbeat, telemetry snapshot and channel commands."""

    def __init__(self, device: str, baud: int = 115200, sysid: int = 255, compid: int = 190,
                 target_system: int | None = None, heartbeat: bool = True, streams: bool = False):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.conn = mavutil.mavlink_connection(device, baud=baud, source_system=sysid, source_component=compid,
                                               autoreconnect=True, dialect="common")
        self.conn.mav.robust_parsing = True
        self.lock = threading.Lock()
        self.write_lock = threading.Lock()
        self.target_system = target_system
        self.target_component = 1
        self.vehicle_type = None
        self.messages: dict[str, tuple[float, object]] = {}
        self.adum: dict[int, tuple[float, dict]] = {}
        self.statustext = collections.deque(maxlen=200)
        self.gps_quality = GpsQuality()
        # Called from the reader thread with (monotonic time, wall time, decoded ADUM_GPS_PVT) for every solution of
        # the robot, e.g. for logging and the track map. A listener must be quick and must not raise.
        self.pvt_listeners: list = []
        # Called from the reader thread with every standard message of the robot (e.g. the mission protocol,
        # mission.MissionClient). A listener must be quick and must not raise.
        self.msg_listeners: list = []
        # Called with the packed frame (bytes) of every message this side sends, e.g. for the .tlog. Runs under the
        # write lock: must be quick and must not raise.
        self.sent_listeners: list = []
        self.conn.mav.set_send_callback(self._on_sent)
        self.acks = collections.deque(maxlen=50)
        self.ack_event = threading.Condition(self.lock)
        self.rx_frames = 0
        self.last_rx = 0.0
        self.streams_enabled = streams      # off = never ask the robot for telemetry rates (watch what it sends)
        self.streams_requested = False      # rates were asked in this session (so they are handed back on close)
        self.streams_last = 0.0             # monotonic time of the last stream request
        self.streams_reason = ""            # why the last request was sent (shown in the snapshot)
        self.last_robot_hb: float | None = None
        self.last_boot_ms: int | None = None
        self.running = True
        # Off = watch only. A robot without RC receiver uses this heartbeat as its RC link: off means it cannot
        # arm, and an armed robot fails safe 2 s later. Held channels also end 3 s after the last heartbeat.
        self.heartbeat_enabled = heartbeat
        self.reader = threading.Thread(target=self._read_loop, name="robot-rx", daemon=True)
        self.heart = threading.Thread(target=self._heartbeat_loop, name="robot-hb", daemon=True)
        self.reader.start()
        self.heart.start()

    # -- background work -------------------------------------------------------------------------------------
    def close(self) -> None:
        """Hand requested telemetry rates back to the robot's defaults, stop the threads and close the port
        (channels the robot still holds end with the heartbeat)."""
        self.streams_enabled = False
        if self.streams_requested:
            # Bounded: a stalled port must not hang the window. Port gone = the robot keeps the rates until it reboots.
            releaser = threading.Thread(target=self._release_quietly, name="robot-streams-close", daemon=True)
            releaser.start()
            releaser.join(timeout=1.5)
        self.running = False
        self.heart.join(timeout=2)
        self.reader.join(timeout=2)
        try:
            self.conn.close()
        except Exception:  # noqa: BLE001 - closing a broken port must not raise
            pass

    def _send(self, func, *args) -> None:
        """Send one message from any thread."""
        with self.write_lock:
            func(*args)

    def _on_sent(self, msg) -> None:
        """pymavlink send callback: hand the frame just sent to the sent listeners."""
        frame = bytes(msg.get_msgbuf())
        for listener in list(self.sent_listeners):
            try:
                listener(frame)
            except Exception:  # noqa: BLE001 - logging must never break sending
                pass

    def _heartbeat_loop(self) -> None:
        """Send the GCS heartbeat twice a second. The robot keeps held channels only while it arrives, and a robot
        without RC receiver uses it as its RC link (failsafe 2 s after the last one)."""
        mav = self.mavutil.mavlink
        while self.running:
            try:
                if self.heartbeat_enabled:
                        self._send(self.conn.mav.heartbeat_send, mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0,
                               mav.MAV_STATE_ACTIVE)
                # Requests can be lost on the radio: repeat them now and then while the robot is heard
                if (self.streams_enabled and self.streams_requested
                        and time.monotonic() - self.streams_last > STREAMS_REPEAT_S):
                    self._request_streams_async("periodic")
            except Exception:  # noqa: BLE001 - port gone; the reader reports it
                pass
            for _ in range(5):
                if not self.running:
                    return
                time.sleep(0.1)

    def _read_loop(self) -> None:
        """Receive everything and keep the newest message of each type."""
        while self.running:
            try:
                msg = self.conn.recv_match(blocking=True, timeout=0.2)
            except Exception:  # noqa: BLE001 - serial hiccup; mavutil reconnects
                time.sleep(0.2)
                continue
            if msg is None:
                continue
            self._handle(msg, time.monotonic())

    def _handle(self, msg, now: float) -> None:
        """Store one received message."""
        kind = msg.get_type()
        if kind == "BAD_DATA":
            return
        if kind.startswith("UNKNOWN_"):
            self._handle_adum(msg, now)
            return
        src = msg.get_srcSystem()
        if kind == "HEARTBEAT":
            if msg.autopilot == self.mavutil.mavlink.MAV_AUTOPILOT_INVALID or msg.type == self.mavutil.mavlink.MAV_TYPE_GCS:
                with self.lock:
                    self.messages[f"HEARTBEAT_{src}_{msg.get_srcComponent()}"] = (now, msg)   # DroneBridge, GCS
                return
            with self.lock:
                # Lock onto one vehicle: with air-to-air radio, other vehicles' heartbeats arrive too
                if self.target_system is None:
                    self.target_system = src
                if src != self.target_system:
                    self.messages[f"OTHER_VEHICLE_{src}"] = (now, msg)
                    return
                self.target_component = msg.get_srcComponent()
                self.vehicle_type = msg.type
            # First heartbeat, or the robot is back after a gap (reboot, link loss): ask for the rates again
            back = self.last_robot_hb is not None and now - self.last_robot_hb > 3.0
            self.last_robot_hb = now
            if self.streams_enabled and (not self.streams_requested or back):
                self._request_streams_async("robot heard" if not self.streams_requested else "robot back after a gap")
        if kind == "SYSTEM_TIME" and src == self.target_system:
            # The FC's uptime going backwards = it rebooted and forgot the requested rates
            if (self.streams_enabled and self.last_boot_ms is not None
                    and msg.time_boot_ms + 2000 < self.last_boot_ms):
                self._request_streams_async("robot rebooted")
            self.last_boot_ms = msg.time_boot_ms
        if self.target_system is not None and src not in (self.target_system,) and kind not in ("RADIO_STATUS",):
            return  # another vehicle or the DroneBridge unit itself
        with self.lock:
            self.rx_frames += 1
            self.last_rx = now
            self.messages[kind] = (now, msg)
            if kind == "STATUSTEXT":
                self.statustext.append((time.time(), msg.severity, msg.text))
            elif kind == "COMMAND_ACK":
                self.acks.append((now, msg.command, msg.result, getattr(msg, "result_param2", 0)))
                self.ack_event.notify_all()
        for listener in list(self.msg_listeners):
            try:
                listener(msg)
            except Exception:  # noqa: BLE001 - a broken listener must not stop the telemetry
                pass

    def _handle_adum(self, msg, now: float) -> None:
        """Decode the ADUM messages the common dialect does not know, after checking their CRC."""
        frame = bytes(msg.get_msgbuf())
        if len(frame) < 12 or frame[0] != 0xFD:
            return
        msgid = frame[7] | frame[8] << 8 | frame[9] << 16
        extra = {ADUM_GPS_PVT_ID: ADUM_GPS_PVT_CRC_EXTRA, ADUM_AUX_CHANNELS_ID: ADUM_AUX_CHANNELS_CRC_EXTRA}.get(msgid)
        if extra is None:
            return
        length = frame[1]
        end = 10 + length
        if len(frame) < end + 2:
            return
        crc = dbconsole.x25_crc(frame[1:end] + bytes([extra]))
        if crc != (frame[end] | frame[end + 1] << 8):
            return
        payload = dbconsole.frame_payload(frame)
        if msgid == ADUM_GPS_PVT_ID:
            src = frame[5]
            if self.target_system is not None and src != self.target_system:
                return      # another vehicle's GPS
            decoded = decode_pvt(payload)
            with self.lock:
                self.gps_quality.add(now, decoded)
            wall = time.time()
            for listener in list(self.pvt_listeners):
                try:
                    listener(now, wall, decoded)
                except Exception:  # noqa: BLE001 - a broken listener must not stop the telemetry
                    pass
        else:
            import struct
            data = payload.ljust(23, b"\0")
            values = struct.unpack("<11HB", data[:23])
            decoded = {"motor": list(values[:3]), "servo": list(values[3:11]), "armed": bool(values[11])}
        with self.lock:
            self.adum[msgid] = (now, decoded)

    def request_streams(self) -> None:
        """Ask the robot for the rates in STREAMS (standard SET_MESSAGE_INTERVAL; interval -1 switches one off)."""
        for msgid, hz in STREAMS.items():
            if not self.running or not self.streams_enabled:
                return
            self.command_long(CMD_SET_MESSAGE_INTERVAL, msgid, 1e6 / hz if hz > 0 else -1)
            time.sleep(0.03)

    def release_streams(self) -> None:
        """Hand every rate in STREAMS back to the robot's own default (SET_MESSAGE_INTERVAL with interval 0)."""
        for msgid in STREAMS:
            self.command_long(CMD_SET_MESSAGE_INTERVAL, msgid, 0)
            time.sleep(0.03)
        self.streams_requested = False
        self.streams_reason = "handed back to the robot's defaults"

    def _release_quietly(self) -> None:
        """release_streams() for close(): a port that is already gone must not raise."""
        try:
            self.release_streams()
        except Exception:  # noqa: BLE001 - port gone: nothing more to hand back
            pass

    def set_streams(self, on: bool) -> None:
        """Switch the extra telemetry on (ask the rates now, and again after reboots and gaps) or off (hand the rates
        back to the robot's defaults now, from a helper thread)."""
        self.streams_enabled = on
        if on:
            self.streams_last = 0.0
            if self.last_robot_hb is not None:
                self._request_streams_async("switched on")
        elif self.streams_requested:
            threading.Thread(target=self.release_streams, name="robot-streams-off", daemon=True).start()

    def _request_streams_async(self, reason: str) -> None:
        """Send the stream requests from a helper thread (never from the reader), at most once per 2 s."""
        now = time.monotonic()
        if not self.streams_enabled or now - self.streams_last < 2.0:
            return
        self.streams_requested = True
        self.streams_last = now
        self.streams_reason = reason
        threading.Thread(target=self.request_streams, name="robot-streams", daemon=True).start()

    # -- commands --------------------------------------------------------------------------------------------
    def command_long(self, command: int, *params: float) -> None:
        """Send one COMMAND_LONG to the robot (params padded to seven)."""
        p = list(params) + [0.0] * (7 - len(params))
        target = self.target_system if self.target_system is not None else ROBOT_SYSID
        self._send(self.conn.mav.command_long_send, target, self.target_component, command, 0, *p[:7])

    def set_channels(self, pairs: list[tuple[int, int]], duration_ms: int) -> None:
        """Set 1-3 channels (1-based, us; 0 releases) for duration_ms (0 = hold, aux channels only)."""
        check_channel_command(pairs, duration_ms)
        params = [float(duration_ms)]
        for channel, value in pairs:
            params += [float(channel), float(value)]
        self.command_long(CMD_CHANNEL_SET, *params)

    def release_all(self) -> None:
        """Every commanded channel goes back to the pilot at once (sent twice, it costs nothing)."""
        self.command_long(CMD_RELEASE_ALL)
        self.command_long(CMD_RELEASE_ALL)

    def disarm(self) -> None:
        """Release everything, then the standard MAVLink disarm (INAV's own MAV_CMD_COMPONENT_ARM_DISARM)."""
        self.release_all()
        self.command_long(CMD_ARM_DISARM, 0)

    def wait_ack(self, command: int, since: float, timeout: float = 1.0):
        """Wait for a COMMAND_ACK of command received after since; returns (result, reason) or None."""
        deadline = time.monotonic() + timeout
        with self.lock:
            while True:
                for t, cmd, result, reason in reversed(self.acks):
                    if cmd == command and t >= since:
                        return result, reason
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.ack_event.wait(left)

    # -- telemetry -------------------------------------------------------------------------------------------
    def get(self, kind: str, max_age: float = 3.0):
        """Newest message of one type if it is fresher than max_age seconds, else None."""
        with self.lock:
            entry = self.messages.get(kind)
        if entry is None or time.monotonic() - entry[0] > max_age:
            return None
        return entry[1]

    def snapshot(self) -> dict:
        """Everything the window shows, as plain values (None when not received recently)."""
        now = time.monotonic()
        with self.lock:
            hb_entry = self.messages.get("HEARTBEAT")
            last_ack = self.acks[-1] if self.acks else None
            adum = dict(self.adum)
            texts = list(self.statustext)
            frames = self.rx_frames
        state: dict = {"link_age": None if hb_entry is None else now - hb_entry[0], "rx_frames": frames,
                       "statustext": texts, "target": self.target_system}
        with self.lock:
            # DroneBridge units announce themselves with their own HEARTBEAT (autopilot INVALID)
            state["ground_unit"] = any(now - t < 3 and msg.autopilot == self.mavutil.mavlink.MAV_AUTOPILOT_INVALID
                                       for k, (t, msg) in self.messages.items() if k.startswith("HEARTBEAT_"))
        hb = self.get("HEARTBEAT")
        if hb is not None:
            fixed_wing = hb.type == self.mavutil.mavlink.MAV_TYPE_FIXED_WING
            names = PLANE_MODES if fixed_wing else COPTER_MODES
            state["armed"] = bool(hb.base_mode & self.mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            state["mode"] = names.get(hb.custom_mode, str(hb.custom_mode))
            state["vehicle"] = {10: "rover", 11: "boat", 1: "plane", 2: "quad", 15: "tricopter"}.get(hb.type, str(hb.type))
        inav_mode = next((t[2].split("Entering ", 1)[1] for t in reversed(texts) if "Entering " in t[2]), None)
        state["inav_mode"] = inav_mode
        sys_status = self.get("SYS_STATUS")
        if sys_status is not None:
            state["voltage"] = sys_status.voltage_battery / 1000 if sys_status.voltage_battery != 65535 else None
            state["current"] = sys_status.current_battery / 100 if sys_status.current_battery >= 0 else None
            state["battery"] = sys_status.battery_remaining if sys_status.battery_remaining >= 0 else None
        att = self.get("ATTITUDE")
        if att is not None:
            state["roll"], state["pitch"] = math.degrees(att.roll), math.degrees(att.pitch)
            state["yaw"] = (math.degrees(att.yaw) + 360) % 360
        with self.lock:
            quality = self.gps_quality.summary(now)
        gps = self.get("GPS_RAW_INT")
        if quality is not None:
            quality["source"] = "ADUM_GPS_PVT"
            state["gps"] = quality
        elif gps is not None:
            # Standard telemetry (no RTK state, slower): used when the robot does not send ADUM_GPS_PVT
            h_acc = getattr(gps, "h_acc", 0)
            v_acc = getattr(gps, "v_acc", 0)
            state["gps"] = {"source": "GPS_RAW_INT", "fix": gps.fix_type, "fix_name": GPS_FIX.get(gps.fix_type, str(gps.fix_type)),
                            "sats": None if gps.satellites_visible == 255 else gps.satellites_visible,
                            "lat": gps.lat / 1e7, "lon": gps.lon / 1e7,
                            "h_acc_cm": h_acc / 10 if h_acc else None, "v_acc_cm": v_acc / 10 if v_acc else None,
                            "pdop": None if gps.eph == 65535 else gps.eph / 100, "s_acc_cms": None}
        current = self.get("MISSION_CURRENT")
        if current is not None:
            # seq is 0-based; INAV fills total and mission_state (MAVLink 2 extensions)
            state["mission"] = {"seq": current.seq, "total": getattr(current, "total", None),
                                "state": MISSION_STATES.get(getattr(current, "mission_state", 0), "unknown")}
        vfr = self.get("VFR_HUD")
        if vfr is not None:
            state["speed"] = vfr.groundspeed
            state["heading"] = vfr.heading
        rc = self.get("RC_CHANNELS")
        if rc is not None:
            state["rc"] = [getattr(rc, f"chan{i}_raw") for i in range(1, CHANNEL_COUNT + 1)][:max(rc.chancount, 8)]
            state["rssi"] = None if rc.rssi == 255 else round(rc.rssi * 100 / 254)
        radio = self.get("RADIO_STATUS", 5)
        if radio is not None:
            state["radio_rssi"], state["radio_remrssi"] = radio.rssi, radio.remrssi
        aux = adum.get(ADUM_AUX_CHANNELS_ID)
        if aux is not None and now - aux[0] < 3:
            state["aux"] = aux[1]
        if last_ack is not None:
            t, cmd, result, reason = last_ack
            state["last_ack"] = {"age": now - t, "command": cmd, "result": MAV_RESULTS.get(result, str(result)),
                                 "reason": ACK_REASONS.get(reason, str(reason)) if cmd in (CMD_CHANNEL_SET, CMD_RELEASE_ALL) else ""}
        return state


def main(argv: list[str] | None = None) -> int:
    """Command line: status, set, release."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("device", help="serial port of the DroneBridge ground unit, or e.g. tcp:127.0.0.1:5764")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sysid", type=int, default=ROBOT_SYSID,
                    help=f"MAVLink system id of the robot (default {ROBOT_SYSID}); other vehicles are ignored")
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("status")
    s = sub.add_parser("set", help="set one channel: CHANNEL US MS (MS 0 = hold, aux only)")
    s.add_argument("channel", type=int)
    s.add_argument("us", type=int)
    s.add_argument("ms", type=int)
    sub.add_parser("release")
    a = ap.parse_args(argv)
    link = RobotLink(a.device, a.baud, target_system=a.sysid)
    try:
        deadline = time.monotonic() + 5
        while link.get("HEARTBEAT") is None and time.monotonic() < deadline:
            time.sleep(0.1)
        if link.get("HEARTBEAT") is None:
            print("no heartbeat from the robot within 5 s", file=sys.stderr)
            return 1
        if a.cmd in ("set", "release"):
            since = time.monotonic()
            if a.cmd == "set":
                link.set_channels([(a.channel, a.us)], a.ms)
                command = CMD_CHANNEL_SET
            else:
                link.release_all()
                command = CMD_RELEASE_ALL
            ack = link.wait_ack(command, since)
            if ack is None:
                print("no COMMAND_ACK (lost packet? the robot did nothing)")
                return 1
            print(f"{MAV_RESULTS.get(ack[0], ack[0])}: {ACK_REASONS.get(ack[1], ack[1])}")
            if a.cmd == "set" and a.ms == 0:
                print("hold: kept while this tool runs; Ctrl+C ends it (robot drops it 3 s later)")
                while True:
                    time.sleep(1)
            return 0 if ack[0] == 0 else 1
        while True:
            s = link.snapshot()
            s.pop("statustext")
            print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in s.items()})
            time.sleep(1)
    except KeyboardInterrupt:
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
