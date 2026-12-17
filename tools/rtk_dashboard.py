#!/usr/bin/env python3
"""RTK link dashboard for the DroneBridge base on USB: what goes up (RTCM) and what comes back (INAV, GPS).

    PC (this tool) --USB--> C3 base (GND) ))) ESP-NOW ))) S3 AIR --UART--> INAV
                                                            \\--RTCM UART--> F9P UART1, F9P UART2 --> INAV GPS

Upward: RTCM3 frames from a source are sent to the base as MAVLink GPS_RTCM_DATA (#233), like a GCS does. The AIR
re-assembles them and writes raw RTCM to the F9P.
  (default)        synthetic RTCM 1005 + a filler frame once a second (bench: checks the path, gives no RTK fix)
  --file X         replay a raw RTCM3 file (u-center / str2str recording)
  --base PORT      live RTCM3 from a base receiver on a serial port
  --no-rtcm        watch only

Downward: the robot INAV's HEARTBEAT, SYS_STATUS and ADUM_GPS_PVT (13000, INAV mavlink_adum_gps_pvt = ON) with the
RTK state, plus DroneBridge RADIO_STATUS and STATUSTEXT.

Watch only: this tool never sends a GCS heartbeat, so it can not become the robot's RC link (robot_gui.py does that).

  ~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101
  ~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101 --base /dev/cu.usbserial-XXXX --base-baud 115200
  ~/venv-mav/bin/python tools/rtk_dashboard.py /dev/cu.usbmodem113101 --no-rtcm --once    one snapshot, then exit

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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "test"))
import rtk_emulator  # noqa: E402  (RTCM3 frames, synthetic source and GPS_RTCM_DATA fragmentation)
import robot_link  # noqa: E402  (MAVLink reader, ADUM_GPS_PVT decoding and GPS quality summary)

RATE_WINDOW_S = 5.0


class RtcmStats:
    """Counts what was sent upward: frames, bytes, message types and the send rate of the last seconds."""

    def __init__(self, source: str):
        """:param source: Human readable name of the RTCM source"""
        self.source = source
        self.lock = threading.Lock()
        self.frames = 0
        self.bytes = 0
        self.messages = 0
        self.errors = 0
        self.by_type: collections.Counter = collections.Counter()
        self.recent: collections.deque = collections.deque()     # (time, bytes)
        self.last_time: float | None = None
        self.last_error = ""

    def add(self, now: float, frame: bytes, messages: int) -> None:
        """Record one sent RTCM3 frame and the number of GPS_RTCM_DATA messages it took."""
        with self.lock:
            self.frames += 1
            self.bytes += len(frame)
            self.messages += messages
            self.by_type[rtk_emulator.rtcm3_message_type(frame)] += 1
            self.recent.append((now, len(frame)))
            self.last_time = now
            while self.recent and now - self.recent[0][0] > RATE_WINDOW_S:
                self.recent.popleft()

    def fail(self, error: str) -> None:
        """Record a send or source error (the sender keeps going)."""
        with self.lock:
            self.errors += 1
            self.last_error = error

    def summary(self, now: float) -> dict:
        """Plain values for the display."""
        with self.lock:
            while self.recent and now - self.recent[0][0] > RATE_WINDOW_S:
                self.recent.popleft()
            return {"source": self.source, "frames": self.frames, "bytes": self.bytes, "messages": self.messages,
                    "errors": self.errors, "last_error": self.last_error,
                    "frames_per_s": len(self.recent) / RATE_WINDOW_S,
                    "bytes_per_s": sum(b for _, b in self.recent) / RATE_WINDOW_S,
                    "age_s": None if self.last_time is None else now - self.last_time,
                    "types": dict(self.by_type.most_common(8))}


class _LockedMav:
    """Lets rtk_emulator.RtcmSender write through the link's write lock (the reader thread shares the port)."""

    def __init__(self, link: robot_link.RobotLink):
        self.link = link

    def gps_rtcm_data_send(self, *args) -> None:
        """Send one GPS_RTCM_DATA message."""
        self.link._send(self.link.conn.mav.gps_rtcm_data_send, *args)


class _LockedConnection:
    """Minimal connection object for rtk_emulator.RtcmSender."""

    def __init__(self, link: robot_link.RobotLink):
        self.mav = _LockedMav(link)


def source_args(args: argparse.Namespace) -> argparse.Namespace:
    """Arguments for rtk_emulator.frame_source: runs until the tool is stopped."""
    return argparse.Namespace(duration=math.inf, file=args.file, loop=True, interval=args.interval, base=args.base,
                              base_baud=args.base_baud, station_id=0, ecef=rtk_emulator.EXAMPLE_BASE_ECEF_M,
                              filler_bytes=args.filler_bytes)


def rtcm_loop(link: robot_link.RobotLink, args: argparse.Namespace, stats: RtcmStats, stop: threading.Event) -> None:
    """Send RTCM3 frames from the selected source to the base until stop is set; errors are counted, not fatal."""
    sender = rtk_emulator.RtcmSender(_LockedConnection(link))
    while not stop.is_set():
        try:
            for frame in rtk_emulator.frame_source(source_args(args)):
                if stop.is_set():
                    return
                before = sender.messages_sent
                sender.send_frame(frame)
                stats.add(time.monotonic(), frame, sender.messages_sent - before)
        except Exception as exc:  # noqa: BLE001 - a base receiver unplugged etc.: show it and retry
            stats.fail(str(exc))
        stop.wait(1.0)


def _fmt(value, spec: str = "", unit: str = "", none: str = "-") -> str:
    """Format a number with unit, or a dash when it is unknown."""
    if value is None:
        return none
    return f"{value:{spec}}{unit}"


def render(state: dict, rtcm: dict | None, port: str, now_text: str) -> str:
    """
    Build the dashboard text from a RobotLink snapshot and the RTCM statistics.

    :param state: robot_link.RobotLink.snapshot()
    :param rtcm: RtcmStats.summary(), None in watch-only mode
    :param port: Base port name
    :param now_text: Wall clock text for the header
    :return: Multi-line text
    """
    lines = [f"RTK DASHBOARD   base {port}   {now_text}", "=" * 78]
    link_age = state.get("link_age")
    vehicle_ok = link_age is not None and link_age < 3
    lines.append("LINK")
    lines.append(f"  base unit heartbeat  {'yes' if state.get('ground_unit') else 'NO (base not answering?)'}")
    lines.append(f"  robot heartbeat      {'OK' if vehicle_ok else 'MISSING'}   age {_fmt(link_age, '.1f', ' s')}"
                 f"   sysid {_fmt(state.get('target'))}   frames {state.get('rx_frames', 0)}")
    lines.append(f"  radio rssi / remote  {_fmt(state.get('radio_rssi'))} / {_fmt(state.get('radio_remrssi'))}")
    lines.append("")
    lines.append("ROBOT (INAV)")
    if "armed" in state:
        lines.append(f"  {state.get('vehicle', '?')}   {'ARMED' if state['armed'] else 'disarmed'}   "
                     f"mode {state.get('inav_mode') or state.get('mode', '-')}")
    else:
        lines.append("  no heartbeat yet")
    lines.append(f"  battery {_fmt(state.get('voltage'), '.2f', ' V')}   current {_fmt(state.get('current'), '.1f', ' A')}")
    lines.append("")
    lines.append("GPS (F9P -> INAV -> ADUM_GPS_PVT)")
    gps = state.get("gps")
    if gps is None:
        lines.append("  no GPS messages (INAV: feature GPS, mavlink_adum_gps_pvt = ON; F9P UART2 -> INAV UART4)")
    else:
        corrections = gps.get("flags") is not None and bool(gps["flags"] & 2)
        lines.append(f"  fix {gps.get('fix_name', '-'):<10}  sats {_fmt(gps.get('sats'))}   pDOP {_fmt(gps.get('pdop'), '.2f')}"
                     f"   corrections used {'yes' if corrections else 'no'}"
                     f"   age {_fmt(gps.get('corr_age_s'), '.1f', ' s')}   source {gps.get('source')}")
        lines.append(f"  accuracy h {_fmt(gps.get('h_acc_cm'), '.1f', ' cm')}   v {_fmt(gps.get('v_acc_cm'), '.1f', ' cm')}"
                     f"   speed {_fmt(gps.get('s_acc_cms'), '.1f', ' cm/s')}")
        lines.append(f"  position {_fmt(gps.get('lat'), '.7f')} {_fmt(gps.get('lon'), '.7f')}   "
                     f"rate {_fmt(gps.get('rate_hz'), '.1f', ' Hz')}   age {_fmt(gps.get('age_s'), '.1f', ' s')}")
        if "pct_rtk_fixed" in gps:
            lines.append(f"  last {gps['window_s']:.0f} s: RTK fixed {gps['pct_rtk_fixed']:.0f} %   RTK {gps['pct_rtk']:.0f} %"
                         f"   no 3D {gps['pct_no_3d']:.0f} %   h acc min/avg/max "
                         f"{_fmt(gps.get('h_acc_min_cm'), '.1f')}/{_fmt(gps.get('h_acc_avg_cm'), '.1f')}/"
                         f"{_fmt(gps.get('h_acc_max_cm'), '.1f')} cm")
    lines.append("")
    lines.append("RTCM UP (PC -> base -> AIR -> F9P UART1)")
    if rtcm is None:
        lines.append("  off (--no-rtcm)")
    else:
        lines.append(f"  source {rtcm['source']}")
        lines.append(f"  sent {rtcm['frames']} frames / {rtcm['bytes']} bytes in {rtcm['messages']} GPS_RTCM_DATA"
                     f"   now {rtcm['frames_per_s']:.1f} frames/s, {rtcm['bytes_per_s']:.0f} B/s"
                     f"   last {_fmt(rtcm['age_s'], '.1f', ' s ago')}")
        if rtcm["types"]:
            lines.append("  types " + "  ".join(f"{t}:{n}" for t, n in rtcm["types"].items()))
        if rtcm["errors"]:
            lines.append(f"  ERRORS {rtcm['errors']}: {rtcm['last_error']}")
    lines.append("")
    lines.append("MESSAGES")
    for t, severity, text in state.get("statustext", [])[-6:]:
        lines.append(f"  {time.strftime('%H:%M:%S', time.localtime(t))} [{severity}] {text}")
    if not state.get("statustext"):
        lines.append("  -")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    """Parse the command line, run the dashboard until Ctrl+C."""
    parser = argparse.ArgumentParser(description="RTK link dashboard on the DroneBridge base's USB port.")
    parser.add_argument("port", help="serial port of the base (e.g. /dev/cu.usbmodem113101)")
    parser.add_argument("--baud", type=int, default=115200, help="baud (ignored by USB/JTAG ports)")
    parser.add_argument("--sysid", type=int, default=robot_link.ROBOT_SYSID,
                        help=f"robot MAVLink system id (default {robot_link.ROBOT_SYSID}; other vehicles are ignored)")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--file", help="replay this raw RTCM3 file (looped)")
    source.add_argument("--base", help="serial port of a base receiver that outputs RTCM3")
    source.add_argument("--no-rtcm", action="store_true", help="send no corrections, watch only")
    parser.add_argument("--base-baud", type=int, default=115200, help="baud of the --base receiver")
    parser.add_argument("--interval", type=float, default=0.1, help="seconds between frames when replaying --file")
    parser.add_argument("--filler-bytes", type=int, default=600, help="synthetic: filler payload bytes per second")
    parser.add_argument("--refresh", type=float, default=0.5, help="screen refresh in seconds")
    parser.add_argument("--once", type=float, nargs="?", const=5.0, metavar="SECONDS",
                        help="collect for SECONDS (default 5), print one snapshot and exit")
    args = parser.parse_args(argv)
    if not 6 <= args.filler_bytes <= 1023:
        parser.error("--filler-bytes must be 6..1023")

    link = robot_link.RobotLink(args.port, baud=args.baud, target_system=args.sysid, heartbeat=False)
    stop = threading.Event()
    stats = None
    if not args.no_rtcm:
        name = f"file {args.file}" if args.file else f"base receiver {args.base} @ {args.base_baud}" if args.base \
            else "synthetic (1005 + filler, 1/s) - bench only, no RTK fix"
        stats = RtcmStats(name)
        threading.Thread(target=rtcm_loop, args=(link, args, stats, stop), name="rtcm-tx", daemon=True).start()
    try:
        if args.once is not None:
            time.sleep(args.once)
            print(render(link.snapshot(), stats.summary(time.monotonic()) if stats else None, args.port,
                         time.strftime("%H:%M:%S")))
            return 0
        while True:
            text = render(link.snapshot(), stats.summary(time.monotonic()) if stats else None, args.port,
                          time.strftime("%H:%M:%S"))
            sys.stdout.write("\x1b[H\x1b[2J" + text + "\n\nCtrl+C to quit\n")
            sys.stdout.flush()
            time.sleep(args.refresh)
    except KeyboardInterrupt:
        return 0
    finally:
        stop.set()
        link.close()


if __name__ == "__main__":
    sys.exit(main())
