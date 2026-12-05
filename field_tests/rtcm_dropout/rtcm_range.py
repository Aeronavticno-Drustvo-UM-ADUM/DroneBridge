#!/usr/bin/env python3
"""
RTCM link range test: how many RTK corrections from the base reach the rover, second by second and per stop.

No GNSS is involved. The base laptop plays the base F9P, the rover laptop reads what the AIR receives:

    laptop A: rtcm_range.py tx --USB--> base C3 (base-c3-xiao-usb-rtcm, raw RTCM in)
                                         ))) ESP-NOW )))
    laptop B: rtcm_range.py rx <--USB-- test AIR C3 (air-c3-xiao-usb-test, #233 out on USB)

tx sends the field base's epoch (1005, 1074, 1084, 1094, 1124, 1230: about 720 B) 3 times a second, paced like the
F9P's 115200 baud UART. Every frame is a valid RTCM3 frame (CRC-24Q) that carries a running number, so rx knows
exactly which frames were lost, late or duplicated, without a common clock between the two laptops.

While running, type a note and press Enter (for example "50m") on either side: it is stored with the time. rx prints
a table at the end with the loss between consecutive notes, i.e. per stop when you type a note at every stop.

Opening the USB port of an ESP32-C3 resets it: both scripts wait for the board to boot before they start.

Requirements: pip install pymavlink pyserial (for example ~/venv-mav/bin/python).

Examples:
    ~/venv-mav/bin/python field_tests/rtcm_dropout/rtcm_range.py tx /dev/cu.usbmodem1101 --log base.csv
    ~/venv-mav/bin/python field_tests/rtcm_dropout/rtcm_range.py rx /dev/cu.usbmodem1401 --log rover.csv
    ~/venv-mav/bin/python field_tests/rtcm_dropout/rtcm_range.py self-test
"""

import argparse
import collections
import csv
import importlib.util
import os
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")

_here = os.path.dirname(os.path.abspath(__file__))
# rtk_emulator.py lives in the repo's test/ folder; a copy next to this script (e.g. on a USB stick) also works.
_emu = next((path for path in (os.path.join(_here, "rtk_emulator.py"),
                               os.path.join(_here, "..", "..", "test", "rtk_emulator.py")) if os.path.isfile(path)),
            None)
if _emu is None:
    sys.exit("rtk_emulator.py not found: put it next to rtcm_range.py or run from the DroneBridge repo")
_spec = importlib.util.spec_from_file_location("rtk_emulator", _emu)
rtk = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rtk)       # needs pymavlink and pyserial

import serial                       # noqa: E402  (after the rtk_emulator import, which checks for pyserial)
from pymavlink import mavutil       # noqa: E402

# The field base of 12 Nov 2026: message number and payload bytes. Each frame adds 6 bytes of framing.
LAYOUTS = {
    "real": [(1005, 19), (1074, 154), (1084, 167), (1094, 152), (1124, 181), (1230, 8)],
    "heavy": [(1005, 19), (1077, 420), (1087, 360), (1097, 420), (1127, 470), (1230, 8)],
}
MAGIC = b"\xadR"                    # marks frames made by this script: payload bytes 6-7
HEADER_BYTES = 8                    # 12-bit message number + 4 spare bits, 4-byte counter, 2-byte magic
UART_BYTES_PER_S = 11520.0          # 115200 baud 8N1, like the base F9P UART
BOOT_WAIT_S = 2.0
DRAIN_S = 1.0                       # rx: read and drop the backlog the AIR buffered while the port was closed
RESTART_GAP = 1000                  # a counter this far below the highest one means tx was restarted


def make_frame(message_type: int, payload_length: int, counter: int) -> bytes:
    """
    Builds one valid RTCM3 frame that carries a running number.

    :param message_type: RTCM message number written into the first 12 bits
    :param payload_length: Payload bytes; raised to the header size if smaller
    :param counter: Running number of the frame, 0..2^32-1
    :return: Complete RTCM3 frame (preamble, length, payload, CRC-24Q)
    """
    payload_length = max(HEADER_BYTES, min(1023, payload_length))
    head = bytes([(message_type >> 4) & 0xFF, (message_type << 4) & 0xF0]) + counter.to_bytes(4, "big") + MAGIC
    body = bytes((counter * 31 + i) & 0xFF for i in range(payload_length - HEADER_BYTES))
    return rtk.build_rtcm3_frame(head + body)


def frame_counter(frame: bytes):
    """
    Reads the running number of a frame made by make_frame.

    :param frame: Complete RTCM3 frame with a valid CRC
    :return: The running number, or None if the frame was not made by this script
    """
    if len(frame) < 3 + HEADER_BYTES + 3 or frame[9:11] != MAGIC:
        return None
    return int.from_bytes(frame[5:9], "big")


class Notes:
    """Collects the notes typed on stdin, with the time they were typed."""

    def __init__(self):
        """Starts the stdin reader thread."""
        self.lock = threading.Lock()
        self.pending = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        """Reads stdin lines until it closes and queues each non-empty line as a note."""
        for line in sys.stdin:
            text = line.strip()
            if text:
                with self.lock:
                    self.pending.append((time.time(), text))

    def take(self) -> list:
        """
        :return: Notes typed since the last call, as (unix time, text)
        """
        with self.lock:
            notes, self.pending = self.pending, []
        return notes


def open_csv(path: str, header: list):
    """
    Opens a CSV log and writes its header.

    :param path: File path, or None for no log
    :param header: Column names
    :return: (file, csv writer), or (None, None)
    """
    if not path:
        return None, None
    handle = open(path, "w", newline="")
    writer = csv.writer(handle)
    writer.writerow(header)
    return handle, writer


def run_tx(args) -> int:
    """
    Sends numbered RTCM epochs into the base's USB until Ctrl-C or --duration.

    :param args: Parsed command line
    :return: Exit code
    """
    layout = LAYOUTS[args.layout]
    port = serial.Serial(args.port, 115200, timeout=0, write_timeout=1)
    print(f"opened {args.port}, waiting {BOOT_WAIT_S:.0f} s for the base to boot")
    time.sleep(BOOT_WAIT_S)
    port.reset_input_buffer()
    log, writer = open_csv(args.log, ["unix_time", "frames_sent", "bytes_sent", "last_counter", "note"])
    notes = Notes()
    counter = args.start
    start = time.monotonic()
    next_epoch = start
    second_start, second_frames, second_bytes = time.monotonic(), 0, 0
    total_frames = total_bytes = write_errors = 0
    last_status = start
    epoch_bytes = sum(n + 6 for _, n in layout)
    print(f"sending {args.layout} epochs ({len(layout)} frames, {epoch_bytes} B) {args.rate:g}/s; "
          "type a note + Enter to mark a stop, Ctrl-C to end")
    try:
        while args.duration is None or time.monotonic() - start < args.duration:
            for message_type, length in layout:
                frame = make_frame(message_type, length, counter)
                try:
                    port.write(frame)
                except serial.SerialTimeoutException:
                    write_errors += 1
                counter = (counter + 1) & 0xFFFFFFFF
                second_frames += 1
                second_bytes += len(frame)
                time.sleep(len(frame) / UART_BYTES_PER_S)      # time on the wire of a 115200 baud UART
            total_frames += len(layout)
            total_bytes += epoch_bytes
            next_epoch += 1.0 / args.rate
            time.sleep(max(0.0, next_epoch - time.monotonic()))
            now = time.monotonic()
            if now - second_start >= 1.0:
                typed = notes.take()
                if writer:
                    writer.writerow([f"{time.time():.3f}", second_frames, second_bytes, (counter - 1) & 0xFFFFFFFF,
                                     " | ".join(t for _, t in typed)])
                    log.flush()
                for _, text in typed:
                    print(f"  note: {text}")
                second_start, second_frames, second_bytes = now, 0, 0
            if now - last_status >= 5.0:
                last_status = now
                elapsed = now - start
                print(f"{elapsed:6.0f} s  frames {total_frames}  {total_bytes / elapsed:6.0f} B/s  "
                      f"next counter {counter}  write timeouts {write_errors}")
    except KeyboardInterrupt:
        pass
    print(f"sent {total_frames} frames, {total_bytes} B, counters {args.start}..{(counter - 1) & 0xFFFFFFFF}")
    if log:
        log.close()
    return 0


class RxStats:
    """Loss bookkeeping from the running numbers of the received frames."""

    def __init__(self):
        """Starts with nothing received."""
        self.reset()

    def reset(self) -> None:
        """Forgets everything, for example after the sender was restarted."""
        self.seen = set()
        self.first = None
        self.highest = None
        self.missing = 0          # counters skipped and not (yet) received late
        self.late = 0
        self.duplicates = 0
        self.received = 0

    def add(self, counter: int) -> bool:
        """
        Records one received frame.

        :param counter: Running number of the frame
        :return: True if the sender looks restarted (counter far below the highest one) and the stats were reset
        """
        restarted = self.highest is not None and counter < self.highest - RESTART_GAP
        if restarted:
            self.reset()
        if counter in self.seen:
            self.duplicates += 1
            return restarted
        self.seen.add(counter)
        self.received += 1
        if self.highest is None:
            self.first = self.highest = counter
        elif counter > self.highest:
            self.missing += counter - self.highest - 1
            self.highest = counter
        elif counter >= self.first:
            self.late += 1
            self.missing -= 1
        return restarted

    def expected(self) -> int:
        """
        :return: Frames sent between the first and the highest received running number
        """
        return 0 if self.highest is None else self.highest - self.first + 1


def drain_backlog(link, seconds: float) -> int:
    """
    Reads and drops everything the AIR sends for a while after the port was opened.

    The AIR's USB keeps a backlog of old corrections (about 80 frames) while nobody reads the port. Counting it would
    show a large fake loss at the start: the old frames, then a jump to the live running numbers.

    :param link: mavutil serial connection to the AIR
    :param seconds: How long to drop data
    :return: Number of bytes dropped
    """
    dropped = 0
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        chunk = link.port.read(4096)
        dropped += len(chunk)
        if not chunk:
            time.sleep(0.01)          # the port may be non-blocking: do not spin
    link.port.reset_input_buffer()
    return dropped


def run_rx(args) -> int:
    """
    Reads GPS_RTCM_DATA from the test AIR's USB, checks every RTCM frame and reports loss until Ctrl-C or --duration.

    :param args: Parsed command line
    :return: Exit code
    """
    link = mavutil.mavlink_connection(args.port, baud=115200, source_system=254)
    print(f"opened {args.port}, waiting {BOOT_WAIT_S:.0f} s for the AIR to boot")
    time.sleep(BOOT_WAIT_S)
    print(f"dropped {drain_backlog(link, DRAIN_S)} B of old buffered data")
    reassembler = rtk.RtcmReassembler()
    parser = rtk.Rtcm3Parser()
    stats = RxStats()
    notes = Notes()
    log, writer = open_csv(args.log, ["unix_time", "frames_rx", "bytes_rx", "lost_this_s", "lost_total",
                                      "expected_total", "late_total", "dup_total", "foreign_frames",
                                      "rssi", "noise", "note"])
    segments = [(time.time(), "start", 0, 0)]     # (time, note, expected so far, missing so far)
    start = time.monotonic()
    second_start = start
    second_frames = second_bytes = foreign = 0
    second_missing_start = 0
    rssi = noise = ""
    recent = collections.deque()                  # (monotonic time, expected, missing) for the 5 s loss
    print("waiting for corrections; type a note + Enter at every stop (e.g. 50m), Ctrl-C to end")
    try:
        while args.duration is None or time.monotonic() - start < args.duration:
            msg = link.recv_match(type=["GPS_RTCM_DATA", "RADIO_STATUS"], blocking=True, timeout=0.2)
            if msg is not None and msg.get_type() == "RADIO_STATUS":
                rssi, noise = msg.rssi, msg.noise
            elif msg is not None:
                block = reassembler.add(msg.flags, bytes(msg.data[:msg.len]))
                for frame in parser.feed(block) if block else []:
                    counter = frame_counter(frame)
                    if counter is None:
                        foreign += 1          # valid RTCM that rtcm_range tx did not make (e.g. a real base)
                        continue
                    if stats.add(counter):
                        print("  sender restarted: statistics reset")
                        second_missing_start = 0
                        segments.append((time.time(), "tx restart", 0, 0))
                    second_frames += 1
                    second_bytes += len(frame)
            now = time.monotonic()
            if now - second_start < 1.0:
                continue
            typed = notes.take()
            lost_this_s = stats.missing - second_missing_start
            second_missing_start = stats.missing
            recent.append((now, stats.expected(), stats.missing))
            while recent and now - recent[0][0] > 5.0:
                recent.popleft()
            span_expected = recent[-1][1] - recent[0][1]
            span_missing = recent[-1][2] - recent[0][2]
            loss_5s = 100.0 * span_missing / span_expected if span_expected > 0 else 0.0
            if writer:
                writer.writerow([f"{time.time():.3f}", second_frames, second_bytes, lost_this_s, stats.missing,
                                 stats.expected(), stats.late, stats.duplicates, foreign, rssi, noise,
                                 " | ".join(t for _, t in typed)])
                log.flush()
            for when, text in typed:
                segments.append((when, text, stats.expected(), stats.missing))
                print(f"  note: {text}")
            total_loss = 100.0 * stats.missing / stats.expected() if stats.expected() else 0.0
            print(f"{now - start:6.0f} s  rx {second_frames:3d} fr/s {second_bytes:5d} B/s  "
                  f"loss 5 s {loss_5s:5.1f} %  total {stats.missing}/{stats.expected()} ({total_loss:.1f} %)  "
                  f"late {stats.late} dup {stats.duplicates}" + (f"  rssi {rssi}" if rssi != "" else ""))
            second_start, second_frames, second_bytes = now, 0, 0
    except KeyboardInterrupt:
        pass
    segments.append((time.time(), "end", stats.expected(), stats.missing))
    print("\nloss between notes (note = the stop that starts there)")
    print(f"{'from note':<16}{'seconds':>8}{'expected':>10}{'lost':>8}{'loss %':>8}")
    for (t0, text, e0, m0), (t1, _, e1, m1) in zip(segments, segments[1:]):
        expected, lost = e1 - e0, m1 - m0
        loss = f"{100.0 * lost / expected:.1f}" if expected > 0 else "-"
        print(f"{text[:15]:<16}{t1 - t0:8.0f}{expected:10d}{lost:8d}{loss:>8}")
    print(f"CRC-bad or non-RTCM bytes skipped: {parser.skipped_bytes}, fragments discarded: {reassembler.discarded}, "
          f"valid frames from another source: {foreign}")
    if log:
        log.close()
    return 0


def self_test() -> int:
    """
    Checks frame building, numbering and the loss bookkeeping without any hardware.

    :return: 0 on success, 1 on failure
    """
    frames = [make_frame(t, n, 1000 + i) for i, (t, n) in enumerate(LAYOUTS["real"])]
    parsed = rtk.Rtcm3Parser().feed(b"\x00junk" + b"".join(frames))
    ok = parsed == frames and [frame_counter(f) for f in parsed] == list(range(1000, 1006))
    ok &= [rtk.rtcm3_message_type(f) for f in frames] == [t for t, _ in LAYOUTS["real"]]
    ok &= frame_counter(rtk.build_rtcm3_frame(bytes(20))) is None
    stats = RxStats()
    for counter in [1, 2, 5, 3, 3, 6]:            # 4 lost, 3 late, one duplicate
        stats.add(counter)
    ok &= (stats.missing, stats.late, stats.duplicates, stats.expected()) == (1, 1, 1, 6)
    ok &= stats.add(10) is False and stats.add(5000) is False and stats.add(7) is True
    print("self-test", "passed" if ok else "FAILED")
    return 0 if ok else 1


def main() -> int:
    """
    Parses the command line and runs the chosen mode.

    :return: Exit code
    """
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)
    tx = sub.add_parser("tx", help="base laptop: send numbered RTCM into the base's USB")
    tx.add_argument("port", help="USB port of the base C3 (base-c3-xiao-usb-rtcm)")
    tx.add_argument("--rate", type=float, default=3.0, help="epochs per second (field base: 3)")
    tx.add_argument("--layout", choices=sorted(LAYOUTS), default="real", help="epoch content (default: real)")
    tx.add_argument("--start", type=int, default=0, help="first running number")
    tx.add_argument("--duration", type=float, help="seconds to run (default: until Ctrl-C)")
    tx.add_argument("--log", help="CSV log, one row per second")
    rx = sub.add_parser("rx", help="rover laptop: read and check what the test AIR receives")
    rx.add_argument("port", help="USB port of the test AIR C3 (air-c3-xiao-usb-test)")
    rx.add_argument("--duration", type=float, help="seconds to run (default: until Ctrl-C)")
    rx.add_argument("--log", help="CSV log, one row per second")
    sub.add_parser("self-test", help="check the frame and loss logic without hardware")
    args = parser.parse_args()
    if args.mode == "tx":
        return run_tx(args)
    if args.mode == "rx":
        return run_rx(args)
    return self_test()


if __name__ == "__main__":
    sys.exit(main())
