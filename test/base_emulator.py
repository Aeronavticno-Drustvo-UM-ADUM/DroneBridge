#!/usr/bin/env python3
"""
RTK base station emulator: sends raw RTCM3 corrections on a serial port, like a u-blox F9P base does.

    PC (this script) --USB-TTL adapter TX--> GND ESP32 RTCM input UART RX (e.g. C6 GPIO17)

Every epoch contains the six messages of the user's field base (measured from its log, 12 Nov 2026):

    1005 (25 B), 1074 (160 B), 1084 (173 B), 1094 (158 B), 1124 (187 B), 1230 (10 B)  = 713 B per epoch

Sizes are complete frames on the wire (preamble, length, payload, CRC-24Q). The MSM4 messages are structurally valid
(header, satellite/signal/cell masks and data fields consistent with the frame length) with a real GNSS epoch time,
so a decoder can parse them; the observation values are synthetic and change every epoch. 1005 carries a fixed base
position with a sub-centimetre offset that changes every epoch (cycle of 64), 1230 cycles its 3 reserved bits
(cycle of 8), so consecutive copies of every frame differ. All frames have a valid CRC-24Q.

Frames are paced by their time on the wire at the configured baud (8N1: baud / 10 bytes per second), the epochs follow
each other at --rate per second. --junk puts non-RTCM bytes (random bytes, NMEA, UBX) between some frames to exercise
the receiver's RTCM framer. A status line is printed every 5 s.

Requirements: Python 3.8+, pyserial (pip install pyserial). No MAVLink.

Examples:
    python3 test/base_emulator.py --port /dev/cu.usbserial-11320
    python3 test/base_emulator.py --port /dev/cu.usbserial-11320 --rate 3 --duration 60 --junk
    python3 test/base_emulator.py --self-test
"""

import argparse
import math
import random
import sys
import time

# Frame sizes of one epoch of the field base on the wire (6 bytes framing + payload).
EPOCH_LAYOUT = [(1005, 25), (1074, 160), (1084, 173), (1094, 158), (1124, 187), (1230, 10)]
FRAME_OVERHEAD = 6
STATUS_PERIOD_S = 5.0
STATION_ID = 0                      # F9P default reference station ID
BASE_LLH = (48.137, 11.575, 520.0)  # plausible base antenna position (latitude, longitude in degrees, height in m)
GPS_UNIX_OFFSET_S = 315964800       # 1980-01-06 in Unix time
GPS_LEAP_S = 18                     # GPS - UTC

# Per MSM4 message: GNSS name, satellite ID range (1-based mask bit positions) and preferred signal IDs.
MSM_SYSTEMS = {
    1074: ("GPS", 32, (2, 17, 15)),      # L1 C/A, L2C(L), L2C(M)
    1084: ("GLONASS", 24, (2, 8, 3)),    # G1 C/A, G2 C/A, G1 P
    1094: ("Galileo", 36, (2, 14, 15)),  # E1 C, E5b I, E5b Q
    1124: ("BeiDou", 37, (2, 14, 8)),    # B1I, B2I, B3I
}

_CRC_TABLE = []


def _build_crc_table() -> None:
    """Fills the 256-entry lookup table for the CRC-24Q polynomial 0x1864CFB."""
    for byte in range(256):
        crc = byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
        _CRC_TABLE.append(crc & 0xFFFFFF)


_build_crc_table()


def crc24q(data: bytes) -> int:
    """
    Calculates the CRC-24Q checksum used by RTCM3 (table driven).

    :param data: Bytes from the preamble up to the end of the payload
    :return: 24-bit CRC value
    """
    crc = 0
    for byte in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _CRC_TABLE[(crc >> 16) ^ byte]
    return crc


def crc24q_bitwise(data: bytes) -> int:
    """
    Reference bit-by-bit CRC-24Q, independent of the table version; used by the self-test.

    :param data: Bytes from the preamble up to the end of the payload
    :return: 24-bit CRC value
    """
    crc = 0
    for byte in data:
        crc ^= byte << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def build_frame(payload: bytes) -> bytes:
    """
    Wraps an RTCM3 message payload into a complete frame: 0xD3, 6 reserved bits, 10-bit length, payload, CRC-24Q.

    :param payload: Message payload, 0..1023 bytes
    :return: Complete frame
    """
    if len(payload) > 1023:
        raise ValueError("RTCM3 payload longer than 1023 bytes")
    body = bytes([0xD3, (len(payload) >> 8) & 0x03, len(payload) & 0xFF]) + payload
    return body + crc24q(body).to_bytes(3, "big")


class BitWriter:
    """Collects big-endian bit fields as used in RTCM3 payloads."""

    def __init__(self):
        """Starts with an empty bit buffer."""
        self.value = 0
        self.bits = 0

    def put(self, value: int, width: int) -> None:
        """
        Appends an unsigned or two's-complement signed field.

        :param value: Field value; negative values are stored as two's complement
        :param width: Field width in bits
        """
        self.value = (self.value << width) | (value & ((1 << width) - 1))
        self.bits += width

    def to_bytes(self, length: int) -> bytes:
        """
        Pads with zero bits to exactly the given number of bytes.

        :param length: Wanted payload length in bytes; must hold all written bits
        :return: Payload bytes
        """
        if self.bits > length * 8:
            raise ValueError("bit fields do not fit into the payload length")
        return (self.value << (length * 8 - self.bits)).to_bytes(length, "big")


def llh_to_ecef(lat_deg: float, lon_deg: float, height_m: float) -> tuple:
    """
    Converts WGS84 geodetic coordinates to ECEF.

    :param lat_deg: Latitude in degrees
    :param lon_deg: Longitude in degrees
    :param height_m: Ellipsoidal height in metres
    :return: (x, y, z) in metres
    """
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return ((n + height_m) * math.cos(lat) * math.cos(lon),
            (n + height_m) * math.cos(lat) * math.sin(lon),
            (n * (1 - e2) + height_m) * math.sin(lat))


def msm4_bits(nsat: int, nsig: int, ncell: int) -> int:
    """
    Returns the length of an MSM4 message in bits.

    :param nsat: Number of satellites in the satellite mask
    :param nsig: Number of signals in the signal mask
    :param ncell: Number of set bits in the cell mask
    :return: Header (169 bits) + cell mask + satellite data (18 bits each) + signal data (48 bits each)
    """
    return 169 + nsat * nsig + 18 * nsat + 48 * ncell


def msm4_shape(payload_len: int, max_sats: int) -> tuple:
    """
    Finds satellite, signal and cell counts whose MSM4 message has exactly the given payload length.

    Prefers two signals and many cells like a dual-band base; the cell mask is limited to 64 bits.

    :param payload_len: Wanted payload length in bytes
    :param max_sats: Number of satellite IDs of the GNSS
    :return: (nsat, nsig, ncell)
    """
    for nsig in (2, 3, 1):
        best = None
        for nsat in range(1, max_sats + 1):
            if nsat * nsig > 64:
                break
            for ncell in range(nsat * nsig, nsat - 1, -1):
                if (msm4_bits(nsat, nsig, ncell) + 7) // 8 == payload_len:
                    if best is None or ncell > best[2]:
                        best = (nsat, nsig, ncell)
                    break
        if best:
            return best
    raise ValueError(f"no MSM4 layout has a {payload_len} byte payload")


def gnss_epoch_time(message_type: int, gps_ms: int) -> int:
    """
    Converts GPS time to the 30-bit MSM epoch time field of the message's GNSS.

    :param message_type: MSM message number (1074, 1084, 1094 or 1124)
    :param gps_ms: Milliseconds since the GPS epoch
    :return: GPS/Galileo time of week in ms, GLONASS day-of-week + time of day, or BeiDou time of week in ms
    """
    week_ms = 7 * 86400 * 1000
    if message_type == 1084:
        utc_moscow_ms = gps_ms - GPS_LEAP_S * 1000 + 3 * 3600 * 1000
        day = (utc_moscow_ms // 86400000 + 0) % 7   # GPS epoch was a Sunday, day 0
        return (day << 27) | (utc_moscow_ms % 86400000)
    if message_type == 1124:
        return (gps_ms - 14000) % week_ms
    return gps_ms % week_ms


class EpochFactory:
    """Creates the frames of consecutive base epochs, each frame unique and with a valid CRC."""

    def __init__(self, rate: float, seed: int = 1):
        """
        Prepares the MSM layouts and the epoch clock.

        :param rate: Epochs per second (sets the epoch time step)
        :param seed: Seed of the generator for the synthetic observation values
        """
        self.rate = rate
        self.rng = random.Random(seed)
        self.epoch_index = 0
        step = 1000.0 / rate
        now_gps_ms = int((time.time() - GPS_UNIX_OFFSET_S + GPS_LEAP_S) * 1000)
        self.start_gps_ms = int(now_gps_ms // step * step)
        self.step_ms = step
        self.ecef = llh_to_ecef(*BASE_LLH)
        self.shapes = {t: msm4_shape(size - FRAME_OVERHEAD, MSM_SYSTEMS[t][1])
                       for t, size in EPOCH_LAYOUT if t in MSM_SYSTEMS}
        self.masks = {t: self._masks(t, *self.shapes[t]) for t in self.shapes}

    def _masks(self, message_type: int, nsat: int, nsig: int, ncell: int) -> tuple:
        """
        Chooses fixed satellite, signal and cell masks for one GNSS (constant satellites over the run).

        :param message_type: MSM message number
        :param nsat: Satellites in view
        :param nsig: Signals tracked
        :param ncell: Satellite/signal combinations present
        :return: (satellite IDs, signal IDs, list of cell flags in satellite-major order)
        """
        rng = random.Random(message_type)
        sats = sorted(rng.sample(range(1, MSM_SYSTEMS[message_type][1] + 1), nsat))
        sigs = sorted(MSM_SYSTEMS[message_type][2][:nsig])
        cells = [[True] + [False] * (nsig - 1) for _ in range(nsat)]   # every satellite has its first signal
        free = [(s, g) for s in range(nsat) for g in range(1, nsig)]
        for s, g in rng.sample(free, ncell - nsat):
            cells[s][g] = True
        return sats, sigs, [flag for row in cells for flag in row]

    def _msm4(self, message_type: int, payload_len: int, gps_ms: int, last_msm: bool) -> bytes:
        """
        Builds one MSM4 payload with consistent masks and synthetic observations.

        :param message_type: 1074, 1084, 1094 or 1124
        :param payload_len: Wanted payload length in bytes
        :param gps_ms: Epoch time, milliseconds since the GPS epoch
        :param last_msm: True for the last MSM of the epoch (multiple message bit 0)
        :return: Payload bytes
        """
        sats, sigs, cells = self.masks[message_type]
        rng = self.rng
        w = BitWriter()
        w.put(message_type, 12)
        w.put(STATION_ID, 12)
        w.put(gnss_epoch_time(message_type, gps_ms), 30)
        w.put(0 if last_msm else 1, 1)   # multiple message bit
        w.put(0, 3)                      # IODS
        w.put(0, 7)                      # reserved
        w.put(0, 2)                      # clock steering
        w.put(0, 2)                      # external clock
        w.put(0, 1)                      # divergence-free smoothing
        w.put(0, 3)                      # smoothing interval
        sat_mask = sum(1 << (64 - s) for s in sats)
        sig_mask = sum(1 << (32 - g) for g in sigs)
        w.put(sat_mask, 64)
        w.put(sig_mask, 32)
        for flag in cells:
            w.put(1 if flag else 0, 1)
        ncell = sum(cells)
        for _ in sats:
            w.put(rng.randint(64, 89), 8)       # rough range, integer milliseconds
        for _ in sats:
            w.put(rng.randrange(1024), 10)      # rough range modulo 1 ms
        for _ in range(ncell):
            w.put(rng.randint(-16000, 16000), 15)       # fine pseudorange
        for _ in range(ncell):
            w.put(rng.randint(-2000000, 2000000), 22)   # fine phase range
        for _ in range(ncell):
            w.put(rng.randint(8, 15), 4)                # lock time indicator
        for _ in range(ncell):
            w.put(0, 1)                                 # half-cycle ambiguity
        for _ in range(ncell):
            w.put(rng.randint(30, 50), 6)               # CNR, dBHz
        return w.to_bytes(payload_len)

    def _rtcm1005(self, payload_len: int) -> bytes:
        """
        Builds the stationary base position message; X has a 0..6.3 mm offset that cycles every 64 epochs.

        :param payload_len: Wanted payload length (19 bytes)
        :return: Payload bytes
        """
        x, y, z = (round(c * 10000) for c in self.ecef)
        w = BitWriter()
        w.put(1005, 12)
        w.put(STATION_ID, 12)
        w.put(0, 6)       # ITRF realization year
        w.put(1, 1)       # GPS
        w.put(1, 1)       # GLONASS
        w.put(1, 1)       # Galileo
        w.put(0, 1)       # reference station indicator
        w.put(x + self.epoch_index % 64, 38)
        w.put(1, 1)       # single receiver oscillator
        w.put(0, 1)       # reserved
        w.put(y, 38)
        w.put(0, 2)       # quarter cycle indicator
        w.put(z, 38)
        return w.to_bytes(payload_len)

    def _rtcm1230(self, payload_len: int) -> bytes:
        """
        Builds the GLONASS code-phase bias message without biases (FDMA mask 0); reserved bits cycle every 8 epochs.

        :param payload_len: Wanted payload length (4 bytes)
        :return: Payload bytes
        """
        w = BitWriter()
        w.put(1230, 12)
        w.put(STATION_ID, 12)
        w.put(0, 1)                       # bias indicator
        w.put(self.epoch_index % 8, 3)    # reserved
        w.put(0, 4)                       # FDMA signal mask
        return w.to_bytes(payload_len)

    def next_epoch(self) -> list:
        """
        Creates the six frames of the next epoch.

        :return: List of complete frames in sending order
        """
        gps_ms = int(self.start_gps_ms + self.epoch_index * self.step_ms)
        msm_types = [t for t, _ in EPOCH_LAYOUT if t in MSM_SYSTEMS]
        frames = []
        for message_type, size in EPOCH_LAYOUT:
            payload_len = size - FRAME_OVERHEAD
            if message_type == 1005:
                payload = self._rtcm1005(payload_len)
            elif message_type == 1230:
                payload = self._rtcm1230(payload_len)
            else:
                payload = self._msm4(message_type, payload_len, gps_ms, message_type == msm_types[-1])
            frames.append(build_frame(payload))
        self.epoch_index += 1
        return frames


def make_junk(rng: random.Random) -> bytes:
    """
    Builds a piece of non-RTCM data as it shows up on mixed or noisy serial lines.

    :param rng: Random generator
    :return: Random bytes (may contain false 0xD3 preambles), an NMEA sentence or a UBX-like packet
    """
    kind = rng.randrange(3)
    if kind == 0:
        return bytes(rng.getrandbits(8) for _ in range(rng.randint(1, 64)))
    if kind == 1:
        body = "GNGGA,%02d%02d%02d.00,4808.2200,N,01134.5000,E,4,12,0.6,520.0,M,47.0,M,1.0,0000" % (
            rng.randrange(24), rng.randrange(60), rng.randrange(60))
        checksum = 0
        for char in body:
            checksum ^= ord(char)
        return ("$%s*%02X\r\n" % (body, checksum)).encode("ascii")
    payload = bytes(rng.getrandbits(8) for _ in range(rng.randint(4, 40)))
    return b"\xb5\x62\x01\x07" + len(payload).to_bytes(2, "little") + payload + b"\x00\x00"


def extract_frames(stream: bytes) -> list:
    """
    Reference RTCM3 framer: finds CRC-valid frames, re-scanning from the next byte after a failed candidate.

    :param stream: Raw bytes
    :return: List of the valid frames found, in order
    """
    frames = []
    i = 0
    while i + 6 <= len(stream):
        if stream[i] != 0xD3 or stream[i + 1] & 0xFC:
            i += 1
            continue
        length = ((stream[i + 1] & 0x03) << 8) | stream[i + 2]
        end = i + 3 + length + 3
        if end <= len(stream) and crc24q_bitwise(stream[i:end - 3]) == int.from_bytes(stream[end - 3:end], "big"):
            frames.append(stream[i:end])
            i = end
        else:
            i += 1
    return frames


def self_test() -> int:
    """
    Checks the generated frames without hardware: sizes, CRC-24Q, header fields, MSM4 structure, uniqueness and
    recovery of all frames from a junk-interleaved stream.

    :return: 0 if all checks pass, 1 otherwise
    """
    failures = []

    def check(condition: bool, message: str) -> None:
        """Records a failed check."""
        if not condition:
            failures.append(message)

    check(crc24q(b"123456789") == crc24q_bitwise(b"123456789") == 0xCDE703, "CRC-24Q check value")
    factory = EpochFactory(rate=3.0)
    seen = {}
    stream = bytearray()
    sent = []
    rng = random.Random(7)
    for epoch in range(64):
        frames = factory.next_epoch()
        check([len(f) for f in frames] == [s for _, s in EPOCH_LAYOUT], f"epoch {epoch}: frame sizes")
        check(sum(len(f) for f in frames) == 713, f"epoch {epoch}: 713 bytes")
        for (message_type, size), frame in zip(EPOCH_LAYOUT, frames):
            length = ((frame[1] & 0x03) << 8) | frame[2]
            check(frame[0] == 0xD3 and frame[1] & 0xFC == 0, f"{message_type}: preamble/reserved bits")
            check(length == size - FRAME_OVERHEAD, f"{message_type}: length field")
            check(crc24q_bitwise(frame[:-3]) == int.from_bytes(frame[-3:], "big"), f"{message_type}: CRC-24Q")
            check(((frame[3] << 4) | (frame[4] >> 4)) == message_type, f"{message_type}: message number")
            if message_type in MSM_SYSTEMS:
                payload = int.from_bytes(frame[3:-3], "big")
                bits = length * 8
                sat_mask = (payload >> (bits - 169 + 32)) & ((1 << 64) - 1)
                sig_mask = (payload >> (bits - 169)) & ((1 << 32) - 1)
                nsat, nsig = bin(sat_mask).count("1"), bin(sig_mask).count("1")
                cell_mask = (payload >> (bits - 169 - nsat * nsig)) & ((1 << (nsat * nsig)) - 1)
                ncell = bin(cell_mask).count("1")
                check((msm4_bits(nsat, nsig, ncell) + 7) // 8 == length, f"{message_type}: MSM4 structure/length")
            key = bytes(frame)
            check(key not in seen or message_type == 1230 and epoch - seen[key] >= 8 or
                  message_type == 1005 and epoch - seen[key] >= 64, f"{message_type}: frame repeated in epoch {epoch}")
            seen[key] = epoch
            stream += make_junk(rng)
            stream += frame
            sent.append(frame)
    stream += make_junk(rng)
    check(extract_frames(bytes(stream)) == sent, "framer recovers exactly the sent frames from a junk stream")
    junk_only = b"".join(make_junk(rng) for _ in range(2000))
    check(not extract_frames(junk_only), "junk contains no valid RTCM3 frame")
    for message in failures[:20]:
        print("FAIL:", message)
    print(f"self-test: {'OK' if not failures else 'FAILED'} "
          f"({64 * len(EPOCH_LAYOUT)} frames, MSM4 shapes {factory.shapes}, {len(failures)} failures)")
    return 0 if not failures else 1


def open_port(port: str, baud: int):
    """
    Opens the serial port without asserting DTR/RTS (keeps attached boards out of reset).

    :param port: Serial device, e.g. /dev/cu.usbserial-11320
    :param baud: Baud rate
    :return: Open pyserial port
    """
    try:
        import serial
    except ImportError:
        sys.exit("pyserial missing. Install with: pip install pyserial")
    connection = serial.Serial(port=None, baudrate=baud, timeout=0, write_timeout=2)
    connection.dtr = False
    connection.rts = False
    connection.port = port
    connection.open()
    return connection


def run(args) -> int:
    """
    Sends epochs until the duration expired or Ctrl-C, pacing every write by its time on the wire.

    :param args: Parsed command line
    :return: Process exit code
    """
    bytes_per_s = args.baud / 10.0
    factory = EpochFactory(args.rate)
    epoch_bytes = sum(size for _, size in EPOCH_LAYOUT)
    if epoch_bytes * args.rate > bytes_per_s:
        print(f"WARNING: {epoch_bytes * args.rate:.0f} B/s of corrections do not fit into {bytes_per_s:.0f} B/s at "
              f"{args.baud} baud; epochs will fall behind", file=sys.stderr)
    rng = random.Random()
    connection = open_port(args.port, args.baud)
    print(f"Base emulator on {args.port} at {args.baud} baud: {args.rate:g} epochs/s x {epoch_bytes} B "
          f"({', '.join(str(t) for t, _ in EPOCH_LAYOUT)}){', with junk' if args.junk else ''}. Ctrl-C to stop.",
          flush=True)
    totals = {"epochs": 0, "frames": 0, "rtcm": 0, "junk": 0}
    start = time.monotonic()
    wire_free = start          # when the line is idle again after the bytes written so far
    next_status = start + STATUS_PERIOD_S
    last_status = (start, 0)

    def status(final: bool = False) -> None:
        """Prints one status line with totals and the byte rate since the previous line."""
        nonlocal last_status
        now = time.monotonic()
        sent = totals["rtcm"] + totals["junk"]
        rate = (sent - last_status[1]) / max(now - last_status[0], 1e-6)
        print(f"{'final' if final else 'status'} t={now - start:6.1f}s epochs={totals['epochs']} "
              f"frames={totals['frames']} rtcm_bytes={totals['rtcm']} junk_bytes={totals['junk']} "
              f"rate={rate:.0f} B/s avg={sent / max(now - start, 1e-6):.0f} B/s", flush=True)
        last_status = (now, sent)

    try:
        while args.duration is None or time.monotonic() - start < args.duration:
            epoch_start = start + totals["epochs"] / args.rate
            delay = epoch_start - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            for frame in factory.next_epoch():
                chunk = frame
                junk = b""
                if args.junk and rng.random() < args.junk_chance:
                    junk = make_junk(rng)
                    chunk = junk + frame
                written = connection.write(chunk)
                if written != len(chunk):
                    print("ERROR: incomplete serial write", file=sys.stderr)
                    return 1
                totals["frames"] += 1
                totals["rtcm"] += len(frame)
                totals["junk"] += len(junk)
                wire_free = max(wire_free, time.monotonic()) + len(chunk) / bytes_per_s
                delay = wire_free - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            totals["epochs"] += 1
            if time.monotonic() >= next_status:
                status()
                next_status += STATUS_PERIOD_S
    except KeyboardInterrupt:
        pass
    finally:
        try:
            connection.flush()
        finally:
            connection.close()
    status(final=True)
    return 0


def main() -> int:
    """
    Parses the command line and runs the emulator or the self-test.

    :return: Process exit code
    """
    parser = argparse.ArgumentParser(description="Emulate an F9P RTK base: raw RTCM3 on a serial port.")
    parser.add_argument("--port", help="Serial port of the USB-TTL adapter wired to the ground station RTCM RX")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default 115200)")
    parser.add_argument("--rate", type=float, default=3.0, help="Epochs per second (default 3)")
    parser.add_argument("--duration", type=float, default=None, help="Seconds to run (default: until Ctrl-C)")
    parser.add_argument("--junk", action="store_true", help="Put random non-RTCM bytes between some frames")
    parser.add_argument("--junk-chance", type=float, default=0.2, help="Chance per frame for junk in front (0.2)")
    parser.add_argument("--self-test", action="store_true", help="Check the generated frames and exit (no port)")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    if not args.port:
        parser.error("--port is required (or use --self-test)")
    if not 0 < args.rate <= 50 or args.baud < 1200 or not 0 <= args.junk_chance <= 1 or \
            (args.duration is not None and args.duration <= 0):
        parser.error("invalid --rate, --baud, --junk-chance or --duration")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
