#!/usr/bin/env python3
# /// script
# requires-python = ">=3.11"
# dependencies = ["pyserial>=3.5"]
# ///
"""GNSS diagnostics: satellites, C/N0, RF state of the base and robot receivers through the GNSS tunnel, live and recorded.

Used by adum_gui.py (diagnostics page). On its own:
       uv run adum/tools/gnss_diag.py summary <run dir>     # (re)compute summary.json from the CSV files of a run
       uv run adum/tools/gnss_diag.py --self-test           # offline check, no hardware

Receivers (identified automatically):
  u-blox (X20P, F9P): polled once per second (NAV-SAT, NAV-SIG; MON-RF every 5 s). Nothing is changed in the receiver.
  UM626N (Unicore):   answers no polls. Its UART1 is switched to NMEA in RAM (GGA, GST, GSA, GSV, ANTSTAT, 1 Hz): NAV-PVT, i.e. the
                      normal position output, STOPS DURING THE RUN. Stop sends a chip reset, which brings it back (found 2026-12-25;
                      $RESET type 0 does not). If that fails, or this program is killed: power cycle the receiver. Only done on robots.
Run directory adum/results/gnss_diag/<UTC>[_title]/ (written continuously; columns and units: FILES below, copied to session.json):
  session.json, epochs.csv, signals.csv, rf.csv, events.csv, telemetry.csv, tx.csv, raw_<id>.bin + raw_<id>_index.csv,
  nodes.toml, rtk_base.toml (copies), summary.json (at the end).
"""
import argparse
import csv
import hashlib
import json
import math
import queue
import re
import shutil
import statistics as st
import struct
import subprocess
import sys
import threading
import time
from collections import Counter, defaultdict, deque
from datetime import UTC, datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gnss_tunnel import (DATA_MAX, DEV_GPS1, FLAG_EXCLUSIVE, FLAG_REPLY, FLAG_RESPOND, NODES as TUNNEL_COMPID,  # noqa: E402
                         decode_serial_control)
from link_test import crc24q  # noqa: E402
from rover_ant_check import SIG as NMEA_SIG, cmd as unicore_cmd, pct  # noqa: E402
from usb_log import ROOT, RadioLog  # noqa: E402

FORMAT_VERSION = 1
GOOD_DBHZ, WEAK_DBHZ = 35, 25                                # same limits as rover_ant_check.py
WINDOW_S = 10.0                                              # live statistics cover this time
STALE_S = 5.0                                                # no new epoch for longer = values are old
HOLD_S = 30.0                                                # the page keeps the last satellites this long, marked with their age
POLL_S, RF_POLL_S = 1.0, 5.0
RETRY_S, POLL_TRIES = 0.33, 3                                # signal list damaged by radio loss: ask again, tries per POLL_S
PACE_S = 0.005                                               # pause after each 70 B tunnel request (as gnss_tunnel.py)
CMD_GAP_S = 1.5                                              # UM626N answers 1-3 s late: spacing of its commands
CHECK_S = 10.0                                               # UM626N: interval of the check that every sentence arrives at 1 Hz
MAX_RESENDS = 3
UBX_MAX = 4200                                               # longest accepted UBX payload (NAV-SIG with 255 signals = 4088) [bytes]
TEXT_MAX = 200                                               # longest title / note / antenna name

GNSS = {0: "GPS", 1: "SBAS", 2: "GAL", 3: "BDS", 5: "QZS", 6: "GLO", 7: "NAVIC"}         # UBX gnssId
LETTER = {"GPS": "G", "SBAS": "S", "GAL": "E", "BDS": "C", "QZS": "J", "GLO": "R", "NAVIC": "I"}
# UBX (gnssId, sigId) -> signal. Source: u-blox F9 HPG / X20 interface description, "Signal identifiers". Unknown ids are shown as numbers.
UBX_SIG = {(0, 0): "GPS L1", (0, 3): "GPS L2C", (0, 4): "GPS L2C", (0, 6): "GPS L5", (0, 7): "GPS L5", (1, 0): "SBAS L1",
           (2, 0): "GAL E1", (2, 1): "GAL E1", (2, 3): "GAL E5a", (2, 4): "GAL E5a", (2, 5): "GAL E5b", (2, 6): "GAL E5b",
           (2, 8): "GAL E6", (2, 9): "GAL E6", (2, 10): "GAL E6", (3, 0): "BDS B1I", (3, 1): "BDS B1I", (3, 2): "BDS B2I", (3, 3): "BDS B2I",
           (3, 4): "BDS B3I", (3, 10): "BDS B3I", (3, 5): "BDS B1C", (3, 6): "BDS B1C", (3, 7): "BDS B2a", (3, 8): "BDS B2a",
           (5, 0): "QZS L1", (5, 1): "QZS L1S", (5, 4): "QZS L2C", (5, 5): "QZS L2C", (5, 8): "QZS L5", (5, 9): "QZS L5",
           (6, 0): "GLO L1", (6, 2): "GLO L2", (7, 0): "NAVIC L5"}
BANDS = {"L1": ("L1", "E1", "B1I", "B1C", "G1", "L1S"), "L5": ("L5", "E5a", "B2a"), "L2": ("L2", "L2C", "E5b", "B2I"), "L6": ("E6", "B3I")}
NMEA_GNSS = {"GP": "GPS", "GA": "GAL", "GB": "BDS", "GQ": "QZS", "GL": "GLO"}
GSA_GNSS = {"1": "GPS", "2": "GLO", "3": "GAL", "4": "BDS", "5": "QZS"}                   # NMEA 4.10 system id
UBX_FIX = {0: "no position", 1: "dead reckoning", 2: "2D", 3: "3D", 4: "3D with dead reckoning", 5: "fixed base (time only)"}
GGA_FIX = {"0": ("no position", "none"), "1": ("3D", "none"), "2": ("3D (differential)", "none"), "4": ("3D", "fixed"), "5": ("3D", "float"),
           "6": ("dead reckoning", "none")}
CARR = {0: "none", 1: "float", 2: "fixed"}
UBX_ANT = {0: "starting", 1: "unknown", 2: "OK", 3: "SHORT", 4: "OPEN"}
UM_ANT = {"0,0": "OK", "0,1": "SHORT", "1,0": "OPEN or passive antenna", "1,1": "detector fault"}   # docs/rover_no_sats_20261221.md
HEALTH = {0: "unknown", 1: "healthy", 2: "unhealthy"}

# UM626N: CFGMSG class,id of the wanted sentences; rate 10 = every 10th epoch of its 10 Hz solution = 1 Hz (UM626N_reference.md section 4.3, 10)
UM_UBX = {"UBX 01-07"}                                       # the only UBX message a UM626N sends
UM_WANTED = {"GGA": "0,0", "GST": "0,7", "GSA": "0,2", "GSV": "0,3", "ANTSTAT": "3,1"}
UM_RATE = 10
UM_SETUP = ["CFGMSG,0,1,0", "CFGMSG,0,4,0", *(f"CFGMSG,{i},{UM_RATE}" for i in UM_WANTED.values()), "CFGPRT,1,h0,115200,,h83"]
UM_RESTORE = "RESET,1,h00"                                   # chip reset, hot start: unsaved settings are dropped, NAV-PVT is back after ~1 s
RESTORE_TRIES, RESTORE_WAIT_S = 3, 4.0
UM_QUERY = ["PDTINFO", "CFGSYS", "CFGNAV"]                   # kept as metadata: firmware, enabled signals, solution rate

EPOCH_COLS = ["utc", "t_s", "receiver_id", "epoch", "gnss_time", "fix", "rtk", "sats_used", "sats_tracked", "lat_deg", "lon_deg", "h_msl_m",
              "h_acc_m", "v_acc_m", "pdop", "hdop", "corr_age_s", "incomplete_groups"]
SIGNAL_COLS = ["utc", "t_s", "receiver_id", "epoch", "gnss", "sv", "signal", "band", "cn0_dbhz", "elevation_deg", "azimuth_deg", "used",
               "health", "quality", "pr_residual_m"]
RF_COLS = ["utc", "t_s", "receiver_id", "block", "antenna", "jamming_ind", "jamming_state", "agc_pct", "noise"]
FILES = {
    "general": "utc = arrival at the PC (PC clock); t_s = seconds since start_utc, monotonic clock, use it for time differences; empty = not reported",
    "epochs.csv": {"columns": EPOCH_COLS, "gnss_time": "u-blox: GPS time of week of the signal epoch [s]; UM626N: UTC of day hhmmss.sss",
                   "position": "u-blox: latest NAV-PVT; UM626N: GGA/GST of the epoch. Full rate positions of an F9P are in raw_<id>.bin",
                   "h_acc_m": "u-blox: hAcc estimate; UM626N: sqrt(lat_sd^2 + lon_sd^2) of GST. NOT comparable between brands",
                   "v_acc_m": "u-blox: vAcc estimate; UM626N: altitude sd of GST", "sats_tracked": "satellites with C/N0 on at least one signal",
                   "corr_age_s": "age of corrections as reported by the receiver (UM626N: unreliable), see also RA lines in telemetry.csv",
                   "incomplete_groups": "UM626N: satellite lists dropped in this epoch because a sentence was lost"},
    "signals.csv": {"columns": SIGNAL_COLS, "used": "1 = used in the solution; u-blox: this signal, UM626N: this satellite (no signal detail)",
                    "quality": "u-blox qualityInd 0..7", "cn0_dbhz": "as reported; brands may compute it differently"},
    "rf.csv": {"columns": RF_COLS, "jamming_ind": "u-blox jamInd 0..255 (CW interference)", "agc_pct": "u-blox gain monitor, 0..100 %",
               "noise": "u-blox noisePerMS"},
    "events.csv": "session events, set-up commands with replies, notes of the operator",
    "telemetry.csv": "every STATUSTEXT line of every node meanwhile (coded RV/RP/RA/RL/RT, BS, LK: tools/telem_view.py) and the base log",
    "raw_<id>.bin": "every byte received from the receiver UART through the tunnel",
    "raw_<id>_index.csv": "arrival time of each piece of raw_<id>.bin (byte offset, length)",
    "tx.csv": "every byte sent to the receivers (hex)",
}


def utc() -> str:
    """Current PC time, ISO 8601 UTC with milliseconds."""
    return datetime.now(UTC).isoformat(timespec="milliseconds")


def band_of(signal: str) -> str:
    """Frequency band group of a signal name like "GPS L5"."""
    return next((b for b, names in BANDS.items() if signal.split(" ")[-1] in names), "other")


def num(text: str) -> float | None:
    """NMEA number, None if the field is empty or damaged."""
    try:
        return float(text)
    except ValueError:
        return None


# ---------------------------------------------------------------- receiver byte stream
def ubx(cls: int, mid: int, payload: bytes = b"") -> bytes:
    """One UBX frame; an empty payload is a poll."""
    body = struct.pack("<BBH", cls, mid, len(payload)) + payload
    return b"\xb5\x62" + body + ubx_sum(body)


def ubx_sum(body: bytes) -> bytes:
    """UBX checksum (8 bit Fletcher) over class .. payload."""
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return bytes([a, b])


class Stream:
    """Splits mixed receiver output into checked UBX, NMEA and RTCM3 messages. bad = starts that failed the checksum."""

    def __init__(self):
        self.buf, self.bad = bytearray(), 0

    def feed(self, data: bytes) -> list[tuple]:
        """[("ubx", (class, id), payload) | ("nmea", name, fields) | ("rtcm", type, frame)]; an incomplete end is kept."""
        self.buf += data
        b, out, i = self.buf, [], 0
        while i < len(b):
            left = len(b) - i
            if b[i] == 0xB5:
                if left < 6:
                    if left > 1 and b[i + 1] != 0x62:
                        i += 1
                        continue
                    break
                n = struct.unpack_from("<H", b, i + 4)[0]
                if b[i + 1] == 0x62 and n <= UBX_MAX:
                    if left < n + 8:
                        break
                    if ubx_sum(bytes(b[i + 2:i + 6 + n])) == b[i + 6 + n:i + 8 + n]:
                        out.append(("ubx", (b[i + 2], b[i + 3]), bytes(b[i + 6:i + 6 + n])))
                        i += n + 8
                        continue
                    self.bad += 1
            elif b[i] == 0xD3:
                if left < 6:
                    break
                n = (b[i + 1] & 3) << 8 | b[i + 2]
                if not b[i + 1] & 0xFC and n >= 2:
                    if left < n + 6:
                        break
                    frame = bytes(b[i:i + n + 6])
                    if crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big"):
                        out.append(("rtcm", frame[3] << 4 | frame[4] >> 4, frame))
                        i += n + 6
                        continue
            elif b[i] == 0x24:                               # "$"
                end = b.find(b"\n", i, i + 160)
                if end < 0 and left < 160:
                    break
                m = re.fullmatch(rb"\$([A-Z]{2,8}),?([^*$]*)\*([0-9A-Fa-f]{2})\r?", bytes(b[i:end])) if end > 0 else None
                if m:
                    x = 0
                    for c in b[i + 1:i + b[i:end].rfind(b"*")]:
                        x ^= c
                    if x == int(m.group(3), 16):
                        out.append(("nmea", m.group(1).decode(), m.group(2).decode("ascii", "replace").split(",")))
                        i = end + 1
                        continue
                    self.bad += 1
            i += 1
        del b[:i]
        return out


# ---------------------------------------------------------------- decoding: messages -> epochs
def empty_epoch() -> dict:
    """Epoch record: solution fields of epochs.csv plus the list of signals."""
    return {"gnss_time": None, "fix": None, "rtk": None, "sats_used": None, "lat_deg": None, "lon_deg": None, "h_msl_m": None,
            "h_acc_m": None, "v_acc_m": None, "pdop": None, "hdop": None, "corr_age_s": None, "incomplete_groups": 0, "signals": []}


def signal_row(gnss: str, sv: int, signal: str, cn0: float, elev, azim, used: bool, health="", quality=None, residual=None) -> dict:
    """One tracked signal of an epoch."""
    return {"gnss": gnss, "sv": sv, "signal": signal, "band": band_of(signal), "cn0_dbhz": cn0, "elevation_deg": elev, "azimuth_deg": azim,
            "used": int(used), "health": health, "quality": quality, "pr_residual_m": residual}


class UbxDecoder:
    """u-blox messages -> epochs (one per NAV-SIG) and RF blocks."""

    def __init__(self):
        self.sky: dict[tuple, tuple] = {}                    # (gnssId, sv) -> (elevation, azimuth) of the latest NAV-SAT
        self.solution: dict = {}
        self.info: dict = {}                                 # receiver identity and enabled signals

    def feed(self, key: tuple, p: bytes) -> tuple[dict | None, list[dict]]:
        """One message -> (finished epoch or None, RF rows)."""
        if key == (0x01, 0x35) and len(p) >= 8:              # NAV-SAT
            self.sky = {}
            for o in range(8, 8 + 12 * p[5], 12):
                g, sv, _cno, elev, azim = struct.unpack_from("<BBBbh", p, o)
                quality = p[o + 8] & 7
                known = abs(elev) <= 90 and quality > 0      # not searched / no orbit: elevation out of range
                self.sky[g, sv] = (elev, azim % 360) if known else (None, None)
        elif key == (0x01, 0x07) and len(p) >= 92:           # NAV-PVT
            fix, flags = p[20], p[21]
            lon, lat, _h, hmsl, hacc, vacc = struct.unpack_from("<iiiiII", p, 24)
            has = fix in (2, 3, 4, 5)
            self.solution = {"fix": UBX_FIX.get(fix, str(fix)) if flags & 1 or not fix else "no valid position", "rtk": CARR.get(flags >> 6, "none"),
                             "sats_used": p[23], "lat_deg": lat / 1e7 if has else None, "lon_deg": lon / 1e7 if has else None,
                             "h_msl_m": hmsl / 1e3 if has else None, "h_acc_m": hacc / 1e3 if has else None, "v_acc_m": vacc / 1e3 if has else None,
                             "pdop": struct.unpack_from("<H", p, 76)[0] / 100}
        elif key == (0x01, 0x43) and len(p) >= 8:            # NAV-SIG
            e = empty_epoch() | self.solution
            e["gnss_time"] = struct.unpack_from("<I", p)[0] / 1e3
            best: dict[tuple, dict] = {}
            for o in range(8, 8 + 16 * p[5], 16):
                g, sv, sig, _freq, res, cno, quality = struct.unpack_from("<BBBBhBB", p, o)
                flags = struct.unpack_from("<H", p, o + 10)[0]
                if not cno:
                    continue
                name = GNSS.get(g, f"GNSS{g}")
                r = signal_row(name, sv, UBX_SIG.get((g, sig), f"{name} sig{sig}"), cno, *self.sky.get((g, sv), (None, None)),
                               bool(flags & 0x38), HEALTH.get(flags & 3, ""), quality, round(res * 0.1, 1))
                k = (name, sv, r["signal"])                  # pilot and data channel of one signal: keep the stronger
                if k not in best or best[k]["cn0_dbhz"] < cno:
                    best[k] = r
            e["signals"] = list(best.values())
            return e, []
        elif key == (0x0A, 0x38) and len(p) >= 4:            # MON-RF
            rows = []
            for o in range(4, 4 + 24 * p[1], 24):
                noise, agc, jam = struct.unpack_from("<HHB", p, o + 12)
                rows.append({"block": p[o], "antenna": UBX_ANT.get(p[o + 2], str(p[o + 2])), "jamming_ind": jam,
                             "jamming_state": p[o + 1] & 3, "agc_pct": round(100 * agc / 8191, 1), "noise": noise})
            return None, rows
        elif key == (0x0A, 0x04) and len(p) >= 40:           # MON-VER
            text = [p[o:o + 30].split(b"\0")[0].decode("latin-1") for o in range(40, len(p) - 29, 30)]
            ext = dict(x.split("=", 1) for x in text if "=" in x)
            self.info.update(model=ext.get("MOD", "u-blox"), firmware=ext.get("FWVER", p[:30].split(b"\0")[0].decode("latin-1")), mon_ver=text)
        elif key == (0x06, 0x8B) and len(p) >= 4:            # CFG-VALGET: keys of the signal group are 1 byte values
            cfg, o = {}, 4
            while o + 5 <= len(p):
                k = struct.unpack_from("<I", p, o)[0]
                size = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}.get(k >> 28 & 7, 1)
                cfg[f"0x{k:08x}"] = int.from_bytes(p[o + 4:o + 4 + size], "little")
                o += 4 + size
            self.info["cfg_signal_keys"] = self.info.get("cfg_signal_keys", {}) | cfg
        return None, []


class NmeaDecoder:
    """UM626N sentences -> epochs. GGA opens an epoch; the next GGA closes it."""

    def __init__(self):
        self.epoch: dict | None = None
        self.groups: dict[tuple, list] = {}                  # (talker, signal id) -> sentences of the running GSV list
        self.sats: list[tuple] = []                          # (gnss, sv, signal, cn0, elevation, azimuth)
        self.used: set[tuple] = set()
        self.info: dict = {}

    def close(self) -> dict | None:
        """Finish the running epoch."""
        e = self.epoch
        if e is not None:
            e["incomplete_groups"] += len(self.groups)
            e["signals"] = [signal_row(g, sv, sig, cn0, el, az, (g, sv) in self.used) for g, sv, sig, cn0, el, az in self.sats]
        self.epoch, self.groups, self.sats, self.used = None, {}, [], set()
        return e

    def feed(self, name: str, f: list[str]) -> tuple[dict | None, list[dict]]:
        """One sentence -> (finished epoch or None, RF rows)."""
        kind, done, rf = name[-3:], None, []
        if name == "ANTSTAT":
            rf = [{"block": 0, "antenna": UM_ANT.get(",".join(f[:2]), ",".join(f[:2]))}]
        elif name == "PDTINFO" and len(f) > 3:
            self.info.update(model=f[0], firmware=f[3], pdtinfo=f)
        elif name in ("CFGSYS", "CFGNAV"):
            self.info[name.lower()] = f
        elif kind == "GGA" and len(f) >= 13:
            done, self.epoch = self.close(), empty_epoch()
            fix, rtk = GGA_FIX.get(f[5], (f"quality {f[5]}", "none"))
            lat, lon = num(f[1]), num(f[3])
            self.epoch.update(gnss_time=f[0], fix=fix, rtk=rtk, sats_used=int(f[6]) if f[6].isdigit() else None, hdop=num(f[7]),
                              corr_age_s=num(f[12]))
            if f[5] != "0" and lat is not None and lon is not None:
                self.epoch.update(lat_deg=round((lat // 100 + lat % 100 / 60) * (-1 if f[2] == "S" else 1), 9), h_msl_m=num(f[8]),
                                  lon_deg=round((lon // 100 + lon % 100 / 60) * (-1 if f[4] == "W" else 1), 9))
        elif self.epoch is None:
            pass                                             # joined in the middle of an epoch
        elif kind == "GST" and len(f) >= 8:
            sd = [num(x) for x in f[5:8]]
            if None not in sd:
                self.epoch.update(h_acc_m=round(math.hypot(sd[0], sd[1]), 4), v_acc_m=sd[2])
        elif kind == "GSA" and len(f) >= 18:
            self.used |= {(GSA_GNSS.get(f[17], f[17]), int(x)) for x in f[2:14] if x.isdigit()}
            self.epoch["pdop"] = num(f[14])
        elif kind == "GSV" and len(f) >= 4 and f[0].isdigit() and f[1].isdigit():
            key = (name[:2], f[-1])
            group = [*([] if f[1] == "1" else self.groups.pop(key, [])), f]
            if len(group) != int(f[1]):                      # an earlier sentence of this list was lost
                self.epoch["incomplete_groups"] += 1
            elif int(f[0]) > len(group):
                self.groups[key] = group
            else:
                gnss = NMEA_GNSS.get(name[:2], name[:2])
                signal = NMEA_SIG.get(name[:2], {}).get(f[-1], f"{gnss} sig{f[-1]}")
                for s in group:
                    for i in range(3, len(s) - 4, 4):
                        if s[i].isdigit() and (cn0 := num(s[i + 3])):
                            self.sats.append((gnss, int(s[i]), signal, cn0, num(s[i + 1]), num(s[i + 2])))
        return done, rf


# ---------------------------------------------------------------- evaluation (pure)
def signal_table(epochs: list[dict]) -> list[dict]:
    """C/N0 statistics per signal over some epochs; sats = median number of satellites per epoch."""
    cn0, count = defaultdict(list), defaultdict(list)
    for e in epochs:
        n = Counter()
        for s in e["signals"]:
            cn0[s["signal"]].append(s["cn0_dbhz"])
            n[s["signal"]] += 1
        for k, v in n.items():
            count[k].append(v)
    return [{"signal": k, "band": band_of(k), "sats": st.median_high(count[k]), "samples": len(v), "median": st.median(v), "p10": pct(v, 10),
             "p90": pct(v, 90), "good_pct": round(100 * sum(x >= GOOD_DBHZ for x in v) / len(v)),
             "weak_pct": round(100 * sum(x < WEAK_DBHZ for x in v) / len(v))} for k, v in sorted(cn0.items())]


def verdict(epochs: list[dict], antenna: str, is_robot: bool, received_pct: float) -> tuple[str, str]:
    """(level ok / warn / bad, sentence) from the live window. Limits GOOD_DBHZ / WEAK_DBHZ on the median C/N0 per band."""
    bad, warn = [], []
    if antenna and antenna not in ("OK", "unknown", "starting"):
        bad.append(f"antenna {antenna}")
    per_band = defaultdict(list)
    for e in epochs:
        for s in e["signals"]:
            per_band[s["band"]].append(s["cn0_dbhz"])
    if not per_band:
        return "bad", "BAD: " + ", ".join([*bad, "no satellite signals"])
    last = epochs[-1]
    if last["fix"] and last["fix"].startswith("no "):
        bad.append(last["fix"])
    elif is_robot and last["rtk"] != "fixed":
        warn.append("RTK float only" if last["rtk"] == "float" else "no RTK")
    for b, v in sorted(per_band.items()):
        m = st.median(v)
        if m < GOOD_DBHZ:
            (bad if m < WEAK_DBHZ else warn).append(f"{b} band {'very weak' if m < WEAK_DBHZ else 'weak'} ({m:.0f} dB-Hz)")
    if not set(per_band) & {"L5", "L2"}:
        warn.append("no second frequency")
    if received_pct < 80:
        warn.append(f"only {received_pct:.0f} % of the data arrives")
    return ("bad", "BAD: " + ", ".join(bad + warn)) if bad else ("warn", "WEAK: " + ", ".join(warn)) if warn else ("ok", "GOOD")


def sky(epochs: list[dict]) -> list[dict]:
    """Satellites of the latest epoch: direction, used, C/N0 per band."""
    out: dict[tuple, dict] = {}
    for s in epochs[-1]["signals"] if epochs else []:
        d = out.setdefault((s["gnss"], s["sv"]), {"name": f"{LETTER.get(s['gnss'], '?')}{s['sv']}", "gnss": s["gnss"], "elev": s["elevation_deg"],
                                                  "azim": s["azimuth_deg"], "used": False, "cn0": {}, "signals": []})
        d["used"] |= bool(s["used"])
        d["cn0"][s["band"]] = max(s["cn0_dbhz"], d["cn0"].get(s["band"], 0))
        d["signals"].append(f"{s['signal']} {s['cn0_dbhz']:.0f}")
    return list(out.values())


def common_table(windows: dict[int, list[dict]]) -> dict:
    """Same satellite and signal in two or more receivers: mean C/N0 over the window. Reference = first receiver."""
    ids = list(windows)
    cells: dict[tuple, dict[int, list]] = defaultdict(lambda: defaultdict(list))
    elev = {}
    for i, epochs in windows.items():
        for e in epochs:
            for s in e["signals"]:
                k = (s["gnss"], s["sv"], s["signal"])
                cells[k][i].append(s["cn0_dbhz"])
                if s["elevation_deg"] is not None:
                    elev[k[:2]] = s["elevation_deg"]
    rows, diff = [], defaultdict(list)
    for k, v in cells.items():
        if len(v) < 2:
            continue
        mean = {i: st.fmean(x) for i, x in v.items()}
        for i in mean:
            if i != ids[0] and ids[0] in mean:
                diff[i, k[2]].append(mean[i] - mean[ids[0]])
        rows.append({"sat": f"{LETTER.get(k[0], '?')}{k[1]}", "signal": k[2], "band": band_of(k[2]), "elev": elev.get(k[:2]),
                     "cn0": {str(i): round(m, 1) for i, m in mean.items()}})
    rows.sort(key=lambda r: (-(r["elev"] if r["elev"] is not None else -99), r["sat"], r["signal"]))
    return {"ids": ids, "rows": rows, "median_diff": [{"id": i, "signal": s, "band": band_of(s), "sats": len(v), "diff_db": round(st.median(v), 1)}
                                                      for (i, s), v in sorted(diff.items())]}


# ---------------------------------------------------------------- recording
def git_state() -> dict:
    """Commit and changed files of this repository."""
    def git(*a: str) -> str:
        """Output of one git command, "" if it fails."""
        try:
            return subprocess.run(["git", "-C", str(ROOT), *a], capture_output=True, text=True, timeout=5, check=True).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return ""
    return {"commit": git("rev-parse", "HEAD"), "branch": git("branch", "--show-current"),
            "changed_files": git("status", "--porcelain", "--", "adum", "components").splitlines()}


def clock_synchronised() -> bool | None:
    """True if the PC clock is synchronised by the system time service, None = unknown."""
    try:
        r = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True, text=True, timeout=3, check=True)
    except (OSError, subprocess.SubprocessError):
        return None
    return {"yes": True, "no": False}.get(r.stdout.strip())


class Recorder:
    """All files of one run. Thread safe; every row is on disk (flushed) when a method returns."""

    def __init__(self, folder: Path, meta: dict):
        folder.mkdir(parents=True)
        self.folder, self.lock, self.closed, self.error = folder, threading.Lock(), False, ""
        self.t0 = time.monotonic()
        nodes = ROOT / "adum" / "nodes"
        for name in ("nodes.toml", "rtk_base.toml"):
            shutil.copy(nodes / name, folder / name)
        tools = Path(__file__).resolve().parent
        self.meta = {"format_version": FORMAT_VERSION, "start_utc": utc(), "stop_utc": None, **meta, "pc_clock_synchronised": clock_synchronised(),
                     "software": git_state() | {"sha256": {n: hashlib.sha256((tools / n).read_bytes()).hexdigest()
                                                           for n in ("gnss_diag.py", "adum_gui.py")}},
                     "settings": {"poll_s": POLL_S, "rf_poll_s": RF_POLL_S, "good_dbhz": GOOD_DBHZ, "weak_dbhz": WEAK_DBHZ,
                                  "um626n_setup": UM_SETUP}, "files": FILES}
        self.files: dict = {}
        self.offsets: Counter = Counter()
        self.table("epochs.csv", EPOCH_COLS)
        self.table("signals.csv", SIGNAL_COLS)
        self.table("rf.csv", RF_COLS)
        self.table("events.csv", ["utc", "t_s", "receiver_id", "kind", "text"])
        self.table("telemetry.csv", ["utc", "t_s", "node_id", "compid", "text"])
        self.table("tx.csv", ["utc", "t_s", "receiver_id", "hex"])
        for r in meta["receivers"]:
            self.table(f"raw_{r['id']}_index.csv", ["utc", "t_s", "offset", "bytes"])
            self.files[f"raw_{r['id']}.bin"] = ((folder / f"raw_{r['id']}.bin").open("wb"), None)
        self.save_meta()

    def table(self, name: str, cols: list[str]) -> None:
        """Create one CSV file."""
        f = (self.folder / name).open("w", newline="")
        self.files[name] = (f, csv.writer(f))
        self.files[name][1].writerow(cols)

    def write(self, name: str, rows: list[list]) -> None:
        """Append rows, utc and t_s are added in front. A write error is kept in .error and shown on the page."""
        with self.lock:
            if self.closed:
                return
            stamp = [utc(), f"{time.monotonic() - self.t0:.3f}"]
            f, w = self.files[name]
            try:
                w.writerows([*stamp, *("" if x is None else x for x in r)] for r in rows)
                f.flush()
            except OSError as e:
                self.error = f"{name}: {e.strerror}"

    def raw(self, rid: int, data: bytes) -> None:
        """Receiver bytes plus their arrival time."""
        name = f"raw_{rid}.bin"
        with self.lock:
            if self.closed:
                return
            try:
                self.files[name][0].write(data)
                self.files[name][0].flush()
            except OSError as e:
                self.error = f"{name}: {e.strerror}"
                return
            offset = self.offsets[name]
            self.offsets[name] += len(data)
        self.write(f"raw_{rid}_index.csv", [[offset, len(data)]])

    def save_meta(self) -> None:
        """(Re)write session.json, replaced in one step."""
        with self.lock:
            tmp = self.folder / "session.json.tmp"
            try:
                tmp.write_text(json.dumps(self.meta, indent=1))
                tmp.replace(self.folder / "session.json")
            except OSError as e:
                self.error = f"session.json: {e.strerror}"

    def close(self) -> None:
        """End of the run."""
        self.meta["stop_utc"] = utc()
        self.save_meta()
        with self.lock:
            self.closed = True
            for f, _w in self.files.values():
                try:
                    f.close()
                except OSError as e:
                    self.error = f"{f.name}: {e.strerror}"


def summarise(folder: Path) -> dict:
    """Results of a run from its CSV files: solution and C/N0 per receiver, C/N0 difference to the first receiver for the same satellites."""
    meta = json.loads((folder / "session.json").read_text())
    out: dict = {"run": folder.name, "start_utc": meta["start_utc"], "stop_utc": meta["stop_utc"], "title": meta["title"], "receivers": []}
    epochs, signals = defaultdict(list), defaultdict(lambda: defaultdict(list))
    with (folder / "epochs.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            epochs[int(r["receiver_id"])].append(r)
    bin_s = 5.0                                              # receivers are not polled at the same moment: compare 5 s means
    bins: dict = defaultdict(lambda: defaultdict(list))
    per_epoch: dict = defaultdict(Counter)
    with (folder / "signals.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            rid, cn0 = int(r["receiver_id"]), float(r["cn0_dbhz"])
            signals[rid][r["signal"]].append(cn0)
            per_epoch[rid, r["signal"]][r["epoch"]] += 1
            bins[int(float(r["t_s"]) / bin_s), r["gnss"], r["sv"], r["signal"]][rid].append(cn0)
    diff: dict = defaultdict(list)
    ref = meta["receivers"][0]["id"]
    for (_b, _g, _sv, sig), v in bins.items():
        for rid in v.keys() - {ref} if ref in v else ():
            diff[rid, sig].append(st.fmean(v[rid]) - st.fmean(v[ref]))
    for m in meta["receivers"]:
        rid, es = m["id"], epochs[m["id"]]
        d = {k: m.get(k) for k in ("id", "name", "antenna", "model", "firmware")} | {"epochs": len(es)}
        if es:
            t = [float(e["t_s"]) for e in es]
            fixed = [float(e["t_s"]) for e in es if e["rtk"] == "fixed"]
            used = [int(e["sats_used"]) for e in es if e["sats_used"]]
            d |= {"duration_s": round(t[-1] - t[0], 1), "received_pct": round(min(100, 100 * len(es) / ((t[-1] - t[0]) / POLL_S + 1)), 1),
                  "rtk_pct": {k: round(100 * sum(e["rtk"] == k for e in es) / len(es), 1) for k in ("fixed", "float", "none")},
                  "first_fixed_after_s": round(fixed[0] - t[0], 1) if fixed else None,
                  "sats_used_median": st.median(used) if used else None,
                  "signals": {s: {"sats_median": st.median(per_epoch[rid, s].values()), "samples": len(v), "cn0_median": st.median(v),
                                  "cn0_p10": pct(v, 10), "cn0_p90": pct(v, 90), "good_pct": round(100 * sum(x >= GOOD_DBHZ for x in v) / len(v), 1),
                                  "weak_pct": round(100 * sum(x < WEAK_DBHZ for x in v) / len(v), 1),
                                  "diff_to_reference_db": round(st.median(diff[rid, s]), 1) if diff[rid, s] else None}
                              for s, v in sorted(signals[rid].items())}}
        out["receivers"].append(d)
    out["reference_receiver_id"] = ref
    (folder / "summary.json").write_text(json.dumps(out, indent=1))
    return out


# ---------------------------------------------------------------- one receiver
class Receiver(threading.Thread):
    """Tunnel session of one receiver: identify it, start its satellite output, decode, record, leave the tunnel."""

    def __init__(self, meta: dict, send, rec: Recorder):
        super().__init__(daemon=True, name=f"diag-{meta['id']}")
        self.meta, self.id, self.is_robot, self.send_request, self.rec = meta, meta["id"], meta["type"] == "robot", send, rec
        self.inbox: queue.Queue = queue.Queue()
        self.halt = threading.Event()
        self.lock = threading.Lock()                         # guards the values read by snapshot()
        self.stream, self.ubx, self.nmea = Stream(), UbxDecoder(), NmeaDecoder()
        self.brand = ""                                      # "u-blox" / "UM626N"
        self.text, self.antenna, self.rf = "opening the tunnel", "", []
        self.window: deque = deque()                         # (time, epoch) of the last WINDOW_S
        self.latest: tuple | None = None                     # (time, epoch) of the last epoch
        self.arrivals: deque = deque()                       # epoch times of the last 30 s
        self.epochs, self.ready, self.first = 0, None, None  # ready = set-up finished, first = time of the first epoch
        self.last_reply = self.last_data = self.last_tx = -math.inf
        self.counts: Counter = Counter()                     # sentences since the last check
        self.kinds: Counter = Counter()                      # messages since start by type
        self.replies: list[str] = []
        self.switched = False                                # UM626N in satellite output: must be restored at the end
        self.restored: bool | None = None                    # result of that, None = nothing to restore

    # ---- tunnel I/O
    def tx(self, data: bytes = b"") -> bool:
        """Bytes to the receiver (empty = keep-alive), <= 70 B per request. False if the dongle is not connected."""
        try:
            for o in range(0, max(1, len(data)), DATA_MAX):
                self.send_request(self.id, FLAG_EXCLUSIVE | FLAG_RESPOND, data[o:o + DATA_MAX])
                time.sleep(PACE_S)
        except OSError:
            return False
        self.last_tx = time.monotonic()
        if data:
            self.rec.write("tx.csv", [[self.id, data.hex()]])
        return True

    def pump(self, seconds: float, until=lambda: False, ending: bool = False) -> None:
        """Handle received data for some time; returns early when until() is true or the run ends (ending: not then).
        Keeps the tunnel open."""
        end = time.monotonic() + seconds
        while (ending or not self.halt.is_set()) and not until() and (left := end - time.monotonic()) > 0:
            if time.monotonic() - self.last_tx >= 1.0:
                self.tx()
                self.last_tx = time.monotonic()              # also after a failure: one try per second
            try:
                data = self.inbox.get(timeout=min(left, 0.1))
            except queue.Empty:
                continue
            self.last_reply = time.monotonic()
            if data:
                self.last_data = time.monotonic()
                self.rec.raw(self.id, data)
                for kind, key, body in self.stream.feed(data):
                    self.message(kind, key, body)

    def message(self, kind: str, key, body) -> None:
        """One checked receiver message."""
        done, rf = None, []
        if kind == "ubx":
            self.kinds[f"UBX {key[0]:02X}-{key[1]:02X}"] += 1
            done, rf = self.ubx.feed(key, body)
        elif kind == "nmea":
            self.kinds[key] += 1
            if key in ("OK", "Fail"):
                self.replies.append(f"{key} {','.join(body)}".strip())
                self.event("reply", self.replies[-1])
            if self.brand != "u-blox":
                done, rf = self.nmea.feed(key, body)
                name = "ANTSTAT" if key == "ANTSTAT" else key[-3:]
                if name != "GSV" or body[1:2] == ["1"]:      # lists: count each once
                    self.counts[name, key[:2], body[-1] if name in ("GSV", "GSA") else ""] += 1
        else:
            self.kinds[f"RTCM {key}"] += 1
        if rf:
            self.rec.write("rf.csv", [[self.id, *(r.get(c) for c in RF_COLS[3:])] for r in rf])
            with self.lock:
                states = {r["antenna"] for r in rf}
                self.antenna = next((s for s in states if s not in ("OK", "unknown", "starting")), "OK" if "OK" in states else next(iter(states)))
                self.rf = rf
        if done:
            self.add_epoch(done)

    def add_epoch(self, e: dict) -> None:
        """Record an epoch and put it into the live window."""
        self.epochs += 1
        tracked = len({(s["gnss"], s["sv"]) for s in e["signals"]})
        self.rec.write("epochs.csv", [[self.id, self.epochs, *(tracked if c == "sats_tracked" else e[c] for c in EPOCH_COLS[4:])]])
        self.rec.write("signals.csv", [[self.id, self.epochs, *(s[c] for c in SIGNAL_COLS[4:])] for s in e["signals"]])
        now = time.monotonic()
        with self.lock:
            self.window.append((now, e))
            self.latest = (now, e)
            self.arrivals.append(now)
            self.first = self.first or now
            self.trim(now)

    def trim(self, now: float) -> None:
        """Drop what is older than the live windows (lock held)."""
        while self.window and now - self.window[0][0] > WINDOW_S:
            self.window.popleft()
        while self.arrivals and now - self.arrivals[0] > 30:
            self.arrivals.popleft()

    def event(self, kind: str, text: str) -> None:
        """Line in events.csv."""
        self.rec.write("events.csv", [[self.id, kind, text]])

    def say(self, text: str) -> None:
        """State shown on the page; changes are recorded."""
        with self.lock:
            if text == self.text:
                return
            self.text = text
        self.event("state", text)

    # ---- sequence
    def run(self) -> None:
        """Whole session."""
        try:
            while not self.halt.is_set() and not self.identify():
                self.pump(2)
            if self.brand == "u-blox":
                self.run_ubx()
            elif self.brand:
                self.run_um626n()
        finally:
            if self.switched:
                self.restore()
            for _ in range(3):                               # no acknowledge: repeat; else the node leaves by itself after 30 s
                try:
                    self.send_request(self.id, 0, b"")
                except OSError:
                    break
                time.sleep(0.05)
            self.say("stopped")

    def restore(self) -> None:
        """UM626N back to its normal output: chip reset, repeated until NAV-PVT arrives."""
        self.say("restoring the normal position output")
        self.restored = False
        for _ in range(RESTORE_TRIES):
            before = self.kinds["UBX 01-07"]
            self.event("command", UM_RESTORE)
            self.tx(unicore_cmd(UM_RESTORE))
            self.pump(RESTORE_WAIT_S, lambda: self.kinds["UBX 01-07"] > before + 1, ending=True)
            if self.kinds["UBX 01-07"] > before + 1:
                self.restored = True
                break
        self.event("restored" if self.restored else "error",
                   "normal position output is back" if self.restored else "no normal position output: power cycle the receiver")

    def identify(self) -> bool:
        """Find out the receiver type; True when known."""
        self.tx()
        if self.text == "opening the tunnel":                # keep the reason on screen while trying again
            self.say("identifying the receiver")
        for _ in range(4):
            self.tx(ubx(0x0A, 0x04))
            self.pump(1.5, lambda: "model" in self.ubx.info)
            if "model" in self.ubx.info:
                self.brand = "u-blox"
                return True
            if self.kinds["ANTSTAT"]:                        # only the UM626N sends this (still in NMEA mode from an earlier run)
                break
        now = time.monotonic()
        if self.halt.is_set():
            return False
        if now - self.last_reply > 6:
            self.say("no answer from the node through the tunnel, trying again")
        elif now - self.last_data > 6:
            self.say("the receiver sends nothing (power, cable?), trying again")
        elif not self.is_robot or any(k.startswith("UBX") and k not in UM_UBX for k in self.kinds):
            # u-blox by its messages: never send it UM626N commands
            self.say("a u-blox receiver sends data but answers no request, trying again (is the wire from the ESP to its RX connected?)")
        else:
            self.brand = "UM626N"
            return True
        return False

    def identified(self, info: dict) -> None:
        """Keep the receiver data in session.json."""
        if info and any(self.meta.get(k) != v for k, v in info.items()):
            self.meta.update(info)
            self.rec.save_meta()

    def start_receiving(self) -> None:
        """Set-up finished: the share of received epochs counts from here."""
        if self.ready is None:
            self.ready = time.monotonic()
        self.say("receiving")

    def watch(self) -> None:
        """Report missing data."""
        now = time.monotonic()
        if self.arrivals and now - self.arrivals[-1] <= STALE_S:
            self.say("receiving")
        elif now - self.last_reply > STALE_S:
            self.say("no answer from the node, trying again")
        elif now - self.last_data > STALE_S:
            self.say("the receiver sends nothing")
        elif self.ready and now - self.ready > 2 * STALE_S:
            self.say("satellite lists arrive incomplete (radio packets lost), asking again" if self.stream.bad
                     else "receiver data arrives, but no satellite data")

    def run_ubx(self) -> None:
        """u-blox: poll until the end."""
        self.identified(self.ubx.info)
        self.event("receiver", f"{self.meta['model']} {self.meta['firmware']}")
        self.tx(ubx(0x06, 0x8B, struct.pack("<BBHI", 0, 0, 0, 0x1031FFFF)))   # CFG-VALGET, RAM: all CFG-SIGNAL keys
        self.start_receiving()
        next_poll = next_rf = time.monotonic()
        while not self.halt.is_set():
            now = time.monotonic()
            polls = ubx(0x01, 0x35) + ubx(0x01, 0x43)
            if now >= next_rf:
                polls += ubx(0x0A, 0x38)
                next_rf = now + RF_POLL_S
            self.tx(polls)
            next_poll = max(next_poll + POLL_S, now)
            before = self.epochs
            for _ in range(POLL_TRIES - 1):
                self.pump(min(RETRY_S, next_poll - time.monotonic()), lambda: self.epochs > before)
                if self.epochs > before or self.halt.is_set():
                    break
                self.tx(ubx(0x01, 0x43))
            self.pump(next_poll - time.monotonic())
            self.identified(self.ubx.info)
            self.watch()

    def configure(self, commands: list[str]) -> None:
        """Send UM626N commands with the spacing it needs."""
        for c in commands:
            if self.halt.is_set():
                return
            self.event("command", c)
            self.tx(unicore_cmd(c))
            self.pump(CMD_GAP_S)

    def run_um626n(self) -> None:
        """UM626N: NMEA output on, then check every CHECK_S that every sentence arrives at 1 Hz."""
        self.meta.setdefault("model", "UM626N")
        resends: Counter = Counter()
        self.switched = True
        if not self.kinds["ANTSTAT"]:
            self.say(f"switching the receiver to satellite output (about {CMD_GAP_S * len(UM_SETUP):.0f} s)")
            self.event("warning", "UM626N position output (NAV-PVT) stops until the end of the run")
            self.configure(UM_SETUP)
        self.start_receiving()
        self.configure(UM_QUERY)
        while not self.halt.is_set():
            self.identified(self.nmea.info)
            self.counts.clear()
            t0, start_pvt = time.monotonic(), self.kinds["UBX 01-07"]
            while not self.halt.is_set() and time.monotonic() - t0 < CHECK_S:
                self.pump(1)
                self.watch()
            if self.halt.is_set() or time.monotonic() - self.last_data > STALE_S:
                continue
            if self.kinds["UBX 01-07"] > start_pvt and not self.counts:
                self.event("warning", "receiver is back in its normal output (power cycled?), switching it again")
                self.configure(UM_SETUP)
                continue
            for name, msg in UM_WANTED.items():
                n = max((v for k, v in self.counts.items() if k[0] == name), default=0)
                if (n == 0 or n > 2.5 * CHECK_S) and resends[name] < MAX_RESENDS:
                    resends[name] += 1
                    self.event("warning", f"{name}: {n} in {CHECK_S:.0f} s, expected {CHECK_S:.0f}; command repeated")
                    self.configure([f"CFGMSG,{msg},{UM_RATE}"])
            for q in UM_QUERY:                               # lost query or reply
                if ("pdtinfo" if q == "PDTINFO" else q.lower()) not in self.nmea.info and resends[q] < MAX_RESENDS:
                    resends[q] += 1
                    self.configure([q])

    # ---- live values
    def epochs_now(self) -> list[dict]:
        """Epochs of the live window, empty if they are old."""
        now = time.monotonic()
        with self.lock:
            self.trim(now)
            return [e for _t, e in self.window] if self.window and now - self.window[-1][0] <= STALE_S else []

    def snapshot(self) -> dict:
        """Everything the page shows of this receiver."""
        epochs, now = self.epochs_now(), time.monotonic()
        with self.lock:
            text, antenna, rf, arrived, latest = self.text, self.antenna, list(self.rf), len(self.arrivals), self.latest
        age = now - latest[0] if latest else None
        held = not epochs and age is not None and age <= HOLD_S
        if held:
            epochs = [latest[1]]
        expected = min(30.0, now - self.first) / POLL_S if self.first else 0
        received = min(100.0, 100 * arrived / expected) if expected >= 5 else 100.0
        level, sentence = verdict(epochs, antenna, self.is_robot, received) if epochs else ("", text)
        if held:
            level, sentence = "warn", f"OLD DATA: satellites from {age:.0f} s ago, no complete list since ({text})"
        last = epochs[-1] if epochs else {}
        return {"id": self.id, "name": self.meta["name"], "type": self.meta["type"], "model": self.meta.get("model", ""),
                "antenna_name": self.meta["antenna"], "state": text, "level": level, "verdict": sentence, "live": bool(epochs), "held": held,
                "antenna": antenna, "rf": rf, "received_pct": round(received), "bad_messages": self.stream.bad,
                "solution": {k: last.get(k) for k in ("fix", "rtk", "sats_used", "h_acc_m", "v_acc_m", "pdop")},
                "signals": signal_table(epochs), "sky": sky(epochs)}


# ---------------------------------------------------------------- run control
class Diagnostics:
    """Starts and stops runs. send(node id, compid, flags, data) writes one tunnel request, OSError if impossible."""

    def __init__(self, send, results: Path = ROOT / "adum" / "results" / "gnss_diag"):
        self.send, self.results = send, results
        self.rec: Recorder | None = None
        self.receivers: dict[int, Receiver] = {}
        self.control = threading.Lock()                      # one start / stop at a time
        self.rlog = RadioLog()
        self.last_run = ""

    def start(self, req: dict, nodes: dict[int, dict], armed: bool) -> str:
        """Begin a run. nodes = selectable receivers {id: {name, type, config, status}}. ValueError with a message if not possible."""
        def text(value, what: str) -> str:
            """Checked free text."""
            if not isinstance(value, str) or len(value) > TEXT_MAX:
                raise ValueError(f"{what} must be a text of at most {TEXT_MAX} characters")
            return value.strip()

        with self.control:
            if self.rec:
                raise ValueError("diagnostics is already running")
            if armed:
                raise ValueError("an airplane is ARMED; diagnostics is for use on the ground only")
            wanted = req.get("receivers")
            if not isinstance(wanted, list) or not wanted or not all(isinstance(r, dict) for r in wanted):
                raise ValueError("no receiver selected")
            meta = []
            for r in wanted:
                rid = r.get("id")
                if type(rid) is not int or rid not in nodes or any(m["id"] == rid for m in meta):
                    raise ValueError(f"receiver {rid} is not available")
                meta.append({"id": rid, **nodes[rid], "antenna": text(r.get("antenna", ""), "antenna")})
            meta.sort(key=lambda m: (m["type"] != "base", m["id"]))   # base first = reference
            title, notes = text(req.get("title", ""), "title"), text(req.get("notes", ""), "notes")
            slug = re.sub(r"[^A-Za-z0-9]+", "-", title).strip("-")[:40]
            folder = self.results / (f"{datetime.now(UTC):%Y%m%dT%H%M%SZ}" + (f"_{slug}" if slug else ""))
            try:
                rec = Recorder(folder, {"title": title, "notes": notes, "receivers": meta})
            except OSError as e:
                raise ValueError(f"cannot write {folder}: {e.strerror}") from e
            rec.write("events.csv", [["", "start", title]])
            self.receivers = {m["id"]: Receiver(m, self.tunnel_request, rec) for m in meta}
            self.rec = rec
            for r in self.receivers.values():
                r.start()
            return f"recording to {self.shown(folder)}"

    def tunnel_request(self, rid: int, flags: int, data: bytes) -> None:
        """One request to the node of a receiver."""
        self.send(rid, TUNNEL_COMPID["base" if self.receivers[rid].meta["type"] == "base" else "rover"], flags, data)

    @staticmethod
    def shown(folder: Path) -> str:
        """Path relative to the repository if possible."""
        return str(folder.relative_to(ROOT)) if folder.is_relative_to(ROOT) else str(folder)

    def stop(self) -> str:
        """End the run: leave the tunnels, close the files, write summary.json."""
        with self.control:
            if not self.rec:
                return "diagnostics is not running"
            rec = self.rec
            rec.write("events.csv", [["", "stop", ""]])
            for r in self.receivers.values():
                r.halt.set()
            for r in self.receivers.values():
                r.join(RESTORE_TRIES * RESTORE_WAIT_S + 5)
                r.meta["messages"] = dict(r.kinds)
                r.meta["damaged_messages"] = r.stream.bad
            self.rec = None
            rec.close()
            self.last_run = self.shown(rec.folder)
            error = rec.error
            try:
                summarise(rec.folder)
            except (OSError, ValueError, KeyError) as e:
                error = error or f"no summary.json: {e}"
            back = [r.meta["name"] for r in self.receivers.values() if r.restored]
            failed = [r.meta["name"] for r in self.receivers.values() if r.restored is False]
            return f"saved in {self.last_run}" + (f". Normal position output is back: {', '.join(back)}" if back else "") \
                + (f". ERROR: no normal position output, power cycle the GNSS receiver of: {', '.join(failed)}" if failed else "") + (f". ERROR while recording: {error}" if error else "")

    def note(self, text) -> str:
        """Operator note with time stamp."""
        rec = self.rec
        if not rec:
            raise ValueError("diagnostics is not running")
        if not isinstance(text, str) or not text.strip() or len(text) > TEXT_MAX:
            raise ValueError(f"a note has 1 to {TEXT_MAX} characters")
        rec.write("events.csv", [["", "note", text.strip()]])
        return "note saved"

    def on_tunnel(self, sysid: int, compid: int, payload: bytes) -> None:
        """SERIAL_CONTROL frame of a node (USB reader thread, never blocks)."""
        r = self.receivers.get(sysid)
        if r and self.rec and compid in TUNNEL_COMPID.values():
            sc = decode_serial_control(payload)
            if sc["flags"] & FLAG_REPLY and sc["device"] == DEV_GPS1:
                r.inbox.put(sc["data"])

    def on_text(self, sysid: int, compid: int, payload: bytes) -> None:
        """STATUSTEXT frame of any node -> telemetry.csv; chunks of the base log are joined to lines."""
        rec = self.rec
        if not rec:
            return
        pl = payload.ljust(54, b"\0")
        if any(pl[51:53]):
            line = self.rlog.feed(compid, payload).strip()
        else:
            line = pl[1:51].split(b"\0")[0]
        if line:
            rec.write("telemetry.csv", [[sysid, compid, line.decode("latin-1")]])

    def snapshot(self) -> dict:
        """State for the page."""
        rec = self.rec
        if not rec:
            return {"running": False, "last_run": self.last_run}
        rs = list(self.receivers.values())
        return {"running": True, "folder": self.shown(rec.folder), "title": rec.meta["title"], "elapsed_s": round(time.monotonic() - rec.t0),
                "error": rec.error, "receivers": [r.snapshot() for r in rs],
                "common": common_table({r.id: r.epochs_now() for r in rs}), "limits": {"good": GOOD_DBHZ, "weak": WEAK_DBHZ}}


# ---------------------------------------------------------------- self-test
class FakeReceivers:
    """Tunnel stand-in: 201 = u-blox answering polls, 101 = UM626N sending UBX until it is switched to NMEA."""

    def __init__(self):
        self.diag: Diagnostics | None = None
        self.nmea_on, self.left, self.t, self.resets = False, set(), 0, 0

    def reply(self, rid: int, compid: int, data: bytes) -> None:
        """Receiver bytes -> tunnel frames of 70 B."""
        for o in range(0, max(1, len(data)), DATA_MAX):
            d = data[o:o + DATA_MAX]
            pl = struct.pack("<IHBBB70sBB", 0, 0, DEV_GPS1, FLAG_REPLY | FLAG_EXCLUSIVE, len(d), d.ljust(DATA_MAX, b"\0"), 0, 0)
            self.diag.on_tunnel(rid, compid, pl)

    def send(self, rid: int, compid: int, flags: int, data: bytes) -> None:
        """One request of the PC."""
        if not flags & FLAG_EXCLUSIVE:
            self.left.add(rid)
            return
        out = b""
        if rid == 201:
            assert compid == 220
            for kind, key, _p in Stream().feed(data):
                assert kind == "ubx"
                self.t += 1000
                sat = [(0, 18, 46, 66, 177), (0, 5, 20, 12, 64)]
                sig = [(0, 18, 0, 50), (0, 18, 7, 45), (0, 5, 0, 20), (3, 39, 7, 44)]
                out += {(0x0A, 0x04): ubx(0x0A, 0x04, b"EXT".ljust(30, b"\0") + b"X".ljust(10, b"\0") + b"FWVER=HPG 2.00".ljust(30, b"\0")
                                          + b"MOD=ZED-X20P".ljust(30, b"\0")),
                        (0x01, 0x35): ubx(0x01, 0x35, struct.pack("<IBBH", self.t, 1, len(sat), 0)
                                          + b"".join(struct.pack("<BBBbhhI", *s, 0, 0x0C) for s in sat)),
                        (0x01, 0x43): ubx(0x01, 0x43, struct.pack("<IBBH", self.t, 0, len(sig), 0)
                                          + b"".join(struct.pack("<BBBBhBBBBHI", g, sv, s, 0, -12, c, 7, 0, 0, 0x29, 0) for g, sv, s, c in sig)),
                        (0x0A, 0x38): ubx(0x0A, 0x38, struct.pack("<BBH", 0, 1, 0) + struct.pack("<BBBBIIHHB7x", 0, 0, 2, 1, 0, 0, 90, 4096, 7)),
                        }.get(key, b"")
        else:
            assert compid == 221
            if data.startswith(b"$CFGPRT"):
                self.nmea_on = True
            if data.startswith(b"$RESET"):                   # the first one is lost
                self.resets += 1
                self.nmea_on = self.resets < 2
            if data.startswith(b"$PDTINFO"):
                out += unicore_cmd("PDTINFO,UM626N-00,G1B1,V1.2,R2000TEST")
            elif self.nmea_on:
                out += b"".join(unicore_cmd(s) for s in (
                    "GNGGA,154212.000,4633.7035333,N,01608.4000000,E,4,24,0.59,180.0,M,45.0,M,1.0,0001", "GNGST,154212.000,,,,,0.012,0.009,0.020",
                    "GNGSA,A,3,18,,,,,,,,,,,,1.10,0.59,0.90,1", "GPGSV,2,1,5,5,26,64,30,18,66,177,46,25,25,135,,9,1,1,28,1",
                    "GPGSV,2,2,5,29,54,65,41,1", "GPGSV,1,1,1,18,66,177,40,8", "GBGSV,2,2,5,39,66,248,47,5", "ANTSTAT,0,0"))
            else:
                out += ubx(0x01, 0x07, bytes(92))
        self.reply(rid, compid, out)


class MuteUblox(FakeReceivers):
    """Rover u-blox whose RX wire is not connected: sends its position messages, answers nothing."""

    sent = b""

    def send(self, rid: int, compid: int, flags: int, data: bytes) -> None:
        """Record what the receiver would get; reply with its own output only."""
        self.sent += data
        if flags & FLAG_EXCLUSIVE:
            self.reply(rid, compid, ubx(1, 7, bytes(92)) + ubx(1, 0x14, bytes(36)))


def self_test() -> None:
    """Offline: stream splitting, both decoders, one complete run with files and summary."""
    import tempfile
    s = Stream()
    noise = b"\xb5\xb5\x62\x01$GP\xd3\x00" + ubx(1, 7, b"abc") + b"$GNGGA,1*00\r\n" + unicore_cmd("ANTSTAT,0,0") + bytes(200)   # false starts need more data to be rejected
    got = [m for i in range(len(noise)) for m in s.feed(noise[i:i + 1])]
    assert [m[:2] for m in got if m[0] != "rtcm"][-1] == ("nmea", "ANTSTAT"), got
    global CMD_GAP_S, RESTORE_WAIT_S
    keep, CMD_GAP_S, RESTORE_WAIT_S = (CMD_GAP_S, RESTORE_WAIT_S), 0.05, 1.5
    with tempfile.TemporaryDirectory() as tmp, tempfile.TemporaryDirectory() as tmp_mute:
        mute, mute_start = MuteUblox(), time.monotonic()     # runs beside the main session to save time
        mute_diag = mute.diag = Diagnostics(mute.send, Path(tmp_mute))
        mute_diag.start({"receivers": [{"id": 102}]}, {102: {"name": "robot2", "type": "robot"}}, False)
        fake = FakeReceivers()
        diag = fake.diag = Diagnostics(fake.send, Path(tmp))
        nodes = {201: {"name": "base", "type": "base"}, 101: {"name": "robot", "type": "robot"}}
        good = {"title": "A/B: patch", "receivers": [{"id": 101, "antenna": "patch"}, {"id": 201}]}
        for req, armed in (({}, False), ({"receivers": [{"id": 7}]}, False), ({"receivers": [{"id": 101}, {"id": 101}]}, False), (good, True)):
            try:
                diag.start(req, nodes, armed)
            except ValueError:
                continue
            raise AssertionError(f"started: {req}")
        diag.start(good, nodes, False)
        end = time.monotonic() + 20
        while time.monotonic() < end and not all(r["live"] for r in diag.snapshot()["receivers"]):
            time.sleep(0.1)
        time.sleep(3)
        diag.on_text(101, 68, b"\x06RA 1005:0.4")
        diag.note("antenna moved")
        snap = diag.snapshot()
        base, robot = snap["receivers"]
        assert (base["model"], robot["model"]) == ("ZED-X20P", "UM626N-00"), (base["model"], robot["model"])
        assert base["antenna"] == robot["antenna"] == "OK" and base["rf"][0]["agc_pct"] == 50.0
        assert robot["solution"]["rtk"] == "fixed" and robot["solution"]["h_acc_m"] == 0.015, robot["solution"]
        sat = {x["name"]: x for x in robot["sky"]}
        assert sat["G18"]["used"] and not sat["G5"]["used"] and sat["G18"]["cn0"] == {"L1": 46, "L5": 40} and "G25" not in sat, sat
        assert "C39" not in sat                              # its first sentence was lost: list dropped
        rows = {(r["sat"], r["signal"]): r["cn0"] for r in snap["common"]["rows"]}
        assert rows["G18", "GPS L1"] == {"201": 50, "101": 46} and rows["G18", "GPS L5"] == {"201": 45, "101": 40}, rows
        rec = diag.receivers[201]                            # short loss: last satellites stay, marked as old; long loss: gone
        with rec.lock:
            saved = rec.latest
            rec.window.clear()
            rec.latest = (time.monotonic() - 12, saved[1])
            rec_epochs, rec.epochs_now = rec.epochs_now, lambda: []
        old = rec.snapshot()
        assert old["held"] and old["live"] and old["sky"] and "12 s ago" in old["verdict"], old
        rec.latest = (time.monotonic() - HOLD_S - 1, saved[1])
        gone = rec.snapshot()
        assert not gone["live"] and not gone["sky"], gone
        rec.epochs_now = rec_epochs
        said = diag.stop()
        assert "position output is back: robot" in said and "ERROR" not in said and fake.left == {101, 201} and fake.resets == 2, said
        folder = next(Path(tmp).iterdir())
        assert folder.name.endswith("_A-B-patch")
        summary, meta = (json.loads((folder / n).read_text()) for n in ("summary.json", "session.json"))
        r = summary["receivers"][1]
        assert r["antenna"] == "patch" and r["rtk_pct"]["fixed"] == 100 and r["signals"]["GPS L1"]["diff_to_reference_db"] == 3.0, r
        assert meta["stop_utc"] and meta["receivers"][1]["firmware"] == "R2000TEST"
        for rid in (101, 201):
            index = list(csv.DictReader((folder / f"raw_{rid}_index.csv").open()))
            assert sum(int(x["bytes"]) for x in index) == (folder / f"raw_{rid}.bin").stat().st_size > 0
        assert "antenna moved" in (folder / "events.csv").read_text() and "RA 1005" in (folder / "telemetry.csv").read_text()
        time.sleep(max(0.0, 7.5 - (time.monotonic() - mute_start)))
        text = mute_diag.receivers[102].text                 # must not be taken for a UM626N
        said = mute_diag.stop()
        assert "answers no request" in text and b"$" not in mute.sent and "output is back" not in said, (text, said)
    CMD_GAP_S, RESTORE_WAIT_S = keep
    print("self-test OK")


def main() -> None:
    """Command line entry."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--self-test", action="store_true", help="offline check (no hardware), then exit")
    ap.add_argument("action", nargs="?", choices=["summary"])
    ap.add_argument("folder", nargs="?", type=Path)
    a = ap.parse_args()
    if a.self_test:
        self_test()
    elif a.action and a.folder:
        if not (a.folder / "session.json").is_file():
            sys.exit(f"{a.folder}: no session.json, not a diagnostics run")
        print(json.dumps(summarise(a.folder), indent=1))
    else:
        ap.error("summary <run dir> or --self-test")


if __name__ == "__main__":
    main()
