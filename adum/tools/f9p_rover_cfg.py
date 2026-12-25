#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5", "pyubx2>=1.2"]
# ///
"""Show or set the robot ZED-F9P rover configuration through the GNSS tunnel (gnss_tunnel.py must be running).

Usage: uv run adum/tools/f9p_rover_cfg.py [--port rfc2217://localhost:4102] [--apply]
  default   read-only: MON-VER, output sniff and every key of PROFILE + INFO_KEYS from RAM and Flash
  --apply   write PROFILE to RAM + BBR + Flash in one CFG-VALSET (signal changes restart GNSS tracking), then read back

PROFILE = ADUM rover profile 2026-12-23: GPS L1C/A+L2C, Galileo E1+E5b, BeiDou B1I+B2I; GLONASS, QZSS, SBAS off;
10 Hz solution (100 ms, 1 nav per meas). Matches the base RTCM of adum/nodes/rtk_base.toml (F9P profile).
UART1 of the F9P = DroneBridge robot node UART0 (RTCM in, UBX NAV-PVT out), 115200 8N1.
The tunnel has no retransmission: commands or replies can be lost, so the tool retries and always reads back.
"""
import argparse
import sys
import time

import serial
from pyubx2 import (POLL_LAYER_FLASH, POLL_LAYER_RAM, SET_LAYER_BBR, SET_LAYER_FLASH, SET_LAYER_RAM, TXN_NONE,
                    UBXMessage, UBXReader)

PROFILE = {
    "CFG_SIGNAL_GPS_ENA": 1, "CFG_SIGNAL_GPS_L1CA_ENA": 1, "CFG_SIGNAL_GPS_L2C_ENA": 1,
    "CFG_SIGNAL_GAL_ENA": 1, "CFG_SIGNAL_GAL_E1_ENA": 1, "CFG_SIGNAL_GAL_E5B_ENA": 1,
    "CFG_SIGNAL_BDS_ENA": 1, "CFG_SIGNAL_BDS_B1_ENA": 1, "CFG_SIGNAL_BDS_B2_ENA": 1,
    "CFG_SIGNAL_GLO_ENA": 0, "CFG_SIGNAL_QZSS_ENA": 0, "CFG_SIGNAL_SBAS_ENA": 0,
    "CFG_RATE_MEAS": 100, "CFG_RATE_NAV": 1,
}
INFO_KEYS = [
    "CFG_SIGNAL_GLO_L1_ENA", "CFG_SIGNAL_GLO_L2_ENA", "CFG_SIGNAL_QZSS_L1CA_ENA", "CFG_SIGNAL_QZSS_L2C_ENA",
    "CFG_SIGNAL_SBAS_L1CA_ENA", "CFG_RATE_TIMEREF", "CFG_NAVHPG_DGNSSMODE", "CFG_NAVSPG_FIXMODE",
    "CFG_NAVSPG_DYNMODEL", "CFG_NAVSPG_CONSTR_DGNSSTO", "CFG_NAVSPG_INFIL_MINELEV", "CFG_TMODE_MODE",
    "CFG_UART1_BAUDRATE", "CFG_UART1INPROT_UBX", "CFG_UART1INPROT_NMEA", "CFG_UART1INPROT_RTCM3X",
    "CFG_UART1OUTPROT_UBX", "CFG_UART1OUTPROT_NMEA", "CFG_UART1OUTPROT_RTCM3X",
    "CFG_MSGOUT_UBX_NAV_PVT_UART1", "CFG_MSGOUT_UBX_NAV_HPPOSLLH_UART1", "CFG_MSGOUT_UBX_NAV_STATUS_UART1",
    "CFG_MSGOUT_UBX_NAV_RELPOSNED_UART1", "CFG_MSGOUT_UBX_RXM_RTCM_UART1",
    "CFG_UART2_BAUDRATE", "CFG_UART2INPROT_RTCM3X", "CFG_USBINPROT_RTCM3X",
]


def read_for(ser, secs, want=None):
    """Parse UBX/NMEA/RTCM from ser for up to secs seconds; return the parsed messages (stop when want(msg) is true)."""
    rdr = UBXReader(ser, protfilter=7, quitonerror=0)
    out, t = [], time.time()
    while time.time() - t < secs:
        try:
            _, msg = rdr.read()
        except Exception:  # noqa: BLE001  (tunnel byte loss gives parse errors; skip them)
            continue
        if msg is None:
            continue
        out.append(msg)
        if want and want(msg):
            break
    return out


def valget(ser, layer, keys):
    """Poll keys from layer in chunks of 8 (3 tries each); return {key: value | 'unsupported' | 'no reply'}."""
    res = {}
    for i in range(0, len(keys), 8):
        chunk = keys[i:i + 8]
        for _ in range(3):
            ser.write(UBXMessage.config_poll(layer, 0, chunk).serialize())
            msgs = read_for(ser, 2.5, lambda m: m.identity in ("CFG-VALGET", "ACK-NAK"))
            got = [m for m in msgs if m.identity == "CFG-VALGET"]
            if got:
                res.update({k: getattr(got[-1], k) for k in chunk if hasattr(got[-1], k)})
                break
            if any(m.identity == "ACK-NAK" for m in msgs):
                if len(chunk) == 1:
                    res[chunk[0]] = "unsupported"
                else:
                    for k in chunk:
                        res.update(valget(ser, layer, [k]))
                break
        else:
            res.update({k: "no reply" for k in chunk if k not in res})
    return res


def valset(ser, cfg):
    """Write cfg to RAM+BBR+Flash in one CFG-VALSET (3 tries); return 'ACK', 'NAK' or 'no reply'."""
    layers = SET_LAYER_RAM | SET_LAYER_BBR | SET_LAYER_FLASH
    msg = UBXMessage.config_set(layers, TXN_NONE, list(cfg.items()))
    for _ in range(3):
        ser.write(msg.serialize())
        acks = [m for m in read_for(ser, 3, lambda m: m.identity in ("ACK-ACK", "ACK-NAK")
                                    and getattr(m, "msgID", None) == 0x8A) if m.identity in ("ACK-ACK", "ACK-NAK")]
        if acks:
            return "ACK" if acks[-1].identity == "ACK-ACK" else "NAK"
    return "no reply"


def show(ser, keys):
    """Print MON-VER, a 3 s output sniff and keys from RAM and Flash; return the RAM values."""
    ser.write(UBXMessage("MON", "MON-VER", 2).serialize())
    ver = [m for m in read_for(ser, 3, lambda m: m.identity == "MON-VER") if m.identity == "MON-VER"]
    if ver:
        exts = [getattr(ver[-1], f"extension_{i:02d}", b"") for i in range(1, 20)]
        print("Receiver:", ", ".join(e.rstrip(b"\x00").decode() for e in exts if e))
    else:
        print("Receiver: no reply (gnss_tunnel.py running, robot in range?)")
    cnt = {}
    for m in read_for(ser, 3):
        cnt[m.identity] = cnt.get(m.identity, 0) + 1
    print("Messages in 3 s:", ", ".join(f"{k} {n}x" for k, n in sorted(cnt.items())) or "none", "\n")
    ram, fl = valget(ser, POLL_LAYER_RAM, keys), valget(ser, POLL_LAYER_FLASH, keys)
    print(f"{'setting':36s} {'active now':>11s} {'stored':>11s} {'wanted':>8s}")
    for k in keys:
        want = PROFILE.get(k, "")
        mark = "" if want == "" or (ram.get(k) == want and fl.get(k) == want) else "  <-- differs"
        print(f"{k:36s} {str(ram.get(k, '-')):>11s} {str(fl.get(k, '-')):>11s} {str(want):>8s}{mark}")
    return ram, fl


def main():
    """CLI entry: show the rover config, optionally apply PROFILE first; exit 1 if the profile is not in RAM+Flash."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="rfc2217://localhost:4102")
    ap.add_argument("--apply", action="store_true", help="write PROFILE to RAM+BBR+Flash")
    a = ap.parse_args()
    ser = serial.serial_for_url(a.port, baudrate=115200, timeout=0.3)
    time.sleep(1.0)
    if a.apply:
        r = valset(ser, PROFILE)
        print("Writing the settings:", {"ACK": "accepted", "NAK": "REFUSED by the receiver"}.get(r, "no reply"))
        time.sleep(3.0)  # GNSS restart after a signal change
    ram, fl = show(ser, list(PROFILE) + INFO_KEYS)
    ser.close()
    ok = all(ram.get(k) == v and fl.get(k) == v for k, v in PROFILE.items())
    print("\nResult:", "OK, all settings are active and stored" if ok else "NOT complete, see the marked settings (write them with --apply)")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
