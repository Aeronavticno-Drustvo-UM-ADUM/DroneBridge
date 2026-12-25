"""Human readable view of the ADUM telemetry lines (used by robot_telem.py, walk_log.py, gnss_tunnel.py, adum_ctl.py).

Decoding: parse_line (robot RV/RP/RA/RL/RT), parse_bs (base BS), parse_lk (link reports LK) and parse_nu (channel use NU), all nodes.
Display: LiveView collects the lines of all nodes and renders labelled text; Screen redraws it in place on a terminal.
Computation (LiveView.lines) and output (Screen) are separate; nothing here reads a port.
"""
import re
import shutil
import sys
import time

from usb_log import node_names

NO_CONTACT_S = 6.0        # 3 missed 2 s reports
OLD_PVT_S = 3.0           # the robot receiver sends its position at 1-10 Hz
OLD_RTCM_S = 3.0          # corrections arrive every 1 s; age is reported every 2 s
BUSY_WARN_PCT, BUSY_BAD_PCT = 30.0, 50.0   # channel use, see usage_words()
REPORT_S = 2              # telemetry interval of the nodes [s] (Kconfig *_TELEM_MS, ADUM_NODE_REPORT_MS)
EVENTS_SHOWN = 6
G, Y, R, B, D, N = "\033[32m", "\033[33m", "\033[31m", "\033[1m", "\033[2m", "\033[0m"
ANSI_RE = re.compile(r"\033\[[0-9;]*m")

BASE_STATE = {"START": ("starting", Y), "SEARCH": ("looking for the GNSS receiver", R), "CONFIG": ("configuring the GNSS receiver", Y),
              "SURVEY": ("measuring its own position (survey)", Y), "FIXING": ("setting its fixed position", Y),
              "WAIT-SAT": ("waiting for satellites, no corrections yet", Y), "READY": ("READY, sending corrections", G),
              "WAIT": ("a step failed, retrying shortly", R), "TUNNEL": ("receiver opened from the PC (GNSS tunnel)", Y)}
MISSING = {"P": "base position", "G": "GPS", "E": "Galileo", "C": "BeiDou", "R": "GLONASS"}   # letters of the BS line
AUTO_WHY = {"s": "receiver was silent", "p": "receiver sent no position (reset?)", "c": "receiver had lost its settings",
            "f": "a set-up step had failed"}
RTCM_SYSTEM = {"107": "GPS", "108": "GLONASS", "109": "Galileo", "112": "BeiDou"}   # first digits of the RTCM type
FIX = {"NO": "no position", "DR": "dead reckoning", "2D": "2D position", "3D": "3D position", "GD": "position with dead reckoning",
       "TO": "time only"}
RTK = {"FIX": ("RTK FIXED (cm accuracy)", G), "FLT": ("RTK FLOAT (dm accuracy)", Y), "NONE": ("no RTK", R)}


# ---------------------------------------------------------------- decoding
def parse_line(t: str) -> dict:
    """Parse one robot line into fields (best effort: RV can be cut at 50 characters; unknown parts set parse_error)."""
    p = t.split()
    d: dict = {"kind": p[0] if p else ""}
    try:
        if p[0] == "RV":
            if p[1] == "none":
                d["rx_bytes"] = int(p[2][3:])
            else:
                d.update(fix=p[1], carr=p[2])
                for x in p[3:]:
                    m = re.match(r"(sv|d|h|v|p|a)([\d.]+)$", x)
                    if m:
                        name, conv = {"d": ("diff_soln", int), "sv": ("sv", int), "h": ("h_acc_m", float), "v": ("v_acc_m", float),
                                      "p": ("pdop", float), "a": ("pvt_age_s", float)}[m.group(1)]
                        d[name] = conv(m.group(2))
                    elif x.endswith("Hz"):
                        d["pvt_hz"] = int(x[:-2])
        elif p[0] == "RP":
            d.update(lat_deg=float(p[1]), lon_deg=float(p[2]), hmsl_m=float(p[3]))
        elif p[0] == "RA":
            d["age_s"] = {k: (None if v == ">99" else float(v)) for k, v in (x.split(":") for x in p[1:])}
        elif p[0] == "RT":
            for x in p[1:]:
                if x.startswith("last:"):
                    d["probe_last"] = x[5:]
                else:
                    m = re.match(r"([a-z]+)(\d+)$", x)
                    d[{"tx": "probe_tx", "rep": "probe_rep", "up": "uptime_s"}[m.group(1)]] = int(m.group(2))
        elif p[0] == "RL":
            for x in p[1:]:
                m = re.match(r"([a-z]+)(-?[\d.]+)$", x)
                d[{"f": "frames", "c": "crc_fail", "i": "incomplete", "s": "stale", "u": "uart_full", "q": "q_full",
                   "g": "max_gap_s", "up": "uptime_s", "ra": "rssi_air_dbm", "rg": "rssi_gnd_dbm",
                   "l": "gnd_rx_lost"}[m.group(1)]] = float(m.group(2)) if "." in m.group(2) else int(m.group(2))
    except (IndexError, ValueError, KeyError, AttributeError):
        d["parse_error"] = True
    return d


def parse_bs(t: str) -> dict:
    """"BS READY f9p a26.32 sv11 r8 xE n2s" -> fields; {} if damaged. x = missing corrections, n = set-ups without a command + reason."""
    m = re.match(r"BS (\S+) (\S+) a([\d.]+) sv(\d+) r(\d+)(?: x([PGECR]+))?(?: n(\d+)([spcf]))?$", t)
    return {} if not m else {"state": m.group(1), "profile": m.group(2), "acc_m": float(m.group(3)), "sv": int(m.group(4)),
                             "frames": int(m.group(5)), "missing": m.group(6) or "", "auto": int(m.group(7) or 0), "auto_why": m.group(8) or ""}


def parse_lk(text: str) -> list:
    """"LK 201:-45:0/24 ..." -> [(peer, rssi_dbm or None, lost, expected)]."""
    out = []
    for tok in text.split()[1:]:
        try:
            peer, rssi, cnt = tok.split(":")
            lost, exp = cnt.split("/")
            out.append((peer, None if rssi == "-" else int(rssi), int(lost), int(exp)))
        except ValueError:                                   # damaged line
            continue
    return out


def parse_nu(text: str) -> dict:
    """"NU u3.21 p8.4 t1.10 w0.4/5.2 d0/0 r1000" (adum_node.h) -> fields; {} if damaged."""
    m = re.match(r"NU u([\d.]+) p([\d.]+) t([\d.]+) w([\d.]+)/([\d.]+) d(\d+)/(\d+) r(\d+)$", text)
    return {} if not m else {"busy_pct": float(m[1]), "peak_pct": float(m[2]), "tx_pct": float(m[3]), "wait_ms": float(m[4]),
                             "wait_max_ms": float(m[5]), "drop_tx": int(m[6]), "drop_rx": int(m[7]), "rate_kbps": int(m[8])}


# ---------------------------------------------------------------- wording
def rssi_words(dbm: float | None) -> tuple[str, str]:
    """(rating, colour). Limits: ASSUMPTION from own ESP-NOW 1 Mbit/s field tests, see walk_log.py."""
    if dbm is None or dbm <= -127 or dbm >= 0:
        return "no signal", R
    return ("good", G) if dbm >= -70 else ("ok", G) if dbm >= -80 else ("weak", Y) if dbm >= -88 else ("bad", R)


def usage_words(pct: float) -> tuple[str, str]:
    """(rating, colour) of the channel use. Limits: ASSUMPTION, to be tuned with field data."""
    return ("low", G) if pct < BUSY_WARN_PCT else ("busy, collisions more likely", Y) if pct < BUSY_BAD_PCT else ("TOO BUSY, expect lost packets", R)


def length(m: float) -> str:
    """Metres as m or cm, readable."""
    return f"{m * 100:.1f} cm" if m < 1 else f"{m:.1f} m"


def duration(s: float) -> str:
    """Seconds as '5 min 12 s'."""
    s = int(s)
    return f"{s} s" if s < 60 else f"{s // 60} min {s % 60} s" if s < 3600 else f"{s // 3600} h {s % 3600 // 60} min"


def base_words(bs: dict) -> tuple[str, str]:
    """(state sentence, colour) of a parsed BS line."""
    return BASE_STATE.get(bs["state"], (bs["state"], Y))


def link_line(sender: str, receiver: str, rssi: float | None, lost: int, expected: int, width: int = 9) -> str:
    """One radio link as text."""
    word, col = rssi_words(rssi)
    if rssi is None:
        return f"{sender:>{width}} -> {receiver:<{width}} {R}nothing received{N}"
    pct = 100 * lost / expected if expected else 0
    loss = "no packets lost" if not lost else f"{pct:.0f} % of packets lost"
    return f"{sender:>{width}} -> {receiver:<{width}} {col}{word:<9s}{N} {rssi:4.0f} dBm   {Y if lost else ''}{loss}{N}"


class LiveView:
    """Latest state of every node; feed() takes the received lines, lines() renders them."""

    def __init__(self, title: str):
        self.title = title
        self.names = node_names()
        self.nodes: dict[int, dict] = {}      # sysid -> {kind: (time, fields)}
        self.links: dict = {}                 # (sender, receiver) -> (time, rssi, lost, expected)
        self.events: list[str] = []
        self.extra: list[tuple[str, str]] = []   # (label, text) section of the calling tool
        self.t0 = time.monotonic()

    def name(self, sysid) -> str:
        """Node name from nodes.toml, else its id."""
        return self.names.get(str(sysid), f"node {sysid}")

    def feed(self, sysid: int, text: str, now: float) -> None:
        """One STATUSTEXT line of a node."""
        kind = text[:2]
        if kind == "LK":
            for peer, rssi, lost, exp in parse_lk(text):
                self.links[peer, str(sysid)] = (now, rssi, lost, exp)
            self.nodes.setdefault(sysid, {})["LK"] = (now, {})
        elif kind == "NU":
            if d := parse_nu(text):
                self.nodes.setdefault(sysid, {})["NU"] = (now, d)
        elif kind == "BS":
            if d := parse_bs(text):
                self.nodes.setdefault(sysid, {})["BS"] = (now, d)
        elif kind in ("RV", "RP", "RA", "RL", "RT"):
            self.nodes.setdefault(sysid, {})[kind] = (now, parse_line(text))

    def network(self, now: float) -> dict | None:
        """Use of the shared radio channel by all nodes together, from the NU and LK reports; None without a current NU report.
        busy_pct = highest value any node measured, at least the sum of what the nodes sent (nodes may not hear each other)."""
        nu = {i: n["NU"][1] for i, n in self.nodes.items() if "NU" in n and now - n["NU"][0] <= NO_CONTACT_S}
        if not nu:
            return None
        active = {str(i) for i, n in self.nodes.items() if "LK" in n and now - n["LK"][0] <= NO_CONTACT_S}
        heard = {k: v for k, v in self.links.items() if now - v[0] <= NO_CONTACT_S and v[1] is not None}
        lost, expected = (sum(v[j] for v in heard.values()) for j in (2, 3))
        return {"busy_pct": max(*(d["busy_pct"] for d in nu.values()), sum(d["tx_pct"] for d in nu.values())),
                "peak_pct": max(d["peak_pct"] for d in nu.values()),
                "wait_ms": max(d["wait_ms"] for d in nu.values()), "wait_max_ms": max(d["wait_max_ms"] for d in nu.values()),
                "drop_tx": {i: d["drop_tx"] for i, d in nu.items() if d["drop_tx"]},
                "drop_rx": {i: d["drop_rx"] for i, d in nu.items() if d["drop_rx"]},
                "tx_pct": {i: d["tx_pct"] for i, d in nu.items()}, "rates_kbps": sorted({d["rate_kbps"] for d in nu.values()}),
                "lost_pct": 100 * lost / expected if expected else None,
                "no_report": sorted(int(i) for i in active if int(i) not in nu),
                "deaf_pairs": [(int(a), int(b)) for a in sorted(active) for b in sorted(active)
                               if a < b and not ((a, b) in heard and (b, a) in heard)]}

    def network_rows(self, now: float) -> list[tuple[str, str]]:
        """(label, text) rows of the channel use."""
        d = self.network(now)
        if not d:
            return [("Channel use", f"{Y}not measured yet (nodes need the firmware of 2026-12-25 or later){N}")]
        word, col = usage_words(d["busy_pct"])
        rates = d["rates_kbps"]
        rows = [("Channel use", f"{B}{col}{d['busy_pct']:.1f} %{N} {col}{word}{N}"),
                ("Short peaks", f"up to {d['peak_pct']:.0f} % within 0.1 s"),
                ("Sent by", ", ".join(f"{self.name(i)} {p:.1f} %" for i, p in sorted(d["tx_pct"].items(), key=lambda x: -x[1]))),
                ("Wait for channel", f"{d['wait_ms']:.1f} ms on average, {d['wait_max_ms']:.1f} ms at most (worst node)")]
        if d["lost_pct"] is not None:
            c = "" if d["lost_pct"] < 1 else Y if d["lost_pct"] < 10 else R
            rows.append(("Lost on the radio", f"{c}{d['lost_pct']:.1f} % of all packets{N if c else ''}"))
        for key, what in (("drop_tx", "send queue full"), ("drop_rx", "received, but not processed in time")):
            if d[key]:
                rows.append(("Lost in a node", f"{R}{', '.join(f'{self.name(i)} {n}' for i, n in d[key].items())} in {REPORT_S} s ({what}){N}"))
        rows.append(("Radio speed", " and ".join(f"{r / 1000:g} Mbit/s" + (" (LR)" if r < 1000 else "") for r in rates)
                     + (f"  {R}different on the nodes{N}" if len(rates) > 1 else "")))
        if d["deaf_pairs"]:
            pairs = ", ".join(f"{self.name(a)} and {self.name(b)}" for a, b in d["deaf_pairs"])
            rows.append(("Collision risk", f"{Y}{pairs} do not hear each other and can send at the same time{N}"))
        if d["no_report"]:
            rows.append(("Not measured by", f"{Y}{', '.join(self.name(i) for i in d['no_report'])} (older firmware or report lost){N}"))
        return rows

    def event(self, text: str) -> None:
        """Remember an event for the event section."""
        self.events = [*self.events, f"{time.strftime('%H:%M:%S')}  {text}"][-EVENTS_SHOWN:]

    def corrections(self, n: dict) -> tuple[str, str]:
        """RTCM reception of a robot in words."""
        ages, rl = n.get("RA", (0, {}))[1].get("age_s", {}), n.get("RL", (0, {}))[1]
        if not ages:
            return "none received since the robot started", R
        ages = {k: 99.9 if a is None else a for k, a in ages.items()}
        systems = {k: a for k, a in ages.items() if k[:3] in RTCM_SYSTEM}
        newest = min(systems.values(), default=min(ages.values()))
        if newest > OLD_RTCM_S:
            return "NOT ARRIVING for more than 99 s" if newest >= 99 else f"NOT ARRIVING, last ones {newest:.0f} s ago", R
        if (pos := ages.get("1005", 0)) > OLD_RTCM_S:
            return f"base position missing for {pos:.0f} s or more", R
        gone = sorted({RTCM_SYSTEM[k[:3]] for k, a in systems.items() if a > OLD_RTCM_S})
        if gone:                                             # e.g. the base receives no Galileo: the others still help
            return f"arriving, but none for {', '.join(gone)}", Y
        oldest = max(ages.values())
        got, exp = rl.get("frames", 0), REPORT_S * len(ages)
        return (f"arriving, newest set {oldest:.1f} s old", G) if got >= exp else (f"arriving with gaps, {got} of {exp} messages", Y)

    def robot_lines(self, n: dict) -> list[tuple[str, str]]:
        """(label, text) rows of a robot."""
        rv, rl, rt = (n.get(k, (0, {}))[1] for k in ("RV", "RL", "RT"))
        rows = []
        if "rx_bytes" in rv or not rv:
            rows.append(("GNSS receiver", f"{R}no position data from the receiver{N}"))
        elif rv.get("pvt_age_s", 0) > OLD_PVT_S:             # the robot repeats the last values: do not show them as current
            rows.append(("GNSS receiver", f"{R}no new position for {rv['pvt_age_s']:.0f} s or more{N}"))
        else:
            has_fix = rv.get("fix") not in ("NO", "TO", None)
            rtk, col = RTK.get(rv.get("carr"), ("unknown", Y))
            rows.append(("Position", f"{B}{G if has_fix else R}{FIX.get(rv.get('fix'), 'unknown')}{N}"))
            rows.append(("RTK", f"{B}{col}{rtk}{N}"))
            rows.append(("Satellites", f"{rv.get('sv', '?')}"))
            if has_fix and "h_acc_m" in rv and "v_acc_m" in rv:
                rows.append(("Accuracy", f"horizontal {length(rv['h_acc_m'])}, vertical {length(rv['v_acc_m'])}"))
            if has_fix and "lat_deg" in (rp := n.get("RP", (0, {}))[1]):
                rows.append(("Coordinates", f"{rp['lat_deg']:.7f}, {rp['lon_deg']:.7f} deg, {rp['hmsl_m']:.2f} m above sea level"))
        text, col = self.corrections(n)
        rows.append(("Corrections", f"{col}{text}{N}"))
        bad = [f"{rl[k]} {w}" for k, w in (("crc_fail", "damaged"), ("incomplete", "incomplete"), ("stale", "too old"),
                                           ("uart_full", "not written to the receiver"), ("q_full", "lost in the robot queue")) if rl.get(k)]
        if bad:
            rows.append(("RTCM errors", f"{R}{', '.join(bad)}{N} (last {REPORT_S} s)"))
        if "uptime_s" in rt:
            rows.append(("ESP running for", duration(rt["uptime_s"])))
        return rows

    @staticmethod
    def base_lines(d: dict) -> list[tuple[str, str]]:
        """(label, text) rows of a base."""
        text, col = base_words(d)
        rows = [("State", f"{B}{col}{text}{N}"), ("Set up for", f"{d['profile'].upper()} rover"), ("Satellites", f"{d['sv']}")]
        if d["acc_m"]:
            what = "so far" if d["state"] == "SURVEY" else "of its fixed position"
            rows.append(("Accuracy", f"{length(d['acc_m'])} {what}"))
        rows.append(("Corrections", f"{d['frames'] / REPORT_S:.0f} messages per second" if d["frames"]
                     else f"{R if d['state'] == 'READY' else Y}none sent{N}"))   # expected during set-up and survey
        if d["missing"]:
            rows.append(("Problem", f"{R if 'P' in d['missing'] or not d['frames'] else Y}no corrections for "
                                    f"{', '.join(MISSING[x] for x in d['missing'])} (receiver settings are OK, probably no such satellites received){N}"))
        if d["auto"]:
            rows.append(("Set up again", f"{Y}{d['auto']}x by itself since the last start, reason: {AUTO_WHY[d['auto_why']]}{N}"))
        return rows

    def lines(self, now: float) -> list[str]:
        """The complete view as text lines (with colour codes)."""
        out = [f"{B}{self.title}{N}   {time.strftime('%H:%M:%S')}   {D}running {duration(now - self.t0)}, Ctrl-C to stop{N}"]
        if not self.nodes:
            out += ["", "  Waiting for the nodes ..."]
        for sysid in sorted(self.nodes):
            n = self.nodes[sysid]
            is_base, is_robot = "BS" in n, any(k in n for k in ("RV", "RL", "RT"))
            if not (is_base or is_robot):
                continue
            seen = now - max(t for t, _ in n.values())
            out += ["", f"{B}{'BASE' if is_base else 'ROBOT'}  {self.name(sysid)} (id {sysid}){N}"]
            if seen > NO_CONTACT_S:
                out.append(f"  {R}{B}NO CONTACT for {duration(seen)}{N}  (values below are old)")
            out += [f"  {k:<15s}{v}" for k, v in (self.base_lines(n["BS"][1]) if is_base else self.robot_lines(n))]
        if self.links:
            out += ["", f"{B}RADIO LINKS{N}  (sender -> receiver)"]
            for (snd, rcv), (t, rssi, lost, exp) in sorted(self.links.items()):
                old = now - t > NO_CONTACT_S
                out.append("  " + link_line(self.name(snd), self.name(rcv), None if old else rssi, lost, exp))
        if self.network(now):
            out += ["", f"{B}RADIO CHANNEL{N}  (all nodes together)", *(f"  {k:<18s}{v}" for k, v in self.network_rows(now))]
        if self.extra:
            out += ["", *(f"  {k:<15s}{v}" for k, v in self.extra)]
        if self.events:
            out += ["", f"{B}EVENTS{N}", *(f"  {e}" for e in self.events)]
        return out

    def headlines(self) -> dict[int, str]:
        """One sentence per robot/base without changing numbers: print when it changes."""
        out = {}
        for sysid, n in self.nodes.items():
            if "BS" in n:
                out[sysid] = f"{self.name(sysid)}: {base_words(n['BS'][1])[0]}"
            elif "RV" in n and "RL" in n:
                rv = n["RV"][1]
                corr = self.corrections(n)[0].split(",")[0]
                if rv.get("pvt_age_s", 0) > OLD_PVT_S:
                    out[sysid] = f"{self.name(sysid)}: no new position from the receiver, corrections {corr}"
                    continue
                out[sysid] = f"{self.name(sysid)}: {FIX.get(rv.get('fix'), 'no receiver data')}, {RTK.get(rv.get('carr'), ('no RTK',))[0]}, corrections {corr}"
        return out


class Screen:
    """Redraws lines in place on a terminal; without a terminal prints a block every plain_s seconds."""

    def __init__(self, prompt: str = "", plain_s: float = 10.0):
        self.tty, self.prompt, self.plain_s = sys.stdout.isatty(), prompt, plain_s
        self.last_draw = -1e9
        if self.tty:
            sys.stdout.write("\033[?1049h\033[?7l\033[2J")     # alternate screen, no line wrap
            self.reset_prompt()

    def reset_prompt(self) -> None:
        """Clear the input line (row 1) and park the cursor there: typed text is not disturbed by redraws."""
        if self.tty and self.prompt:
            sys.stdout.write(f"\033[1;1H\033[2K{self.prompt}")
            sys.stdout.flush()

    def draw(self, lines: list[str], now: float) -> None:
        """Show lines (rate limited: 2 per second on a terminal)."""
        if now - self.last_draw < (0.5 if self.tty else self.plain_s):
            return
        self.last_draw = now
        if not self.tty:
            print("\n".join(ANSI_RE.sub("", x) for x in lines) + "\n", flush=True)
            return
        top = 3 if self.prompt else 1
        lines = lines[:max(1, shutil.get_terminal_size().lines - top)]
        body = "".join(f"\033[{top + i};1H\033[2K{x}{N}" for i, x in enumerate(lines))
        sys.stdout.write(f"\0337{body}\033[{top + len(lines)};1H\033[J\0338")
        sys.stdout.flush()

    def close(self, lines: list[str]) -> None:
        """Back to the normal terminal; the last view stays visible."""
        if self.tty:
            sys.stdout.write("\033[?7h\033[?1049l")
            print("\n".join(lines) + "\n", flush=True)
        else:
            print("\n".join(ANSI_RE.sub("", x) for x in lines) + "\n", flush=True)
