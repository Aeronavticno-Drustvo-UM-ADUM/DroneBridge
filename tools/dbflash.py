#!/usr/bin/env python3
"""Pick a profile and a board, then build and flash it, write its settings, or check it. Also shows all boards.

  python tools/dbflash.py                      menu: choose what to do, which profile, which port
  python tools/dbflash.py status               role, firmware and counters of every connected ESP32
  python tools/dbflash.py flash PROFILE PORT   flash firmware, keep the board's settings
  python tools/dbflash.py fresh PROFILE PORT   flash firmware and write the profile's settings (wipes old ones)
  python tools/dbflash.py config PROFILE PORT  write the profile's settings to a running board, then reboot it
  python tools/dbflash.py check PROFILE PORT   compare the board's settings with the profile

PROFILE is a name from profiles/ (e.g. air-c3-xiao-rtcm). PORT is the board's own USB port. All the work is done by
tools/dbctl.py inside the ESP-IDF environment (IDF_EXPORT, default ~/esp/v5.4.4/esp-idf/export.sh); builds go to
build/profiles/<profile>. Secrets come from the environment or from ~/.dronebridge-secrets.env
(DB_FIELD_LINK_SECRET=..., DB_DEVICE_ADMIN_PASSWORD=...); they are never printed.
"""
from __future__ import annotations

import getpass
import json
import os
import shlex
import stat
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / "profiles"
SECRETS_FILE = Path.home() / ".dronebridge-secrets.env"
SECRET_NAMES = {"DB_FIELD_LINK_SECRET": "ESP-NOW link key (the same on every unit)",
                "DB_DEVICE_ADMIN_PASSWORD": "Wi-Fi access point password (8 or more characters)"}
IDF_EXPORT = os.environ.get("IDF_EXPORT", str(Path.home() / "esp/v5.4.4/esp-idf/export.sh"))
IDF_PYTHON_PATH = "/opt/homebrew/opt/python@3.12/libexec/bin"
ESPRESSIF_VID = 0x303A
ROLES = {1: "Wi-Fi AP", 2: "Wi-Fi client", 3: "AP long range", 4: "AIR", 5: "GND", 6: "Bluetooth"}
PROTOS = {1: "MSP/LTM", 4: "MAVLink", 5: "transparent", 6: "RTCM in"}

sys.path.insert(0, str(Path(__file__).resolve().parent))


def load_profiles() -> list[dict]:
    """All profiles in profiles/, sorted by name."""
    found = []
    for path in sorted(PROFILES.glob("*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            print(f"  skipped {path.name}: {exc}")
            continue
        data["_path"] = path
        found.append(data)
    return found


def describe_profile(p: dict) -> str:
    """One line: chip, role and what each port does."""
    r, b = p.get("runtime", {}), p.get("build", {})
    parts = [p.get("target", "?").upper().replace("ESP32", "ESP32-"), ROLES.get(r.get("esp32_mode"), "?")]
    data = "USB" if b.get("data") == "usb" else f"UART TX{r.get('gpio_tx')}/RX{r.get('gpio_rx')}"
    parts.append(f"data {data} {PROTOS.get(r.get('proto'), '?')}")
    if r.get("rtcm_en"):
        parts.append(f"RTK in GPIO{r.get('rtcm_gpio_rx')}" if r.get("esp32_mode") == 5
                     else f"RTK out GPIO{r.get('rtcm_gpio_tx')}")
    parts.append({0: "no USB console", 1: "USB console", 2: "UART console"}.get(r.get("mgmt_mode", 0), ""))
    return " · ".join(x for x in parts if x)


def list_ports() -> list[dict]:
    """Serial ports, ESP32 USB ports first."""
    from serial.tools import list_ports as lp
    ports = []
    for p in lp.comports():
        if p.vid is None:       # Bluetooth headsets, debug console: not a USB serial port
            continue
        kind = "ESP32 USB" if p.vid == ESPRESSIF_VID else "USB-serial adapter"
        ports.append({"device": p.device, "kind": kind, "esp": p.vid == ESPRESSIF_VID})
    ports.sort(key=lambda p: (not p["esp"], p["device"]))
    return ports


def choose(title: str, items: list, label) -> int:
    """Print a numbered list and return the chosen index."""
    print(f"\n{title}")
    for i, item in enumerate(items, 1):
        print(f"  {i}) {label(item)}")
    while True:
        answer = input("number: ").strip()
        if answer.isdigit() and 1 <= int(answer) <= len(items):
            return int(answer) - 1
        print(f"  type 1 to {len(items)}")


def read_secrets_file() -> dict:
    """KEY=VALUE lines from ~/.dronebridge-secrets.env; refuses a file others can read."""
    if not SECRETS_FILE.exists():
        return {}
    if os.name != "nt" and SECRETS_FILE.stat().st_mode & 0o077:
        raise SystemExit(f"{SECRETS_FILE} can be read by others. Fix it with: chmod 600 {SECRETS_FILE}")
    values = {}
    for line in SECRETS_FILE.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            key, value = line.split("=", 1)
            values[key.strip()] = value.strip().strip("'\"")
    return values


def known_secrets() -> dict:
    """Secrets available without asking: from the environment, then from the secrets file."""
    stored = read_secrets_file()
    return {name: os.environ.get(name) or stored.get(name) for name in SECRET_NAMES
            if os.environ.get(name) or stored.get(name)}


def save_secrets(values: dict) -> None:
    """Add values to ~/.dronebridge-secrets.env, readable only by the owner."""
    merged = {**read_secrets_file(), **values}
    SECRETS_FILE.write_text("".join(f"{k}={shlex.quote(v)}\n" for k, v in merged.items()), encoding="utf-8")
    SECRETS_FILE.chmod(stat.S_IRUSR | stat.S_IWUSR)


def secrets_env() -> dict:
    """Environment with both secrets: from the environment, the secrets file, or typed in (hidden)."""
    env = dict(os.environ)
    env.update(known_secrets())
    typed = {}
    for name, meaning in SECRET_NAMES.items():
        if env.get(name):
            continue
        print(f"{meaning} is needed. Typing and pasting work, but nothing is shown. Ctrl-C cancels.")
        value = ""
        while not value:
            value = getpass.getpass(f"{name}: ").strip()
        env[name] = typed[name] = value
    if typed and input(f"Save to {SECRETS_FILE} (only you can read it)? [y/N] ").strip().lower() in ("y", "yes"):
        save_secrets(typed)
        print(f"saved {SECRETS_FILE}")
    return env


def dbctl_script(commands: list[list[str]]) -> str:
    """A shell script that loads ESP-IDF and runs dbctl commands one after another, stopping at the first failure."""
    if not Path(IDF_EXPORT).exists():
        raise SystemExit(f"ESP-IDF not found at {IDF_EXPORT}. Set IDF_EXPORT to your esp-idf/export.sh")
    lines = [f'export PATH="{IDF_PYTHON_PATH}:$PATH"',
             f'. {shlex.quote(IDF_EXPORT)} >/dev/null 2>&1 || {{ echo "Could not load ESP-IDF (export.sh)"; exit 90; }}',
             f"cd {shlex.quote(str(ROOT))}"]
    for args in commands:
        shown = " ".join(shlex.quote(a) for a in args)
        lines.append(f'echo; echo "$ dbctl {shown}"; python tools/dbctl.py {shown} || exit $?')
    return "\n".join(lines)


SHELL = "/bin/zsh" if Path("/bin/zsh").exists() else "/bin/bash"


def steps(action: str, profile: dict, port: str) -> list[list[str]]:
    """The dbctl commands for one action."""
    path, out = str(profile["_path"].relative_to(ROOT)), output_dir(profile)
    if action == "flash":
        return [["validate", path], ["build", path, "--output", out], ["flash", path, "--output", out, "--port", port]]
    if action == "fresh":
        return [["validate", path], ["build", path, "--output", out],
                ["flash", path, "--output", out, "--port", port, "--factory-provision-nvs"]]
    if action == "config":
        return [["validate", path], ["config", path, "--port", port, "--reboot"]]
    raise SystemExit(f"unknown action {action}")


NEEDS_SECRETS = {"fresh", "config"}


def compare_settings(profile: dict, port: str, usb=None) -> list[tuple]:
    """Differences between a running board's settings and the profile: (name, profile value, board value).

    Uses the board's management console. Secrets are never compared or shown.
    """
    import dbconsole
    own = usb is None
    usb = usb or dbconsole.UsbConsole(port)
    try:
        hello = usb.ask("hello")
        config = usb.ask("config_get").get("config", {})
    finally:
        if own:
            usb.close()
    diffs = []
    if hello.get("target") != profile.get("target"):
        diffs.append(("chip", profile.get("target"), hello.get("target")))
    for key, wanted in sorted(profile.get("runtime", {}).items()):
        if config.get(key) != wanted:
            diffs.append((key, wanted, config.get(key, "(missing)")))
    return diffs


def run_steps(commands: list[list[str]], env: dict | None = None) -> int:
    """Run dbctl commands in the ESP-IDF environment with the output shown live."""
    return subprocess.run([SHELL, "-c", dbctl_script(commands)], env=env or dict(os.environ)).returncode


def output_dir(profile: dict) -> str:
    """Build folder of a profile."""
    return f"build/profiles/{profile['name']}"     # relative: the script runs in the repo root


def run_action(action: str, profile: dict, port: str) -> int:
    """Build/flash/config one board with one profile, or compare its settings with the profile."""
    if action == "check":
        diffs = compare_settings(profile, port)
        if not diffs:
            print(f"{port} matches {profile['_path'].stem} (secrets not compared).")
            return 0
        print(f"{'setting':<18} {'profile':>12} {'board':>12}")
        for key, wanted, actual in diffs:
            print(f"{key:<18} {str(wanted):>12} {str(actual):>12}")
        return 1
    if action in ("flash", "fresh"):
        print("Builds only rebuild changed files; the first build of a profile takes a few minutes.")
    code = run_steps(steps(action, profile, port), secrets_env() if action in NEEDS_SECRETS else None)
    if code == 0 and action in ("flash", "fresh"):
        print("\nDone. The board restarts with the new firmware" +
              (" and the profile's settings." if action == "fresh" else "; its settings were kept."))
    return code


def board_status(port: str, usb=None) -> dict:
    """Who a board is and its main counters, through its management console. Never raises."""
    import dbconsole
    info = {"port": port}
    own = usb is None
    try:
        usb = usb or dbconsole.UsbConsole(port)
    except Exception as exc:        # busy port, permission, unplugged
        return {**info, "error": f"cannot open: {exc}"}
    try:
        try:
            hello = usb.ask("hello")
        except dbconsole.ConsoleError:
            return {**info, "error": "no management console (management off, or the USB port carries data)"}
        s = usb.ask("status", attempts=2, timeout=3.0)
        st = s.get("stages", {})
        count = lambda k: st.get(k, {}).get("count", 0)
        info.update({
            "chip": hello.get("target", "?").upper(), "firmware": f"{hello.get('firmware')} b{hello.get('build')}",
            "role": ROLES.get(s.get("radio_mode"), s.get("radio_mode")), "channel": s.get("channel"),
            "rtk": ("in on UART0" if s.get("rtcm_input_active") else
                    "out on UART0" if s.get("rtcm_uart_active") else "none"),
            "uptime_s": int(s.get("uptime_ms", 0) / 1000), "rtcm_valid": count("rtcm_valid"),
            "radio_sent": count("radio_submitted"), "radio_failed": count("radio_tx_callback_fail"),
            "radio_dropped": count("radio_queue_drop"), "received": count("radio_rx_accepted"),
            "rtk_out": count("rtcm_output")})
        return info
    except Exception as exc:
        return {**info, "error": str(exc)}
    finally:
        if own:
            usb.close()


def status_all() -> int:
    """Print role, firmware and the main counters of every connected ESP32."""
    ports = [p for p in list_ports() if p["esp"]]
    if not ports:
        print("No ESP32 USB port found.")
        return 1
    print("Note: on macOS, opening an ESP32's USB port can restart the board.\n")
    for p in ports:
        b = board_status(p["device"])
        print(b["port"])
        if "error" in b:
            print(f"  {b['error']}\n")
            continue
        up = b["uptime_s"]
        print(f"  {b['chip']}  firmware {b['firmware']}  {b['role']}  channel {b['channel']}  RTK {b['rtk']}"
              f"  up {up // 60}:{up % 60:02d}")
        print(f"  RTCM valid {b['rtcm_valid']}  radio sent {b['radio_sent']}  failed {b['radio_failed']}"
              f"  dropped {b['radio_dropped']}  received {b['received']}  RTK out {b['rtk_out']}\n")
    return 0


def find_profile(name: str) -> dict:
    """A profile by file name (with or without .json)."""
    for p in load_profiles():
        if p["_path"].stem == name.removesuffix(".json") or p.get("name") == name:
            return p
    raise SystemExit(f"no profile '{name}' in {PROFILES}")


def menu() -> int:
    """Interactive: choose an action, a profile and a port."""
    actions = [("flash", "Flash firmware, keep the board's settings"),
               ("fresh", "Flash firmware and write the profile's settings (role change, first setup)"),
               ("config", "Write the profile's settings to a running board (needs USB console), then reboot"),
               ("check", "Compare a board's settings with a profile (needs USB console)"),
               ("status", "Status of all connected boards")]
    a = choose("What do you want to do?", actions, lambda x: x[1])
    action = actions[a][0]
    if action == "status":
        return status_all()
    profiles = load_profiles()
    profile = profiles[choose("Which profile?", profiles, lambda p: f"{p['_path'].stem:<28} {describe_profile(p)}")]
    ports = list_ports()
    if not ports:
        print("No serial port found. Plug in the board's USB.")
        return 1
    port = ports[choose("Which board (its own USB port)?", ports,
                        lambda p: f"{p['device']:<32} {p['kind']}")]["device"]
    verb = {"flash": "Flash firmware (keep settings)", "fresh": "Flash firmware AND replace all settings",
            "config": "Replace the settings", "check": "Compare settings"}[action]
    print(f"\n{verb}\n  profile {profile['_path'].stem}: {describe_profile(profile)}\n  board   {port}")
    if action != "check" and input("Continue? [y/N] ").strip().lower() not in ("y", "yes"):
        print("Nothing changed.")
        return 0
    return run_action(action, profile, port)


def main(argv: list[str]) -> int:
    """Menu without arguments, otherwise one command."""
    try:
        if not argv:
            return menu()
        if argv[0] == "status":
            return status_all()
        if argv[0] in ("flash", "fresh", "config", "check") and len(argv) == 3:
            return run_action(argv[0], find_profile(argv[1]), argv[2])
        print(__doc__)
        return 2
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
