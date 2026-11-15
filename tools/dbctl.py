#!/usr/bin/env python3
"""Validate, build, provision and manage DroneBridge devices from versioned profiles.

The only runtime dependency is pyserial, and only serial commands need it. Builds,
NVS generation and flashing use the active ESP-IDF 5.4.4 Python environment.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
PREFIX = b"DBCTL "
SECRET_KEYS = frozenset({"wifi_pass", "espnow_secret"})
TARGETS = {"esp32": (39, set(range(6, 12)), None),
           "esp32s2": (46, set(range(22, 26)) | set(range(26, 33)), (19, 20)),
           "esp32s3": (48, {22, 23, 24, 25} | set(range(26, 38)), (19, 20)),
           "esp32c3": (21, set(range(12, 18)), (18, 19)),
           "esp32c6": (30, set(range(24, 31)), (12, 13))}
# These names and wire types match main/db_parameters.c; unknown keys fail closed.
PARAMS = {
    "ssid": ("string", 1, 31), "wifi_pass": ("string", 8, 63),
    "espnow_secret": ("string", 43, 43), "wifi_hostname": ("string", 1, 31),
    "ap_ip": ("string", 7, 15), "ip_sta": ("string", 0, 15),
    "ip_sta_gw": ("string", 0, 15), "ip_sta_netmsk": ("string", 0, 15),
    "udp_client_ip": ("string", 0, 15),
    "esp32_mode": ("u8", 1, 6), "wifi_chan": ("u8", 1, 13),
    "wifi_en_gn": ("u8", 0, 1), "ant_use_ext": ("u8", 0, 1),
    "baud": ("i32", 1200, 5000000), "gpio_tx": ("u8", 0, 48),
    "gpio_rx": ("u8", 0, 48), "gpio_rts": ("u8", 0, 48),
    "gpio_cts": ("u8", 0, 48), "rts_thresh": ("u8", 0, 127),
    "proto": ("u8", 1, 6), "trans_pack_size": ("u16", 16, 1023),
    "serial_timeout": ("u16", 1, 65535), "ltm_per_packet": ("u8", 1, 5),
    "radio_dis_onarm": ("u8", 0, 1), "udp_client_port": ("u16", 0, 65535),
    "rep_rssi_dbm": ("u8", 0, 1), "espnow_air2air": ("u8", 0, 1),
    "espnow_v2": ("u8", 0, 1), "rtcm_en": ("u8", 0, 1),
    "rtcm_gpio_tx": ("u8", 0, 48), "rtcm_baud": ("i32", 1200, 5000000), "rtcm_gpio_rx": ("u8", 0, 48),
    "mgmt_mode": ("u8", 0, 2), "mgmt_uart": ("u8", 0, 2),
    "mgmt_gpio_rx": ("u8", 0, 48), "mgmt_gpio_tx": ("u8", 0, 48),
    "mgmt_baud": ("i32", 1200, 5000000),
    "espnow_phy": ("u8", 0, 2), "monitor_rx_all": ("u8", 0, 1),
}


class ToolError(Exception):
    """Represent an actionable error whose message contains no secret value."""


def require(condition: bool, message: str) -> None:
    """Raise a safe validation error when a required condition is false."""
    if not condition:
        raise ToolError(message)


def redact(value: Any) -> Any:
    """Recursively replace secret fields, including secrets in firmware replies."""
    if isinstance(value, dict):
        return {k: "[redacted]" if k in SECRET_KEYS or "secret" in k.lower() or "password" in k.lower()
                else redact(v) for k, v in value.items()}
    if isinstance(value, list):
        return [redact(item) for item in value]
    return value


def read_profile(path: Path) -> dict:
    """Load a bounded JSON profile and validate its non-secret contents."""
    require(path.stat().st_size <= 65536, "Profile is too large")
    try:
        profile = json.loads(path.read_text(encoding="utf-8"))
    except (ValueError, UnicodeError) as exc:
        raise ToolError("Profile is not valid UTF-8 JSON") from exc
    validate_profile(profile)
    return profile


def validate_value(key: str, value: Any) -> None:
    """Validate one supported runtime parameter without disclosing its value."""
    require(key in PARAMS, f"Unsupported runtime parameter: {key}")
    kind, low, high = PARAMS[key]
    if kind == "string":
        require(isinstance(value, str) and "\x00" not in value and "\n" not in value and "\r" not in value,
                f"{key}: expected a single-line string")
        require(low <= len(value.encode("utf-8")) <= high, f"{key}: invalid string length")
        if key == "espnow_secret":
            require(bool(re.fullmatch(r"[A-Za-z0-9_-]{43}", value)), "espnow_secret: expected 43 Base64URL characters")
        if key in {"ap_ip", "ip_sta", "ip_sta_gw", "ip_sta_netmsk", "udp_client_ip"} and value:
            try:
                ipaddress.IPv4Address(value)
            except ipaddress.AddressValueError as exc:
                raise ToolError(f"{key}: invalid IPv4 address") from exc
    else:
        require(type(value) is int and low <= value <= high, f"{key}: integer outside supported range")
        if key == "proto":
            require(value in {1, 4, 5, 6}, "proto: only 1, 4, 5 and 6 are implemented")


def validate_profile(profile: dict) -> None:
    """Reject incompatible targets, unsupported features, unsafe pins and inline secrets."""
    require(isinstance(profile, dict), "Profile must be an object")
    require(set(profile) <= {"version", "name", "target", "role", "link_group", "build", "runtime", "secrets", "identity", "notes"},
            "Unsupported top-level profile field")
    require(type(profile.get("version")) is int and profile["version"] == 1, "Only profile version 1 is supported")
    require(isinstance(profile.get("name"), str) and bool(re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,63}", profile["name"])), "Invalid profile name")
    target = profile.get("target")
    require(isinstance(target, str) and target in TARGETS, "Unsupported target (ESP32-C5 and IDF >=5.5 are not supported)")
    require(isinstance(profile.get("role"), str) and profile["role"] in {"base", "air", "monitor"}, "Invalid role")
    require(isinstance(profile.get("link_group"), str) and bool(profile["link_group"]), "A link_group is required")
    build = profile.get("build", {})
    require(isinstance(build, dict) and set(build) <= {"data", "console", "console_pins", "rtcm_uart", "board", "phy"},
            "Unsupported build field")
    require(isinstance(build.get("data"), str) and build["data"] in {"uart", "usb"}, "build.data must be uart or usb")
    require(isinstance(build.get("console"), str) and build["console"] in {"usb", "uart", "none"}, "Invalid console transport")
    # The managed espressif/esp-now component always compiles its debug console, which only supports UART or USB.
    require(build["console"] != "none", "build.console none does not compile with the esp-now component; use uart or usb")
    require(type(build.get("rtcm_uart")) is bool, "build.rtcm_uart must be boolean")
    require(isinstance(build.get("board", "generic"), str) and build.get("board", "generic") in {"generic", "official"}, "Unknown board type")
    require(isinstance(build.get("phy", "firmware_default"), str) and build.get("phy", "firmware_default") in {"firmware_default", "lr250k", "lr500k"}, "Unsupported PHY rate")
    require(not (build["data"] == "usb" and build["console"] == "usb"), "USB data and USB management cannot share the port")
    require(not (target in {"esp32", "esp32s2"} and (build["data"] == "usb" or build["console"] == "usb")),
            "This management/data interface requires native USB Serial/JTAG")
    require(not build["rtcm_uart"] or (build["data"] == "uart" and build["console"] == "usb"),
            "RTCM UART0 requires UART data and a USB console")
    require(build.get("board", "generic") != "official" or target in {"esp32c3", "esp32c6"}, "Official board only supports C3/C6")
    runtime = profile.get("runtime", {})
    secrets = profile.get("secrets", {})
    require(isinstance(runtime, dict) and isinstance(secrets, dict), "runtime and secrets must be objects")
    require(not SECRET_KEYS.intersection(runtime), "Secrets must use environment or file references")
    require(set(secrets) <= SECRET_KEYS and "espnow_secret" in secrets, "An explicit espnow_secret reference is required")
    for key, value in runtime.items():
        validate_value(key, value)
    for key, reference in secrets.items():
        require(isinstance(reference, dict) and len(reference) == 1 and set(reference) <= {"env", "file"},
                f"{key}: use exactly one env or file reference")
        require(isinstance(next(iter(reference.values())), str) and bool(next(iter(reference.values()))), f"{key}: empty secret reference")
    required = {"esp32_mode", "wifi_chan", "proto", "espnow_v2", "espnow_air2air", "rtcm_en", "baud", "gpio_tx", "gpio_rx", "gpio_rts", "gpio_cts"}
    require(required <= set(runtime), "Missing required radio/serial runtime parameters")
    require(runtime["esp32_mode"] == (4 if profile["role"] == "air" else 5), "Role and esp32_mode disagree")
    require(runtime["espnow_v2"] == 1, "Profiles require ESP-NOW v2 transport")
    phy = {"firmware_default": 0, "lr250k": 1, "lr500k": 2}[build.get("phy", "firmware_default")]
    require(runtime.get("espnow_phy", 0) == phy, "Requested PHY and runtime espnow_phy disagree")
    require(not runtime.get("monitor_rx_all", 0) or profile["role"] == "monitor",
            "monitor_rx_all is only for monitor profiles")
    require(not runtime["rtcm_en"] or build["rtcm_uart"], "rtcm_en requires RTCM UART build support")
    require(profile["role"] != "base" or runtime["proto"] == 6 or
            (runtime["proto"] == 4 and runtime["rtcm_en"] == 1 and build["data"] == "uart"),
            "Base requires raw RTCM protocol 6 or dual-UART MAVLink with RTCM input")
    require(profile["role"] != "air" or runtime["proto"] == 4, "Air telemetry requires MAVLink protocol 4")
    maximum, reserved, usb = TARGETS[target]
    reserved = set(reserved)
    if target == "esp32c6" and build.get("board") == "official":
        reserved.update({13, 14})  # Antenna switch enable/select pins.
    used = {}
    pins = ["gpio_tx", "gpio_rx"] if build["data"] == "uart" else []
    if runtime["gpio_rts"] != runtime["gpio_cts"]:
        pins += ["gpio_rts", "gpio_cts"]
    if runtime["rtcm_en"]:
        require("rtcm_gpio_tx" in runtime and "rtcm_baud" in runtime, "RTCM output requires pin and baud")
        if profile["role"] == "base":
            require("rtcm_gpio_rx" in runtime, "Base RTCM UART requires RX pin")
            pins.append("rtcm_gpio_rx")
        else:
            pins.append("rtcm_gpio_tx")
    mode = runtime.get("mgmt_mode", 0)
    require(mode != 1 or build["data"] != "usb", "USB management conflicts with USB data")
    shared_console = False
    if mode == 2:
        require({"mgmt_uart", "mgmt_gpio_rx", "mgmt_gpio_tx", "mgmt_baud"} <= set(runtime),
                "UART management requires UART number, pins and baud")
        uart = runtime["mgmt_uart"]
        require(uart <= (2 if target in {"esp32", "esp32s3"} else 1), "Management UART is unavailable on target")
        require(not (uart == 1 and build["data"] == "uart"), "Management UART conflicts with data UART1")
        require(not (uart == 0 and runtime["rtcm_en"]), "Management UART0 conflicts with RTCM or console")
        if uart == 0 and build["console"] == "uart":
            tx, rx = {"esp32": (1, 3), "esp32s2": (43, 44), "esp32s3": (43, 44),
                      "esp32c3": (21, 20), "esp32c6": (16, 17)}[target]
            require(runtime["mgmt_gpio_tx"] == tx and runtime["mgmt_gpio_rx"] == rx and runtime["mgmt_baud"] == 115200,
                    "Shared UART console management must match console pins and 115200 baud")
            shared_console = True
        pins += ["mgmt_gpio_rx", "mgmt_gpio_tx"]
    if "console_pins" in build:
        # Moves the UART0 console (logs, esp-now debug console) away from the default pins, e.g. so a classic ESP32
        # can carry MAVLink data on GPIO1/3, the pins wired to its USB-UART bridge.
        custom = build["console_pins"]
        require(build["console"] == "uart" and not shared_console, "console_pins requires a UART console without UART0 management")
        require(isinstance(custom, list) and len(custom) == 2 and all(type(p) is int for p in custom) and custom[0] != custom[1],
                "console_pins must be [tx, rx] with two different GPIO numbers")
        for name, pin in zip(("console TX", "console RX"), custom):
            require(0 <= pin <= maximum and pin not in reserved, f"{name}: unavailable/reserved GPIO on {target}")
            require(not (usb and pin in usb), f"{name}: conflicts with USB pins")
        require(not (target == "esp32" and custom[0] >= 34), "console TX: input-only GPIO")
    if build["console"] == "uart" and not shared_console:
        console_pins = set(build["console_pins"]) if "console_pins" in build else \
            {"esp32": {1, 3}, "esp32s2": {43, 44}, "esp32s3": {43, 44}, "esp32c3": {20, 21}, "esp32c6": {16, 17}}[target]
        for pin in console_pins:
            used[pin] = "UART console"
    for key in pins:
        pin = runtime[key]
        require(pin <= maximum and pin not in reserved, f"{key}: unavailable/reserved GPIO on {target}")
        require(not (usb and pin in usb and (build["console"] == "usb" or build["data"] == "usb")), f"{key}: conflicts with USB pins")
        require(not (target == "esp32" and key not in {"gpio_rx", "mgmt_gpio_rx", "rtcm_gpio_rx", "gpio_cts"} and pin >= 34), f"{key}: input-only GPIO")
        require(pin not in used, f"{key}: GPIO conflicts with {used.get(pin, 'another signal')}")
        used[pin] = key
    identity = profile.get("identity", {})
    require(isinstance(identity, dict) and set(identity) <= {"rover_sysid", "plane_sysid"}, "Unsupported identity field")
    for key, value in identity.items():
        require(type(value) is int and 1 <= value <= 255, f"{key}: expected system ID 1..255")


def resolve_runtime(profile: dict, profile_path: Path) -> dict:
    """Resolve referenced secrets only for provisioning and in-memory serial writes."""
    runtime = dict(profile["runtime"])
    for key, reference in profile["secrets"].items():
        if "env" in reference:
            require(reference["env"] in os.environ, f"Missing environment reference for {key}")
            value = os.environ[reference["env"]]
        else:
            path = (profile_path.parent / reference["file"]).resolve()
            require(path.stat().st_size <= 4096, f"{key}: secret file is too large")
            require(os.name == "nt" or path.stat().st_mode & 0o077 == 0, f"{key}: secret file must have mode 600 or stricter")
            value = path.read_text(encoding="utf-8").rstrip("\r\n")
        validate_value(key, value)
        runtime[key] = value
    return runtime


def private_directory(path: Path) -> None:
    """Create an owner-only output directory containing potentially sensitive artifacts."""
    path.mkdir(parents=True, exist_ok=True, mode=0o700)
    path.chmod(0o700)


def private_write(path: Path, content: str) -> None:
    """Write a private file without temporarily creating world-readable secret data."""
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | getattr(os, "O_NOFOLLOW", 0), 0o600)
    with os.fdopen(descriptor, "w", encoding="utf-8", newline="") as stream:
        stream.write(content)
    path.chmod(0o600)


def sdkconfig_defaults(profile: dict) -> str:
    """Render deterministic transport choices for an isolated IDF build directory."""
    build = profile["build"]
    custom_console = "console_pins" in build
    symbols = {"DB_GENERIC_BOARD": build.get("board", "generic") == "generic",
               "DB_OFFICIAL_BOARD_1_X": build.get("board") == "official" and profile["target"] == "esp32c3",
               "DB_OFFICIAL_BOARD_1_X_C6": build.get("board") == "official" and profile["target"] == "esp32c6",
               "DB_SERIAL_OPTION_UART": build["data"] == "uart", "DB_SERIAL_OPTION_JTAG": build["data"] == "usb",
               "DB_RTCM_UART": build["rtcm_uart"], "ESP_CONSOLE_USB_SERIAL_JTAG": build["console"] == "usb",
               "ESP_CONSOLE_UART_DEFAULT": build["console"] == "uart" and not custom_console,
               "ESP_CONSOLE_UART_CUSTOM": custom_console, "ESP_CONSOLE_UART_CUSTOM_NUM_0": custom_console,
               "ESP_CONSOLE_NONE": build["console"] == "none"}
    if TARGETS[profile["target"]][2] is not None:
        # Only chips with USB Serial/JTAG have a secondary console option (the classic ESP32 has none).
        symbols["ESP_CONSOLE_SECONDARY_NONE"] = True
    text = '# Generated by tools/dbctl.py; no runtime secrets.\nCONFIG_IDF_TARGET="' + profile["target"] + '"\n' + "".join(
        f"CONFIG_{name}=y\n" if value else f"# CONFIG_{name} is not set\n" for name, value in symbols.items())
    if custom_console:
        text += f"CONFIG_ESP_CONSOLE_UART_TX_GPIO={build['console_pins'][0]}\nCONFIG_ESP_CONSOLE_UART_RX_GPIO={build['console_pins'][1]}\n"
    return text


def idf_path() -> Path:
    """Require the exact supported IDF release from the active environment."""
    path = Path(os.environ.get("IDF_PATH", ""))
    require(bool(os.environ.get("IDF_PATH")) and (path / "tools/idf.py").is_file(), "Activate ESP-IDF 5.4.4 before this command")
    version = run([sys.executable, str(path / "tools/idf.py"), "--version"], capture=True)
    require(bool(re.search(r"\bv5\.4\.4(?:\s|$|-)" , version)), "This tool requires exactly ESP-IDF 5.4.4")
    return path


def run(command: list[str], *, capture: bool = False, cwd: Path = ROOT) -> str:
    """Execute an argument-vector command and suppress subprocess data on failures."""
    result = subprocess.run(command, cwd=cwd, text=True, stdout=subprocess.PIPE if capture else None,
                            stderr=subprocess.STDOUT if capture else None, check=False)
    require(result.returncode == 0, f"Command failed: {Path(command[0]).name} (exit {result.returncode})")
    return result.stdout or ""


def prepare(profile: dict, source: Path, output: Path, *, nvs: bool) -> None:
    """Write isolated build defaults and optionally private factory NVS artifacts."""
    private_directory(output)
    private_write(output / "sdkconfig.profile.defaults", sdkconfig_defaults(profile))
    private_write(output / "profile.redacted.json", json.dumps(redact(profile), indent=2) + "\n")
    if nvs:
        runtime = resolve_runtime(profile, source)
        import io
        stream = io.StringIO(newline="")
        writer = csv.writer(stream)
        writer.writerow(["key", "type", "encoding", "value"])
        writer.writerow(["settings", "namespace", "", ""])
        for key, value in sorted(runtime.items()):
            writer.writerow([key, "data", PARAMS[key][0], value])
        private_write(output / "nvs.csv", stream.getvalue())
        generator = idf_path() / "components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py"
        run([sys.executable, str(generator), "generate", str(output / "nvs.csv"), str(output / "nvs.bin"), "0x6000"], capture=True)
        (output / "nvs.bin").chmod(0o600)


def build_identity(profile: dict) -> dict:
    """Identify build-time choices separately from runtime settings and secrets."""
    return {"target": profile["target"], "build": profile["build"]}


def build_profile(profile: dict, source: Path, output: Path) -> None:
    """Build a target-isolated firmware image without touching the project's sdkconfig."""
    idf = idf_path()
    prepare(profile, source, output, nvs=False)
    config = output / "sdkconfig"
    manifest_path = output / "build.manifest.json"
    if manifest_path.is_file():
        previous = json.loads(manifest_path.read_text(encoding="utf-8"))
        require(previous.get("identity") == build_identity(profile),
                "Build choices changed; choose a fresh --output directory")
    if manifest_path.exists():
        manifest_path.unlink()  # A failed rebuild must never leave a trusted old manifest.
    defaults = str(ROOT / "sdkconfig.defaults") + ";" + str(output / "sdkconfig.profile.defaults")
    command = [sys.executable, str(idf / "tools/idf.py"), "-B", str(output / "firmware"),
               "-D", f"SDKCONFIG={config}", "-D", f"SDKCONFIG_DEFAULTS={defaults}",
               "-D", f"IDF_TARGET={profile['target']}", "build"]
    run(command)
    actual = config.read_text(encoding="utf-8")
    require(f'CONFIG_IDF_TARGET="{profile["target"]}"' in actual, "Built target does not match profile")
    for line in sdkconfig_defaults(profile).splitlines():
        if line.startswith("CONFIG_"):
            require(line in actual.splitlines(), f"Build did not honor requested configuration: {line.split('=')[0]}")
    arguments = json.loads((output / "firmware/flasher_args.json").read_text(encoding="utf-8"))
    hashes = {}
    for relative in arguments["flash_files"].values():
        artifact = (output / "firmware" / relative).resolve()
        require(artifact.is_relative_to((output / "firmware").resolve()), "Unsafe build artifact path")
        hashes[relative] = hashlib.sha256(artifact.read_bytes()).hexdigest()
    private_write(manifest_path, json.dumps({"identity": build_identity(profile), "sha256": hashes}, indent=2) + "\n")


class SerialClient:
    """Exchange bounded, correlated JSON commands on a USB console mixed with logs."""

    def __init__(self, port: Any, timeout: float = 5.0):
        """Use an already-open pyserial-compatible port without resetting the device."""
        self.port = port
        self.timeout = timeout
        self.sequence = 0
        self.buffer = bytearray()

    def request(self, command: str, params: dict | None = None) -> dict:
        """Send one command and return its matching successful reply, ignoring logs."""
        self.sequence += 1
        request = {"id": self.sequence, "cmd": command}
        if params is not None:
            request["params"] = params
        packet = PREFIX + json.dumps(request, separators=(",", ":")).encode("utf-8") + b"\n"
        require(len(packet) <= 2048, "Management request is too large for the firmware line buffer")
        require(self.port.write(packet) == len(packet), "Incomplete serial write")
        self.port.flush()
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            chunk = self.port.read(512)
            if not chunk:
                continue
            self.buffer.extend(chunk)
            require(len(self.buffer) <= 32768, "Management receive buffer exceeded limit")
            while b"\n" in self.buffer:
                line, _, rest = self.buffer.partition(b"\n")
                self.buffer = bytearray(rest)
                # A preceding boot/log message may lack a newline; scan for the marker.
                marker = line.find(PREFIX)
                if marker < 0:
                    continue
                try:
                    reply = json.loads(line[marker + len(PREFIX):])
                except (ValueError, UnicodeError):
                    continue
                if not isinstance(reply, dict) or reply.get("id") != self.sequence:
                    continue
                require(reply.get("ok") is True, "Device rejected management command (details redacted)")
                return reply
        raise ToolError("Management response timed out; verify USB console build and close other serial programs")


def open_serial(port: str, baud: int) -> Any:
    """Open management USB without asserting DTR/RTS and resetting the ESP32."""
    try:
        import serial
    except ImportError as exc:
        raise ToolError("Install pyserial in the active Python environment for serial management") from exc
    connection = serial.Serial(port=None, baudrate=baud, timeout=0.1, write_timeout=3)
    connection.dtr = False
    connection.rts = False
    connection.port = port
    connection.open()
    return connection


def manage(profile: dict, source: Path, port: str, baud: int, command: str, reboot: bool) -> dict:
    """Read or update supported runtime settings while preserving unrelated NVS data."""
    require(profile["runtime"].get("mgmt_mode", 0) != 0, "Management is OFF in this profile; use an enabled management build/config")
    with open_serial(port, baud) as connection:
        client = SerialClient(connection)
        hello = client.request("hello")
        require(hello.get("target") == profile["target"], "Connected chip does not match profile target")
        if command == "status":
            return redact(client.request("status"))
        if command == "readback":
            return redact(client.request("config_get"))
        runtime = resolve_runtime(profile, source)
        client.request("config_set", runtime)
        client.request("config_save")
        reply = client.request("config_get")
        config = reply.get("config", {})
        require(isinstance(config, dict), "Device did not return readable configuration")
        for key, value in runtime.items():
            if key not in SECRET_KEYS:
                require(config.get(key) == value, f"Readback mismatch: {key}")
        if reboot:
            client.request("reboot")
        return {"ok": True, "saved": True, "readback_verified": True, "reboot_requested": reboot,
                "secrets": "written; deliberately excluded from readback"}


def trace_profile(profile: dict, port: str, baud: int, duration: float, interval: float) -> dict:
    """Print bounded periodic stage snapshots from the independent management endpoint."""
    require(profile["runtime"].get("mgmt_mode", 0) != 0, "Management is OFF in this profile")
    require(0.1 <= duration <= 3600 and 0.1 <= interval <= 10, "Invalid trace duration or interval")
    count = 0
    with open_serial(port, baud) as connection:
        client = SerialClient(connection)
        require(client.request("hello").get("target") == profile["target"], "Connected chip does not match profile target")
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            snapshot = redact(client.request("status"))
            print(json.dumps({"host_time": time.time(), "status": snapshot}, separators=(",", ":")), flush=True)
            count += 1
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(interval, remaining))
    return {"ok": True, "snapshots": count}


def partition_entries(data: bytes) -> list[tuple]:
    """Parse and validate ESP-IDF binary partition entries, including optional MD5."""
    entries = []
    position = 0
    while position + 32 <= len(data):
        record = data[position:position + 32]
        if record == b"\xff" * 32:
            break
        if record[:2] == b"\xeb\xeb":
            require(record[16:] == hashlib.md5(data[:position]).digest(), "Partition table MD5 mismatch")
            break
        require(record[:2] == b"\xaa\x50", "Existing partition table is invalid")
        _, kind, subtype, offset, size, name, flags = struct.unpack("<HBBII16sI", record)
        require(size > 0 and offset >= 0x9000, "Unsafe partition layout")
        entries.append((kind, subtype, offset, size, name.rstrip(b"\0").decode("ascii"), flags))
        position += 32
    require(bool(entries), "No valid partition table found")
    ordered = sorted(entries, key=lambda entry: entry[2])
    for first, second in zip(ordered, ordered[1:]):
        require(first[2] + first[3] <= second[2], "Partition table overlaps")
    return entries


def chip_family(esptool_output: str) -> str | None:
    """Return the chip family from esptool's "Chip is ..." line, ignoring package suffixes.

    Variants report extra letters, e.g. "ESP32-C6FH4" (embedded flash) or "ESP32-D0WD-V3" (classic ESP32),
    so only the known family names are matched: ESP32-S2/S3/C3/C6, otherwise plain ESP32.
    """
    detected = re.search(r"Chip is (ESP32(?:-(?:S2|S3|C3|C6))?)", esptool_output)
    return detected.group(1) if detected else None


def flash_profile(profile: dict, source: Path, output: Path, port: str, factory_nvs: bool) -> dict:
    """Back up all flash, check chip/layout, then flash without a whole-chip erase.

    Factory NVS replacement is opt-in and replaces every namespace in the NVS
    partition. Normal firmware flashes preserve it; use config for updates.
    """
    idf_path()
    firmware = output / "firmware"
    args_path = firmware / "flasher_args.json"
    require(args_path.is_file(), "Build this profile before flashing")
    arguments = json.loads(args_path.read_text(encoding="utf-8"))
    manifest_path = output / "build.manifest.json"
    require(manifest_path.is_file(), "Missing verified build manifest; build this profile before flashing")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    require(manifest.get("identity") == build_identity(profile), "Selected profile differs from verified build choices")
    hashes = manifest.get("sha256", {})
    require(set(hashes) == set(arguments.get("flash_files", {}).values()), "Build artifact manifest differs from flash files")
    for relative, digest in hashes.items():
        artifact = (firmware / relative).resolve()
        require(artifact.is_relative_to(firmware.resolve()) and artifact.is_file(), "Unsafe flash artifact path")
        require(hashlib.sha256(artifact.read_bytes()).hexdigest() == digest, "Firmware artifact changed after build")
    require(arguments.get("extra_esptool_args", {}).get("chip") == profile["target"], "Build target does not match profile")
    esptool = [sys.executable, "-m", "esptool", "--chip", "auto", "--port", port]
    chip = run(esptool + ["chip_id"], capture=True)
    chip_names = {"esp32": "ESP32", "esp32s2": "ESP32-S2", "esp32s3": "ESP32-S3", "esp32c3": "ESP32-C3", "esp32c6": "ESP32-C6"}
    require(chip_family(chip) == chip_names[profile["target"]], "Connected chip does not match profile target")
    flash_info = run(esptool + ["flash_id"], capture=True)
    flash_size = re.search(r"Detected flash size:\s*(\d+)(KB|MB)", flash_info)
    require(flash_size is not None, "Could not determine physical flash size")
    physical_bytes = int(flash_size.group(1)) * (1024 if flash_size.group(2) == "KB" else 1024 * 1024)
    backup_dir = output / "backups" / (time.strftime("%Y%m%d-%H%M%S") + f"-{time.time_ns() % 1000000000:09d}")
    private_directory(backup_dir)
    backup = backup_dir / "flash.bin"
    # ALL uses the detected physical flash size, not a profile guess.
    run(esptool + ["read_flash", "0", "ALL", str(backup)], capture=True)
    backup.chmod(0o600)
    require(backup.stat().st_size == physical_bytes and physical_bytes >= 1024 * 1024, "Full-flash backup is incomplete")
    image = backup.read_bytes()
    built_table = firmware / "partition_table/partition-table.bin"
    expected = partition_entries(built_table.read_bytes())
    require(all(entry[2] + entry[3] <= len(image) for entry in expected), "Partition layout exceeds physical flash")
    existing_table = image[0x8000:0x8c00]
    blank = existing_table == b"\xff" * 0xc00
    require(not blank or factory_nvs, "Blank device requires explicit --factory-provision-nvs")
    if not blank:
        require(partition_entries(existing_table) == expected, "Existing partition layout differs; refusing to overwrite it")
    files = arguments.get("flash_files", {})
    require(isinstance(files, dict) and files, "Missing firmware flash files")
    nvs_partitions = [entry for entry in expected if entry[0:2] == (1, 2)]
    require(len(nvs_partitions) == 1, "Expected exactly one NVS partition")
    nvs = nvs_partitions[0]
    flash_files = []
    intervals = []
    for address, relative in files.items():
        offset = int(address, 0)
        path = (firmware / relative).resolve()
        require(path.is_relative_to(firmware.resolve()) and path.is_file(), "Unsafe flash file path")
        if path.name == "partition-table.bin":
            require(offset == 0x8000, "Only the standard 0x8000 partition-table offset is supported")
        end = offset + path.stat().st_size
        require(end <= len(image), "Firmware image exceeds physical flash")
        require(end <= nvs[2] or offset >= nvs[2] + nvs[3], "Firmware flash would overwrite NVS")
        intervals.append((offset, end))
        flash_files += [hex(offset), str(path)]
    for first, second in zip(sorted(intervals), sorted(intervals)[1:]):
        require(first[1] <= second[0], "Firmware flash files overlap")
    if factory_nvs:
        require(nvs[3] == 0x6000, "Factory NVS generator requires a 0x6000 NVS partition")
        prepare(profile, source, output, nvs=True)
        flash_files += [hex(nvs[2]), str(output / "nvs.bin")]
    settings = arguments.get("flash_settings", {})
    command = [sys.executable, "-m", "esptool", "--chip", profile["target"], "--port", port, "write_flash",
               "--flash_mode", settings.get("flash_mode", "dio"), "--flash_freq", settings.get("flash_freq", "40m"),
               "--flash_size", "keep"] + flash_files
    private_write(backup_dir / "manifest.json", json.dumps({"target": profile["target"], "profile": profile["name"],
                  "flash_bytes": len(image), "sha256": hashlib.sha256(image).hexdigest(), "factory_nvs": factory_nvs}, indent=2) + "\n")
    run(command)
    return {"ok": True, "backup": str(backup), "factory_nvs": factory_nvs,
            "next": "Run config --reboot after a normal firmware flash to apply runtime profile settings"}


def main(argv: list[str] | None = None) -> int:
    """Parse commands and report safe errors without logging raw secret-bearing replies."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["validate", "prepare", "build", "flash", "status", "readback", "config", "trace"])
    parser.add_argument("profile", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--port")
    parser.add_argument("--baud", type=int, help="Management baud (default: profile mgmt_baud)")
    parser.add_argument("--duration", type=float, default=10, help="Trace duration in seconds")
    parser.add_argument("--interval", type=float, default=1, help="Trace polling interval in seconds")
    parser.add_argument("--reboot", action="store_true", help="Reboot after config save and verified readback")
    parser.add_argument("--factory-provision-nvs", action="store_true", help="Replace the entire NVS partition after a full backup")
    args = parser.parse_args(argv)
    try:
        profile = read_profile(args.profile)
        source = args.profile.resolve()
        output = (args.output or ROOT / "build/profiles" / profile["name"]).resolve()
        if args.command == "validate":
            result = {"ok": True, "profile": profile["name"], "target": profile["target"], "management": {0: "off", 1: "usb", 2: "uart"}[profile["runtime"].get("mgmt_mode", 0)], "phy": profile["build"].get("phy", "firmware_default") + " (requested; verify device status)"}
        elif args.command == "prepare":
            prepare(profile, source, output, nvs=True)
            result = {"ok": True, "private_artifacts": str(output), "warning": "NVS files contain secrets; factory provisioning replaces all NVS namespaces"}
        elif args.command == "build":
            build_profile(profile, source, output)
            result = {"ok": True, "firmware": str(output / "firmware")}
        else:
            require(bool(args.port), "--port is required")
            if args.command == "flash":
                result = flash_profile(profile, source, output, args.port, args.factory_provision_nvs)
            elif args.command == "trace":
                result = trace_profile(profile, args.port, args.baud or profile["runtime"].get("mgmt_baud", 115200), args.duration, args.interval)
            else:
                result = manage(profile, source, args.port, args.baud or profile["runtime"].get("mgmt_baud", 115200), args.command, args.reboot)
        print(json.dumps(redact(result), indent=2))
        return 0
    except (ToolError, OSError, UnicodeError, ValueError, TypeError, KeyError) as exc:
        # OSError messages may contain secret-reference paths; print only their class.
        print(f"Error: {exc if isinstance(exc, ToolError) else type(exc).__name__}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
