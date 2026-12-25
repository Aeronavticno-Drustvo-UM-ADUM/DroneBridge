#!/usr/bin/env python3
"""Flash a DroneBridge node: firmware (adum/build/<variant>) + NVS settings from adum/nodes/nodes.toml.

Usage:
  python3 adum/tools/flash_node.py gnd                # firmware + settings
  python3 adum/tools/flash_node.py robot --nvs-only   # settings only
  python3 adum/tools/flash_node.py gnd --dry-run      # print CSV and commands
  python3 adum/tools/flash_node.py gnd --reset        # restart the board into the firmware (watchdog reset, no BOOT button)

RTK base (node "base"): the surveyed position is stored in the ESP NVS (namespace "adum_rtk"), not in the receiver.
  python3 adum/tools/flash_node.py base --fw-only     # firmware only: keeps NVS, so the stored base position stays
  python3 adum/tools/flash_node.py base --resurvey    # = --nvs-only: rewrites the NVS image, erases the stored position -> new survey at next boot
A moved base is NOT detected automatically: run --resurvey after moving it.

Variants (nodes.toml `variant`): c3_usb, c3_uart, c3_base, c3_base_air, c3_rover, c3_rover_p01, c6_rover (firmware from adum/build/<variant>).
The board is found by its USB serial number (/dev/serial/by-id). Boards running the c3_usb variant keep
USB-Serial/JTAG active, so esptool can reset them into the bootloader without the BOOT button.
"""
import argparse
import csv
import glob
import os
import secrets
import subprocess
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ADUM = ROOT / "adum"
IMAGE = "adum-idf:5.4.4"
NVS_OFFSET = 0x9000   # partitions.csv
NVS_SIZE = 0x6000     # partitions.csv
CHIPS = {"c3": "esp32c3", "c6": "esp32c6"}   # variant prefix -> esptool chip; esptool refuses a board with another chip


def load_secret() -> str:
    """Return the ESP-NOW link secret from env ADUM_ESPNOW_SECRET or secret.local (created if missing)."""
    if os.environ.get("ADUM_ESPNOW_SECRET"):
        return os.environ["ADUM_ESPNOW_SECRET"]
    path = ADUM / "nodes" / "secret.local"
    if not path.exists():
        path.write_text(secrets.token_urlsafe(24) + "\n")
        path.chmod(0o600)
    return path.read_text().strip()


def build_csv(settings: dict, out: Path, node_id: int) -> None:
    """Write an NVS CSV: db_params.csv defaults with the node settings applied."""
    rows = list(csv.reader((ROOT / "db_params.csv").open()))
    index = {r[0]: i for i, r in enumerate(rows)}
    for key, value in settings.items():
        if key in index:
            rows[index[key]][3] = str(value)
        elif isinstance(value, str):
            rows.append([key, "data", "string", value])
        else:
            sys.exit(f"setting '{key}' not in db_params.csv and not a string: add its NVS type first")
    rows.append(["adum_id", "data", "u8", str(node_id)])
    with out.open("w", newline="") as f:
        csv.writer(f).writerows(rows)


def find_port(usb_serial: str) -> str:
    """Return /dev/serial/by-id path of the board with this USB serial number."""
    hits = glob.glob(f"/dev/serial/by-id/*{usb_serial}*")
    if len(hits) != 1:
        sys.exit(f"board {usb_serial}: found {len(hits)} ports {hits}")
    return hits[0]


def run(step: str, cmd: list, dry: bool, verbose: bool, cwd: Path | None = None) -> None:
    """Announce and run one step; the command and its output are shown for --verbose, --dry-run or on failure; exit on failure."""
    if dry or verbose:
        print("+", " ".join(map(str, cmd)), flush=True)
    if dry:
        return
    print(f"{step} ...", end="\n" if verbose else " ", flush=True)
    r = subprocess.run(cmd, cwd=cwd, stdout=None if verbose else subprocess.PIPE, stderr=None if verbose else subprocess.STDOUT, text=True)
    if r.returncode:
        print("FAILED\n" + (r.stdout or ""))
        sys.exit(f"{step} failed (exit code {r.returncode}): {' '.join(map(str, cmd))}")
    print("done", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("node")
    ap.add_argument("--nvs-only", action="store_true")
    ap.add_argument("--resurvey", action="store_true", help="alias of --nvs-only: erases the stored RTK base position (new survey)")
    ap.add_argument("--fw-only", action="store_true", help="firmware only, NVS untouched (keeps the stored RTK base position)")
    ap.add_argument("--reset", action="store_true", help="only reset the board")
    ap.add_argument("--variant", help="override the firmware variant of nodes.toml (e.g. c3_base_test)")
    ap.add_argument("--verbose", action="store_true", help="show the commands and their full output")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--baud", type=int, default=460800, help="esptool baud (ignored on USB-Serial/JTAG)")
    a = ap.parse_args()
    if a.resurvey:
        a.nvs_only = True
    if a.fw_only and a.nvs_only:
        sys.exit("--fw-only and --nvs-only/--resurvey exclude each other")

    cfg = tomllib.load((ADUM / "nodes" / "nodes.toml").open("rb"))
    if a.node not in cfg["nodes"]:
        sys.exit(f"unknown node {a.node}; known: {list(cfg['nodes'])}")
    node = dict(cfg["nodes"][a.node])
    usb_serial, variant = node.pop("usb_serial"), node.pop("variant")
    variant = a.variant or variant
    port = find_port(usb_serial) if not a.dry_run else f"<{usb_serial}>"
    esptool = ["esptool", "--chip", CHIPS[variant.split("_")[0]], "--port", port, "-b", str(a.baud)]

    if a.reset:
        run(f"Restarting {a.node}", esptool + ["--before", "default-reset", "--after", "watchdog-reset", "chip-id"], a.dry_run, a.verbose)
        return

    node_id = node.pop("id", 0)                          # MAVLink system id (components/adum_node), 0 = from autopilot
    settings = {**cfg["common"], **node, "espnow_secret": load_secret()}
    nvs_dir = ADUM / "build" / "nvs"
    nvs_dir.mkdir(parents=True, exist_ok=True)
    csv_path, bin_path = nvs_dir / f"{a.node}.csv", nvs_dir / f"{a.node}.bin"
    build_csv(settings, csv_path, node_id)
    if a.dry_run:
        print(csv_path.read_text().replace(settings["espnow_secret"], "<secret>"))
    run(f"Preparing the settings of {a.node}", ["docker", "run", "--rm", "-u", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp",
         "-v", f"{ROOT}:/project", "-w", "/project", IMAGE, "bash", "-c",
         "python $IDF_PATH/components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py generate "
         f"{csv_path.relative_to(ROOT)} {bin_path.relative_to(ROOT)} {NVS_SIZE:#x}"], a.dry_run, a.verbose)

    images = ["0x9000", str(bin_path)]
    cwd = None
    if a.fw_only:
        images = []
    if not a.nvs_only:
        build = ADUM / "build" / variant
        flash_args = (build / "flash_args").read_text().split()
        images = flash_args + images
        cwd = build
    what = "firmware (settings kept)" if a.fw_only else "settings" if a.nvs_only else "firmware and settings"
    run(f"Writing {what} to {a.node}, do not unplug", esptool + ["--before", "default-reset", "--after", "watchdog-reset", "write-flash"] + images,
        a.dry_run, a.verbose, cwd)


if __name__ == "__main__":
    main()
