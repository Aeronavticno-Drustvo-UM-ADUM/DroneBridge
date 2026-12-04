"""Host-only regression tests for profile validation, provisioning and serial framing."""
import copy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import stat
import struct
import tempfile
import unittest
from unittest import mock

SPEC = importlib.util.spec_from_file_location("dbctl", Path(__file__).resolve().parents[1] / "tools/dbctl.py")
dbctl = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(dbctl)


class FakePort:
    """Emulate fragmented console replies and interleaved firmware logs."""

    def __init__(self, replies):
        """Initialize queued byte chunks and capture all host writes."""
        self.replies = list(replies)
        self.writes = []

    def write(self, packet):
        """Capture a request and report a successful complete serial write."""
        self.writes.append(packet)
        return len(packet)

    def read(self, count):
        """Return the next fragment or a serial timeout."""
        return self.replies.pop(0) if self.replies else b""

    def flush(self):
        """Implement pyserial's transmit flush contract."""

    def __enter__(self):
        """Allow use as an already-open serial context manager."""
        return self

    def __exit__(self, *args):
        """Close the fake serial context without suppressing errors."""


class ProfileTests(unittest.TestCase):
    """Exercise configuration constraints and private artifact generation."""

    def setUp(self):
        """Load a fresh, secret-free AIR profile for each test."""
        self.source = dbctl.ROOT / "profiles/air-c3-xiao-rtcm.json"
        self.profile = dbctl.read_profile(self.source)

    def invalid(self, profile, message):
        """Assert one malformed profile fails with an actionable safe message."""
        with self.assertRaisesRegex(dbctl.ToolError, message):
            dbctl.validate_profile(profile)

    def test_examples_valid_and_same_link(self):
        """All shipped examples share the explicit link group and secret reference."""
        profiles = [dbctl.read_profile(path) for path in (dbctl.ROOT / "profiles").glob("*.json")]
        self.assertGreaterEqual(len(profiles), 3)
        self.assertEqual(len({p["link_group"] for p in profiles}), 1)
        self.assertEqual(len({json.dumps(p["secrets"], sort_keys=True) for p in profiles}), 1)

    def test_unsupported_target_and_idf_phy(self):
        """Unsupported hardware and pretend PHY-rate settings fail closed."""
        for target in ["esp32c5", "esp32h2", None, []]:
            profile = copy.deepcopy(self.profile)
            profile["target"] = target
            self.invalid(profile, "Unsupported target")
        self.profile["build"]["phy"] = "LR_250K"
        self.invalid(self.profile, "PHY rate")

    def test_usb_conflict(self):
        """Data and management cannot consume the same USB serial port."""
        self.profile["build"]["data"] = "usb"
        self.invalid(self.profile, "cannot share")

    def test_rtcm_console_conflict(self):
        """UART0 RTCM requires the console to move to USB."""
        self.profile["build"]["console"] = "uart"
        self.invalid(self.profile, "RTCM UART0")

    def test_pin_conflict_and_reserved(self):
        """Duplicate, USB and flash-reserved pins are rejected."""
        for pin, message in [(10, "conflicts"), (18, "USB pins"), (14, "reserved")]:
            profile = copy.deepcopy(self.profile)
            profile["runtime"]["rtcm_gpio_tx"] = pin
            self.invalid(profile, message)

    def test_rates_and_types(self):
        """Reject fractional, bool, negative and excessive serial rates."""
        for value in [0, 5000001, True, 115200.0, "115200"]:
            profile = copy.deepcopy(self.profile)
            profile["runtime"]["baud"] = value
            self.invalid(profile, "baud")

    def test_unknown_and_inline_secrets(self):
        """Profiles may not silently ignore unknown params or embed actual secrets."""
        self.profile["runtime"]["wifi_pass"] = "mustneverappear"
        self.invalid(self.profile, "Secrets must use")
        del self.profile["runtime"]["wifi_pass"]
        self.profile["runtime"]["not_supported"] = 1
        self.invalid(self.profile, "Unsupported runtime")

    def test_no_missing_secret_default(self):
        """Missing link secrets never fall back to a public default."""
        with mock.patch.dict(os.environ, {}, clear=True):
            with self.assertRaisesRegex(dbctl.ToolError, "Missing environment"):
                dbctl.resolve_runtime(self.profile, self.source)

    def test_secret_validation_redacts_error(self):
        """Invalid secret bytes do not appear in the error message."""
        secret = "private\nmaterial"
        with mock.patch.dict(os.environ, {"DB_FIELD_LINK_SECRET": secret, "DB_DEVICE_ADMIN_PASSWORD": "admin-test-only"}):
            try:
                dbctl.resolve_runtime(self.profile, self.source)
            except dbctl.ToolError as exc:
                self.assertNotIn(secret, str(exc))
            else:
                self.fail("Secret with newline was accepted")

    def test_redaction_nested(self):
        """Secret fields cannot leak through nested device responses."""
        value = {"config": {"wifi_pass": "first", "espnow_secret": "second"}, "items": [{"password": "third"}]}
        result = json.dumps(dbctl.redact(value))
        for secret in ["first", "second", "third"]:
            self.assertNotIn(secret, result)

    def test_secret_file_permissions(self):
        """Group-readable secret files are rejected on POSIX."""
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(os.environ, {"DB_DEVICE_ADMIN_PASSWORD": "admin-test-only"}):
            path = Path(directory) / "secret.txt"
            path.write_text("A" * 43 + "\n")
            path.chmod(0o644)
            self.profile["secrets"]["espnow_secret"] = {"file": str(path)}
            if os.name != "nt":
                with self.assertRaisesRegex(dbctl.ToolError, "mode 600"):
                    dbctl.resolve_runtime(self.profile, self.source)
            path.chmod(0o600)
            self.assertEqual(dbctl.resolve_runtime(self.profile, self.source)["espnow_secret"], "A" * 43)

    def test_defaults_no_secrets(self):
        """Build inputs specify actual transports without carrying runtime keys."""
        content = dbctl.sdkconfig_defaults(self.profile)
        self.assertIn('CONFIG_IDF_TARGET="esp32c3"', content)
        self.assertIn("CONFIG_DB_RTCM_UART=y", content)
        self.assertIn("CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y", content)
        self.assertNotIn("DB_FIELD_LINK_SECRET", content)
        self.assertNotIn("espnow_secret", content)

    def test_prepare_private_csv(self):
        """Generated factory inputs have correct NVS types and private permissions."""
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(os.environ, {"DB_FIELD_LINK_SECRET": "A" * 43, "DB_DEVICE_ADMIN_PASSWORD": "admin-test-only"}):
            output = Path(directory) / "prepared"
            def fake_run(command, **kwargs):
                """Stand in for the official generator without invoking an SDK."""
                (output / "nvs.bin").write_bytes(b"nvs")
                return ""
            with mock.patch.object(dbctl, "idf_path", return_value=Path("/fake-idf")), mock.patch.object(dbctl, "run", side_effect=fake_run):
                dbctl.prepare(self.profile, self.source, output, nvs=True)
            csv = (output / "nvs.csv").read_text()
            self.assertIn("settings,namespace,,", csv)
            self.assertIn("baud,data,i32,115200", csv)
            self.assertIn("espnow_secret,data,string,AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA", csv)
            self.assertNotIn("test-only-material", (output / "profile.redacted.json").read_text())
            for file in output.iterdir():
                self.assertEqual(stat.S_IMODE(file.stat().st_mode), 0o600)
            self.assertEqual(stat.S_IMODE(output.stat().st_mode), 0o700)

    def test_c3_pin_limit(self):
        """A C6-valid GPIO must still fail on a selected C3 target."""
        profile = dbctl.read_profile(dbctl.ROOT / "profiles/base-c3-xiao-wroom.json")
        profile["runtime"]["gpio_rx"] = 22
        self.invalid(profile, "reserved GPIO on esp32c3")

    def test_management_uart_conflicts(self):
        """Management cannot reuse UART1 data or UART0 correction input."""
        for uart, message in [(1, "data UART1"), (0, "RTCM or console")]:
            profile = copy.deepcopy(self.profile)
            profile["runtime"].update(mgmt_mode=2, mgmt_uart=uart, mgmt_gpio_rx=2, mgmt_gpio_tx=3)
            self.invalid(profile, message)

    def test_management_pin_conflict(self):
        """A separate management UART still needs pins separate from RTCM output."""
        profile = dbctl.read_profile(dbctl.ROOT / "profiles/gnd-c3-xiao-usb.json")
        profile["runtime"].update(mgmt_mode=2, mgmt_uart=0, mgmt_gpio_rx=21, mgmt_gpio_tx=21, mgmt_baud=115200)
        # UART0 also carries the console in this profile, so the shared-console pin rule rejects it first.
        self.invalid(profile, "GPIO conflicts|must match console pins")

    def test_phy_mismatch(self):
        """A nominal PHY policy cannot silently disagree with the saved runtime rate."""
        self.profile["runtime"]["espnow_phy"] = 0
        self.invalid(self.profile, "PHY and runtime")

    def test_management_off_no_port_access(self):
        """USB data profiles never receive accidental management writes."""
        profile = dbctl.read_profile(dbctl.ROOT / "profiles/gnd-c3-xiao-usb.json")
        with mock.patch.object(dbctl, "open_serial") as port:
            with self.assertRaisesRegex(dbctl.ToolError, "Management is OFF"):
                dbctl.manage(profile, self.source, "fake", 115200, "config", False)
            port.assert_not_called()

    def test_usb_management_independent_of_console(self):
        """USB management may own the USB port while logging stays on the UART console."""
        profile = copy.deepcopy(self.profile)
        profile["build"].update(console="uart", rtcm_uart=False)
        profile["runtime"]["rtcm_en"] = 0
        profile["runtime"]["gpio_tx"], profile["runtime"]["gpio_rx"] = 5, 4
        dbctl.validate_profile(profile)

    def test_console_none_rejected(self):
        """A disabled console cannot be built because the esp-now debug console requires UART or USB."""
        profile = copy.deepcopy(self.profile)
        profile["build"].update(console="none", rtcm_uart=False)
        profile["runtime"]["rtcm_en"] = 0
        with self.assertRaisesRegex(dbctl.ToolError, "console none"):
            dbctl.validate_profile(profile)


class ChipFamilyTests(unittest.TestCase):
    """Map real esptool chip lines to the profile target family."""

    def test_variants(self):
        """Package suffixes such as FH4 or D0WD must not hide or change the family."""
        cases = {
            "Chip is ESP32-C6FH4 (QFN32) (revision v0.1)": "ESP32-C6",
            "Chip is ESP32-C6 (QFN40) (revision v0.0)": "ESP32-C6",
            "Chip is ESP32-C3 (QFN32) (revision v0.4)": "ESP32-C3",
            "Chip is ESP32-S3 (QFN56) (revision v0.2)": "ESP32-S3",
            "Chip is ESP32-S2FH4 (revision v0.0)": "ESP32-S2",
            "Chip is ESP32-D0WD-V3 (revision v3.1)": "ESP32",
            "Chip is ESP32-PICO-D4 (revision v1.0)": "ESP32",
        }
        for line, family in cases.items():
            with self.subTest(line=line):
                self.assertEqual(dbctl.chip_family("Detecting chip type...\n" + line + "\n"), family)
        self.assertIsNone(dbctl.chip_family("No serial data received."))


class ProtocolTests(unittest.TestCase):
    """Verify request correlation, bounded buffering and error handling."""

    def test_fragmented_reply_with_logs_and_stale_id(self):
        """Only the matching ID is accepted across arbitrary serial fragmentation."""
        port = FakePort([b"I (50) boot: ready\nDBCTL {\"id\":9,\"ok\":true}\nDB", b"CTL {\"id\":1,\"ok\":", b"true,\"target\":\"esp32c6\"}\n"])
        client = dbctl.SerialClient(port, timeout=0.1)
        self.assertEqual(client.request("hello")["target"], "esp32c6")
        self.assertEqual(json.loads(port.writes[0][6:]), {"id": 1, "cmd": "hello"})

    def test_malformed_and_non_object_reply(self):
        """Malformed JSON and non-object markers are ignored safely."""
        port = FakePort([b"DBCTL invalid\nDBCTL []\nDBCTL {\"id\":1,\"ok\":true}\n"])
        self.assertTrue(dbctl.SerialClient(port).request("status")["ok"])

    def test_device_error_does_not_leak(self):
        """Device rejection text may contain sensitive data and must stay hidden."""
        port = FakePort([b'DBCTL {"id":1,"ok":false,"error":"private-material"}\n'])
        with self.assertRaisesRegex(dbctl.ToolError, "details redacted") as context:
            dbctl.SerialClient(port).request("config_set", {"espnow_secret": "private-material"})
        self.assertNotIn("private-material", str(context.exception))

    def test_timeout(self):
        """Lack of a management response produces a finite actionable timeout."""
        with self.assertRaisesRegex(dbctl.ToolError, "timed out"):
            dbctl.SerialClient(FakePort([]), timeout=0).request("hello")

    def test_overflow(self):
        """A misbehaving logging device cannot grow the host buffer unboundedly."""
        with self.assertRaisesRegex(dbctl.ToolError, "buffer exceeded"):
            dbctl.SerialClient(FakePort([b"x" * 32769])).request("hello")

    def test_config_roundtrip(self):
        """Config writes, commits, verifies nonsecret readback and then reboots."""
        source = dbctl.ROOT / "profiles/air-c3-xiao-rtcm.json"
        profile = dbctl.read_profile(source)
        replies = [{"target": "esp32c3"}, {}, {}, {"config": profile["runtime"]}, {}]
        chunks = [b"DBCTL " + json.dumps(dict(reply, id=index, ok=True)).encode() + b"\n" for index, reply in enumerate(replies, 1)]
        port = FakePort(chunks)
        with mock.patch.object(dbctl, "open_serial", return_value=port), mock.patch.dict(os.environ, {"DB_FIELD_LINK_SECRET": "A" * 43, "DB_DEVICE_ADMIN_PASSWORD": "admin-test-only"}):
            result = dbctl.manage(profile, source, "fake", 115200, "config", True)
        self.assertTrue(result["readback_verified"])
        commands = [json.loads(packet[6:])["cmd"] for packet in port.writes]
        self.assertEqual(commands, ["hello", "config_set", "config_save", "config_get", "reboot"])
        self.assertNotIn("test-only-material", json.dumps(result))

    def test_wrong_chip_before_write(self):
        """A management target mismatch stops before configuration is sent."""
        source = dbctl.ROOT / "profiles/air-c3-xiao-rtcm.json"
        profile = dbctl.read_profile(source)
        port = FakePort([b'DBCTL {"id":1,"ok":true,"target":"esp32c6"}\n'])
        with mock.patch.object(dbctl, "open_serial", return_value=port):
            with self.assertRaisesRegex(dbctl.ToolError, "does not match"):
                dbctl.manage(profile, source, "fake", 115200, "config", True)
        self.assertEqual(len(port.writes), 1)

    def test_large_status_reply(self):
        """Status with sixteen RTCM message types can exceed the old console line size."""
        reply = b"DBCTL " + json.dumps({"id": 1, "ok": True, "stages": {"data": "x" * 16384}}).encode() + b"\n"
        chunks = [reply[index:index+511] for index in range(0, len(reply), 511)]
        result = dbctl.SerialClient(FakePort(chunks)).request("status")
        self.assertEqual(len(result["stages"]["data"]), 16384)

    def test_stale_ids_time_out(self):
        """A valid response to another request cannot satisfy this request."""
        port = FakePort([b'DBCTL {"id":99,"ok":true}\n'])
        with self.assertRaisesRegex(dbctl.ToolError, "timed out"):
            dbctl.SerialClient(port, timeout=0.001).request("hello")

    def test_config_readback_mismatch(self):
        """A failed saved-value comparison prevents the requested reboot."""
        source = dbctl.ROOT / "profiles/air-c3-xiao-rtcm.json"
        profile = dbctl.read_profile(source)
        replies = [{"target": "esp32c3"}, {}, {}, {"config": {}}]
        port = FakePort([b"DBCTL " + json.dumps(dict(reply, id=index, ok=True)).encode() + b"\n" for index, reply in enumerate(replies, 1)])
        with mock.patch.object(dbctl, "open_serial", return_value=port), mock.patch.dict(os.environ, {"DB_FIELD_LINK_SECRET": "A" * 43, "DB_DEVICE_ADMIN_PASSWORD": "admin-test-only"}):
            with self.assertRaisesRegex(dbctl.ToolError, "Readback mismatch"):
                dbctl.manage(profile, source, "fake", 115200, "config", True)
        self.assertEqual(len(port.writes), 4)

    def test_request_limit_matches_firmware(self):
        """Oversized host requests fail before transmitting a silently discarded line."""
        port = FakePort([])
        with self.assertRaisesRegex(dbctl.ToolError, "firmware line buffer"):
            dbctl.SerialClient(port).request("config_set", {"value": "x" * 2048})
        self.assertEqual(port.writes, [])


class PartitionTests(unittest.TestCase):
    """Check partition validation before any hardware write is authorized."""

    def table(self, overlap=False):
        """Construct a synthetic ESP-IDF table with an authentic MD5 record."""
        first = struct.pack("<HBBII16sI", 0x50aa, 1, 2, 0x9000, 0x6000, b"nvs", 0)
        second = struct.pack("<HBBII16sI", 0x50aa, 0, 0, 0xa000 if overlap else 0x10000, 0x180000, b"factory", 0)
        body = first + second
        return body + b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(body).digest() + b"\xff" * 32

    def test_table_md5_and_entries(self):
        """Valid tables retain exact labels, offsets, sizes and flags."""
        entries = dbctl.partition_entries(self.table())
        self.assertEqual(entries[0], (1, 2, 0x9000, 0x6000, "nvs", 0))

    def test_table_tamper(self):
        """A modified partition record fails its embedded checksum."""
        data = bytearray(self.table())
        data[12] ^= 1
        with self.assertRaisesRegex(dbctl.ToolError, "MD5"):
            dbctl.partition_entries(bytes(data))

    def test_table_overlap(self):
        """Overlapping partitions are unsafe even with a valid checksum."""
        with self.assertRaisesRegex(dbctl.ToolError, "overlaps"):
            dbctl.partition_entries(self.table(overlap=True))

    def test_blank_table(self):
        """An erased table is never mistaken for a compatible existing layout."""
        with self.assertRaisesRegex(dbctl.ToolError, "No valid"):
            dbctl.partition_entries(b"\xff" * 0xc00)


class FlashSafetyTests(unittest.TestCase):
    """Exercise the complete flash preflight with a fake esptool, never hardware."""

    def setUp(self):
        """Create a matching synthetic image set, build manifest and existing flash."""
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.output = Path(self.directory.name)
        self.firmware = self.output / "firmware"
        self.firmware.mkdir()
        (self.firmware / "partition_table").mkdir()
        self.table = PartitionTests().table()
        (self.firmware / "partition_table/partition-table.bin").write_bytes(self.table)
        (self.firmware / "bootloader.bin").write_bytes(b"bootloader-image")
        (self.firmware / "firmware.bin").write_bytes(b"firmware-image")
        self.files = {"0x0": "bootloader.bin", "0x8000": "partition_table/partition-table.bin", "0x10000": "firmware.bin"}
        self.source = dbctl.ROOT / "profiles/air-c3-xiao-rtcm.json"
        self.profile = dbctl.read_profile(self.source)
        self.commands = []
        self.chip = "Chip is ESP32-C3 (QFN32)"
        self.image = bytearray(b"\xff" * (4 * 1024 * 1024))
        self.image[0x8000:0x8000+len(self.table)] = self.table
        self.metadata()

    def metadata(self):
        """Regenerate flash arguments and a trusted manifest for current fixtures."""
        arguments = {"flash_files": self.files, "extra_esptool_args": {"chip": "esp32c3"},
                     "flash_settings": {"flash_mode": "dio", "flash_freq": "80m"}}
        (self.firmware / "flasher_args.json").write_text(json.dumps(arguments))
        hashes = {relative: hashlib.sha256((self.firmware / relative).read_bytes()).hexdigest() for relative in self.files.values()}
        (self.output / "build.manifest.json").write_text(json.dumps({"identity": dbctl.build_identity(self.profile), "sha256": hashes}))

    def fake_run(self, command, **kwargs):
        """Answer read-only esptool queries and record any attempted write."""
        self.commands.append(command)
        if "chip_id" in command:
            return self.chip
        if "flash_id" in command:
            return "Detected flash size: 4MB"
        if "read_flash" in command:
            Path(command[-1]).write_bytes(self.image)
        return ""

    def invoke(self):
        """Run flash preflight with mocked SDK and serial transport."""
        with mock.patch.object(dbctl, "idf_path", return_value=Path("/fake-idf")), mock.patch.object(dbctl, "run", side_effect=self.fake_run):
            return dbctl.flash_profile(self.profile, self.source, self.output, "fake-port", False)

    def test_normal_flash_preserves_nvs_and_has_backup(self):
        """A normal write includes no NVS and follows a complete private backup."""
        result = self.invoke()
        backup = Path(result["backup"])
        self.assertEqual(backup.stat().st_size, len(self.image))
        self.assertEqual(stat.S_IMODE(backup.stat().st_mode), 0o600)
        commands = self.commands
        self.assertEqual(["read_flash" in command for command in commands].count(True), 1)
        write = commands[-1]
        self.assertIn("write_flash", write)
        self.assertNotIn("0x9000", write)
        self.assertNotIn("erase_flash", " ".join(" ".join(command) for command in commands))

    def test_target_mismatch_prevents_backup_and_write(self):
        """No write or backup is attempted after identifying the wrong chip."""
        self.chip = "Chip is ESP32-C6 (QFN40)"
        with self.assertRaisesRegex(dbctl.ToolError, "Connected chip"):
            self.invoke()
        self.assertEqual(len(self.commands), 1)

    def test_tampered_artifact_prevents_hardware_access(self):
        """Changed firmware cannot reuse a previously verified build manifest."""
        (self.firmware / "firmware.bin").write_bytes(b"changed")
        with self.assertRaisesRegex(dbctl.ToolError, "changed after build"):
            self.invoke()
        self.assertEqual(self.commands, [])

    def test_layout_mismatch_prevents_write(self):
        """A different installed partition size aborts after retaining the backup."""
        first = struct.pack("<HBBII16sI", 0x50aa, 1, 2, 0x9000, 0x5000, b"nvs", 0)
        self.image[0x8000:0x8c00] = first + b"\xff" * (0xc00 - len(first))
        with self.assertRaisesRegex(dbctl.ToolError, "layout differs"):
            self.invoke()
        self.assertFalse(any("write_flash" in command for command in self.commands))
        self.assertEqual(len(list((self.output / "backups").glob("*/flash.bin"))), 1)

    def test_nvs_overlap_prevents_write(self):
        """Even an otherwise trusted image set must not overwrite saved NVS."""
        (self.firmware / "unsafe.bin").write_bytes(b"unsafe")
        self.files["0x9000"] = "unsafe.bin"
        self.metadata()
        with self.assertRaisesRegex(dbctl.ToolError, "overwrite NVS"):
            self.invoke()
        self.assertFalse(any("write_flash" in command for command in self.commands))

    def test_short_backup_prevents_write(self):
        """Backup length must match the actual detected physical flash size."""
        self.image = self.image[:1024*1024]
        with self.assertRaisesRegex(dbctl.ToolError, "backup is incomplete"):
            self.invoke()
        self.assertFalse(any("write_flash" in command for command in self.commands))

    def test_blank_device_requires_factory_flag(self):
        """An erased device cannot silently skip explicit factory provisioning."""
        self.image = b"\xff" * len(self.image)
        with self.assertRaisesRegex(dbctl.ToolError, "factory-provision-nvs"):
            self.invoke()
        self.assertFalse(any("write_flash" in command for command in self.commands))


if __name__ == "__main__":
    unittest.main()
