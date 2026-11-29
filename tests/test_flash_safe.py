#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/flash_safe.py single-device live Bank-B flash & rollback gates."""
import argparse
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))

import flash_safe  # noqa: E402

FAKE_UBOOT_SCRIPT = r'''
import json, os, sys

cfg_path = os.environ["FAKE_UBOOT_CFG"]
log_path = os.environ["FAKE_UBOOT_LOG"]
cfg = json.load(open(cfg_path, "r", encoding="utf-8"))

state = {"sessions": 0, "events": []}
if os.path.exists(log_path):
    state = json.load(open(log_path, "r", encoding="utf-8"))

sess_idx = state["sessions"]
state["sessions"] += 1

if cfg.get("multi_dev_prompt"):
    print("Found 2 devices, please choose the one you want to use right now, or quit (q)", flush=True)
    print("  0: BR23 UBOOT1.00 at /dev/sg0", flush=True)
    print("  1: BR23 UBOOT1.00 at /dev/sg1", flush=True)
    print("[0..1|q]: ", end="", flush=True)
    _ = sys.stdin.readline()
    json.dump(state, open(log_path, "w", encoding="utf-8"))
    sys.exit(1)

# Each new process launch selects the next device in `devices` list to expose any
# multi-process device-drift bug when `--device` is omitted.
devices = cfg["devices"]
dev = devices[min(sess_idx, len(devices) - 1)]
dev_id = dev["id"]
bank_b_bytes = open(dev["bank_b_path"], "rb").read()
key_mac_bytes = open(dev["key_mac_path"], "rb").read()
state["events"].append({"session": sess_idx, "device": dev_id, "cmd": "__OPEN__"})
json.dump(state, open(log_path, "w", encoding="utf-8"))

print(f"Found a device: BR23 UBOOT1.00 at {dev_id}", flush=True)
while True:
    print("=>JL: ", end="", flush=True)
    line = sys.stdin.readline()
    if not line:
        break
    cmd = line.strip()
    if not cmd:
        continue
    state["events"].append({"session": sess_idx, "device": dev_id, "cmd": cmd})
    json.dump(state, open(log_path, "w", encoding="utf-8"))
    parts = cmd.split()
    op = parts[0]
    if op == "read":
        addr = int(parts[1], 0)
        length = int(parts[2], 0)
        out_path = parts[3]
        if addr == 0x07C000:
            src = bank_b_bytes
        elif addr == 0x0FF000:
            src = key_mac_bytes
        else:
            raise AssertionError(f"unexpected read addr 0x{addr:x}")
        data = src[:length]
        if len(data) < length:
            data = data + b"\xFF" * (length - len(data))
        open(out_path, "wb").write(data)
    elif op in ("erase", "write"):
        pass
    elif op == "reset":
        print("<!> Exiting.. reset ok", flush=True)
        break
    elif op == "exit":
        print("Bye!", flush=True)
        break
'''


class FlashSafeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        img_path = (
            sys.argv[1]
            if len(sys.argv) > 1
            else os.path.join(REPO_ROOT, "build", "pro2hd", "chitu_pro2_pro2hd_bankA.bin")
        )
        if not os.path.exists(img_path):
            raise FileNotFoundError(f"Built Bank-A image not found for test fixture: {img_path}")
        cls.img_path = os.path.abspath(img_path)
        cls.valid_bank = open(cls.img_path, "rb").read()
        cls.km_unit_a = (b"\x11\x22\x33\x44\x55\x66" + b"\xAA" * (0x1000 - 6))
        cls.km_unit_b = (b"\x66\x55\x44\x33\x22\x11" + b"\xBB" * (0x1000 - 6))

    def _make_backup_1m(self, tmpdir: str, bank_b: bytes, key_mac: bytes) -> str:
        buf = bytearray(b"\xFF" * flash_safe.FLASH_SIZE)
        buf[flash_safe.BANK_B_ADDR : flash_safe.BANK_B_ADDR + len(bank_b)] = bank_b
        buf[flash_safe.KEY_MAC_ADDR : flash_safe.KEY_MAC_ADDR + 0x1000] = key_mac
        bpath = os.path.join(tmpdir, "backup_1m.bin")
        open(bpath, "wb").write(buf)
        return bpath

    def _setup_fake_uboot(
        self,
        devices: list[tuple[str, bytes, bytes]],
        multi_dev_prompt: bool = False,
        cmd: str = "rollback",
        backup_path: str | None = None,
    ):
        tmp = tempfile.TemporaryDirectory(prefix="test_flash_safe_")
        self.addCleanup(tmp.cleanup)
        tool_path = os.path.join(tmp.name, "fake_uboot.py")
        open(tool_path, "w", encoding="utf-8").write(FAKE_UBOOT_SCRIPT)
        cfg_devs = []
        for idx, (dev_id, bank_b, km) in enumerate(devices):
            bpath = os.path.join(tmp.name, f"dev{idx}_bankb.bin")
            kpath = os.path.join(tmp.name, f"dev{idx}_km.bin")
            open(bpath, "wb").write(bank_b)
            open(kpath, "wb").write(km)
            cfg_devs.append({"id": dev_id, "bank_b_path": bpath, "key_mac_path": kpath})
        cfg_path = os.path.join(tmp.name, "cfg.json")
        log_path = os.path.join(tmp.name, "log.json")
        json.dump(
            {"devices": cfg_devs, "multi_dev_prompt": multi_dev_prompt},
            open(cfg_path, "w", encoding="utf-8"),
        )
        args = argparse.Namespace(
            device=None,
            uboot_tool=tool_path,
            sudo=False,
            cmd=cmd,
            backup=backup_path,
            image=self.img_path,
        )
        env_patch = {"FAKE_UBOOT_CFG": cfg_path, "FAKE_UBOOT_LOG": log_path}
        return tmp.name, args, env_patch, log_path

    def test_rollback_succeeds_in_single_session_and_prevents_device_drift(self) -> None:
        _, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a), ("/dev/sg1", b"\xFF" * 0x1000, self.km_unit_b)]
        )
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_rollback(args)
        self.assertEqual(rc, 0)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        cmds = [e["cmd"] for e in log["events"]]
        self.assertEqual({e["device"] for e in log["events"]}, {"/dev/sg0"})
        self.assertTrue(any(c.startswith("read 0x7c000 0x1000 ") for c in cmds))
        self.assertIn("erase 0x3000 0x1000", cmds)
        self.assertIn("reset", cmds)

    def test_rollback_refuses_erase_when_bank_b_header_is_blank(self) -> None:
        _, args, env_patch, log_path = self._setup_fake_uboot([("/dev/sg0", b"\xFF" * 0x1000, self.km_unit_a)])
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError):
                flash_safe.cmd_rollback(args)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        for ev in log["events"]:
            self.assertFalse(ev["cmd"].startswith("erase"))

    def test_rollback_refuses_erase_when_bank_b_payload_crc_corrupt(self) -> None:
        corrupt = bytearray(self.valid_bank)
        corrupt[1024] ^= 0xFF
        _, args, env_patch, log_path = self._setup_fake_uboot([("/dev/sg0", bytes(corrupt), self.km_unit_a)])
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError):
                flash_safe.cmd_rollback(args)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        for ev in log["events"]:
            self.assertFalse(ev["cmd"].startswith("erase"))

    def test_rollback_refuses_ambiguous_multi_device_selection(self) -> None:
        _, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a), ("/dev/sg1", b"\xFF" * 0x1000, self.km_unit_b)],
            multi_dev_prompt=True,
        )
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(RuntimeError) as ctx:
                flash_safe.cmd_rollback(args)
        self.assertIn("--device", str(ctx.exception))
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        self.assertEqual(log["events"], [])

    def test_flash_refuses_when_connected_device_has_blank_bank_b(self) -> None:
        # Unit A backup is valid, but live connected device has blank Bank B (exact P1 #4 repro!)
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", b"\xFF" * 0x1000, self.km_unit_a)],
            cmd="flash",
        )
        args.backup = self._make_backup_1m(tmp, self.valid_bank, self.km_unit_a)
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError):
                flash_safe.cmd_flash(args)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        for ev in log["events"]:
            self.assertFalse(ev["cmd"].startswith("write"))

    def test_flash_refuses_when_backup_belongs_to_different_controller_key_mac(self) -> None:
        # Unit A backup supplied while Unit B (different key_mac, even with valid Bank B) is connected!
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_b)],
            cmd="flash",
        )
        args.backup = self._make_backup_1m(tmp, self.valid_bank, self.km_unit_a)
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError) as ctx:
                flash_safe.cmd_flash(args)
        self.assertIn("key_mac", str(ctx.exception))
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        for ev in log["events"]:
            self.assertFalse(ev["cmd"].startswith("write"))

    def test_flash_succeeds_in_single_session_after_live_key_mac_and_bank_b_verify(self) -> None:
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a), ("/dev/sg1", b"\xFF" * 0x1000, self.km_unit_b)],
            cmd="flash",
        )
        args.backup = self._make_backup_1m(tmp, self.valid_bank, self.km_unit_a)
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_flash(args)
        self.assertEqual(rc, 0)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        self.assertEqual({e["device"] for e in log["events"]}, {"/dev/sg0"})
        cmds = [e["cmd"] for e in log["events"]]
        self.assertTrue(any(c.startswith("read 0xff000 0x1000 ") for c in cmds))
        self.assertTrue(any(c.startswith("read 0x7c000 0x1000 ") for c in cmds))
        self.assertTrue(any(c.startswith(f"write 0x3000 {self.img_path}") for c in cmds))
        self.assertIn("reset", cmds)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(FlashSafeTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print("[PASS] flash_safe.py Single-Device Live Bank-B & key_mac Flash/Rollback Gates (7/7)")
