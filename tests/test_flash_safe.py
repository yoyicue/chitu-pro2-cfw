#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/flash_safe.py single-device live Bank-B rollback gate."""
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
        assert addr == 0x07C000, f"unexpected read addr 0x{addr:x}"
        data = bank_b_bytes[:length]
        if len(data) < length:
            data = data + b"\xFF" * (length - len(data))
        open(out_path, "wb").write(data)
    elif op == "erase":
        pass
    elif op == "reset":
        print("<!> Exiting.. reset ok", flush=True)
        break
    elif op == "exit":
        print("Bye!", flush=True)
        break
'''


class FlashSafeRollbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        img_path = (
            sys.argv[1]
            if len(sys.argv) > 1
            else os.path.join(REPO_ROOT, "build", "pro2hd", "chitu_pro2_pro2hd_bankA.bin")
        )
        if not os.path.exists(img_path):
            raise FileNotFoundError(f"Built Bank-A image not found for test fixture: {img_path}")
        cls.valid_bank = open(img_path, "rb").read()

    def _run_with_fake_uboot(self, devices: list[tuple[str, bytes]], multi_dev_prompt: bool = False):
        tmp = tempfile.TemporaryDirectory(prefix="test_flash_safe_")
        self.addCleanup(tmp.cleanup)
        tool_path = os.path.join(tmp.name, "fake_uboot.py")
        open(tool_path, "w", encoding="utf-8").write(FAKE_UBOOT_SCRIPT)
        cfg_devs = []
        for idx, (dev_id, data) in enumerate(devices):
            bpath = os.path.join(tmp.name, f"dev{idx}.bin")
            open(bpath, "wb").write(data)
            cfg_devs.append({"id": dev_id, "bank_b_path": bpath})
        cfg_path = os.path.join(tmp.name, "cfg.json")
        log_path = os.path.join(tmp.name, "log.json")
        json.dump(
            {"devices": cfg_devs, "multi_dev_prompt": multi_dev_prompt},
            open(cfg_path, "w", encoding="utf-8"),
        )
        args = argparse.Namespace(device=None, uboot_tool=tool_path, sudo=False, cmd="rollback")
        env_patch = {"FAKE_UBOOT_CFG": cfg_path, "FAKE_UBOOT_LOG": log_path}
        return args, env_patch, log_path

    def test_rollback_succeeds_in_single_session_and_prevents_device_drift(self) -> None:
        # Simulate TWO devices where a 2nd launch would drift onto blank `/dev/sg1`.
        # Because rollback holds ONE single UbootSession, ALL reads + erase stay bound to `/dev/sg0`.
        args, env_patch, log_path = self._run_with_fake_uboot(
            [("/dev/sg0", self.valid_bank), ("/dev/sg1", b"\xFF" * 0x1000)]
        )
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_rollback(args)
        self.assertEqual(rc, 0)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        cmds = [e["cmd"] for e in log["events"]]
        devs = {e["device"] for e in log["events"]}
        self.assertEqual(devs, {"/dev/sg0"})
        self.assertTrue(any(c.startswith("read 0x7c000 0x1000 ") for c in cmds))
        self.assertIn("erase 0x3000 0x1000", cmds)
        self.assertIn("reset", cmds)

    def test_rollback_refuses_erase_when_bank_b_header_is_blank(self) -> None:
        args, env_patch, log_path = self._run_with_fake_uboot([("/dev/sg0", b"\xFF" * 0x1000)])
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
        args, env_patch, log_path = self._run_with_fake_uboot([("/dev/sg0", bytes(corrupt))])
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError):
                flash_safe.cmd_rollback(args)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        for ev in log["events"]:
            self.assertFalse(ev["cmd"].startswith("erase"))

    def test_rollback_refuses_ambiguous_multi_device_selection(self) -> None:
        args, env_patch, log_path = self._run_with_fake_uboot(
            [("/dev/sg0", self.valid_bank), ("/dev/sg1", b"\xFF" * 0x1000)],
            multi_dev_prompt=True,
        )
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(RuntimeError) as ctx:
                flash_safe.cmd_rollback(args)
        self.assertIn("--device", str(ctx.exception))
        log = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(log["sessions"], 1)
        self.assertEqual(log["events"], [])


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(FlashSafeRollbackTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print("[PASS] flash_safe.py Single-Device Live Bank-B Rollback Gate")
