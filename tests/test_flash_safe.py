#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/flash_safe.py live Bank-B rollback verification gate."""
import argparse
import os
import sys
import unittest
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))

import flash_safe  # noqa: E402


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

    def _make_args(self) -> argparse.Namespace:
        return argparse.Namespace(device=None, uboot_tool=None, sudo=False, cmd="rollback")

    def _mock_uboot_runner(self, bank_b_image: bytes, recorded_cmds: list[list[str]]):
        def _runner(_args, commands: list[str]) -> None:
            recorded_cmds.append(list(commands))
            for cmd in commands:
                parts = cmd.split()
                if parts[0] == "read":
                    addr = int(parts[1], 16)
                    length = int(parts[2], 16)
                    out_path = parts[3]
                    assert addr == flash_safe.BANK_B_ADDR
                    data = bank_b_image[:length]
                    if len(data) < length:
                        data = data + b"\xFF" * (length - len(data))
                    with open(out_path, "wb") as f:
                        f.write(data)
        return _runner

    def test_rollback_succeeds_after_verifying_healthy_live_bank_b(self) -> None:
        recorded: list[list[str]] = []
        with mock.patch.object(
            flash_safe, "run_uboot", side_effect=self._mock_uboot_runner(self.valid_bank, recorded)
        ):
            rc = flash_safe.cmd_rollback(self._make_args())
        self.assertEqual(rc, 0)
        self.assertEqual(len(recorded), 3)
        self.assertTrue(recorded[0][0].startswith("read 0x7c000 0x1000 "))
        self.assertTrue(recorded[1][0].startswith("read 0x7c000 "))
        self.assertEqual(recorded[2], ["erase 0x3000 0x1000", "reset"])

    def test_rollback_refuses_erase_when_bank_b_header_is_blank(self) -> None:
        recorded: list[list[str]] = []
        blank_bank = b"\xFF" * 0x1000
        with mock.patch.object(
            flash_safe, "run_uboot", side_effect=self._mock_uboot_runner(blank_bank, recorded)
        ):
            with self.assertRaises(ValueError):
                flash_safe.cmd_rollback(self._make_args())
        # Must abort after header read with ZERO erase commands issued
        self.assertEqual(len(recorded), 1)
        for batch in recorded:
            for c in batch:
                self.assertFalse(c.startswith("erase"))

    def test_rollback_refuses_erase_when_bank_b_payload_crc_corrupt(self) -> None:
        recorded: list[list[str]] = []
        corrupt = bytearray(self.valid_bank)
        corrupt[1024] ^= 0xFF
        with mock.patch.object(
            flash_safe, "run_uboot", side_effect=self._mock_uboot_runner(bytes(corrupt), recorded)
        ):
            with self.assertRaises(ValueError):
                flash_safe.cmd_rollback(self._make_args())
        # Must read header + body, detect CRC mismatch, and issue ZERO erase commands
        self.assertEqual(len(recorded), 2)
        for batch in recorded:
            for c in batch:
                self.assertFalse(c.startswith("erase"))


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(FlashSafeRollbackTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print("[PASS] flash_safe.py Live Bank-B Rollback Verification Gate")
