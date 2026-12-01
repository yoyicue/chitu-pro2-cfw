#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/flash_safe.py single-device live Bank-B flash & rollback gates."""
import argparse
import hashlib
import json
import os
import sys
import tempfile
import unittest
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))

import flash_safe  # noqa: E402
import pack_chitu  # noqa: E402

FAKE_UBOOT_SCRIPT = r'''
import hashlib, json, os, sys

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
full_1m_path = dev.get("full_1m_path")
full_1m_bytes = open(full_1m_path, "rb").read() if full_1m_path else b""
mutate_on_bank_b = cfg.get("mutate_path_on_bank_b_read")
abort_backup_bytes = cfg.get("abort_backup_after_bytes")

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
    ev = {"session": sess_idx, "device": dev_id, "cmd": cmd}
    parts = cmd.split()
    op = parts[0]
    if op == "read":
        addr = int(parts[1], 0)
        length = int(parts[2], 0)
        out_path = parts[3]
        if addr == 0x0 and length == 0x100000:
            if abort_backup_bytes is not None:
                open(out_path, "wb").write(full_1m_bytes[:abort_backup_bytes])
                state["events"].append(ev)
                json.dump(state, open(log_path, "w", encoding="utf-8"))
                print("SCSIException: USB disconnected mid-read", flush=True)
                sys.exit(1)
            src = full_1m_bytes
        elif addr == 0x07C000:
            if mutate_on_bank_b:
                # Simulate parallel build overwriting the caller's image path mid-flight!
                open(mutate_on_bank_b, "wb").write(b"MUTATED_PARALLEL_BUILD_PAYLOAD" * 1024)
            src = bank_b_bytes
        elif addr == 0x0FF000:
            src = key_mac_bytes
        else:
            raise AssertionError(f"unexpected read addr 0x{addr:x}")
        data = src[:length]
        if len(data) < length:
            data = data + b"\xFF" * (length - len(data))
        open(out_path, "wb").write(data)
    elif op == "write":
        waddr = int(parts[1], 0)
        wpath = parts[2]
        wbytes = open(wpath, "rb").read()
        ev["written_sha256"] = hashlib.sha256(wbytes).hexdigest()
        ev["written_len"] = len(wbytes)
        if waddr == 0x07C000:
            bank_b_bytes = wbytes
        if full_1m_bytes and waddr + len(wbytes) <= len(full_1m_bytes):
            buf = bytearray(full_1m_bytes)
            buf[waddr : waddr + len(wbytes)] = wbytes
            full_1m_bytes = bytes(buf)
    elif op == "erase":
        pass
    elif op == "reset":
        state["events"].append(ev)
        json.dump(state, open(log_path, "w", encoding="utf-8"))
        print("<!> Exiting.. reset ok", flush=True)
        break
    elif op == "exit":
        state["events"].append(ev)
        json.dump(state, open(log_path, "w", encoding="utf-8"))
        print("Bye!", flush=True)
        break
    state["events"].append(ev)
    json.dump(state, open(log_path, "w", encoding="utf-8"))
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
        cls.valid_bank_a = open(cls.img_path, "rb").read()
        cls.bank_a_seq, _, _ = flash_safe.parse_bank_b_header(cls.valid_bank_a[:32])
        # Real devices ship Bank B with a lower seq (e.g. seq=2) than Bank A (default seq=3)
        cls.valid_bank = pack_chitu.make_bank_header(cls.valid_bank_a[32:], 2) + cls.valid_bank_a[32:]
        cls.valid_bank_same_seq = cls.valid_bank_a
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
        extra_cfg: dict | None = None,
        out_path: str | None = None,
        extract_cfg: str | None = None,
        bank_a_override: bytes | None = None,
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
            full_path = os.path.join(tmp.name, f"dev{idx}_full1m.bin")
            buf1m = bytearray(b"\xFF" * flash_safe.FLASH_SIZE)
            if bank_a_override is not None:
                buf1m[flash_safe.BANK_A_ADDR : flash_safe.BANK_A_ADDR + len(bank_a_override)] = bank_a_override
            buf1m[flash_safe.BANK_B_ADDR : flash_safe.BANK_B_ADDR + len(bank_b)] = bank_b
            buf1m[flash_safe.KEY_MAC_ADDR : flash_safe.KEY_MAC_ADDR + 0x1000] = km
            open(full_path, "wb").write(buf1m)
            cfg_devs.append({"id": dev_id, "bank_b_path": bpath, "key_mac_path": kpath, "full_1m_path": full_path})
        cfg_path = os.path.join(tmp.name, "cfg.json")
        log_path = os.path.join(tmp.name, "log.json")
        cfg_obj = {"devices": cfg_devs, "multi_dev_prompt": multi_dev_prompt}
        if extra_cfg:
            cfg_obj.update(extra_cfg)
        json.dump(cfg_obj, open(cfg_path, "w", encoding="utf-8"))
        args = argparse.Namespace(
            device=None,
            uboot_tool=tool_path,
            sudo=False,
            cmd=cmd,
            backup=backup_path,
            image=self.img_path,
            out=out_path,
            extract_cfg=extract_cfg,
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
        write_evs = [e for e in log["events"] if e["cmd"].startswith("write 0x3000 ")]
        self.assertEqual(len(write_evs), 1)
        self.assertEqual(write_evs[0]["written_sha256"], hashlib.sha256(self.valid_bank_a).hexdigest())
        self.assertIn("reset", cmds)

    def test_flash_writes_verified_snapshot_even_if_source_image_mutates_mid_flight(self) -> None:
        # Simulate parallel build overwriting args.image while Step 3 reads live Bank B!
        tmp = tempfile.TemporaryDirectory(prefix="test_flash_toctou_")
        self.addCleanup(tmp.cleanup)
        mutable_img = os.path.join(tmp.name, "mutable_bankA.bin")
        open(mutable_img, "wb").write(self.valid_bank_a)
        expected_sha = hashlib.sha256(self.valid_bank_a).hexdigest()

        tdir, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a)],
            cmd="flash",
            extra_cfg={"mutate_path_on_bank_b_read": mutable_img},
        )
        args.backup = self._make_backup_1m(tdir, self.valid_bank, self.km_unit_a)
        args.image = mutable_img
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_flash(args)
        self.assertEqual(rc, 0)
        # Confirm caller's file was indeed mutated mid-flight, yet UBOOT wrote the verified snapshot!
        self.assertNotEqual(hashlib.sha256(open(mutable_img, "rb").read()).hexdigest(), expected_sha)
        log = json.load(open(log_path, "r", encoding="utf-8"))
        write_evs = [e for e in log["events"] if e["cmd"].startswith("write 0x3000 ")]
        self.assertEqual(len(write_evs), 1)
        self.assertEqual(write_evs[0]["written_sha256"], expected_sha)

    def test_flash_refuses_bank_a_seq_not_higher_than_live_bank_b_seq(self) -> None:
        # Live Bank B has seq=3; BOTH seq=1 (<3) and seq=3 (==3) must be refused!
        tmp = tempfile.TemporaryDirectory(prefix="test_flash_seq_")
        self.addCleanup(tmp.cleanup)
        enc_payload = self.valid_bank_a[32:]
        low_seq_img = os.path.join(tmp.name, "seq1_bankA.bin")
        open(low_seq_img, "wb").write(pack_chitu.make_bank_header(enc_payload, 1) + enc_payload)

        for cand_img, expect_str in ((low_seq_img, "seq=1"), (self.img_path, f"seq={self.bank_a_seq}")):
            tdir, args, env_patch, log_path = self._setup_fake_uboot(
                [("/dev/sg0", self.valid_bank_same_seq, self.km_unit_a)],
                cmd="flash",
            )
            args.backup = self._make_backup_1m(tdir, self.valid_bank_same_seq, self.km_unit_a)
            args.image = cand_img
            with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
                with self.assertRaises(ValueError) as ctx:
                    flash_safe.cmd_flash(args)
            self.assertIn(expect_str, str(ctx.exception))
            log = json.load(open(log_path, "r", encoding="utf-8"))
            for ev in log["events"]:
                self.assertFalse(ev["cmd"].startswith("write"))

    def test_backup_disconnect_preserves_existing_valid_backup_atomically(self) -> None:
        # Pre-populate existing verified 1 MiB backup at `out`; simulate USB disconnect after 4 KiB
        tmp, args, env_patch, _ = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a)],
            cmd="backup",
            extra_cfg={"abort_backup_after_bytes": 4096},
        )
        existing = self._make_backup_1m(tmp, self.valid_bank, self.km_unit_a)
        orig_sha = hashlib.sha256(open(existing, "rb").read()).hexdigest()
        args.out = existing
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(RuntimeError):
                flash_safe.cmd_backup(args)
        # Existing 1 MiB verified backup MUST remain 100% intact!
        self.assertEqual(os.path.getsize(existing), flash_safe.FLASH_SIZE)
        self.assertEqual(hashlib.sha256(open(existing, "rb").read()).hexdigest(), orig_sha)

    def test_backup_refuses_extract_cfg_colliding_with_out_path(self) -> None:
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a)],
            cmd="backup",
        )
        out_path = os.path.join(tmp, "same.bin")
        link_path = os.path.join(tmp, "same_link.bin")
        os.symlink(out_path, link_path)
        args.out = out_path
        args.extract_cfg = link_path
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError) as ctx:
                flash_safe.cmd_backup(args)
        self.assertIn("same file", str(ctx.exception))
        # Must fail BEFORE spawning UBOOT at all!
        self.assertFalse(os.path.exists(log_path))

    def test_backup_atomic_writes_verified_1m_and_extracts_cfg_tool(self) -> None:
        tmp, args, env_patch, _ = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a)],
            cmd="backup",
        )
        out_path = os.path.join(tmp, "fresh_backup.bin")
        cfg_path = os.path.join(tmp, "cfg_tool.bin")
        args.out = out_path
        args.extract_cfg = cfg_path
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_backup(args)
        self.assertEqual(rc, 0)
        self.assertEqual(os.path.getsize(out_path), flash_safe.FLASH_SIZE)
        self.assertGreaterEqual(os.path.getsize(cfg_path), 0x370)

    def test_backup_forces_utf8_subprocess_encoding_for_non_ascii_temp_dir(self) -> None:
        # Simulates Windows Chinese username %TEMP% where parent writes UTF-8 paths to child stdin
        tmp, args, env_patch, _ = self._setup_fake_uboot(
            [("/dev/sg0", self.valid_bank, self.km_unit_a)],
            cmd="backup",
        )
        cjk_tmp = os.path.join(tmp, "测试用户_临时目录")
        os.makedirs(cjk_tmp, exist_ok=True)
        out_path = os.path.join(cjk_tmp, "备份_1m.bin")
        args.out = out_path

        # Verify _build_uboot_cmd injects `-X utf8` and _utf8_subprocess_env sets UTF-8 vars
        with mock.patch.object(sys, "platform", "win32"):
            cmd = flash_safe._build_uboot_cmd(args, None, unbuffered=True)
        self.assertIn("-X", cmd)
        self.assertIn("utf8", cmd)
        utf8_env = flash_safe._utf8_subprocess_env()
        self.assertEqual(utf8_env["PYTHONUTF8"], "1")
        self.assertEqual(utf8_env["PYTHONIOENCODING"], "utf-8")

        # Run full backup under hostile non-UTF-8 ambient env (PYTHONIOENCODING=ascii, PYTHONUTF8=0)
        # with non-ASCII temp dir and non-ASCII destination path — would raise UnicodeDecodeError
        # without flash_safe.py's UTF-8 override!
        env_patch = dict(env_patch, TMPDIR=cjk_tmp, TEMP=cjk_tmp, PYTHONIOENCODING="ascii", PYTHONUTF8="0")
        with (
            mock.patch.object(sys, "platform", "linux"),
            mock.patch.dict(os.environ, env_patch),
            mock.patch.object(tempfile, "tempdir", cjk_tmp),
        ):
            rc = flash_safe.cmd_backup(args)
        self.assertEqual(rc, 0)
        self.assertEqual(os.path.getsize(out_path), flash_safe.FLASH_SIZE)

    def _make_distinct_factory_bank(self, seq: int) -> bytes:
        # Build a valid dual-bank image with a distinct CRC from target CFW (keeping cfg_tool.bin intact)
        dec = bytearray(pack_chitu.enc_scramble(self.valid_bank_a[32:]))
        dec[0x100] ^= 0x5A
        enc = pack_chitu.enc_scramble(bytes(dec))
        return pack_chitu.make_bank_header(enc, seq) + enc

    def test_normalize_promotes_bank_a_recovery_to_bank_b_verifies_saves_backup_and_flashes_bank_a(self) -> None:
        # Simulates post-BLE-OTA bootstrap: Bank A holds untouched factory (seq=2),
        # Bank B holds bootstrap CFW with non-0xFE7F OTA pending flag (0x9d5e, seq=3).
        factory_bank_a = self._make_distinct_factory_bank(seq=2)
        boot_bank_b = bytearray(self.valid_bank_a)
        plain_b = bytearray(pack_chitu.xor32_fixed_ffff(bytes(boot_bank_b[:32])))
        plain_b[2] = 0x5E
        plain_b[3] = 0x9D
        boot_bank_b[:32] = pack_chitu.xor32_fixed_ffff(bytes(plain_b))

        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", bytes(boot_bank_b), self.km_unit_a)],
            cmd="normalize",
            bank_a_override=factory_bank_a,
        )
        out_path = os.path.join(tmp, "normalized_backup.bin")
        args.out = out_path
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_normalize(args)
        self.assertEqual(rc, 0)
        info = flash_safe.validate_backup_1m(out_path)
        self.assertEqual(info["bank_b_seq"], 1)
        self.assertEqual(info["bank_b_crc"], pack_chitu.crc16_jl(factory_bank_a[32:]))
        st = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertEqual(st["sessions"], 1)
        cmds = [e["cmd"] for e in st["events"]]
        idx_w_b = next(i for i, c in enumerate(cmds) if c.startswith("write 0x7c000 "))
        idx_r_b = next(i for i, c in enumerate(cmds) if i > idx_w_b and c.startswith("read 0x7c000 "))
        idx_w_a = next(i for i, c in enumerate(cmds) if c.startswith("write 0x3000 "))
        self.assertLess(idx_w_b, idx_r_b)
        self.assertLess(idx_r_b, idx_w_a)

    def test_normalize_preserves_existing_canonical_bank_b_without_overwriting(self) -> None:
        factory_bank_b = self._make_distinct_factory_bank(seq=1)
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", factory_bank_b, self.km_unit_a)],
            cmd="normalize",
            bank_a_override=self.valid_bank_a,
        )
        out_path = os.path.join(tmp, "canon_backup.bin")
        args.out = out_path
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            rc = flash_safe.cmd_normalize(args)
        self.assertEqual(rc, 0)
        self.assertEqual(flash_safe.validate_backup_1m(out_path)["bank_b_seq"], 1)
        st = json.load(open(log_path, "r", encoding="utf-8"))
        cmds = [e["cmd"] for e in st["events"]]
        self.assertFalse(any(c.startswith("write 0x7c000 ") for c in cmds))
        self.assertTrue(any(c.startswith("write 0x3000 ") for c in cmds))

    def test_normalize_refuses_to_copy_cfw_into_bank_b(self) -> None:
        tmp, args, env_patch, log_path = self._setup_fake_uboot(
            [("/dev/sg0", b"\xFF" * 4096, self.km_unit_a)],
            cmd="normalize",
            bank_a_override=self.valid_bank_a,
        )
        args.out = os.path.join(tmp, "should_not_exist.bin")
        with mock.patch.object(sys, "platform", "linux"), mock.patch.dict(os.environ, env_patch):
            with self.assertRaises(ValueError) as ctx:
                flash_safe.cmd_normalize(args)
        self.assertIn("matches target CFW", str(ctx.exception))
        self.assertFalse(os.path.exists(args.out))
        st = json.load(open(log_path, "r", encoding="utf-8"))
        self.assertFalse(any(e["cmd"].startswith("write ") for e in st["events"]))


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(FlashSafeTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print(f"[PASS] flash_safe.py Single-Device Live Bank-B, key_mac, Snapshot & Atomic Backup Gates ({res.testsRun}/{res.testsRun})")
