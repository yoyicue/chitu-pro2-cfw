#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Safety-first Backup, Bank-A Flash, and Bank-B Rollback wrapper for chitu-pro2-cfw.

Enforces hardware safety invariants before touching SPI NOR Flash:
  1. `backup`   : Dumps the full 1 MiB Flash (0x000000..0x100000), verifies key_mac
                  (0x0FF000) & Bank B Stock 0.22 (0x07C000) CRC-16, and optionally
                  extracts cfg_tool.bin for building CFW without third-party binaries.
  2. `flash`    : REFUSES to write unless a verified 1 MiB backup is supplied AND
                  Bank B Stock 0.22 is proven healthy AND the Bank-A image passes full
                  0xFE7F/CRC-16/0xA80F verification. Strictly writes ONLY 0x003000!
  3. `rollback` : Erases ONLY the 4 KB Bank-A selector sector (0x003000..0x003FFF)
                  and resets straight back into untouched Bank B Stock 0.22.
"""
import argparse
import os
import queue
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
import fetch_deps  # noqa: E402
import pack_chitu  # noqa: E402

FLASH_SIZE = 0x100000
BANK_A_ADDR = 0x003000
BANK_B_ADDR = 0x07C000
BANK_B_END_LIMIT = 0x0F0000
KEY_MAC_ADDR = 0x0FF000


def find_uboot_tool(explicit: str | None) -> list[str]:
    if explicit:
        return [sys.executable, explicit]
    repo_root = os.path.dirname(SCRIPT_DIR)
    env_tool = os.environ.get("JL_UBOOT_TOOL")
    candidates = [
        env_tool,
        os.path.join(repo_root, "third_party", "jl-uboot-tool", "jluboottool.py"),
    ]
    for c in candidates:
        if c and os.path.exists(c):
            return [sys.executable, os.path.abspath(c)]
    exe = shutil.which("jluboottool.py") or shutil.which("jluboottool")
    if exe:
        return [exe]
    raise FileNotFoundError(
        "jluboottool.py not found. Run `python3 tools/fetch_deps.py` or pass --uboot-tool <path>."
    )


def parse_bank_b_header(hdr_raw: bytes) -> tuple[int, int, int]:
    """Validate 32-byte Bank-B dual-bank header; returns (seq, size, data_crc)."""
    if len(hdr_raw) < 32:
        raise ValueError(f"Bank B header too short ({len(hdr_raw)} B < 32 B)!")
    hdr_b = pack_chitu.xor32_fixed_ffff(hdr_raw[:32])
    hcrc, flag, dcrc, seq, sz = struct.unpack("<HHHHI", hdr_b[:12])
    if flag != pack_chitu.DUAL_BANK_FLAG or hcrc != pack_chitu.crc16_jl(hdr_b[2:32]):
        raise ValueError("Bank B (0x07C000) does not have a valid 0xFE7F dual-bank header!")
    if sz < 64 or BANK_B_ADDR + 32 + sz > BANK_B_END_LIMIT:
        raise ValueError(f"Bank B size 0x{sz:x} out of range (must fit below 0x{BANK_B_END_LIMIT:x})!")
    return seq, sz, dcrc


def validate_bank_b_bytes(bank_b_raw: bytes) -> dict:
    """Validate full Bank-B dual-bank header, encrypted payload CRC-16, and app_area_head."""
    seq, sz, dcrc = parse_bank_b_header(bank_b_raw)
    if len(bank_b_raw) < 32 + sz:
        raise ValueError(f"Bank B readback truncated ({len(bank_b_raw)} B < {32 + sz} B)!")
    enc_b = bank_b_raw[32 : 32 + sz]
    calc_dcrc = pack_chitu.crc16_jl(enc_b)
    if calc_dcrc != dcrc:
        raise ValueError(f"Bank B CRC-16 mismatch (hdr=0x{dcrc:04x}, calc=0x{calc_dcrc:04x})!")

    dec_b = pack_chitu.enc_scramble(enc_b)
    if dec_b[16:29] != b"app_area_head":
        raise ValueError("Bank B ENC 0xA80F decode did not yield app_area_head!")

    return {
        "bank_b_seq": seq,
        "bank_b_size": sz,
        "bank_b_crc": dcrc,
        "cfg_tool_ok": pack_chitu._extract_cfg_from_dec(dec_b) is not None,
    }


def _parse_valid_fe7f_slot(slot_raw: bytes, max_len: int) -> dict | None:
    """Validate a 0xFE7F dual-bank slot (Bank A or Bank B); returns parsed dict or None."""
    if len(slot_raw) < 32:
        return None
    hdr = pack_chitu.xor32_fixed_ffff(slot_raw[:32])
    hcrc, flag, dcrc, seq, sz = struct.unpack("<HHHHI", hdr[:12])
    if flag != pack_chitu.DUAL_BANK_FLAG or hcrc != pack_chitu.crc16_jl(hdr[2:32]):
        return None
    if sz < 64 or 32 + sz > max_len or len(slot_raw) < 32 + sz:
        return None
    enc = slot_raw[32 : 32 + sz]
    if pack_chitu.crc16_jl(enc) != dcrc:
        return None
    dec = pack_chitu.enc_scramble(enc)
    if dec[16:29] != b"app_area_head":
        return None
    return {"seq": seq, "size": sz, "crc": dcrc, "enc": enc, "dec": dec}


def validate_backup_1m_bytes(raw: bytes) -> dict:
    if len(raw) != FLASH_SIZE:
        raise ValueError(f"Backup size {len(raw)} B != expected 1 MiB ({FLASH_SIZE} B)")

    # 1. Verify key_mac sector (0x0FF000) is not blank/erased
    km = raw[KEY_MAC_ADDR : KEY_MAC_ADDR + 0x1000]
    if all(b == 0xFF for b in km) or all(b == 0x00 for b in km):
        raise ValueError("key_mac sector (0x0FF000) looks blank — backup may be invalid!")

    # 2. Verify Bank B (0x07C000) recovery image header & CRC-16
    return validate_bank_b_bytes(raw[BANK_B_ADDR:BANK_B_END_LIMIT])


def validate_backup_1m(path: str) -> dict:
    if not os.path.exists(path):
        raise ValueError(f"Backup file not found: {path}")
    with open(path, "rb") as f:
        raw = f.read()
    return validate_backup_1m_bytes(raw)


def _atomic_write_bytes(dst_path: str, data: bytes) -> None:
    """Write `data` to a same-directory temp file, fsync, and atomically replace `dst_path`."""
    dst_abs = os.path.abspath(dst_path)
    dst_dir = os.path.dirname(dst_abs) or "."
    os.makedirs(dst_dir, exist_ok=True)
    tmp_path: str | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb",
            dir=dst_dir,
            prefix=f".{os.path.basename(dst_abs)}.",
            suffix=".tmp",
            delete=False,
        ) as f:
            tmp_path = f.name
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, dst_abs)
        tmp_path = None
    finally:
        if tmp_path is not None and os.path.exists(tmp_path):
            try:
                os.unlink(tmp_path)
            except OSError:
                pass


def _paths_collide(path_a: str, path_b: str) -> bool:
    if os.path.realpath(path_a) == os.path.realpath(path_b):
        return True
    if os.path.exists(path_a) and os.path.exists(path_b):
        try:
            return os.path.samefile(path_a, path_b)
        except OSError:
            return False
    return False


def _build_uboot_cmd(args: argparse.Namespace, commands: list[str] | None, unbuffered: bool = False) -> list[str]:
    if sys.platform == "darwin":
        raise RuntimeError(
            "macOS kernel driver `IOUSBMassStorageDriver` exclusively locks BR23UBOOT1.00 (4c4a:2342, "
            "SCSI Type 0x00) and blocks user-space libusb / raw SCSI passthrough.\n"
            "  - Compiling (`make editions`) and BLE UBOOT trigger (`chitu_ota.py ble-ota --uboot`) work natively on macOS.\n"
            "  - For 1 MiB backup / Bank-A flash (`flash_safe.py` / `jl-uboot-tool`), please run on Linux, Windows,\n"
            "    or a macOS Linux VM (UTM / Parallels / VMware) with USB passthrough (plug directly into a native Mac USB-C port, avoiding Hubs)."
        )
    tool = list(find_uboot_tool(args.uboot_tool))
    if sys.platform == "win32":
        # Defensively ensure upstream jl-uboot-tool/scsiio/win32port.py has 64-bit Win32 ctypes prototypes
        # before opening \\.\HardDiskVolume* (prevents 64-bit HANDLE truncation / WDF handle leaks).
        tool_script = tool[-1] if len(tool) >= 1 else ""
        if tool_script and os.path.exists(tool_script):
            fetch_deps.patch_uboot_tool_win32(os.path.dirname(os.path.abspath(tool_script)))
    if len(tool) >= 2 and os.path.basename(tool[0]).lower().startswith("python"):
        py_flags = ["-X", "utf8"]
        if unbuffered:
            py_flags.append("-u")
        tool = [tool[0]] + py_flags + tool[1:]
    cmd = ([] if not args.sudo else ["sudo"]) + tool
    if args.device:
        cmd += ["--device", args.device]
    cmd += ["--chip", "BR23"]
    if commands:
        cmd += commands
    return cmd


def _utf8_subprocess_env() -> dict[str, str]:
    env = os.environ.copy()
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    return env


def run_uboot(args: argparse.Namespace, commands: list[str]) -> None:
    cmd = _build_uboot_cmd(args, commands, unbuffered=False)
    print("Running:", " ".join(cmd))
    subprocess.run(cmd, check=True, env=_utf8_subprocess_env())


class UbootSession:
    """Single-process interactive jluboottool session bound to ONE opened device handle.

    Prevents device drift across multi-step operations (read Bank B -> verify CRC -> erase Bank A)
    even when `--device` is omitted, because jluboottool opens `JL_MSCDevice(devpath)` once and
    keeps that exact OS handle open across every command in `DasShell.cmdloop()`.
    """

    PROMPT = b"=>JL: "
    MULTI_DEV_MARKERS = (b"please choose", b"[0..")
    ERROR_MARKERS = (
        "Traceback (most recent call last)",
        "SCSIException",
        "Can't open file",
        "Failed",
        "Not enough arguments",
        "is not a number",
    )

    def __init__(self, args: argparse.Namespace, startup_timeout: float = 60.0) -> None:
        self._args = args
        self._startup_timeout = startup_timeout
        self._proc: subprocess.Popen[bytes] | None = None
        self._q: queue.Queue[bytes | None] = queue.Queue()
        self._buf = bytearray()

    def _reader_loop(self, stream) -> None:
        try:
            while True:
                chunk = stream.read(256)
                if not chunk:
                    break
                self._q.put(chunk)
        finally:
            self._q.put(None)

    def _read_until_prompt(self, timeout: float) -> str:
        deadline = time.monotonic() + timeout
        while True:
            idx = self._buf.find(self.PROMPT)
            if idx != -1:
                out = bytes(self._buf[:idx])
                del self._buf[: idx + len(self.PROMPT)]
                return out.decode("utf-8", errors="replace")
            for marker in self.MULTI_DEV_MARKERS:
                if marker in self._buf:
                    text = bytes(self._buf).decode("utf-8", errors="replace")
                    self._abort_proc()
                    raise RuntimeError(
                        "Multiple BR23 UBOOT devices detected; pass `--device` explicitly "
                        f"to bind rollback to one controller.\n{text}"
                    )
            rem = deadline - time.monotonic()
            if rem <= 0:
                text = bytes(self._buf).decode("utf-8", errors="replace")
                self._abort_proc()
                raise TimeoutError(f"Timed out waiting for UBOOT shell prompt (=>JL: ). Output:\n{text}")
            try:
                chunk = self._q.get(timeout=min(rem, 0.25))
            except queue.Empty:
                continue
            if chunk is None:
                rc = self._proc.wait(timeout=5) if self._proc is not None else -1
                text = bytes(self._buf).decode("utf-8", errors="replace")
                raise RuntimeError(
                    f"UBOOT session exited unexpectedly (rc={rc}) before prompt.\n{text}"
                )
            self._buf.extend(chunk)

    def _abort_proc(self) -> None:
        if self._proc is None:
            return
        try:
            if self._proc.stdin is not None and not self._proc.stdin.closed:
                try:
                    self._proc.stdin.write(b"q\nexit\n")
                    self._proc.stdin.flush()
                except OSError:
                    pass
                self._proc.stdin.close()
        except OSError:
            pass
        if self._proc.poll() is None:
            try:
                self._proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=2)

    def __enter__(self) -> "UbootSession":
        cmd = _build_uboot_cmd(self._args, None, unbuffered=True)
        print("Starting single-device UBOOT session:", " ".join(cmd))
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            bufsize=0,
            env=_utf8_subprocess_env(),
        )
        t = threading.Thread(target=self._reader_loop, args=(self._proc.stdout,), daemon=True)
        t.start()
        self._read_until_prompt(self._startup_timeout)
        return self

    def run_cmd(self, command: str, timeout: float = 120.0) -> str:
        assert self._proc is not None and self._proc.stdin is not None
        self._proc.stdin.write((command + "\n").encode("utf-8"))
        self._proc.stdin.flush()
        out = self._read_until_prompt(timeout)
        for err in self.ERROR_MARKERS:
            if err in out:
                raise RuntimeError(f"UBOOT command `{command}` failed:\n{out}")
        return out

    def finish_with_reset(self, timeout: float = 15.0) -> None:
        assert self._proc is not None and self._proc.stdin is not None
        try:
            self._proc.stdin.write(b"reset\nexit\n")
            self._proc.stdin.flush()
            self._proc.stdin.close()
        except OSError:
            pass
        rc = self._proc.wait(timeout=timeout)
        if rc != 0:
            rem = bytes(self._buf).decode("utf-8", errors="replace")
            raise RuntimeError(f"UBOOT session reset exited with rc={rc}:\n{rem}")

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._proc is None:
            return
        if self._proc.poll() is None:
            try:
                if self._proc.stdin is not None and not self._proc.stdin.closed:
                    self._proc.stdin.write(b"exit\n")
                    self._proc.stdin.flush()
                    self._proc.stdin.close()
                self._proc.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                self._proc.kill()
                self._proc.wait(timeout=2)


def cmd_backup(args: argparse.Namespace) -> int:
    out = os.path.abspath(args.out)
    if os.path.isdir(out):
        raise ValueError(f"Backup output path is a directory: {out}")

    cfg_path: str | None = None
    if args.extract_cfg:
        cfg_path = os.path.abspath(args.extract_cfg)
        if os.path.isdir(cfg_path):
            raise ValueError(f"Config extract path is a directory: {cfg_path}")
        if _paths_collide(out, cfg_path):
            raise ValueError("--extract-cfg and --out must not resolve to the same file!")

    with tempfile.TemporaryDirectory(prefix="chitu_backup_") as tmpdir:
        stage_path = os.path.join(tmpdir, "backup_1m.bin")
        with UbootSession(args) as sess:
            sess.run_cmd(f"read 0x0 0x{FLASH_SIZE:x} {stage_path}", timeout=180.0)
        if not os.path.exists(stage_path):
            raise RuntimeError("UBOOT session did not produce 1 MiB backup file!")
        with open(stage_path, "rb") as f:
            raw = f.read()
        info = validate_backup_1m_bytes(raw)
        cfg_bytes = pack_chitu.extract_cfg_tool(stage_path) if cfg_path is not None else None

    _atomic_write_bytes(out, raw)
    print(f"[PASS] Full 1 MiB Flash backup verified: {out}")
    print(f"       Bank B recovery image: seq={info['bank_b_seq']}, size={info['bank_b_size']} B, CRC=0x{info['bank_b_crc']:04x}")
    if cfg_path is not None and cfg_bytes is not None:
        _atomic_write_bytes(cfg_path, cfg_bytes)
        print(f"[PASS] Extracted {len(cfg_bytes)} B cfg_tool.bin -> {cfg_path}")
    return 0


def _verify_live_bank_b_in_session(sess: UbootSession, tmpdir: str) -> dict:
    hdr_path = os.path.join(tmpdir, "bank_b_hdr.bin")
    sess.run_cmd(f"read 0x{BANK_B_ADDR:x} 0x1000 {hdr_path}")
    if not os.path.exists(hdr_path):
        raise RuntimeError("UBOOT session did not produce Bank B header file!")
    seq, sz, _ = parse_bank_b_header(open(hdr_path, "rb").read())

    read_len = ((32 + sz + 0xFFF) // 0x1000) * 0x1000
    if BANK_B_ADDR + read_len > BANK_B_END_LIMIT:
        read_len = BANK_B_END_LIMIT - BANK_B_ADDR
    print(f"  Reading & CRC-verifying live Bank B on the SAME device ({32 + sz} B, seq={seq})...")
    bank_path = os.path.join(tmpdir, "bank_b_live.bin")
    sess.run_cmd(f"read 0x{BANK_B_ADDR:x} 0x{read_len:x} {bank_path}")
    if not os.path.exists(bank_path):
        raise RuntimeError("UBOOT session did not produce live Bank B image file!")
    info = validate_bank_b_bytes(open(bank_path, "rb").read())
    print(
        f"  [OK] Live Bank B verified healthy: seq={info['bank_b_seq']}, "
        f"size={info['bank_b_size']} B, CRC=0x{info['bank_b_crc']:04x}"
    )
    return info


def cmd_flash(args: argparse.Namespace) -> int:
    print("Step 1/4: Verifying mandatory 1 MiB backup & Bank B recovery image...")
    if not os.path.exists(args.backup):
        raise ValueError(f"Backup file not found: {args.backup}")
    with open(args.backup, "rb") as f:
        backup_raw = f.read()
    info = validate_backup_1m_bytes(backup_raw)
    backup_key_mac = backup_raw[KEY_MAC_ADDR : KEY_MAC_ADDR + 0x1000]
    print(f"  [OK] Backup valid (Bank B seq={info['bank_b_seq']}, {info['bank_b_size']} B, CRC=0x{info['bank_b_crc']:04x})")

    print("Step 2/4: Snapshotting & verifying target Bank-A CFW image...")
    img_src = os.path.abspath(args.image)
    if not os.path.exists(img_src):
        raise ValueError(f"CFW image not found: {img_src}")
    with open(img_src, "rb") as f:
        img_raw = f.read()

    with tempfile.TemporaryDirectory(prefix="chitu_flash_") as tmpdir:
        snap_img = os.path.join(tmpdir, "bankA_verified_snapshot.bin")
        with open(snap_img, "wb") as f:
            f.write(img_raw)
            f.flush()
            os.fsync(f.fileno())

        if not pack_chitu.verify_image(snap_img):
            raise ValueError(f"CFW image verification FAILED: {img_src}")
        if len(img_raw) < 32:
            raise ValueError("Refusing to flash: image too short for 32B dual-bank header!")
        hdr = pack_chitu.xor32_fixed_ffff(img_raw[:32])
        hcrc, flag, _, bank_a_seq, sz = struct.unpack("<HHHHI", hdr[:12])
        if (
            flag != pack_chitu.DUAL_BANK_FLAG
            or hcrc != pack_chitu.crc16_jl(hdr[2:32])
            or sz != len(img_raw) - 32
        ):
            raise ValueError("Refusing to flash: image must be a Dual-Bank `_bankA.bin` (with valid 32B 0xFE7F header)!")
        if len(img_raw) > pack_chitu.BANK_MAX_SIZE:
            raise ValueError(f"Refusing to flash: image {len(img_raw)} B exceeds Bank A limit {pack_chitu.BANK_MAX_SIZE} B!")

        print("Step 3/4: Opening single-device UBOOT session to verify live key_mac ownership & live Bank B...")
        with UbootSession(args) as sess:
            km_path = os.path.join(tmpdir, "live_key_mac.bin")
            sess.run_cmd(f"read 0x{KEY_MAC_ADDR:x} 0x1000 {km_path}")
            if not os.path.exists(km_path):
                raise RuntimeError("UBOOT session did not produce live key_mac dump!")
            live_key_mac = open(km_path, "rb").read()
            if len(live_key_mac) != 0x1000 or live_key_mac != backup_key_mac:
                raise ValueError(
                    "Connected controller key_mac (0x0FF000) does not match --backup; "
                    "refusing to flash with another controller's backup!"
                )
            print("  [OK] Live controller key_mac (0x0FF000) matches supplied --backup!")
            live_b = _verify_live_bank_b_in_session(sess, tmpdir)
            if bank_a_seq <= live_b["bank_b_seq"]:
                raise ValueError(
                    f"Refusing to flash: Bank-A image seq={bank_a_seq} must be strictly higher than "
                    f"live Bank-B seq={live_b['bank_b_seq']} so the bootloader selects Bank A; "
                    f"repack with BANK_SEQ={live_b['bank_b_seq'] + 1} (or --seq {live_b['bank_b_seq'] + 1})!"
                )

            print("Step 4/4: Flashing ONLY Bank A (0x003000) from verified snapshot — Bank B & key_mac UNTOUCHED...")
            sess.run_cmd(f"write 0x{BANK_A_ADDR:x} {snap_img}")
            sess.finish_with_reset()

    print("[DONE] Bank A flashed & controller reset!")
    return 0


def cmd_normalize(args: argparse.Namespace) -> int:
    """Normalize a controller bootstrapped via BLE OTA into canonical Dual-Bank layout.

    Guarantees Bank B (0x07C000) holds the verified untouched original firmware (seq=1),
    saves a verified 1 MiB backup to `--out`, and flashes target CFW into Bank A (0x003000).
    Power-fail safe at every step: Bank B is written and CRC-verified BEFORE touching Bank A.
    """
    out = os.path.abspath(args.out)
    if os.path.isdir(out):
        raise ValueError(f"Backup output path is a directory: {out}")

    cfg_path: str | None = None
    if args.extract_cfg:
        cfg_path = os.path.abspath(args.extract_cfg)
        if os.path.isdir(cfg_path):
            raise ValueError(f"Config extract path is a directory: {cfg_path}")
        if _paths_collide(out, cfg_path):
            raise ValueError("--extract-cfg and --out must not resolve to the same file!")

    print("Step 1/5: Snapshotting & verifying target Bank-A CFW image...")
    img_src = os.path.abspath(args.image)
    if not os.path.exists(img_src):
        raise ValueError(f"CFW image not found: {img_src}")
    with open(img_src, "rb") as f:
        img_raw = f.read()

    with tempfile.TemporaryDirectory(prefix="chitu_norm_") as tmpdir:
        snap_img = os.path.join(tmpdir, "bankA_verified_snapshot.bin")
        with open(snap_img, "wb") as f:
            f.write(img_raw)
            f.flush()
            os.fsync(f.fileno())

        if not pack_chitu.verify_image(snap_img):
            raise ValueError(f"CFW image verification FAILED: {img_src}")
        if len(img_raw) < 32:
            raise ValueError("Refusing to normalize: image too short for 32B dual-bank header!")
        hdr = pack_chitu.xor32_fixed_ffff(img_raw[:32])
        hcrc, flag, target_dcrc, target_seq, sz = struct.unpack("<HHHHI", hdr[:12])
        if (
            flag != pack_chitu.DUAL_BANK_FLAG
            or hcrc != pack_chitu.crc16_jl(hdr[2:32])
            or sz != len(img_raw) - 32
        ):
            raise ValueError("Refusing to normalize: image must be a Dual-Bank `_bankA.bin`!")
        if len(img_raw) > pack_chitu.BANK_MAX_SIZE:
            raise ValueError(f"Refusing to normalize: image {len(img_raw)} B exceeds Bank A limit!")

        print("Step 2/5: Dumping live 1 MiB Flash & inspecting Bank A / Bank B...")
        with UbootSession(args) as sess:
            live_path = os.path.join(tmpdir, "live_1m.bin")
            sess.run_cmd(f"read 0x0 0x{FLASH_SIZE:x} {live_path}", timeout=180.0)
            if not os.path.exists(live_path):
                raise RuntimeError("UBOOT session did not produce live 1 MiB Flash dump!")
            live_raw = open(live_path, "rb").read()
            if len(live_raw) != FLASH_SIZE:
                raise ValueError(f"Live Flash readback {len(live_raw)} B != expected 1 MiB!")

            km = live_raw[KEY_MAC_ADDR : KEY_MAC_ADDR + 0x1000]
            if all(b == 0xFF for b in km) or all(b == 0x00 for b in km):
                raise ValueError("Live key_mac sector (0x0FF000) looks blank; refusing to proceed!")

            a_info = _parse_valid_fe7f_slot(live_raw[BANK_A_ADDR:BANK_B_ADDR], BANK_B_ADDR - BANK_A_ADDR)
            b_info = _parse_valid_fe7f_slot(live_raw[BANK_B_ADDR:BANK_B_END_LIMIT], BANK_B_END_LIMIT - BANK_B_ADDR)

            backup_bytes = bytearray(live_raw)

            if b_info is not None and (a_info is None or b_info["seq"] < a_info["seq"]):
                # Bank B already holds the lower-seq untouched recovery image; NEVER overwrite Bank B!
                print(
                    f"Step 3/5: Bank B already holds canonical recovery image "
                    f"(seq={b_info['seq']}, {b_info['size']} B, CRC=0x{b_info['crc']:04x}) — leaving Bank B untouched!"
                )
                if target_seq <= b_info["seq"]:
                    raise ValueError(
                        f"Refusing to flash: Bank-A image seq={target_seq} must be strictly higher than "
                        f"live Bank-B seq={b_info['seq']}!"
                    )
            elif a_info is not None and (b_info is None or b_info["seq"] > a_info["seq"]):
                # Factory image sits untouched in Bank A; bootstrap CFW ran from Bank B.
                if a_info["crc"] == target_dcrc:
                    raise ValueError(
                        "Refusing to overwrite Bank B: live Bank A CRC matches target CFW image "
                        "(Bank A already contains CFW, not an untouched recovery image)!"
                    )
                if target_seq <= 1:
                    raise ValueError(f"Refusing to normalize: target Bank-A seq={target_seq} must be > 1!")
                canon_b = pack_chitu.make_bank_header(a_info["enc"], 1) + a_info["enc"]
                if BANK_B_ADDR + len(canon_b) > BANK_B_END_LIMIT:
                    raise ValueError("Untouched Bank A recovery image exceeds Bank B capacity!")
                canon_b_path = os.path.join(tmpdir, "canon_bankB.bin")
                with open(canon_b_path, "wb") as f:
                    f.write(canon_b)
                    f.flush()
                    os.fsync(f.fileno())

                print(
                    f"Step 3/5: Promoting untouched Bank A recovery image ({a_info['size']} B, "
                    f"CRC=0x{a_info['crc']:04x}) to Bank B (0x07C000, seq=1)..."
                )
                sess.run_cmd(f"write 0x{BANK_B_ADDR:x} {canon_b_path}")
                live_b = _verify_live_bank_b_in_session(sess, tmpdir)
                if live_b["bank_b_seq"] != 1 or live_b["bank_b_crc"] != a_info["crc"]:
                    raise RuntimeError("Live Bank B readback did not match promoted recovery image!")
                backup_bytes[BANK_B_ADDR : BANK_B_ADDR + len(canon_b)] = canon_b
            else:
                raise ValueError(
                    "Unable to identify an untouched lower-seq recovery image in Bank A or Bank B; "
                    "refusing to modify Flash!"
                )

            print("Step 4/5: Verifying & atomically saving 1 MiB backup...")
            info = validate_backup_1m_bytes(bytes(backup_bytes))
            bk_stage = os.path.join(tmpdir, "canon_backup_1m.bin")
            with open(bk_stage, "wb") as f:
                f.write(backup_bytes)
            cfg_bytes = pack_chitu.extract_cfg_tool(bk_stage) if cfg_path is not None else None
            _atomic_write_bytes(out, bytes(backup_bytes))
            print(
                f"  [OK] Saved verified 1 MiB backup -> {out} "
                f"(Bank B seq={info['bank_b_seq']}, {info['bank_b_size']} B, CRC=0x{info['bank_b_crc']:04x})"
            )
            if cfg_path is not None and cfg_bytes is not None:
                _atomic_write_bytes(cfg_path, cfg_bytes)
                print(f"  [OK] Extracted {len(cfg_bytes)} B cfg_tool.bin -> {cfg_path}")

            print("Step 5/5: Flashing verified CFW into Bank A (0x003000) & resetting...")
            sess.run_cmd(f"write 0x{BANK_A_ADDR:x} {snap_img}")
            sess.finish_with_reset()

    print("[DONE] Dual-Bank normalized (Bank A = CFW, Bank B = verified recovery) & controller reset!")
    return 0


def cmd_rollback(args: argparse.Namespace) -> int:
    print("Step 1/2: Opening single-device UBOOT session & verifying live Bank B (0x07C000)...")
    with tempfile.TemporaryDirectory(prefix="chitu_rollback_") as tmpdir, UbootSession(args) as sess:
        _verify_live_bank_b_in_session(sess, tmpdir)

        print("Step 2/2: Erasing ONLY Bank A 4 KB selector header (0x003000..0x003FFF) & resetting...")
        sess.run_cmd(f"erase 0x{BANK_A_ADDR:x} 0x1000")
        sess.finish_with_reset()

    print("[DONE] Rolled back to verified Bank B image!")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Safe Dual-Bank Backup / Flash / Rollback CLI for chitu-pro2-cfw")
    ap.add_argument("--device", help="UBOOT SG/SCSI device (e.g. /dev/sg0 on Linux)")
    ap.add_argument("--uboot-tool", help="Explicit path to jluboottool.py")
    ap.add_argument("--sudo", action="store_true", help="Invoke jluboottool with sudo (Linux /dev/sg0)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_bk = sub.add_parser("backup", help="Dump & verify full 1 MiB Flash (mandatory before first flash)")
    p_bk.add_argument("--out", default="backup_1m.bin", help="Output 1 MiB dump path")
    p_bk.add_argument("--extract-cfg", help="Also extract 880B cfg_tool.bin to this path")

    p_fl = sub.add_parser("flash", help="Safely flash verified _bankA.bin to Bank A (0x003000)")
    p_fl.add_argument("--backup", required=True, help="Path to your verified 1 MiB Flash backup")
    p_fl.add_argument("image", help="Path to chitu_pro2_pro2hd*_bankA.bin")

    p_nm = sub.add_parser(
        "normalize",
        help="After BLE OTA bootstrap, back up 1 MiB, secure recovery image in Bank B, and flash CFW to Bank A",
    )
    p_nm.add_argument("--out", default="backup_1m.bin", help="Output 1 MiB backup path")
    p_nm.add_argument("--extract-cfg", help="Also extract cfg_tool.bin to this path")
    p_nm.add_argument("image", help="Path to chitu_pro2_pro2hd*_bankA.bin")

    sub.add_parser("rollback", help="Erase 4 KB Bank-A header and boot untouched Bank B recovery firmware")

    args = ap.parse_args()
    if args.cmd == "backup":
        return cmd_backup(args)
    if args.cmd == "flash":
        return cmd_flash(args)
    if args.cmd == "normalize":
        return cmd_normalize(args)
    return cmd_rollback(args)


if __name__ == "__main__":
    sys.exit(main())
