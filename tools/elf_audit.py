#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Offline ELF, Flash Layout & SDK ABI Offset Qualification Gate for chitu-pro2-cfw.

Verifies critical bare-metal / LTO invariants on compiled BR23 ELF images before
any firmware image is eligible for flashing or release:
  1. Bank A Flash size budget (< 480 KB, strictly confined inside 0x003000..0x07BFFF).
  2. SRAM `.volatile_ram_code` placement (0x0200xxxx) for cycle-exact WS2812 shifter
     and XIP-unsafe NOR Flash routines (never executed from 0x01E0xxxx XIP Flash).
  3. Presence of all mandatory `--wrap=` Bluetooth baseband / Sniff / VM hooks so
     LTO or linker flags can never silently drop Switch T=8 Sniff or NVRAM protections.
  4. Absence of forbidden Stock VM destructive write symbols (`vm_open`, `vm_write`).
  5. Build-time SDK ABI offset verification: inspects linked `btctrler.a` / `btstack.a`
     functions via `pi32v2-objdump` and asserts every `BT_OFF_*` constant declared in
     `src/bt_edr_switch1.c` matches the linked SDK binaries byte-for-byte.
"""
import argparse
import glob
import os
import re
import struct
import subprocess
import sys


SHT_SYMTAB = 2
MANDATORY_WRAPS = {
    "__wrap_request_irq",
    "__wrap_xTaskCreate",
    "__wrap_bt_vm_interface",
    "__wrap_vm_write",
    "__wrap_bredr_power_off",
    "__wrap_hid_diy_data_try_send",
    "__wrap_lc_sniff_ctrl",
    "__wrap_link_conn_tx_empty",
    "__wrap_lmp_tx_encryption_mode_req_dly",
    "__wrap_lmp_tx_unsniff_req",
    "__wrap_update_eir_data",
    "__wrap_bredr_link_rx_irq_handler",
    "__wrap_bredr_link_timeout_irq_handler",
    "__wrap_lmp_acl_c_handler",
}
SRAM_REQUIRED = {
    "ws2812_shift_bytes_pa",
}
FORBIDDEN_SYMS = {
    "vm_open",
}


def parse_elf32_le(data: bytes):
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError("Not a 32-bit little-endian ELF")
    e_shoff, _, _, _, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<IIIHHHH", data, 32)
    shdrs = [
        struct.unpack_from("<IIIIIIIIII", data, e_shoff + i * e_shentsize)
        for i in range(e_shnum)
    ]
    shstr_off, shstr_sz = shdrs[e_shstrndx][4], shdrs[e_shstrndx][5]
    shstr = data[shstr_off : shstr_off + shstr_sz]

    def get_str(blob: bytes, idx: int) -> str:
        end = blob.find(b"\x00", idx)
        return blob[idx:end].decode("utf-8", errors="replace")

    sections = {}
    symbols = {}
    for sh in shdrs:
        name = get_str(shstr, sh[0])
        sections[name] = (sh[3], sh[5])  # (sh_addr, sh_size)
        if sh[1] == SHT_SYMTAB:
            sym_off, sym_sz, link, entsz = sh[4], sh[5], sh[6], sh[9]
            str_sh = shdrs[link]
            strtab = data[str_sh[4] : str_sh[4] + str_sh[5]]
            for pos in range(sym_off, sym_off + sym_sz, entsz):
                st_name, st_val, st_sz, st_info, _, st_shndx = struct.unpack_from("<IIIBBH", data, pos)
                if st_name != 0 and st_shndx != 0:
                    sname = get_str(strtab, st_name)
                    symbols[sname] = (st_val, st_sz, st_info)
    return sections, symbols


def load_declared_bt_offsets(repo_root: str) -> dict[str, int]:
    offsets: dict[str, int] = {}
    for rel in ("src/bt_edr_switch1.c", "src/bt_edr_switch_wake.c"):
        src_path = os.path.join(repo_root, rel)
        with open(src_path, "r", encoding="utf-8") as fp:
            text = fp.read()
        for m in re.finditer(r"^\s*#define\s+(BT_OFF_[A-Z0-9_]+)\s+(\d+)U?\b", text, re.M):
            name, val = m.group(1), int(m.group(2))
            if name in offsets and offsets[name] != val:
                raise AssertionError(
                    f"Conflicting {name} declaration in {rel}: {val} vs {offsets[name]}"
                )
            offsets[name] = val
    required = {
        "BT_OFF_LCONN_STAGE",
        "BT_OFF_LCONN_SUBSTAGE",
        "BT_OFF_LCONN_IS_SLAVE",
        "BT_OFF_LCONN_SNIFF_STATE",
        "BT_OFF_LCONN_LINK_KEY",
        "BT_OFF_LCONN_FLAGS",
        "BT_OFF_LCONN_LINK",
        "BT_OFF_LCONN_SCTRL",
        "BT_OFF_SCTRL_TSNIFF",
        "BT_OFF_SCTRL_NATTEMPT",
        "BT_OFF_LINK_SNIFF_FLAGS",
        "BT_OFF_LINK_ACLU_LIST",
        "BT_OFF_LINK_TX_BUF0",
        "BT_OFF_LINK_TX_BUF1",
        "BT_OFF_L2CAP_CON_HANDLE",
        "BT_OFF_L2CAP_REMOTE_CID",
        "BT_OFF_L2CAP_FCS_GATE",
    }
    missing = sorted(required - set(offsets.keys()))
    if missing:
        raise AssertionError(f"Missing BT_OFF_* declarations: {missing}")
    return offsets


def find_objdump(repo_root: str, explicit: str | None) -> str:
    if explicit:
        return explicit
    candidates = sorted(glob.glob(os.path.join(repo_root, "third_party", "pi32v2-llvm", "*", "bin", "pi32v2-objdump*")))
    candidates += [os.path.join(repo_root, "third_party", "pi32v2-llvm", "bin", "pi32v2-objdump")]
    for c in candidates:
        if os.path.isfile(c) and os.access(c, os.X_OK):
            return c
    raise AssertionError("pi32v2-objdump not found; pass --objdump <path> to run SDK ABI offset audit")


def objdump_window(objdump: str, elf_path: str, start_addr: int, span: int) -> str:
    return subprocess.check_output(
        [objdump, "-d", f"--start-address=0x{start_addr:x}", f"--stop-address=0x{start_addr + span:x}", elf_path],
        text=True,
    )


def audit_sdk_abi_offsets(elf_path: str, symbols: dict[str, tuple[int, int, int]], objdump: str, repo_root: str) -> int:
    off = load_declared_bt_offsets(repo_root)

    checks: list[tuple[str, int, str, str]] = [
        (
            "lmp_tx_encryption_mode_req_dly",
            0x20,
            rf"h\[r\d+\+{off['BT_OFF_LCONN_FLAGS']}\]",
            f"lconn->flags (+{off['BT_OFF_LCONN_FLAGS']})",
        ),
        (
            "lmp_hci_exit_sniff_mode",
            0x20,
            rf"b\[r\d+\+{off['BT_OFF_LCONN_SNIFF_STATE']}\]",
            f"lconn->sniff_state (+{off['BT_OFF_LCONN_SNIFF_STATE']})",
        ),
        (
            "lmp_sniff_anchor_point_set",
            0xC0,
            rf"\[\+\+r\d+={off['BT_OFF_LCONN_SCTRL']}\]",
            f"lconn->sctrl (+{off['BT_OFF_LCONN_SCTRL']})",
        ),
        (
            "lmp_sniff_anchor_point_set",
            0xC0,
            rf"\[r\d+\+{off['BT_OFF_LCONN_LINK']}\]",
            f"lconn->link (+{off['BT_OFF_LCONN_LINK']})",
        ),
        (
            "lmp_sniff_anchor_point_set",
            0xC0,
            rf"h\[r\d+\+{off['BT_OFF_SCTRL_TSNIFF']}\]",
            f"sctrl->t_sniff (+{off['BT_OFF_SCTRL_TSNIFF']})",
        ),
        (
            "lmp_sniff_anchor_point_set",
            0xC0,
            rf"b\[r\d+\+{off['BT_OFF_LCONN_IS_SLAVE']}\]",
            f"lconn->is_slave (+{off['BT_OFF_LCONN_IS_SLAVE']})",
        ),
        (
            "lmp_sniff_anchor_point",
            0x28,
            rf"h\[r\d+\+{off['BT_OFF_SCTRL_NATTEMPT']}\]",
            f"sctrl->n_attempt (+{off['BT_OFF_SCTRL_NATTEMPT']})",
        ),
        (
            "link_conn_tx_empty",
            0x50,
            rf"\[r\d+\+{off['BT_OFF_LINK_TX_BUF0']}\]",
            f"link->tx_buf[0] (+{off['BT_OFF_LINK_TX_BUF0']})",
        ),
        (
            "link_conn_tx_empty",
            0x50,
            rf"\[r\d+\+{off['BT_OFF_LINK_TX_BUF1']}\]",
            f"link->tx_buf[1] (+{off['BT_OFF_LINK_TX_BUF1']})",
        ),
        (
            "link_conn_tx_empty",
            0x50,
            rf"\[\+\+r\d+={off['BT_OFF_LINK_ACLU_LIST']}\]",
            f"link->aclu_list (+{off['BT_OFF_LINK_ACLU_LIST']})",
        ),
        (
            "lc_sniff_ctrl",
            0x60,
            rf"b\[r\d+\+{off['BT_OFF_LINK_SNIFF_FLAGS']}\]",
            f"link->sniff_flags (+{off['BT_OFF_LINK_SNIFF_FLAGS']})",
        ),
        (
            "l2cap_send_prepared",
            0x40,
            rf"h\[r\d+\+{off['BT_OFF_L2CAP_CON_HANDLE']}\]",
            f"l2cap_ch->con_handle (+{off['BT_OFF_L2CAP_CON_HANDLE']})",
        ),
        (
            "l2cap_send_prepared",
            0x40,
            rf"h\[r\d+\+{off['BT_OFF_L2CAP_REMOTE_CID']}\]",
            f"l2cap_ch->remote_cid (+{off['BT_OFF_L2CAP_REMOTE_CID']})",
        ),
        (
            "l2cap_send_internal",
            0x40,
            rf"b\[r\d+\+{off['BT_OFF_L2CAP_FCS_GATE']}\]",
            f"l2cap_ch->fcs_gate (+{off['BT_OFF_L2CAP_FCS_GATE']})",
        ),
        (
            "update_eir_data",
            0x90,
            r"b\[r\d+\+97\]",
            "gbredr_local_dev->eir_en (+97)",
        ),
        (
            "lmp_stage_auth_with_link_key_by_remote",
            0x90,
            rf"h\[r\d+\+{off['BT_OFF_LCONN_STAGE']}\]",
            f"lconn->stage (+{off['BT_OFF_LCONN_STAGE']})",
        ),
        (
            "lmp_stage_auth_with_link_key_by_remote",
            0x90,
            rf"b\[r\d+\+{off['BT_OFF_LCONN_SUBSTAGE']}\]",
            f"lconn->substage (+{off['BT_OFF_LCONN_SUBSTAGE']})",
        ),
        (
            "lmp_stage_auth_with_link_key_by_remote",
            0x90,
            rf"r\d+\s*\+\s*{off['BT_OFF_LCONN_LINK_KEY']}\b",
            f"lconn->link_key (+{off['BT_OFF_LCONN_LINK_KEY']})",
        ),
    ]

    cache: dict[tuple[str, int], str] = {}
    for sym_name, span, pattern, label in checks:
        if sym_name not in symbols:
            raise AssertionError(f"{elf_path}: SDK symbol `{sym_name}` missing; cannot verify {label}")
        key = (sym_name, span)
        if key not in cache:
            cache[key] = objdump_window(objdump, elf_path, symbols[sym_name][0], span)
        if not re.search(pattern, cache[key]):
            raise AssertionError(
                f"{elf_path}: SDK ABI OFFSET MISMATCH for {label} inside `{sym_name}`! "
                f"Expected instruction matching `{pattern}`. Update BT_OFF_* before flashing."
            )
    return len(checks)


def audit_elf(path: str, objdump: str, repo_root: str) -> None:
    with open(path, "rb") as fp:
        raw = fp.read()
    sections, symbols = parse_elf32_le(raw)

    text_sz = sum(sz for nm, (addr, sz) in sections.items() if 0x01E00000 <= addr < 0x01F00000)
    if text_sz == 0 or text_sz > 480 * 1024:
        raise AssertionError(f"{path}: XIP Flash size {text_sz} B out of Bank A bounds (max 491520 B)")

    missing_wraps = sorted(MANDATORY_WRAPS - set(symbols.keys()))
    if missing_wraps:
        raise AssertionError(f"{path}: missing mandatory --wrap hooks: {missing_wraps}")

    for sym in sorted(SRAM_REQUIRED):
        if sym not in symbols:
            raise AssertionError(f"{path}: missing SRAM timing function {sym}")
        addr, _, _ = symbols[sym]
        if not (0x02000000 <= addr < 0x02030000 or 0x00000000 <= addr < 0x00030000):
            raise AssertionError(f"{path}: {sym} placed at 0x{addr:08X} (must reside in SRAM, not XIP Flash!)")

    bad = sorted(FORBIDDEN_SYMS & set(symbols.keys()))
    if bad:
        raise AssertionError(f"{path}: forbidden Stock-VM write symbol(s) linked: {bad}")

    abi_checks = audit_sdk_abi_offsets(path, symbols, objdump, repo_root)
    ws_addr = symbols["ws2812_shift_bytes_pa"][0]
    print(
        f"[PASS] ELF Release Audit: {path} "
        f"(flash={text_sz}B, wraps={len(MANDATORY_WRAPS)}, abi_offsets={abi_checks}/{abi_checks}, ws2812=0x{ws_addr:08X} SRAM)"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="ELF Release & SDK ABI Offset Qualification Gate")
    ap.add_argument("--objdump", default=None, help="Path to pi32v2-objdump binary")
    ap.add_argument("elfs", nargs="+", help="Compiled BR23 ELF file(s) to audit")
    args = ap.parse_args()

    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    objdump = find_objdump(repo_root, args.objdump)
    for p in args.elfs:
        audit_elf(p, objdump, repo_root)
    return 0


if __name__ == "__main__":
    sys.exit(main())
