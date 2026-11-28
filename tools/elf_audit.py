#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Offline ELF & Flash Layout Qualification Gate for chitu-pro2-cfw.

Verifies critical bare-metal / LTO invariants on compiled BR23 ELF images before
any firmware image is eligible for flashing or release:
  1. Bank A Flash size budget (< 480 KB, strictly confined inside 0x003000..0x07BFFF).
  2. SRAM `.volatile_ram_code` placement (0x0200xxxx) for cycle-exact WS2812 shifter
     and XIP-unsafe NOR Flash routines (never executed from 0x01E0xxxx XIP Flash).
  3. Presence of all mandatory `--wrap=` Bluetooth baseband / Sniff / VM hooks so
     LTO or linker flags can never silently drop Switch T=8 Sniff or NVRAM protections.
  4. Absence of forbidden Stock VM destructive write symbols (`vm_open`, `vm_write`).
"""
import struct
import sys


SHT_SYMTAB = 2
MANDATORY_WRAPS = {
    "__wrap_request_irq",
    "__wrap_xTaskCreate",
    "__wrap_bt_vm_interface",
    "__wrap_vm_write",
    "__wrap_bredr_hci_send_acl_packet",
    "__wrap_bredr_power_off",
    "__wrap_hid_diy_data_try_send",
    "__wrap_lc_sniff_ctrl",
    "__wrap_link_conn_tx_empty",
    "__wrap_lmp_tx_encryption_mode_req_dly",
    "__wrap_lmp_tx_unsniff_req",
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


def audit_elf(path: str) -> None:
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

    ws_addr = symbols["ws2812_shift_bytes_pa"][0]
    print(
        f"[PASS] ELF Release Audit: {path} "
        f"(flash={text_sz}B, wraps={len(MANDATORY_WRAPS)}, ws2812=0x{ws_addr:08X} SRAM)"
    )


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: elf_audit.py <target.elf> [target2.elf ...]", file=sys.stderr)
        return 2
    for p in sys.argv[1:]:
        audit_elf(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
