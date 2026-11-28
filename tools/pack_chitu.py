#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Pack and verify chitu-pro2-cfw images for JieLi AC6951C (BR23).

Supports all 3 verified Pro2-HD image formats:
  1. .dec.bin   : 0xC0-byte 6-entry JieLi isd directory + app.bin + 880B cfg_tool.bin
  2. .enc.bin   : JieLi ENC (seed 0xA80F, 32-byte blocks) scrambled OTA/bank payload
  3. _bankA.bin : 32-byte Dual-Bank selector header (fixed 0xFFFF LFSR XOR) + .enc.bin,
                  ready for direct UBOOT write to Bank A @0x003000 (preserving Bank B @0x07C000).
"""
import argparse
import binascii
import hashlib
import os
import struct
import sys

ENC_KEY = 0xA80F
HEADER_SIZE = 0xC0
BANK_MAX_SIZE = 0x00079000   # Bank A 0x003000..0x07BFFF (484 KB)
PRCT_SIZE = 0x000F5000
STOCK_CFG_OFFSET = 0x5AE6C
STOCK_CFG_SIZE = 0x370

# Exact 20-byte tail observed in stock BR23 dual-bank headers (0x003000 & 0x07C000)
DUAL_BANK_FLAG = 0xFE7F
DUAL_BANK_TAIL20 = bytes.fromhex("a952852b77cf9e1d3a74e8d0a001e255ffb9612d")

NAME_APP_HEAD = b"app_area_head\x00\xff\xff"
NAME_APP_BIN  = b"app.bin\x00\xff\xff\xff\xff\xff\xff\xff\xff"
NAME_CFG_TOOL = b"cfg_tool.bin\x00\xff\xff\xff"
NAME_VM       = b"VM\x00\xff\xff\xff\xff\xff\xff\xff\xff\xff\x00\x90\x00\x00"
NAME_PRCT     = b"PRCT\x00\xff\xff\xff\xff\xff\xff\xffCODE"
NAME_BTIF     = b"BTIF\x00\xff\xff\xff\xff\xff\xff\xffAUTO"


def crc16_jl(data: bytes) -> int:
    return binascii.crc_hqx(data, 0)


def enc_scramble(data: bytes, key: int = ENC_KEY) -> bytes:
    out = bytearray(len(data))
    for off in range(0, len(data), 32):
        reg = key ^ (off >> 2)
        for i in range(min(32, len(data) - off)):
            out[off + i] = data[off + i] ^ (reg & 0xFF)
            reg = ((reg << 1) & 0xFFFF) ^ (0x1021 if reg & 0x8000 else 0)
    return bytes(out)


def xor32_fixed_ffff(block32: bytes) -> bytes:
    assert len(block32) == 32
    out = bytearray(32)
    reg = 0xFFFF
    for i in range(32):
        out[i] = block32[i] ^ (reg & 0xFF)
        reg = ((reg << 1) & 0xFFFF) ^ (0x1021 if reg & 0x8000 else 0)
    return bytes(out)


def make_isd_entry(dcrc: int, addr: int, size: int, flags: int, rsv: int, name16: bytes) -> bytes:
    assert len(name16) == 16
    body = struct.pack("<HIIHH", dcrc, addr, size, flags, rsv) + name16
    hcrc = crc16_jl(body)
    return struct.pack("<H", hcrc) + body


def make_bank_header(enc_payload: bytes, seq_num: int) -> bytes:
    if len(enc_payload) + 32 > BANK_MAX_SIZE:
        raise ValueError(f"Dual-bank image 0x{len(enc_payload)+32:x} exceeds Bank A limit 0x{BANK_MAX_SIZE:x}")
    dcrc = crc16_jl(enc_payload)
    body = struct.pack("<HHHI", DUAL_BANK_FLAG, dcrc, seq_num & 0xFFFF, len(enc_payload)) + DUAL_BANK_TAIL20
    hcrc = crc16_jl(body)
    plain = struct.pack("<H", hcrc) + body
    return xor32_fixed_ffff(plain)


def _extract_cfg_from_dec(dec: bytes) -> bytes | None:
    if len(dec) < HEADER_SIZE or dec[16:29] != b"app_area_head":
        return None
    for idx in range(6):
        ent = dec[idx * 32 : (idx + 1) * 32]
        hcrc, dcrc, addr, size, _flags, _rsv = struct.unpack("<HHIIHH", ent[:16])
        name = ent[16:32]
        if name.startswith(b"cfg_tool.bin\x00"):
            if hcrc != crc16_jl(ent[2:32]):
                raise ValueError("Corrupt cfg_tool.bin ISD directory header CRC")
            blob = dec[addr : addr + size]
            if len(blob) != size or crc16_jl(blob) != dcrc:
                raise ValueError("Corrupt cfg_tool.bin payload CRC")
            return blob
    return None


def extract_cfg_tool(source_path: str) -> bytes:
    """Extract cfg_tool.bin from ANY of:
      1) Standalone JieLi cfg_tool.bin (e.g. 880B Pro2-HD or 916B fw-AC63_BT_SDK)
      2) Decrypted Pro2-HD .dec.bin
      3) Encrypted .enc.bin or Dual-Bank _bankA.bin
      4) Full 1 MiB Flash dump (reads Bank B @0x07C000 or Bank A @0x003000)
    """
    raw = open(source_path, "rb").read()
    if 64 <= len(raw) <= 8192 and raw[16:29] != b"app_area_head":
        hdr = xor32_fixed_ffff(raw[:32])
        hcrc, flag, _dcrc, _seq, _sz = struct.unpack("<HHHHI", hdr[:12])
        if not (flag == DUAL_BANK_FLAG and hcrc == crc16_jl(hdr[2:32])):
            if enc_scramble(raw[:HEADER_SIZE])[16:29] != b"app_area_head":
                return raw

    # Full 1 MiB Flash backup dump -> check Bank B (Stock 0.22) first, then Bank A
    if len(raw) >= 0x080000:
        for bank_off in (0x07C000, 0x003000):
            if bank_off + 32 + HEADER_SIZE > len(raw):
                continue
            hdr = xor32_fixed_ffff(raw[bank_off : bank_off + 32])
            hcrc, flag, dcrc, _seq, sz = struct.unpack("<HHHHI", hdr[:12])
            if flag == DUAL_BANK_FLAG and hcrc == crc16_jl(hdr[2:32]) and bank_off + 32 + sz <= len(raw):
                enc = raw[bank_off + 32 : bank_off + 32 + sz]
                if crc16_jl(enc) == dcrc:
                    cfg = _extract_cfg_from_dec(enc_scramble(enc))
                    if cfg:
                        return cfg

    # Direct .dec.bin
    cfg = _extract_cfg_from_dec(raw)
    if cfg:
        return cfg

    # Dual-bank _bankA.bin
    if len(raw) >= 32 + HEADER_SIZE:
        hdr = xor32_fixed_ffff(raw[:32])
        hcrc, flag, dcrc, _seq, sz = struct.unpack("<HHHHI", hdr[:12])
        if flag == DUAL_BANK_FLAG and hcrc == crc16_jl(hdr[2:32]) and sz == len(raw) - 32:
            cfg = _extract_cfg_from_dec(enc_scramble(raw[32:]))
            if cfg:
                return cfg

    # Encrypted .enc.bin
    if len(raw) >= HEADER_SIZE:
        cfg = _extract_cfg_from_dec(enc_scramble(raw))
        if cfg:
            return cfg

    # Legacy fixed offset fallback
    if len(raw) >= STOCK_CFG_OFFSET + STOCK_CFG_SIZE:
        return raw[STOCK_CFG_OFFSET : STOCK_CFG_OFFSET + STOCK_CFG_SIZE]

    raise ValueError(
        f"Failed to extract cfg_tool.bin from {source_path} "
        f"(pass a 1 MiB Flash backup, decrypted stock 0.22 image, or 880B cfg_tool.bin)"
    )


def pack_image(
    app_bin_path: str,
    stock_dec_path: str,
    out_dec_path: str,
    out_enc_path: str,
    out_bank_path: str = None,
    seq_num: int = 3,
) -> None:
    app_raw = open(app_bin_path, "rb").read()
    if len(app_raw) == 0:
        raise ValueError("app.bin is empty")
    pad = (-len(app_raw)) % 4
    app_bin = app_raw + (b"\xff" * pad)

    cfg_tool = extract_cfg_tool(stock_dec_path)

    cfg_addr = HEADER_SIZE + len(app_bin)
    total_size = cfg_addr + len(cfg_tool)
    if total_size > BANK_MAX_SIZE - 32:
        raise ValueError(f"Image size 0x{total_size:x} exceeds dual-bank limit 0x{BANK_MAX_SIZE-32:x}")

    e1 = make_isd_entry(crc16_jl(app_bin), HEADER_SIZE, len(app_bin), 0xFF82, 0x0000, NAME_APP_BIN)
    e2 = make_isd_entry(crc16_jl(cfg_tool), cfg_addr, len(cfg_tool), 0xFF82, 0x0000, NAME_CFG_TOOL)
    e3 = make_isd_entry(0xFFFF, 0x000F5000, 0x00009000, 0x8112, 0x0000, NAME_VM)
    e4 = make_isd_entry(0xFFFF, 0x00000000, PRCT_SIZE, 0x8292, 0x0000, NAME_PRCT)
    e5 = make_isd_entry(0xFFFF, 0x000FE000, 0x00001000, 0x8192, 0x0001, NAME_BTIF)

    tail = e1 + e2 + e3 + e4 + e5 + app_bin + cfg_tool
    e0 = make_isd_entry(crc16_jl(tail), 0x01E000C0, total_size, 0xFF83, 0x0001, NAME_APP_HEAD)

    dec_img = e0 + tail
    assert len(dec_img) == total_size

    enc_img = enc_scramble(dec_img)
    assert enc_scramble(enc_img) == dec_img, "ENC round-trip failed"

    os.makedirs(os.path.dirname(os.path.abspath(out_dec_path)), exist_ok=True)
    open(out_dec_path, "wb").write(dec_img)
    open(out_enc_path, "wb").write(enc_img)
    print(f"Packed DEC  : {out_dec_path} ({len(dec_img)} B, app.bin={len(app_bin)} B)")
    print(f"Packed ENC  : {out_enc_path} ({len(enc_img)} B, seed=0x{ENC_KEY:04X})")

    if out_bank_path:
        bank_hdr = make_bank_header(enc_img, seq_num)
        bank_img = bank_hdr + enc_img
        open(out_bank_path, "wb").write(bank_img)
        print(f"Packed BANK : {out_bank_path} ({len(bank_img)} B, 32B hdr seq={seq_num} + ENC)")


def verify_image(path: str) -> bool:
    raw = open(path, "rb").read()
    ok = True
    mode = "DEC"
    enc_payload = None

    if len(raw) >= 32 + HEADER_SIZE:
        hdr_try = xor32_fixed_ffff(raw[:32])
        h_crc, flag, d_crc, seq, sz = struct.unpack("<HHHHI", hdr_try[:12])
        if flag == DUAL_BANK_FLAG and h_crc == crc16_jl(hdr_try[2:32]) and sz == len(raw) - 32:
            mode = f"DUAL-BANK (seq={seq})"
            enc_payload = raw[32:]
            calc_bank_dcrc = crc16_jl(enc_payload)
            b_ok = d_crc == calc_bank_dcrc
            print(f"Verifying {path} ({mode}, {len(raw)} B):")
            print(
                f"  [BANK HDR] flag=0x{flag:04x} seq={seq} size=0x{sz:x} "
                f"hcrc=0x{h_crc:04x} dcrc=0x{d_crc:04x}(calc=0x{calc_bank_dcrc:04x}) -> {'OK' if b_ok else 'FAIL'}"
            )
            ok = ok and b_ok
            dec = enc_scramble(enc_payload)
        elif raw[16:29] == b"app_area_head":
            print(f"Verifying {path} (DEC, {len(raw)} B):")
            dec = raw
        else:
            mode = "ENC 0xA80F"
            enc_payload = raw
            dec = enc_scramble(raw)
            print(f"Verifying {path} ({mode}, {len(raw)} B):")
    else:
        print(f"FAIL: {path} too small ({len(raw)} B)")
        return False

    if dec[16:29] != b"app_area_head":
        print(f"FAIL: {path} does not contain a valid Pro2-HD app_area_head")
        return False

    for i in range(6):
        e = dec[i * 32 : (i + 1) * 32]
        hcrc, dcrc, addr, size, flags, rsv = struct.unpack("<HHIIHH", e[:16])
        name = e[16:32].split(b"\x00", 1)[0].decode("ascii", "replace")
        calc_hcrc = crc16_jl(e[2:32])
        h_ok = hcrc == calc_hcrc
        d_ok = True
        calc_dcrc = None
        if i == 0:
            calc_dcrc = crc16_jl(dec[0x20:])
            d_ok = (dcrc == calc_dcrc) and (size == len(dec)) and (size <= PRCT_SIZE)
        elif i in (1, 2):
            payload = dec[addr : addr + size]
            calc_dcrc = crc16_jl(payload)
            d_ok = (len(payload) == size) and (dcrc == calc_dcrc)
        status = "OK" if (h_ok and d_ok) else "FAIL"
        if status != "OK":
            ok = False
        dcrc_str = f"0x{dcrc:04x}(calc=0x{calc_dcrc:04x})" if calc_dcrc is not None else f"0x{dcrc:04x}"
        print(
            f"  [{i}] {name:14s} addr=0x{addr:08x} size=0x{size:06x} "
            f"hcrc=0x{hcrc:04x} dcrc={dcrc_str} -> {status}"
        )

    if enc_payload is not None:
        rt_ok = enc_scramble(dec) == enc_payload
        print(f"  ENC 0xA80F round-trip -> {'OK' if rt_ok else 'FAIL'}")
        ok = ok and rt_ok

    sha256 = hashlib.sha256(raw).hexdigest()
    print(f"  File CRC-16=0x{crc16_jl(raw):04x}  SHA-256={sha256[:16]}...")
    print(f"Result: {'PASS' if ok else 'FAIL'}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description="chitu-pro2-cfw packer & verifier")
    ap.add_argument("--app", help="Raw app.bin from pi32v2-objcopy -O binary")
    ap.add_argument("--stock-dec", help="Stock decrypted 0.22 image (source of 880B cfg_tool.bin)")
    ap.add_argument("--out-dec", help="Output decrypted container (.dec.bin)")
    ap.add_argument("--out-enc", help="Output ENC 0xA80F image (.enc.bin)")
    ap.add_argument("--out-bank", help="Optional output Dual-Bank A image (32B header + ENC)")
    ap.add_argument("--seq", type=int, default=3, help="Dual-bank sequence number (default: 3)")
    ap.add_argument("--verify", help="Verify an existing .dec.bin, .enc.bin, or _bankA.bin image")
    args = ap.parse_args()

    if args.verify:
        return 0 if verify_image(args.verify) else 1

    if not (args.app and args.stock_dec and args.out_dec and args.out_enc):
        ap.error("Provide --app, --stock-dec, --out-dec, and --out-enc (or --verify)")

    pack_image(args.app, args.stock_dec, args.out_dec, args.out_enc, args.out_bank, args.seq)
    ok = verify_image(args.out_dec) and verify_image(args.out_enc)
    if args.out_bank:
        ok = ok and verify_image(args.out_bank)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
