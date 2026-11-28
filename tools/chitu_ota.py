#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Safe Host Upgrade CLI for chitu-pro2-cfw (M3.4).

Subcommands:
  1. inspect   <image> : Verify .dec.bin / .enc.bin / _bankA.bin & Bank-A size budget
  2. usb-uboot         : Hands-free reboot into BR23UBOOT1.00 (4c4a:2342) via CDC or HID 0x53/10
  3. ble-ota   <enc>   : Wireless BLE 0xFF10/FF11/FF12 Bank-A upgrade (or --uboot trigger)

Safety guarantee:
  - Never targets Bank B (0x07C000..0x0D7FFF, Stock 0.22 golden recovery image).
"""
import argparse
import asyncio
import binascii
import glob
import os
import struct
import sys
import time

ENC_KEY = 0xA80F
BANK_A_ADDR = 0x003000
BANK_A_MAX = 0x00079000
DUAL_BANK_FLAG = 0xFE7F

UUID_FF01 = "0000ff01-0000-1000-8000-00805f9b34fb"
UUID_FF02 = "0000ff02-0000-1000-8000-00805f9b34fb"
UUID_FF11 = "0000ff11-0000-1000-8000-00805f9b34fb"
UUID_FF12 = "0000ff12-0000-1000-8000-00805f9b34fb"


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


def xor32_ffff(block32: bytes) -> bytes:
    out = bytearray(32)
    reg = 0xFFFF
    for i in range(32):
        out[i] = block32[i] ^ (reg & 0xFF)
        reg = ((reg << 1) & 0xFFFF) ^ (0x1021 if reg & 0x8000 else 0)
    return bytes(out)


def parse_enc_payload(path: str) -> tuple[bytes, str]:
    raw = open(path, "rb").read()
    if len(raw) < 192:
        raise ValueError(f"Image too small: {len(raw)} B")
    hdr_try = xor32_ffff(raw[:32])
    hcrc, flag, dcrc, seq, sz = struct.unpack("<HHHHI", hdr_try[:12])
    if flag == DUAL_BANK_FLAG and hcrc == crc16_jl(hdr_try[2:32]) and sz == len(raw) - 32:
        enc = raw[32:]
        kind = f"DUAL-BANK _bankA.bin (seq={seq}, bank_dcrc=0x{dcrc:04x})"
    elif raw[16:29] == b"app_area_head":
        enc = enc_scramble(raw)
        kind = "DEC .dec.bin (auto-scrambled to ENC 0xA80F)"
    else:
        enc = raw
        kind = "ENC .enc.bin (0xA80F)"

    dec = enc_scramble(enc)
    if dec[16:29] != b"app_area_head":
        raise ValueError("Invalid Pro2-HD image: missing app_area_head after 0xA80F decode")
    if len(enc) + 32 > BANK_A_MAX:
        raise ValueError(f"Image 0x{len(enc)+32:x} exceeds Bank A limit 0x{BANK_A_MAX:x}")
    return enc, kind


def cmd_inspect(args: argparse.Namespace) -> int:
    enc, kind = parse_enc_payload(args.image)
    crc = crc16_jl(enc)
    free_kb = (BANK_A_MAX - (len(enc) + 32)) / 1024.0
    print(f"Image       : {args.image}")
    print(f"Detected    : {kind}")
    print(f"ENC Size    : {len(enc)} B (0x{len(enc):06x}), Free in Bank A: {free_kb:.1f} KB")
    print(f"ENC CRC-16  : 0x{crc:04x}")
    print(f"Target Bank : Bank A ONLY (0x{BANK_A_ADDR:06x}..0x07BFFF) — Bank B (0x07C000) UNTOUCHED")
    return 0


def find_cdc_port(explicit_port: str | None) -> str | None:
    if explicit_port:
        return explicit_port
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/cu.usbmodem*"))
    return candidates[0] if candidates else None


def cmd_usb_uboot(args: argparse.Namespace) -> int:
    port = find_cdc_port(args.port)
    if port and os.path.exists(port):
        print(f"Sending hands-free UBOOT command over CDC port {port}...")
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            import fcntl
            import termios
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[3] = 0
            attrs[2] |= termios.CLOCAL | termios.CREAD | termios.CS8
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            fcntl.ioctl(fd, 0x5416, struct.pack("I", 0x002 | 0x004))
            time.sleep(0.15)
        except Exception:
            pass
        os.write(fd, b"\r\nuboot\r\n")
        time.sleep(0.25)
        os.close(fd)
        print("OK! Controller is entering BR23UBOOT1.00 (USB ID 4c4a:2342).")
        print(
            f"Flash Bank A safely with:\n"
            f'  sudo jluboottool.py --chip BR23 "write 0x{BANK_A_ADDR:04x} <path_to_bankA.bin>" "reset"'
        )
        return 0

    # Fallback: try hidraw / hidapi Switch 0x05 vendor tunnel (`06 53 10 01 01 01`)
    for hidraw in sorted(glob.glob("/dev/hidraw*")):
        try:
            pkt = bytes([0x05, 0x06, 0x53, 0x10, 0x01, 0x01, 0x01]) + bytes(57)
            with open(hidraw, "wb", buffering=0) as f:
                f.write(pkt)
            print(f"Sent 0x53/10 UBOOT frame over {hidraw}.")
            print(
                f"Flash Bank A safely with:\n"
                f'  sudo jluboottool.py --chip BR23 "write 0x{BANK_A_ADDR:04x} <path_to_bankA.bin>" "reset"'
            )
            return 0
        except OSError:
            continue

    print("No accessible CDC (/dev/ttyACM*) or hidraw device found (check permissions or pass --port).")
    return 1


async def run_ble_ota(args: argparse.Namespace) -> int:
    from bleak import BleakClient, BleakScanner

    target = args.addr
    if not target:
        print("Scanning for 'Mobapad-Pro2-HD'...")
        devs = await BleakScanner.discover(timeout=5.0)
        for d in devs:
            if d.name and "Mobapad-Pro2-HD" in d.name:
                target = d.address
                break
        if not target:
            print("ERROR: Mobapad-Pro2-HD not found in BLE scan.")
            return 1

    print(f"Connecting to {target}...")
    q_ff11: asyncio.Queue[bytes] = asyncio.Queue()
    q_ff02: asyncio.Queue[bytes] = asyncio.Queue()

    if args.uboot:
        # Stock 0.22 on Linux/macOS xHCI can periodically drop GATT discovery mid-handshake
        # due to host USB -110 resets; retry up to 4 times without requiring FF02 notify.
        last_err: Exception | None = None
        for attempt in range(1, 5):
            try:
                async with BleakClient(target, timeout=12.0) as client:
                    has_ff02 = False
                    try:
                        await client.start_notify(UUID_FF02, lambda _h, d: q_ff02.put_nowait(bytes(d)))
                        has_ff02 = True
                    except Exception:
                        pass
                    await client.write_gatt_char(
                        UUID_FF01, bytes([0x06, 0x53, 0x10, 0x01, 0x01, 0x02]), response=False
                    )
                    # Wait briefly so CoreBluetooth/BlueZ actually flushes the write-without-response
                    # before exiting the BleakClient context (unsolicited 0x07/0x31 notifications must not cut it short).
                    await asyncio.sleep(0.6)
                    if has_ff02:
                        while not q_ff02.empty():
                            pkt = q_ff02.get_nowait()
                            if len(pkt) >= 2 and pkt[1] == 0x53:
                                print(f"FF02 ACK: {pkt.hex(' ')}")
                    print("Device rebooting cleanly into BR23UBOOT1.00 (4c4a:2342)!")
                    print("Note: Regular USB-C data cable must ALREADY be plugged into the host.")
                    return 0
            except Exception as exc:
                last_err = exc
                print(f"Attempt {attempt}/4 failed ({exc}), retrying...")
                await asyncio.sleep(1.0)
        print(f"ERROR: failed to trigger BLE UBOOT after 4 attempts: {last_err}")
        return 1

    async with BleakClient(target) as client:

        enc, kind = parse_enc_payload(args.image)
        crc = crc16_jl(enc)
        print(f"Prepared {kind}: {len(enc)} B, CRC16=0x{crc:04x}")

        await client.start_notify(UUID_FF11, lambda _h, d: q_ff11.put_nowait(bytes(d)))

        # 1. Query block size (0x51)
        await client.write_gatt_char(UUID_FF11, bytes([0x03, 0x51, 0x00]), response=False)
        rsp = await asyncio.wait_for(q_ff11.get(), timeout=3.0)
        blk_sz = (rsp[3] << 8) | rsp[4] if len(rsp) >= 5 and rsp[1] == 0x51 else 400
        print(f"Negotiated block size: {blk_sz} B")

        # 2. Send Ready (0x50)
        n = len(enc)
        ready_pkt = bytes([0x08, 0x50, 0x00, (crc >> 8) & 0xFF, crc & 0xFF,
                           (n >> 16) & 0xFF, (n >> 8) & 0xFF, n & 0xFF])
        await client.write_gatt_char(UUID_FF11, ready_pkt, response=False)
        rsp = await asyncio.wait_for(q_ff11.get(), timeout=3.0)
        if len(rsp) < 4 or rsp[1] != 0x50 or rsp[3] != 0x00:
            code = rsp[3] if len(rsp) >= 4 else 0xFF
            if code == 0x03:
                print("Refused (status=0x03): Controller is currently XIP-running in Bank A.")
                print("Bank B (Stock 0.22) is strictly write-protected! Plug in USB and run with --uboot.")
            else:
                print(f"OTA Ready failed: {rsp.hex(' ')}")
            return 2

        # 3. Stream 20B chunks on FF12, awaiting FF11 0x52 ACK every `blk_sz` bytes
        sent = 0
        while sent < n:
            blk_end = min(n, sent + blk_sz)
            while sent < blk_end:
                chunk = enc[sent : min(blk_end, sent + 20)]
                await client.write_gatt_char(UUID_FF12, chunk, response=False)
                sent += len(chunk)
            ack = await asyncio.wait_for(q_ff11.get(), timeout=5.0)
            if len(ack) < 4 or ack[1] != 0x52 or ack[3] != 0x00:
                print(f"\nBlock error at {sent}/{n}: {ack.hex(' ')}")
                return 3
            print(f"\rProgress: {sent}/{n} B ({(sent * 100) // n}%)", end="", flush=True)
        print()

        # 4. Finalize & commit 0xFE7F Bank-A header (0x53)
        await client.write_gatt_char(UUID_FF11, bytes([0x03, 0x53, 0x00]), response=False)
        fin = await asyncio.wait_for(q_ff11.get(), timeout=8.0)
        if len(fin) >= 4 and fin[1] == 0x53 and fin[3] == 0x00:
            print("Bank A CRC-16 verified & 0xFE7F header committed! Rebooting into new CFW...")
            return 0
        print(f"Finalize failed: {fin.hex(' ')}")
        return 4


def main() -> int:
    ap = argparse.ArgumentParser(description="chitu-pro2-cfw safe Dual-Bank upgrade tool")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_ins = sub.add_parser("inspect", help="Inspect and verify firmware image")
    p_ins.add_argument("image", help="Path to .dec.bin, .enc.bin, or _bankA.bin")

    p_usb = sub.add_parser("usb-uboot", help="Reboot controller into BR23UBOOT1.00 hands-free")
    p_usb.add_argument("--port", help="CDC serial port (e.g. /dev/ttyACM0)")

    p_ble = sub.add_parser("ble-ota", help="Upgrade Bank A over BLE 0xFF10 or trigger UBOOT")
    p_ble.add_argument("image", nargs="?", help="Path to .enc.bin / _bankA.bin (omit with --uboot)")
    p_ble.add_argument("--addr", help="BLE MAC / CoreBluetooth UUID")
    p_ble.add_argument("--uboot", action="store_true", help="Send 0x53/10 hands-free UBOOT jump")

    args = ap.parse_args()
    if args.cmd == "inspect":
        return cmd_inspect(args)
    if args.cmd == "usb-uboot":
        return cmd_usb_uboot(args)
    if not args.uboot and not args.image:
        ap.error("ble-ota requires <image> unless --uboot is set")
    return asyncio.run(run_ble_ota(args))


if __name__ == "__main__":
    sys.exit(main())
