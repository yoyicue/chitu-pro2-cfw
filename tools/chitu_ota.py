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
import os
import re
import struct
import subprocess
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
import pack_chitu  # noqa: E402

ENC_KEY = 0xA80F
BANK_A_ADDR = 0x003000
BANK_A_MAX = 0x00079000
DUAL_BANK_FLAG = 0xFE7F

CHITU_CDC_VID = 0x1209
CHITU_CDC_PID = 0x5242
SWITCH_PRO_VID = 0x057E
SWITCH_PRO_PID = 0x2009
USB_HID_BUS = 0x0003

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
    if not pack_chitu.verify_image(path):
        raise ValueError(f"Image integrity verification FAILED: {path}")
    hdr_try = xor32_ffff(raw[:32])
    hcrc, flag, dcrc, seq, sz = struct.unpack("<HHHHI", hdr_try[:12])
    if flag == DUAL_BANK_FLAG and hcrc == crc16_jl(hdr_try[2:32]) and sz == len(raw) - 32:
        enc = raw[32:]
        calc_dcrc = crc16_jl(enc)
        if calc_dcrc != dcrc:
            raise ValueError(f"Dual-Bank data CRC-16 mismatch: hdr=0x{dcrc:04x}, calc=0x{calc_dcrc:04x}")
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
    try:
        enc, kind = parse_enc_payload(args.image)
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}")
        return 1
    crc = crc16_jl(enc)
    free_kb = (BANK_A_MAX - (len(enc) + 32)) / 1024.0
    print(f"Image       : {args.image}")
    print(f"Detected    : {kind}")
    print(f"ENC Size    : {len(enc)} B (0x{len(enc):06x}), Free in Bank A: {free_kb:.1f} KB")
    print(f"ENC CRC-16  : 0x{crc:04x}")
    print(f"Target Bank : Bank A ONLY (0x{BANK_A_ADDR:06x}..0x07BFFF) — Bank B (0x07C000) UNTOUCHED")
    return 0


def _read_hex_file(path: str) -> int | None:
    try:
        return int(open(path, "r", encoding="utf-8").read().strip(), 16)
    except (OSError, ValueError):
        return None


def _sysfs_tty_vid_pid(dev_name: str, sys_tty_root: str = "/sys/class/tty") -> tuple[int, int] | None:
    cur = os.path.realpath(os.path.join(sys_tty_root, dev_name, "device"))
    for _ in range(4):
        vid = _read_hex_file(os.path.join(cur, "idVendor"))
        pid = _read_hex_file(os.path.join(cur, "idProduct"))
        if vid is not None and pid is not None:
            return vid, pid
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return None


def _macos_ioreg_cdc_ports() -> list[str]:
    if sys.platform != "darwin":
        return []
    try:
        out = subprocess.check_output(
            ["ioreg", "-r", "-c", "IOUSBHostDevice", "-l"],
            text=True,
            errors="replace",
            timeout=3.0,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    matches: list[str] = []
    vid_re = re.compile(r'"idVendor"\s*=\s*(\d+)')
    pid_re = re.compile(r'"idProduct"\s*=\s*(\d+)')
    dev_re = re.compile(r'"IOCalloutDevice"\s*=\s*"([^"]+)"')
    for block in out.split("+-o "):
        vm = vid_re.search(block)
        pm = pid_re.search(block)
        if vm and pm and int(vm.group(1)) == CHITU_CDC_VID and int(pm.group(1)) == CHITU_CDC_PID:
            for dm in dev_re.finditer(block):
                matches.append(dm.group(1))
    return sorted(set(matches))


def find_cdc_ports(sys_tty_root: str = "/sys/class/tty", dev_root: str = "/dev") -> list[str]:
    """Return verified chitu-pro2-cfw CDC serial ports matching USB VID:PID 1209:5242."""
    matches: list[str] = []
    try:
        from serial.tools import list_ports  # type: ignore

        for p in list_ports.comports():
            if p.vid == CHITU_CDC_VID and p.pid == CHITU_CDC_PID and p.device:
                if sys.platform == "darwin" and p.device.startswith("/dev/tty."):
                    continue
                matches.append(p.device)
    except Exception:
        pass

    if os.path.isdir(sys_tty_root):
        try:
            for name in sorted(os.listdir(sys_tty_root)):
                if not (name.startswith("ttyACM") or name.startswith("ttyUSB")):
                    continue
                if _sysfs_tty_vid_pid(name, sys_tty_root) == (CHITU_CDC_VID, CHITU_CDC_PID):
                    dev_path = os.path.join(dev_root, name)
                    if os.path.exists(dev_path):
                        matches.append(dev_path)
        except OSError:
            pass

    if not matches and sys.platform == "darwin":
        matches.extend(_macos_ioreg_cdc_ports())

    return sorted(set(matches))


def find_cdc_port(
    explicit_port: str | None,
    sys_tty_root: str = "/sys/class/tty",
    dev_root: str = "/dev",
) -> str | None:
    if explicit_port:
        return explicit_port
    ports = find_cdc_ports(sys_tty_root=sys_tty_root, dev_root=dev_root)
    if len(ports) > 1:
        raise RuntimeError(
            f"Multiple chitu-pro2-cfw CDC ports found ({', '.join(ports)}); pass --port explicitly."
        )
    return ports[0] if ports else None


def find_switch_hidraw_paths(
    sys_hidraw_root: str = "/sys/class/hidraw", dev_root: str = "/dev"
) -> list[str]:
    """Return verified Linux USB hidraw nodes matching Switch Pro USB VID:PID 057E:2009 (BUS_USB=0003)."""
    if not os.path.isdir(sys_hidraw_root):
        return []
    matches: list[str] = []
    try:
        names = sorted(os.listdir(sys_hidraw_root))
    except OSError:
        return []
    for name in names:
        if not name.startswith("hidraw"):
            continue
        uevent = os.path.join(sys_hidraw_root, name, "device", "uevent")
        try:
            text = open(uevent, "r", encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        for line in text.splitlines():
            if line.startswith("HID_ID="):
                parts = line.split("=", 1)[1].strip().split(":")
                if len(parts) == 3:
                    try:
                        bus = int(parts[0], 16)
                        vid = int(parts[1], 16)
                        pid = int(parts[2], 16)
                    except ValueError:
                        continue
                    if bus == USB_HID_BUS and vid == SWITCH_PRO_VID and pid == SWITCH_PRO_PID:
                        dev_path = os.path.join(dev_root, name)
                        if os.path.exists(dev_path):
                            matches.append(dev_path)
    return sorted(set(matches))


def _cdc_port_exists(port: str) -> bool:
    if sys.platform == "win32":
        # Win32 COM device names (e.g. COM5, \\.\COM12) are kernel names, not filesystem paths.
        return bool(port)
    return os.path.exists(port)


def _send_cdc_uboot(port: str) -> None:
    try:
        import serial  # type: ignore
    except ImportError:
        serial = None

    if serial is not None:
        with serial.Serial(port, baudrate=115200, timeout=0.25, write_timeout=1.0) as ser:
            ser.dtr = True
            ser.rts = True
            time.sleep(0.15)
            ser.write(b"\r\nuboot\r\n")
            ser.flush()
            time.sleep(0.25)
        return

    if sys.platform == "win32" or not hasattr(os, "O_NOCTTY"):
        raise RuntimeError(
            "pyserial is required to open CDC serial ports on Windows; install with `pip install pyserial`."
        )

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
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
    finally:
        os.close(fd)


def cmd_usb_uboot(args: argparse.Namespace) -> int:
    try:
        port = find_cdc_port(args.port)
    except RuntimeError as exc:
        print(f"ERROR: {exc}")
        return 1

    if args.port and (not port or not _cdc_port_exists(port)):
        print(f"ERROR: Explicit CDC port not found: {args.port}")
        return 1

    if port and _cdc_port_exists(port):
        print(f"Sending hands-free UBOOT command over verified CDC port {port}...")
        try:
            _send_cdc_uboot(port)
        except Exception as exc:
            print(f"ERROR: Failed to send UBOOT command over {port}: {exc}")
            return 1
        print("OK! Controller is entering BR23UBOOT1.00 (USB ID 4c4a:2342).")
        print(
            "Flash Bank A safely with:\n"
            "  python3 tools/flash_safe.py flash --backup backup_1m.bin <path_to_bankA.bin>"
        )
        return 0

    # Fallback: try verified Switch Pro (057E:2009) hidraw 0x05 vendor tunnel (`06 53 10 01 01 01`)
    hidraws = find_switch_hidraw_paths()
    if len(hidraws) > 1:
        print(
            f"ERROR: Multiple Switch Pro hidraw devices found ({', '.join(hidraws)}); "
            "disconnect extra controllers or pass --port."
        )
        return 1
    for hidraw in hidraws:
        try:
            pkt = bytes([0x05, 0x06, 0x53, 0x10, 0x01, 0x01, 0x01]) + bytes(57)
            with open(hidraw, "wb", buffering=0) as f:
                f.write(pkt)
            print(f"Sent 0x53/10 UBOOT frame over verified hidraw {hidraw}.")
            print(
                "Flash Bank A safely with:\n"
                "  python3 tools/flash_safe.py flash --backup backup_1m.bin <path_to_bankA.bin>"
            )
            return 0
        except OSError:
            continue

    print(
        "No chitu-pro2-cfw CDC (1209:5242) or Switch Pro hidraw (057E:2009) device found "
        "(check permissions or pass --port)."
    )
    return 1


UBOOT_USB_VID = 0x4C4A
UBOOT_USB_PID = 0x2342


def parse_ble_uboot_ack(pkt: bytes) -> int | None:
    """Return status byte from a 0x53/10 FF02 UBOOT ACK packet, or None if unrelated."""
    if len(pkt) >= 5 and pkt[1] == 0x53 and pkt[2] == 0x10:
        return pkt[4]
    return None


def select_ble_target(devs: list, name_substr: str = "Mobapad-Pro2-HD") -> str:
    """Return unique BLE address matching name_substr, or raise RuntimeError on 0 or >1 matches."""
    matches: list[tuple[str, str]] = []
    seen: set[str] = set()
    for d in devs:
        name = getattr(d, "name", None) or ""
        addr = getattr(d, "address", None) or ""
        if name_substr in name and addr and addr not in seen:
            seen.add(addr)
            matches.append((addr, name))
    if not matches:
        raise RuntimeError(f"{name_substr} not found in BLE scan.")
    if len(matches) > 1:
        desc = ", ".join(f"{name} ({addr})" for addr, name in matches)
        raise RuntimeError(
            f"Multiple {name_substr} devices found ({desc}); pass --addr to select one."
        )
    return matches[0][0]


def _count_win_usb_device_ids(multi_sz: str, vid: int = UBOOT_USB_VID, pid: int = UBOOT_USB_PID) -> int:
    """Count present USB device instances matching VID/PID in a Windows MULTI_SZ list."""
    prefix = f"USB\\VID_{vid:04X}&PID_{pid:04X}\\"
    return sum(1 for entry in multi_sz.split("\0") if entry.upper().startswith(prefix))


def count_usb_br23_uboot(sys_usb_root: str = "/sys/bus/usb/devices") -> int:
    """Count connected JieLi BR23 UBOOT USB devices (4C4A:2342) without throwing."""
    # 1. Linux sysfs (zero dependencies)
    if os.path.isdir(sys_usb_root):
        found = 0
        try:
            for entry in os.listdir(sys_usb_root):
                vpath = os.path.join(sys_usb_root, entry, "idVendor")
                ppath = os.path.join(sys_usb_root, entry, "idProduct")
                if not (os.path.isfile(vpath) and os.path.isfile(ppath)):
                    continue
                try:
                    vid = int(open(vpath, "r", encoding="utf-8").read().strip(), 16)
                    pid = int(open(ppath, "r", encoding="utf-8").read().strip(), 16)
                    if vid == UBOOT_USB_VID and pid == UBOOT_USB_PID:
                        found += 1
                except Exception:
                    continue
            return found
        except Exception:
            pass

    # 2. PyUSB if installed (cross-platform: macOS / Linux / Windows)
    try:
        import usb.core  # type: ignore

        devs = list(usb.core.find(find_all=True, idVendor=UBOOT_USB_VID, idProduct=UBOOT_USB_PID) or [])
        return len(devs)
    except Exception:
        pass

    # 3. macOS IOKit fallback via ioreg (zero third-party dependencies)
    if sys.platform == "darwin":
        try:
            import re
            import subprocess

            out = subprocess.check_output(
                ["ioreg", "-p", "IOUSB", "-l", "-w", "0"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=2.0,
            )
            blocks = out.split("+-o ")
            found = 0
            for blk in blocks:
                mv = re.search(r'"idVendor"\s*=\s*(\d+)', blk)
                mp = re.search(r'"idProduct"\s*=\s*(\d+)', blk)
                if mv and mp and int(mv.group(1)) == UBOOT_USB_VID and int(mp.group(1)) == UBOOT_USB_PID:
                    found += 1
            return found
        except Exception:
            pass

    # 4. Windows native Configuration Manager fallback via cfgmgr32.dll (zero dependencies)
    if sys.platform.startswith("win"):
        try:
            import ctypes
            from ctypes import wintypes

            cfgmgr32 = ctypes.WinDLL("cfgmgr32")
            flags = 0x00000100 | 0x00000001  # CM_GETIDLIST_FILTER_PRESENT | FILTER_ENUMERATOR
            cfgmgr32.CM_Get_Device_ID_List_SizeW.argtypes = [
                ctypes.POINTER(wintypes.ULONG), wintypes.LPCWSTR, wintypes.ULONG
            ]
            cfgmgr32.CM_Get_Device_ID_List_SizeW.restype = wintypes.ULONG
            cfgmgr32.CM_Get_Device_ID_ListW.argtypes = [
                wintypes.LPCWSTR, wintypes.LPWSTR, wintypes.ULONG, wintypes.ULONG
            ]
            cfgmgr32.CM_Get_Device_ID_ListW.restype = wintypes.ULONG

            buf_len = wintypes.ULONG(0)
            if cfgmgr32.CM_Get_Device_ID_List_SizeW(ctypes.byref(buf_len), "USB", flags) == 0 and buf_len.value > 0:
                buf = ctypes.create_unicode_buffer(buf_len.value)
                if cfgmgr32.CM_Get_Device_ID_ListW("USB", buf, buf_len.value, flags) == 0:
                    return _count_win_usb_device_ids(buf[: buf_len.value], UBOOT_USB_VID, UBOOT_USB_PID)
        except Exception:
            pass

    return 0


async def _wait_for_new_uboot_usb(before_count: int, timeout_s: float) -> bool:
    deadline = asyncio.get_running_loop().time() + timeout_s
    while True:
        if count_usb_br23_uboot() > before_count:
            return True
        if asyncio.get_running_loop().time() >= deadline:
            return False
        await asyncio.sleep(0.15)


async def run_ble_ota(args: argparse.Namespace) -> int:
    from bleak import BleakClient, BleakScanner

    target = args.addr
    if not target:
        print("Scanning for 'Mobapad-Pro2-HD'...")
        devs = await BleakScanner.discover(timeout=5.0)
        try:
            target = select_ble_target(list(devs))
        except RuntimeError as exc:
            print(f"ERROR: {exc}")
            return 1

    print(f"Connecting to {target}...")
    q_ff11: asyncio.Queue[bytes] = asyncio.Queue()
    q_ff02: asyncio.Queue[bytes] = asyncio.Queue()

    if args.uboot:
        before_uboot = count_usb_br23_uboot()
        ever_wrote_cmd = False
        last_err: str = "no 0x53/10 UBOOT ACK or 4C4A:2342 USB enumeration observed"
        for attempt in range(1, 5):
            if ever_wrote_cmd and count_usb_br23_uboot() > before_uboot:
                print("Confirmed BR23UBOOT1.00 (4c4a:2342) enumerated on USB!")
                return 0
            while not q_ff02.empty():
                q_ff02.get_nowait()
            try:
                async with BleakClient(target, timeout=12.0) as client:
                    has_ff02 = False
                    try:
                        await client.start_notify(UUID_FF02, lambda _h, d: q_ff02.put_nowait(bytes(d)))
                        has_ff02 = True
                    except Exception as exc:
                        print(f"Note: FF02 notify unavailable ({exc}); will verify via USB 4C4A:2342 enumeration.")
                    ever_wrote_cmd = True
                    await client.write_gatt_char(
                        UUID_FF01, bytes([0x06, 0x53, 0x10, 0x01, 0x01, 0x02]), response=False
                    )
                    ack_status: int | None = None
                    ack_pkt = b""
                    if has_ff02:
                        deadline = asyncio.get_running_loop().time() + 1.5
                        while True:
                            rem = deadline - asyncio.get_running_loop().time()
                            if rem <= 0:
                                break
                            try:
                                pkt = await asyncio.wait_for(q_ff02.get(), timeout=rem)
                            except asyncio.TimeoutError:
                                break
                            st = parse_ble_uboot_ack(pkt)
                            if st is not None:
                                ack_status = st
                                ack_pkt = pkt
                                break
                    if ack_status is not None:
                        print(f"FF02 ACK: {ack_pkt.hex(' ')}")
                        if ack_status != 0x00:
                            print(f"ERROR: device rejected 0x53/10 UBOOT command (status=0x{ack_status:02x}).")
                            return 1
                        await asyncio.sleep(0.25)
                        print("Device rebooting cleanly into BR23UBOOT1.00 (4c4a:2342)!")
                        print("Note: Regular USB-C data cable must ALREADY be plugged into the host.")
                        return 0
                    # No FF02 ACK (e.g. FF02 unavailable or device rebooted immediately): confirm via 4C4A:2342 USB!
                    if await _wait_for_new_uboot_usb(before_uboot, 4.0):
                        print("Confirmed BR23UBOOT1.00 (4c4a:2342) enumerated on USB!")
                        return 0
                    last_err = "no 0x53/10 FF02 ACK and 4C4A:2342 did not enumerate on USB"
                    print(f"Attempt {attempt}/4 failed ({last_err}), retrying...")
                    await asyncio.sleep(0.5)
            except Exception as exc:
                # Device may disconnect BLE immediately upon jumping to USB UBOOT after FF01 write
                if ever_wrote_cmd and await _wait_for_new_uboot_usb(before_uboot, 4.0):
                    print("Confirmed BR23UBOOT1.00 (4c4a:2342) enumerated on USB!")
                    return 0
                last_err = str(exc)
                print(f"Attempt {attempt}/4 failed ({exc}), retrying...")
                await asyncio.sleep(1.0)
        if ever_wrote_cmd and count_usb_br23_uboot() > before_uboot:
            print("Confirmed BR23UBOOT1.00 (4c4a:2342) enumerated on USB!")
            return 0
        print(f"ERROR: failed to trigger BLE UBOOT after 4 attempts: {last_err}")
        return 1

    async with BleakClient(target, timeout=15.0) as client:

        enc, kind = parse_enc_payload(args.image)
        crc = crc16_jl(enc)
        print(f"Prepared {kind}: {len(enc)} B, CRC16=0x{crc:04x}")

        # 0. Best-effort identity check via 0xFF00 (0x84/01 -> proj=562115 hw=0113a0)
        try:
            await client.start_notify(UUID_FF02, lambda _h, d: q_ff02.put_nowait(bytes(d)))
            await client.write_gatt_char(UUID_FF01, bytes([0x05, 0x84, 0x01, 0x00, 0x00]), response=False)
            ver = await asyncio.wait_for(q_ff02.get(), timeout=2.5)
            await client.stop_notify(UUID_FF02)
            if len(ver) >= 17 and ver[1] == 0x84:
                proj = ver[4:7].hex()
                hw = ver[14:17].hex()
                if proj != "562115" or hw != "0113a0":
                    print(f"ERROR: unexpected device identity proj={proj} hw={hw} (expected 562115 / 0113a0)")
                    return 2
                print(f"Verified Pro2-HD (proj={proj}, hw={hw}, fw={ver[10:14].hex()})")
        except Exception as exc:
            print(f"Note: 0x84/01 identity pre-check skipped ({exc}); proceeding on FF10/FF11/FF12.")

        await client.start_notify(UUID_FF11, lambda _h, d: q_ff11.put_nowait(bytes(d)))

        # 1. Send Ready (0x50) FIRST (required by factory bootloader & accepted by CFW)
        n = len(enc)
        ready_pkt = bytes([0x08, 0x50, 0x00, (crc >> 8) & 0xFF, crc & 0xFF,
                           (n >> 16) & 0xFF, (n >> 8) & 0xFF, n & 0xFF])
        await client.write_gatt_char(UUID_FF11, ready_pkt, response=False)
        rsp = await asyncio.wait_for(q_ff11.get(), timeout=5.0)
        if len(rsp) < 4 or rsp[1] != 0x50 or rsp[2] != 0x00 or rsp[3] != 0x00:
            code = rsp[3] if len(rsp) >= 4 else 0xFF
            if code == 0x03:
                print("Refused (status=0x03): Controller is currently XIP-running in Bank A.")
                print("Bank B recovery slot is strictly write-protected! Plug in USB and run with --uboot.")
            else:
                print(f"OTA Ready failed: {rsp.hex(' ')}")
            return 2

        # 2. Query block size (0x51)
        await client.write_gatt_char(UUID_FF11, bytes([0x03, 0x51, 0x00]), response=False)
        rsp = await asyncio.wait_for(q_ff11.get(), timeout=3.0)
        if len(rsp) < 5 or rsp[1] != 0x51 or rsp[2] != 0x00:
            print(f"OTA block-size query failed: {rsp.hex(' ')}")
            return 2
        blk_sz = (rsp[3] << 8) | rsp[4]
        if blk_sz < 20 or blk_sz > 4096:
            blk_sz = 400
        print(f"Negotiated block size: {blk_sz} B")

        # 3. Stream 20B chunks on FF12 with pacing, awaiting FF11 0x52 offset ACK every `blk_sz` bytes
        delay_s = max(0.0, float(getattr(args, "delay", 0.006)))
        sent = 0
        while sent < n:
            blk_end = min(n, sent + blk_sz)
            while sent < blk_end:
                chunk = enc[sent : min(blk_end, sent + 20)]
                await client.write_gatt_char(UUID_FF12, chunk, response=False)
                sent += len(chunk)
                if delay_s > 0.0:
                    await asyncio.sleep(delay_s)
            ack = await asyncio.wait_for(q_ff11.get(), timeout=6.0)
            if len(ack) < 4 or ack[1] != 0x52 or ack[3] != 0x00:
                print(f"\nBlock error at {sent}/{n}: {ack.hex(' ')}")
                return 3
            if len(ack) >= 8:
                progress = int.from_bytes(ack[4:8], "big")
                if progress != blk_end:
                    print(f"\nBlock offset mismatch: device={progress}, expected={blk_end} ({ack.hex(' ')})")
                    return 3
            print(f"\rProgress: {sent}/{n} B ({(sent * 100) // n}%)", end="", flush=True)
        print()

        # 4. Finalize & commit dual-bank header (0x53)
        await asyncio.sleep(0.1)
        await client.write_gatt_char(UUID_FF11, bytes([0x03, 0x53, 0x00]), response=False)
        fin = await asyncio.wait_for(q_ff11.get(), timeout=10.0)
        if len(fin) >= 4 and fin[1] == 0x53 and fin[2] == 0x00 and fin[3] == 0x00:
            print("CRC-16 verified & dual-bank header committed! Rebooting into new CFW...")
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

    p_ble = sub.add_parser("ble-ota", help="Upgrade inactive bank over BLE 0xFF10 or trigger UBOOT")
    p_ble.add_argument("image", nargs="?", help="Path to .enc.bin / _bankA.bin (omit with --uboot)")
    p_ble.add_argument("--addr", help="BLE MAC / CoreBluetooth UUID")
    p_ble.add_argument("--delay", type=float, default=0.006, help="Seconds between 20B FF12 writes (default 0.006)")
    p_ble.add_argument("--uboot", action="store_true", help="Send 0x53/10 hands-free UBOOT jump (CFW only)")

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
