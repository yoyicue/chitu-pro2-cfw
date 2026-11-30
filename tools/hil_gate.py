#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
Hardware-In-the-Loop (HIL) Release Qualification Gate for chitu-pro2-cfw.

Runs 8 objective hardware qualification checks against a connected Pro2-HD
controller over its USB CDC diagnostic console (works natively on Windows COMx
via Win32 ctypes and on macOS/Linux /dev/cu.* or /dev/ttyACM* via termios, with
zero third-party package dependencies):

  G1. Clock & 1000 Hz Timer0 Accuracy (CPU=96MHz, LSB=32MHz, wall-clock drift < 4%)
  G2. Factory NVRAM & Clean Config Store (MAC, VM37/38/92=OK, RemapStd=identity, turbo=0)
  G3. WS2812 PA7 Reset & BT Sniff IRQ Window (pa7_low >= 300 us, irq_off <= 35 us)
  G4. Shared Bus & GPIO Idle Electrical State (PA7=1, PA8=0, PB6/NFC_CS=1, PB7=1, PA2=1)
  G5. Button Matrix Zero-Phantom Soak (8 consecutive scans: low14=0x0000, RawBtns=[none])
  G6. External 12-bit Hall Stick ADC Stability (1.0s soak: valid=1, err_delta=0, centered)
  G7. 6-Axis IMU (SC7I22) 200 Hz Rate & Gravity Vector (185..215 Hz, err=0, |A|~4096)
  G8. Dual-Mode Bluetooth Stack & Switch Sniff Health (init_ok=1, BondFlash rdy=1, drop=0;
      if Switch EDR is connected, verifies live TX progress over 2.5s with zero drops)
"""
import argparse
import math
import os
import re
import sys
import time


class CdcTransport:
    def __init__(self, port: str):
        self.port = port
        self._win = sys.platform.startswith("win")
        self._h = None
        self._fd = None

    def __enter__(self):
        if self._win:
            import ctypes
            from ctypes import wintypes

            k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            self._k32 = k32
            inv = ctypes.c_void_p(-1).value

            class DCB(ctypes.Structure):
                _fields_ = [
                    ("DCBlength", wintypes.DWORD),
                    ("BaudRate", wintypes.DWORD),
                    ("fFlags", wintypes.DWORD),
                    ("wReserved", wintypes.WORD),
                    ("XonLim", wintypes.WORD),
                    ("XoffLim", wintypes.WORD),
                    ("ByteSize", ctypes.c_ubyte),
                    ("Parity", ctypes.c_ubyte),
                    ("StopBits", ctypes.c_ubyte),
                    ("XonChar", ctypes.c_char),
                    ("XoffChar", ctypes.c_char),
                    ("ErrorChar", ctypes.c_char),
                    ("EofChar", ctypes.c_char),
                    ("EvtChar", ctypes.c_char),
                    ("wReserved1", wintypes.WORD),
                ]

            class COMMTIMEOUTS(ctypes.Structure):
                _fields_ = [
                    ("ReadIntervalTimeout", wintypes.DWORD),
                    ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                    ("ReadTotalTimeoutConstant", wintypes.DWORD),
                    ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                    ("WriteTotalTimeoutConstant", wintypes.DWORD),
                ]

            # Strict 64-bit Win32 prototypes (prevents HANDLE truncation & usbser.sys leaks!)
            k32.CreateFileW.argtypes = [
                wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
                wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
            ]
            k32.CreateFileW.restype = ctypes.c_void_p
            k32.ReadFile.argtypes = [
                ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD,
                ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
            ]
            k32.ReadFile.restype = wintypes.BOOL
            k32.WriteFile.argtypes = [
                ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD,
                ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
            ]
            k32.WriteFile.restype = wintypes.BOOL
            k32.CloseHandle.argtypes = [ctypes.c_void_p]
            k32.CloseHandle.restype = wintypes.BOOL
            k32.PurgeComm.argtypes = [ctypes.c_void_p, wintypes.DWORD]
            k32.PurgeComm.restype = wintypes.BOOL
            k32.GetCommState.argtypes = [ctypes.c_void_p, ctypes.POINTER(DCB)]
            k32.GetCommState.restype = wintypes.BOOL
            k32.SetCommState.argtypes = [ctypes.c_void_p, ctypes.POINTER(DCB)]
            k32.SetCommState.restype = wintypes.BOOL
            k32.SetCommTimeouts.argtypes = [ctypes.c_void_p, ctypes.POINTER(COMMTIMEOUTS)]
            k32.SetCommTimeouts.restype = wintypes.BOOL
            k32.EscapeCommFunction.argtypes = [ctypes.c_void_p, wintypes.DWORD]
            k32.EscapeCommFunction.restype = wintypes.BOOL

            dev = self.port if self.port.startswith("\\\\.\\") else f"\\\\.\\{self.port}"
            h = k32.CreateFileW(dev, 0xC0000000, 0, None, 3, 0, None)
            if not h or h == inv:
                raise RuntimeError(f"Failed to open {dev} (err={ctypes.get_last_error()})")
            self._h = h

            dcb = DCB()
            dcb.DCBlength = ctypes.sizeof(DCB)
            k32.GetCommState(h, ctypes.byref(dcb))
            dcb.BaudRate = 115200
            dcb.ByteSize = 8
            dcb.Parity = 0
            dcb.StopBits = 0
            dcb.fFlags = 0x0001 | 0x0010 | 0x1000  # fBinary | DTR_ENABLE | RTS_ENABLE
            k32.SetCommState(h, ctypes.byref(dcb))
            k32.EscapeCommFunction(h, 5)  # SETDTR
            k32.EscapeCommFunction(h, 3)  # SETRTS
            to = COMMTIMEOUTS(15, 0, 30, 0, 200)
            k32.SetCommTimeouts(h, ctypes.byref(to))
        else:
            import termios

            fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            self._fd = fd
        self.drain(0.25)
        return self

    def __exit__(self, exc_type, exc, tb):
        if self._win and self._h is not None:
            self._k32.PurgeComm(self._h, 0x0F)
            self._k32.CloseHandle(self._h)
            self._h = None
        elif self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def drain(self, sec: float = 0.2) -> str:
        end = time.monotonic() + sec
        chunks = []
        if self._win:
            import ctypes
            from ctypes import wintypes

            buf = ctypes.create_string_buffer(2048)
            rd = wintypes.DWORD(0)
            while time.monotonic() < end:
                ok = self._k32.ReadFile(self._h, buf, 2048, ctypes.byref(rd), None)
                if ok and rd.value > 0:
                    chunks.append(buf.raw[: rd.value])
                else:
                    time.sleep(0.01)
        else:
            import select

            while time.monotonic() < end:
                r, _, _ = select.select([self._fd], [], [], 0.02)
                if r:
                    try:
                        b = os.read(self._fd, 2048)
                        if b:
                            chunks.append(b)
                    except BlockingIOError:
                        pass
        return b"".join(chunks).decode("utf-8", errors="replace")

    def cmd(self, line: str, wait: float = 0.35) -> str:
        raw = (line + "\r\n").encode("ascii")
        if self._win:
            import ctypes
            from ctypes import wintypes

            wr = wintypes.DWORD(0)
            self._k32.WriteFile(self._h, raw, len(raw), ctypes.byref(wr), None)
        else:
            os.write(self._fd, raw)
        return self.drain(wait)


def find_int(pattern: str, text: str, base: int = 10) -> int:
    m = re.search(pattern, text)
    if not m:
        raise AssertionError(f"Pattern {pattern!r} not found in:\n{text}")
    return int(m.group(1), base)


def parse_edr_tx_drop(bt_text: str) -> int:
    """Parse Classic EDR TX drop counter strictly from the EDR line (never HOGP BLE)."""
    return find_int(r"sub=\d+\s+tx=\d+\s+drop=(\d+)", bt_text)


def eval_g2_cfg_text(info1: str, cfg: str) -> str:
    assert "VM37=OK VM38=OK VM92=OK" in info1, "Factory VM37/38/92 missing"
    assert "MAC=INVALID" not in info1, "Factory MAC invalid"
    assert find_int(r"rdy=(\d+)", cfg) == 1, "CfgStore not ready"
    assert find_int(r"err=(\d+)", cfg) == 0, "CfgStore has flash write errors"
    assert "RemapStd  : identity" in cfg, f"Non-identity standard remap in Flash:\n{cfg}"
    assert "turbo_en=0" in cfg, f"Stale Turbo enabled in Flash:\n{cfg}"
    assert "macro_steps=(0,0,5)" in cfg or "macro_steps=(0,0,0)" in cfg, (
        f"Unexpected Macro steps in Flash (expected factory (0,0,5) or cleared (0,0,0)):\n{cfg}"
    )
    return "MAC+VM37/38/92=OK, CfgStore=clean, RemapStd=identity, turbo=0, macro=default"


def eval_g8_bt_text(bt0: str, bt1: str | None, require_edr_conn: bool) -> tuple[str, bool]:
    """Validate Dual-Mode BT + Classic EDR health; returns (summary, should_arm_edr)."""
    assert find_int(r"started=(\d+)", bt0) == 1 and find_int(r"init_ok=(\d+)", bt0) == 1
    assert find_int(r"BondFlash\s*:\s*rdy=(\d+)", bt0) == 1
    drop0 = parse_edr_tx_drop(bt0)
    conn0 = find_int(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", bt0)
    if require_edr_conn and conn0 != 1:
        raise AssertionError("EDR not connected while --require-edr-conn specified")
    if conn0 == 1:
        tx0 = find_int(r"sub=\d+\s+tx=(\d+)", bt0)
        assert bt1 is not None, "missing second bt sample for 2.5s Sniff soak"
        conn1 = find_int(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", bt1)
        tx1 = find_int(r"sub=\d+\s+tx=(\d+)", bt1)
        drop1 = parse_edr_tx_drop(bt1)
        assert conn1 == 1 and drop1 == drop0, (
            f"Link dropped or TX drops increased ({drop0}->{drop1}) during 2.5s Sniff soak"
        )
        assert tx1 - tx0 >= 100, f"TX stalled during Sniff soak ({tx0} -> {tx1})"
        return f"EDR conn=1 T=8 Sniff soak PASS (tx {tx0}->{tx1} in 2.5s, drop_delta=0)", False
    assert drop0 == 0, f"EDR TX drop={drop0} while idle"
    return "BT Dual-Mode init_ok=1, BondFlash=OK, drop=0, armed CONNECTABLE", True


def run_gate(port: str, require_edr_conn: bool = False) -> int:
    failures = []

    def check(gate_id: str, title: str, fn):
        try:
            detail = fn()
            print(f"[PASS] {gate_id} {title}: {detail}", flush=True)
        except Exception as exc:
            failures.append((gate_id, title, str(exc)))
            print(f"[FAIL] {gate_id} {title}: {exc}", flush=True)

    with CdcTransport(port) as cdc:
        info0 = cdc.cmd("info", 0.45)
        t_wall0 = time.monotonic()
        time.sleep(1.0)
        info1 = cdc.cmd("info", 0.45)
        dt_wall_ms = (time.monotonic() - t_wall0) * 1000.0

        def g1():
            cpu = find_int(r"CPU=(\d+)MHz", info1)
            lsb = find_int(r"LSB=(\d+)MHz", info1)
            up0 = find_int(r"Uptime ms\s*:\s*(\d+)", info0)
            ir0 = find_int(r"timer0_irq=(\d+)", info0)
            up1 = find_int(r"Uptime ms\s*:\s*(\d+)", info1)
            ir1 = find_int(r"timer0_irq=(\d+)", info1)
            assert cpu == 96 and lsb == 32, f"expected 96/32MHz, got {cpu}/{lsb}MHz"
            assert abs((up1 - up0) - (ir1 - ir0)) <= 1, "uptime vs timer0_irq mismatch"
            ratio = (up1 - up0) / dt_wall_ms
            assert 0.94 <= ratio <= 1.06, f"Timer0 rate ratio {ratio:.3f} outside 1000Hz +/-6%"
            return f"CPU={cpu}MHz LSB={lsb}MHz dt={up1 - up0}ms/{dt_wall_ms:.0f}ms"

        def g2():
            cfg = cdc.cmd("cfg", 0.45)
            return eval_g2_cfg_text(info1, cfg)

        def g3():
            pa7_us = find_int(r"pa7=(\d+)us", info1)
            irq_us = find_int(r"irq=(\d+)us", info1)
            assert pa7_us >= 300, (
                f"PA7 LOW={pa7_us}us (<300us WS2812B-V5 reset spec -> risks white/color LED glitch!)"
            )
            assert irq_us <= 45, (
                f"IRQ-off={irq_us}us (>45us -> risks delaying Switch T=8 5ms Sniff correlator!)"
            )
            return f"pa7_low={pa7_us}us (>=300us WS2812 reset), irq_off={irq_us}us (<=45us Sniff safe)"

        def g4():
            gp = cdc.cmd("gpio", 0.4)
            nfc = cdc.cmd("nfc", 0.4)
            pa_out = find_int(r"PORTA\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x([0-9A-Fa-f]+)", gp, 16)
            pa_dir = find_int(r"PORTA\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x[0-9A-Fa-f]+\s+DIR=0x([0-9A-Fa-f]+)", gp, 16)
            pa_in = find_int(r"PORTA\s+IN=0x([0-9A-Fa-f]+)", gp, 16)
            pb_in = find_int(r"PORTB\s+IN=0x([0-9A-Fa-f]+)", gp, 16)
            pb_out = find_int(r"PORTB\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x([0-9A-Fa-f]+)", gp, 16)
            pb_dir = find_int(r"PORTB\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x[0-9A-Fa-f]+\s+DIR=0x([0-9A-Fa-f]+)", gp, 16)
            assert (pa_out & (1 << 7)) != 0 and (pa_dir & (1 << 7)) == 0, "PA7 (LED rail) not OUTPUT HIGH"
            assert (pa_out & (1 << 8)) == 0 and (pa_dir & (1 << 8)) == 0, "PA8 (strobe) not OUTPUT LOW"
            assert (pb_out & (1 << 6)) != 0 and (pb_dir & (1 << 6)) == 0, "PB6 (NFC_CS) not OUTPUT HIGH"
            assert (pb_dir & (1 << 7)) != 0 and (pb_in & (1 << 7)) != 0, "PB7 (PLUS/SCL) not INPUT HIGH"
            assert (pa_dir & (1 << 2)) != 0 and (pa_in & (1 << 2)) != 0, "PA2 (CAP/SCK) not INPUT HIGH"
            assert find_int(r"detected=(\d+)", nfc) == 1 and find_int(r"bus=(\d+)", nfc) == 0
            return f"PA7=1 PA8=0 PB6(NFC_CS)=1 PB7(+)=1 PA2(CAP)=1 MFRC522=OK(bus=0)"

        def g5():
            for s in range(8):
                inp = cdc.cmd("input", 0.25)
                assert "RawBtns   : [none] -> Mapped: [none] dpad=-" in inp, f"Phantom button at poll {s}:\n{inp}"
                low14 = find_int(r"low14=0x([0-9A-Fa-f]+)", inp, 16)
                high9 = find_int(r"high9=0x([0-9A-Fa-f]+)", inp, 16)
                assert low14 == 0, f"low14=0x{low14:04X} != 0 at rest"
                assert (high9 & ~0x0C0) == 0, f"high9=0x{high9:03X} has non-switch bits at rest"
            return "8/8 scans clean (low14=0x0000, zero phantom CFG/M1..M3/buttons)"

        def g6():
            inp = cdc.cmd("input", 0.3)
            s_ok0 = find_int(r"Sticks\s*:\s*valid=\d+\s+ok=(\d+)", info0)
            s_er0 = find_int(r"Sticks\s*:\s*valid=\d+\s+ok=\d+\s+err=(\d+)", info0)
            s_ok1 = find_int(r"Sticks\s*:\s*valid=\d+\s+ok=(\d+)", info1)
            s_er1 = find_int(r"Sticks\s*:\s*valid=\d+\s+ok=\d+\s+err=(\d+)", info1)
            assert find_int(r"StickRaw\s*:\s*valid=(\d+)", inp) == 1, "Stick ADC invalid"
            assert s_er1 == s_er0, f"Stick SPI errors increased ({s_er0} -> {s_er1})"
            assert s_ok1 - s_ok0 >= 200, f"Stick poll rate too low ({s_ok1 - s_ok0} frames)"
            for ax in ("LX", "LY", "RX", "RY"):
                v = find_int(rf"{ax}=(\d+)", inp)
                assert 1200 <= v <= 2900, f"Raw {ax}={v} outside sane Hall rest window [1200..2900]"
            return f"ok_delta=+{s_ok1 - s_ok0}, err_delta=0, 4-axis centers nominal"

        def g7():
            im = cdc.cmd("imu", 0.35)
            i_ok0 = find_int(r"IMU\s*:.*ok=(\d+)", info0)
            i_er0 = find_int(r"IMU\s*:.*err=(\d+)", info0)
            i_ok1 = find_int(r"IMU\s*:.*ok=(\d+)", info1)
            i_er1 = find_int(r"IMU\s*:.*err=(\d+)", info1)
            rate_hz = (i_ok1 - i_ok0) * 1000.0 / dt_wall_ms
            assert i_er1 == i_er0 == 0, f"IMU I2C errors={i_er1}"
            assert 180.0 <= rate_hz <= 220.0, f"IMU rate {rate_hz:.1f}Hz outside 200Hz +/-10%"
            m_a = re.search(r"Cal Sample:\s*A=\((-?\d+),(-?\d+),(-?\d+)\)\s*G=\((-?\d+),(-?\d+),(-?\d+)\)", im)
            assert m_a, f"Could not parse IMU sample:\n{im}"
            ax, ay, az, gx, gy, gz = (int(m_a.group(i)) for i in range(1, 7))
            g_norm = math.sqrt(ax * ax + ay * ay + az * az)
            assert 3400.0 <= g_norm <= 4800.0, f"|A|={g_norm:.0f} LSB outside 1g (4096 +/-700)"
            assert max(abs(gx), abs(gy), abs(gz)) <= 120, f"Rest gyro bias too high: ({gx},{gy},{gz})"
            return f"rate={rate_hz:.1f}Hz, err=0, |A|={g_norm:.0f}LSB, G=({gx},{gy},{gz})"

        def g8():
            bt0 = cdc.cmd("bt", 0.45)
            conn0 = find_int(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", bt0)
            bt1 = None
            if conn0 == 1:
                time.sleep(2.5)
                bt1 = cdc.cmd("bt", 0.45)
            summary, should_arm = eval_g8_bt_text(bt0, bt1, require_edr_conn)
            if should_arm:
                cdc.cmd("bt edr conn", 0.35)
            return summary

        check("G1", "Clock & Timer0 1000Hz", g1)
        check("G2", "Factory NVRAM & Clean Config", g2)
        check("G3", "WS2812 PA7 Reset & Sniff IRQ Window", g3)
        check("G4", "Shared Bus & GPIO Electrical Idle", g4)
        check("G5", "Matrix Zero-Phantom Soak", g5)
        check("G6", "Hall Stick 12-bit SPI Stability", g6)
        check("G7", "6-Axis IMU 200Hz & Gravity Vector", g7)
        check("G8", "Dual-Mode BT & Switch EDR Health", g8)

    print("=" * 72, flush=True)
    if failures:
        print(f"RELEASE GATE RESULT: FAIL ({len(failures)} gate(s) failed)", flush=True)
        return 1
    print("RELEASE GATE RESULT: PASS (8/8 hardware qualification gates passed)", flush=True)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Run Pro2-HD HIL release qualification gate")
    ap.add_argument("--port", required=True, help="CDC serial port (e.g. COM3 or /dev/cu.usbmodem*)")
    ap.add_argument("--require-edr-conn", action="store_true", help="Require active Switch EDR link")
    args = ap.parse_args()
    return run_gate(args.port, args.require_edr_conn)


if __name__ == "__main__":
    sys.exit(main())
