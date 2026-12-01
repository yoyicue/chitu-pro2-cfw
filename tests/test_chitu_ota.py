#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/chitu_ota.py VID/PID port filtering and usb-uboot safety."""
import argparse
import io
import os
import sys
import tempfile
import types
import unittest
from contextlib import redirect_stdout
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))

import chitu_ota  # noqa: E402


class ChituOtaPortSelectionTests(unittest.TestCase):
    def _make_fake_sysfs_tty(
        self,
        root: str,
        ports: list[tuple[str, str, str]],
    ) -> tuple[str, str]:
        sys_tty = os.path.join(root, "sys_tty")
        dev_dir = os.path.join(root, "dev")
        os.makedirs(sys_tty, exist_ok=True)
        os.makedirs(dev_dir, exist_ok=True)
        for name, vid_hex, pid_hex in ports:
            usb_dev = os.path.join(root, "usb", name)
            iface = os.path.join(usb_dev, "1-1:1.0")
            os.makedirs(iface, exist_ok=True)
            open(os.path.join(usb_dev, "idVendor"), "w", encoding="utf-8").write(vid_hex + "\n")
            open(os.path.join(usb_dev, "idProduct"), "w", encoding="utf-8").write(pid_hex + "\n")
            tty_node = os.path.join(sys_tty, name)
            os.makedirs(tty_node, exist_ok=True)
            os.symlink(iface, os.path.join(tty_node, "device"))
            open(os.path.join(dev_dir, name), "wb").close()
        return sys_tty, dev_dir

    def test_usb_uboot_skips_unrelated_first_serial_port_and_targets_chitu_cdc(self) -> None:
        # Exact repro: unrelated device sorts FIRST (ttyACM0), Chitu CDC 1209:5242 sorts SECOND (ttyACM1)
        with tempfile.TemporaryDirectory(prefix="test_chitu_ota_") as tmp:
            sys_tty, dev_dir = self._make_fake_sysfs_tty(
                tmp,
                [("ttyACM0", "2341", "0043"), ("ttyACM1", "1209", "5242")],
            )
            fake_list_ports = types.SimpleNamespace(comports=lambda: [])
            fake_serial_tools = types.SimpleNamespace(list_ports=fake_list_ports)
            fake_serial = types.SimpleNamespace(tools=fake_serial_tools)
            with mock.patch.dict(
                sys.modules,
                {"serial": fake_serial, "serial.tools": fake_serial_tools, "serial.tools.list_ports": fake_list_ports},
            ):
                port = chitu_ota.find_cdc_port(None, sys_tty_root=sys_tty, dev_root=dev_dir)
                self.assertEqual(port, os.path.join(dev_dir, "ttyACM1"))

                sent_to: list[str] = []
                args = argparse.Namespace(port=None)
                with (
                    mock.patch.object(chitu_ota, "find_cdc_port", return_value=port),
                    mock.patch.object(chitu_ota, "_send_cdc_uboot", side_effect=lambda p: sent_to.append(p)),
                ):
                    rc = chitu_ota.cmd_usb_uboot(args)
                self.assertEqual(rc, 0)
                self.assertEqual(sent_to, [os.path.join(dev_dir, "ttyACM1")])

    def test_usb_uboot_refuses_unrelated_serial_ports_when_chitu_absent(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_chitu_ota_none_") as tmp:
            sys_tty, dev_dir = self._make_fake_sysfs_tty(tmp, [("ttyACM0", "2341", "0043")])
            fake_list_ports = types.SimpleNamespace(comports=lambda: [])
            fake_serial_tools = types.SimpleNamespace(list_ports=fake_list_ports)
            fake_serial = types.SimpleNamespace(tools=fake_serial_tools)
            with (
                mock.patch.dict(
                    sys.modules,
                    {"serial": fake_serial, "serial.tools": fake_serial_tools, "serial.tools.list_ports": fake_list_ports},
                ),
                mock.patch.object(sys, "platform", "linux"),
            ):
                self.assertIsNone(chitu_ota.find_cdc_port(None, sys_tty_root=sys_tty, dev_root=dev_dir))
                args = argparse.Namespace(port=None)
                with (
                    mock.patch.object(chitu_ota, "find_cdc_ports", return_value=[]),
                    mock.patch.object(chitu_ota, "find_switch_hidraw_paths", return_value=[]),
                    mock.patch.object(chitu_ota, "_send_cdc_uboot") as send_mock,
                ):
                    rc = chitu_ota.cmd_usb_uboot(args)
                self.assertNotEqual(rc, 0)
                send_mock.assert_not_called()

    def test_usb_uboot_refuses_ambiguous_multiple_chitu_cdc_ports(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_chitu_ota_multi_") as tmp:
            sys_tty, dev_dir = self._make_fake_sysfs_tty(
                tmp,
                [("ttyACM0", "1209", "5242"), ("ttyACM1", "1209", "5242")],
            )
            fake_list_ports = types.SimpleNamespace(comports=lambda: [])
            fake_serial_tools = types.SimpleNamespace(list_ports=fake_list_ports)
            fake_serial = types.SimpleNamespace(tools=fake_serial_tools)
            with mock.patch.dict(
                sys.modules,
                {"serial": fake_serial, "serial.tools": fake_serial_tools, "serial.tools.list_ports": fake_list_ports},
            ):
                with self.assertRaises(RuntimeError) as ctx:
                    chitu_ota.find_cdc_port(None, sys_tty_root=sys_tty, dev_root=dev_dir)
                self.assertIn("--port", str(ctx.exception))

    def test_hidraw_discovery_filters_strictly_for_switch_pro_usb_bus_vid_pid(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_chitu_hidraw_") as tmp:
            sys_hid = os.path.join(tmp, "sys_hidraw")
            dev_dir = os.path.join(tmp, "dev")
            os.makedirs(dev_dir, exist_ok=True)
            for name, hid_id in (
                ("hidraw0", "0003:0000046D:0000C52B"),  # USB keyboard/dongle (wrong VID/PID)
                ("hidraw1", "0005:0000057E:00002009"),  # Bluetooth Switch Pro (BUS_BLUETOOTH=0005)
                ("hidraw2", "0003:0000057E:00002009"),  # Wired USB Switch Pro (BUS_USB=0003)
            ):
                d = os.path.join(sys_hid, name, "device")
                os.makedirs(d, exist_ok=True)
                open(os.path.join(d, "uevent"), "w", encoding="utf-8").write(f"HID_ID={hid_id}\n")
                open(os.path.join(dev_dir, name), "wb").close()
            found = chitu_ota.find_switch_hidraw_paths(sys_hidraw_root=sys_hid, dev_root=dev_dir)
            usb_node = os.path.join(dev_dir, "hidraw2")
            bt_node = os.path.join(dev_dir, "hidraw1")
            self.assertEqual(found, [usb_node])

            # Coexisting Bluetooth Switch Pro MUST NOT trigger false multi-device ambiguity in usb-uboot
            with (
                mock.patch.object(chitu_ota, "find_cdc_port", return_value=None),
                mock.patch.object(chitu_ota, "find_switch_hidraw_paths", return_value=found),
            ):
                rc = chitu_ota.cmd_usb_uboot(argparse.Namespace(port=None))
            self.assertEqual(rc, 0)
            self.assertEqual(
                open(usb_node, "rb").read(),
                bytes([0x05, 0x06, 0x53, 0x10, 0x01, 0x01, 0x01]) + bytes(57),
            )
            self.assertEqual(open(bt_node, "rb").read(), b"")

    def test_inspect_accepts_valid_and_rejects_one_byte_corrupted_bank_a_image(self) -> None:
        valid_img = os.path.join(REPO_ROOT, "build", "pro2hd", "chitu_pro2_pro2hd_bankA.bin")
        self.assertTrue(os.path.exists(valid_img), f"Missing built fixture: {valid_img}")
        self.assertEqual(chitu_ota.cmd_inspect(argparse.Namespace(image=valid_img)), 0)

        with tempfile.TemporaryDirectory(prefix="test_chitu_corrupt_") as tmp:
            corrupt_path = os.path.join(tmp, "corrupt_bankA.bin")
            data = bytearray(open(valid_img, "rb").read())
            data[1024] ^= 0x01
            open(corrupt_path, "wb").write(data)
            self.assertNotEqual(chitu_ota.cmd_inspect(argparse.Namespace(image=corrupt_path)), 0)

    def test_usb_uboot_windows_com_port_uses_pyserial_and_hints_flash_safe(self) -> None:
        writes: list[tuple[str, bytes, bool, bool]] = []

        class FakeSerial:
            def __init__(self, port: str, baudrate: int = 115200, **_kwargs) -> None:
                self.port = port
                self.dtr = False
                self.rts = False
                self._buf = bytearray()

            def __enter__(self):
                return self

            def __exit__(self, *_exc) -> None:
                writes.append((self.port, bytes(self._buf), self.dtr, self.rts))

            def write(self, data: bytes) -> int:
                self._buf.extend(data)
                return len(data)

            def flush(self) -> None:
                pass

        fake_port = types.SimpleNamespace(device="COM5", vid=0x1209, pid=0x5242)
        fake_list_ports = types.SimpleNamespace(comports=lambda: [fake_port])
        fake_serial_tools = types.SimpleNamespace(list_ports=fake_list_ports)
        fake_serial = types.SimpleNamespace(Serial=FakeSerial, tools=fake_serial_tools)

        buf = io.StringIO()
        with (
            mock.patch.object(sys, "platform", "win32"),
            mock.patch.dict(
                sys.modules,
                {"serial": fake_serial, "serial.tools": fake_serial_tools, "serial.tools.list_ports": fake_list_ports},
            ),
            mock.patch.object(chitu_ota.time, "sleep", lambda _s: None),
            redirect_stdout(buf),
        ):
            rc = chitu_ota.cmd_usb_uboot(argparse.Namespace(port=None))
        self.assertEqual(rc, 0)
        self.assertEqual(writes, [("COM5", b"\r\nuboot\r\n", True, True)])
        out = buf.getvalue()
        self.assertIn("flash_safe.py flash", out)
        self.assertNotIn("jluboottool.py", out)

    def test_ble_uboot_requires_zero_status_ack_or_usb_reenum_and_fails_on_silence_or_error(self) -> None:
        import asyncio

        def run_case(
            replies: list[bytes],
            *,
            fail_ff02_notify: bool = False,
            usb_appears_after_write: bool = False,
            disconnect_after_write: bool = False,
        ) -> tuple[int, str, int, int]:
            attempts = 0
            writes = 0
            usb_state = {"count": 0}

            class FakeBleakClient:
                def __init__(self, _target: str, timeout: float = 12.0) -> None:
                    self._cb = None

                async def __aenter__(self):
                    nonlocal attempts
                    attempts += 1
                    return self

                async def __aexit__(self, *_exc) -> None:
                    pass

                async def start_notify(self, _uuid: str, cb) -> None:
                    if fail_ff02_notify:
                        raise RuntimeError("FF02 CCCD subscribe failed")
                    self._cb = cb

                async def write_gatt_char(self, _uuid: str, _data: bytes, response: bool = False) -> None:
                    nonlocal writes
                    writes += 1
                    if usb_appears_after_write:
                        usb_state["count"] = 1
                    if self._cb is not None:
                        for pkt in replies:
                            self._cb(0, pkt)
                    if disconnect_after_write:
                        raise RuntimeError("BLE link dropped during reboot")

            fake_bleak = types.SimpleNamespace(BleakClient=FakeBleakClient, BleakScanner=None)
            real_wait_for = asyncio.wait_for

            async def fast_wait_for(coro, timeout=None):
                return await real_wait_for(coro, timeout=min(timeout or 0.05, 0.02))

            async def fast_sleep(_s: float) -> None:
                return None

            async def fast_wait_usb(before: int, _timeout_s: float) -> bool:
                return chitu_ota.count_usb_br23_uboot() > before

            buf = io.StringIO()
            args = argparse.Namespace(addr="AA:BB:CC:DD:EE:FF", uboot=True, image=None)
            with (
                mock.patch.dict(sys.modules, {"bleak": fake_bleak}),
                mock.patch.object(chitu_ota.asyncio, "sleep", side_effect=fast_sleep),
                mock.patch.object(chitu_ota.asyncio, "wait_for", side_effect=fast_wait_for),
                mock.patch.object(chitu_ota, "count_usb_br23_uboot", side_effect=lambda: usb_state["count"]),
                mock.patch.object(chitu_ota, "_wait_for_new_uboot_usb", side_effect=fast_wait_usb),
                redirect_stdout(buf),
            ):
                rc = asyncio.run(chitu_ota.run_ble_ota(args))
            return rc, buf.getvalue(), attempts, writes

        # 1. Valid 0x53/10 ACK with status=0x00 (after unrelated 0x07 noise) -> PASS (0)
        rc_ok, out_ok, att_ok, wr_ok = run_case([
            bytes([0x11, 0x07, 0x80, 0x80, 0x80, 0x80, 0x00]),
            bytes([0x06, 0x53, 0x10, 0x01, 0x00, 0x02]),
        ])
        self.assertEqual((rc_ok, att_ok, wr_ok), (0, 1, 1))
        self.assertIn("BR23UBOOT1.00", out_ok)

        # 2. Explicit failure status 0x04 -> FAIL (1) immediately, no false success print
        rc_err, out_err, att_err, wr_err = run_case([bytes([0x06, 0x53, 0x10, 0x01, 0x04, 0x02])])
        self.assertEqual((rc_err, att_err, wr_err), (1, 1, 1))
        self.assertIn("0x04", out_err)
        self.assertNotIn("rebooting cleanly", out_err)

        # 3. FF02 subscribe fails, FF01 still written, 4C4A:2342 enumerates on USB -> PASS (0)
        rc_nf, out_nf, att_nf, wr_nf = run_case(
            [], fail_ff02_notify=True, usb_appears_after_write=True
        )
        self.assertEqual((rc_nf, att_nf, wr_nf), (0, 1, 1))
        self.assertIn("4c4a:2342", out_nf.lower())

        # 4. Device reboots immediately into 4C4A:2342 without sending FF02 ACK -> PASS (0)
        rc_imm, _, att_imm, wr_imm = run_case(
            [], usb_appears_after_write=True, disconnect_after_write=True
        )
        self.assertEqual((rc_imm, att_imm, wr_imm), (0, 1, 1))

        # 5. Complete silence AND no 4C4A:2342 USB enumeration -> FAIL (1)
        rc_sil, out_sil, _, wr_sil = run_case([])
        self.assertEqual(rc_sil, 1)
        self.assertEqual(wr_sil, 4)
        self.assertNotIn("rebooting cleanly", out_sil)

    def test_ble_target_selection_rejects_multiple_controllers_and_requires_addr(self) -> None:
        import asyncio

        d1 = types.SimpleNamespace(name="Mobapad-Pro2-HD", address="11:22:33:44:55:66")
        d2 = types.SimpleNamespace(name="Mobapad-Pro2-HD", address="AA:BB:CC:DD:EE:FF")
        other = types.SimpleNamespace(name="Other-BLE", address="00:00:00:00:00:01")

        self.assertEqual(chitu_ota.select_ble_target([other, d1]), "11:22:33:44:55:66")
        with self.assertRaises(RuntimeError) as ctx:
            chitu_ota.select_ble_target([d1, d2])
        self.assertIn("--addr", str(ctx.exception))

        class FakeScanner:
            @staticmethod
            async def discover(timeout: float = 5.0):
                return [d1, d2]

        class NeverConnectClient:
            def __init__(self, *_a, **_kw) -> None:
                raise AssertionError("Must not connect when multiple controllers match")

        fake_bleak = types.SimpleNamespace(BleakClient=NeverConnectClient, BleakScanner=FakeScanner)
        buf = io.StringIO()
        args = argparse.Namespace(addr=None, uboot=True, image=None)
        with mock.patch.dict(sys.modules, {"bleak": fake_bleak}), redirect_stdout(buf):
            rc = asyncio.run(chitu_ota.run_ble_ota(args))
        self.assertEqual(rc, 1)
        self.assertIn("--addr", buf.getvalue())

    def test_ble_uboot_confirms_late_usb_enumeration_after_ble_exits_and_parses_win_ids(self) -> None:
        import asyncio

        multi_sz = (
            "USB\\VID_1209&PID_5242\\0001\0"
            "usb\\vid_4c4a&pid_2342\\6&12345&0&2\0"
            "USB\\VID_4C4A&PID_2342&MI_00\\7&9999&0&0000\0\0"
        )
        self.assertEqual(chitu_ota._count_win_usb_device_ids(multi_sz), 1)

        usb_state = {"count": 0}
        attempts = {"n": 0}

        class LateUsbBleakClient:
            def __init__(self, _target: str, timeout: float = 12.0) -> None:
                pass

            async def __aenter__(self):
                attempts["n"] += 1
                if attempts["n"] >= 2:
                    usb_state["count"] = 1  # Device finished rebooting into USB UBOOT by attempt 2
                    raise RuntimeError("BLE device disappeared after reboot")
                return self

            async def __aexit__(self, *_exc) -> None:
                pass

            async def start_notify(self, _uuid: str, _cb) -> None:
                raise RuntimeError("FF02 unavailable")

            async def write_gatt_char(self, _uuid: str, _data: bytes, response: bool = False) -> None:
                return None

        fake_bleak = types.SimpleNamespace(BleakClient=LateUsbBleakClient, BleakScanner=None)

        async def fast_sleep(_s: float) -> None:
            return None

        async def fast_wait_usb(before: int, _timeout_s: float) -> bool:
            return chitu_ota.count_usb_br23_uboot() > before

        buf = io.StringIO()
        args = argparse.Namespace(addr="AA:BB:CC:DD:EE:FF", uboot=True, image=None)
        with (
            mock.patch.dict(sys.modules, {"bleak": fake_bleak}),
            mock.patch.object(chitu_ota.asyncio, "sleep", side_effect=fast_sleep),
            mock.patch.object(chitu_ota, "count_usb_br23_uboot", side_effect=lambda: usb_state["count"]),
            mock.patch.object(chitu_ota, "_wait_for_new_uboot_usb", side_effect=fast_wait_usb),
            redirect_stdout(buf),
        ):
            rc = asyncio.run(chitu_ota.run_ble_ota(args))
        self.assertEqual(rc, 0)
        self.assertIn("4c4a:2342", buf.getvalue().lower())

    def test_ble_ota_uses_factory_compatible_50_before_51_sequence_and_verifies_offsets(self) -> None:
        import asyncio

        img_path = os.path.join(REPO_ROOT, "build", "pro2hd", "chitu_pro2_pro2hd_bankA.bin")
        enc, _ = chitu_ota.parse_enc_payload(img_path)
        expected_crc = chitu_ota.crc16_jl(enc)
        # Keep mock transfer fast by using a small valid ENC prefix wrapped in a temp file via patch
        small_enc = enc[:820]
        small_crc = chitu_ota.crc16_jl(small_enc)
        ctrl_order: list[int] = []
        rx_data = bytearray()

        class FakeOtaClient:
            def __init__(self, _target: str, timeout: float = 15.0) -> None:
                self._cb_ff02 = None
                self._cb_ff11 = None

            async def __aenter__(self):
                return self

            async def __aexit__(self, *_exc) -> None:
                pass

            async def start_notify(self, uuid: str, cb) -> None:
                if uuid == chitu_ota.UUID_FF02:
                    self._cb_ff02 = cb
                elif uuid == chitu_ota.UUID_FF11:
                    self._cb_ff11 = cb

            async def stop_notify(self, _uuid: str) -> None:
                pass

            async def write_gatt_char(self, uuid: str, data: bytes, response: bool = False) -> None:
                if uuid == chitu_ota.UUID_FF01 and data[:3] == bytes([0x05, 0x84, 0x01]):
                    rsp = bytes.fromhex("12 84 01 01 56 21 15 03 05 00 00 00 00 22 01 13 a0 00")
                    self._cb_ff02(0, rsp)
                elif uuid == chitu_ota.UUID_FF11:
                    op = data[1]
                    ctrl_order.append(op)
                    if op == 0x50:
                        self.assert_ready = data
                        self._cb_ff11(0, bytes([0x04, 0x50, 0x00, 0x00]))
                    elif op == 0x51:
                        self._cb_ff11(0, bytes([0x05, 0x51, 0x00, 0x01, 0x90]))
                    elif op == 0x53:
                        self._cb_ff11(0, bytes([0x04, 0x53, 0x00, 0x00]))
                elif uuid == chitu_ota.UUID_FF12:
                    rx_data.extend(data)
                    if len(rx_data) in (400, 800, len(small_enc)):
                        ack = bytes([0x08, 0x52, 0x00, 0x00]) + len(rx_data).to_bytes(4, "big")
                        self._cb_ff11(0, ack)

        fake_bleak = types.SimpleNamespace(BleakClient=FakeOtaClient, BleakScanner=None)
        buf = io.StringIO()
        args = argparse.Namespace(addr="A0:5A:59:D4:AC:BF", uboot=False, image="dummy.enc.bin", delay=0.0)
        with (
            mock.patch.dict(sys.modules, {"bleak": fake_bleak}),
            mock.patch.object(chitu_ota, "parse_enc_payload", return_value=(small_enc, "ENC")),
            redirect_stdout(buf),
        ):
            rc = asyncio.run(chitu_ota.run_ble_ota(args))
        self.assertEqual(rc, 0, buf.getvalue())
        self.assertEqual(ctrl_order, [0x50, 0x51, 0x53])
        self.assertEqual(bytes(rx_data), small_enc)
        self.assertEqual(chitu_ota.crc16_jl(bytes(rx_data)), small_crc)
        self.assertTrue(expected_crc != 0)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(ChituOtaPortSelectionTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print(f"[PASS] chitu_ota.py VID/PID, CRC Inspect & Cross-Platform CDC Gates ({res.testsRun}/{res.testsRun})")
