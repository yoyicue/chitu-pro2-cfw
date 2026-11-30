#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/chitu_ota.py VID/PID port filtering and usb-uboot safety."""
import argparse
import os
import sys
import tempfile
import types
import unittest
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

    def test_hidraw_discovery_filters_strictly_for_switch_pro_vid_pid(self) -> None:
        with tempfile.TemporaryDirectory(prefix="test_chitu_hidraw_") as tmp:
            sys_hid = os.path.join(tmp, "sys_hidraw")
            dev_dir = os.path.join(tmp, "dev")
            os.makedirs(dev_dir, exist_ok=True)
            for name, hid_id in (
                ("hidraw0", "0003:0000046D:0000C52B"),
                ("hidraw1", "0003:0000057E:00002009"),
            ):
                d = os.path.join(sys_hid, name, "device")
                os.makedirs(d, exist_ok=True)
                open(os.path.join(d, "uevent"), "w", encoding="utf-8").write(f"HID_ID={hid_id}\n")
                open(os.path.join(dev_dir, name), "wb").close()
            found = chitu_ota.find_switch_hidraw_paths(sys_hidraw_root=sys_hid, dev_root=dev_dir)
            self.assertEqual(found, [os.path.join(dev_dir, "hidraw1")])


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(ChituOtaPortSelectionTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print(f"[PASS] chitu_ota.py VID/PID CDC & hidraw Port Selection Gates ({res.testsRun}/{res.testsRun})")
