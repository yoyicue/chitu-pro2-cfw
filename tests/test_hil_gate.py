#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests for tools/hil_gate.py G2 factory macro and G8 Classic EDR drop parsing."""
import os
import sys
import unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "tools"))

import hil_gate  # noqa: E402


class HilGateParserTests(unittest.TestCase):
    INFO_OK = "NVRAM     : MAC=00:11:22:33:44:55 VM37=OK VM38=OK VM92=OK\n"
    CFG_BASE = (
        "CfgStore  : rdy=1 slot=0 gen=1 err=0\n"
        "RemapStd  : identity\n"
        "InputEng  : turbo_en=0 preset=1 macro_steps={steps}\n"
    )

    def test_g2_accepts_factory_5step_m3_macro_and_cleared_zero_but_rejects_dirty(self) -> None:
        self.assertIn("macro=default", hil_gate.eval_g2_cfg_text(self.INFO_OK, self.CFG_BASE.format(steps="(0,0,5)")))
        self.assertIn("macro=default", hil_gate.eval_g2_cfg_text(self.INFO_OK, self.CFG_BASE.format(steps="(0,0,0)")))
        with self.assertRaises(AssertionError):
            hil_gate.eval_g2_cfg_text(self.INFO_OK, self.CFG_BASE.format(steps="(1,0,5)"))
        with self.assertRaises(AssertionError):
            hil_gate.eval_g2_cfg_text(self.INFO_OK, self.CFG_BASE.format(steps="(0,0,7)"))

    def test_g8_reads_classic_edr_drop_counter_even_when_hogp_ble_prints_drop_first(self) -> None:
        bt0 = (
            "BT Stack  : started=1 init_ok=1 (at 320ms) ev=12 ble_pkt=0\n"
            "HOGP BLE  : h=0x0040 ccc(r1=1 r2=1 r4=1 bat=1) tx=50 drop=0 rd=2 wr=4\n"
            "EDR HID   : prof=ns conn=1 cid=0x0041 imu=1 rmb=1 led=0x1 rx=10\n"
            "EDR EIR   : fec=1 en=1 len=40 pkt=0 ptr=0x00000000 scan=0x00/00 sub=4 tx=100 drop=0 rec=0\n"
            "BondFlash : rdy=1 load=1 slot=0 gen=2 used=1 dirty=0 ns=none xb=none\n"
        )
        bt1_drop = bt0.replace("sub=4 tx=100 drop=0", "sub=4 tx=260 drop=9")
        bt1_ok = bt0.replace("sub=4 tx=100 drop=0", "sub=4 tx=260 drop=0")

        self.assertEqual(hil_gate.parse_edr_tx_drop(bt0), 0)
        self.assertEqual(hil_gate.parse_edr_tx_drop(bt1_drop), 9)
        summary, arm = hil_gate.eval_g8_bt_text(bt0, bt1_ok, require_edr_conn=True)
        self.assertIn("drop_delta=0", summary)
        self.assertFalse(arm)
        with self.assertRaises(AssertionError):
            hil_gate.eval_g8_bt_text(bt0, bt1_drop, require_edr_conn=True)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(HilGateParserTests)
    res = unittest.TextTestRunner(verbosity=1).run(suite)
    if not res.wasSuccessful():
        sys.exit(1)
    print(f"[PASS] hil_gate.py G2 Default Macro & G8 Classic EDR Drop Gates ({res.testsRun}/{res.testsRun})")
