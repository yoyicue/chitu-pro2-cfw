// SPDX-License-Identifier: GPL-3.0-or-later
//! Suite 4: Mobapad App `kr` Configuration Protocol Regression over BOTH
//! USB HID Tunnel (`057E:2009`, OUT `0x05` / IN `0x04`) AND BLE GATT
//! (`"Mobapad-Pro2-HD"`, Service `0xFF00`, TX `0xFF01` WWR, RX `0xFF02` Notify).
//!
//! Covers:
//!   KR1. Transport Setup (USB HID `0x05/0x04` or BLE GATT `0xFF00/FF01/FF02`)
//!   KR2. `0x84/01` Firmware Version/HW ID (`562115`, `0113A0`) & `0x76` Status/MAC
//!   KR3. `0x77/08` 11-Chunk 142-Byte Full Profile Dump Reassembly
//!   KR4. `0x6C/11` 8-Page 20-Key Multi-Remap Table Reassembly & Structural Check
//!   KR5. `0x6C/10` -> `0x6C/12` Multi-Key Remap Round-Trip on `M3` (+ guaranteed restore!)
//!   KR6. `0x3F/1D` -> `0x3F/1E` Stick Deadzone Round-Trip (+ guaranteed restore!)
//!   KR7. `0x33/01` -> `0x32/01` Auto-Sleep Timer Round-Trip (+ guaranteed restore!)
//!   KR8. `0x79/01` Macro Table Readback & `0x01/02` -> `0x07` -> `0x01/04` Key Test Telemetry
//!   KR9. Optional Interactive `--keytest` Guided 0x07 App Keycode Verification (BLE or USB)

use crate::hid_backend::{BusType, HidApi, HidDevice};
use crate::report::SuiteReport;
use crate::suite_switch::{SWITCH_PRO_PID, SWITCH_PRO_VID};
use anyhow::{anyhow, bail, ensure, Context, Result};
#[cfg(feature = "desktop")]
use btleplug::api::{
    Central, Characteristic, Manager as _, Peripheral as _, ScanFilter, WriteType,
};
#[cfg(feature = "desktop")]
use btleplug::platform::{Manager, Peripheral};
#[cfg(feature = "desktop")]
use futures::StreamExt;
use std::collections::BTreeMap;
#[cfg(feature = "desktop")]
use std::pin::Pin;
use std::time::{Duration, Instant};
#[cfg(feature = "desktop")]
use uuid::Uuid;

pub const KR_BLE_DEFAULT_NAME: &str = "Mobapad-Pro2-HD";
#[cfg(feature = "desktop")]
pub const KR_SVC_UUID: Uuid = Uuid::from_u128(0x0000ff00_0000_1000_8000_00805f9b34fb);
#[cfg(feature = "desktop")]
pub const KR_TX_FF01_UUID: Uuid = Uuid::from_u128(0x0000ff01_0000_1000_8000_00805f9b34fb);
#[cfg(feature = "desktop")]
pub const KR_RX_FF02_UUID: Uuid = Uuid::from_u128(0x0000ff02_0000_1000_8000_00805f9b34fb);

pub const KR_KEY_M3: u8 = 0x03;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KrTransportPref {
    Auto,
    Usb,
    Ble,
}

#[derive(Debug, Clone)]
pub struct KrOptions {
    pub transport: KrTransportPref,
    pub ble_name: String,
    pub ble_scan_secs: u64,
    pub read_only: bool,
    pub interactive_keytest: bool,
    pub keytest_timeout_secs: u64,
}

/// Decoded Mobapad App `0x07` (`TestModeKeyEventRsp`) 17-byte real-time Key Test packet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KrTestModeKeyEvent {
    pub lx: u8,
    pub ly: u8,
    pub rx: u8,
    pub ry: u8,
    pub l2: u8,
    pub r2: u8,
    pub raw_mask40: u64,
    /// Decoded Mobapad App 1-byte key IDs (`KR_KEY_*`) matching the 40-bit bitmask.
    pub keys: Vec<u8>,
}

impl KrTestModeKeyEvent {
    /// Mirrors Mobapad App `TestModeKeyEventRsp.isEnd()` (all 4 stick axes == 128, zero keys).
    pub fn is_rest_neutral(&self) -> bool {
        self.lx == 0x80
            && self.ly == 0x80
            && self.rx == 0x80
            && self.ry == 0x80
            && self.raw_mask40 == 0
            && self.keys.is_empty()
    }

    pub fn key_names(&self) -> Vec<&'static str> {
        self.keys.iter().map(|&k| kr_key_name(k)).collect()
    }
}

/// Summary of one macro slot parsed from paged `0x79/01` (`QueryMacroSubReq`) payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KrMacroSlotSummary {
    pub macro_key: u8,
    pub trigger_method: u8,
    pub cycle_ms: u32,
    pub steps: Vec<(u8, u16, u16, Vec<u8>)>,
}

/// Classification of one `0x07` frame against a prompted target key during `--keytest`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum KeytestFrameOutcome {
    Idle,
    ExactMatch,
    Crosstalk(Vec<u8>),
    WrongKey(Vec<u8>),
}

pub fn evaluate_keytest_frame(expected_code: u8, ev: &KrTestModeKeyEvent) -> KeytestFrameOutcome {
    if ev.keys.is_empty() {
        KeytestFrameOutcome::Idle
    } else if ev.keys.len() == 1 && ev.keys[0] == expected_code {
        KeytestFrameOutcome::ExactMatch
    } else if ev.keys.contains(&expected_code) {
        KeytestFrameOutcome::Crosstalk(ev.keys.clone())
    } else {
        KeytestFrameOutcome::WrongKey(ev.keys.clone())
    }
}

/// Final verdict for one prompted key across press + release phases in `--keytest`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum KeytestKeyVerdict {
    Passed,
    FailedCrosstalk(Vec<u8>),
    FailedTimeout { last_seen: Vec<u8> },
    FailedReleaseTimeout,
}

/// Stateful per-key validator for `--keytest`.
/// Any crosstalk frame observed during press OR release permanently fails the key,
/// even if a subsequent frame shows the isolated expected key before release.
#[derive(Debug, Clone)]
pub struct KeytestKeyTracker {
    expected_code: u8,
    matched: bool,
    released: bool,
    crosstalk: Option<Vec<u8>>,
    last_seen: Vec<u8>,
}

impl KeytestKeyTracker {
    pub fn new(expected_code: u8) -> Self {
        Self {
            expected_code,
            matched: false,
            released: false,
            crosstalk: None,
            last_seen: Vec::new(),
        }
    }

    pub fn on_press_frame(&mut self, ev: &KrTestModeKeyEvent) -> (KeytestFrameOutcome, bool) {
        let outcome = evaluate_keytest_frame(self.expected_code, ev);
        match &outcome {
            KeytestFrameOutcome::ExactMatch => {
                self.matched = true;
                (outcome, true)
            }
            KeytestFrameOutcome::Crosstalk(keys) => {
                if self.crosstalk.is_none() {
                    self.crosstalk = Some(keys.clone());
                }
                self.last_seen = keys.clone();
                (outcome, false)
            }
            KeytestFrameOutcome::WrongKey(keys) => {
                self.last_seen = keys.clone();
                (outcome, false)
            }
            KeytestFrameOutcome::Idle => (outcome, false),
        }
    }

    pub fn on_release_frame(&mut self, ev: &KrTestModeKeyEvent) -> bool {
        if ev.keys.is_empty() {
            self.released = true;
            return true;
        }
        if ev.keys.len() > 1 || ev.keys[0] != self.expected_code {
            if self.crosstalk.is_none() {
                self.crosstalk = Some(ev.keys.clone());
            }
        }
        false
    }

    pub fn finish(self) -> KeytestKeyVerdict {
        if let Some(ct) = self.crosstalk {
            KeytestKeyVerdict::FailedCrosstalk(ct)
        } else if !self.matched {
            KeytestKeyVerdict::FailedTimeout {
                last_seen: self.last_seen,
            }
        } else if !self.released {
            KeytestKeyVerdict::FailedReleaseTimeout
        } else {
            KeytestKeyVerdict::Passed
        }
    }
}

pub const MAX_3A_STEP_KEYS: usize = 10;

pub const KR_CAP_FULL_MACRO_EXPORT: u16 = 0x0001;
pub const KR_CAP_ATOMIC_2E_REENABLE: u16 = 0x0002;
pub const KR_CAPS_REQUIRED_FOR_MACRO_WRITE: u16 =
    KR_CAP_FULL_MACRO_EXPORT | KR_CAP_ATOMIC_2E_REENABLE;

pub fn build_2e_macro_trigger(macro_key: u8, method: u8, sn: u8) -> [u8; 7] {
    [0x07, 0x2E, 0x00, 0x00, macro_key, method, sn]
}

pub fn parse_53_13_caps(pkt: &[u8]) -> u16 {
    if pkt.len() >= 8 && pkt[1] == 0x53 && pkt[2] == 0x13 && pkt[4] == 0x00 {
        u16::from_le_bytes([pkt[5], pkt[6]])
    } else {
        0
    }
}

/// Combines Key Test enter/body/exit outcomes so exit failure is NEVER silently swallowed.
pub fn combine_keytest_lifecycle<T>(
    enter_res: Result<()>,
    body_res: Result<T>,
    exit_res: Result<()>,
) -> Result<T> {
    if let Err(e) = enter_res {
        if let Err(ex) = exit_res {
            bail!("Key Test enter failed ({e:#}) and exit cleanup also failed ({ex:#})");
        }
        return Err(e);
    }
    match (body_res, exit_res) {
        (Ok(v), Ok(())) => Ok(v),
        (Ok(_), Err(ex)) => bail!("Key Test exit (0x01 0x04) failed; device may remain in test mode 0x02: {ex:#}"),
        (Err(e), Ok(())) => Err(e),
        (Err(e), Err(ex)) => bail!("Key Test failed ({e:#}) and exit cleanup (0x01 0x04) also failed ({ex:#})"),
    }
}

pub fn build_3a_macro_step(
    macro_key: u8,
    trigger_method: u8,
    step_idx: u8,
    hold_ms: u16,
    gap_ms: u16,
    keys: &[u8],
    sn: u8,
) -> Result<Vec<u8>> {
    ensure!(
        keys.len() <= MAX_3A_STEP_KEYS,
        "0x3A single-frame macro step supports at most {MAX_3A_STEP_KEYS} keys (got {})",
        keys.len()
    );
    ensure!(step_idx < 80, "0x3A macro step index {step_idx} out of range (0..79)");
    let mut pkt = Vec::with_capacity(10 + keys.len());
    pkt.push((10 + keys.len()) as u8);
    pkt.push(0x3A);
    pkt.push(macro_key);
    pkt.push(trigger_method);
    pkt.push(step_idx);
    pkt.extend_from_slice(&hold_ms.to_be_bytes());
    pkt.extend_from_slice(&gap_ms.to_be_bytes());
    pkt.extend_from_slice(keys);
    pkt.push(sn);
    Ok(pkt)
}

const KR_6C11_BUDGET_BYTES: usize = 254;
const KR_6C11_STICK_SWAP_BYTES: usize = 5;
const KR_6C11_TEMP_M3_BYTES: usize = 6; // [M3, grp_cnt=1, type=0, cnt=2, L, R]
const KR_6C11_BUTTON_SLOT_COUNT: usize = 20;

fn remap_entry_6c11_bytes(entry: &RemapSlotEntry) -> usize {
    if entry.groups.is_empty() || entry.groups[0].1.is_empty() {
        2
    } else {
        2 + entry
            .groups
            .iter()
            .map(|(_, codes)| 2 + codes.len())
            .sum::<usize>()
    }
}

fn is_stick_group_key(src_kr: u8) -> bool {
    matches!(src_kr, 0xD0 | 0xE0 | 0xF0)
}

/// Verifies before any destructive KR5 write that the controller's firmware advertises lossless
/// macro export + atomic restore (`0x53/13`) — unconditionally, even when `m3_macro` appears None
/// because older firmware with a fixed 1024B buffer can silently omit M3 when M1/M2 are full —
/// and that the existing M3 remap (including the full 254B `0x6C/11` budget & stick group swaps)
/// and M3 macro can be restored without truncation.
pub fn check_kr5_m3_restorable(
    full_6c11_entries: &[RemapSlotEntry],
    single_6c12_m3: &RemapSlotEntry,
    m3_macro: Option<&KrMacroSlotSummary>,
    macro_total_pages: u8,
    fw_caps: u16,
) -> Result<()> {
    ensure!(
        (fw_caps & KR_CAPS_REQUIRED_FOR_MACRO_WRITE) == KR_CAPS_REQUIRED_FOR_MACRO_WRITE,
        "firmware does not advertise full 0x79/01 macro export & atomic 0x2E restore (0x53/13 caps=0x{fw_caps:04X}); cannot verify whether M3 has a hidden macro"
    );
    let btn_slots = full_6c11_entries
        .iter()
        .filter(|e| !is_stick_group_key(e.src_kr))
        .count();
    ensure!(
        btn_slots >= KR_6C11_BUTTON_SLOT_COUNT,
        "0x6C/11 remap dump only contains {btn_slots}/{KR_6C11_BUTTON_SLOT_COUNT} button slots (legacy table truncated at 254B ceiling); refusing destructive KR5 write"
    );
    let full_m3 = full_6c11_entries
        .iter()
        .find(|e| e.src_kr == KR_KEY_M3)
        .ok_or_else(|| anyhow!("M3 slot absent from 0x6C/11 full remap dump (possible truncation)"))?;
    ensure!(
        full_m3 == single_6c12_m3,
        "M3 0x6C/12 single-frame reply ({} groups) truncated relative to 0x6C/11 ({} groups)",
        single_6c12_m3.groups.len(),
        full_m3.groups.len()
    );
    for (gtype, codes) in &full_m3.groups {
        ensure!(
            *gtype == 0x00 || codes.is_empty(),
            "M3 remap contains non-gamepad group type 0x{gtype:02X} rejected by 0x6C/10 restore; refusing destructive KR5 write"
        );
    }
    let stick_swaps = full_6c11_entries
        .iter()
        .filter(|e| is_stick_group_key(e.src_kr))
        .count();
    let total_6c11_bytes: usize = full_6c11_entries.iter().map(remap_entry_6c11_bytes).sum();
    ensure!(
        total_6c11_bytes <= KR_6C11_BUDGET_BYTES,
        "0x6C/11 remap table uses {total_6c11_bytes}B > {KR_6C11_BUDGET_BYTES}B firmware budget; refusing destructive KR5 write"
    );
    ensure!(
        stick_swaps >= 3 || total_6c11_bytes + KR_6C11_STICK_SWAP_BYTES <= KR_6C11_BUDGET_BYTES,
        "0x6C/11 remap table uses {total_6c11_bytes}/{KR_6C11_BUDGET_BYTES}B with only {stick_swaps}/3 stick group swaps visible (a hidden 5B group swap may be truncated above the 254B restore budget); refusing destructive KR5 write"
    );
    let m3_bytes = remap_entry_6c11_bytes(full_m3);
    let temp_total = total_6c11_bytes.saturating_sub(m3_bytes) + KR_6C11_TEMP_M3_BYTES;
    ensure!(
        temp_total <= KR_6C11_BUDGET_BYTES,
        "temporary KR5 M3=L+R write would require {temp_total}B > {KR_6C11_BUDGET_BYTES}B budget; refusing destructive KR5 write"
    );
    let restore_remap_len = build_6c_10_set(0x00, full_m3, 0x00).len();
    ensure!(
        restore_remap_len <= 20,
        "M3 remap requires {restore_remap_len}B > 20B single 0x6C/10 frame"
    );
    ensure!(
        macro_total_pages <= 253,
        "0x79/01 macro dump reached {macro_total_pages}/255 pages (near protocol ceiling; possible tail truncation)"
    );
    if let Some(m) = m3_macro {
        ensure!(
            m.steps.len() <= 80,
            "M3 macro has {} steps > 80-step limit",
            m.steps.len()
        );
        for (idx, _, _, keys) in &m.steps {
            ensure!(*idx < 80, "M3 macro step index {idx} out of range");
            ensure!(
                keys.len() <= MAX_3A_STEP_KEYS,
                "M3 macro step {idx} has {} keys > {MAX_3A_STEP_KEYS}-key 0x3A single-frame limit",
                keys.len()
            );
        }
    }
    Ok(())
}

/// Validates post-`0x2E` M3 macro readback without EVER falling back to destructive `0x3A` step-0 wipes.
pub fn verify_kr5_macro_after_atomic_2e(
    expected: &KrMacroSlotSummary,
    actual: Option<&KrMacroSlotSummary>,
) -> Result<()> {
    match actual {
        Some(cur) if cur == expected => Ok(()),
        None => bail!(
            "atomic 0x2E re-enable did not reactivate original M3 macro ({} steps); refusing destructive 0x3A overwrite",
            expected.steps.len()
        ),
        Some(cur) => bail!(
            "M3 macro was modified concurrently during KR5 (expected {} steps / {}ms cycle, got {} steps / {}ms cycle); refusing destructive 0x3A overwrite",
            expected.steps.len(),
            expected.cycle_ms,
            cur.steps.len(),
            cur.cycle_ms
        ),
    }
}

pub fn build_80_01_macro_cycle(slot: u8, macro_key: u8, cycle_ms: u32, sn: u8) -> [u8; 10] {
    let cb = cycle_ms.to_be_bytes();
    [0x0A, 0x80, 0x01, slot, macro_key, cb[0], cb[1], cb[2], cb[3], sn]
}

/// Canonical 40-bit `0x07` bit position -> Mobapad App 1-byte `kr` key code table.
pub const KR_07_BIT_TABLE: &[(u8, u8, &str)] = &[
    (0, 0xA0, "A"),
    (1, 0xA1, "B"),
    (2, 0xA2, "X"),
    (3, 0xA3, "Y"),
    (6, 0xD1, "LEFT"),
    (7, 0xD2, "RIGHT"),
    (8, 0xD3, "UP"),
    (9, 0xD4, "DOWN"),
    (11, 0xAB, "PLUS"),
    (12, 0xA4, "L"),
    (13, 0xA5, "ZL"),
    (14, 0xA6, "L3"),
    (15, 0xA7, "R"),
    (16, 0xA8, "ZR"),
    (17, 0xA9, "R3"),
    (20, 0xAA, "MINUS"),
    (21, 0xAC, "CAPTURE"),
    (22, 0xAE, "CFG/T"),
    (23, 0xAD, "HOME"),
    (24, 0x01, "GL(M1)"),
    (25, 0x02, "GR(M2)"),
    (26, 0x03, "M(M3)"),
];

pub fn kr_key_name(code: u8) -> &'static str {
    for &(_, k, name) in KR_07_BIT_TABLE {
        if k == code {
            return name;
        }
    }
    "UNKNOWN"
}

pub fn parse_07_test_pkt(pkt: &[u8]) -> Result<KrTestModeKeyEvent> {
    ensure!(
        pkt.len() >= 17 && pkt[0] == 0x11 && pkt[1] == 0x07,
        "unexpected 0x07 key-test packet: {:02X?}",
        pkt
    );
    let mask40: u64 = (pkt[6] as u64)
        | ((pkt[7] as u64) << 8)
        | ((pkt[8] as u64) << 16)
        | ((pkt[9] as u64) << 24)
        | ((pkt[12] as u64) << 32);
    let mut keys = Vec::new();
    let mut known_mask = 0u64;
    for &(bit, code, _) in KR_07_BIT_TABLE {
        let bit_m = 1u64 << bit;
        known_mask |= bit_m;
        if (mask40 & bit_m) != 0 {
            keys.push(code);
        }
    }
    ensure!(
        (mask40 & !known_mask) == 0,
        "0x07 packet contains unexpected unmapped bits: 0x{:010X}",
        mask40 & !known_mask
    );
    Ok(KrTestModeKeyEvent {
        lx: pkt[2],
        ly: pkt[3],
        rx: pkt[4],
        ry: pkt[5],
        l2: pkt[10],
        r2: pkt[11],
        raw_mask40: mask40,
        keys,
    })
}

pub fn parse_79_01_macros(payload: &[u8]) -> Result<Vec<KrMacroSlotSummary>> {
    if payload.len() <= 7 {
        return Ok(Vec::new());
    }
    let mut pos = 0usize;
    let mut out = Vec::new();
    while pos < payload.len() {
        ensure!(
            pos + 7 <= payload.len(),
            "truncated 0x79/01 macro slot header at offset {pos}"
        );
        let macro_key = payload[pos];
        let trigger_method = payload[pos + 1];
        let cycle_ms = u32::from_be_bytes([
            payload[pos + 2],
            payload[pos + 3],
            payload[pos + 4],
            payload[pos + 5],
        ]);
        let step_cnt = payload[pos + 6] as usize;
        pos += 7;
        let mut steps = Vec::with_capacity(step_cnt);
        for _ in 0..step_cnt {
            ensure!(
                pos + 6 <= payload.len(),
                "truncated 0x79/01 macro step header at offset {pos}"
            );
            let idx = payload[pos];
            let hold_ms = u16::from_be_bytes([payload[pos + 1], payload[pos + 2]]);
            let gap_ms = u16::from_be_bytes([payload[pos + 3], payload[pos + 4]]);
            let kcnt = payload[pos + 5] as usize;
            pos += 6;
            ensure!(
                pos + kcnt <= payload.len(),
                "truncated 0x79/01 macro step keys at offset {pos}"
            );
            let keys = payload[pos..pos + kcnt].to_vec();
            pos += kcnt;
            steps.push((idx, hold_ms, gap_ms, keys));
        }
        out.push(KrMacroSlotSummary {
            macro_key,
            trigger_method,
            cycle_ms,
            steps,
        });
    }
    Ok(out)
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KrVersionInfo {
    pub project: [u8; 3],
    pub fw_major: u8,
    pub fw_minor: u8,
    pub hw_id: [u8; 3],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct KrStatusInfo {
    pub battery_pct: u8,
    pub mac_be: [u8; 6],
}

impl KrStatusInfo {
    pub fn mac_string(&self) -> String {
        format!(
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            self.mac_be[0],
            self.mac_be[1],
            self.mac_be[2],
            self.mac_be[3],
            self.mac_be[4],
            self.mac_be[5]
        )
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RemapSlotEntry {
    pub src_kr: u8,
    pub groups: Vec<(u8, Vec<u8>)>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Profile7708Summary {
    pub total_len: usize,
    pub vib_left_pct: u8,
    pub vib_right_pct: u8,
    pub motion_sw_6axis: u8,
    pub motion_map_model: u8,
}

/// Reassembles `kr_send_paged_sub_ex` packets:
/// `[len, cmd, sub, total_pages, page_idx(1..=total), data..., trail]`
#[derive(Debug, Default)]
pub struct KrPagedSubReassembler {
    expected_cmd: u8,
    expected_sub: u8,
    total_pages: Option<u8>,
    pages: BTreeMap<u8, Vec<u8>>,
}

impl KrPagedSubReassembler {
    pub fn new(cmd: u8, sub: u8) -> Self {
        Self {
            expected_cmd: cmd,
            expected_sub: sub,
            total_pages: None,
            pages: BTreeMap::new(),
        }
    }

    pub fn total_pages(&self) -> Option<u8> {
        self.total_pages
    }

    /// Feeds one `kr` reply packet; returns `Some(reassembled_payload)` once all pages arrive.
    pub fn feed(&mut self, pkt: &[u8]) -> Result<Option<Vec<u8>>> {
        if pkt.len() < 6 || pkt[1] != self.expected_cmd || pkt[2] != self.expected_sub {
            return Ok(None);
        }
        let plen = pkt[0] as usize;
        ensure!(
            plen >= 6 && plen <= pkt.len(),
            "malformed paged packet len={plen} actual={}",
            pkt.len()
        );
        let total = pkt[3];
        let idx = pkt[4];
        ensure!(
            total >= 1 && idx >= 1 && idx <= total,
            "invalid paged index {idx}/{total}"
        );
        if let Some(prev) = self.total_pages {
            ensure!(
                prev == total,
                "total_pages changed mid-stream ({prev} -> {total})"
            );
        } else {
            self.total_pages = Some(total);
        }
        let data = pkt[5..plen - 1].to_vec();
        self.pages.insert(idx, data);
        if self.pages.len() == total as usize {
            let mut out = Vec::new();
            for p in 1..=total {
                let chunk = self
                    .pages
                    .get(&p)
                    .ok_or_else(|| anyhow!("missing page {p}/{total}"))?;
                out.extend_from_slice(chunk);
            }
            return Ok(Some(out));
        }
        Ok(None)
    }
}

/// Reassembles `kr_send_paged_slot13` packets (`0x6C/11`):
/// `[len, cmd, sub, slot, total_pages, page_idx(1..=total), data..., 0x00]`
#[derive(Debug, Default)]
pub struct KrPagedSlot13Reassembler {
    expected_cmd: u8,
    expected_sub: u8,
    total_pages: Option<u8>,
    pages: BTreeMap<u8, Vec<u8>>,
}

impl KrPagedSlot13Reassembler {
    pub fn new(cmd: u8, sub: u8) -> Self {
        Self {
            expected_cmd: cmd,
            expected_sub: sub,
            total_pages: None,
            pages: BTreeMap::new(),
        }
    }

    pub fn feed(&mut self, pkt: &[u8]) -> Result<Option<Vec<u8>>> {
        if pkt.len() < 7 || pkt[1] != self.expected_cmd || pkt[2] != self.expected_sub {
            return Ok(None);
        }
        let plen = pkt[0] as usize;
        ensure!(
            plen >= 7 && plen <= pkt.len(),
            "malformed slot13 packet len={plen} actual={}",
            pkt.len()
        );
        let total = pkt[4];
        let idx = pkt[5];
        ensure!(
            total >= 1 && idx >= 1 && idx <= total,
            "invalid slot13 index {idx}/{total}"
        );
        if let Some(prev) = self.total_pages {
            ensure!(prev == total, "total_pages mismatch ({prev} vs {total})");
        } else {
            self.total_pages = Some(total);
        }
        let data = pkt[6..plen - 1].to_vec();
        self.pages.insert(idx, data);
        if self.pages.len() == total as usize {
            let mut out = Vec::new();
            for p in 1..=total {
                let chunk = self
                    .pages
                    .get(&p)
                    .ok_or_else(|| anyhow!("missing slot13 page {p}/{total}"))?;
                out.extend_from_slice(chunk);
            }
            return Ok(Some(out));
        }
        Ok(None)
    }
}

pub fn parse_84_01_version(pkt: &[u8]) -> Result<KrVersionInfo> {
    ensure!(
        pkt.len() >= 18 && pkt[0] == 0x12 && pkt[1] == 0x84 && pkt[2] == 0x01,
        "unexpected 0x84/01 reply: {:02X?}",
        pkt
    );
    Ok(KrVersionInfo {
        project: [pkt[4], pkt[5], pkt[6]],
        fw_major: pkt[11],
        fw_minor: pkt[13],
        hw_id: [pkt[14], pkt[15], pkt[16]],
    })
}

pub fn parse_76_status(pkt: &[u8]) -> Result<KrStatusInfo> {
    ensure!(
        pkt.len() >= 17 && pkt[0] == 0x11 && pkt[1] == 0x76,
        "unexpected 0x76 reply: {:02X?}",
        pkt
    );
    let mut mac_be = [0u8; 6];
    mac_be.copy_from_slice(&pkt[5..11]);
    Ok(KrStatusInfo {
        battery_pct: pkt[2],
        mac_be,
    })
}

pub fn parse_77_08_profile(payload: &[u8]) -> Result<Profile7708Summary> {
    ensure!(
        payload.len() == 142,
        "expected 142B 0x77/08 profile dump, got {}B",
        payload.len()
    );
    ensure!(
        payload[115] == 0x02,
        "0x77/08 vibration marker [115] expected 0x02, got 0x{:02X}",
        payload[115]
    );
    ensure!(
        payload[118] == 0x17,
        "0x77/08 motion marker [118] expected 0x17, got 0x{:02X}",
        payload[118]
    );
    Ok(Profile7708Summary {
        total_len: payload.len(),
        vib_left_pct: payload[116],
        vib_right_pct: payload[117],
        motion_sw_6axis: payload[119],
        motion_map_model: payload[126],
    })
}

pub fn parse_6c_11_entries(payload: &[u8]) -> Result<Vec<RemapSlotEntry>> {
    ensure!(
        !payload.is_empty(),
        "empty 0x6C/11 remap payload"
    );
    let declared = payload[0] as usize;
    ensure!(
        1 + declared <= payload.len(),
        "0x6C/11 declared len {declared} exceeds payload {}",
        payload.len()
    );
    let end = 1 + declared;
    let mut pos = 1usize;
    let mut entries = Vec::new();
    while pos < end {
        ensure!(pos + 2 <= end, "truncated 0x6C/11 entry header at offset {pos}");
        let src_kr = payload[pos];
        let grp_cnt = payload[pos + 1];
        pos += 2;
        let mut groups = Vec::with_capacity(grp_cnt as usize);
        for _ in 0..grp_cnt {
            ensure!(pos + 2 <= end, "truncated 0x6C/11 group header at offset {pos}");
            let gtype = payload[pos];
            let kcnt = payload[pos + 1] as usize;
            pos += 2;
            ensure!(pos + kcnt <= end, "truncated 0x6C/11 key list at offset {pos}");
            let codes = payload[pos..pos + kcnt].to_vec();
            pos += kcnt;
            groups.push((gtype, codes));
        }
        entries.push(RemapSlotEntry { src_kr, groups });
    }
    Ok(entries)
}

pub fn parse_6c_12_single(pkt: &[u8], expected_src: u8) -> Result<RemapSlotEntry> {
    ensure!(
        pkt.len() >= 7 && pkt[1] == 0x6C && pkt[2] == 0x12 && pkt[4] == expected_src,
        "unexpected 0x6C/12 reply: {:02X?}",
        pkt
    );
    let plen = pkt[0] as usize;
    ensure!(plen <= pkt.len() && plen >= 7, "invalid 0x6C/12 length {plen}");
    let grp_cnt = pkt[5];
    let end = plen - 1; // exclude trailing SN
    let mut pos = 6usize;
    let mut groups = Vec::with_capacity(grp_cnt as usize);
    for _ in 0..grp_cnt {
        ensure!(pos + 2 <= end, "truncated 0x6C/12 group");
        let gtype = pkt[pos];
        let kcnt = pkt[pos + 1] as usize;
        pos += 2;
        ensure!(pos + kcnt <= end, "truncated 0x6C/12 codes");
        groups.push((gtype, pkt[pos..pos + kcnt].to_vec()));
        pos += kcnt;
    }
    Ok(RemapSlotEntry {
        src_kr: expected_src,
        groups,
    })
}

pub fn build_6c_10_set(slot: u8, entry: &RemapSlotEntry, sn: u8) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(16);
    pkt.push(0); // length placeholder
    pkt.push(0x6C);
    pkt.push(0x10);
    pkt.push(slot);
    pkt.push(entry.src_kr);
    pkt.push(entry.groups.len() as u8);
    for (gtype, codes) in &entry.groups {
        pkt.push(*gtype);
        pkt.push(codes.len() as u8);
        pkt.extend_from_slice(codes);
    }
    pkt.push(sn);
    pkt[0] = pkt.len() as u8;
    pkt
}

#[cfg(feature = "desktop")]
type BleNotifStream =
    Pin<Box<dyn futures::Stream<Item = btleplug::api::ValueNotification> + Send>>;

enum KrLink {
    Usb {
        dev: HidDevice,
    },
    #[cfg(feature = "desktop")]
    Ble {
        peripheral: Peripheral,
        tx_char: Characteristic,
        rx_stream: BleNotifStream,
    },
}

struct KrClient {
    link: KrLink,
    transport_label: String,
    sn: u8,
}

/// Strict BLE peripheral matcher: when `--ble-name` is non-empty, requires the device's
/// advertised local name to match the filter (never hijacked by another controller broadcasting FF00).
pub fn ble_peripheral_matches_filter(
    local_name: Option<&str>,
    has_ff00: bool,
    name_filter: &str,
) -> bool {
    let needle = name_filter.trim().to_ascii_lowercase();
    if !needle.is_empty() {
        local_name
            .map(|n| n.to_ascii_lowercase().contains(&needle))
            .unwrap_or(false)
    } else {
        let is_mobapad = local_name
            .map(|n| n.to_ascii_lowercase().contains("mobapad"))
            .unwrap_or(false);
        is_mobapad || has_ff00
    }
}

/// Selects a single unambiguous BLE candidate index from discovered `(local_name, has_ff00)` entries.
pub fn select_ble_candidate(
    candidates: &[(Option<&str>, bool)],
    name_filter: &str,
) -> Result<Option<usize>> {
    let needle = name_filter.trim().to_ascii_lowercase();
    let matches: Vec<usize> = candidates
        .iter()
        .enumerate()
        .filter(|(_, (name, has_ff00))| ble_peripheral_matches_filter(*name, *has_ff00, name_filter))
        .map(|(i, _)| i)
        .collect();
    if matches.is_empty() {
        return Ok(None);
    }
    if matches.len() == 1 {
        return Ok(Some(matches[0]));
    }
    if !needle.is_empty() {
        let exact: Vec<usize> = matches
            .iter()
            .copied()
            .filter(|&i| {
                candidates[i]
                    .0
                    .map(|n| n.to_ascii_lowercase() == needle)
                    .unwrap_or(false)
            })
            .collect();
        if exact.len() == 1 {
            return Ok(Some(exact[0]));
        }
    }
    let names: Vec<String> = matches
        .iter()
        .map(|&i| candidates[i].0.unwrap_or("<unnamed>").to_string())
        .collect();
    bail!(
        "ambiguous BLE match for filter {:?}: {} devices found ({}); pass an exact --ble-name or power off extra controllers",
        name_filter,
        matches.len(),
        names.join(", ")
    );
}

/// Validates a `0x07` Key Test idle frame: all 4 stick axes centered (`0x80 +/- 12`) AND zero stuck keys.
pub fn validate_07_idle_event(ev: &KrTestModeKeyEvent) -> Result<()> {
    ensure!(
        ev.lx.abs_diff(0x80) <= 12
            && ev.ly.abs_diff(0x80) <= 12
            && ev.rx.abs_diff(0x80) <= 12
            && ev.ry.abs_diff(0x80) <= 12,
        "0x07 idle stick center out of range: ({},{},{},{})",
        ev.lx,
        ev.ly,
        ev.rx,
        ev.ry
    );
    ensure!(
        ev.keys.is_empty(),
        "0x07 idle check detected stuck key(s): {:?}",
        ev.keys.iter().map(|&k| kr_key_name(k)).collect::<Vec<_>>()
    );
    Ok(())
}

impl KrClient {
    async fn connect(opts: &KrOptions) -> Result<Self> {
        match opts.transport {
            KrTransportPref::Usb => Self::connect_usb(),
            KrTransportPref::Ble => Self::connect_ble(&opts.ble_name, opts.ble_scan_secs).await,
            KrTransportPref::Auto => {
                if let Ok(usb) = Self::connect_usb() {
                    Ok(usb)
                } else {
                    Self::connect_ble(&opts.ble_name, opts.ble_scan_secs).await
                }
            }
        }
    }

    fn connect_usb() -> Result<Self> {
        let api = HidApi::new().context("initializing hidapi for USB kr tunnel")?;
        let info = api
            .device_list()
            .find(|d| {
                d.vendor_id() == SWITCH_PRO_VID
                    && d.product_id() == SWITCH_PRO_PID
                    && !matches!(d.bus_type(), BusType::Bluetooth)
            })
            .ok_or_else(|| {
                anyhow!("No wired Switch Pro (057E:2009) USB HID device found for kr 0x05/0x04 tunnel")
            })?;
        let dev = api.open_path(info.path()).with_context(|| {
            format!(
                "opening Switch Pro USB HID {:?} for kr tunnel (on Linux, install tools/chitu-regress/99-chitu-pro2.rules for non-root hidraw access)",
                info.path()
            )
        })?;
        Ok(Self {
            link: KrLink::Usb { dev },
            transport_label: "USB HID Tunnel (057E:2009 0x05/0x04)".to_string(),
            sn: 1,
        })
    }

    #[cfg(feature = "desktop")]
    async fn connect_ble(name_filter: &str, scan_secs: u64) -> Result<Self> {
        let manager = Manager::new()
            .await
            .context("initializing btleplug BLE manager")?;
        let adapters = manager
            .adapters()
            .await
            .context("enumerating Bluetooth adapters")?;
        let adapter = adapters
            .into_iter()
            .next()
            .ok_or_else(|| anyhow!("No Bluetooth LE adapter available on this host"))?;

        adapter
            .start_scan(ScanFilter::default())
            .await
            .context("starting BLE scan")?;

        let deadline = Instant::now() + Duration::from_secs(scan_secs.max(3));
        let mut found: Option<Peripheral> = None;
        // Brief initial scan settle so multiple co-located controllers can all advertise before selection
        tokio::time::sleep(Duration::from_millis(600)).await;

        while Instant::now() < deadline {
            let peripherals = adapter.peripherals().await?;
            let mut meta: Vec<(Peripheral, Option<String>, bool)> = Vec::new();
            for p in peripherals {
                if let Ok(Some(props)) = p.properties().await {
                    let svc_match = props.services.contains(&KR_SVC_UUID);
                    meta.push((p, props.local_name, svc_match));
                }
            }
            let view: Vec<(Option<&str>, bool)> = meta
                .iter()
                .map(|(_, n, s)| (n.as_deref(), *s))
                .collect();
            if let Some(idx) = select_ble_candidate(&view, name_filter)? {
                found = Some(meta.swap_remove(idx).0);
                break;
            }
            tokio::time::sleep(Duration::from_millis(250)).await;
        }
        let _ = adapter.stop_scan().await;

        let peripheral = found.ok_or_else(|| {
            #[cfg(target_os = "macos")]
            {
                anyhow!(
                    "BLE peripheral matching `{name_filter}` (service 0xFF00) not found within {scan_secs}s \
                     (on macOS, ensure your Terminal/app is granted Privacy & Security -> Bluetooth permission)"
                )
            }
            #[cfg(not(target_os = "macos"))]
            {
                anyhow!(
                    "BLE peripheral matching `{name_filter}` (service 0xFF00) not found within {scan_secs}s"
                )
            }
        })?;

        peripheral
            .connect()
            .await
            .context("connecting to Mobapad BLE GATT peripheral")?;
        peripheral
            .discover_services()
            .await
            .context("discovering BLE GATT services")?;

        let chars = peripheral.characteristics();
        let tx_char = chars
            .iter()
            .find(|c| c.uuid == KR_TX_FF01_UUID)
            .cloned()
            .ok_or_else(|| anyhow!("BLE GATT characteristic 0xFF01 not found"))?;
        let rx_char = chars
            .iter()
            .find(|c| c.uuid == KR_RX_FF02_UUID)
            .cloned()
            .ok_or_else(|| anyhow!("BLE GATT characteristic 0xFF02 not found"))?;

        peripheral
            .subscribe(&rx_char)
            .await
            .context("subscribing to 0xFF02 notifications")?;
        let rx_stream = peripheral
            .notifications()
            .await
            .context("opening 0xFF02 notification stream")?;

        let label = format!("BLE GATT ({name_filter} 0xFF00/FF01/FF02)");
        Ok(Self {
            link: KrLink::Ble {
                peripheral,
                tx_char,
                rx_stream,
            },
            transport_label: label,
            sn: 1,
        })
    }

    #[cfg(not(feature = "desktop"))]
    async fn connect_ble(_name_filter: &str, _scan_secs: u64) -> Result<Self> {
        bail!(
            "BLE GATT transport (BlueZ D-Bus) is not available in the standalone Android-root CLI build; \
             use `--transport usb` (wired Switch Pro 057E:2009 HID 0x05/0x04 tunnel) or the Mobapad Android App."
        );
    }

    fn next_sn(&mut self) -> u8 {
        let s = self.sn;
        self.sn = self.sn.wrapping_add(1);
        if self.sn == 0 {
            self.sn = 1;
        }
        s
    }

    async fn send_raw(&mut self, kr_pkt: &[u8]) -> Result<()> {
        ensure!(
            kr_pkt.len() >= 3 && kr_pkt.len() <= 20,
            "kr packet length {} outside [3..20]",
            kr_pkt.len()
        );
        match &mut self.link {
            KrLink::Usb { dev } => {
                let mut rep = [0u8; 64];
                rep[0] = 0x05;
                rep[1..1 + kr_pkt.len()].copy_from_slice(kr_pkt);
                dev.write(&rep).context("writing USB HID 0x05 kr command")?;
                Ok(())
            }
            #[cfg(feature = "desktop")]
            KrLink::Ble {
                peripheral,
                tx_char,
                ..
            } => {
                peripheral
                    .write(tx_char, kr_pkt, WriteType::WithoutResponse)
                    .await
                    .context("writing BLE 0xFF01 kr command")?;
                Ok(())
            }
        }
    }

    async fn recv_one(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>> {
        match &mut self.link {
            KrLink::Usb { dev } => {
                let deadline = Instant::now() + timeout;
                let mut buf = [0u8; 64];
                while Instant::now() < deadline {
                    let n = dev.read_timeout(&mut buf, 30)?;
                    if n >= 4 && buf[0] == 0x04 {
                        let rlen = buf[1] as usize;
                        if rlen >= 3 && rlen <= 20 && 1 + rlen <= n {
                            return Ok(Some(buf[1..1 + rlen].to_vec()));
                        }
                    }
                }
                Ok(None)
            }
            #[cfg(feature = "desktop")]
            KrLink::Ble { rx_stream, .. } => {
                let deadline = Instant::now() + timeout;
                while Instant::now() < deadline {
                    let rem = deadline.saturating_duration_since(Instant::now());
                    match tokio::time::timeout(rem, rx_stream.next()).await {
                        Ok(Some(notif)) => {
                            if notif.uuid == KR_RX_FF02_UUID && notif.value.len() >= 3 {
                                return Ok(Some(notif.value));
                            }
                        }
                        Ok(None) => bail!("BLE notification stream closed unexpectedly"),
                        Err(_) => return Ok(None),
                    }
                }
                Ok(None)
            }
        }
    }

    /// Sends a single kr request and waits for the first matching reply (`pkt[1]==expect_cmd`
    /// and optional `pkt[2]==expect_sub`).
    async fn transact(
        &mut self,
        kr_pkt: &[u8],
        expect_cmd: u8,
        expect_sub: Option<u8>,
        timeout: Duration,
    ) -> Result<Vec<u8>> {
        self.send_raw(kr_pkt).await?;
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            if let Some(pkt) = self.recv_one(rem).await? {
                if pkt.len() >= 3
                    && pkt[1] == expect_cmd
                    && expect_sub.map(|s| pkt[2] == s).unwrap_or(true)
                {
                    return Ok(pkt);
                }
            }
        }
        bail!(
            "timed out waiting for kr reply cmd=0x{expect_cmd:02X} sub={expect_sub:02X?}"
        );
    }

    async fn disconnect(self) {
        #[cfg(feature = "desktop")]
        if let KrLink::Ble { peripheral, .. } = self.link {
            let _ = peripheral.disconnect().await;
        }
        #[cfg(not(feature = "desktop"))]
        {
            let _ = self.link;
        }
    }
}

pub async fn run_kr_suite(opts: &KrOptions) -> Result<SuiteReport> {
    let mut client = KrClient::connect(opts).await?;
    let transport_label = client.transport_label.clone();
    let mut rpt = SuiteReport::new("kr", &transport_label);

    rpt.record_pass(
        "KR1",
        "Mobapad kr Transport Connect",
        format!("Connected via {transport_label}"),
        0,
    );

    // KR2: 0x84/01 version + 0x76 status/MAC
    let t0 = Instant::now();
    let kr2_res: Result<String> = async {
        let sn1 = client.next_sn();
        let r_ver = client
            .transact(&[0x05, 0x84, 0x01, 0x03, sn1], 0x84, Some(0x01), Duration::from_millis(1200))
            .await?;
        let ver = parse_84_01_version(&r_ver)?;
        ensure!(
            ver.project == [0x56, 0x21, 0x15],
            "unexpected project bytes {:02X?}",
            ver.project
        );
        ensure!(
            ver.hw_id == [0x01, 0x13, 0xA0],
            "unexpected HW ID {:02X?}",
            ver.hw_id
        );

        let sn2 = client.next_sn();
        let r_st = client
            .transact(&[0x04, 0x76, 0x00, sn2], 0x76, None, Duration::from_millis(1200))
            .await?;
        let st = parse_76_status(&r_st)?;
        ensure!(st.battery_pct <= 100, "invalid battery_pct {}", st.battery_pct);
        Ok(format!(
            "CFW v{}.{:02X} proj=562115 hw=0113A0 bat={}% MAC={}",
            ver.fw_major,
            ver.fw_minor,
            st.battery_pct,
            st.mac_string()
        ))
    }
    .await;
    record_async_check(&mut rpt, "KR2", "Version (0x84/01) & Status/MAC (0x76)", t0, kr2_res);

    // KR3: 0x77/08 11-chunk 142B full profile dump
    let t0 = Instant::now();
    let kr3_res: Result<String> = async {
        let sn = client.next_sn();
        client.send_raw(&[0x05, 0x77, 0x08, 0x03, sn]).await?;
        let mut reasm = KrPagedSubReassembler::new(0x77, 0x08);
        let deadline = Instant::now() + Duration::from_millis(2500);
        let mut payload = None;
        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            if let Some(pkt) = client.recv_one(rem).await? {
                if let Some(full) = reasm.feed(&pkt)? {
                    payload = Some(full);
                    break;
                }
            }
        }
        let full = payload.ok_or_else(|| anyhow!("incomplete 0x77/08 multi-chunk dump"))?;
        let summary = parse_77_08_profile(&full)?;
        Ok(format!(
            "142B/11-chunk OK: vib=({}%,{}%), motion_6axis={}, map_model={}",
            summary.vib_left_pct,
            summary.vib_right_pct,
            summary.motion_sw_6axis,
            summary.motion_map_model
        ))
    }
    .await;
    record_async_check(&mut rpt, "KR3", "Full Profile Dump (0x77/08 142B)", t0, kr3_res);

    // KR4: 0x6C/11 8-page 20-key remap dump
    let t0 = Instant::now();
    let mut kr4_entries: Option<Vec<RemapSlotEntry>> = None;
    let kr4_res: Result<String> = async {
        let sn = client.next_sn();
        client.send_raw(&[0x05, 0x6C, 0x11, 0x03, sn]).await?;
        let mut reasm = KrPagedSlot13Reassembler::new(0x6C, 0x11);
        let deadline = Instant::now() + Duration::from_millis(2500);
        let mut payload = None;
        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            if let Some(pkt) = client.recv_one(rem).await? {
                if let Some(full) = reasm.feed(&pkt)? {
                    payload = Some(full);
                    break;
                }
            }
        }
        let full = payload.ok_or_else(|| anyhow!("incomplete 0x6C/11 8-page remap dump"))?;
        let entries = parse_6c_11_entries(&full)?;
        ensure!(
            entries.len() >= 20,
            "expected >= 20 remap slots in 0x6C/11, got {}",
            entries.len()
        );
        let count = entries.len();
        kr4_entries = Some(entries);
        Ok(format!(
            "{}B reassembled, {count} remap slots parsed cleanly",
            full.len(),
        ))
    }
    .await;
    record_async_check(&mut rpt, "KR4", "20-Key Remap Table Dump (0x6C/11)", t0, kr4_res);

    if opts.read_only {
        rpt.record_skip("KR5", "M3 Multi-Key Remap Write+Restore", "--read-only set");
        rpt.record_skip("KR6", "Stick Deadzone Write+Restore", "--read-only set");
        rpt.record_skip("KR7", "Sleep Timer Write+Restore", "--read-only set");
    } else {
        // KR5: M3 (0x03) remap write + readback + GUARANTEED restore (with lossless preflight gate!)
        let t0 = Instant::now();
        enum Kr5Outcome {
            Passed(String),
            Skipped(String),
        }
        let kr5_res: Result<Kr5Outcome> = async {
            let Some(ref full_entries) = kr4_entries else {
                return Ok(Kr5Outcome::Skipped(
                    "skipped destructive M3 write because KR4 0x6C/11 backup table was unavailable"
                        .to_string(),
                ));
            };
            // 5a. Query firmware lossless capability bits (`0x53/13`), original M3 remap (`0x6C/12`),
            //     AND active M3 macro (`0x79/01`) before issuing any write command.
            let fw_caps = query_53_13_caps(&mut client).await;
            let sn0 = client.next_sn();
            let orig_raw = client
                .transact(&[0x06, 0x6C, 0x12, 0x00, KR_KEY_M3, sn0], 0x6C, Some(0x12), Duration::from_millis(1200))
                .await?;
            let orig = parse_6c_12_single(&orig_raw, KR_KEY_M3)?;
            let (orig_macros, orig_macro_pages) = query_79_01_macros(&mut client).await?;
            let orig_m3_macro = orig_macros
                .into_iter()
                .find(|m| m.macro_key == KR_KEY_M3);

            // 5b. Refuse to overwrite if firmware/config cannot be losslessly & atomically restored!
            if let Err(reason) = check_kr5_m3_restorable(
                full_entries,
                &orig,
                orig_m3_macro.as_ref(),
                orig_macro_pages,
                fw_caps,
            ) {
                return Ok(Kr5Outcome::Skipped(format!(
                    "protected existing M3 config (no write issued): {reason}"
                )));
            }

            let test_entry = RemapSlotEntry {
                src_kr: KR_KEY_M3,
                groups: vec![(0x00, vec![0xA4, 0xA7])], // L + R combo on M3
            };
            let sn1 = client.next_sn();
            let set_pkt = build_6c_10_set(0x00, &test_entry, sn1);
            let write_res: Result<()> = async {
                let ack = client
                    .transact(&set_pkt, 0x6C, Some(0x10), Duration::from_millis(1200))
                    .await?;
                ensure!(
                    ack.len() >= 5 && ack[4] == 0x00,
                    "M3 0x6C/10 test write rejected with status 0x{:02X}",
                    ack.get(4).copied().unwrap_or(0xFF)
                );
                let sn2 = client.next_sn();
                let rb_raw = client
                    .transact(&[0x06, 0x6C, 0x12, 0x00, KR_KEY_M3, sn2], 0x6C, Some(0x12), Duration::from_millis(1200))
                    .await?;
                let rb = parse_6c_12_single(&rb_raw, KR_KEY_M3)?;
                ensure!(
                    rb == test_entry,
                    "M3 remap readback mismatch: got {:?}, expected {:?}",
                    rb,
                    test_entry
                );
                Ok(())
            }
            .await;

            // ALWAYS restore original M3 remap AND original M3 macro even if verification above failed!
            let remap_restore_res: Result<()> = async {
                let rack = transact_retry(
                    &mut client,
                    3,
                    |sn| build_6c_10_set(0x00, &orig, sn),
                    0x6C,
                    Some(0x10),
                )
                .await?;
                ensure!(
                    rack.len() >= 5 && rack[4] == 0x00,
                    "M3 0x6C/10 restore rejected with status 0x{:02X}",
                    rack.get(4).copied().unwrap_or(0xFF)
                );
                let vr_raw = transact_retry(
                    &mut client,
                    3,
                    |sn| vec![0x06, 0x6C, 0x12, 0x00, KR_KEY_M3, sn],
                    0x6C,
                    Some(0x12),
                )
                .await?;
                let vr = parse_6c_12_single(&vr_raw, KR_KEY_M3)?;
                ensure!(vr == orig, "failed to restore original M3 remap");
                Ok(())
            }
            .await;

            let macro_restore_res: Result<()> = if let Some(ref m) = orig_m3_macro {
                async {
                    // Use ONLY atomic single-packet `0x2E` re-enable (touches enabled flag only;
                    // NEVER clears steps[0..79] like `0x3A` step 0 does!) with 3x idempotent retry.
                    let ack2e = transact_retry(
                        &mut client,
                        3,
                        |sn| build_2e_macro_trigger(KR_KEY_M3, m.trigger_method, sn).to_vec(),
                        0x2E,
                        None,
                    )
                    .await?;
                    ensure!(
                        ack2e.len() >= 3 && ack2e[2] == 0x00,
                        "M3 0x2E atomic restore rejected with status 0x{:02X}",
                        ack2e.get(2).copied().unwrap_or(0xFF)
                    );
                    let mut last_read_err = anyhow!("0x79/01 readback did not run");
                    let mut after_atomic_opt = None;
                    for _ in 0..2 {
                        match query_79_01_macros(&mut client).await {
                            Ok((v, _)) => {
                                after_atomic_opt = Some(v);
                                break;
                            }
                            Err(e) => last_read_err = e,
                        }
                    }
                    let after_atomic = after_atomic_opt.ok_or(last_read_err)?;
                    verify_kr5_macro_after_atomic_2e(
                        m,
                        after_atomic.iter().find(|x| x.macro_key == KR_KEY_M3),
                    )
                }
                .await
            } else {
                Ok(())
            };

            let restore_res: Result<()> = match (remap_restore_res, macro_restore_res) {
                (Ok(()), Ok(())) => Ok(()),
                (Err(e), Ok(())) => Err(e),
                (Ok(()), Err(e)) => Err(e),
                (Err(e1), Err(e2)) => Err(anyhow!("remap restore failed ({e1:#}) AND macro restore failed ({e2:#})")),
            };

            match (write_res, restore_res) {
                (Ok(()), Ok(())) => {}
                (Ok(()), Err(re)) => return Err(re),
                (Err(we), Ok(())) => return Err(we),
                (Err(we), Err(re)) => {
                    return Err(anyhow!("M3 test write failed ({we:#}) AND restore failed ({re:#})"));
                }
            }
            Ok(Kr5Outcome::Passed(format!(
                "M3 write [0xA4,0xA7] -> readback OK -> restored original ({} remap grp, {} macro steps)",
                orig.groups.len(),
                orig_m3_macro.as_ref().map(|m| m.steps.len()).unwrap_or(0)
            )))
        }
        .await;
        match kr5_res {
            Ok(Kr5Outcome::Passed(detail)) => rpt.record_pass(
                "KR5",
                "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                detail,
                t0.elapsed().as_millis() as u64,
            ),
            Ok(Kr5Outcome::Skipped(detail)) => rpt.record_skip(
                "KR5",
                "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                detail,
            ),
            Err(err) => rpt.record_fail(
                "KR5",
                "M3 Multi-Key Remap Write+Restore (0x6C/10,12)",
                format!("{err:#}"),
                t0.elapsed().as_millis() as u64,
            ),
        }

        // KR6: Stick deadzone 0x3F/1D -> 0x3F/1E write + readback + GUARANTEED restore
        let t0 = Instant::now();
        let kr6_res: Result<String> = async {
            let sn0 = client.next_sn();
            let orig_raw = client
                .transact(&[0x05, 0x3F, 0x1E, 0x00, sn0], 0x3F, Some(0x1E), Duration::from_millis(1200))
                .await?;
            ensure!(orig_raw.len() >= 9, "short 0x3F/1E reply: {:02X?}", orig_raw);
            let orig_in = orig_raw[4];
            let orig_out = orig_raw[5];

            // Preserve zero-deadzone mode (`orig_in == 0`) without altering the dormant non-zero inner_dz backup
            let test_in = if orig_in == 0 {
                0
            } else if orig_in == 7 {
                9
            } else {
                7
            };
            let test_out = if orig_out == 95 { 92 } else { 95 };

            let write_res: Result<()> = async {
                let sn1 = client.next_sn();
                let _ = client
                    .transact(&[0x07, 0x3F, 0x1D, 0x00, test_in, test_out, sn1], 0x3F, Some(0x1D), Duration::from_millis(1200))
                    .await?;
                let sn2 = client.next_sn();
                let rb = client
                    .transact(&[0x05, 0x3F, 0x1E, 0x00, sn2], 0x3F, Some(0x1E), Duration::from_millis(1200))
                    .await?;
                ensure!(
                    rb.len() >= 9 && rb[4] == test_in && rb[5] == test_out,
                    "deadzone readback mismatch: got ({},{}), expected ({test_in},{test_out})",
                    rb.get(4).copied().unwrap_or(0),
                    rb.get(5).copied().unwrap_or(0)
                );
                Ok(())
            }
            .await;

            // ALWAYS restore original deadzone with retry & never hide restore failure
            let restore_res: Result<()> = async {
                let _ = transact_retry(
                    &mut client,
                    3,
                    |sn| vec![0x07, 0x3F, 0x1D, 0x00, orig_in, orig_out, sn],
                    0x3F,
                    Some(0x1D),
                )
                .await?;
                let vr = transact_retry(
                    &mut client,
                    3,
                    |sn| vec![0x05, 0x3F, 0x1E, 0x00, sn],
                    0x3F,
                    Some(0x1E),
                )
                .await?;
                ensure!(
                    vr.len() >= 9 && vr[4] == orig_in && vr[5] == orig_out,
                    "failed to restore original stick deadzone ({orig_in},{orig_out})"
                );
                Ok(())
            }
            .await;

            match (write_res, restore_res) {
                (Ok(()), Ok(())) => {}
                (Ok(()), Err(re)) => return Err(re),
                (Err(we), Ok(())) => return Err(we),
                (Err(we), Err(re)) => {
                    return Err(anyhow!("deadzone write failed ({we:#}) AND restore failed ({re:#})"));
                }
            }
            Ok(format!(
                "L-stick DZ ({orig_in},{orig_out}) -> ({test_in},{test_out}) -> restored ({orig_in},{orig_out})"
            ))
        }
        .await;
        record_async_check(&mut rpt, "KR6", "Stick Deadzone Write+Restore (0x3F/1D,1E)", t0, kr6_res);

        // KR7: Sleep timer 0x33/01 -> 0x32/01 write + readback + GUARANTEED restore
        let t0 = Instant::now();
        let kr7_res: Result<String> = async {
            let sn0 = client.next_sn();
            let orig_raw = client
                .transact(&[0x05, 0x32, 0x01, 0x00, sn0], 0x32, Some(0x01), Duration::from_millis(1200))
                .await?;
            ensure!(orig_raw.len() >= 6, "short 0x32/01 reply: {:02X?}", orig_raw);
            let orig_mins = orig_raw[4];
            let test_mins = if orig_mins == 15 { 20 } else { 15 };

            let write_res: Result<()> = async {
                let sn1 = client.next_sn();
                let _ = client
                    .transact(&[0x06, 0x33, 0x01, 0x00, test_mins, sn1], 0x33, Some(0x01), Duration::from_millis(1200))
                    .await?;
                let sn2 = client.next_sn();
                let rb = client
                    .transact(&[0x05, 0x32, 0x01, 0x00, sn2], 0x32, Some(0x01), Duration::from_millis(1200))
                    .await?;
                ensure!(
                    rb.len() >= 6 && rb[4] == test_mins,
                    "sleep timer readback mismatch: got {}, expected {test_mins}",
                    rb.get(4).copied().unwrap_or(0)
                );
                Ok(())
            }
            .await;

            // ALWAYS restore original sleep_min with retry & never hide restore failure
            let restore_res: Result<()> = async {
                let _ = transact_retry(
                    &mut client,
                    3,
                    |sn| vec![0x06, 0x33, 0x01, 0x00, orig_mins, sn],
                    0x33,
                    Some(0x01),
                )
                .await?;
                let vr = transact_retry(
                    &mut client,
                    3,
                    |sn| vec![0x05, 0x32, 0x01, 0x00, sn],
                    0x32,
                    Some(0x01),
                )
                .await?;
                ensure!(
                    vr.len() >= 6 && vr[4] == orig_mins,
                    "failed to restore original sleep timer {orig_mins}m"
                );
                Ok(())
            }
            .await;

            match (write_res, restore_res) {
                (Ok(()), Ok(())) => {}
                (Ok(()), Err(re)) => return Err(re),
                (Err(we), Ok(())) => return Err(we),
                (Err(we), Err(re)) => {
                    return Err(anyhow!("sleep timer write failed ({we:#}) AND restore failed ({re:#})"));
                }
            }
            Ok(format!(
                "Sleep timer {orig_mins}m -> {test_mins}m -> restored {orig_mins}m"
            ))
        }
        .await;
        record_async_check(&mut rpt, "KR7", "Sleep Timer Write+Restore (0x33/01,32/01)", t0, kr7_res);
    }

    // KR8: Macro table (`0x79/01`) + Key Test mode (`0x01/02` -> `0x07` -> `0x01/04`) parity check
    let t0 = Instant::now();
    let kr8_res: Result<String> = async {
        // 8a. Read macro table (`0x79/01`)
        let (macros, _) = query_79_01_macros(&mut client).await?;
        let macro_summary = if macros.is_empty() {
            "0 active macros".to_string()
        } else {
            macros
                .iter()
                .map(|m| format!("{}:{}steps", kr_key_name(m.macro_key), m.steps.len()))
                .collect::<Vec<_>>()
                .join(",")
        };

        // 8b. Enter Key Test mode (`0x01 0x02`), verify 17B `0x07` telemetry, then ALWAYS exit (`0x01 0x04`).
        //     If enter ACK times out, still run exit cleanup (controller may have entered 0x02);
        //     if exit fails, KR8 MUST fail instead of reporting PASS with a device stuck in 0x02!
        let sn_on = client.next_sn();
        let enter_res: Result<()> = client
            .transact(&[0x04, 0x01, 0x02, sn_on], 0x01, None, Duration::from_millis(1200))
            .await
            .map(|_| ());

        let test_res: Result<KrTestModeKeyEvent> = if enter_res.is_ok() {
            async {
                let dl = Instant::now() + Duration::from_millis(1500);
                while Instant::now() < dl {
                    let rem = dl.saturating_duration_since(Instant::now());
                    if let Some(pkt) = client.recv_one(rem).await? {
                        if pkt.len() >= 2 && pkt[1] == 0x07 {
                            return parse_07_test_pkt(&pkt);
                        }
                    }
                }
                bail!("timed out waiting for 0x07 Key Test packet after 0x01 0x02")
            }
            .await
        } else {
            Err(anyhow!("skipped 0x07 wait because enter failed"))
        };

        let exit_res = exit_keytest_mode(&mut client).await;
        let ev = combine_keytest_lifecycle(enter_res, test_res, exit_res)?;
        validate_07_idle_event(&ev)?;
        Ok(format!(
            "0x79/01 [{}], 0x07 idle OK sticks=({:#04X},{:#04X},{:#04X},{:#04X}) keys={:?}",
            macro_summary,
            ev.lx,
            ev.ly,
            ev.rx,
            ev.ry,
            ev.key_names()
        ))
    }
    .await;
    record_async_check(
        &mut rpt,
        "KR8",
        "Macro Readback (0x79/01) & Key Test Telemetry (0x07)",
        t0,
        kr8_res,
    );

    // Optional KR9: Guided live 0x07 App keycode walkthrough (`--keytest`)
    if opts.interactive_keytest {
        let t0 = Instant::now();
        let kr9_res = run_interactive_kr_keytest(&mut client, opts.keytest_timeout_secs).await;
        record_async_check(
            &mut rpt,
            "KR9",
            "Interactive 0x07 App Keycode Parity Matrix",
            t0,
            kr9_res,
        );
    }

    client.disconnect().await;
    Ok(rpt)
}

async fn query_53_13_caps(client: &mut KrClient) -> u16 {
    let sn = client.next_sn();
    match client
        .transact(&[0x05, 0x53, 0x13, 0x00, sn], 0x53, Some(0x13), Duration::from_millis(1200))
        .await
    {
        Ok(pkt) => parse_53_13_caps(&pkt),
        Err(_) => 0,
    }
}

async fn transact_retry<F>(
    client: &mut KrClient,
    attempts: usize,
    build: F,
    expect_cmd: u8,
    expect_sub: Option<u8>,
) -> Result<Vec<u8>>
where
    F: Fn(u8) -> Vec<u8>,
{
    let mut last_err = anyhow!("no attempts executed");
    for _ in 0..attempts.max(1) {
        let sn = client.next_sn();
        let pkt = build(sn);
        match client
            .transact(&pkt, expect_cmd, expect_sub, Duration::from_millis(1200))
            .await
        {
            Ok(reply) => return Ok(reply),
            Err(e) => last_err = e,
        }
    }
    Err(last_err)
}

async fn exit_keytest_mode(client: &mut KrClient) -> Result<()> {
    let ack = transact_retry(
        client,
        2,
        |sn| vec![0x04, 0x01, 0x04, sn],
        0x01,
        None,
    )
    .await?;
    ensure!(
        ack.len() >= 3 && ack[2] == 0x00,
        "0x01 0x04 exit rejected with status 0x{:02X}",
        ack.get(2).copied().unwrap_or(0xFF)
    );
    Ok(())
}

async fn query_79_01_macros(client: &mut KrClient) -> Result<(Vec<KrMacroSlotSummary>, u8)> {
    let sn_m = client.next_sn();
    client.send_raw(&[0x05, 0x79, 0x01, 0x03, sn_m]).await?;
    let mut m_reasm = KrPagedSubReassembler::new(0x79, 0x01);
    let m_deadline = Instant::now() + Duration::from_secs(8);
    let mut m_payload = None;
    while Instant::now() < m_deadline {
        let rem = m_deadline.saturating_duration_since(Instant::now());
        if let Some(pkt) = client.recv_one(rem).await? {
            if let Some(done) = m_reasm.feed(&pkt)? {
                m_payload = Some(done);
                break;
            }
        }
    }
    let m_bytes = m_payload.ok_or_else(|| anyhow!("incomplete 0x79/01 macro dump"))?;
    let total_pages = m_reasm.total_pages().unwrap_or(1);
    Ok((parse_79_01_macros(&m_bytes)?, total_pages))
}

async fn run_interactive_kr_keytest(client: &mut KrClient, timeout_secs: u64) -> Result<String> {
    let sn_on = client.next_sn();
    let enter_res: Result<()> = client
        .transact(&[0x04, 0x01, 0x02, sn_on], 0x01, None, Duration::from_millis(1200))
        .await
        .map(|_| ());

    let targets: &[(u8, &str)] = &[
        (0xA0, "A (East)"),
        (0xA1, "B (South)"),
        (0xA2, "X (North)"),
        (0xA3, "Y (West)"),
        (0xA4, "L"),
        (0xA7, "R"),
        (0xA5, "ZL"),
        (0xA8, "ZR"),
        (0xA6, "L3 (Left Stick Click)"),
        (0xA9, "R3 (Right Stick Click)"),
        (0xD3, "D-Pad UP"),
        (0xD4, "D-Pad DOWN"),
        (0xD1, "D-Pad LEFT"),
        (0xD2, "D-Pad RIGHT"),
        (0xAA, "MINUS (-)"),
        (0xAB, "PLUS (+)"),
        (0xAC, "CAPTURE"),
        (0xAD, "HOME"),
        (0xAE, "CFG / T (Gear)"),
    ];

    let run_res: Result<String> = if enter_res.is_ok() {
        async {
        let mut passed = 0usize;
        let mut mismatches: Vec<String> = Vec::new();
        let wait_secs = timeout_secs.max(3);

        for &(expected_code, label) in targets {
            println!(
                "  [KR-KEYTEST] Press and release ONLY: {label} (expected 0x{expected_code:02X} {}) within {wait_secs}s...",
                kr_key_name(expected_code)
            );
            let dl = Instant::now() + Duration::from_secs(wait_secs);
            let mut tracker = KeytestKeyTracker::new(expected_code);
            let mut last_logged: Vec<u8> = Vec::new();
            let mut ready_for_release = false;

            while Instant::now() < dl {
                let rem = dl.saturating_duration_since(Instant::now());
                if let Some(pkt) = client.recv_one(rem.min(Duration::from_millis(250))).await? {
                    if pkt.len() >= 17 && pkt[1] == 0x07 {
                        let ev = parse_07_test_pkt(&pkt)?;
                        let (outcome, matched_now) = tracker.on_press_frame(&ev);
                        match outcome {
                            KeytestFrameOutcome::ExactMatch => {
                                println!("    -> Press OK: exact {:?}", ev.key_names());
                                ready_for_release = matched_now;
                                break;
                            }
                            KeytestFrameOutcome::Crosstalk(keys) => {
                                if keys != last_logged {
                                    println!(
                                        "    !! CROSSTALK: saw {:?} (expected ONLY {})",
                                        ev.key_names(),
                                        kr_key_name(expected_code)
                                    );
                                    last_logged = keys;
                                }
                            }
                            KeytestFrameOutcome::WrongKey(keys) => {
                                if keys != last_logged {
                                    println!(
                                        "    .. saw {:?} (waiting for ONLY {})",
                                        ev.key_names(),
                                        kr_key_name(expected_code)
                                    );
                                    last_logged = keys;
                                }
                            }
                            KeytestFrameOutcome::Idle => {}
                        }
                    }
                }
            }

            if ready_for_release {
                // Require a verified clean release so stuck keys or crosstalk on release are caught
                let rel_dl = Instant::now() + Duration::from_secs(wait_secs.min(5));
                while Instant::now() < rel_dl {
                    let rem = rel_dl.saturating_duration_since(Instant::now());
                    if let Some(pkt) = client.recv_one(rem.min(Duration::from_millis(150))).await? {
                        if pkt.len() >= 17 && pkt[1] == 0x07 {
                            let ev = parse_07_test_pkt(&pkt)?;
                            if tracker.on_release_frame(&ev) {
                                break;
                            }
                        }
                    }
                }
            }

            match tracker.finish() {
                KeytestKeyVerdict::Passed => {
                    passed += 1;
                }
                KeytestKeyVerdict::FailedCrosstalk(ct) => {
                    println!("    !! FAIL (crosstalk observed for {label}: {ct:02X?})");
                    mismatches.push(format!("{label}(crosstalk={ct:02X?})"));
                }
                KeytestKeyVerdict::FailedTimeout { last_seen } => {
                    mismatches.push(format!("{label}(last={last_seen:02X?})"));
                }
                KeytestKeyVerdict::FailedReleaseTimeout => {
                    println!("    !! Release TIMEOUT for {label} (key still held/stuck)");
                    mismatches.push(format!("{label}(release-timeout)"));
                }
            }
        }

        ensure!(
            mismatches.is_empty(),
            "keytest passed {passed}/{} (mismatched/missed: {})",
            targets.len(),
            mismatches.join(", ")
        );
        Ok(format!(
            "All {passed}/{} 0x07 App keycodes matched exclusively with clean release",
            targets.len()
        ))
        }
        .await
    } else {
        Err(anyhow!("skipped interactive keytest because enter failed"))
    };

    // ALWAYS exit Key Test mode (`0x01 0x04`) even if enter ACK timed out or an error occurred above,
    // and NEVER return Ok if exit itself failed!
    let exit_res = exit_keytest_mode(client).await;
    combine_keytest_lifecycle(enter_res, run_res, exit_res)
}

/// Sends `kr 0x53/12` (`[06, 53, 12, 01, 01, sn]`) over USB HID `0x05/0x04` or BLE `0xFF01`
/// to hot-switch the controller's USB interface back to CDC diagnostic console (`1209:5242`).
pub async fn request_usb_cdc_via_kr(opts: &KrOptions) -> Result<String> {
    let mut client = KrClient::connect(opts).await?;
    let label = client.transport_label.clone();
    let sn = client.next_sn();
    let is_usb = matches!(client.link, KrLink::Usb { .. });
    let cmd = [0x06, 0x53, 0x12, 0x01, 0x01, sn];
    if is_usb {
        // USB immediately detaches 057E:2009 to re-enumerate as CDC 1209:5242; drop handle right away
        // without blocking on a post-disconnect read (prevents Win32 ERROR_DEVICE_NOT_CONNECTED).
        client.send_raw(&cmd).await?;
    } else {
        let _ack = client
            .transact(&cmd, 0x53, Some(0x12), Duration::from_millis(1200))
            .await?;
    }
    client.disconnect().await;
    Ok(label)
}

fn record_async_check(
    rpt: &mut SuiteReport,
    id: &str,
    title: &str,
    t0: Instant,
    res: Result<String>,
) {
    let ms = t0.elapsed().as_millis() as u64;
    match res {
        Ok(detail) => rpt.record_pass(id, title, detail, ms),
        Err(err) => rpt.record_fail(id, title, format!("{err:#}"), ms),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reassemble_142b_77_08_profile_across_11_chunks() {
        let mut src = vec![0u8; 142];
        src[115] = 0x02;
        src[116] = 80;
        src[117] = 75;
        src[118] = 0x17;
        src[119] = 1;
        src[126] = 2;

        let mut reasm = KrPagedSubReassembler::new(0x77, 0x08);
        let total = 11u8;
        let mut out = None;
        for page in 1..=total {
            let off = ((page - 1) as usize) * 14;
            let rem = src.len() - off;
            let dlen = rem.min(14);
            let mut pkt = vec![0u8; dlen + 6];
            pkt[0] = (dlen + 6) as u8;
            pkt[1] = 0x77;
            pkt[2] = 0x08;
            pkt[3] = total;
            pkt[4] = page;
            pkt[5..5 + dlen].copy_from_slice(&src[off..off + dlen]);
            pkt[5 + dlen] = 0x01;
            out = reasm.feed(&pkt).unwrap();
        }
        let full = out.expect("expected completed 142B dump");
        assert_eq!(full, src);
        let summary = parse_77_08_profile(&full).unwrap();
        assert_eq!(summary.vib_left_pct, 80);
        assert_eq!(summary.vib_right_pct, 75);
        assert_eq!(summary.motion_sw_6axis, 1);
    }

    #[test]
    fn reassemble_6c_11_8_pages_and_parse_20_slots() {
        // 19 mapped 1:1 slots (5 bytes each = 95) + 1 unmapped M3 slot (2 bytes) = 97 payload bytes + 1 len byte = 98B -> 8 pages of 13B
        let mut payload = vec![97u8];
        for i in 0..19u8 {
            let k = 0xA0 + i;
            payload.extend_from_slice(&[k, 1, 0, 1, k]);
        }
        payload.extend_from_slice(&[KR_KEY_M3, 0]);
        assert_eq!(payload.len(), 98);

        let mut reasm = KrPagedSlot13Reassembler::new(0x6C, 0x11);
        let total = 8u8;
        let mut out = None;
        for page in 1..=total {
            let off = ((page - 1) as usize) * 13;
            let rem = payload.len() - off;
            let dlen = rem.min(13);
            let mut pkt = vec![0u8; dlen + 7];
            pkt[0] = (dlen + 7) as u8;
            pkt[1] = 0x6C;
            pkt[2] = 0x11;
            pkt[3] = 0x03;
            pkt[4] = total;
            pkt[5] = page;
            pkt[6..6 + dlen].copy_from_slice(&payload[off..off + dlen]);
            pkt[6 + dlen] = 0x00;
            out = reasm.feed(&pkt).unwrap();
        }
        let full = out.unwrap();
        let entries = parse_6c_11_entries(&full).unwrap();
        assert_eq!(entries.len(), 20);
        assert_eq!(entries[19].src_kr, KR_KEY_M3);
        assert!(entries[19].groups.is_empty());
    }

    #[test]
    fn build_and_parse_6c_10_and_6c_12_roundtrip() {
        let entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![(0x00, vec![0xA4, 0xA7])],
        };
        let pkt = build_6c_10_set(0x00, &entry, 0x55);
        assert_eq!(pkt, vec![0x0B, 0x6C, 0x10, 0x00, 0x03, 0x01, 0x00, 0x02, 0xA4, 0xA7, 0x55]);

        let mut reply = pkt.clone();
        reply[2] = 0x12;
        let parsed = parse_6c_12_single(&reply, KR_KEY_M3).unwrap();
        assert_eq!(parsed, entry);
    }

    #[test]
    fn decode_all_22_buttons_in_07_test_pkt() {
        let mut neutral = [0u8; 17];
        neutral[0] = 0x11;
        neutral[1] = 0x07;
        neutral[2] = 0x80;
        neutral[3] = 0x80;
        neutral[4] = 0x80;
        neutral[5] = 0x80;
        let ev0 = parse_07_test_pkt(&neutral).unwrap();
        assert!(ev0.is_rest_neutral());

        for &(bit, expected_code, _) in KR_07_BIT_TABLE {
            let mut pkt = neutral;
            let mask: u64 = 1u64 << bit;
            pkt[6] = (mask & 0xFF) as u8;
            pkt[7] = ((mask >> 8) & 0xFF) as u8;
            pkt[8] = ((mask >> 16) & 0xFF) as u8;
            pkt[9] = ((mask >> 24) & 0xFF) as u8;
            pkt[12] = ((mask >> 32) & 0xFF) as u8;
            let ev = parse_07_test_pkt(&pkt).unwrap();
            assert!(!ev.is_rest_neutral());
            assert_eq!(ev.keys, vec![expected_code]);
        }
    }

    #[test]
    fn parse_79_01_default_m3_sleep_macro_and_empty() {
        assert!(parse_79_01_macros(&[0x00]).unwrap().is_empty());

        // Factory default M3 5-step Switch sleep macro: HOME -> DOWN -> DOWN -> RIGHT -> A
        let mut payload = vec![
            KR_KEY_M3, 0x01, 0x00, 0x00, 0x03, 0x20, 0x05, // slot=M3, mode=1, cycle=800ms, cnt=5
        ];
        let steps: &[(u8, u16, u16, u8)] = &[
            (0, 200, 600, 0xAD), // HOME
            (1, 200, 100, 0xD4), // DOWN
            (2, 200, 100, 0xD4), // DOWN
            (3, 200, 100, 0xD2), // RIGHT
            (4, 200, 100, 0xA0), // A
        ];
        for &(idx, hold, gap, key) in steps {
            payload.push(idx);
            payload.extend_from_slice(&hold.to_be_bytes());
            payload.extend_from_slice(&gap.to_be_bytes());
            payload.push(1);
            payload.push(key);
        }
        let parsed = parse_79_01_macros(&payload).unwrap();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].macro_key, KR_KEY_M3);
        assert_eq!(parsed[0].trigger_method, 1);
        assert_eq!(parsed[0].cycle_ms, 800);
        assert_eq!(parsed[0].steps.len(), 5);
        assert_eq!(parsed[0].steps[0], (0, 200, 600, vec![0xAD]));
        assert_eq!(parsed[0].steps[4], (4, 200, 100, vec![0xA0]));
    }

    #[test]
    fn keytest_rejects_crosstalk_and_wrong_key() {
        let mut pkt = [0u8; 17];
        pkt[0] = 0x11;
        pkt[1] = 0x07;
        pkt[2] = 0x80;
        pkt[3] = 0x80;
        pkt[4] = 0x80;
        pkt[5] = 0x80;
        assert_eq!(
            evaluate_keytest_frame(0xA0, &parse_07_test_pkt(&pkt).unwrap()),
            KeytestFrameOutcome::Idle
        );

        pkt[6] = 0x01; // A only
        assert_eq!(
            evaluate_keytest_frame(0xA0, &parse_07_test_pkt(&pkt).unwrap()),
            KeytestFrameOutcome::ExactMatch
        );

        pkt[6] = 0x03; // A + B crosstalk!
        assert_eq!(
            evaluate_keytest_frame(0xA0, &parse_07_test_pkt(&pkt).unwrap()),
            KeytestFrameOutcome::Crosstalk(vec![0xA0, 0xA1])
        );

        pkt[6] = 0x02; // B only while prompting A
        assert_eq!(
            evaluate_keytest_frame(0xA0, &parse_07_test_pkt(&pkt).unwrap()),
            KeytestFrameOutcome::WrongKey(vec![0xA1])
        );
    }

    #[test]
    fn build_3a_and_80_01_macro_restore_packets() {
        let step = build_3a_macro_step(KR_KEY_M3, 1, 0, 200, 600, &[0xAD], 0x42).unwrap();
        assert_eq!(step, vec![11, 0x3A, 0x03, 0x01, 0x00, 0x00, 0xC8, 0x02, 0x58, 0xAD, 0x42]);
        // Reject >10-key step instead of silently truncating
        let too_many = [0xA0u8; 12];
        assert!(build_3a_macro_step(KR_KEY_M3, 1, 0, 100, 50, &too_many, 0x42).is_err());

        let cyc = build_80_01_macro_cycle(0x03, KR_KEY_M3, 800, 0x43);
        assert_eq!(cyc, [0x0A, 0x80, 0x01, 0x03, 0x03, 0x00, 0x00, 0x03, 0x20, 0x43]);
    }

    #[test]
    fn kr5_preflight_blocks_lossy_complex_remaps_and_12key_macros() {
        let make_20_slots = |m3: RemapSlotEntry, extra_codes_per_slot: usize, swaps: &[u8]| {
            let other_keys: [u8; 19] = [
                0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9,
                0xAA, 0xAB, 0xAC, 0xD1, 0xD2, 0xD3, 0xD4, 0x01, 0x02,
            ];
            let mut v = Vec::with_capacity(20 + swaps.len());
            for &k in &other_keys {
                let codes = vec![k; extra_codes_per_slot.max(1)];
                v.push(RemapSlotEntry {
                    src_kr: k,
                    groups: vec![(0x00, codes)],
                });
            }
            v.push(m3);
            for &sg in swaps {
                v.push(RemapSlotEntry {
                    src_kr: sg,
                    groups: vec![(0x00, vec![0xD0])],
                });
            }
            v
        };

        let full_3x3_entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![
                (0x00, vec![0xA0, 0xA1, 0xA2]),
                (0x01, vec![0x01, 0x02, 0x03]),
                (0x02, vec![0x04, 0x05, 0x06]),
            ],
        };
        let full_3x3 = make_20_slots(full_3x3_entry.clone(), 1, &[]);
        let trunc_2x3 = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![
                (0x00, vec![0xA0, 0xA1, 0xA2]),
                (0x01, vec![0x01, 0x02, 0x03]),
            ],
        };
        // Truncated 0x6C/12 vs full 0x6C/11 -> MUST reject before write!
        assert!(check_kr5_m3_restorable(&full_3x3, &trunc_2x3, None, 1, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_err());
        // Even if equal, 3x3 = 22B > 20B 0x6C/10 frame -> MUST reject before write!
        assert!(check_kr5_m3_restorable(&full_3x3, &full_3x3_entry, None, 1, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_err());

        // Legacy mixed M3 remap (gamepad A + keyboard key, <=20B wire length) -> MUST reject before write
        // because gamepad-only firmware rejects restoring type=0x01/0x02 with 0x02!
        let mixed_m3_entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![
                (0x00, vec![0xA1]),
                (0x02, vec![0x04]),
            ],
        };
        let mixed_legacy_m3 = make_20_slots(mixed_m3_entry.clone(), 1, &[]);
        let mixed_err = check_kr5_m3_restorable(
            &mixed_legacy_m3,
            &mixed_m3_entry,
            None,
            1,
            KR_CAPS_REQUIRED_FOR_MACRO_WRITE,
        )
        .unwrap_err();
        assert!(format!("{mixed_err:#}").contains("non-gamepad group type 0x02"));
        let gamepad_m3_entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![(0x00, vec![0xA1, 0xA0])],
        };
        let gamepad_only_m3 = make_20_slots(gamepad_m3_entry.clone(), 1, &[]);
        assert!(check_kr5_m3_restorable(
            &gamepad_only_m3,
            &gamepad_m3_entry,
            None,
            1,
            KR_CAPS_REQUIRED_FOR_MACRO_WRITE,
        )
        .is_ok());

        // Legacy oversized table where 20 button slots fit in 248B + 1 stick swap (total 253B)
        // while a 2nd stick swap was truncated above the 254B ceiling -> MUST reject before write!
        // 19 button slots with 2 groups each: build exact 248B across 20 button slots + 1 swap = 253B.
        let big_m3_entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![(0x00, vec![0xA0, 0xA1, 0xA2, 0xA3]), (0x00, vec![0xA4, 0xA5])], // 2 + 6 + 4 = 12B
        };
        let mut oversized_253 = Vec::new();
        for idx in 0..19u8 {
            // 19 * 12B = 228B; make 8 of them 13B -> 236B; + 12B M3 = 248B; + 1 swap (5B) = 253B
            let grp = if idx < 8 {
                vec![(0x00, vec![0xA0, 0xA1, 0xA2, 0xA3]), (0x00, vec![0xA4, 0xA5, 0xA6])] // 13B
            } else {
                vec![(0x00, vec![0xA0, 0xA1, 0xA2, 0xA3]), (0x00, vec![0xA4, 0xA5])] // 12B
            };
            oversized_253.push(RemapSlotEntry { src_kr: 0xA0 + idx, groups: grp });
        }
        oversized_253.push(big_m3_entry.clone());
        oversized_253.push(RemapSlotEntry { src_kr: 0xD0, groups: vec![(0x00, vec![0xE0])] });
        let ov_err = check_kr5_m3_restorable(
            &oversized_253,
            &big_m3_entry,
            None,
            1,
            KR_CAPS_REQUIRED_FOR_MACRO_WRITE,
        )
        .unwrap_err();
        assert!(format!("{ov_err:#}").contains("hidden 5B group swap"));

        // Truncated button table (<20 button slots) -> MUST reject before write!
        let partial_table = vec![gamepad_m3_entry.clone()];
        assert!(check_kr5_m3_restorable(
            &partial_table,
            &gamepad_m3_entry,
            None,
            1,
            KR_CAPS_REQUIRED_FOR_MACRO_WRITE,
        )
        .is_err());

        // 12-key macro step -> MUST reject before write!
        let empty_m3_entry = RemapSlotEntry {
            src_kr: KR_KEY_M3,
            groups: vec![],
        };
        let empty_m3 = make_20_slots(empty_m3_entry.clone(), 1, &[]);
        let macro_12k = KrMacroSlotSummary {
            macro_key: KR_KEY_M3,
            trigger_method: 1,
            cycle_ms: 800,
            steps: vec![(0, 100, 50, vec![0xA0; 12])],
        };
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, Some(&macro_12k), 2, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_err());
        // 255-page (and 254-page) macro stream -> MUST reject before write!
        let macro_ok = KrMacroSlotSummary {
            macro_key: KR_KEY_M3,
            trigger_method: 1,
            cycle_ms: 800,
            steps: vec![(0, 200, 600, vec![0xAD])],
        };
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, Some(&macro_ok), 255, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_err());
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, Some(&macro_ok), 254, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_err());
        // Old firmware (`0x53/13` unsupported -> caps=0) MUST reject BEFORE write even when
        // m3_macro appears None (older 1024B 0x79/01 can omit the entire M3 slot when M1/M2 are full)!
        assert_eq!(parse_53_13_caps(&[0x06, 0x53, 0x13, 0x00, 0x04, 0x11]), 0);
        assert_eq!(parse_53_13_caps(&[0x08, 0x53, 0x13, 0x00, 0x00, 0x03, 0x00, 0x11]), 0x0003);
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, Some(&macro_ok), 110, 0).is_err());
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, None, 74, 0).is_err());
        // New firmware (`caps=0x0003`) + 122-page (3x80 single-key) macro or empty M3 -> PASSES preflight cleanly!
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, Some(&macro_ok), 122, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_ok());
        assert!(check_kr5_m3_restorable(&empty_m3, &empty_m3_entry, None, 1, KR_CAPS_REQUIRED_FOR_MACRO_WRITE).is_ok());
        // Atomic `0x2E` restore packet format & concurrent-modification detection (no destructive 0x3A fallback)
        assert_eq!(build_2e_macro_trigger(KR_KEY_M3, 1, 0x55), [0x07, 0x2E, 0x00, 0x00, 0x03, 0x01, 0x55]);
        assert!(verify_kr5_macro_after_atomic_2e(&macro_ok, Some(&macro_ok)).is_ok());
        assert!(verify_kr5_macro_after_atomic_2e(&macro_ok, None).is_err());
        let mut concurrent_edit = macro_ok.clone();
        concurrent_edit.cycle_ms = 1800;
        let ce_err = verify_kr5_macro_after_atomic_2e(&macro_ok, Some(&concurrent_edit)).unwrap_err();
        assert!(format!("{ce_err:#}").contains("concurrently"));
        assert!(format!("{ce_err:#}").contains("refusing destructive 0x3A"));
    }

    #[test]
    fn keytest_lifecycle_never_swallows_exit_failure_or_enter_timeout() {
        assert_eq!(combine_keytest_lifecycle(Ok(()), Ok("ok"), Ok(())).unwrap(), "ok");
        // Exit failure MUST fail even when body passed (prevents PASS with device stuck in 0x02!)
        assert!(combine_keytest_lifecycle(Ok(()), Ok("ok"), Err(anyhow!("exit timeout"))).is_err());
        // Enter failure MUST fail and surface exit failure if cleanup also failed
        let err = combine_keytest_lifecycle::<&str>(
            Err(anyhow!("enter ack lost")),
            Err(anyhow!("skipped")),
            Err(anyhow!("exit failed")),
        )
        .unwrap_err();
        assert!(format!("{err:#}").contains("exit cleanup"));
    }

    #[test]
    fn keytest_tracker_fails_transient_crosstalk_even_after_exact_match() {
        let make_ev = |mask: u8| {
            let mut pkt = [0u8; 17];
            pkt[0] = 0x11;
            pkt[1] = 0x07;
            pkt[2] = 0x80;
            pkt[3] = 0x80;
            pkt[4] = 0x80;
            pkt[5] = 0x80;
            pkt[6] = mask;
            parse_07_test_pkt(&pkt).unwrap()
        };

        // Transient crosstalk `A+B -> A -> idle` MUST FAIL (exact P2 #7 repro)
        let mut tr = KeytestKeyTracker::new(0xA0);
        let (_, ready) = tr.on_press_frame(&make_ev(0x03)); // A+B
        assert!(!ready);
        let (_, ready) = tr.on_press_frame(&make_ev(0x01)); // A only
        assert!(ready);
        assert!(tr.on_release_frame(&make_ev(0x00))); // idle
        assert_eq!(tr.finish(), KeytestKeyVerdict::FailedCrosstalk(vec![0xA0, 0xA1]));

        // Release-phase crosstalk `A -> A+B -> idle` MUST ALSO FAIL
        let mut tr2 = KeytestKeyTracker::new(0xA0);
        assert!(tr2.on_press_frame(&make_ev(0x01)).1);
        assert!(!tr2.on_release_frame(&make_ev(0x03))); // A+B during release
        assert!(tr2.on_release_frame(&make_ev(0x00)));
        assert_eq!(tr2.finish(), KeytestKeyVerdict::FailedCrosstalk(vec![0xA0, 0xA1]));

        // Clean `idle -> A -> idle` MUST PASS
        let mut tr3 = KeytestKeyTracker::new(0xA0);
        assert!(!tr3.on_press_frame(&make_ev(0x00)).1);
        assert!(tr3.on_press_frame(&make_ev(0x01)).1);
        assert!(tr3.on_release_frame(&make_ev(0x00)));
        assert_eq!(tr3.finish(), KeytestKeyVerdict::Passed);

        // KR8 idle check MUST fail when any key is stuck even if sticks are centered!
        assert!(validate_07_idle_event(&make_ev(0x00)).is_ok());
        assert!(validate_07_idle_event(&make_ev(0x01)).is_err());
    }

    #[test]
    fn ble_selection_honors_ble_name_strictly_and_blocks_multi_device_hijack() {
        // Another controller broadcasting FF00 MUST NOT hijack explicit `--ble-name`!
        let cands = [
            (Some("Mobapad-Pro2-HD-Other"), true),
            (Some("Mobapad-Pro2-HD-Target"), true),
        ];
        assert!(!ble_peripheral_matches_filter(cands[0].0, true, "Mobapad-Pro2-HD-Target"));
        assert_eq!(
            select_ble_candidate(&cands, "Mobapad-Pro2-HD-Target").unwrap(),
            Some(1)
        );
        // When target name is absent, another FF00 device MUST NOT be selected
        assert_eq!(
            select_ble_candidate(&[cands[0]], "Mobapad-Pro2-HD-Target").unwrap(),
            None
        );
        // Two identical/ambiguous matching controllers -> explicit error instead of writing the wrong one
        assert!(select_ble_candidate(&cands, "Mobapad-Pro2-HD").is_err());
    }
}
