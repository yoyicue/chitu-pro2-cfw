// SPDX-License-Identifier: GPL-3.0-or-later
//! Suite 2: Nintendo Switch Pro Controller (`057E:2009`) USB + Bluetooth HID Protocol Regression.
//!
//! Covers:
//!   SW1. HID Enumeration & Transport Detection (USB vs Classic BT EDR)
//!   SW2. USB `0x80/0x81` Handshake (`0x01` MAC inquiry, `0x02` handshake, `0x04` HID stream)
//!   SW3. Subcmd `0x02` Device Info (`v3.48`, Pro Controller `0x03`, valid MAC)
//!   SW4. Subcmd `0x10` Virtual SPI Flash Reads (`0x6020`, `0x603D`, `0x6050`, `0x8026`)
//!   SW5. Subcmds `0x03 0x30` (Full Mode), `0x40 0x01` (IMU ON), `0x48 0x01` (Rumble ON)
//!   SW6. `0x30` Streaming Rate, `timer_cnt` Monotonicity & Rest State Verification
//!   SW7. 6-Axis IMU 3-Sample Gravity Vector (`|A| ~ 4096 LSB`) & Rest Gyro Bias
//!   SW8. HD Rumble (`0x10`) Brief Pulse + Guaranteed Neutral Stop
//!   SW9. Optional `--test-nfc`: `0x03 0x31` 362B NFC/MCU Report & CRC8-SMBUS Verification (+ restore `0x30`)

use crate::hid_backend::{BusType, HidApi, HidDevice};
use crate::report::SuiteReport;
use anyhow::{anyhow, bail, ensure, Context, Result};
use std::thread;
use std::time::{Duration, Instant};

pub const SWITCH_PRO_VID: u16 = 0x057E;
pub const SWITCH_PRO_PID: u16 = 0x2009;

pub const RUMBLE_NEUTRAL: [u8; 8] = [0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40];
/// Gentle ~160 Hz HD Rumble pulse (safe & clearly felt on dual linear actuators).
pub const RUMBLE_PULSE: [u8; 8] = [0x00, 0x01, 0x70, 0x62, 0x00, 0x01, 0x70, 0x62];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwitchTransportPref {
    Auto,
    Usb,
    Bt,
}

#[derive(Debug, Clone)]
pub struct SwitchOptions {
    pub transport: SwitchTransportPref,
    pub test_nfc: bool,
    pub test_spi_write: bool,
    pub skip_rumble: bool,
    pub allow_pressed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImuSample {
    pub ax: i16,
    pub ay: i16,
    pub az: i16,
    pub gx: i16,
    pub gy: i16,
    pub gz: i16,
}

impl ImuSample {
    pub fn accel_norm(&self) -> f64 {
        ((self.ax as f64).powi(2) + (self.ay as f64).powi(2) + (self.az as f64).powi(2)).sqrt()
    }

    pub fn max_abs_gyro(&self) -> i32 {
        (self.gx as i32)
            .abs()
            .max((self.gy as i32).abs())
            .max((self.gz as i32).abs())
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchReport30 {
    pub timer_cnt: u8,
    pub bat_conn: u8,
    pub b3: u8,
    pub b4: u8,
    pub b5: u8,
    pub lx: u16,
    pub ly: u16,
    pub rx: u16,
    pub ry: u16,
    pub vib_ack: u8,
    pub imu: [ImuSample; 3],
}

impl SwitchReport30 {
    pub fn parse(buf: &[u8]) -> Result<Self> {
        ensure!(
            buf.len() >= 49 && buf[0] == 0x30,
            "not a valid 0x30 Switch report (len={}, id=0x{:02X})",
            buf.len(),
            buf.first().copied().unwrap_or(0)
        );
        let lx = (buf[6] as u16) | (((buf[7] & 0x0F) as u16) << 8);
        let ly = ((buf[7] >> 4) as u16) | ((buf[8] as u16) << 4);
        let rx = (buf[9] as u16) | (((buf[10] & 0x0F) as u16) << 8);
        let ry = ((buf[10] >> 4) as u16) | ((buf[11] as u16) << 4);

        let mut imu = [ImuSample {
            ax: 0,
            ay: 0,
            az: 0,
            gx: 0,
            gy: 0,
            gz: 0,
        }; 3];
        for (s, slot) in imu.iter_mut().enumerate() {
            let base = 13 + s * 12;
            slot.ax = i16::from_le_bytes([buf[base], buf[base + 1]]);
            slot.ay = i16::from_le_bytes([buf[base + 2], buf[base + 3]]);
            slot.az = i16::from_le_bytes([buf[base + 4], buf[base + 5]]);
            slot.gx = i16::from_le_bytes([buf[base + 6], buf[base + 7]]);
            slot.gy = i16::from_le_bytes([buf[base + 8], buf[base + 9]]);
            slot.gz = i16::from_le_bytes([buf[base + 10], buf[base + 11]]);
        }

        Ok(Self {
            timer_cnt: buf[1],
            bat_conn: buf[2],
            b3: buf[3],
            b4: buf[4],
            b5: buf[5],
            lx,
            ly,
            rx,
            ry,
            vib_ack: buf[12],
            imu,
        })
    }

    /// Returns the list of currently pressed physical Switch Pro buttons (bit7 of b4 is fixed 0x80).
    pub fn pressed_buttons(&self) -> Vec<&'static str> {
        let mut v = Vec::new();
        if (self.b3 & (1 << 0)) != 0 { v.push("Y"); }
        if (self.b3 & (1 << 1)) != 0 { v.push("X"); }
        if (self.b3 & (1 << 2)) != 0 { v.push("B"); }
        if (self.b3 & (1 << 3)) != 0 { v.push("A"); }
        if (self.b3 & (1 << 6)) != 0 { v.push("R"); }
        if (self.b3 & (1 << 7)) != 0 { v.push("ZR"); }

        if (self.b4 & (1 << 0)) != 0 { v.push("MINUS"); }
        if (self.b4 & (1 << 1)) != 0 { v.push("PLUS"); }
        if (self.b4 & (1 << 2)) != 0 { v.push("RS"); }
        if (self.b4 & (1 << 3)) != 0 { v.push("LS"); }
        if (self.b4 & (1 << 4)) != 0 { v.push("HOME"); }
        if (self.b4 & (1 << 5)) != 0 { v.push("CAPTURE"); }

        if (self.b5 & (1 << 0)) != 0 { v.push("DOWN"); }
        if (self.b5 & (1 << 1)) != 0 { v.push("UP"); }
        if (self.b5 & (1 << 2)) != 0 { v.push("RIGHT"); }
        if (self.b5 & (1 << 3)) != 0 { v.push("LEFT"); }
        if (self.b5 & (1 << 6)) != 0 { v.push("L"); }
        if (self.b5 & (1 << 7)) != 0 { v.push("ZL"); }
        v
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SwitchDeviceInfo {
    pub fw_major: u8,
    pub fw_minor: u8,
    pub device_type: u8,
    pub mac_be: [u8; 6],
}

impl SwitchDeviceInfo {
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

pub fn crc8_smbus(data: &[u8]) -> u8 {
    let mut crc: u8 = 0x00;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub fn build_subcmd_packet(
    pkt_num: u8,
    rumble: [u8; 8],
    subcmd: u8,
    args: &[u8],
    is_usb: bool,
) -> Vec<u8> {
    let total_len = if is_usb { 64 } else { 49 };
    let mut pkt = vec![0u8; total_len];
    pkt[0] = 0x01;
    pkt[1] = pkt_num & 0x0F;
    pkt[2..10].copy_from_slice(&rumble);
    pkt[10] = subcmd;
    let max_args = total_len.saturating_sub(11);
    let copy_len = args.len().min(max_args);
    pkt[11..11 + copy_len].copy_from_slice(&args[..copy_len]);
    pkt
}

pub fn build_rumble_packet(pkt_num: u8, rumble: [u8; 8], is_usb: bool) -> Vec<u8> {
    let total_len = if is_usb { 64 } else { 10 };
    let mut pkt = vec![0u8; total_len];
    pkt[0] = 0x10;
    pkt[1] = pkt_num & 0x0F;
    pkt[2..10].copy_from_slice(&rumble);
    pkt
}

pub fn parse_device_info_ack(rep: &[u8]) -> Result<SwitchDeviceInfo> {
    ensure!(
        rep.len() >= 27 && rep[0] == 0x21 && rep[13] == 0x82 && rep[14] == 0x02,
        "unexpected 0x02 DeviceInfo ACK header: {:02X?}",
        &rep[..rep.len().min(16)]
    );
    let mut mac_be = [0u8; 6];
    mac_be.copy_from_slice(&rep[19..25]);
    Ok(SwitchDeviceInfo {
        fw_major: rep[15],
        fw_minor: rep[16],
        device_type: rep[17],
        mac_be,
    })
}

pub fn parse_spi_read_ack(rep: &[u8], expected_addr: u32, expected_len: u8) -> Result<Vec<u8>> {
    ensure!(
        rep.len() >= 20 + expected_len as usize
            && rep[0] == 0x21
            && rep[13] == 0x90
            && rep[14] == 0x10,
        "unexpected 0x10 SPI read ACK header"
    );
    let addr = u32::from_le_bytes([rep[15], rep[16], rep[17], rep[18]]);
    let len = rep[19];
    ensure!(
        addr == expected_addr && len == expected_len,
        "SPI ACK addr/len mismatch: got 0x{addr:04X}/{len}, expected 0x{expected_addr:04X}/{expected_len}"
    );
    Ok(rep[20..20 + len as usize].to_vec())
}

pub struct SwitchSession {
    dev: HidDevice,
    pub is_usb: bool,
    pub transport_label: String,
    pkt_num: u8,
}

impl SwitchSession {
    pub fn open(pref: SwitchTransportPref) -> Result<Self> {
        Self::open_with_guard(pref, false)
    }

    pub fn open_with_guard(pref: SwitchTransportPref, require_unique: bool) -> Result<Self> {
        let api = HidApi::new().context("initializing hidapi")?;
        let mut candidates = Vec::new();
        for info in api.device_list() {
            if info.vendor_id() == SWITCH_PRO_VID && info.product_id() == SWITCH_PRO_PID {
                let bus = info.bus_type();
                let keep = match pref {
                    SwitchTransportPref::Auto => true,
                    SwitchTransportPref::Usb => matches!(bus, BusType::Usb | BusType::Unknown),
                    SwitchTransportPref::Bt => {
                        matches!(bus, BusType::Bluetooth | BusType::Unknown)
                    }
                };
                if keep {
                    candidates.push((bus, info.path().to_owned()));
                }
            }
        }
        ensure!(
            !candidates.is_empty(),
            "No Nintendo Switch Pro Controller (057E:2009) found for transport {pref:?}. \
             Switch rear selector to NS (wired or paired over Bluetooth)."
        );
        ensure!(
            !require_unique || candidates.len() == 1,
            "Found {} Switch Pro (057E:2009) devices while --test-spi-write is enabled; \
             pass --transport usb|bt or connect only the target controller",
            candidates.len()
        );

        // Prefer USB over BT in Auto mode if both are present.
        candidates.sort_by_key(|(b, _)| match b {
            BusType::Usb => 0,
            BusType::Bluetooth => 1,
            _ => 2,
        });

        let (bus, path) = &candidates[0];
        let dev = api.open_path(path).with_context(|| {
            format!(
                "opening Switch Pro HID device {:?} (on Linux, install tools/chitu-regress/99-chitu-pro2.rules for non-root hidraw access)",
                path
            )
        })?;

        let is_usb = match pref {
            SwitchTransportPref::Usb => true,
            SwitchTransportPref::Bt => false,
            SwitchTransportPref::Auto => !matches!(bus, BusType::Bluetooth),
        };
        let label = if is_usb {
            "Switch Pro USB (057E:2009)".to_string()
        } else {
            "Switch Pro BT (057E:2009)".to_string()
        };

        Ok(Self {
            dev,
            is_usb,
            transport_label: label,
            pkt_num: 0,
        })
    }

    fn next_pkt_num(&mut self) -> u8 {
        let n = self.pkt_num;
        self.pkt_num = (self.pkt_num + 1) & 0x0F;
        n
    }

    pub fn usb_cmd80(&mut self, cmd: u8, expect_reply: bool) -> Result<Option<Vec<u8>>> {
        let mut pkt = [0u8; 64];
        pkt[0] = 0x80;
        pkt[1] = cmd;
        self.dev
            .write(&pkt)
            .with_context(|| format!("writing USB 0x80 0x{cmd:02X}"))?;
        if !expect_reply {
            return Ok(None);
        }
        let deadline = Instant::now() + Duration::from_millis(600);
        let mut buf = [0u8; 64];
        while Instant::now() < deadline {
            let n = self.dev.read_timeout(&mut buf, 40)?;
            if n >= 2 && buf[0] == 0x81 && buf[1] == cmd {
                return Ok(Some(buf[..n].to_vec()));
            }
        }
        bail!("timed out waiting for USB 0x81 reply to 0x80 0x{cmd:02X}");
    }

    pub fn send_subcmd(&mut self, subcmd: u8, args: &[u8]) -> Result<Vec<u8>> {
        let pn = self.next_pkt_num();
        let pkt = build_subcmd_packet(pn, RUMBLE_NEUTRAL, subcmd, args, self.is_usb);
        self.dev
            .write(&pkt)
            .with_context(|| format!("writing Switch subcmd 0x{subcmd:02X}"))?;

        let deadline = Instant::now() + Duration::from_millis(800);
        let mut buf = [0u8; 384];
        while Instant::now() < deadline {
            let n = self.dev.read_timeout(&mut buf, 40)?;
            if n >= 15 && buf[0] == 0x21 && buf[14] == subcmd {
                return Ok(buf[..n].to_vec());
            }
        }
        bail!("timed out waiting for 0x21 ACK for subcmd 0x{subcmd:02X}");
    }

    pub fn send_rumble(&mut self, rumble: [u8; 8]) -> Result<()> {
        let pn = self.next_pkt_num();
        let pkt = build_rumble_packet(pn, rumble, self.is_usb);
        self.dev
            .write(&pkt)
            .context("writing Switch 0x10 rumble report")?;
        Ok(())
    }

    pub fn read_report(&mut self, timeout_ms: i32) -> Result<Option<Vec<u8>>> {
        let mut buf = [0u8; 384];
        let n = self.dev.read_timeout(&mut buf, timeout_ms)?;
        if n == 0 {
            Ok(None)
        } else {
            Ok(Some(buf[..n].to_vec()))
        }
    }

    pub fn read_report30(&mut self, timeout: Duration) -> Result<SwitchReport30> {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            if let Some(raw) = self.read_report(30)? {
                if raw.len() >= 49 && raw[0] == 0x30 {
                    return SwitchReport30::parse(&raw);
                }
            }
        }
        bail!("timed out waiting for 0x30 Switch input report");
    }

    pub fn ensure_full_mode_ready(&mut self) -> Result<()> {
        if self.is_usb {
            let _ = self.usb_cmd80(0x01, true);
            let _ = self.usb_cmd80(0x02, true);
            let _ = self.usb_cmd80(0x04, false);
            thread::sleep(Duration::from_millis(30));
        }
        let _ = self.send_subcmd(0x03, &[0x30])?;
        let _ = self.send_subcmd(0x40, &[0x01])?;
        Ok(())
    }
}

/// Ensures neutral rumble is sent on drop even if a check panics or fails early.
struct RumbleStopGuard<'a> {
    sess: &'a mut SwitchSession,
}

impl Drop for RumbleStopGuard<'_> {
    fn drop(&mut self) {
        let _ = self.sess.send_rumble(RUMBLE_NEUTRAL);
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Sw9Verdict {
    Pass(String),
    Skip(String),
    Fail(String),
}

/// Evaluates SW9 NFC/MCU check without false PASS on USB truncation, bad 0x31 CRC, or failed 0x30 restore.
pub fn evaluate_sw9_nfc(
    is_usb: bool,
    ack21_crc_ok: bool,
    got_31: bool,
    r31_crc_ok: bool,
    restore_22_ok: bool,
    restore_03_ok: bool,
) -> Sw9Verdict {
    if !restore_22_ok || !restore_03_ok {
        return Sw9Verdict::Fail(format!(
            "failed to restore MCU/0x30 after NFC check (0x22_suspend_ok={restore_22_ok}, 0x03_mode30_ok={restore_03_ok})"
        ));
    }
    if !ack21_crc_ok {
        return Sw9Verdict::Fail("Subcmd 0x21 MCU ACK CRC8-SMBUS mismatch".into());
    }
    if got_31 && !r31_crc_ok {
        return Sw9Verdict::Fail("0x31 report 313B MCU CRC8-SMBUS mismatch".into());
    }
    if got_31 {
        return Sw9Verdict::Pass("MCU 0x21 + 362B 0x31 CRC8-SMBUS=OK (restored 0x30)".into());
    }
    if is_usb {
        Sw9Verdict::Skip(
            "MCU 0x21 ACK OK & restored 0x30, but host USB HID did not expose full 362B 0x31 report (run over BT for full 0x31 verification)"
                .into(),
        )
    } else {
        Sw9Verdict::Fail("did not receive 362B 0x31 report over BT".into())
    }
}

/// Runs the SW9 NFC/MCU probe while GUARANTEEING `0x22 [0x00]` (MCU suspend) and `0x03 [0x30]`
/// restore commands execute even if `0x03->0x31`, `0x22->0x01`, `0x21`, or report polling fails.
pub fn run_sw9_nfc_check<FSub, FRead>(
    is_usb: bool,
    mut send_subcmd: FSub,
    mut read_report: FRead,
    poll_timeout: Duration,
) -> Sw9Verdict
where
    FSub: FnMut(u8, &[u8]) -> Result<Vec<u8>>,
    FRead: FnMut(i32) -> Result<Option<Vec<u8>>>,
{
    let body_res: Result<(bool, bool, bool)> = (|| {
        let a31 = send_subcmd(0x03, &[0x31])?;
        ensure!(
            a31.len() >= 14 && a31[13] == 0x80,
            "Subcmd 0x03->0x31 ACK byte != 0x80"
        );
        let a22 = send_subcmd(0x22, &[0x01])?;
        ensure!(
            a22.len() >= 14 && a22[13] == 0x80,
            "Subcmd 0x22->0x01 ACK byte != 0x80"
        );
        // MCU config -> NFC mode (0x21 0x00 0x04)
        let mcu_ack = send_subcmd(0x21, &[0x21, 0x00, 0x04])?;
        let crc_ok = mcu_ack.len() >= 49
            && mcu_ack[13] == 0xA0
            && mcu_ack[48] == crc8_smbus(&mcu_ack[15..48]);

        let mut got_31 = false;
        let mut r31_crc_ok = false;
        let deadline = Instant::now() + poll_timeout;
        while Instant::now() < deadline {
            if let Some(raw) = read_report(40)? {
                if raw.len() >= 362 && raw[0] == 0x31 {
                    got_31 = true;
                    r31_crc_ok = raw[361] == crc8_smbus(&raw[49..361]);
                    break;
                }
            }
        }
        Ok((crc_ok, got_31, r31_crc_ok))
    })();

    // Unconditional cleanup: ALWAYS restore MCU suspend + standard 0x30 mode!
    let restore_22_ok = send_subcmd(0x22, &[0x00])
        .map(|a| a.len() >= 14 && a[13] == 0x80)
        .unwrap_or(false);
    let restore_03_ok = send_subcmd(0x03, &[0x30])
        .map(|a| a.len() >= 14 && a[13] == 0x80)
        .unwrap_or(false);

    match body_res {
        Ok((crc_ok, got_31, r31_crc_ok)) => evaluate_sw9_nfc(
            is_usb,
            crc_ok,
            got_31,
            r31_crc_ok,
            restore_22_ok,
            restore_03_ok,
        ),
        Err(err) => {
            if !restore_22_ok || !restore_03_ok {
                Sw9Verdict::Fail(format!(
                    "{err:#} (AND restore cleanup failed: 0x22_suspend_ok={restore_22_ok}, 0x03_mode30_ok={restore_03_ok})"
                ))
            } else {
                Sw9Verdict::Fail(format!("{err:#} (restored MCU suspend & 0x30 mode)"))
            }
        }
    }
}

pub fn evaluate_sw7_imu_frames(frames: &[SwitchReport30]) -> Result<String> {
    ensure!(!frames.is_empty(), "no 0x30 frames for IMU verification");
    let tail = &frames[frames.len().saturating_sub(10)..];
    let mut norm_sum = 0.0f64;
    let mut norm_cnt = 0usize;
    let mut max_g = 0i32;
    for f in tail {
        for s in &f.imu {
            norm_sum += s.accel_norm();
            norm_cnt += 1;
            max_g = max_g.max(s.max_abs_gyro());
        }
    }
    let avg_norm = norm_sum / (norm_cnt.max(1) as f64);
    ensure!(
        (3300.0..=4900.0).contains(&avg_norm),
        "average 3-sample |A|={avg_norm:.0} LSB outside 1g window [3300..4900]"
    );
    ensure!(
        max_g <= 250,
        "rest gyro peak={max_g} LSB (>250 LSB; keep controller still on desk)"
    );
    // Detect frozen IMU or neutral fault-recovery placeholder (0, 0, 4096, 0, 0, 0)
    // in the same tail window used for gravity and rest-gyro checks.
    let first = tail[0].imu[0];
    let tail_samples = tail.len() * 3;
    let any_variation = tail.iter().flat_map(|f| f.imu.iter()).any(|s| *s != first);
    if tail_samples >= 6 {
        ensure!(
            any_variation,
            "last {tail_samples} IMU samples are bit-identical A=({},{},{}) G=({},{},{}) — sensor appears frozen or in fault fallback",
            first.ax, first.ay, first.az, first.gx, first.gy, first.gz
        );
    }
    let sample = tail.last().unwrap().imu[2];
    Ok(format!(
        "|A|={avg_norm:.0}LSB, last A=({},{},{}), peak|G|={max_g}LSB",
        sample.ax, sample.ay, sample.az
    ))
}

pub fn run_sw4_color_roundtrip<F>(mut send_subcmd: F) -> Result<()>
where
    F: FnMut(u8, &[u8]) -> Result<Vec<u8>>,
{
    let mut r_args = [0u8; 5];
    r_args[0..4].copy_from_slice(&0x6050u32.to_le_bytes());
    r_args[4] = 13;
    let orig_ack = send_subcmd(0x10, &r_args)?;
    let orig = parse_spi_read_ack(&orig_ack, 0x6050, 13)?.to_vec();

    let probe: [u8; 3] = if orig[0..3] == [0x12, 0x34, 0x56] {
        [0x56, 0x34, 0x12]
    } else {
        [0x12, 0x34, 0x56]
    };

    let mut w_args = [0u8; 8];
    w_args[0..4].copy_from_slice(&0x6050u32.to_le_bytes());
    w_args[4] = 3;
    w_args[5..8].copy_from_slice(&probe);
    let write_res = send_subcmd(0x11, &w_args);

    let verify_res = write_res.and_then(|_| {
        let rb_ack = send_subcmd(0x10, &r_args)?;
        let rb = parse_spi_read_ack(&rb_ack, 0x6050, 13)?;
        ensure!(
            rb[0..3] == probe,
            "SPI 0x6050 write-readback mismatch: wrote {:02X?}, read {:02X?}",
            probe,
            &rb[0..3]
        );
        Ok(())
    });

    // Always restore original 0x6050 body color bytes even if probe write ACK timed out
    let mut restore_args = [0u8; 8];
    restore_args[0..4].copy_from_slice(&0x6050u32.to_le_bytes());
    restore_args[4] = 3;
    restore_args[5..8].copy_from_slice(&orig[0..3]);
    let restore_res = send_subcmd(0x11, &restore_args).and_then(|_| {
        let rb_ack = send_subcmd(0x10, &r_args)?;
        let rb = parse_spi_read_ack(&rb_ack, 0x6050, 13)?;
        ensure!(
            rb[0..3] == orig[0..3],
            "failed to restore original 0x6050 color {:02X?} (got {:02X?})",
            &orig[0..3],
            &rb[0..3]
        );
        Ok(())
    });

    verify_res?;
    restore_res
}

pub fn run_switch_suite(opts: &SwitchOptions) -> Result<SuiteReport> {
    let mut sess = SwitchSession::open_with_guard(opts.transport, opts.test_spi_write)?;
    let transport_label = sess.transport_label.clone();
    let mut rpt = SuiteReport::new("switch", &transport_label);

    rpt.record_pass(
        "SW1",
        "Switch Pro HID Discovery",
        format!("Opened {transport_label}"),
        0,
    );

    // SW2: USB Handshake (skipped on BT)
    if sess.is_usb {
        rpt.run_check("SW2", "USB 0x80/0x81 Handshake & Stream Start", || {
            let r1 = sess
                .usb_cmd80(0x01, true)?
                .ok_or_else(|| anyhow!("missing 0x81/01 reply"))?;
            ensure!(
                r1.len() >= 10 && r1[3] == 0x03,
                "0x81/01 type byte expected 0x03 (Pro), got 0x{:02X}",
                r1.get(3).copied().unwrap_or(0)
            );
            let mac_str = format!(
                "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
                r1[9], r1[8], r1[7], r1[6], r1[5], r1[4]
            );
            let _r2 = sess.usb_cmd80(0x02, true)?;
            sess.usb_cmd80(0x04, false)?;
            thread::sleep(Duration::from_millis(25));
            Ok(format!("0x80 0x01/0x02/0x04 OK, USB MAC={mac_str}"))
        });
    } else {
        rpt.record_skip(
            "SW2",
            "USB 0x80/0x81 Handshake",
            "Skipped on Bluetooth transport (USB-only framing)",
        );
    }

    // SW3: Device Info 0x02
    rpt.run_check("SW3", "Subcmd 0x02 Device Info (v3.48)", || {
        let ack = sess.send_subcmd(0x02, &[])?;
        let info = parse_device_info_ack(&ack)?;
        ensure!(
            info.fw_major == 0x03 && info.fw_minor == 0x48,
            "expected FW 3.48 (0x03.0x48), got {:02X}.{:02X}",
            info.fw_major,
            info.fw_minor
        );
        ensure!(
            info.device_type == 0x03,
            "expected device_type=0x03 (Pro Controller), got 0x{:02X}",
            info.device_type
        );
        ensure!(
            info.mac_be.iter().any(|&b| b != 0),
            "Device Info MAC is all zeros"
        );
        Ok(format!(
            "FW={:X}.{:02X} type=0x{:02X}(Pro) MAC={}",
            info.fw_major,
            info.fw_minor,
            info.device_type,
            info.mac_string()
        ))
    });

    // SW4: Virtual SPI Flash reads
    rpt.run_check("SW4", "Subcmd 0x10 Virtual SPI Flash Reads", || {
        let queries: [(u32, u8, &str); 5] = [
            (0x6020, 24, "IMUCal"),
            (0x603D, 25, "StickCal"),
            (0x6050, 13, "Colors"),
            (0x8010, 22, "UserStick"),
            (0x8026, 26, "UserIMU"),
        ];
        let mut summaries = Vec::with_capacity(5);
        let mut stick_cal_603d: Option<Vec<u8>> = None;
        let mut colors_6050: Option<Vec<u8>> = None;
        for (addr, len, name) in queries {
            let mut args = [0u8; 5];
            args[0..4].copy_from_slice(&addr.to_le_bytes());
            args[4] = len;
            let ack = sess.send_subcmd(0x10, &args)?;
            let data = parse_spi_read_ack(&ack, addr, len)?;
            ensure!(
                !data.is_empty(),
                "empty SPI payload for {name} @0x{addr:04X}"
            );
            if addr == 0x603D {
                stick_cal_603d = Some(data.to_vec());
            } else if addr == 0x6050 {
                colors_6050 = Some(data.to_vec());
            }
            summaries.push(format!("{name}@0x{addr:04X}({len}B)"));
        }
        if let (Some(sc), Some(col)) = (stick_cal_603d.as_ref(), colors_6050.as_ref()) {
            ensure!(
                sc.len() >= 25 && col.len() >= 6 && sc[19..25] == col[0..6],
                "SPI 0x603D[19..25] ({:02X?}) does not match live 0x6050[0..6] ({:02X?})",
                &sc[19..sc.len().min(25)],
                &col[..col.len().min(6)]
            );
        }
        if opts.test_spi_write {
            run_sw4_color_roundtrip(|sub, args| sess.send_subcmd(sub, args))?;
            summaries.push("0x6050-rw-restore=OK".into());
        }
        Ok(summaries.join(", "))
    });

    // SW5: Mode 0x30 + IMU ON + Rumble ON
    rpt.run_check("SW5", "Enable Mode 0x30, IMU & HD Rumble", || {
        let a_mode = sess.send_subcmd(0x03, &[0x30])?;
        ensure!(a_mode[13] == 0x80, "0x03 0x30 ACK byte != 0x80");
        let a_imu = sess.send_subcmd(0x40, &[0x01])?;
        ensure!(a_imu[13] == 0x80, "0x40 0x01 ACK byte != 0x80");
        let a_rmb = sess.send_subcmd(0x48, &[0x01])?;
        ensure!(a_rmb[13] == 0x80, "0x48 0x01 ACK byte != 0x80");
        Ok("0x03->0x30, 0x40->ON, 0x48->ON all ACKed".into())
    });

    // Collect 0x30 stream for 1.2s for SW6 & SW7
    let mut frames: Vec<SwitchReport30> = Vec::with_capacity(200);
    let stream_t0 = Instant::now();
    let stream_dur = Duration::from_millis(1200);
    while stream_t0.elapsed() < stream_dur {
        if let Ok(Some(raw)) = sess.read_report(30) {
            if raw.len() >= 49 && raw[0] == 0x30 {
                if let Ok(parsed) = SwitchReport30::parse(&raw) {
                    frames.push(parsed);
                }
            }
        }
    }
    let elapsed_s = stream_t0.elapsed().as_secs_f64();

    // SW6: Streaming rate, timer_cnt progression, rest sticks & zero phantom buttons
    rpt.run_check("SW6", "0x30 Stream Rate, Timer & Rest State", || {
        ensure!(
            frames.len() >= 30,
            "too few 0x30 frames received ({} in {:.2}s)",
            frames.len(),
            elapsed_s
        );
        let hz = (frames.len() as f64) / elapsed_s;
        ensure!(
            hz >= 40.0,
            "0x30 polling rate {hz:.1}Hz below 40Hz minimum"
        );

        let mut dup_timers = 0usize;
        let mut back_jumps = 0usize;
        for w in frames.windows(2) {
            let d = w[1].timer_cnt.wrapping_sub(w[0].timer_cnt);
            if d == 0 {
                dup_timers += 1;
            } else if d > 64 {
                back_jumps += 1;
            }
        }
        ensure!(
            back_jumps == 0,
            "timer_cnt moved backwards {back_jumps} time(s)"
        );
        ensure!(
            dup_timers <= frames.len() / 20,
            "excessive duplicate timer_cnt frames ({dup_timers}/{})",
            frames.len()
        );

        let last = frames.last().unwrap();
        if !opts.allow_pressed {
            let pressed = last.pressed_buttons();
            ensure!(
                pressed.is_empty(),
                "Phantom button(s) held at rest: {:?}",
                pressed
            );
            for (name, val) in [
                ("LX", last.lx),
                ("LY", last.ly),
                ("RX", last.rx),
                ("RY", last.ry),
            ] {
                ensure!(
                    (1200..=2900).contains(&val),
                    "Switch 12-bit {name}={val} outside centered rest [1200..2900]"
                );
            }
        }
        Ok(format!(
            "{} frames ({hz:.1}Hz), dup_ts={dup_timers}, sticks=({},{},{},{}), vib_ack=0x{:02X}",
            frames.len(),
            last.lx,
            last.ly,
            last.rx,
            last.ry,
            last.vib_ack
        ))
    });

    // SW7: 6-Axis IMU 3-sample gravity, rest gyro & live sensor variation check
    rpt.run_check("SW7", "6-Axis IMU 3-Sample Gravity & Noise", || {
        evaluate_sw7_imu_frames(&frames)
    });

    // SW8: HD Rumble brief pulse + neutral stop
    if opts.skip_rumble {
        rpt.record_skip("SW8", "HD Rumble Pulse & Neutral Stop", "--skip-rumble set");
    } else {
        rpt.run_check("SW8", "HD Rumble Pulse & Neutral Stop", || {
            let guard = RumbleStopGuard { sess: &mut sess };
            guard.sess.send_rumble(RUMBLE_PULSE)?;
            thread::sleep(Duration::from_millis(180));
            guard.sess.send_rumble(RUMBLE_NEUTRAL)?;
            drop(guard);
            Ok("Sent 180ms 0x10 HD Rumble pulse + neutral stop".into())
        });
    }

    // SW9: Optional 0x31 NFC/MCU check (BT/USB 362B report + guaranteed 0x30 restore)
    if opts.test_nfc {
        let t0 = Instant::now();
        let is_usb = sess.is_usb;
        let sess_cell = std::cell::RefCell::new(&mut sess);
        let verdict = run_sw9_nfc_check(
            is_usb,
            |sub, args| sess_cell.borrow_mut().send_subcmd(sub, args),
            |ms| sess_cell.borrow_mut().read_report(ms),
            Duration::from_millis(800),
        );
        let dur_ms = t0.elapsed().as_millis() as u64;
        match verdict {
            Sw9Verdict::Pass(msg) => {
                rpt.record_pass("SW9", "NFC/MCU Report 0x31 & CRC8-SMBUS", msg, dur_ms);
            }
            Sw9Verdict::Skip(msg) => {
                rpt.record_skip("SW9", "NFC/MCU Report 0x31 & CRC8-SMBUS", msg);
            }
            Sw9Verdict::Fail(msg) => {
                rpt.record_fail("SW9", "NFC/MCU Report 0x31 & CRC8-SMBUS", msg, dur_ms);
            }
        }
    } else {
        rpt.record_skip(
            "SW9",
            "NFC/MCU Report 0x31",
            "Pass --test-nfc to include 0x31 MCU/NFC verification",
        );
    }

    Ok(rpt)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_switch_report30_sticks_buttons_and_imu() {
        let mut raw = [0u8; 49];
        raw[0] = 0x30;
        raw[1] = 0x42;
        raw[2] = 0x91;
        raw[3] = (1 << 3) | (1 << 7); // A + ZR
        raw[4] = 0x80 | (1 << 0) | (1 << 1); // MINUS + PLUS
        raw[5] = 1 << 1; // UP
        // Pack LX=2048 (0x800), LY=1024 (0x400)
        raw[6] = 0x00;
        raw[7] = 0x08;
        raw[8] = 0x40;
        // Pack RX=3000 (0xBB8), RY=512 (0x200)
        raw[9] = 0xB8;
        raw[10] = 0x0B;
        raw[11] = 0x20;
        raw[12] = 0x09;
        // Sample 2: az = +4096 (0x1000)
        let base = 13 + 2 * 12;
        raw[base + 4..base + 6].copy_from_slice(&4096i16.to_le_bytes());

        let rep = SwitchReport30::parse(&raw).unwrap();
        assert_eq!(rep.timer_cnt, 0x42);
        assert_eq!(rep.lx, 2048);
        assert_eq!(rep.ly, 1024);
        assert_eq!(rep.rx, 3000);
        assert_eq!(rep.ry, 512);
        assert_eq!(rep.imu[2].az, 4096);
        assert!((rep.imu[2].accel_norm() - 4096.0).abs() < 0.01);
        let btns = rep.pressed_buttons();
        assert_eq!(btns, vec!["A", "ZR", "MINUS", "PLUS", "UP"]);
    }

    #[test]
    fn parse_device_info_and_spi_read_acks() {
        let mut ack = [0u8; 64];
        ack[0] = 0x21;
        ack[13] = 0x82;
        ack[14] = 0x02;
        ack[15] = 0x03;
        ack[16] = 0x48;
        ack[17] = 0x03;
        ack[18] = 0x02;
        ack[19..25].copy_from_slice(&[0xAA, 0xBB, 0x58, 0x11, 0x22, 0x33]);
        let info = parse_device_info_ack(&ack).unwrap();
        assert_eq!(info.fw_major, 0x03);
        assert_eq!(info.fw_minor, 0x48);
        assert_eq!(info.mac_string(), "AA:BB:58:11:22:33");

        let mut spi = [0u8; 64];
        spi[0] = 0x21;
        spi[13] = 0x90;
        spi[14] = 0x10;
        spi[15..19].copy_from_slice(&0x6050u32.to_le_bytes());
        spi[19] = 13;
        spi[20..33].copy_from_slice(&[0x32; 13]);
        let payload = parse_spi_read_ack(&spi, 0x6050, 13).unwrap();
        assert_eq!(payload, vec![0x32; 13]);
    }

    #[test]
    fn crc8_smbus_matches_standard_check_vector() {
        assert_eq!(crc8_smbus(b"123456789"), 0xF4);
    }

    #[test]
    fn sw9_nfc_verdict_blocks_usb_false_pass_and_restore_failure() {
        // USB missing 362B 0x31 report MUST return Skip (NEVER false Pass!)
        assert!(matches!(
            evaluate_sw9_nfc(true, true, false, false, true, true),
            Sw9Verdict::Skip(_)
        ));
        // USB bad 0x31 CRC MUST Fail!
        assert!(matches!(
            evaluate_sw9_nfc(true, true, true, false, true, true),
            Sw9Verdict::Fail(_)
        ));
        // Failed 0x03->0x30 or 0x22->0x00 restore MUST Fail (never claim restored 0x30!)
        assert!(matches!(
            evaluate_sw9_nfc(true, true, true, true, true, false),
            Sw9Verdict::Fail(_)
        ));
        assert!(matches!(
            evaluate_sw9_nfc(true, true, false, false, false, true),
            Sw9Verdict::Fail(_)
        ));
        // Valid 362B 0x31 + valid CRC + valid restore -> Pass on both USB and BT
        assert!(matches!(
            evaluate_sw9_nfc(true, true, true, true, true, true),
            Sw9Verdict::Pass(_)
        ));
        assert!(matches!(
            evaluate_sw9_nfc(false, true, true, true, true, true),
            Sw9Verdict::Pass(_)
        ));
        // BT missing 362B 0x31 MUST Fail
        assert!(matches!(
            evaluate_sw9_nfc(false, true, false, false, true, true),
            Sw9Verdict::Fail(_)
        ));

        // Mid-flow 0x21 timeout MUST STILL send 0x22 [0x00] and 0x03 [0x30] to restore controller state!
        let mut mode: u8 = 0x30;
        let mut mcu_on = false;
        let mut log_cmds: Vec<(u8, Vec<u8>)> = Vec::new();
        let v = run_sw9_nfc_check(
            false,
            |sub, args| {
                log_cmds.push((sub, args.to_vec()));
                if sub == 0x21 {
                    anyhow::bail!("simulated 0x21 timeout");
                }
                if sub == 0x03 && !args.is_empty() {
                    mode = args[0];
                } else if sub == 0x22 && !args.is_empty() {
                    mcu_on = args[0] != 0;
                }
                let mut ack = vec![0u8; 49];
                ack[0] = 0x21;
                ack[13] = 0x80;
                ack[14] = sub;
                Ok(ack)
            },
            |_ms| Ok(None),
            Duration::from_millis(20),
        );
        assert!(matches!(v, Sw9Verdict::Fail(_)));
        assert_eq!(mode, 0x30, "controller left stuck in 0x31 after mid-flow 0x21 timeout!");
        assert!(!mcu_on, "MCU left enabled after mid-flow 0x21 timeout!");
        assert_eq!(
            log_cmds,
            vec![
                (0x03, vec![0x31]),
                (0x22, vec![0x01]),
                (0x21, vec![0x21, 0x00, 0x04]),
                (0x22, vec![0x00]),
                (0x03, vec![0x30]),
            ]
        );
    }

    #[test]
    fn sw7_rejects_frozen_fault_placeholder_and_sw4_roundtrip_catches_shadowed_colors() {
        let mk_frame = |s: ImuSample| SwitchReport30 {
            timer_cnt: 0,
            bat_conn: 0x80,
            b3: 0,
            b4: 0,
            b5: 0,
            lx: 2048,
            ly: 2048,
            rx: 2048,
            ry: 2048,
            vib_ack: 0,
            imu: [s, s, s],
        };
        let fault = ImuSample { ax: 0, ay: 0, az: 4096, gx: 0, gy: 0, gz: 0 };
        let frozen_frames = vec![mk_frame(fault); 10];
        assert!(
            evaluate_sw7_imu_frames(&frozen_frames).is_err(),
            "SW7 must reject bit-identical fault placeholder frames!"
        );

        // Stuck nonzero gyro transitioning into a frozen tail fault fallback must also fail
        let stuck = ImuSample { ax: 0, ay: 0, az: 4096, gx: 0, gy: 0, gz: 500 };
        let mut mid_freeze = vec![mk_frame(stuck); 15];
        mid_freeze.extend(vec![mk_frame(fault); 10]);
        assert!(
            evaluate_sw7_imu_frames(&mid_freeze).is_err(),
            "SW7 must reject captures whose tail settled into a frozen fault placeholder!"
        );

        let mut live_frames = frozen_frames.clone();
        live_frames[5].imu[1].az = 4094;
        live_frames[5].imu[1].gz = 2;
        assert!(evaluate_sw7_imu_frames(&live_frames).is_ok());

        // SW4 write-readback-restore catches shadowed 0x6050 returning hardcoded 0x32
        let shadowed = run_sw4_color_roundtrip(|sub, args| {
            let mut ack = vec![0u8; 49];
            ack[0] = 0x21;
            ack[13] = if sub == 0x10 { 0x90 } else { 0x80 };
            ack[14] = sub;
            if sub == 0x10 {
                ack[15..20].copy_from_slice(&args[0..5]);
                ack[20..33].copy_from_slice(&[0x32; 13]);
            }
            Ok(ack)
        });
        assert!(shadowed.is_err(), "SW4 roundtrip must fail when 0x6050 ignores writes");

        // Dropped ACK on probe write must still attempt restore of original color
        let mut mem_timeout = [0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0x00];
        let mut writes = 0usize;
        let dropped = run_sw4_color_roundtrip(|sub, args| {
            let mut ack = vec![0u8; 49];
            ack[0] = 0x21;
            ack[13] = if sub == 0x10 { 0x90 } else { 0x80 };
            ack[14] = sub;
            if sub == 0x10 {
                ack[15..20].copy_from_slice(&args[0..5]);
                ack[20..33].copy_from_slice(&mem_timeout);
                Ok(ack)
            } else if sub == 0x11 && args.len() >= 8 {
                mem_timeout[0..3].copy_from_slice(&args[5..8]);
                writes += 1;
                if writes == 1 {
                    anyhow::bail!("simulated dropped 0x11 ACK after device write");
                }
                Ok(ack)
            } else {
                Ok(ack)
            }
        });
        assert!(dropped.is_err());
        assert_eq!(
            &mem_timeout[0..3],
            &[0xAA, 0xBB, 0xCC],
            "SW4 must restore original 0x6050 color even when probe write ACK times out"
        );

        let mut mem = [0x32u8; 13];
        let live = run_sw4_color_roundtrip(|sub, args| {
            let mut ack = vec![0u8; 49];
            ack[0] = 0x21;
            ack[13] = if sub == 0x10 { 0x90 } else { 0x80 };
            ack[14] = sub;
            if sub == 0x10 {
                ack[15..20].copy_from_slice(&args[0..5]);
                ack[20..33].copy_from_slice(&mem);
            } else if sub == 0x11 && args.len() >= 8 {
                mem[0..3].copy_from_slice(&args[5..8]);
            }
            Ok(ack)
        });
        assert!(live.is_ok());
        assert_eq!(mem, [0x32u8; 13], "SW4 roundtrip must restore original 0x6050 colors");
    }
}
