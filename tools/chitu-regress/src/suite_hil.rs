// SPDX-License-Identifier: GPL-3.0-or-later
//! Suite 1: Hardware-In-the-Loop (HIL) 8-Item Release Qualification Gate over USB CDC (`1209:5242`).
//!
//! Mirrors & extends `tools/hil_gate.py` with native RAII serial I/O and structured reports:
//!   G1. Clock & 1000 Hz Timer0 Accuracy (CPU=96MHz, LSB=32MHz, drift < 6%)
//!   G2. Factory NVRAM & Clean Config Store (MAC, VM37/38/92=OK, RemapStd=identity, turbo=0)
//!   G3. WS2812 PA7 Reset & BT Sniff IRQ Window (pa7 >= 300 us, irq <= 45 us)
//!   G4. Shared Bus & GPIO Idle Electrical State (PA7=1, PA8=0, PB6=1, PB7=1, PA2=1, MFRC522)
//!   G5. Button Matrix Zero-Phantom Soak (8 scans: low14=0x0000, RawBtns=[none])
//!   G6. External 12-bit Hall Stick ADC Stability (valid=1, err_delta=0, ok_delta>=200, centered)
//!   G7. 6-Axis IMU (SC7I22) 200 Hz Rate & Gravity Vector (180..220 Hz, err=0, |A|~4096)
//!   G8. Dual-Mode Bluetooth Stack & Switch Sniff Health (init_ok=1, BondFlash=1, drop=0)

use crate::cdc::{resolve_cdc_port, CdcClient};
use crate::report::SuiteReport;
use anyhow::{anyhow, bail, ensure, Context, Result};
use regex::Regex;
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct HilOptions {
    pub port: Option<String>,
    pub require_edr_conn: bool,
    pub arm_edr_conn: bool,
}

#[derive(Debug, Clone)]
pub struct HilSnapshot {
    pub info0: String,
    pub info1: String,
    pub dt_wall_ms: f64,
    pub cfg: String,
    pub gpio: String,
    pub nfc: String,
    pub inputs: Vec<String>,
    pub imu: String,
    pub bt0: String,
    pub bt1: Option<String>,
    pub require_edr_conn: bool,
}

fn find_u64(pattern: &str, text: &str, radix: u32) -> Result<u64> {
    let re = Regex::new(pattern).with_context(|| format!("invalid regex {pattern}"))?;
    let cap = re
        .captures(text)
        .and_then(|c| c.get(1))
        .ok_or_else(|| anyhow!("pattern `{pattern}` not found in response"))?;
    u64::from_str_radix(cap.as_str(), radix)
        .with_context(|| format!("parsing `{}` with radix {radix}", cap.as_str()))
}

fn parse_imu_cal_sample(text: &str) -> Result<(i32, i32, i32, i32, i32, i32)> {
    let re = Regex::new(
        r"Cal Sample:\s*A=\((-?\d+),(-?\d+),(-?\d+)\)\s*G=\((-?\d+),(-?\d+),(-?\d+)\)",
    )?;
    let cap = re
        .captures(text)
        .ok_or_else(|| anyhow!("could not parse `Cal Sample: A=(...) G=(...)` in IMU output"))?;
    let p = |i: usize| -> Result<i32> {
        cap.get(i)
            .unwrap()
            .as_str()
            .parse::<i32>()
            .context("parsing signed IMU axis")
    };
    Ok((p(1)?, p(2)?, p(3)?, p(4)?, p(5)?, p(6)?))
}

pub fn eval_g1_clock(snap: &HilSnapshot) -> Result<String> {
    let cpu = find_u64(r"CPU=(\d+)MHz", &snap.info1, 10)?;
    let lsb = find_u64(r"LSB=(\d+)MHz", &snap.info1, 10)?;
    let up0 = find_u64(r"Uptime ms\s*:\s*(\d+)", &snap.info0, 10)?;
    let ir0 = find_u64(r"timer0_irq=(\d+)", &snap.info0, 10)?;
    let up1 = find_u64(r"Uptime ms\s*:\s*(\d+)", &snap.info1, 10)?;
    let ir1 = find_u64(r"timer0_irq=(\d+)", &snap.info1, 10)?;

    ensure!(
        cpu == 96 && lsb == 32,
        "expected CPU=96MHz / LSB=32MHz, got {cpu}/{lsb}MHz"
    );
    let d_up = up1.saturating_sub(up0);
    let d_ir = ir1.saturating_sub(ir0);
    ensure!(
        d_up.abs_diff(d_ir) <= 1,
        "uptime delta ({d_up}) vs timer0_irq delta ({d_ir}) mismatch"
    );
    ensure!(
        snap.dt_wall_ms > 200.0,
        "invalid wall-clock interval {:.1}ms",
        snap.dt_wall_ms
    );
    let ratio = (d_up as f64) / snap.dt_wall_ms;
    ensure!(
        (0.94..=1.06).contains(&ratio),
        "Timer0 rate ratio {ratio:.3} outside 1000Hz +/-6%"
    );
    Ok(format!(
        "CPU={cpu}MHz LSB={lsb}MHz dt={d_up}ms/{:.0}ms (ratio={ratio:.3})",
        snap.dt_wall_ms
    ))
}

pub fn eval_g2_nvram_cfg(snap: &HilSnapshot) -> Result<String> {
    ensure!(
        snap.info1.contains("VM37=OK VM38=OK VM92=OK"),
        "Factory VM37/VM38/VM92 calibration missing"
    );
    ensure!(
        !snap.info1.contains("MAC=INVALID"),
        "Factory MAC reported INVALID"
    );
    ensure!(
        find_u64(r"rdy=(\d+)", &snap.cfg, 10)? == 1,
        "CfgStore not ready (rdy != 1)"
    );
    ensure!(
        find_u64(r"err=(\d+)", &snap.cfg, 10)? == 0,
        "CfgStore reports Flash write errors (err != 0)"
    );
    ensure!(
        snap.cfg.contains("RemapStd  : identity"),
        "Non-identity standard button remap stored in Flash (run `cfg reset-remap`)"
    );
    ensure!(
        snap.cfg.contains("turbo_en=0"),
        "Stale Turbo enabled in Flash (turbo_en != 0)"
    );
    ensure!(
        snap.cfg.contains("macro_steps=(0,0,5)") || snap.cfg.contains("macro_steps=(0,0,0)"),
        "Unexpected Macro steps in Flash (expected factory default (0,0,5) or cleared (0,0,0))"
    );
    Ok("MAC+VM37/38/92=OK, CfgStore=clean, RemapStd=identity, turbo=0, macro=default".into())
}

pub fn eval_g3_led_timing(snap: &HilSnapshot) -> Result<String> {
    let pa7_us = find_u64(r"pa7=(\d+)us", &snap.info1, 10)?;
    let irq_us = find_u64(r"irq=(\d+)us", &snap.info1, 10)?;
    ensure!(
        pa7_us >= 300,
        "PA7 LOW={pa7_us}us (<300us WS2812B-V5 reset spec -> risks white/color LED glitches)"
    );
    ensure!(
        irq_us <= 45,
        "IRQ-off={irq_us}us (>45us -> risks delaying Switch T=8 5ms Sniff correlator)"
    );
    Ok(format!(
        "pa7_low={pa7_us}us (>=300us WS2812 reset), irq_off={irq_us}us (<=45us Sniff safe)"
    ))
}

pub fn eval_g4_gpio_bus(snap: &HilSnapshot) -> Result<String> {
    let pa_in = find_u64(r"PORTA\s+IN=0x([0-9A-Fa-f]+)", &snap.gpio, 16)?;
    let pa_out = find_u64(
        r"PORTA\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x([0-9A-Fa-f]+)",
        &snap.gpio,
        16,
    )?;
    let pa_dir = find_u64(
        r"PORTA\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x[0-9A-Fa-f]+\s+DIR=0x([0-9A-Fa-f]+)",
        &snap.gpio,
        16,
    )?;
    let pb_in = find_u64(r"PORTB\s+IN=0x([0-9A-Fa-f]+)", &snap.gpio, 16)?;
    let pb_out = find_u64(
        r"PORTB\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x([0-9A-Fa-f]+)",
        &snap.gpio,
        16,
    )?;
    let pb_dir = find_u64(
        r"PORTB\s+IN=0x[0-9A-Fa-f]+\s+OUT=0x[0-9A-Fa-f]+\s+DIR=0x([0-9A-Fa-f]+)",
        &snap.gpio,
        16,
    )?;

    ensure!(
        (pa_out & (1 << 7)) != 0 && (pa_dir & (1 << 7)) == 0,
        "PA7 (WS2812 rail) not OUTPUT HIGH"
    );
    ensure!(
        (pa_out & (1 << 8)) == 0 && (pa_dir & (1 << 8)) == 0,
        "PA8 (Dock strip strobe) not OUTPUT LOW"
    );
    ensure!(
        (pb_out & (1 << 6)) != 0 && (pb_dir & (1 << 6)) == 0,
        "PB6 (NFC_CS / MINUS shared rail) not OUTPUT HIGH"
    );
    ensure!(
        (pb_dir & (1 << 7)) != 0 && (pb_in & (1 << 7)) != 0,
        "PB7 (PLUS / IMU_SCL) not INPUT HIGH"
    );
    ensure!(
        (pa_dir & (1 << 2)) != 0 && (pa_in & (1 << 2)) != 0,
        "PA2 (CAPTURE / NFC_SCK) not INPUT HIGH"
    );
    ensure!(
        find_u64(r"detected=(\d+)", &snap.nfc, 10)? == 1,
        "MFRC522 NFC transceiver not detected"
    );
    ensure!(
        find_u64(r"bus=(\d+)", &snap.nfc, 10)? == 0,
        "Shared SPI/GPIO bus not idle (bus != 0)"
    );
    Ok("PA7=1 PA8=0 PB6(NFC_CS)=1 PB7(+)=1 PA2(CAP)=1 MFRC522=OK(bus=0)".into())
}

pub fn eval_g5_matrix_soak(snap: &HilSnapshot) -> Result<String> {
    ensure!(
        !snap.inputs.is_empty(),
        "no `input` soak samples collected"
    );
    for (idx, inp) in snap.inputs.iter().enumerate() {
        ensure!(
            inp.contains("RawBtns   : [none] -> Mapped: [none] dpad=-"),
            "Phantom button detected at poll #{idx}"
        );
        let low14 = find_u64(r"low14=0x([0-9A-Fa-f]+)", inp, 16)?;
        let high9 = find_u64(r"high9=0x([0-9A-Fa-f]+)", inp, 16)?;
        ensure!(low14 == 0, "low14=0x{low14:04X} != 0 at rest (poll #{idx})");
        ensure!(
            (high9 & !0x0C0) == 0,
            "high9=0x{high9:03X} has non-switch bits at rest (poll #{idx})"
        );
    }
    Ok(format!(
        "{}/{} scans clean (low14=0x0000, zero phantom buttons)",
        snap.inputs.len(),
        snap.inputs.len()
    ))
}

pub fn eval_g6_hall_sticks(snap: &HilSnapshot) -> Result<String> {
    let inp = snap
        .inputs
        .last()
        .ok_or_else(|| anyhow!("no `input` sample for stick evaluation"))?;
    let s_ok0 = find_u64(r"Sticks\s*:\s*valid=\d+\s+ok=(\d+)", &snap.info0, 10)?;
    let s_er0 = find_u64(r"Sticks\s*:\s*valid=\d+\s+ok=\d+\s+err=(\d+)", &snap.info0, 10)?;
    let s_ok1 = find_u64(r"Sticks\s*:\s*valid=\d+\s+ok=(\d+)", &snap.info1, 10)?;
    let s_er1 = find_u64(r"Sticks\s*:\s*valid=\d+\s+ok=\d+\s+err=(\d+)", &snap.info1, 10)?;

    ensure!(
        find_u64(r"StickRaw\s*:\s*valid=(\d+)", inp, 10)? == 1,
        "External 12-bit Hall stick ADC invalid (valid != 1)"
    );
    ensure!(
        s_er1 == s_er0,
        "Hall stick SPI errors increased ({s_er0} -> {s_er1})"
    );
    let ok_delta = s_ok1.saturating_sub(s_ok0);
    ensure!(
        ok_delta >= 200,
        "Hall stick poll count too low (+{ok_delta} frames)"
    );

    let mut centers = Vec::with_capacity(4);
    for ax in ["LX", "LY", "RX", "RY"] {
        let pat = format!(r"StickRaw[^\n]*\b{ax}=(\d+)");
        let v = find_u64(&pat, inp, 10)?;
        ensure!(
            (1200..=2900).contains(&v),
            "Raw {ax}={v} outside nominal Hall rest window [1200..2900]"
        );
        centers.push(format!("{ax}={v}"));
    }
    Ok(format!(
        "ok_delta=+{ok_delta}, err_delta=0, {}",
        centers.join(" ")
    ))
}

pub fn eval_g7_imu(snap: &HilSnapshot) -> Result<String> {
    let i_ok0 = find_u64(r"IMU\s*:[^\n]*ok=(\d+)", &snap.info0, 10)?;
    let i_er0 = find_u64(r"IMU\s*:[^\n]*err=(\d+)", &snap.info0, 10)?;
    let i_ok1 = find_u64(r"IMU\s*:[^\n]*ok=(\d+)", &snap.info1, 10)?;
    let i_er1 = find_u64(r"IMU\s*:[^\n]*err=(\d+)", &snap.info1, 10)?;

    ensure!(
        i_er0 == 0 && i_er1 == 0,
        "IMU I2C errors non-zero ({i_er0} -> {i_er1})"
    );
    let rate_hz = (i_ok1.saturating_sub(i_ok0) as f64) * 1000.0 / snap.dt_wall_ms;
    ensure!(
        (180.0..=220.0).contains(&rate_hz),
        "IMU sample rate {rate_hz:.1}Hz outside 200Hz +/-10%"
    );

    let (ax, ay, az, gx, gy, gz) = parse_imu_cal_sample(&snap.imu)?;
    let g_norm = ((ax as f64).powi(2) + (ay as f64).powi(2) + (az as f64).powi(2)).sqrt();
    ensure!(
        (3400.0..=4800.0).contains(&g_norm),
        "|A|={g_norm:.0} LSB outside 1g window (4096 +/-700)"
    );
    let max_g = gx.abs().max(gy.abs()).max(gz.abs());
    ensure!(
        max_g <= 120,
        "Rest gyro bias too high: ({gx},{gy},{gz}) > 120 LSB"
    );
    Ok(format!(
        "rate={rate_hz:.1}Hz, err=0, |A|={g_norm:.0}LSB, G=({gx},{gy},{gz})"
    ))
}

pub fn eval_g8_bt(snap: &HilSnapshot) -> Result<String> {
    ensure!(
        find_u64(r"started=(\d+)", &snap.bt0, 10)? == 1
            && find_u64(r"init_ok=(\d+)", &snap.bt0, 10)? == 1,
        "Dual-Mode BT stack not initialized (started/init_ok != 1)"
    );
    ensure!(
        find_u64(r"BondFlash\s*:\s*rdy=(\d+)", &snap.bt0, 10)? == 1,
        "BondFlash store not ready"
    );
    let drop0 = find_u64(r"sub=\d+\s+tx=\d+\s+drop=(\d+)", &snap.bt0, 10)?;
    let conn0 = find_u64(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", &snap.bt0, 10)?;

    if snap.require_edr_conn && conn0 != 1 {
        bail!("EDR link not connected while --require-edr-conn was specified");
    }

    if conn0 == 1 {
        let tx0 = find_u64(r"sub=\d+\s+tx=(\d+)", &snap.bt0, 10)?;
        let bt1 = snap
            .bt1
            .as_deref()
            .ok_or_else(|| anyhow!("missing second `bt` sample for 2.5s Sniff soak"))?;
        let conn1 = find_u64(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", bt1, 10)?;
        let tx1 = find_u64(r"sub=\d+\s+tx=(\d+)", bt1, 10)?;
        let drop1 = find_u64(r"sub=\d+\s+tx=\d+\s+drop=(\d+)", bt1, 10)?;
        ensure!(
            conn1 == 1 && drop1 == drop0,
            "EDR link dropped (conn={conn1}) or TX drops increased ({drop0} -> {drop1})"
        );
        let tx_delta = tx1.saturating_sub(tx0);
        ensure!(
            tx_delta >= 100,
            "EDR TX stalled during 2.5s Sniff soak ({tx0} -> {tx1})"
        );
        Ok(format!(
            "EDR conn=1 Sniff soak PASS (tx {tx0}->{tx1}, drop_delta=0)"
        ))
    } else {
        ensure!(drop0 == 0, "EDR TX drop={drop0} while idle");
        Ok("BT Dual-Mode init_ok=1, BondFlash=OK, drop=0".into())
    }
}

pub fn evaluate_hil_snapshot(snap: &HilSnapshot, transport: &str) -> SuiteReport {
    let mut rpt = SuiteReport::new("hil", transport);
    rpt.run_check("G1", "Clock & Timer0 1000Hz", || eval_g1_clock(snap));
    rpt.run_check("G2", "Factory NVRAM & Clean Config", || {
        eval_g2_nvram_cfg(snap)
    });
    rpt.run_check("G3", "WS2812 PA7 Reset & Sniff IRQ Window", || {
        eval_g3_led_timing(snap)
    });
    rpt.run_check("G4", "Shared Bus & GPIO Electrical Idle", || {
        eval_g4_gpio_bus(snap)
    });
    rpt.run_check("G5", "Matrix Zero-Phantom Soak (8x)", || {
        eval_g5_matrix_soak(snap)
    });
    rpt.run_check("G6", "Hall Stick 12-bit SPI Stability", || {
        eval_g6_hall_sticks(snap)
    });
    rpt.run_check("G7", "6-Axis IMU 200Hz & Gravity Vector", || {
        eval_g7_imu(snap)
    });
    rpt.run_check("G8", "Dual-Mode BT & Switch EDR Health", || {
        eval_g8_bt(snap)
    });
    rpt
}

pub fn run_hil_suite(opts: &HilOptions) -> Result<SuiteReport> {
    let port_name = resolve_cdc_port(opts.port.as_deref())?;
    let mut cdc = CdcClient::open(&port_name)?;

    let info0 = cdc.cmd("info", Duration::from_millis(500))?;
    let t0 = Instant::now();
    thread::sleep(Duration::from_millis(1000));
    let info1 = cdc.cmd("info", Duration::from_millis(500))?;
    let dt_wall_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let cfg = cdc.cmd("cfg", Duration::from_millis(500))?;
    let gpio = cdc.cmd("gpio", Duration::from_millis(450))?;
    let nfc = cdc.cmd("nfc", Duration::from_millis(450))?;

    let mut inputs = Vec::with_capacity(8);
    for _ in 0..8 {
        inputs.push(cdc.cmd("input", Duration::from_millis(300))?);
        thread::sleep(Duration::from_millis(25));
    }

    let imu = cdc.cmd("imu", Duration::from_millis(400))?;
    let bt0 = cdc.cmd("bt", Duration::from_millis(500))?;

    let edr_conn0 = find_u64(r"EDR HID\s*:\s*prof=\w+\s+conn=(\d+)", &bt0, 10).unwrap_or(0);
    let bt1 = if edr_conn0 == 1 {
        thread::sleep(Duration::from_millis(2500));
        Some(cdc.cmd("bt", Duration::from_millis(500))?)
    } else {
        if opts.arm_edr_conn {
            let _ = cdc.cmd("bt edr conn", Duration::from_millis(350));
        }
        None
    };

    let snap = HilSnapshot {
        info0,
        info1,
        dt_wall_ms,
        cfg,
        gpio,
        nfc,
        inputs,
        imu,
        bt0,
        bt1,
        require_edr_conn: opts.require_edr_conn,
    };

    Ok(evaluate_hil_snapshot(&snap, &format!("CDC {port_name}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nominal_snapshot() -> HilSnapshot {
        let info0 = "\
Clock     : CPU=96MHz LSB=32MHz timer0_irq=10000
Uptime ms : 10000
NVRAM     : MAC=00:11:22:33:44:55 VM37=OK VM38=OK VM92=OK
LED Timing: pa7=367us irq=30us
Sticks    : valid=1 ok=1000 err=0
IMU       : SC7I22 ok=2000 err=0
"
        .to_string();
        let info1 = "\
Clock     : CPU=96MHz LSB=32MHz timer0_irq=11005
Uptime ms : 11005
NVRAM     : MAC=00:11:22:33:44:55 VM37=OK VM38=OK VM92=OK
LED Timing: pa7=367us irq=30us
Sticks    : valid=1 ok=1500 err=0
IMU       : SC7I22 ok=2201 err=0
"
        .to_string();
        let cfg = "\
CfgStore  : rdy=1 slot=0 gen=3 err=0
RemapStd  : identity
Features  : turbo_en=0 macro_steps=(0,0,5)
"
        .to_string();
        // PA7=OUT HIGH (out bit7=1, dir bit7=0), PA8=OUT LOW (out bit8=0, dir bit8=0),
        // PA2=IN HIGH (dir bit2=1, in bit2=1)
        // PB6=OUT HIGH (out bit6=1, dir bit6=0), PB7=IN HIGH (dir bit7=1, in bit7=1)
        let gpio = "\
PORTA IN=0x0084 OUT=0x0080 DIR=0x0004
PORTB IN=0x00C0 OUT=0x0040 DIR=0x0080
"
        .to_string();
        let nfc = "MFRC522   : detected=1 ver=0x92 rf=0 sim=0 bus=0\n".to_string();
        let inp = "\
RawBtns   : [none] -> Mapped: [none] dpad=-
RawScan   : low14=0x0000 high9=0x080 sw=NS vbus=1 pa0=1
StickRaw  : valid=1 LX=2048 LY=2055 RX=2030 RY=2060
StickNorm : LX=0 LY=0 RX=0 RY=0
"
        .to_string();
        let imu = "Cal Sample: A=(12,-28,4088) G=(5,-3,2)\n".to_string();
        let bt0 = "\
BT Stack  : started=1 init_ok=1 (at 320ms) ev=12 ble_pkt=0
EDR HID   : prof=ns conn=0 cid=0x0000 imu=0 rmb=0 led=0x0 rx=0
EDR EIR   : fec=1 en=1 len=40 pkt=0 ptr=0x00000000 scan=0x00/00 sub=0 tx=0 drop=0 rec=0
BondFlash : rdy=1 load=1 slot=0 gen=2 used=1 dirty=0 ns=none xb=none
"
        .to_string();

        HilSnapshot {
            info0,
            info1,
            dt_wall_ms: 1005.0,
            cfg,
            gpio,
            nfc,
            inputs: vec![inp; 8],
            imu,
            bt0,
            bt1: None,
            require_edr_conn: false,
        }
    }

    #[test]
    fn nominal_hil_snapshot_passes_all_8_gates() {
        let snap = nominal_snapshot();
        let rpt = evaluate_hil_snapshot(&snap, "CDC mock");
        assert!(rpt.all_passed(), "expected 8/8 PASS, got: {:#?}", rpt.checks);
        assert_eq!(rpt.passed, 8);
        assert_eq!(rpt.failed, 0);
    }

    #[test]
    fn fault_injection_catches_ws2812_glitch_and_dirty_remap() {
        let mut snap = nominal_snapshot();
        snap.info1 = snap.info1.replace("pa7=367us", "pa7=11us");
        snap.cfg = snap.cfg.replace("RemapStd  : identity", "RemapStd  : 1 modified");
        assert!(eval_g3_led_timing(&snap).is_err());
        assert!(eval_g2_nvram_cfg(&snap).is_err());
    }

    #[test]
    fn fault_injection_catches_phantom_minus_button_and_edr_drops() {
        let mut snap = nominal_snapshot();
        snap.inputs[3] = snap.inputs[3].replace("low14=0x0000", "low14=0x0100");
        assert!(eval_g5_matrix_soak(&snap).is_err());

        snap.bt0 = snap.bt0.replace("conn=0", "conn=1").replace("tx=0", "tx=100");
        snap.bt1 = Some(snap.bt0.replace("tx=100", "tx=250").replace("drop=0", "drop=1"));
        assert!(eval_g8_bt(&snap).is_err());

        // Xbox-BLE edition prints HOGP `drop=0` BEFORE Classic EDR `sub=... tx=... drop=9`:
        // G8 MUST parse EDR's drop counter and catch the 0 -> 9 increase!
        let mut xble = nominal_snapshot();
        xble.bt0 = "\
BT Stack  : started=1 init_ok=1 (at 320ms) ev=12 ble_pkt=0
HOGP BLE  : h=0x0040 ccc(r1=1 r2=1 r4=1 bat=1) tx=50 drop=0 rd=2 wr=4
EDR HID   : prof=ns conn=1 cid=0x0041 imu=1 rmb=1 led=0x1 rx=10
EDR EIR   : fec=1 en=1 len=40 pkt=0 ptr=0x00000000 scan=0x00/00 sub=4 tx=100 drop=0 rec=0
BondFlash : rdy=1 load=1 slot=0 gen=2 used=1 dirty=0 ns=none xb=none
"
        .to_string();
        xble.bt1 = Some(
            xble.bt0
                .replace("sub=4 tx=100 drop=0", "sub=4 tx=280 drop=9"),
        );
        assert!(eval_g8_bt(&xble).is_err());

        // Factory (0,0,5) and cleared (0,0,0) pass G2; non-default (1,0,5) fails G2
        let mut g2_s = nominal_snapshot();
        assert!(eval_g2_nvram_cfg(&g2_s).is_ok());
        g2_s.cfg = g2_s.cfg.replace("(0,0,5)", "(0,0,0)");
        assert!(eval_g2_nvram_cfg(&g2_s).is_ok());
        g2_s.cfg = g2_s.cfg.replace("(0,0,0)", "(1,0,5)");
        assert!(eval_g2_nvram_cfg(&g2_s).is_err());
    }
}
