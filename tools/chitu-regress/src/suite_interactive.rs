// SPDX-License-Identifier: GPL-3.0-or-later
//! Suite 5: Guided Interactive Human-in-the-Loop Hardware Acceptance Checklist.
//!
//! Works over either:
//!   - Switch Pro HID (`057E:2009`, USB or Bluetooth): real-time 60-125 Hz `0x30` polling
//!   - USB CDC Console (`1209:5242`): direct `input` + `imu` polling (also exposes GL/GR/M/CFG)
//!
//! Verifies:
//!   - All physical buttons individually (enforcing zero phantom crosstalk on other buttons!)
//!   - Explicit simultaneous `MINUS + PLUS` (`-` + `+`) press (PB6/PB7 crosstalk regression)
//!   - Dual Hall stick 4-quadrant 360-degree sweep + clean return to center
//!   - 6-axis IMU Pitch (`gy`), Yaw (`gz`), and Roll (`gx`) response & sign verification

use crate::cdc::{resolve_cdc_port, CdcClient};
use crate::report::SuiteReport;
use crate::suite_switch::{SwitchSession, SwitchTransportPref};
use anyhow::{anyhow, bail, ensure, Result};
use regex::Regex;
use std::collections::BTreeSet;
use std::io::{self, Write};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InteractiveBackendPref {
    Auto,
    Switch,
    Cdc,
}

#[derive(Debug, Clone)]
pub struct InteractiveOptions {
    pub backend: InteractiveBackendPref,
    pub port: Option<String>,
    pub timeout_secs: u64,
    pub skip_sticks: bool,
    pub skip_imu: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct LiveSample {
    pub buttons: BTreeSet<String>,
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
    /// Switch body-frame gyro (+X=Forward, +Y=Left, +Z=Up): gx=Roll, gy=Pitch, gz=Yaw.
    pub gx: i16,
    pub gy: i16,
    pub gz: i16,
}

enum InteractiveSource {
    Switch(SwitchSession),
    Cdc(CdcClient),
}

impl InteractiveSource {
    fn open(pref: InteractiveBackendPref, port: Option<&str>) -> Result<(Self, String, bool)> {
        match pref {
            InteractiveBackendPref::Switch => Self::open_switch(),
            InteractiveBackendPref::Cdc => Self::open_cdc(port),
            InteractiveBackendPref::Auto => {
                if let Ok(sw) = Self::open_switch() {
                    Ok(sw)
                } else {
                    Self::open_cdc(port)
                }
            }
        }
    }

    fn open_switch() -> Result<(Self, String, bool)> {
        let mut sess = SwitchSession::open(SwitchTransportPref::Auto)?;
        sess.ensure_full_mode_ready()?;
        let label = format!("Interactive via {}", sess.transport_label);
        Ok((Self::Switch(sess), label, false))
    }

    fn open_cdc(port: Option<&str>) -> Result<(Self, String, bool)> {
        let p = resolve_cdc_port(port)?;
        let cdc = CdcClient::open(&p)?;
        let label = format!("Interactive via CDC {p}");
        Ok((Self::Cdc(cdc), label, true))
    }

    fn poll(&mut self, need_imu: bool) -> Result<LiveSample> {
        match self {
            Self::Switch(sess) => {
                let rep = sess.read_report30(Duration::from_millis(250))?;
                let mut buttons = BTreeSet::new();
                for b in rep.pressed_buttons() {
                    buttons.insert(b.to_string());
                }
                let norm = |u: u16| -> f32 { ((u as f32) - 2048.0) / 1800.0 };
                let s = rep.imu[2];
                Ok(LiveSample {
                    buttons,
                    lx: norm(rep.lx),
                    ly: norm(rep.ly),
                    rx: norm(rep.rx),
                    ry: norm(rep.ry),
                    gx: s.gx,
                    gy: s.gy,
                    gz: s.gz,
                })
            }
            Self::Cdc(cdc) => {
                let inp = cdc.cmd("input", Duration::from_millis(160))?;
                let imu_txt = if need_imu {
                    Some(cdc.cmd("imu", Duration::from_millis(160))?)
                } else {
                    None
                };
                parse_cdc_live_sample(&inp, imu_txt.as_deref())
            }
        }
    }
}

pub fn parse_cdc_live_sample(inp: &str, imu_txt: Option<&str>) -> Result<LiveSample> {
    let mut sample = LiveSample::default();

    let re_btns = Regex::new(r"RawBtns\s*:\s*\[([^\]]*)\][^\n]*dpad=([A-Z-]+)")?;
    if let Some(cap) = re_btns.captures(inp) {
        let raw_list = cap.get(1).unwrap().as_str().trim();
        for tok in raw_list.split_whitespace() {
            let canon = match tok {
                "none" => continue,
                "-" => "MINUS",
                "+" => "PLUS",
                "CAP" => "CAPTURE",
                other => other,
            };
            sample.buttons.insert(canon.to_string());
        }
        let dpad = cap.get(2).unwrap().as_str();
        if dpad.contains('N') {
            sample.buttons.insert("UP".to_string());
        }
        if dpad.contains('S') {
            sample.buttons.insert("DOWN".to_string());
        }
        if dpad.contains('W') {
            sample.buttons.insert("LEFT".to_string());
        }
        if dpad.contains('E') {
            sample.buttons.insert("RIGHT".to_string());
        }
    }

    let re_stick = Regex::new(r"StickNorm\s*:\s*LX=(-?\d+)\s+LY=(-?\d+)\s+RX=(-?\d+)\s+RY=(-?\d+)")?;
    if let Some(cap) = re_stick.captures(inp) {
        let p = |i: usize| -> f32 {
            cap.get(i)
                .unwrap()
                .as_str()
                .parse::<f32>()
                .unwrap_or(0.0)
                / 32768.0
        };
        sample.lx = p(1);
        sample.ly = p(2);
        sample.rx = p(3);
        sample.ry = p(4);
    }

    if let Some(imu) = imu_txt {
        let re_imu = Regex::new(
            r"Cal Sample:\s*A=\((-?\d+),(-?\d+),(-?\d+)\)\s*G=\((-?\d+),(-?\d+),(-?\d+)\)",
        )?;
        if let Some(cap) = re_imu.captures(imu) {
            let g = |i: usize| -> i16 { cap.get(i).unwrap().as_str().parse::<i32>().unwrap_or(0).clamp(-32768, 32767) as i16 };
            let moba_gx = g(4);
            let moba_gy = g(5);
            let moba_gz = g(6);
            // Rotate Pro2-HD PCB frame (+X=Right,+Y=Forward,+Z=Up) -> Switch body frame (+X=Forward,+Y=Left,+Z=Up)
            sample.gx = moba_gy;
            sample.gy = moba_gx.saturating_neg();
            sample.gz = moba_gz;
        }
    }

    Ok(sample)
}

fn wait_for_release(src: &mut InteractiveSource, timeout: Duration) -> Result<()> {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        let s = src.poll(false)?;
        if s.buttons.is_empty() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(15));
    }
    Ok(())
}

fn verify_button_combo(
    src: &mut InteractiveSource,
    prompt_label: &str,
    expected: &[&str],
    timeout: Duration,
) -> Result<String> {
    let _ = wait_for_release(src, Duration::from_secs(2));
    print!(
        "  >> Press and release [{}] (timeout {}s)... ",
        prompt_label,
        timeout.as_secs()
    );
    let _ = io::stdout().flush();

    let target: BTreeSet<String> = expected.iter().map(|s| (*s).to_string()).collect();
    let deadline = Instant::now() + timeout;
    let mut saw_extra: Option<BTreeSet<String>> = None;

    while Instant::now() < deadline {
        let s = src.poll(false)?;
        if s.buttons == target {
            println!("OK!");
            let _ = wait_for_release(src, Duration::from_secs(2));
            return Ok(format!("Detected exact {:?} with zero crosstalk", expected));
        }
        // Track crosstalk if expected button was seen together with unexpected extra keys
        if !s.buttons.is_empty() && target.is_subset(&s.buttons) && s.buttons.len() > target.len() {
            saw_extra = Some(s.buttons);
        }
        thread::sleep(Duration::from_millis(10));
    }

    println!("TIMEOUT!");
    if let Some(extra) = saw_extra {
        bail!(
            "Crosstalk detected while pressing {prompt_label}: saw {:?} instead of {:?}",
            extra,
            target
        );
    }
    bail!("Timed out waiting for [{prompt_label}]")
}

fn verify_stick_sweep(
    src: &mut InteractiveSource,
    side: &str,
    is_left: bool,
    timeout: Duration,
) -> Result<String> {
    println!(
        "  >> Rotate {} Stick 360 deg full circle, then release to center (timeout {}s)...",
        side,
        timeout.as_secs()
    );
    let deadline = Instant::now() + timeout;
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
    let mut swept = false;

    while Instant::now() < deadline {
        let s = src.poll(false)?;
        let (x, y) = if is_left { (s.lx, s.ly) } else { (s.rx, s.ry) };
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);

        if min_x <= -0.75 && max_x >= 0.75 && min_y <= -0.75 && max_y >= 0.75 {
            swept = true;
            if x.abs() <= 0.25 && y.abs() <= 0.25 {
                return Ok(format!(
                    "{side} sweep X=[{min_x:.2}..{max_x:.2}] Y=[{min_y:.2}..{max_y:.2}] & recentered ({x:.2},{y:.2})"
                ));
            }
        }
        thread::sleep(Duration::from_millis(15));
    }

    ensure!(
        swept,
        "{side} stick did not reach all 4 quadrants (X=[{min_x:.2}..{max_x:.2}], Y=[{min_y:.2}..{max_y:.2}])"
    );
    bail!("{side} stick completed sweep but did not return within +/-0.25 center")
}

fn verify_imu_axis(
    src: &mut InteractiveSource,
    axis_name: &str,
    instruction: &str,
    extractor: fn(&LiveSample) -> i16,
    timeout: Duration,
) -> Result<String> {
    println!(
        "  >> IMU {axis_name}: {instruction} (timeout {}s)...",
        timeout.as_secs()
    );
    let deadline = Instant::now() + timeout;
    let (mut min_g, mut max_g) = (0i32, 0i32);

    while Instant::now() < deadline {
        let s = src.poll(true)?;
        let v = extractor(&s) as i32;
        min_g = min_g.min(v);
        max_g = max_g.max(v);
        if min_g <= -600 && max_g >= 600 {
            return Ok(format!(
                "{axis_name} bidirectional peak=[{min_g}..+{max_g}] LSB"
            ));
        }
        thread::sleep(Duration::from_millis(15));
    }

    Err(anyhow!(
        "IMU {axis_name} did not reach +/-600 LSB both directions (seen [{min_g}..+{max_g}])"
    ))
}

pub fn run_interactive_suite(opts: &InteractiveOptions) -> Result<SuiteReport> {
    let (mut src, label, has_extra_cdc_keys) =
        InteractiveSource::open(opts.backend, opts.port.as_deref())?;
    let mut rpt = SuiteReport::new("interactive", &label);
    let timeout = Duration::from_secs(opts.timeout_secs.max(4));

    println!("\n=== Guided Hardware Acceptance Checklist ({label}) ===");
    println!("Follow the on-screen prompts; each check auto-advances as soon as verified.\n");

    let mut button_plan: Vec<(&str, &str, Vec<&str>)> = vec![
        ("B01", "Button A", vec!["A"]),
        ("B02", "Button B", vec!["B"]),
        ("B03", "Button X", vec!["X"]),
        ("B04", "Button Y", vec!["Y"]),
        ("B05", "Shoulder L", vec!["L"]),
        ("B06", "Shoulder R", vec!["R"]),
        ("B07", "Trigger ZL", vec!["ZL"]),
        ("B08", "Trigger ZR", vec!["ZR"]),
        ("B09", "Button MINUS (-)", vec!["MINUS"]),
        ("B10", "Button PLUS (+)", vec!["PLUS"]),
        ("B11", "Simultaneous MINUS + PLUS (- +)", vec!["MINUS", "PLUS"]),
        ("B12", "Left Stick Click (LS)", vec!["LS"]),
        ("B13", "Right Stick Click (RS)", vec!["RS"]),
        ("B14", "Button HOME", vec!["HOME"]),
        ("B15", "Button CAPTURE", vec!["CAPTURE"]),
        ("B16", "D-Pad UP", vec!["UP"]),
        ("B17", "D-Pad DOWN", vec!["DOWN"]),
        ("B18", "D-Pad LEFT", vec!["LEFT"]),
        ("B19", "D-Pad RIGHT", vec!["RIGHT"]),
    ];

    if has_extra_cdc_keys {
        button_plan.push(("B20", "Back Paddle GL (M1)", vec!["GL"]));
        button_plan.push(("B21", "Back Paddle GR (M2)", vec!["GR"]));
        button_plan.push(("B22", "Front Macro Key M (M3)", vec!["M"]));
        button_plan.push(("B23", "Front Setting Key CFG", vec!["CFG"]));
    }

    for (id, title, keys) in button_plan {
        rpt.run_check(id, title, || verify_button_combo(&mut src, title, &keys, timeout));
    }

    if opts.skip_sticks {
        rpt.record_skip("S01", "Left Hall Stick 360 Sweep", "--skip-sticks set");
        rpt.record_skip("S02", "Right Hall Stick 360 Sweep", "--skip-sticks set");
    } else {
        rpt.run_check("S01", "Left Hall Stick 360 Sweep & Recenter", || {
            verify_stick_sweep(&mut src, "Left", true, timeout)
        });
        rpt.run_check("S02", "Right Hall Stick 360 Sweep & Recenter", || {
            verify_stick_sweep(&mut src, "Right", false, timeout)
        });
    }

    if opts.skip_imu {
        rpt.record_skip("M01", "IMU Pitch (gy)", "--skip-imu set");
        rpt.record_skip("M02", "IMU Yaw (gz)", "--skip-imu set");
        rpt.record_skip("M03", "IMU Roll (gx)", "--skip-imu set");
    } else {
        rpt.run_check("M01", "6-Axis IMU Pitch (gy)", || {
            verify_imu_axis(
                &mut src,
                "Pitch (gy)",
                "tilt controller nose UP then DOWN",
                |s| s.gy,
                timeout,
            )
        });
        rpt.run_check("M02", "6-Axis IMU Yaw (gz)", || {
            verify_imu_axis(
                &mut src,
                "Yaw (gz)",
                "turn controller LEFT then RIGHT flat on desk",
                |s| s.gz,
                timeout,
            )
        });
        rpt.run_check("M03", "6-Axis IMU Roll (gx)", || {
            verify_imu_axis(
                &mut src,
                "Roll (gx)",
                "tilt controller LEFT side down then RIGHT side down",
                |s| s.gx,
                timeout,
            )
        });
    }

    Ok(rpt)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_cdc_input_maps_minus_plus_dpad_paddles_and_imu_rotation() {
        let inp = "\
RawBtns   : [- + CAP GL CFG] -> Mapped: [- + CAP] dpad=NE
RawScan   : low14=0x0300 high9=0x080 sw=NS vbus=1 pa0=1
StickRaw  : valid=1 LX=3900 LY=2048 RX=2048 RY=200
StickNorm : LX=32767 LY=0 RX=0 RY=-32768
";
        let imu = "Cal Sample: A=(10,20,4096) G=(1000,500,-750)\n";
        let s = parse_cdc_live_sample(inp, Some(imu)).unwrap();
        assert!(s.buttons.contains("MINUS"));
        assert!(s.buttons.contains("PLUS"));
        assert!(s.buttons.contains("CAPTURE"));
        assert!(s.buttons.contains("GL"));
        assert!(s.buttons.contains("CFG"));
        assert!(s.buttons.contains("UP"));
        assert!(s.buttons.contains("RIGHT"));
        assert!((s.lx - 1.0).abs() < 0.01);
        assert!((s.ry + 1.0).abs() < 0.01);
        // Switch body frame rotation: gx=+moba_gy(500), gy=-moba_gx(-1000), gz=+moba_gz(-750)
        assert_eq!((s.gx, s.gy, s.gz), (500, -1000, -750));
    }
}
