// SPDX-License-Identifier: GPL-3.0-or-later
//! Suite 3: Wired Xbox (X360 `045E:028E` / GIP `045E:0B12`) & Wireless Bluetooth Xbox
//! (Classic BT `045E:02E0` / BLE HOGP `045E:0B13`) Automated Functional Regression.
//!
//! Covers:
//!   XB1. Device Enumeration (HID `045E:*` + OS Gamepad API via `gilrs`)
//!   XB2. OS Gamepad State & Live Polling Soak (axis centering, triggers, zero phantom buttons)
//!   XB3. OS Force-Feedback (`gilrs::ff`) Rumble Pulse + Clean Stop
//!   XB4. Wireless BT Xbox HID Input Report (`0x01`) Direct Verification (if BT HID accessible)
//!   XB5. Wireless BT Xbox PID Actuator Rumble (`0x03`, 9B) Pulse + Guaranteed Zero Stop

use crate::hid_backend::{HidApi, HidDevice};
use crate::report::SuiteReport;
use anyhow::{bail, ensure, Context, Result};
#[cfg(feature = "desktop")]
use gilrs::ff::{BaseEffect, BaseEffectType, EffectBuilder, Replay, Ticks};
#[cfg(feature = "desktop")]
use gilrs::{Axis, Button, Gilrs};
use std::thread;
use std::time::{Duration, Instant};

pub const XBOX_VID: u16 = 0x045E;
pub const XBOX_PID_X360_USB: u16 = 0x028E;
pub const XBOX_PID_GIP_USB: u16 = 0x0B12;
pub const XBOX_PID_BT_EDR: u16 = 0x02E0;
pub const XBOX_PID_BLE_HOGP: u16 = 0x0B13;

pub fn is_xbox_controller_pid(pid: u16) -> bool {
    matches!(
        pid,
        XBOX_PID_X360_USB | XBOX_PID_GIP_USB | XBOX_PID_BT_EDR | XBOX_PID_BLE_HOGP
    )
}

#[derive(Debug, Clone)]
pub struct XboxOptions {
    pub skip_rumble: bool,
    pub allow_pressed: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XboxBtReport1 {
    pub lx: u16,
    pub ly: u16,
    pub rx: u16,
    pub ry: u16,
    pub lt: u16,
    pub rt: u16,
    pub hat: u8,
    pub buttons: u16,
}

impl XboxBtReport1 {
    /// Parses both Classic BT (`045E:02E0`, 16B with Report ID `0x01`) and
    /// BLE HOGP (`045E:0B13`, 17B with Report ID `0x01`).
    pub fn parse(buf: &[u8]) -> Result<Self> {
        ensure!(
            buf.len() >= 16 && buf[0] == 0x01,
            "not a valid Xbox BT 0x01 report (len={}, id=0x{:02X})",
            buf.len(),
            buf.first().copied().unwrap_or(0)
        );
        Ok(Self {
            lx: u16::from_le_bytes([buf[1], buf[2]]),
            ly: u16::from_le_bytes([buf[3], buf[4]]),
            rx: u16::from_le_bytes([buf[5], buf[6]]),
            ry: u16::from_le_bytes([buf[7], buf[8]]),
            lt: u16::from_le_bytes([buf[9], buf[10]]) & 0x03FF,
            rt: u16::from_le_bytes([buf[11], buf[12]]) & 0x03FF,
            hat: buf[13] & 0x0F,
            buttons: u16::from_le_bytes([buf[14], buf[15]]),
        })
    }
}

/// Builds a 9-byte Xbox BT/BLE Output Report `0x03` (`[0x03, mask, lt, rt, l, r, dur10ms, delay, loop]`).
pub fn build_xbox_bt_rumble(left_pct: u8, right_pct: u8, dur_10ms: u8) -> [u8; 9] {
    [
        0x03,
        0x0F,
        0x00,
        0x00,
        left_pct.min(100),
        right_pct.min(100),
        dur_10ms,
        0x00,
        0x00,
    ]
}

pub fn build_xbox_bt_rumble_stop() -> [u8; 9] {
    [0x03, 0x0F, 0, 0, 0, 0, 0, 0, 0]
}

pub fn xbox_pid_label(pid: u16) -> &'static str {
    match pid {
        XBOX_PID_X360_USB => "Xbox 360 Wired (045E:028E)",
        XBOX_PID_GIP_USB => "Xbox Series GIP Wired (045E:0B12)",
        XBOX_PID_BT_EDR => "Xbox Classic BT EDR (045E:02E0)",
        XBOX_PID_BLE_HOGP => "Xbox BLE HOGP (045E:0B13)",
        _ => "Xbox HID Device",
    }
}

/// Native Win32 XInput (`xinput1_4.dll` / `xinput9_1_0.dll`) dynamic loader.
/// Works reliably even in headless SSH / background sessions where WinRT WGI
/// (`gilrs` default) requires a foreground desktop window.
#[cfg(windows)]
pub mod win_xinput {
    use anyhow::{anyhow, Result};
    use std::ffi::c_void;

    #[repr(C)]
    #[derive(Debug, Clone, Copy, Default)]
    pub struct XInputGamepad {
        pub buttons: u16,
        pub left_trigger: u8,
        pub right_trigger: u8,
        pub thumb_lx: i16,
        pub thumb_ly: i16,
        pub thumb_rx: i16,
        pub thumb_ry: i16,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy, Default)]
    pub struct XInputState {
        pub packet_number: u32,
        pub gamepad: XInputGamepad,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy, Default)]
    pub struct XInputVibration {
        pub left_motor_speed: u16,
        pub right_motor_speed: u16,
    }

    type FnGetState = unsafe extern "system" fn(u32, *mut XInputState) -> u32;
    type FnSetState = unsafe extern "system" fn(u32, *mut XInputVibration) -> u32;

    #[link(name = "kernel32")]
    extern "system" {
        fn LoadLibraryA(name: *const u8) -> *mut c_void;
        fn GetProcAddress(module: *mut c_void, name: *const u8) -> *mut c_void;
        fn FreeLibrary(module: *mut c_void) -> i32;
    }

    pub struct XInputLib {
        module: *mut c_void,
        get_state: FnGetState,
        set_state: FnSetState,
    }

    impl XInputLib {
        pub fn load() -> Result<Self> {
            unsafe {
                let mut module = LoadLibraryA(b"xinput1_4.dll\0".as_ptr());
                if module.is_null() {
                    module = LoadLibraryA(b"xinput9_1_0.dll\0".as_ptr());
                }
                if module.is_null() {
                    return Err(anyhow!("failed to load xinput1_4.dll / xinput9_1_0.dll"));
                }
                let p_get = GetProcAddress(module, b"XInputGetState\0".as_ptr());
                let p_set = GetProcAddress(module, b"XInputSetState\0".as_ptr());
                if p_get.is_null() || p_set.is_null() {
                    FreeLibrary(module);
                    return Err(anyhow!("XInputGetState/XInputSetState symbol missing"));
                }
                Ok(Self {
                    module,
                    get_state: std::mem::transmute::<*mut c_void, FnGetState>(p_get),
                    set_state: std::mem::transmute::<*mut c_void, FnSetState>(p_set),
                })
            }
        }

        pub fn get_state(&self, user_index: u32) -> Option<XInputState> {
            let mut st = XInputState::default();
            let rc = unsafe { (self.get_state)(user_index, &mut st) };
            if rc == 0 {
                Some(st)
            } else {
                None
            }
        }

        pub fn set_vibration(&self, user_index: u32, left: u16, right: u16) -> Result<()> {
            let mut vib = XInputVibration {
                left_motor_speed: left,
                right_motor_speed: right,
            };
            let rc = unsafe { (self.set_state)(user_index, &mut vib) };
            if rc == 0 {
                Ok(())
            } else {
                Err(anyhow!("XInputSetState({user_index}) failed with Win32 error {rc}"))
            }
        }

        pub fn connected_slots(&self) -> Vec<(u32, XInputState)> {
            (0..4)
                .filter_map(|idx| self.get_state(idx).map(|st| (idx, st)))
                .collect()
        }
    }

    impl Drop for XInputLib {
        fn drop(&mut self) {
            if !self.module.is_null() {
                unsafe {
                    FreeLibrary(self.module);
                }
                self.module = std::ptr::null_mut();
            }
        }
    }

    pub struct XInputRumbleGuard<'a> {
        pub lib: &'a XInputLib,
        pub slot: u32,
    }

    impl Drop for XInputRumbleGuard<'_> {
        fn drop(&mut self) {
            let _ = self.lib.set_vibration(self.slot, 0, 0);
        }
    }
}

#[cfg(windows)]
pub fn has_win_xinput_controller() -> bool {
    win_xinput::XInputLib::load()
        .map(|x| !x.connected_slots().is_empty())
        .unwrap_or(false)
}

#[cfg(not(windows))]
pub fn has_win_xinput_controller() -> bool {
    false
}

struct BtRumbleGuard<'a> {
    dev: &'a HidDevice,
}

impl Drop for BtRumbleGuard<'_> {
    fn drop(&mut self) {
        let _ = self.dev.write(&build_xbox_bt_rumble_stop());
    }
}

fn find_bt_xbox_hid() -> Option<(u16, String, HidDevice, bool)> {
    let api = HidApi::new().ok()?;
    for info in api.device_list() {
        if info.vendor_id() == XBOX_VID
            && (info.product_id() == XBOX_PID_BT_EDR || info.product_id() == XBOX_PID_BLE_HOGP)
        {
            if let Ok(dev) = api.open_path(info.path()) {
                let is_win_xinputhid = cfg!(windows)
                    && info
                        .path()
                        .to_string_lossy()
                        .to_ascii_lowercase()
                        .contains("&ig_");
                return Some((
                    info.product_id(),
                    xbox_pid_label(info.product_id()).to_string(),
                    dev,
                    is_win_xinputhid,
                ));
            }
        }
    }
    None
}

fn find_wired_xbox_hid_pid() -> Option<u16> {
    let api = HidApi::new().ok()?;
    for info in api.device_list() {
        if info.vendor_id() == XBOX_VID
            && (info.product_id() == XBOX_PID_X360_USB || info.product_id() == XBOX_PID_GIP_USB)
        {
            return Some(info.product_id());
        }
    }
    None
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Xb4Verdict {
    Pass(String),
    Skip(String),
    Fail(String),
}

/// Evaluates XB4 BT Xbox HID 0x01 report:
/// - macOS / Linux (and non-xinputhid Windows handles): missing 0x01 within wait window is always Fail.
/// - Windows xinputhid.sys (&IG_xx) after XB2 verified live XInput state: identical idle 0x01 reports
///   are deduplicated in the kernel driver, so 0 packets at rest is recorded as Skip (never false Pass).
pub fn evaluate_xb4_bt_report(
    got: Option<&XboxBtReport1>,
    allow_pressed: bool,
    label: &str,
    pid: u16,
    win_xinputhid_idle_dedup: bool,
) -> Xb4Verdict {
    match got {
        Some(r) => match validate_xb4_bt_report(Some(r), allow_pressed, label, pid) {
            Ok(msg) => Xb4Verdict::Pass(msg),
            Err(err) => Xb4Verdict::Fail(format!("{err:#}")),
        },
        None if win_xinputhid_idle_dedup => Xb4Verdict::Skip(format!(
            "{label}: Windows xinputhid.sys (&IG_xx) deduplicates identical idle 0x01 reports at rest; \
             XB2 verified live XInput state (nudge a stick to sample raw 0x01)"
        )),
        None => Xb4Verdict::Fail(format!(
            "timed out waiting for BT Xbox 0x01 input report from {label} (0x{pid:04X})"
        )),
    }
}

/// Validates XB4 BT Xbox HID input report (fails if no 0x01 report arrives within the wait window).
pub fn validate_xb4_bt_report(
    got: Option<&XboxBtReport1>,
    allow_pressed: bool,
    label: &str,
    pid: u16,
) -> Result<String> {
    let r = got.ok_or_else(|| {
        anyhow::anyhow!("timed out waiting for BT Xbox 0x01 input report from {label} (0x{pid:04X})")
    })?;
    if !allow_pressed {
        for (name, v) in [("LX", r.lx), ("LY", r.ly), ("RX", r.rx), ("RY", r.ry)] {
            let diff = (v as i32 - 32768).abs();
            ensure!(
                diff <= 10_000,
                "BT Xbox {name}={v} outside centered rest (32768 +/- 10000)"
            );
        }
        ensure!(r.lt < 128 && r.rt < 128, "BT Xbox triggers non-zero at rest");
        ensure!(r.hat == 0, "BT Xbox hat={} != 0 at rest", r.hat);
        ensure!(
            r.buttons == 0,
            "BT Xbox buttons=0x{:04X} != 0 at rest",
            r.buttons
        );
    }
    Ok(format!(
        "{label}: 0x01 OK sticks=({},{},{},{}) lt={} rt={} hat={} btns=0x{:04X}",
        r.lx, r.ly, r.rx, r.ry, r.lt, r.rt, r.hat, r.buttons
    ))
}

pub fn run_xbox_suite(opts: &XboxOptions) -> Result<SuiteReport> {
    let bt_hid = find_bt_xbox_hid();
    let wired_hid_pid = find_wired_xbox_hid_pid();

    #[cfg(feature = "desktop")]
    let mut gilrs_res = Gilrs::new().ok();
    #[cfg(feature = "desktop")]
    let mut matched_gid = None;

    #[cfg(all(target_os = "linux", not(feature = "desktop")))]
    let evdev_match = crate::evdev_raw::linux_evdev::enumerate_gamepads()
        .into_iter()
        .find(|d| {
            (d.vendor_id == XBOX_VID && is_xbox_controller_pid(d.product_id))
                || d.name.to_ascii_lowercase().contains("xbox")
                || d.name.to_ascii_lowercase().contains("xinput")
        });

    let mut matched_gp_name = String::new();
    let mut matched_gp_vid_pid = (0u16, 0u16);

    #[cfg(feature = "desktop")]
    if let Some(ref g) = gilrs_res {
        for (id, gp) in g.gamepads() {
            let vid = gp.vendor_id().unwrap_or(0);
            let pid = gp.product_id().unwrap_or(0);
            let name = gp.name().to_string();
            let is_xbox = (vid == XBOX_VID && is_xbox_controller_pid(pid))
                || name.to_ascii_lowercase().contains("xbox")
                || name.to_ascii_lowercase().contains("xinput");
            if is_xbox {
                matched_gid = Some(id);
                matched_gp_name = name;
                matched_gp_vid_pid = (vid, pid);
                break;
            }
        }
    }

    #[cfg(all(target_os = "linux", not(feature = "desktop")))]
    if let Some(ref ev) = evdev_match {
        matched_gp_name = ev.name.clone();
        matched_gp_vid_pid = (ev.vendor_id, ev.product_id);
    }

    #[cfg(feature = "desktop")]
    let has_os_gp = matched_gid.is_some();
    #[cfg(all(target_os = "linux", not(feature = "desktop")))]
    let has_os_gp = evdev_match.is_some();
    #[cfg(all(not(target_os = "linux"), not(feature = "desktop")))]
    let has_os_gp = false;

    #[cfg(windows)]
    let xinput_ctx = win_xinput::XInputLib::load().ok().and_then(|lib| {
        let slots = lib.connected_slots();
        slots.into_iter().next().map(|(slot, st)| (lib, slot, st))
    });
    #[cfg(not(windows))]
    let xinput_ctx: Option<()> = None;

    if !has_os_gp && bt_hid.is_none() && xinput_ctx.is_none() {
        bail!(
            "No Xbox controller detected via OS Gamepad API (gilrs/XInput/evdev) or HID (045E:028E/0B12/02E0/0B13). \
             Set rear switch to PC/BT and connect via USB or Bluetooth."
        );
    }

    let transport = if let Some((_, ref label, _, _)) = bt_hid {
        label.clone()
    } else if let Some(pid) = wired_hid_pid {
        xbox_pid_label(pid).to_string()
    } else if matched_gp_vid_pid.0 == XBOX_VID {
        xbox_pid_label(matched_gp_vid_pid.1).to_string()
    } else if xinput_ctx.is_some() {
        "Windows XInput Controller".to_string()
    } else {
        format!("Gamepad API ({matched_gp_name})")
    };

    let mut rpt = SuiteReport::new("xbox", &transport);

    // XB1: Discovery summary
    #[cfg(windows)]
    let xinput_desc = xinput_ctx
        .as_ref()
        .map(|(_, slot, st)| format!("slot#{slot}(pkt={})", st.packet_number))
        .unwrap_or_else(|| "none".to_string());
    #[cfg(not(windows))]
    let xinput_desc = "n/a".to_string();

    rpt.record_pass(
        "XB1",
        "Xbox Controller Discovery",
        format!(
            "os_gp={} ({:04X}:{:04X}), xinput={}, wired_hid={}, bt_hid={}",
            if has_os_gp {
                matched_gp_name.as_str()
            } else {
                "none"
            },
            matched_gp_vid_pid.0,
            matched_gp_vid_pid.1,
            xinput_desc,
            wired_hid_pid.map(xbox_pid_label).unwrap_or("none"),
            bt_hid
                .as_ref()
                .map(|(_, l, _, _)| l.as_str())
                .unwrap_or("none")
        ),
        0,
    );

    // XB2 & XB3: On Windows, prefer direct XInput1_4 (works in both SSH & desktop); fallback to gilrs
    #[allow(unused_mut)]
    let mut xb2_xinput_ok = false;
    #[cfg(windows)]
    let used_xinput = if let Some((ref lib, slot, _)) = xinput_ctx {
        rpt.run_check("XB2", "Win32 XInput Polling & Rest State", || {
            let st0 = lib
                .get_state(slot)
                .ok_or_else(|| anyhow::anyhow!("XInput slot {slot} disconnected"))?;
            thread::sleep(Duration::from_millis(600));
            let st1 = lib
                .get_state(slot)
                .ok_or_else(|| anyhow::anyhow!("XInput slot {slot} disconnected during soak"))?;
            let gp = st1.gamepad;
            if !opts.allow_pressed {
                for (name, v) in [
                    ("LX", gp.thumb_lx),
                    ("LY", gp.thumb_ly),
                    ("RX", gp.thumb_rx),
                    ("RY", gp.thumb_ry),
                ] {
                    ensure!(
                        (v as i32).abs() <= 10_000,
                        "XInput rest stick {name}={v} drifted outside [-10000, +10000]"
                    );
                }
                ensure!(
                    gp.left_trigger < 32 && gp.right_trigger < 32,
                    "XInput triggers non-zero at rest (LT={}, RT={})",
                    gp.left_trigger,
                    gp.right_trigger
                );
                ensure!(
                    gp.buttons == 0,
                    "XInput phantom buttons=0x{:04X} at rest",
                    gp.buttons
                );
            }
            let dpkt = st1.packet_number.wrapping_sub(st0.packet_number);
            xb2_xinput_ok = true;
            Ok(format!(
                "slot#{slot} pkt={} (+{dpkt}), btns=0x{:04X}, LT={} RT={}, sticks=({},{},{},{})",
                st1.packet_number,
                gp.buttons,
                gp.left_trigger,
                gp.right_trigger,
                gp.thumb_lx,
                gp.thumb_ly,
                gp.thumb_rx,
                gp.thumb_ry
            ))
        });

        if opts.skip_rumble {
            rpt.record_skip("XB3", "Win32 XInput Dual-Motor Rumble", "--skip-rumble set");
        } else {
            rpt.run_check("XB3", "Win32 XInput Dual-Motor Rumble Pulse", || {
                let guard = win_xinput::XInputRumbleGuard { lib, slot };
                guard.lib.set_vibration(guard.slot, 28_000, 22_000)?;
                thread::sleep(Duration::from_millis(200));
                guard.lib.set_vibration(guard.slot, 0, 0)?;
                drop(guard);
                Ok("Sent 200ms XInputSetState(L=28000, R=22000) + zero stop".into())
            });
        }
        true
    } else {
        false
    };
    #[cfg(not(windows))]
    let used_xinput = false;

    // XB2 & XB3 fallback via OS Gamepad API (`gilrs` on desktop / direct `evdev` on Android-root)
    if !used_xinput {
        #[cfg(feature = "desktop")]
        if let (Some(ref mut g), Some(gid)) = (gilrs_res.as_mut(), matched_gid) {
            rpt.run_check("XB2", "OS Gamepad API Polling & Rest State", || {
                let start = Instant::now();
                let mut ev_count = 0usize;
                while start.elapsed() < Duration::from_millis(800) {
                    while let Some(ev) = g.next_event() {
                        if ev.id == gid {
                            ev_count += 1;
                        }
                    }
                    thread::sleep(Duration::from_millis(4));
                }
                let gp = g.gamepad(gid);
                ensure!(gp.is_connected(), "Gamepad disconnected during 800ms soak");

                let lx = gp.value(Axis::LeftStickX);
                let ly = gp.value(Axis::LeftStickY);
                let rx = gp.value(Axis::RightStickX);
                let ry = gp.value(Axis::RightStickY);

                if !opts.allow_pressed {
                    for (name, val) in [("LX", lx), ("LY", ly), ("RX", rx), ("RY", ry)] {
                        ensure!(
                            val.abs() <= 0.35,
                            "Rest stick {name}={val:.2} drifted outside [-0.35, +0.35]"
                        );
                    }
                    let check_btns = [
                        (Button::South, "A"),
                        (Button::East, "B"),
                        (Button::West, "X"),
                        (Button::North, "Y"),
                        (Button::LeftTrigger, "LB"),
                        (Button::RightTrigger, "RB"),
                        (Button::Select, "View"),
                        (Button::Start, "Menu"),
                        (Button::LeftThumb, "LS"),
                        (Button::RightThumb, "RS"),
                    ];
                    let mut stuck = Vec::new();
                    for (b, label) in check_btns {
                        if gp.is_pressed(b) {
                            stuck.push(label);
                        }
                    }
                    ensure!(
                        stuck.is_empty(),
                        "Phantom button(s) pressed at rest: {:?}",
                        stuck
                    );
                }

                Ok(format!(
                    "connected=1, events={ev_count}, sticks=({lx:.2},{ly:.2},{rx:.2},{ry:.2}), ff={}",
                    gp.is_ff_supported()
                ))
            });

            if opts.skip_rumble {
                rpt.record_skip("XB3", "OS Force-Feedback Rumble", "--skip-rumble set");
            } else if g.gamepad(gid).is_ff_supported() {
                rpt.run_check("XB3", "OS Force-Feedback Rumble Pulse", || {
                    let dur = Ticks::from_ms(180);
                    let effect = EffectBuilder::new()
                        .add_effect(BaseEffect {
                            kind: BaseEffectType::Strong { magnitude: 32_000 },
                            scheduling: Replay {
                                play_for: dur,
                                with_delay: Ticks::from_ms(0),
                                ..Default::default()
                            },
                            ..Default::default()
                        })
                        .add_effect(BaseEffect {
                            kind: BaseEffectType::Weak { magnitude: 24_000 },
                            scheduling: Replay {
                                play_for: dur,
                                with_delay: Ticks::from_ms(0),
                                ..Default::default()
                            },
                            ..Default::default()
                        })
                        .gamepads(&[gid])
                        .finish(g)
                        .map_err(|e| anyhow::anyhow!("creating FF effect: {e:?}"))?;

                    effect
                        .play()
                        .map_err(|e| anyhow::anyhow!("playing FF effect: {e:?}"))?;
                    thread::sleep(Duration::from_millis(220));
                    let _ = effect.stop();
                    Ok("Played 180ms dual-motor FF rumble + clean stop".into())
                });
            } else {
                rpt.record_skip(
                    "XB3",
                    "OS Force-Feedback Rumble",
                    "OS Gamepad API reports is_ff_supported()=false on this host/driver",
                );
            }
        } else {
            rpt.record_skip("XB2", "OS Gamepad API Polling", "No gilrs/XInput gamepad exposed");
            rpt.record_skip("XB3", "OS Force-Feedback Rumble", "No gilrs/XInput gamepad exposed");
        }

        #[cfg(all(target_os = "linux", not(feature = "desktop")))]
        if let Some(ref ev) = evdev_match {
            rpt.run_check("XB2", "evdev Gamepad Polling & Rest State", || {
                crate::evdev_raw::linux_evdev::poll_rest_state(ev, opts.allow_pressed)
            });
            if opts.skip_rumble {
                rpt.record_skip("XB3", "evdev Force-Feedback Rumble", "--skip-rumble set");
            } else if ev.ff_rumble {
                rpt.run_check("XB3", "evdev Force-Feedback Rumble Pulse", || {
                    crate::evdev_raw::linux_evdev::rumble_pulse(ev, 180)
                });
            } else {
                rpt.record_skip(
                    "XB3",
                    "evdev Force-Feedback Rumble",
                    "Kernel evdev driver does not advertise FF_RUMBLE on this node",
                );
            }
        } else {
            rpt.record_skip("XB2", "evdev Gamepad Polling", "No evdev Xbox gamepad node exposed");
            rpt.record_skip("XB3", "evdev Force-Feedback Rumble", "No evdev Xbox gamepad node exposed");
        }
    }

    // XB4 & XB5: Direct Wireless BT Xbox HID Input (0x01) + PID Rumble (0x03)
    if let Some((pid, label, dev, is_win_xinputhid)) = bt_hid {
        let t0 = Instant::now();
        let read_res = (|| -> Result<Option<XboxBtReport1>> {
            let mut buf = [0u8; 64];
            let mut got: Option<XboxBtReport1> = None;
            let deadline = Instant::now() + Duration::from_millis(1000);
            while Instant::now() < deadline {
                let n = dev.read_timeout(&mut buf, 40)?;
                if n >= 16 && buf[0] == 0x01 {
                    got = Some(XboxBtReport1::parse(&buf[..n])?);
                    break;
                }
            }
            Ok(got)
        })();
        let dt_ms = t0.elapsed().as_millis() as u64;
        match read_res {
            Ok(got) => match evaluate_xb4_bt_report(
                got.as_ref(),
                opts.allow_pressed,
                &label,
                pid,
                is_win_xinputhid && xb2_xinput_ok,
            ) {
                Xb4Verdict::Pass(msg) => {
                    rpt.record_pass("XB4", "BT Xbox HID Input Report (0x01)", msg, dt_ms)
                }
                Xb4Verdict::Skip(msg) => {
                    rpt.record_skip("XB4", "BT Xbox HID Input Report (0x01)", msg)
                }
                Xb4Verdict::Fail(msg) => {
                    rpt.record_fail("XB4", "BT Xbox HID Input Report (0x01)", msg, dt_ms)
                }
            },
            Err(err) => rpt.record_fail(
                "XB4",
                "BT Xbox HID Input Report (0x01)",
                format!("{err:#}"),
                dt_ms,
            ),
        }

        if opts.skip_rumble {
            rpt.record_skip("XB5", "BT Xbox PID Rumble (0x03)", "--skip-rumble set");
        } else {
            rpt.run_check("XB5", "BT Xbox PID Actuator Rumble (0x03)", || {
                let guard = BtRumbleGuard { dev: &dev };
                let pulse = build_xbox_bt_rumble(45, 45, 18);
                guard
                    .dev
                    .write(&pulse)
                    .context("writing 9-byte Xbox BT Report 0x03 rumble pulse")?;
                thread::sleep(Duration::from_millis(220));
                guard
                    .dev
                    .write(&build_xbox_bt_rumble_stop())
                    .context("writing Xbox BT Report 0x03 stop")?;
                drop(guard);
                Ok("Sent 9B PID Report 0x03 (L=45%, R=45%, 180ms) + zero stop".into())
            });
        }
    } else {
        rpt.record_skip(
            "XB4",
            "BT Xbox HID Input Report (0x01)",
            "Wired/OS-only mode (no 045E:02E0 or 045E:0B13 HID endpoint)",
        );
        rpt.record_skip(
            "XB5",
            "BT Xbox PID Actuator Rumble (0x03)",
            "Wired/OS-only mode (no 045E:02E0 or 045E:0B13 HID endpoint)",
        );
    }

    Ok(rpt)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_xbox_bt_report1_centered_and_pressed() {
        let mut raw = [0u8; 16];
        raw[0] = 0x01;
        raw[1..3].copy_from_slice(&32768u16.to_le_bytes());
        raw[3..5].copy_from_slice(&32767u16.to_le_bytes());
        raw[5..7].copy_from_slice(&32768u16.to_le_bytes());
        raw[7..9].copy_from_slice(&32767u16.to_le_bytes());
        raw[9..11].copy_from_slice(&512u16.to_le_bytes());
        raw[11..13].copy_from_slice(&1023u16.to_le_bytes());
        raw[13] = 3; // East
        raw[14..16].copy_from_slice(&0x0041u16.to_le_bytes()); // A + View

        let r = XboxBtReport1::parse(&raw).unwrap();
        assert_eq!(r.lx, 32768);
        assert_eq!(r.lt, 512);
        assert_eq!(r.rt, 1023);
        assert_eq!(r.hat, 3);
        assert_eq!(r.buttons, 0x0041);
    }

    #[test]
    fn build_xbox_rumble_clamps_to_100_percent() {
        let p = build_xbox_bt_rumble(150, 40, 20);
        assert_eq!(p, [0x03, 0x0F, 0, 0, 100, 40, 20, 0, 0]);
        assert_eq!(build_xbox_bt_rumble_stop(), [0x03, 0x0F, 0, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn xb4_fails_when_no_0x01_report_arrives() {
        assert!(validate_xb4_bt_report(None, false, "Xbox BLE", 0x0B13).is_err());
        assert!(matches!(
            evaluate_xb4_bt_report(None, false, "Xbox Classic BT EDR (045E:02E0)", 0x02E0, false),
            Xb4Verdict::Fail(_)
        ));
        assert!(matches!(
            evaluate_xb4_bt_report(None, false, "Xbox Classic BT EDR (045E:02E0)", 0x02E0, true),
            Xb4Verdict::Skip(_)
        ));
        let ok = XboxBtReport1 {
            lx: 32768,
            ly: 32768,
            rx: 32768,
            ry: 32768,
            lt: 0,
            rt: 0,
            hat: 0,
            buttons: 0,
        };
        assert!(validate_xb4_bt_report(Some(&ok), false, "Xbox BLE", 0x0B13).is_ok());
        assert!(matches!(
            evaluate_xb4_bt_report(
                Some(&ok),
                false,
                "Xbox Classic BT EDR (045E:02E0)",
                0x02E0,
                true
            ),
            Xb4Verdict::Pass(_)
        ));
    }
}
