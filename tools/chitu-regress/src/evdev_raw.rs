// SPDX-License-Identifier: GPL-3.0-or-later
//! Direct Linux/Android `/dev/input/event*` (`evdev`) gamepad & Force-Feedback backend.
//!
//! Used by the zero-`libudev` statically linked Android root CLI (`aarch64-unknown-linux-musl`)
//! so `scan` and `xbox` (`XB1..XB3`) work natively on rooted Android without `udevd` or `gilrs`.

/// Normalize a raw `input_absinfo` axis value within `[min..max]` into `[-1.0, +1.0]`.
pub fn normalize_evdev_axis(value: i32, min: i32, max: i32) -> f32 {
    if max <= min {
        return 0.0;
    }
    let center = (min as f64 + max as f64) * 0.5;
    let half = ((max as f64 - min as f64) * 0.5).max(1.0);
    (((value as f64) - center) / half).clamp(-1.0, 1.0) as f32
}

#[cfg(target_os = "linux")]
#[cfg_attr(feature = "desktop", allow(dead_code))]
pub mod linux_evdev {
    use super::normalize_evdev_axis;
    use anyhow::{bail, ensure, Context, Result};
    use std::ffi::CString;
    use std::path::Path;
    use std::thread;
    use std::time::{Duration, Instant};

    const EVIOCGID: libc::c_ulong = 0x8008_4502;
    const EVIOCSFF: libc::c_ulong = 0x4030_4580;
    const EVIOCRMFF: libc::c_ulong = 0x4004_4581;

    const EV_KEY: u16 = 0x01;
    const EV_ABS: u16 = 0x03;
    const EV_FF: u16 = 0x15;
    const FF_RUMBLE: u16 = 0x50;

    const ABS_X: u16 = 0x00;
    const ABS_Y: u16 = 0x01;
    const ABS_RX: u16 = 0x03;
    const ABS_RY: u16 = 0x04;

    const BTN_SOUTH: usize = 0x130;
    const BTN_EAST: usize = 0x131;
    const BTN_NORTH: usize = 0x133;
    const BTN_WEST: usize = 0x134;
    const BTN_TL: usize = 0x136;
    const BTN_TR: usize = 0x137;
    const BTN_SELECT: usize = 0x13A;
    const BTN_START: usize = 0x13B;
    const BTN_THUMBL: usize = 0x13D;
    const BTN_THUMBR: usize = 0x13E;

    #[repr(C)]
    #[derive(Default, Clone, Copy)]
    struct InputId {
        bustype: u16,
        vendor: u16,
        product: u16,
        version: u16,
    }

    #[repr(C)]
    #[derive(Default, Clone, Copy)]
    struct InputAbsinfo {
        value: i32,
        minimum: i32,
        maximum: i32,
        fuzz: i32,
        flat: i32,
        resolution: i32,
    }

    #[repr(C)]
    #[derive(Default, Clone, Copy)]
    struct InputEvent {
        tv_sec: libc::c_long,
        tv_usec: libc::c_long,
        type_: u16,
        code: u16,
        value: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct FfRumbleEffect {
        type_: u16,
        id: i16,
        direction: u16,
        trigger_button: u16,
        trigger_interval: u16,
        replay_length: u16,
        replay_delay: u16,
        _pad: u16,
        strong_magnitude: u16,
        weak_magnitude: u16,
        _u_pad: [u8; 28],
    }

    #[derive(Debug, Clone)]
    pub struct EvdevInfo {
        pub path: String,
        pub name: String,
        pub bustype: u16,
        pub vendor_id: u16,
        pub product_id: u16,
        pub ff_rumble: bool,
    }

    fn ioc_read(ty: u8, nr: u8, len: usize) -> libc::c_ulong {
        ((2u64 << 30) | ((len as u64) << 16) | ((ty as u64) << 8) | (nr as u64)) as libc::c_ulong
    }

    fn test_bit(bits: &[u8], bit: usize) -> bool {
        let idx = bit / 8;
        idx < bits.len() && (bits[idx] & (1u8 << (bit % 8))) != 0
    }

    pub fn enumerate_gamepads() -> Vec<EvdevInfo> {
        let mut out = Vec::new();
        for idx in 0..64u32 {
            let path = format!("/dev/input/event{idx}");
            if !Path::new(&path).exists() {
                continue;
            }
            if let Some(info) = probe_event_node(&path) {
                out.push(info);
            }
        }
        out
    }

    fn probe_event_node(path: &str) -> Option<EvdevInfo> {
        let cpath = CString::new(path).ok()?;
        let fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return None;
        }
        let mut id = InputId::default();
        let rc = unsafe { libc::ioctl(fd, EVIOCGID as _, &mut id as *mut InputId) };
        if rc < 0 {
            unsafe { libc::close(fd) };
            return None;
        }

        // Check that this evdev node actually has gamepad keys or axes (skip power/volume/touchscreen)
        let mut ev_bits = [0u8; 4];
        let mut key_bits = [0u8; 96];
        let mut ff_bits = [0u8; 16];
        unsafe {
            let _ = libc::ioctl(fd, ioc_read(b'E', 0x20, ev_bits.len()) as _, ev_bits.as_mut_ptr());
            let _ = libc::ioctl(
                fd,
                ioc_read(b'E', 0x20 + EV_KEY as u8, key_bits.len()) as _,
                key_bits.as_mut_ptr(),
            );
            let _ = libc::ioctl(
                fd,
                ioc_read(b'E', 0x20 + EV_FF as u8, ff_bits.len()) as _,
                ff_bits.as_mut_ptr(),
            );
        }
        let has_gamepad_btn = test_bit(&key_bits, BTN_SOUTH) || test_bit(&key_bits, BTN_START);
        let has_abs = test_bit(&ev_bits, EV_ABS as usize);
        if !has_gamepad_btn && !has_abs {
            unsafe { libc::close(fd) };
            return None;
        }

        let mut name_buf = [0u8; 128];
        let nrc = unsafe {
            libc::ioctl(
                fd,
                ioc_read(b'E', 0x06, name_buf.len()) as _,
                name_buf.as_mut_ptr(),
            )
        };
        unsafe { libc::close(fd) };

        let name = if nrc > 0 {
            let end = name_buf
                .iter()
                .position(|&b| b == 0)
                .unwrap_or((nrc as usize).min(name_buf.len()));
            String::from_utf8_lossy(&name_buf[..end]).trim().to_string()
        } else {
            "evdev gamepad".to_string()
        };

        let ff_rumble = test_bit(&ev_bits, EV_FF as usize) && test_bit(&ff_bits, FF_RUMBLE as usize);
        Some(EvdevInfo {
            path: path.to_string(),
            name,
            bustype: id.bustype,
            vendor_id: id.vendor,
            product_id: id.product,
            ff_rumble,
        })
    }

    pub fn poll_rest_state(info: &EvdevInfo, allow_pressed: bool) -> Result<String> {
        let cpath = CString::new(info.path.as_str())?;
        let fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            bail!(
                "open({}) failed: {}",
                info.path,
                std::io::Error::last_os_error()
            );
        }

        // Soak 800 ms reading any live input_event frames
        let start = Instant::now();
        let mut ev_count = 0usize;
        let mut ev = InputEvent::default();
        while start.elapsed() < Duration::from_millis(800) {
            let n = unsafe {
                libc::read(
                    fd,
                    (&mut ev as *mut InputEvent) as *mut libc::c_void,
                    std::mem::size_of::<InputEvent>(),
                )
            };
            if n == std::mem::size_of::<InputEvent>() as isize {
                ev_count += 1;
            } else {
                thread::sleep(Duration::from_millis(4));
            }
        }

        let read_axis = |code: u16| -> f32 {
            let mut abs = InputAbsinfo::default();
            let rc = unsafe {
                libc::ioctl(
                    fd,
                    ioc_read(b'E', 0x40 + code as u8, std::mem::size_of::<InputAbsinfo>()) as _,
                    &mut abs as *mut InputAbsinfo,
                )
            };
            if rc < 0 {
                0.0
            } else {
                normalize_evdev_axis(abs.value, abs.minimum, abs.maximum)
            }
        };

        let lx = read_axis(ABS_X);
        let ly = read_axis(ABS_Y);
        let rx = read_axis(ABS_RX);
        let ry = read_axis(ABS_RY);

        let mut key_state = [0u8; 96];
        let krc = unsafe {
            libc::ioctl(
                fd,
                ioc_read(b'E', 0x18, key_state.len()) as _,
                key_state.as_mut_ptr(),
            )
        };
        unsafe { libc::close(fd) };

        if !allow_pressed {
            for (label, val) in [("LX", lx), ("LY", ly), ("RX", rx), ("RY", ry)] {
                ensure!(
                    val.abs() <= 0.35,
                    "Rest stick {label}={val:.2} drifted outside [-0.35, +0.35]"
                );
            }
            if krc >= 0 {
                let btns = [
                    (BTN_SOUTH, "A"),
                    (BTN_EAST, "B"),
                    (BTN_WEST, "X"),
                    (BTN_NORTH, "Y"),
                    (BTN_TL, "LB"),
                    (BTN_TR, "RB"),
                    (BTN_SELECT, "View"),
                    (BTN_START, "Menu"),
                    (BTN_THUMBL, "LS"),
                    (BTN_THUMBR, "RS"),
                ];
                let mut stuck = Vec::new();
                for (code, label) in btns {
                    if test_bit(&key_state, code) {
                        stuck.push(label);
                    }
                }
                ensure!(
                    stuck.is_empty(),
                    "Phantom button(s) pressed at rest: {:?}",
                    stuck
                );
            }
        }

        Ok(format!(
            "evdev={}, events={ev_count}, sticks=({lx:.2},{ly:.2},{rx:.2},{ry:.2}), ff={}",
            info.path, info.ff_rumble
        ))
    }

    pub fn rumble_pulse(info: &EvdevInfo, duration_ms: u16) -> Result<String> {
        let cpath = CString::new(info.path.as_str())?;
        let fd = unsafe { libc::open(cpath.as_ptr(), libc::O_RDWR | libc::O_CLOEXEC) };
        if fd < 0 {
            return Err(std::io::Error::last_os_error())
                .with_context(|| format!("opening {} O_RDWR for FF_RUMBLE", info.path));
        }

        let mut effect = FfRumbleEffect {
            type_: FF_RUMBLE,
            id: -1,
            direction: 0,
            trigger_button: 0,
            trigger_interval: 0,
            replay_length: duration_ms,
            replay_delay: 0,
            _pad: 0,
            strong_magnitude: 32_000,
            weak_magnitude: 24_000,
            _u_pad: [0u8; 28],
        };
        let rc = unsafe { libc::ioctl(fd, EVIOCSFF as _, &mut effect as *mut FfRumbleEffect) };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            unsafe { libc::close(fd) };
            return Err(err).context("EVIOCSFF uploading FF_RUMBLE effect");
        }

        let eff_id = effect.id as u16;
        let play = InputEvent {
            tv_sec: 0,
            tv_usec: 0,
            type_: EV_FF,
            code: eff_id,
            value: 1,
        };
        let wr = unsafe {
            libc::write(
                fd,
                (&play as *const InputEvent) as *const libc::c_void,
                std::mem::size_of::<InputEvent>(),
            )
        };
        if wr < 0 {
            let err = std::io::Error::last_os_error();
            unsafe {
                let _ = libc::ioctl(fd, EVIOCRMFF as _, effect.id as libc::c_int);
                libc::close(fd);
            }
            return Err(err).context("write(EV_FF play) failed");
        }

        thread::sleep(Duration::from_millis(duration_ms as u64 + 40));

        let stop = InputEvent {
            tv_sec: 0,
            tv_usec: 0,
            type_: EV_FF,
            code: eff_id,
            value: 0,
        };
        unsafe {
            let _ = libc::write(
                fd,
                (&stop as *const InputEvent) as *const libc::c_void,
                std::mem::size_of::<InputEvent>(),
            );
            let _ = libc::ioctl(fd, EVIOCRMFF as _, effect.id as libc::c_int);
            libc::close(fd);
        }
        Ok(format!(
            "Played {duration_ms}ms dual-motor evdev FF_RUMBLE on {} + clean stop",
            info.path
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::normalize_evdev_axis;

    #[test]
    fn normalizes_signed_and_unsigned_evdev_axes() {
        assert!((normalize_evdev_axis(0, -32768, 32767)).abs() < 0.001);
        assert!((normalize_evdev_axis(32767, -32768, 32767) - 1.0).abs() < 0.001);
        assert!((normalize_evdev_axis(32768, 0, 65535)).abs() < 0.001);
    }
}
