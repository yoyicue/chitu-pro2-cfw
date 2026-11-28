// SPDX-License-Identifier: GPL-3.0-or-later
//! Cross-platform HID backend abstraction:
//! - `desktop` feature (macOS / Windows / desktop Linux): delegates directly to `hidapi`.
//! - `android-root` / non-desktop Linux build: pure `/dev/hidraw*` + `/sys/class/hidraw`
//!   kernel interface with ZERO `libudev` / `glibc` dependencies (statically linked musl ELF).

#[cfg(feature = "desktop")]
pub use hidapi::{BusType, HidApi, HidDevice};

#[cfg(all(not(feature = "desktop"), target_os = "linux"))]
mod linux_hidraw {
    use anyhow::{bail, Context, Result};
    use std::ffi::{CStr, CString};
    use std::fs;
    use std::os::unix::io::RawFd;
    use std::path::Path;

    const HIDIOCGRAWINFO: libc::c_ulong = 0x8008_4803;

    #[repr(C)]
    #[derive(Default)]
    struct HidrawDevinfo {
        bustype: u32,
        vendor: i16,
        product: i16,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum BusType {
        Unknown,
        Usb,
        Bluetooth,
    }

    #[derive(Debug, Clone)]
    pub struct DeviceInfo {
        path: CString,
        vendor_id: u16,
        product_id: u16,
        bus_type: BusType,
        product_string: Option<String>,
    }

    impl DeviceInfo {
        pub fn vendor_id(&self) -> u16 {
            self.vendor_id
        }
        pub fn product_id(&self) -> u16 {
            self.product_id
        }
        pub fn bus_type(&self) -> BusType {
            self.bus_type
        }
        pub fn path(&self) -> &CStr {
            &self.path
        }
        pub fn product_string(&self) -> Option<&str> {
            self.product_string.as_deref()
        }
    }

    pub struct HidApi {
        devices: Vec<DeviceInfo>,
    }

    impl HidApi {
        pub fn new() -> Result<Self> {
            let mut devices = Vec::new();
            let mut seen = std::collections::BTreeSet::new();

            // Primary enumeration via `/sys/class/hidraw/hidraw*` (works on Android & Linux without udev).
            if let Ok(entries) = fs::read_dir("/sys/class/hidraw") {
                for entry in entries.flatten() {
                    let name = entry.file_name().to_string_lossy().into_owned();
                    if !name.starts_with("hidraw") {
                        continue;
                    }
                    let dev_path = format!("/dev/{name}");
                    if !Path::new(&dev_path).exists() || !seen.insert(dev_path.clone()) {
                        continue;
                    }
                    let uevent_path = format!("/sys/class/hidraw/{name}/device/uevent");
                    if let Ok(text) = fs::read_to_string(&uevent_path) {
                        if let Some((bus, vid, pid, prod)) = parse_hid_uevent(&text) {
                            if let Ok(cpath) = CString::new(dev_path.as_str()) {
                                devices.push(DeviceInfo {
                                    path: cpath,
                                    vendor_id: vid,
                                    product_id: pid,
                                    bus_type: bus,
                                    product_string: prod,
                                });
                                continue;
                            }
                        }
                    }
                    if let Some(info) = probe_hidraw_ioctl(&dev_path) {
                        devices.push(info);
                    }
                }
            }

            // Fallback direct probe of `/dev/hidraw0..31` when sysfs is restricted by SELinux/mount.
            for idx in 0..32u32 {
                let dev_path = format!("/dev/hidraw{idx}");
                if !Path::new(&dev_path).exists() || !seen.insert(dev_path.clone()) {
                    continue;
                }
                if let Some(info) = probe_hidraw_ioctl(&dev_path) {
                    devices.push(info);
                }
            }

            Ok(Self { devices })
        }

        pub fn device_list(&self) -> impl Iterator<Item = &DeviceInfo> {
            self.devices.iter()
        }

        pub fn open_path(&self, path: &CStr) -> Result<HidDevice> {
            let fd = unsafe {
                libc::open(
                    path.as_ptr(),
                    libc::O_RDWR | libc::O_NONBLOCK | libc::O_CLOEXEC,
                )
            };
            if fd < 0 {
                let err = std::io::Error::last_os_error();
                bail!("open({:?}) failed: {err}", path);
            }
            Ok(HidDevice { fd })
        }
    }

    pub struct HidDevice {
        fd: RawFd,
    }

    impl HidDevice {
        pub fn read_timeout(&self, buf: &mut [u8], timeout_ms: i32) -> Result<usize> {
            let mut pfd = libc::pollfd {
                fd: self.fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() == std::io::ErrorKind::Interrupted {
                    return Ok(0);
                }
                return Err(err).context("poll() on hidraw device");
            }
            if rc == 0 || (pfd.revents & libc::POLLIN) == 0 {
                return Ok(0);
            }
            let n = unsafe {
                libc::read(self.fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len())
            };
            if n < 0 {
                let err = std::io::Error::last_os_error();
                if err.kind() == std::io::ErrorKind::WouldBlock
                    || err.kind() == std::io::ErrorKind::Interrupted
                {
                    return Ok(0);
                }
                return Err(err).context("read() on hidraw device");
            }
            Ok(n as usize)
        }

        pub fn write(&self, data: &[u8]) -> Result<usize> {
            let n = unsafe {
                libc::write(self.fd, data.as_ptr() as *const libc::c_void, data.len())
            };
            if n < 0 {
                return Err(std::io::Error::last_os_error()).context("write() on hidraw device");
            }
            Ok(n as usize)
        }
    }

    impl Drop for HidDevice {
        fn drop(&mut self) {
            unsafe {
                libc::close(self.fd);
            }
        }
    }

    fn probe_hidraw_ioctl(dev_path: &str) -> Option<DeviceInfo> {
        let cpath = CString::new(dev_path).ok()?;
        let fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return None;
        }
        let mut raw = HidrawDevinfo::default();
        let rc = unsafe { libc::ioctl(fd, HIDIOCGRAWINFO as _, &mut raw as *mut HidrawDevinfo) };
        let mut name_buf = [0u8; 128];
        let hidiocgrawname: libc::c_ulong = (2u64 << 30)
            | ((name_buf.len() as u64) << 16)
            | ((b'H' as u64) << 8)
            | 0x04;
        let nrc = unsafe { libc::ioctl(fd, hidiocgrawname as _, name_buf.as_mut_ptr()) };
        unsafe { libc::close(fd) };
        if rc < 0 {
            return None;
        }
        let prod = if nrc > 0 {
            let end = name_buf
                .iter()
                .position(|&b| b == 0)
                .unwrap_or((nrc as usize).min(name_buf.len()));
            let s = String::from_utf8_lossy(&name_buf[..end]).trim().to_string();
            if s.is_empty() {
                None
            } else {
                Some(s)
            }
        } else {
            None
        };
        let bus = match raw.bustype {
            0x03 => BusType::Usb,
            0x05 => BusType::Bluetooth,
            _ => BusType::Unknown,
        };
        Some(DeviceInfo {
            path: cpath,
            vendor_id: raw.vendor as u16,
            product_id: raw.product as u16,
            bus_type: bus,
            product_string: prod,
        })
    }

    pub fn parse_hid_uevent(text: &str) -> Option<(BusType, u16, u16, Option<String>)> {
        let mut bus_vid_pid = None;
        let mut name = None;
        for line in text.lines() {
            if let Some(rest) = line.strip_prefix("HID_ID=") {
                let parts: Vec<&str> = rest.trim().split(':').collect();
                if parts.len() == 3 {
                    let bus_raw = u32::from_str_radix(parts[0], 16).ok()?;
                    let vid = u32::from_str_radix(parts[1], 16).ok()? as u16;
                    let pid = u32::from_str_radix(parts[2], 16).ok()? as u16;
                    let bus = match bus_raw {
                        0x03 => BusType::Usb,
                        0x05 => BusType::Bluetooth,
                        _ => BusType::Unknown,
                    };
                    bus_vid_pid = Some((bus, vid, pid));
                }
            } else if let Some(rest) = line.strip_prefix("HID_NAME=") {
                let s = rest.trim().to_string();
                if !s.is_empty() {
                    name = Some(s);
                }
            }
        }
        bus_vid_pid.map(|(b, v, p)| (b, v, p, name))
    }
}

#[cfg(all(not(feature = "desktop"), target_os = "linux"))]
pub use linux_hidraw::{BusType, HidApi, HidDevice};

#[cfg(test)]
mod tests {
    #[cfg(all(not(feature = "desktop"), target_os = "linux"))]
    #[test]
    fn parses_android_hidraw_uevent() {
        let sample = "DRIVER=nintendo\nHID_ID=0003:0000057E:00002009\nHID_NAME=Pro Controller\n";
        let (bus, vid, pid, name) = super::linux_hidraw::parse_hid_uevent(sample).unwrap();
        assert_eq!(bus, super::BusType::Usb);
        assert_eq!(vid, 0x057E);
        assert_eq!(pid, 0x2009);
        assert_eq!(name.as_deref(), Some("Pro Controller"));
    }
}
