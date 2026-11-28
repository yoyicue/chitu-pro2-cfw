// SPDX-License-Identifier: GPL-3.0-or-later
//! Safe cross-platform USB CDC transport for chitu-pro2-cfw (`1209:5242`).
//!
//! Safety design (eliminating Windows `usbser.sys` surprise-removal IRP hangs):
//! - Uses RAII `serialport::SerialPort` (64-bit native Win32 handles, POSIX termios).
//! - Explicitly asserts DTR + RTS so firmware `usb_cdc_dtr_active()` enables TX.
//! - Uses short bounded read timeouts (25 ms) so no blocking IRP stays pending across disconnect.
//! - `safe_reboot()` and `safe_mode_switch()` flush TX and IMMEDIATELY clear & drop the OS handle
//!   before the firmware's 250 ms disconnect grace window drops the USB PHY.

use anyhow::{bail, Context, Result};
use serialport::{ClearBuffer, SerialPort, SerialPortInfo, SerialPortType};
use std::io::{Read, Write};
use std::thread;
use std::time::{Duration, Instant};

pub const CHITU_CDC_VID: u16 = 0x1209;
pub const CHITU_CDC_PID: u16 = 0x5242;
pub const CHITU_CDC_BAUD: u32 = 115_200;

#[derive(Debug, Clone)]
pub struct CdcPortEntry {
    pub port_name: String,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub product: Option<String>,
    pub manufacturer: Option<String>,
    pub serial_number: Option<String>,
    pub is_chitu_cdc: bool,
}

/// Enumerate all OS serial ports and highlight chitu-pro2-cfw CDC (`1209:5242`) endpoints.
pub fn enumerate_serial_ports() -> Result<Vec<CdcPortEntry>> {
    let raw = serialport::available_ports().context("enumerating OS serial ports")?;
    let mut out = Vec::with_capacity(raw.len());
    for info in raw {
        out.push(classify_port(info));
    }
    // Prefer `/dev/cu.*` over `/dev/tty.*` on macOS so we never block on DCD carrier detect.
    #[cfg(target_os = "macos")]
    {
        out.retain(|p| !p.port_name.starts_with("/dev/tty."));
    }
    // On rooted Android / minimal Linux, augment `/dev/ttyACM*` via sysfs and fall back to
    // pure userspace `usbfs` (`/dev/bus/usb/BBB/DDD`) when `CONFIG_USB_ACM` is disabled in kernel.
    #[cfg(target_os = "linux")]
    {
        augment_linux_tty_acm(&mut out);
        augment_linux_usbfs_cdc(&mut out);
    }
    Ok(out)
}

#[cfg(target_os = "linux")]
fn augment_linux_tty_acm(out: &mut Vec<CdcPortEntry>) {
    use std::fs;
    use std::path::Path;

    let Ok(entries) = fs::read_dir("/sys/class/tty") else {
        return;
    };
    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        if !name.starts_with("ttyACM") {
            continue;
        }
        let dev_path = format!("/dev/{name}");
        if !Path::new(&dev_path).exists() {
            continue;
        }
        let usb_dev = Path::new("/sys/class/tty")
            .join(&name)
            .join("device")
            .join("..");
        let vid = fs::read_to_string(usb_dev.join("idVendor"))
            .ok()
            .and_then(|s| u16::from_str_radix(s.trim(), 16).ok());
        let pid = fs::read_to_string(usb_dev.join("idProduct"))
            .ok()
            .and_then(|s| u16::from_str_radix(s.trim(), 16).ok());
        let prod = fs::read_to_string(usb_dev.join("product"))
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let mfg = fs::read_to_string(usb_dev.join("manufacturer"))
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let is_chitu = vid == Some(CHITU_CDC_VID) && pid == Some(CHITU_CDC_PID);

        if let Some(existing) = out.iter_mut().find(|p| p.port_name == dev_path) {
            if existing.vid.is_none() && vid.is_some() {
                existing.vid = vid;
                existing.pid = pid;
                existing.is_chitu_cdc = is_chitu;
            }
            if existing.product.is_none() {
                existing.product = prod;
            }
            if existing.manufacturer.is_none() {
                existing.manufacturer = mfg;
            }
        } else {
            out.push(CdcPortEntry {
                port_name: dev_path,
                vid,
                pid,
                product: prod,
                manufacturer: mfg,
                serial_number: None,
                is_chitu_cdc: is_chitu,
            });
        }
    }
}

#[cfg(target_os = "linux")]
fn augment_linux_usbfs_cdc(out: &mut Vec<CdcPortEntry>) {
    use std::fs;
    use std::path::Path;

    // Prefer kernel `cdc_acm` (`/dev/ttyACM*`) whenever available.
    if out.iter().any(|p| p.is_chitu_cdc) {
        return;
    }
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return;
    };
    for entry in entries.flatten() {
        let dir = entry.path();
        let vid = fs::read_to_string(dir.join("idVendor"))
            .ok()
            .and_then(|s| u16::from_str_radix(s.trim(), 16).ok());
        let pid = fs::read_to_string(dir.join("idProduct"))
            .ok()
            .and_then(|s| u16::from_str_radix(s.trim(), 16).ok());
        if vid != Some(CHITU_CDC_VID) || pid != Some(CHITU_CDC_PID) {
            continue;
        }
        let Some(busnum) = fs::read_to_string(dir.join("busnum"))
            .ok()
            .and_then(|s| s.trim().parse::<u32>().ok())
        else {
            continue;
        };
        let Some(devnum) = fs::read_to_string(dir.join("devnum"))
            .ok()
            .and_then(|s| s.trim().parse::<u32>().ok())
        else {
            continue;
        };
        let dev_node = format!("/dev/bus/usb/{busnum:03}/{devnum:03}");
        if !Path::new(&dev_node).exists() {
            continue;
        }
        let prod = fs::read_to_string(dir.join("product"))
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let mfg = fs::read_to_string(dir.join("manufacturer"))
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());
        let port_name = format!("usbfs:{dev_node}");
        if !out.iter().any(|p| p.port_name == port_name) {
            out.push(CdcPortEntry {
                port_name,
                vid,
                pid,
                product: prod,
                manufacturer: mfg,
                serial_number: None,
                is_chitu_cdc: true,
            });
        }
    }
}

#[cfg(target_os = "linux")]
mod linux_usbfs {
    use anyhow::{bail, Context, Result};
    use std::ffi::CString;
    use std::os::unix::io::RawFd;

    const USBDEVFS_CONTROL: libc::c_ulong = 0xC018_5500;
    const USBDEVFS_BULK: libc::c_ulong = 0xC018_5502;
    const USBDEVFS_CLAIMINTERFACE: libc::c_ulong = 0x8004_550F;
    const USBDEVFS_RELEASEINTERFACE: libc::c_ulong = 0x8004_5510;
    const USBDEVFS_IOCTL: libc::c_ulong = 0xC010_5512;
    const USBDEVFS_DISCONNECT: libc::c_int = 0x0000_5516;

    /* chitu-pro2-cfw src/usb_cdc.c exact endpoints */
    const CDC_IFACE_CTRL: u32 = 0;
    const CDC_IFACE_DATA: u32 = 1;
    const CDC_EP_OUT: u32 = 0x02;
    const CDC_EP_IN: u32 = 0x83;

    #[repr(C)]
    struct UsbdevfsCtrlTransfer {
        b_request_type: u8,
        b_request: u8,
        w_value: u16,
        w_index: u16,
        w_length: u16,
        timeout: u32,
        _pad: u32,
        data: *mut libc::c_void,
    }

    #[repr(C)]
    struct UsbdevfsBulkTransfer {
        ep: u32,
        len: u32,
        timeout: u32,
        _pad: u32,
        data: *mut libc::c_void,
    }

    #[repr(C)]
    struct UsbdevfsIoctl {
        ifno: libc::c_int,
        ioctl_code: libc::c_int,
        data: *mut libc::c_void,
    }

    pub struct UsbfsCdcPort {
        fd: RawFd,
        claimed_ctrl: bool,
        claimed_data: bool,
    }

    impl UsbfsCdcPort {
        pub fn open(dev_node: &str) -> Result<Self> {
            let cpath = CString::new(dev_node)?;
            let fd = unsafe { libc::open(cpath.as_ptr(), libc::O_RDWR | libc::O_CLOEXEC) };
            if fd < 0 {
                return Err(std::io::Error::last_os_error())
                    .with_context(|| format!("opening usbfs node {dev_node} (requires root)"));
            }

            let mut port = Self {
                fd,
                claimed_ctrl: false,
                claimed_data: false,
            };

            // Detach any kernel driver if bound, then claim Control (0) & Data (1) interfaces.
            for iface in [CDC_IFACE_CTRL, CDC_IFACE_DATA] {
                let mut disc = UsbdevfsIoctl {
                    ifno: iface as libc::c_int,
                    ioctl_code: USBDEVFS_DISCONNECT,
                    data: std::ptr::null_mut(),
                };
                let _ = unsafe { libc::ioctl(fd, USBDEVFS_IOCTL as _, &mut disc as *mut _) };

                let mut ifno = iface;
                let rc = unsafe {
                    libc::ioctl(fd, USBDEVFS_CLAIMINTERFACE as _, &mut ifno as *mut u32)
                };
                if rc < 0 {
                    let err = std::io::Error::last_os_error();
                    bail!("USBDEVFS_CLAIMINTERFACE({iface}) on {dev_node} failed: {err}");
                }
                if iface == CDC_IFACE_CTRL {
                    port.claimed_ctrl = true;
                } else {
                    port.claimed_data = true;
                }
            }

            port.set_dtr_rts(true)?;
            Ok(port)
        }

        pub fn set_dtr_rts(&self, active: bool) -> Result<()> {
            let mut ctrl = UsbdevfsCtrlTransfer {
                b_request_type: 0x21, /* Host->Dev | Class | Interface */
                b_request: 0x22,      /* SET_CONTROL_LINE_STATE */
                w_value: if active { 0x0003 } else { 0x0000 }, /* DTR | RTS */
                w_index: CDC_IFACE_CTRL as u16,
                w_length: 0,
                timeout: 200,
                _pad: 0,
                data: std::ptr::null_mut(),
            };
            let rc = unsafe {
                libc::ioctl(
                    self.fd,
                    USBDEVFS_CONTROL as _,
                    &mut ctrl as *mut UsbdevfsCtrlTransfer,
                )
            };
            if rc < 0 {
                return Err(std::io::Error::last_os_error())
                    .context("usbfs SET_CONTROL_LINE_STATE (DTR/RTS)");
            }
            Ok(())
        }

        pub fn read_chunk(&self, buf: &mut [u8], timeout_ms: u32) -> Result<usize> {
            let req_len = buf.len().min(64) as u32;
            let mut bulk = UsbdevfsBulkTransfer {
                ep: CDC_EP_IN,
                len: req_len,
                timeout: timeout_ms,
                _pad: 0,
                data: buf.as_mut_ptr() as *mut libc::c_void,
            };
            let rc = unsafe {
                libc::ioctl(
                    self.fd,
                    USBDEVFS_BULK as _,
                    &mut bulk as *mut UsbdevfsBulkTransfer,
                )
            };
            if rc < 0 {
                let err = std::io::Error::last_os_error();
                match err.raw_os_error() {
                    Some(libc::ETIMEDOUT) | Some(libc::EAGAIN) | Some(libc::EINTR) => return Ok(0),
                    _ => return Err(err).context("usbfs BULK IN (0x83)"),
                }
            }
            Ok(rc as usize)
        }

        pub fn write_all(&self, data: &[u8]) -> Result<()> {
            let mut off = 0usize;
            while off < data.len() {
                let chunk_len = (data.len() - off).min(64);
                let mut bulk = UsbdevfsBulkTransfer {
                    ep: CDC_EP_OUT,
                    len: chunk_len as u32,
                    timeout: 300,
                    _pad: 0,
                    data: data[off..].as_ptr() as *mut libc::c_void,
                };
                let rc = unsafe {
                    libc::ioctl(
                        self.fd,
                        USBDEVFS_BULK as _,
                        &mut bulk as *mut UsbdevfsBulkTransfer,
                    )
                };
                if rc < 0 {
                    return Err(std::io::Error::last_os_error()).context("usbfs BULK OUT (0x02)");
                }
                if rc == 0 {
                    bail!("usbfs BULK OUT (0x02) wrote 0 bytes");
                }
                off += rc as usize;
            }
            Ok(())
        }
    }

    impl Drop for UsbfsCdcPort {
        fn drop(&mut self) {
            let _ = self.set_dtr_rts(false);
            if self.claimed_data {
                let mut ifno = CDC_IFACE_DATA;
                let _ = unsafe {
                    libc::ioctl(self.fd, USBDEVFS_RELEASEINTERFACE as _, &mut ifno as *mut u32)
                };
            }
            if self.claimed_ctrl {
                let mut ifno = CDC_IFACE_CTRL;
                let _ = unsafe {
                    libc::ioctl(self.fd, USBDEVFS_RELEASEINTERFACE as _, &mut ifno as *mut u32)
                };
            }
            unsafe {
                libc::close(self.fd);
            }
        }
    }
}

fn classify_port(info: SerialPortInfo) -> CdcPortEntry {
    match info.port_type {
        SerialPortType::UsbPort(u) => {
            let is_chitu = u.vid == CHITU_CDC_VID && u.pid == CHITU_CDC_PID;
            CdcPortEntry {
                port_name: info.port_name,
                vid: Some(u.vid),
                pid: Some(u.pid),
                product: u.product,
                manufacturer: u.manufacturer,
                serial_number: u.serial_number,
                is_chitu_cdc: is_chitu,
            }
        }
        _ => CdcPortEntry {
            port_name: info.port_name,
            vid: None,
            pid: None,
            product: None,
            manufacturer: None,
            serial_number: None,
            is_chitu_cdc: false,
        },
    }
}

/// Resolve an explicit `--port` or auto-detect the connected `1209:5242` CDC port.
pub fn resolve_cdc_port(explicit: Option<&str>) -> Result<String> {
    if let Some(p) = explicit {
        if !p.trim().is_empty() {
            return Ok(p.trim().to_string());
        }
    }
    let ports = enumerate_serial_ports()?;
    let matches: Vec<_> = ports.into_iter().filter(|p| p.is_chitu_cdc).collect();
    match matches.len() {
        0 => bail!(
            "No chitu-pro2-cfw USB CDC console (VID {:04X}:PID {:04X}) detected. \
             Hold CFG while plugging USB, or send kr 0x53/12, or pass --port explicitly.",
            CHITU_CDC_VID,
            CHITU_CDC_PID
        ),
        1 => Ok(matches[0].port_name.clone()),
        n => {
            let list: Vec<_> = matches.iter().map(|m| m.port_name.as_str()).collect();
            bail!(
                "Multiple ({n}) chitu-pro2-cfw CDC ports found ({}); pass --port to choose one.",
                list.join(", ")
            );
        }
    }
}

enum CdcTransport {
    Serial(Box<dyn SerialPort>),
    #[cfg(target_os = "linux")]
    Usbfs(linux_usbfs::UsbfsCdcPort),
}

impl CdcTransport {
    fn read_once(&mut self, buf: &mut [u8]) -> Result<usize> {
        match self {
            CdcTransport::Serial(port) => match port.read(buf) {
                Ok(n) => Ok(n),
                Err(e)
                    if e.kind() == std::io::ErrorKind::TimedOut
                        || e.kind() == std::io::ErrorKind::WouldBlock =>
                {
                    Ok(0)
                }
                Err(e) => Err(e.into()),
            },
            #[cfg(target_os = "linux")]
            CdcTransport::Usbfs(u) => u.read_chunk(buf, 25),
        }
    }

    fn write_and_flush(&mut self, data: &[u8]) -> Result<()> {
        match self {
            CdcTransport::Serial(port) => {
                port.write_all(data)?;
                port.flush()?;
                Ok(())
            }
            #[cfg(target_os = "linux")]
            CdcTransport::Usbfs(u) => u.write_all(data),
        }
    }

    fn close_cleanly(self) {
        match self {
            CdcTransport::Serial(mut port) => {
                let _ = port.clear(ClearBuffer::All);
                let _ = port.write_data_terminal_ready(false);
                let _ = port.write_request_to_send(false);
                drop(port);
            }
            #[cfg(target_os = "linux")]
            CdcTransport::Usbfs(u) => drop(u),
        }
    }
}

pub struct CdcClient {
    port_name: String,
    transport: Option<CdcTransport>,
}

impl CdcClient {
    pub fn open(port_name: &str) -> Result<Self> {
        #[cfg(target_os = "linux")]
        if port_name.starts_with("usbfs:") || port_name.starts_with("/dev/bus/usb/") {
            let dev_node = port_name.strip_prefix("usbfs:").unwrap_or(port_name);
            let u = linux_usbfs::UsbfsCdcPort::open(dev_node)?;
            let mut client = Self {
                port_name: port_name.to_string(),
                transport: Some(CdcTransport::Usbfs(u)),
            };
            let _ = client.drain(Duration::from_millis(250));
            return Ok(client);
        }

        let mut port = serialport::new(port_name, CHITU_CDC_BAUD)
            .timeout(Duration::from_millis(25))
            .open()
            .with_context(|| format!("opening CDC serial port {port_name}"))?;

        // Firmware gates CDC TX on `usb_cdc_dtr_active()`.
        let _ = port.write_data_terminal_ready(true);
        let _ = port.write_request_to_send(true);
        let _ = port.clear(ClearBuffer::Input);

        let mut client = Self {
            port_name: port_name.to_string(),
            transport: Some(CdcTransport::Serial(port)),
        };
        // Drain initial banner / prompt cleanly.
        let _ = client.drain(Duration::from_millis(250));
        Ok(client)
    }

    pub fn drain(&mut self, duration: Duration) -> Result<String> {
        let port = self.transport.as_mut().context("CDC port already closed")?;
        let deadline = Instant::now() + duration;
        let mut out = Vec::with_capacity(1024);
        let mut buf = [0u8; 1024];

        while Instant::now() < deadline {
            match port.read_once(&mut buf) {
                Ok(0) => thread::sleep(Duration::from_millis(5)),
                Ok(n) => out.extend_from_slice(&buf[..n]),
                Err(e) => return Err(e).with_context(|| format!("reading {}", self.port_name)),
            }
        }
        Ok(String::from_utf8_lossy(&out).into_owned())
    }

    /// Send a single CLI command and collect its output up to `max_wait`,
    /// returning early once `chitu> ` prompt arrives after at least `min_wait`.
    pub fn cmd(&mut self, line: &str, max_wait: Duration) -> Result<String> {
        let port = self.transport.as_mut().context("CDC port already closed")?;
        let mut payload = Vec::with_capacity(line.len() + 2);
        payload.extend_from_slice(line.as_bytes());
        payload.extend_from_slice(b"\r\n");

        port.write_and_flush(&payload)
            .with_context(|| format!("writing `{line}` to {}", self.port_name))?;

        let start = Instant::now();
        let deadline = start + max_wait;
        let min_wait = Duration::from_millis(45);
        let mut out = Vec::with_capacity(2048);
        let mut buf = [0u8; 1024];

        while Instant::now() < deadline {
            match port.read_once(&mut buf) {
                Ok(0) => {
                    if start.elapsed() >= min_wait && ends_with_prompt(&out) {
                        break;
                    }
                    thread::sleep(Duration::from_millis(5));
                }
                Ok(n) => {
                    out.extend_from_slice(&buf[..n]);
                    if start.elapsed() >= min_wait && ends_with_prompt(&out) {
                        break;
                    }
                }
                Err(e) => {
                    return Err(e)
                        .with_context(|| format!("reading reply for `{line}` on {}", self.port_name))
                }
            }
        }

        Ok(String::from_utf8_lossy(&out).into_owned())
    }

    /// Safely trigger a USB-dropping firmware command (`reboot`, `uboot`, `mode ns`, etc.):
    /// writes & flushes the command and IMMEDIATELY clears + closes the OS handle BEFORE
    /// the firmware disconnects the USB PHY (250 ms grace window), preventing Windows
    /// `usbser.sys` surprise-removal IRP hangs.
    pub fn send_disconnecting_cmd(mut self, line: &str) -> Result<()> {
        if let Some(mut port) = self.transport.take() {
            let mut payload = Vec::with_capacity(line.len() + 2);
            payload.extend_from_slice(line.as_bytes());
            payload.extend_from_slice(b"\r\n");
            port.write_and_flush(&payload)
                .with_context(|| format!("writing `{line}` to {}", self.port_name))?;
            // Let the short ASCII command packet leave the host USB controller (~10 ms),
            // then immediately drop DTR and close the handle well inside firmware's 250 ms grace window!
            thread::sleep(Duration::from_millis(15));
            port.close_cleanly();
        }
        Ok(())
    }

    pub fn safe_reboot(self, to_uboot: bool) -> Result<()> {
        let cmd = if to_uboot { "uboot" } else { "reboot" };
        self.send_disconnecting_cmd(cmd)
    }
}

impl Drop for CdcClient {
    fn drop(&mut self) {
        if let Some(port) = self.transport.take() {
            port.close_cleanly();
        }
    }
}

fn ends_with_prompt(bytes: &[u8]) -> bool {
    bytes.ends_with(b"chitu> ") || bytes.ends_with(b"\nchitu>")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prompt_detection_handles_standard_prompt() {
        assert!(ends_with_prompt(b"CPU=96MHz\r\nchitu> "));
        assert!(ends_with_prompt(b"OK\nchitu>"));
        assert!(!ends_with_prompt(b"CPU=96MHz\r\n"));
    }
}
