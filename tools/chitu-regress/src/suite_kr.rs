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

        let needle = name_filter.to_ascii_lowercase();
        let deadline = Instant::now() + Duration::from_secs(scan_secs.max(3));
        let mut found: Option<Peripheral> = None;

        while Instant::now() < deadline {
            let peripherals = adapter.peripherals().await?;
            for p in peripherals {
                if let Ok(Some(props)) = p.properties().await {
                    let name_match = props
                        .local_name
                        .as_deref()
                        .map(|n| n.to_ascii_lowercase().contains(&needle))
                        .unwrap_or(false);
                    let svc_match = props.services.contains(&KR_SVC_UUID);
                    if name_match || svc_match {
                        found = Some(p);
                        break;
                    }
                }
            }
            if found.is_some() {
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
        Ok(format!(
            "{}B reassembled, {} remap slots parsed cleanly",
            full.len(),
            entries.len()
        ))
    }
    .await;
    record_async_check(&mut rpt, "KR4", "20-Key Remap Table Dump (0x6C/11)", t0, kr4_res);

    if opts.read_only {
        rpt.record_skip("KR5", "M3 Multi-Key Remap Write+Restore", "--read-only set");
        rpt.record_skip("KR6", "Stick Deadzone Write+Restore", "--read-only set");
        rpt.record_skip("KR7", "Sleep Timer Write+Restore", "--read-only set");
    } else {
        // KR5: M3 (0x03) remap write + readback + GUARANTEED restore
        let t0 = Instant::now();
        let kr5_res: Result<String> = async {
            let sn0 = client.next_sn();
            let orig_raw = client
                .transact(&[0x06, 0x6C, 0x12, 0x00, KR_KEY_M3, sn0], 0x6C, Some(0x12), Duration::from_millis(1200))
                .await?;
            let orig = parse_6c_12_single(&orig_raw, KR_KEY_M3)?;

            let test_entry = RemapSlotEntry {
                src_kr: KR_KEY_M3,
                groups: vec![(0x00, vec![0xA4, 0xA7])], // L + ZL combo on M3
            };
            let sn1 = client.next_sn();
            let set_pkt = build_6c_10_set(0x00, &test_entry, sn1);
            let write_res: Result<()> = async {
                let _ack = client
                    .transact(&set_pkt, 0x6C, Some(0x10), Duration::from_millis(1200))
                    .await?;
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

            // ALWAYS restore original M3 entry even if verification above failed!
            let sn_r = client.next_sn();
            let restore_pkt = build_6c_10_set(0x00, &orig, sn_r);
            let restore_res: Result<()> = async {
                let _ = client
                    .transact(&restore_pkt, 0x6C, Some(0x10), Duration::from_millis(1200))
                    .await?;
                let sn_v = client.next_sn();
                let vr_raw = client
                    .transact(&[0x06, 0x6C, 0x12, 0x00, KR_KEY_M3, sn_v], 0x6C, Some(0x12), Duration::from_millis(1200))
                    .await?;
                let vr = parse_6c_12_single(&vr_raw, KR_KEY_M3)?;
                ensure!(vr == orig, "failed to restore original M3 remap");
                Ok(())
            }
            .await;

            write_res?;
            restore_res?;
            Ok(format!(
                "M3 write [0xA4,0xA7] -> readback OK -> restored original ({} group(s))",
                orig.groups.len()
            ))
        }
        .await;
        record_async_check(&mut rpt, "KR5", "M3 Multi-Key Remap Write+Restore (0x6C/10,12)", t0, kr5_res);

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

            let test_in = if orig_in == 7 { 9 } else { 7 };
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

            // ALWAYS restore original deadzone
            let restore_res: Result<()> = async {
                let sn_r = client.next_sn();
                let _ = client
                    .transact(&[0x07, 0x3F, 0x1D, 0x00, orig_in, orig_out, sn_r], 0x3F, Some(0x1D), Duration::from_millis(1200))
                    .await?;
                let sn_v = client.next_sn();
                let vr = client
                    .transact(&[0x05, 0x3F, 0x1E, 0x00, sn_v], 0x3F, Some(0x1E), Duration::from_millis(1200))
                    .await?;
                ensure!(
                    vr.len() >= 9 && vr[4] == orig_in && vr[5] == orig_out,
                    "failed to restore original stick deadzone ({orig_in},{orig_out})"
                );
                Ok(())
            }
            .await;

            write_res?;
            restore_res?;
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

            // ALWAYS restore original sleep_min
            let restore_res: Result<()> = async {
                let sn_r = client.next_sn();
                let _ = client
                    .transact(&[0x06, 0x33, 0x01, 0x00, orig_mins, sn_r], 0x33, Some(0x01), Duration::from_millis(1200))
                    .await?;
                let sn_v = client.next_sn();
                let vr = client
                    .transact(&[0x05, 0x32, 0x01, 0x00, sn_v], 0x32, Some(0x01), Duration::from_millis(1200))
                    .await?;
                ensure!(
                    vr.len() >= 6 && vr[4] == orig_mins,
                    "failed to restore original sleep timer {orig_mins}m"
                );
                Ok(())
            }
            .await;

            write_res?;
            restore_res?;
            Ok(format!(
                "Sleep timer {orig_mins}m -> {test_mins}m -> restored {orig_mins}m"
            ))
        }
        .await;
        record_async_check(&mut rpt, "KR7", "Sleep Timer Write+Restore (0x33/01,32/01)", t0, kr7_res);
    }

    client.disconnect().await;
    Ok(rpt)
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
}
