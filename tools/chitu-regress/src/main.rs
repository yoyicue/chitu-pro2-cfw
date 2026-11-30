// SPDX-License-Identifier: GPL-3.0-or-later
//! `chitu-regress`: Cross-platform (Windows / macOS / Linux) automated functional regression
//! and HIL release qualification CLI for `chitu-pro2-cfw`.

mod cdc;
mod evdev_raw;
mod hid_backend;
mod report;
mod suite_hil;
mod suite_interactive;
mod suite_kr;
mod suite_switch;
mod suite_xbox;

use anyhow::{bail, Result};
#[cfg(feature = "desktop")]
use btleplug::api::{Central, Manager as _, Peripheral as _, ScanFilter};
#[cfg(feature = "desktop")]
use btleplug::platform::Manager;
use clap::{Args, Parser, Subcommand, ValueEnum};
#[cfg(feature = "desktop")]
use gilrs::Gilrs;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Duration;
#[cfg(feature = "desktop")]
use std::time::Instant;

use crate::cdc::{enumerate_serial_ports, resolve_cdc_port, CdcClient, CHITU_CDC_PID, CHITU_CDC_VID};
use crate::hid_backend::{BusType, HidApi};
use crate::report::{RegressionReport, SuiteReport};
use crate::suite_hil::{run_hil_suite, HilOptions};
use crate::suite_interactive::{
    run_interactive_suite, InteractiveBackendPref, InteractiveOptions,
};
#[cfg(feature = "desktop")]
use crate::suite_kr::KR_SVC_UUID;
use crate::suite_kr::{
    request_usb_cdc_via_kr, run_kr_suite, KrOptions, KrTransportPref, KR_BLE_DEFAULT_NAME,
};
use crate::suite_switch::{
    run_switch_suite, SwitchOptions, SwitchTransportPref, SWITCH_PRO_PID, SWITCH_PRO_VID,
};
use crate::suite_xbox::{
    has_win_xinput_controller, is_xbox_controller_pid, run_xbox_suite, xbox_pid_label, XboxOptions,
    XBOX_VID,
};

#[derive(Parser, Debug)]
#[command(
    name = "chitu-regress",
    version,
    about = "Cross-platform (Windows/macOS/Linux) automated regression & HIL CLI for chitu-pro2-cfw"
)]
struct Cli {
    /// Export full structured test results to a JSON file
    #[arg(long, global = true, value_name = "PATH")]
    report_json: Option<PathBuf>,

    /// Export a human-readable Markdown acceptance checklist report
    #[arg(long, global = true, value_name = "PATH")]
    report_md: Option<PathBuf>,

    #[command(subcommand)]
    command: Commands,
}

#[derive(Subcommand, Debug)]
enum Commands {
    /// Discover connected chitu-pro2-cfw USB CDC, HID (Switch/Xbox), OS Gamepads, and optional BLE kr
    Scan(ScanArgs),
    /// Suite 1: Hardware-In-the-Loop 8-item release qualification gate over USB CDC (1209:5242)
    Hil(HilArgs),
    /// Suite 2: Switch Pro (057E:2009) USB & Bluetooth HID protocol regression
    Switch(SwitchArgs),
    /// Suite 3: Wired Xbox (045E:028E/0B12) & Wireless BT/BLE Xbox (045E:02E0/0B13) regression
    Xbox(XboxArgs),
    /// Suite 4: Mobapad App `kr` protocol regression over USB HID (0x05/0x04) or BLE GATT (0xFF00)
    Kr(KrArgs),
    /// Suite 5: Guided human-in-the-loop button, stick sweep, and 6-axis IMU acceptance test
    Interactive(InteractiveArgs),
    /// Auto-detect connected transports and run all applicable automated suites (hil/switch/xbox/kr)
    All(AllArgs),
    /// Safely trigger CDC `reboot`, `uboot`, or `mode <ns|x360|gip|auto>` (drops COM handle before USB reset)
    Reboot(RebootArgs),
    /// Execute a single safe RAII CDC diagnostic command (e.g. `info`, `bt`, `bt adv kr`)
    Cdc(CdcCmdArgs),
}

#[derive(Args, Debug)]
struct CdcCmdArgs {
    /// Explicit CDC serial port (auto-detects 1209:5242 if omitted)
    #[arg(long)]
    port: Option<String>,
    /// Maximum reply wait in milliseconds
    #[arg(long, default_value_t = 500)]
    wait_ms: u64,
    /// CDC command string to send (do not use for `reboot`/`uboot`/`mode`; use `reboot` subcommand instead)
    command: String,
}

#[derive(Args, Debug)]
struct ScanArgs {
    /// Also perform a 4-second BLE scan for `Mobapad-Pro2-HD` (0xFF00)
    #[arg(long)]
    ble: bool,
}

#[derive(Args, Debug)]
struct HilArgs {
    /// Explicit CDC serial port (e.g. COM3, /dev/cu.usbmodem*, /dev/ttyACM0); auto-detects 1209:5242 if omitted
    #[arg(long)]
    port: Option<String>,
    /// Fail G8 if Switch/Xbox Classic EDR is not actively connected
    #[arg(long)]
    require_edr_conn: bool,
    /// Do not send `bt edr conn` at end of G8 when EDR is idle
    #[arg(long)]
    no_arm_edr: bool,
}

#[derive(ValueEnum, Clone, Copy, Debug)]
enum SwitchTransportArg {
    Auto,
    Usb,
    Bt,
}

#[derive(Args, Debug)]
struct SwitchArgs {
    /// Transport selection: auto (prefers USB), usb, or bt
    #[arg(long, value_enum, default_value_t = SwitchTransportArg::Auto)]
    transport: SwitchTransportArg,
    /// Include optional 0x31 NFC/MCU & CRC8-SMBUS verification (auto-restores 0x30 afterwards)
    #[arg(long)]
    test_nfc: bool,
    /// Verify 0x6050 SPI color write-readback and restore original bytes (Pro2-HD CFW only)
    #[arg(long)]
    test_spi_write: bool,
    /// Skip HD Rumble 0x10 actuator pulse
    #[arg(long)]
    skip_rumble: bool,
    /// Do not fail rest-state check if buttons/sticks are currently held
    #[arg(long)]
    allow_pressed: bool,
}

#[derive(Args, Debug)]
struct XboxArgs {
    /// Skip FF / PID rumble actuator pulse
    #[arg(long)]
    skip_rumble: bool,
    /// Do not fail rest-state check if buttons/sticks are currently held
    #[arg(long)]
    allow_pressed: bool,
}

#[derive(ValueEnum, Clone, Copy, Debug)]
enum KrTransportArg {
    Auto,
    Usb,
    Ble,
}

#[derive(Args, Debug)]
struct KrArgs {
    /// Transport selection: auto (prefers USB 0x05/0x04), usb, or ble
    #[arg(long, value_enum, default_value_t = KrTransportArg::Auto)]
    transport: KrTransportArg,
    /// BLE peripheral name substring to match
    #[arg(long, default_value = KR_BLE_DEFAULT_NAME)]
    ble_name: String,
    /// BLE scan timeout in seconds
    #[arg(long, default_value_t = 8)]
    ble_scan_secs: u64,
    /// Only execute read/dump checks (skip write+restore checks KR5/KR6/KR7)
    #[arg(long)]
    read_only: bool,
    /// Run interactive guided 0x07 App keycode verification across physical buttons
    #[arg(long)]
    keytest: bool,
    /// Per-button timeout in seconds for `--keytest`
    #[arg(long, default_value_t = 10)]
    keytest_timeout_secs: u64,
}

#[derive(ValueEnum, Clone, Copy, Debug)]
enum InteractiveBackendArg {
    Auto,
    Switch,
    Cdc,
}

#[derive(Args, Debug)]
struct InteractiveArgs {
    /// Live input backend: auto (prefers Switch HID), switch, or cdc
    #[arg(long, value_enum, default_value_t = InteractiveBackendArg::Auto)]
    backend: InteractiveBackendArg,
    /// Explicit CDC port when using --backend cdc
    #[arg(long)]
    port: Option<String>,
    /// Per-prompt timeout in seconds
    #[arg(long, default_value_t = 12)]
    timeout_secs: u64,
    /// Skip dual Hall stick 360-degree sweep checks
    #[arg(long)]
    skip_sticks: bool,
    /// Skip 6-axis IMU Pitch/Yaw/Roll tilt checks
    #[arg(long)]
    skip_imu: bool,
}

#[derive(Args, Debug)]
struct AllArgs {
    /// Explicit CDC serial port for HIL suite
    #[arg(long)]
    port: Option<String>,
    /// Also attempt BLE GATT scan for `kr` suite if USB kr tunnel is absent
    #[arg(long)]
    include_ble_kr: bool,
    /// Skip rumble checks across Switch & Xbox suites
    #[arg(long)]
    skip_rumble: bool,
    /// Read-only `kr` suite (skip write+restore checks)
    #[arg(long)]
    kr_read_only: bool,
    /// Fail if zero suites could run (default: fail when no target hardware detected)
    #[arg(long)]
    allow_empty: bool,
}

#[derive(ValueEnum, Clone, Copy, Debug)]
enum RebootTarget {
    /// Clean firmware soft reset (`reboot`)
    Reboot,
    /// Reboot into JieLi BR23UBOOT1.00 USB flasher (`4c4a:2342`)
    Uboot,
    /// Hot-switch USB profile to Switch Pro (`mode ns`)
    Ns,
    /// Hot-switch USB profile to Xbox 360 XInput (`mode x360`)
    X360,
    /// Hot-switch USB profile to Xbox Series GIP (`mode gip`)
    Gip,
    /// Return to automatic rear-switch USB profile (`mode auto`)
    Auto,
    /// Hands-free switch USB back to CDC (1209:5242) via `kr 0x53/12` (USB HID 0x05 or BLE GATT)
    Cdc,
}

#[derive(Args, Debug)]
struct RebootArgs {
    /// Explicit CDC serial port (auto-detects 1209:5242 if omitted)
    #[arg(long)]
    port: Option<String>,
    /// Target state to switch/reboot into
    #[arg(long, value_enum, default_value_t = RebootTarget::Reboot)]
    target: RebootTarget,
    /// Transport for `--target cdc` (auto prefers USB 0x05/0x04, falls back to BLE)
    #[arg(long, value_enum, default_value_t = KrTransportArg::Auto)]
    kr_transport: KrTransportArg,
}

#[tokio::main]
async fn main() -> ExitCode {
    match run().await {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(err) => {
            eprintln!("error: {err:#}");
            ExitCode::from(2)
        }
    }
}

async fn run() -> Result<bool> {
    let cli = Cli::parse();
    let mut report = RegressionReport::new();

    match cli.command {
        Commands::Scan(args) => {
            run_scan(args.ble).await?;
            return Ok(true);
        }
        Commands::Reboot(args) => {
            run_reboot(&args).await?;
            return Ok(true);
        }
        Commands::Cdc(args) => {
            let port = resolve_cdc_port(args.port.as_deref())?;
            let mut client = CdcClient::open(&port)?;
            let out = client.cmd(&args.command, Duration::from_millis(args.wait_ms))?;
            print!("{out}");
            return Ok(true);
        }
        Commands::Hil(args) => {
            let s = run_hil_suite(&HilOptions {
                port: args.port,
                require_edr_conn: args.require_edr_conn,
                arm_edr_conn: !args.no_arm_edr,
            })?;
            report.add_suite(s);
        }
        Commands::Switch(args) => {
            let pref = match args.transport {
                SwitchTransportArg::Auto => SwitchTransportPref::Auto,
                SwitchTransportArg::Usb => SwitchTransportPref::Usb,
                SwitchTransportArg::Bt => SwitchTransportPref::Bt,
            };
            let s = run_switch_suite(&SwitchOptions {
                transport: pref,
                test_nfc: args.test_nfc,
                test_spi_write: args.test_spi_write,
                skip_rumble: args.skip_rumble,
                allow_pressed: args.allow_pressed,
            })?;
            report.add_suite(s);
        }
        Commands::Xbox(args) => {
            let s = run_xbox_suite(&XboxOptions {
                skip_rumble: args.skip_rumble,
                allow_pressed: args.allow_pressed,
            })?;
            report.add_suite(s);
        }
        Commands::Kr(args) => {
            let pref = match args.transport {
                KrTransportArg::Auto => KrTransportPref::Auto,
                KrTransportArg::Usb => KrTransportPref::Usb,
                KrTransportArg::Ble => KrTransportPref::Ble,
            };
            let s = run_kr_suite(&KrOptions {
                transport: pref,
                ble_name: args.ble_name,
                ble_scan_secs: args.ble_scan_secs,
                read_only: args.read_only,
                interactive_keytest: args.keytest,
                keytest_timeout_secs: args.keytest_timeout_secs,
            })
            .await?;
            report.add_suite(s);
        }
        Commands::Interactive(args) => {
            let backend = match args.backend {
                InteractiveBackendArg::Auto => InteractiveBackendPref::Auto,
                InteractiveBackendArg::Switch => InteractiveBackendPref::Switch,
                InteractiveBackendArg::Cdc => InteractiveBackendPref::Cdc,
            };
            let s = run_interactive_suite(&InteractiveOptions {
                backend,
                port: args.port,
                timeout_secs: args.timeout_secs,
                skip_sticks: args.skip_sticks,
                skip_imu: args.skip_imu,
            })?;
            report.add_suite(s);
        }
        Commands::All(args) => {
            run_all_detected(&args, &mut report).await?;
        }
    }

    report.print_summary();
    if let Some(ref p) = cli.report_json {
        report.write_json(p)?;
        println!("Wrote JSON report: {}", p.display());
    }
    if let Some(ref p) = cli.report_md {
        report.write_markdown(p)?;
        println!("Wrote Markdown report: {}", p.display());
    }

    Ok(report.all_passed())
}

async fn run_all_detected(args: &AllArgs, report: &mut RegressionReport) -> Result<()> {
    let mut executed = 0usize;

    // 1. CDC HIL Gate if 1209:5242 (or explicit --port) is present
    let cdc_port = resolve_cdc_port(args.port.as_deref()).ok();
    if let Some(p) = cdc_port {
        println!("\n--- Running Suite: HIL ({p}) ---");
        let s = run_hil_suite(&HilOptions {
            port: Some(p),
            require_edr_conn: false,
            arm_edr_conn: true,
        })?;
        report.add_suite(s);
        executed += 1;
    } else {
        let mut sk = SuiteReport::new("hil", "not connected");
        sk.record_skip("HIL", "HIL Qualification Gate", "No 1209:5242 CDC port detected");
        report.add_suite(sk);
    }

    // Check HID devices once for Switch Pro / Xbox / USB kr
    let (has_switch_any, has_switch_usb, has_xbox_hid) = probe_hid_targets();
    let has_xbox_gilrs = probe_xbox_gilrs();

    // 2. Switch Pro HID suite
    if has_switch_any {
        println!("\n--- Running Suite: Switch Pro HID ---");
        let s = run_switch_suite(&SwitchOptions {
            transport: SwitchTransportPref::Auto,
            test_nfc: false,
            test_spi_write: false,
            skip_rumble: args.skip_rumble,
            allow_pressed: false,
        })?;
        report.add_suite(s);
        executed += 1;
    } else {
        let mut sk = SuiteReport::new("switch", "not connected");
        sk.record_skip("SW", "Switch Pro Protocol", "No 057E:2009 HID device detected");
        report.add_suite(sk);
    }

    // 3. Xbox suite (Wired X360/GIP or Wireless BT/BLE)
    if has_xbox_hid || has_xbox_gilrs {
        println!("\n--- Running Suite: Xbox Gamepad/HID ---");
        let s = run_xbox_suite(&XboxOptions {
            skip_rumble: args.skip_rumble,
            allow_pressed: false,
        })?;
        report.add_suite(s);
        executed += 1;
    } else {
        let mut sk = SuiteReport::new("xbox", "not connected");
        sk.record_skip("XB", "Xbox Wired/BT Profile", "No 045E:* Xbox controller detected");
        report.add_suite(sk);
    }

    // 4. Mobapad `kr` suite (USB tunnel or optional BLE)
    if has_switch_usb || args.include_ble_kr {
        let pref = if has_switch_usb {
            KrTransportPref::Usb
        } else {
            KrTransportPref::Ble
        };
        println!("\n--- Running Suite: Mobapad kr ({pref:?}) ---");
        match run_kr_suite(&KrOptions {
            transport: pref,
            ble_name: KR_BLE_DEFAULT_NAME.to_string(),
            ble_scan_secs: 6,
            read_only: args.kr_read_only,
            interactive_keytest: false,
            keytest_timeout_secs: 10,
        })
        .await
        {
            Ok(s) => {
                report.add_suite(s);
                executed += 1;
            }
            Err(e) if !has_switch_usb => {
                let mut sk = SuiteReport::new("kr", "BLE not found");
                sk.record_skip("KR", "Mobapad kr BLE", format!("{e:#}"));
                report.add_suite(sk);
            }
            Err(e) => return Err(e),
        }
    } else {
        let mut sk = SuiteReport::new("kr", "not connected");
        sk.record_skip(
            "KR",
            "Mobapad kr Protocol",
            "No USB Switch 0x05/0x04 tunnel detected (pass --include-ble-kr to scan BLE)",
        );
        report.add_suite(sk);
    }

    if executed == 0 && !args.allow_empty {
        bail!(
            "No chitu-pro2-cfw hardware detected on CDC, Switch HID, or Xbox Gamepad interfaces. \
             Run `chitu-regress scan` to inspect connected devices."
        );
    }
    Ok(())
}

fn probe_hid_targets() -> (bool, bool, bool) {
    let Ok(api) = HidApi::new() else {
        return (false, false, false);
    };
    let mut sw_any = false;
    let mut sw_usb = false;
    let mut xb_hid = false;
    for d in api.device_list() {
        if d.vendor_id() == SWITCH_PRO_VID && d.product_id() == SWITCH_PRO_PID {
            sw_any = true;
            if !matches!(d.bus_type(), BusType::Bluetooth) {
                sw_usb = true;
            }
        }
        if d.vendor_id() == XBOX_VID && is_xbox_controller_pid(d.product_id()) {
            xb_hid = true;
        }
    }
    (sw_any, sw_usb, xb_hid)
}

fn probe_xbox_gilrs() -> bool {
    if has_win_xinput_controller() {
        return true;
    }
    #[cfg(feature = "desktop")]
    {
        let Ok(g) = Gilrs::new() else {
            return false;
        };
        g.gamepads().any(|(_, gp)| {
            let vid = gp.vendor_id().unwrap_or(0);
            let pid = gp.product_id().unwrap_or(0);
            (vid == XBOX_VID && is_xbox_controller_pid(pid))
                || gp.name().to_ascii_lowercase().contains("xbox")
                || gp.name().to_ascii_lowercase().contains("xinput")
        })
    }
    #[cfg(all(target_os = "linux", not(feature = "desktop")))]
    {
        crate::evdev_raw::linux_evdev::enumerate_gamepads()
            .into_iter()
            .any(|d| {
                (d.vendor_id == XBOX_VID && is_xbox_controller_pid(d.product_id))
                    || d.name.to_ascii_lowercase().contains("xbox")
                    || d.name.to_ascii_lowercase().contains("xinput")
            })
    }
    #[cfg(all(not(target_os = "linux"), not(feature = "desktop")))]
    {
        false
    }
}

async fn run_reboot(args: &RebootArgs) -> Result<()> {
    if matches!(args.target, RebootTarget::Cdc) {
        let pref = match args.kr_transport {
            KrTransportArg::Auto => KrTransportPref::Auto,
            KrTransportArg::Usb => KrTransportPref::Usb,
            KrTransportArg::Ble => KrTransportPref::Ble,
        };
        println!("Sending `kr 0x53/12` (switch USB -> CDC 1209:5242) via {pref:?}...");
        let via = request_usb_cdc_via_kr(&KrOptions {
            transport: pref,
            ble_name: KR_BLE_DEFAULT_NAME.to_string(),
            ble_scan_secs: 8,
            read_only: true,
            interactive_keytest: false,
            keytest_timeout_secs: 10,
        })
        .await?;
        println!("Done ({via} ACKed 0x53/12; CDC 1209:5242 will re-enumerate).");
        return Ok(());
    }

    let port = resolve_cdc_port(args.port.as_deref())?;
    let client = CdcClient::open(&port)?;
    match args.target {
        RebootTarget::Reboot => {
            println!("Sending safe `reboot` to {port} (closing handle before USB reset)...");
            client.safe_reboot(false)?;
        }
        RebootTarget::Uboot => {
            println!(
                "Sending safe `uboot` to {port} -> BR23UBOOT1.00 (4c4a:2342) \
                 (closing handle before USB reset)..."
            );
            client.safe_reboot(true)?;
        }
        RebootTarget::Ns => {
            println!("Sending safe `mode ns` to {port}...");
            client.send_disconnecting_cmd("mode ns")?;
        }
        RebootTarget::X360 => {
            println!("Sending safe `mode x360` to {port}...");
            client.send_disconnecting_cmd("mode x360")?;
        }
        RebootTarget::Gip => {
            println!("Sending safe `mode gip` to {port}...");
            client.send_disconnecting_cmd("mode gip")?;
        }
        RebootTarget::Auto => {
            println!("Sending safe `mode auto` to {port}...");
            client.send_disconnecting_cmd("mode auto")?;
        }
        RebootTarget::Cdc => unreachable!(),
    }
    println!("Done. Serial handle flushed & closed cleanly.");
    Ok(())
}

async fn run_scan(scan_ble: bool) -> Result<()> {
    println!(
        "=== chitu-regress Hardware Scan ({} / {}) ===",
        std::env::consts::OS,
        std::env::consts::ARCH
    );

    // 1. Serial / CDC ports
    println!("\n[1] USB CDC Serial Ports (target {:04X}:{:04X}):", CHITU_CDC_VID, CHITU_CDC_PID);
    match enumerate_serial_ports() {
        Ok(ports) => {
            let mut any_chitu = false;
            for p in &ports {
                if p.is_chitu_cdc {
                    any_chitu = true;
                    println!(
                        "  * {}  [CHITU CDC {:04X}:{:04X}]  prod={:?} mfg={:?} sn={:?}",
                        p.port_name,
                        p.vid.unwrap_or(0),
                        p.pid.unwrap_or(0),
                        p.product,
                        p.manufacturer,
                        p.serial_number
                    );
                }
            }
            if !any_chitu {
                println!("  (no 1209:5242 chitu CDC port detected; {} other OS serial port(s))", ports.len());
            }
        }
        Err(e) => println!("  (serial scan error: {e:#})"),
    }

    // 2. HID devices
    println!("\n[2] Switch Pro (057E:2009) & Xbox (045E:*) HID Endpoints:");
    match HidApi::new() {
        Ok(api) => {
            let mut seen_paths = std::collections::BTreeSet::new();
            let mut found = 0usize;
            for d in api.device_list() {
                let vid = d.vendor_id();
                let pid = d.product_id();
                if (vid == SWITCH_PRO_VID && pid == SWITCH_PRO_PID)
                    || (vid == XBOX_VID && is_xbox_controller_pid(pid))
                {
                    let path_str = d.path().to_string_lossy().into_owned();
                    if !seen_paths.insert(path_str.clone()) {
                        continue;
                    }
                    found += 1;
                    let kind = if vid == SWITCH_PRO_VID {
                        "Switch Pro Controller (057E:2009)"
                    } else {
                        xbox_pid_label(pid)
                    };
                    let bus = match d.bus_type() {
                        BusType::Usb => "USB",
                        BusType::Bluetooth => "BT",
                        other => {
                            let _ = other;
                            "OTHER"
                        }
                    };
                    println!(
                        "  * [{bus}] {:04X}:{:04X}  {}  prod={:?}  path={}",
                        vid,
                        pid,
                        kind,
                        d.product_string(),
                        path_str
                    );
                }
            }
            if found == 0 {
                println!("  (none detected)");
            }
        }
        Err(e) => println!("  (hidapi error: {e:#})"),
    }

    // 3. OS Gamepad API (Win32 XInput / gilrs / IOKit / evdev)
    println!("\n[3] OS Gamepad API (Win32 XInput / gilrs / IOKit / evdev):");
    let mut found = 0usize;
    #[cfg(windows)]
    if let Ok(xlib) = crate::suite_xbox::win_xinput::XInputLib::load() {
        for (slot, st) in xlib.connected_slots() {
            found += 1;
            println!(
                "  * XInput slot#{slot}  pkt={}  btns=0x{:04X}  sticks=({},{},{},{})",
                st.packet_number,
                st.gamepad.buttons,
                st.gamepad.thumb_lx,
                st.gamepad.thumb_ly,
                st.gamepad.thumb_rx,
                st.gamepad.thumb_ry
            );
        }
    }
    #[cfg(feature = "desktop")]
    match Gilrs::new() {
        Ok(g) => {
            for (id, gp) in g.gamepads() {
                found += 1;
                println!(
                    "  * gilrs #{:?}  \"{}\"  VID:PID={:04X}:{:04X}  connected={}  ff={}",
                    id,
                    gp.name(),
                    gp.vendor_id().unwrap_or(0),
                    gp.product_id().unwrap_or(0),
                    gp.is_connected(),
                    gp.is_ff_supported()
                );
            }
        }
        Err(e) => println!("  (gilrs init error: {e:?})"),
    }
    #[cfg(all(target_os = "linux", not(feature = "desktop")))]
    {
        for ev in crate::evdev_raw::linux_evdev::enumerate_gamepads() {
            found += 1;
            let bus = match ev.bustype {
                0x03 => "USB",
                0x05 => "BT",
                _ => "OTHER",
            };
            println!(
                "  * evdev [{bus}] {}  \"{}\"  VID:PID={:04X}:{:04X}  ff_rumble={}",
                ev.path, ev.name, ev.vendor_id, ev.product_id, ev.ff_rumble
            );
        }
    }
    if found == 0 {
        println!("  (none detected)");
    }

    // 4. Optional BLE scan
    if scan_ble {
        println!("\n[4] BLE GATT Scan (4s for `{KR_BLE_DEFAULT_NAME}` / Service 0xFF00):");
        #[cfg(feature = "desktop")]
        match Manager::new().await {
            Ok(mgr) => {
                if let Ok(adapters) = mgr.adapters().await {
                    if let Some(adp) = adapters.into_iter().next() {
                        let _ = adp.start_scan(ScanFilter::default()).await;
                        let deadline = Instant::now() + Duration::from_secs(4);
                        while Instant::now() < deadline {
                            tokio::time::sleep(Duration::from_millis(300)).await;
                        }
                        let _ = adp.stop_scan().await;
                        let mut found = 0usize;
                        if let Ok(periphs) = adp.peripherals().await {
                            for p in periphs {
                                if let Ok(Some(props)) = p.properties().await {
                                    let name = props.local_name.unwrap_or_default();
                                    let matches = name.contains("Mobapad")
                                        || name.contains("Pro2")
                                        || name.contains("Xbox")
                                        || props.services.contains(&KR_SVC_UUID);
                                    if matches {
                                        found += 1;
                                        println!(
                                            "  * BLE \"{}\"  addr={}  rssi={:?}  services={}",
                                            name,
                                            props.address,
                                            props.rssi,
                                            props.services.len()
                                        );
                                    }
                                }
                            }
                        }
                        if found == 0 {
                            println!("  (no matching Mobapad/Xbox BLE peripherals advertising)");
                        }
                    } else {
                        println!("  (no BLE adapter available)");
                    }
                }
            }
            Err(e) => println!("  (BLE manager error: {e:#})"),
        }
        #[cfg(not(feature = "desktop"))]
        {
            println!(
                "  (BLE GATT scan via BlueZ D-Bus is unavailable on Android-root CLI; use Mobapad Android App or `kr --transport usb`)"
            );
        }
    } else {
        println!("\n[4] BLE GATT Scan: skipped (pass `chitu-regress scan --ble` to scan BLE)");
    }

    Ok(())
}
