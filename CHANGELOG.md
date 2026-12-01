# Changelog

All notable changes to `chitu-pro2-cfw` are documented in this file.

## [1.0.2]

### Hardware Reliability & Input Hardening
- **External 12-Bit Stick SPI Hardening & Fault Guards**:
  - Switched the 13-byte external Hall stick ADC readout in `src/hw_input.c` to an atomic interrupt-masked transfer around `116 µs` with inter-byte `CLK=LOW` margin so Bluetooth and USB interrupts cannot stretch `PA6` mid-frame.
  - Added cold-wake priming-frame retry after polling gaps of `10 ms` or longer, strict 13-byte frame validation requiring zero tail bytes `[8..11]` and zero 12-bit high nibbles, a non-blocking `30 ms` bus-silent resync window on repeated frame faults, and automatic neutral centering after sustained sensor bus loss.
  - Added `maxe`, `rsyn`, and `stk` duration counters in CDC `info`, `LastErr13B` hex diagnostics in CDC `input`, and Gate 65 host tests.
- **6-Axis IMU Drivers & Motion Aim-Assist**:
  - Fixed `QMI8658` little-endian `CTRL1=0x40` decode and self-test bit clearing, ran `BMI160` at 200 Hz, made runtime IMU re-probing and dock-wake re-initialization strictly non-blocking, latched frozen IMU faults across re-init, neutralized stale DRDY frames with a 15-second calibration timeout, and kept awake on gyro motion.
  - Applied 3-point curves, outer deadzone, diagonal angle preservation, axial exchange, and 0% single-axis proportion to gyro aim-assist while unifying `sw_6axis` masking and gating wired Xbox IMU injection cleanly.
- **Buttons, Back Paddles, Turbo & Macros**:
  - Saturated stick normalization before deadzone scaling to prevent short-travel integer overflow sign flips, latched fast-scan `A` calibration-save and `Home` reconnect edges across 200 ms checks, inhibited solo-`CFG` pairing after tuning, and kept `CFG` active across `D-Pad Down`.
  - Fixed back-paddle `M1–M3` combo turbo merging, physical source-key turbo remapping, `CFG` combo turbo latch, `M3` Hold-to-Loop priority against 3 s record and 6 s clear-all, `M3` default macro preload with bounded key-mask unpacking, and macro owner cleanup on reset.

### Switch, Xbox & Mobapad `kr` Protocol Consistency
- **Nintendo Switch 1 USB & Classic BT**:
  - Unshadowed virtual SPI `0x6050` controller colors and persisted `0x8010` stick and `0x8026` IMU user calibration across Flash writes, declared 64B Simple Report `0x3F` in the Switch USB HID descriptor, honored the `0x10` rumble gate, included all four stick axes in `0x3F` change detection, and powered down NFC RF immediately when leaving `0x31` mode.
  - Optimized Switch 1 deep-sleep wake-to-HID handoff latency and P33 IO unlatch sequencing on boot, eliminating `OFF`-slide red flashes and granting a full 30-second disconnect sleep grace window.
- **Xbox USB, Xbox Series BLE & Haptics**:
  - Stopped wired rumble cleanly on USB suspend and deconfigure, held continuous Xbox 360 rumble reliably, re-enumerated wired Xbox USB when a config reset changes the polling rate, tracked confirmed Xbox BLE Report 1 sends for immediate release retries, and drove Xbox BLE `AC Home` Report 2.
  - Applied independent left and right haptics gain scaling and gated `hw_haptics_is_active` by per-channel hardware gain.
- **Mobapad `kr` Transport Isolation & Atomic Flash Persistence**:
  - Eliminated shared USB/BLE route flags in `src/bt_ble_kr.c`, isolated per-transport `kb_mode`, `0x07` key-test bitmask, paged streams, 32-byte deferred queues, and macro-recording ownership, streamed 3x80-step `0x79/01` macros from frozen IRQ-locked snapshots up to 255 pages, added capability bitmap `0x53/13` and atomic `0x2E` macro re-enable, and enforced the 254-byte `0x3D`/`0x6C` remap budget with safe shrinking.
  - Added lossless migration for legacy 2647-byte config records, monotonic dirty-sequence Flash flushing with shutdown write-freeze, P4 brightness 0 support, and expanded CDC TX ring buffering.
  - Bumped centralized version reporting to `v1.02` / `1.0.2` with BCD `CFW_VERSION_KR_MINOR = 0x02` across firmware and companion tools.

### Tooling, Zero-Hardware Install & Regression Suites
- **Zero-Hardware First-Time Install & Single-Session Safe Flashing**:
  - Added `tools/flash_safe.py normalize`, live single-session `key_mac` and Bank-B CRC verification across `backup`, `flash`, `normalize`, and `rollback`, immutable target-image snapshotting, atomic backup replacement, and aligned `tools/chitu_ota.py ble-ota --uboot` ACK, `--addr`, and USB `4C4A:2342` fallback handling.
  - Documented zero-hardware first-time installation, host Bluetooth re-pairing guidance after edition switches, microswitch trigger vibration protocol readback, and engineering invariants in `AGENTS.md`.
- **Host, Rust & Apple Regression Gates**:
  - Expanded `tests/test_cfw_suite.c` to 65 regression gates, strengthened `tools/chitu-regress` `SW4`/`SW7`/`SW9`/`XB4`/`KR5`/`KR8`/`KR9` checks against false passes, updated `tools/chitu-regress-ios` `GC6` rest gyro drift gating, and added `tests/test_hil_gate.py`.

## [1.0.1]

### New Features & Hardware Parity
- **Nintendo Switch 1 Deep-Sleep Remote Wake-Up**:
  - Implemented the complete BR23 Classic Bluetooth Wake-on-BT baseband handshake in `src/bt_edr_switch_wake.c` using public `fw-AC63_BT_SDK` `btctrler.a` / `btstack.a` primitives — inverted-BCH wake beacons across channels 0 and 78, 625 µs slot bit-offset alignment, bonded Pro Controller BD_ADDR reply, FHS handoff into `create_link_connection`, wake vendor LMP challenge reply, Link-Key authentication & encryption, encrypted HID-control L2CAP connection requests to assert console host wake, clean temporary wake-ACL release, and automatic standard Page reconnect into full 60 Hz Pro Controller HID.
  - Added host unit tests for RF channel mapping, inverted BCH, MAC checksum, and 625 µs bit-offset alignment in `tests/test_cfw_suite.c`, and extended `tools/elf_audit.py` to an 18-point build-time SDK ABI offset gate covering `lmp_connection` auth/link-key fields.
  - Live-verified across consecutive deep-sleep remote wake cycles on a real Nintendo Switch console into full `EDR HID` gameplay with IMU, HD rumble, and concurrent Mobapad App BLE intact.
- **30-Second Disconnected Wireless Auto-Sleep**:
  - Aligned `DISCONN_SLEEP_MS` in `src/hw_power.c` to `30000 ms` so unconnected wireless wake or reconnect sessions enter P33 soft power-off promptly without idling for 2 minutes.
- **USB-vs-BT Arbitration & Version Reporting**:
  - Hardened USB-vs-BT single-link arbitration in `include/cfw_arb.h` and `src/main.c` to prevent dual USB + BT connections, NS↔PC reconnect stalls, and unintended mid-slide `OFF` shutdowns.
  - Centralized `v1.01` / `1.0.1` version reporting with BCD `CFW_VERSION_KR_MINOR` across `include/cfw_version.h`, `src/bt_ble_kr.c`, `src/main.c`, `tools/chitu-regress`, and `tools/chitu-regress-ios`.

### Fixes & Architecture Convergence
- **Single Official Public SDK Convergence on `fw-AC63_BT_SDK` `ac63_bt_sdk_release_v2.1.0`**:
  - Fixed Classic Bluetooth EDR struct field offsets across `lmp_connection`, `bredr_link`, `sniff_ctrl`, 3-arg `lc_sniff_ctrl`, and 4-arg `l2cap_send_prepared` in `src/bt_edr_switch1.c` for public GitHub `Jieli-Tech/fw-AC63_BT_SDK` `ac63_bt_sdk_release_v2.1.0`, eliminating a Classic BT connection freeze in pure open-source builds and removing the obsolete `__wrap_bredr_hci_send_acl_packet` hook.
  - Pinned `btctrler.a` and `btstack.a` SHA-256 digests in `tools/fetch_deps.py` and upgraded `tools/elf_audit.py` with an 18-point build-time SDK ABI offset gate so any future SDK ABI shift fails compilation and CI immediately.
- **Native Apple Acceptance App & Embedded LAN MCP Server in `tools/chitu-regress-ios`**:
  - Added universal SwiftUI app for iOS 16+, iPadOS 16+, and macOS 14+ covering `GCController`, `GCMotion` 6-axis IMU, 5-locality `CoreHaptics` grip & trigger testing, `CoreBluetooth` Mobapad `kr` `KR1–KR8`, JSON/Markdown AirDrop export, and an embedded `Network.framework` Streamable HTTP MCP server with Bonjour `_chitu-mcp._tcp` discovery and zero-dependency `chitu_ios_mcp.py` stdio bridge.
  - Live-verified on real **iPadOS 26.5** `iPad16,1` across 4 modes — USB-C Switch Pro, USB-C Xbox, Classic BT Switch Pro 6-axis `1.000g` + battery + HD rumble, Classic BT Xbox 4-motor grip & trigger rumble + battery — with concurrent Mobapad BLE `KR1–KR8`: 50/50 PASS.
- **Linux Open-Source Bring-Up Polish**:
  - Fixed `/dev/sg*` non-root `udev` rule in `tools/chitu-regress/99-chitu-pro2.rules` to match `4c4a:2342`, cleared Linux Rust dead-code warning in `evdev_raw.rs`, and documented Python dependencies.

## [1.0.0]

### Highlights
- **Full Stock 0.22 Feature Parity & Beyond** for Mobapad Pro2-HD `0113A0` on JieLi AC6951C / BR23.
- **Dual Firmware Editions via `make editions`**, sharing `0x0F0000` BT Bonds and `0x0F2000` User Config:
  - **Standard Dual-BT Edition** `XBOX_BT=edr`: Classic BT Xbox `045E:02E0` + Switch 1 Pro Classic BT `057E:2009` + concurrent Mobapad App BLE `Mobapad-Pro2-HD` with isolated dual host reconnect slots. Live-verified on **Windows 11** as `Bluetooth XINPUT compatible input device` with `XInput 1.4`, wireless rumble, and concurrent App BLE via direct `btstack` SSP `0x33` peer-address confirmation.
  - **Xbox Series BLE Edition** `XBOX_BT=ble`: 7.5 ms low-latency Xbox Series X|S BLE HOGP `045E:0B13` with native Share button, 4-motor trigger rumble, and `0x180F` + Report 4 battery status — live-verified on **Windows 11** via `xinputhid.sys`, `XInput 1.4`, BLE PID `0x03` + Win32 XInput rumble, 7.5 ms `intv=6`, bonded CCCD persistence across unplugged cold-boot `PC/BT` auto-reconnect, `chitu-regress xbox` 5/5 PASS & `hil` 8/8 PASS.
- **1000 Hz Wired USB Xbox 360 XInput `045E:028E` Default & Optional Xbox Series GIP `045E:0B12`**:
  - Default wired `PC` mode uses standard Xbox 360 XInput `045E:028E` / `XUSB10`, live-verified plug-and-play on **Windows 11** `xusb22.sys` + `XInput 1.4` + ~1000 Hz live rumble, **Linux** `xpad`, **macOS** `XboxGamepad.dext`, and **Android** — bypassing Windows `dc1-controller.sys` hardware auth chip requirement on `045E:0B12`.
  - ISR `TX_DONE`-driven report re-arm and idle-IMU gating with dynamic polling rate `125 / 250 / 500 / 1000 Hz` configurable via Mobapad App `0x84/08..09`; optional `mode gip` `045E:0B12` retained for Linux and macOS native Share button.
- **Switch 1 Pro USB `057E:2009` & Classic BT Full Stack**:
  - Zero `-EOVERFLOW` USB HID descriptor with 64B IN/OUT reports, exact 49B Switch Pro Bluetooth SDP HID descriptor accepting both `0xA2` Interrupt and `0x52` Control `SET_REPORT`, cold-boot resilient 6-axis IMU probe/recovery, continuous 3-slot 200 Hz IMU ring, and real battery state synchronization across wired and wireless reports — live-verified on **Windows 11** `hidclass.sys` and **macOS 26.5** `GCController` + 6-axis IMU + `CoreHaptics` HD rumble.
  - Standard `EP1 OUT 0x01`, `DEVICE_QUALIFIER` STALL, `0x603D` `2047` range fix, Switch Subcmd `0x38` HOME Light, bidirectional USB `kr` tunnel `0x05`/`0x04`, and on-demand `MFRC522` Amiibo / NTAG215 540B NFC read/write with `PB7/PB9` I2C/SPI arbitration.
- **Full Mobapad App 2.9.0+ `kr` Consistency**:
  - Live-verified end-to-end against genuine `Mobapad_2.9.0.apk`: 1.2s connect and 13-command full config read, 20-key multi-mapping `0x6C/10..12`, 3-slot 80-step macro `0x3A` / `0x79/01` / `0x80/01`, 20-key turbo, stick and trigger curves, HD linear haptics, LOGO & `PA8` 5-LED dock strip lighting, real-time Key Test `0x01/02` + `0x07`, and silent connect-time battery baseline seeding.
- **Safety, Power, LEDs & Clean-Room Tooling**:
  - Dual-Bank safe architecture: Bank A `0x003000` hosts CFW while Bank B `0x07C000` Stock 0.22, `0x0F5000` VM, and `0x0FF000` `key_mac` stay strictly read-only and untouched.
  - Silent `OFF` charging, hidden 3s `Home` USB CDC debug console `1209:5242` with vivid orange LOGO LED, 12-tier LED state machine with crisp color↔off blink and glitch-free `PA7` WS2812, P33 µA soft power-off, and hands-free UBOOT via `0x53/10` or `X+Y+Home` 2s.
  - On-demand dependency fetcher `tools/fetch_deps.py`, 1 MiB backup-driven `cfg_tool.bin` extractor `tools/pack_chitu.py`, guided safe flasher `tools/flash_safe.py`, static ELF auditor `tools/elf_audit.py`, and complete Chinese User Manual `docs/user-manual.md`.
- **Cross-Platform Single-Binary Regression Suite `tools/chitu-regress` & Hardening**:
  - Zero-runtime-dependency Rust CLI covering `hil`, `switch`, `xbox`, `kr` over USB & BLE, `interactive`, `scan`, `reboot`, and `cdc` with JSON/Markdown reporting, dynamic Win32 `xinput1_4.dll` support, statically vendored Linux `libdbus`, Linux `udev` rules `99-chitu-pro2.rules`, a 100% statically linked **Android Root ARM64 CLI** built on `aarch64-unknown-linux-musl` with pure `/dev/hidraw*`, `/dev/input/event*` `evdev`/`FF_RUMBLE`, `/dev/ttyACM*`, and userspace `usbfs` `/dev/bus/usb` CDC-ACM fallback when `CONFIG_USB_ACM` is absent, plus 7-target cross-build script `make regress-cross` — live-verified on real Pro2-HD hardware across **Windows 11**, **Linux Kernel 7.2**, **macOS 26.5**, and **rooted Android Kernel 4.19** with 26/26 PASS.
  - **Windows 11 USB/CDC/UBOOT Safety Hardening**: 250 ms firmware CDC disconnect grace delay on `uboot`/`reboot`, 64-bit Win32 `ctypes` prototypes in `tools/hil_gate.py`, and automatic idempotent Win64 `scsiio/win32port.py` `HANDLE`/`argtypes`/`__del__` patching in `tools/fetch_deps.py` and `tools/flash_safe.py`.
  - **Cold-Boot MFRC522 NFC & Timer0 Precision Fix**: Fixed `br23_delay_ms` to poll hardware `JL_TIMER0->CNT` before the first 1 ms ISR tick, reordered boot init `PB11` → 45 ms → IMU → DAC → NFC, and added non-blocking 2-phase `hw_nfc_tick` auto-probing — live-verified across true P33 cold boot with `wk=0x02`, `MFRC522 ver=0x18`, `det_ms=222ms`, and 8/8 HIL PASS.
  - **Real Nintendo Switch Console Amiibo / NTAG215 Bring-Up**:
    - Full 31-pair onboard 13.56 MHz RF tuning table, clean `PowerDown` crystal-settle wake & `TStopNow` teardown, hardware TX/RX CRC + 1 ms `HLTA` + RF power-cycle Tag-POR retry, and dynamic full-frame quiet-SPI RX windows eliminating digital-to-LNA noise coupling — `nfc scan` 3/3 + consecutive `nfc read` 5/5 bit-exact 540B + `PWD_AUTH` + 32B `READ_SIG`.
    - Exact Nintendo Switch `0x31` MCU/NFC `0x2A` status layout, `0x3A` 1- and 2-fragment NTAG215 payload assembly with 32B signature, 9B read-spec echo, `0x08` final-packet flag, 3x repeat, `0x11` status-poll priority guard, and `hw_input.c` IRQ-off trimming `38 µs <= 45 µs` Sniff safe — live-verified on a real **Nintendo Switch console** scanning a physical Amiibo in-game with `drop=0` and 8/8 HIL PASS.
  - **Xbox Series BLE `045E:0B13` Win11 Bring-Up & Unplugged Cold-Boot Sleep Fix**:
    - Restored bonded GATT CCCDs `0x2902` for Input `0x01`/`0x02`/`0x04` and BAS `0x2A19` on encrypted bonded reconnect, moved all ATT send and connection-parameter requests strictly into `btstack` `ble_profile_loop`, moved HOGP staging into the 4 ms 250 Hz input tick, and added `g_cdc_ble_override` so manual CDC `bt adv` testing is never clobbered by switch arbitration.
    - Fixed a `.bss` zero-initialization cold-boot race in `switch1_proto_t` / `bt_edr_switch1_tick` where uninitialized `hci_state_req == 0x00` was misread as Switch Subcmd `0x06` host sleep ~80 ms after unplugged wake, guarded by an explicit `hci_state_dirty` flag + `g_edr_inited` gate + host unit test.
  - **Charging Dock `PA0`/`PB5`/`PA8` Alignment**:
    - Aligned `PA0` dock-sense GPIO init to floating digital input `DIE=1, DIR=1, PU=0, PD=0` and Hi-Z in P33 sleep so internal pull-down never drags high-impedance USB-C sense low into false dock detection — live-verified on USB-C with `vbus=1 pa0=1 docked=0 strip tx=0`.
    - Fixed Mobapad `kr` `0x84/0x0A` `SetChargingDockReq` off-state handling so both `0x02` and `0x00` cleanly disable `dock_wake` while only `0x01` enables, matching `QueryChargingDockReq` `0x84/0x0B`.
    - Added host-tested Charging Dock Auto-Standby / Lift-Off Wake FSM in `include/hw_dock.h` and `src/hw_dock.c`: 200 ms pogo-seating debounce on `PB5=1 && PA0=0 && !USB`, automatic game Bluetooth disconnect and standby while keeping Mobapad App BLE alive for live strip preview, Tier-6 solid Red charging / OFF full LOGO during dock standby, and instant wireless auto-reconnect on lift-off or clean P33 sleep in `OFF` switch.
    - Aligned `PA8` 5-LED WS2812 dock strip in `src/hw_led.c` to all 5 modes — Solid, 0..254 Breath, Phased Rainbow Flow `dir=0` L→R / `dir=1` R→L, Sync Rainbow Spectrum, and Off — with mode-change phase reset, 500 ms ESD self-healing refresh, clean 15-byte zero-blank on undock, and `dock [wake <on|off>]` CDC diagnostic command.
