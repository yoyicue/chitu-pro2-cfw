# `chitu-regress` — Cross-Platform Functional Regression & HIL Qualification CLI

Single-binary Rust test harness for **`chitu-pro2-cfw`** running natively on **Windows**, **macOS**, **Linux**, and **rooted Android ARM64**.

## Why Rust?

Ad-hoc Python/Win32 `ctypes` scripts can truncate 64-bit `HANDLE`s or leave synchronous `ReadFile` IRPs open across USB resets, which can wedge Windows `usbser.sys` / `bthhid.sys` PnP teardown. `chitu-regress` uses:

- **RAII handle lifetimes** via `serialport`, `hidapi`, `btleplug`, and `gilrs` — handles and buffers are always purged and closed even on error or early abort.
- **Safe USB-disconnect semantics** for `reboot`, `uboot`, and `mode` — flushes the command and closes the COM port immediately within the firmware's 250 ms disconnect grace window without issuing post-reboot reads.
- **Guaranteed Flash-config restore** — every mutating `kr` protocol test such as `M3` remap, stick deadzone, and sleep timer reads the original value first and always restores it before finishing.

## Build & Unit Tests

```bash
cd tools/chitu-regress
cargo test
cargo build --release
```

Binary output: `tools/chitu-regress/target/release/chitu-regress`, or `.exe` on Windows.

### Cross-Compiling All 7 Targets from macOS with `zig` + `cargo-zigbuild`

```bash
cd tools/chitu-regress
./cross_build.sh all     # or: macos | windows | linux | android
```

This produces standalone binaries in `tools/chitu-regress/target/dist/`:
- `chitu-regress-macos-arm64` / `chitu-regress-macos-x86_64`
- `chitu-regress-windows-x86_64.exe` / `chitu-regress-windows-arm64.exe` — pure Win10/11 UCRT, zero external DLLs
- `chitu-regress-linux-x86_64` / `chitu-regress-linux-arm64` — glibc 2.28, statically vendored `libdbus`, links only system `libudev.so.1`
- `chitu-regress-android-arm64` — 100% statically linked `aarch64-unknown-linux-musl` ELF, **zero `libudev`/`glibc`/`D-Bus`**, direct `/dev/ttyACM*` + pure `usbfs` `/dev/bus/usb` CDC-ACM fallback when `CONFIG_USB_ACM` is absent + `/dev/hidraw*` + `/dev/input/event*` `evdev`/`FF_RUMBLE`

> **Android Root CLI usage** via `adb`, Termux `tsu`, Magisk, or KernelSU:
> ```bash
> adb push tools/chitu-regress/target/dist/chitu-regress-android-arm64 /data/local/tmp/chitu-regress
> adb shell chmod +x /data/local/tmp/chitu-regress
> adb shell su -c "/data/local/tmp/chitu-regress scan"
> adb shell su -c "/data/local/tmp/chitu-regress switch --test-nfc"
> adb shell su -c "/data/local/tmp/chitu-regress kr --transport usb"
> adb shell su -c "/data/local/tmp/chitu-regress xbox"
> adb shell su -c "/data/local/tmp/chitu-regress hil"
> ```
> *Android does not run Linux BlueZ D-Bus, so `kr --transport ble` and `scan --ble` are unavailable in the root CLI — use `kr --transport usb` or the Mobapad Android App for BLE.*

> **Linux note**: install the bundled udev rules so non-root users can access `/dev/hidraw*` and `/dev/ttyACM*`:
> ```bash
> sudo cp tools/chitu-regress/99-chitu-pro2.rules /etc/udev/rules.d/
> sudo udevadm control --reload-rules && sudo udevadm trigger
> ```
> `libdbus` is statically vendored automatically; native Linux builds only need `libudev-dev` and `pkg-config` for `gilrs`.

## Subcommands & Suites

| Command | Scope | Transport |
| --- | --- | --- |
| `chitu-regress scan [--ble]` | Enumerate connected CDC, Switch/Xbox HID, OS Gamepads & BLE peripherals | All |
| `chitu-regress hil [--port PORT] [--require-edr-conn]` | **Suite 1**: 8-item HIL release qualification gate `G1`–`G8` | USB CDC `1209:5242` |
| `chitu-regress switch [--transport auto\|usb\|bt] [--test-nfc]` | **Suite 2**: Switch Pro `057E:2009` handshake, `0x02`, SPI, `0x30` rate/IMU, HD Rumble, optional `0x31` NFC | USB / BT HID |
| `chitu-regress xbox [--skip-rumble]` | **Suite 3**: Wired X360 `045E:028E` / GIP `045E:0B12` + Wireless BT `045E:02E0` / BLE `045E:0B13` input & rumble | `gilrs` + BT HID |
| `chitu-regress kr [--transport auto\|usb\|ble] [--read-only]` | **Suite 4**: Mobapad App `kr` `0x84/01`, `0x76`, `0x77/08` 142B, `0x6C/11` 8-page, write+readback+restore | USB `0x05/0x04` or BLE `0xFF00` |
| `chitu-regress interactive [--backend auto\|switch\|cdc]` | **Suite 5**: Guided physical button matrix incl. `-`, `+`, `-`+`+` crosstalk, 360° Hall stick sweep & 6-axis IMU check | Switch HID or CDC |
| `chitu-regress all [--include-ble-kr]` | Auto-detect connected transports and execute all applicable automated suites | Auto |
| `chitu-regress reboot --target <reboot\|uboot\|ns\|x360\|gip\|auto\|cdc>` | Safe CDC reboot, UBOOT, or USB profile switch; `cdc` uses `kr 0x53/12` over USB or BLE | USB CDC / `kr` |
| `chitu-regress cdc "<command>"` | Safe RAII single-command CDC diagnostic query such as `info`, `bt`, `dock`, or `strip` | USB CDC `1209:5242` |

## Generating Acceptance Reports

Every test command accepts global `--report-json <path>` and `--report-md <path>` flags:

```bash
chitu-regress all --report-json regress.json --report-md regress.md
chitu-regress interactive --backend switch --report-md acceptance.md
```
