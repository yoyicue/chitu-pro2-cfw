# AGENTS.md

Engineering invariants, safety gates, and verification rules for `chitu-pro2-cfw`, a clean-room GPL-3.0-or-later custom firmware for the Mobapad Pro2-HD controller on the JieLi AC6951C BR23 SoC.

---

## 1. Flash Map & Hardware Safety Boundaries

Never erase, write, or assume write access outside CFW-owned Flash regions:

- **Protected read-only regions**: bootloader `0x000000..0x002FFF`, Bank B recovery firmware `0x07C000..0x0EFFFF`, factory VM `0x0F5000..0x0FDFFF`, BTIF `0x0FE000..0x0FEFFF`, factory `key_mac` `0x0FF000..0x0FFFFF`.
- **CFW-owned writable regions**: Bank A firmware `0x003000..0x07BFFF`, dual-profile BT bond store `0x0F0000..0x0F1FFF`, atomic ping-pong config store `0x0F2000..0x0F3FFF`.
- **Live target verification before destructive recovery**: any rollback or erase path such as `tools/flash_safe.py rollback` must read back and CRC-verify the live Bank B header and full encrypted payload from the connected device before erasing Bank A. Never trust a prior backup or assume Bank B is intact.
- **No blind Bank-B OTA**: runtime Bank-A builds must refuse OTA writes targeting Bank B.

---

## 2. Firmware Architecture & Concurrency Invariants

1. **Shared endpoint fairness & per-transport isolation**
   - Game input reports such as Switch `0x30` or `0x31` must never be starved by `kr` configuration or `0x07` diagnostic traffic on a shared USB IN endpoint. Yield to game input whenever HID streaming is active.
   - Maintain independent `kb_mode`, `0x07` throttle timestamps, and multi-page response streams for BLE GATT and the USB HID `kr` tunnel. Connecting or disconnecting BLE must never interrupt an active USB `kr` session, and BLE key-test mode must never inject `0x07` packets onto USB.
   - Keep task ownership strict: BLE GATT TX drains and `g_ble_pg` pumping run strictly inside the `btstack` task; USB HID TX and `g_usb_pg` pumping run strictly inside `app_core`.
2. **Bounded C buffers & backpressure streaming**
   - Every C helper writing into a caller-supplied buffer must accept an explicit `max_len` capacity parameter and enforce it on every write; never rely on implicit fixed-size comments.
   - Any multi-page `kr` response whose worst-case payload exceeds the TX ring capacity, such as 80-step macros via `0x79/01`, must stream incrementally on queue pop or drain instead of pushing all pages in a single loop and dropping tail pages.
3. **Atomic config persistence**
   - `cfw_cfg_mark_dirty()` increments a monotonic sequence counter `g_cfg_seq` under IRQ lock.
   - `cfw_cfg_flush_now()` snapshots `snap_seq` and `g_cfg` under IRQ lock before erasing or writing Flash, and clears `g_dirty` only when `g_cfg_seq == snap_seq` after verified readback so concurrent BLE or combo updates during Flash I/O are never lost across reboot.
4. **Input priority & modifier guards**
   - Explicit non-empty remaps on `M1`, `M2`, or `M3` via `0x6C/10` or `0x3D` disable the same slot's active macro so last-written config always takes effect immediately.
   - `M3` single-shot and loop-toggle macros trigger on short-press release under 800 ms, while pressing `M3` during active playback cancels immediately, so holding `M3` for 3 s macro recording or 6 s macro clear never fires macro steps.
   - Keep `0x3F/1D`, `0x3F/1E`, `0x3E`, and `0x77/08` consistent on `zero_dz`: effective inner deadzone reports `0` when `zero_dz` is active, and writing `0` preserves the dormant non-zero `inner_dz` backup.

---

## 3. Testing & Regression Discipline

- **Test populated user states, not just blank defaults**: automated tests must cover active macros, 3-group multi-key remaps, enabled 0-deadzone mode, loop-toggle mode, full 80-step macros, and concurrent Flash writes.
- **Strict hardware regression contracts**:
  - Interactive key-test tools such as `chitu-regress kr --keytest` must require exact single-key equality to catch crosstalk, require verified clean release to catch stuck keys, and unconditionally send exit command `0x01 0x04` even on I/O or parse errors.
  - Non-read-only `kr` test checks such as `KR5` and `KR6` must snapshot and losslessly restore all affected state including remap groups, active `M3` macros, and `zero_dz`.
- **Every review finding becomes a permanent test**: when fixing a P1 or P2 defect, add a deterministic test that fails without the fix and passes with it.

---

## 4. Required Verification Commands

Run before committing firmware or tooling changes:

```sh
make clean && make BOARD=devboard all && make BOARD=pro2hd bank && make test
cargo test --manifest-path tools/chitu-regress/Cargo.toml
DEVELOPER_DIR=/Applications/Xcode.app/Contents/Developer swift test --package-path tools/chitu-regress-ios
```

`make test` builds both `pro2hd` editions, runs the native C host suite including `usb_switch1.c`, runs `tests/test_flash_safe.py`, and verifies both ELFs with `tools/elf_audit.py`.

---

## 5. Repository Hygiene

- Keep all code, comments, commit messages, and documentation strictly clean-room under GPL-3.0-or-later.
- Never commit personal hostnames, LAN IPs, private MAC addresses, tokens, or binary firmware artifacts.
- Keep GitHub Releases source-only without prebuilt `.bin` attachments.
- In Markdown documentation, avoid parenthetical prose asides and write direct sentences instead.
