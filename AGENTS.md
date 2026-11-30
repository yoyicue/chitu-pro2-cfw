# AGENTS.md

Engineering invariants, safety gates, and verification rules for `chitu-pro2-cfw`, a clean-room GPL-3.0-or-later custom firmware for the Mobapad Pro2-HD controller on the JieLi AC6951C BR23 SoC.

---

## 1. Flash Map & Hardware Safety Boundaries

Never erase, write, or assume write access outside CFW-owned Flash regions:

- **Protected read-only regions**: bootloader `0x000000..0x002FFF`, Bank B recovery firmware `0x07C000..0x0EFFFF`, factory VM `0x0F5000..0x0FDFFF`, BTIF `0x0FE000..0x0FEFFF`, factory `key_mac` `0x0FF000..0x0FFFFF`.
- **CFW-owned writable regions**: Bank A firmware `0x003000..0x07BFFF`, dual-profile BT bond store `0x0F0000..0x0F1FFF`, atomic ping-pong config store `0x0F2000..0x0F3FFF`.
- **Live target verification bound to one device handle**: every `tools/flash_safe.py` operation including `backup`, `flash`, and `rollback` must hold one single `UbootSession` bound to a single opened device handle and refuse ambiguous multi-device selection when `--device` is omitted. `backup` rejects colliding `--out` and `--extract-cfg` targets, dumps into a staging directory, validates the full 1 MiB image and Bank B, and commits via same-directory temporary file plus `fsync` and atomic `os.replace`. `flash` snapshots the target Bank-A image into a private temporary file once before verifying so parallel builds cannot swap the file mid-flight, reads live `key_mac` at `0x0FF000` for byte-exact match against `--backup`, verifies live Bank-B header and full CRC-16 at `0x07C000`, enforces Bank-A `seq` strictly greater than live Bank-B `seq`, and writes that verified snapshot on the same handle. `rollback` verifies live Bank-B header and full CRC-16 before erasing Bank A and resetting on that same handle. Never split verification and write or erase across separate subprocesses that re-enumerate USB devices.
- **No blind Bank-B OTA**: runtime Bank-A builds must refuse OTA writes targeting Bank B.

---

## 2. Firmware Architecture & Concurrency Invariants

1. **Shared endpoint fairness & per-transport isolation**
   - Game input reports such as Switch `0x30` or `0x31` must never be starved by `kr` configuration or `0x07` diagnostic traffic on a shared USB IN endpoint. Yield to game input whenever HID streaming is active.
   - Never route `kr` replies or mode changes through a mutable global flag shared across tasks; pass an explicit `kr_tx_dst_t` transport parameter down the command handler stack.
   - Maintain independent `kb_mode`, `0x07` throttle timestamps, multi-page streams, deferred command queues, and macro-recording ownership per transport so BLE connect or disconnect never interrupts an active USB `kr` session or USB live macro recording; reject `0x46` and `0x47` from a non-owner transport with status `0x01`, discard queued `0x48` and `0x49` macro recording packets atomically on owner disconnect, and never broadcast orphaned macro recording events to an unrelated transport.
   - Keep task ownership strict: BLE GATT TX drains and `g_ble_pg` pumping run strictly inside the `btstack` task; USB HID TX and `g_usb_pg` pumping run strictly inside `app_core`.
2. **Bounded C buffers, on-demand streaming & lossless USB TX**
   - Every C helper writing into a caller-supplied buffer must accept an explicit `max_len` capacity parameter and enforce it on every write; never rely on implicit fixed-size comments.
   - Stream large variable-size tables such as 3x80-step `0x79/01` macros on demand up to the 255-page protocol limit from independent per-transport IRQ-locked frozen snapshots acquired at query start, and track `next_page` with `uint16_t` so page 255 terminates cleanly without wrapping and a stalled USB export never blocks BLE queries.
   - Size deferred `kr` command entries to 32 bytes so 22-byte BLE long writes are never clipped, and defer incoming commands whenever a paged stream is active or the transport TX ring has fewer than 2 free slots so replies and ACKs are never silently dropped after a paged burst.
   - Enforce the 254-byte `0x6C/11` single-byte wire length ceiling consistently across both `0x6C/10` and `0x3D` at write time, returning status `0x04` without mutating state whenever a write would expand past 254 bytes while still permitting non-expanding clears or shrinks on legacy oversized tables.
   - On USB EP1 IN, peek the `kr` reply before calling `usb_core_ep_tx()` and advance the queue tail only when TX succeeds so Switch control-reply preemption retries cleanly on the next poll without dropping packets.
3. **Atomic config persistence**
   - `cfw_cfg_mark_dirty()` increments a monotonic sequence counter `g_cfg_seq` under IRQ lock.
   - `cfw_cfg_flush_now()` snapshots `snap_seq` and `g_cfg` under IRQ lock before erasing or writing Flash, and clears `g_dirty` only when `g_cfg_seq == snap_seq` after verified readback so concurrent BLE or combo updates during Flash I/O are never lost across reboot.
   - Before deep sleep, OTA reboot, UBOOT entry, or CDC reboot, call `bt_ble_kr_set_shutdown_freeze(1U)` to stop accepting or ACKing late `kr` and OTA writes before calling `cfw_cfg_flush_until_clean()`, so no write can be acknowledged during post-flush reset delays and lost on reboot.
4. **Input priority, combo release-order lockouts & modifier guards**
   - Explicit non-empty remaps on `M1`, `M2`, or `M3` via `0x6C/10` or `0x3D` disable the same slot's active macro so last-written config always takes effect immediately.
   - `M3` single-shot and loop-toggle macros trigger on short-press release under 800 ms, while pressing `M3` during active playback cancels immediately, so holding `M3` for 3 s macro recording or 6 s macro clear never fires macro steps.
   - Suppress `M3` 3 s recording and 6 s clear-all whenever `M3` is configured as Hold-to-Loop so continuous playback never wipes user macros.
   - Lock out `M1`, `M2`, and `M3` whenever pressed alongside `CFG` or upon exiting recording until physically released so releasing `CFG` before `M3` never triggers a macro or stray remap.
   - Keep `0x3F/1D`, `0x3F/1E`, `0x3E`, and `0x77/08` consistent on `zero_dz`: effective inner deadzone reports `0` when `zero_dz` is active, and writing `0` preserves the dormant non-zero `inner_dz` backup.

---

## 3. Testing & Regression Discipline

- **Test populated user states, not just blank defaults**: automated tests must cover 3x80-step macros, 3-group multi-key remaps, enabled 0-deadzone mode, Hold-to-Loop and loop-toggle modes, combo release order, concurrent BLE/USB preemption, back-to-back paged queries, EP1 TX retry, and concurrent Flash writes.
- **Strict hardware regression contracts**:
  - Key-test checks such as `KR8`, `KR9`, and `chitu-regress kr --keytest` must latch any crosstalk frame observed during press or release as a permanent key failure even if a later frame isolates the expected key, require verified clean release, unconditionally send exit command `0x01 0x04` even after an enter ACK timeout, and fail the check if exit cleanup fails so devices are never silently left in test mode `0x02`.
  - Before any destructive write-and-restore check such as `KR5`, unconditionally query firmware capability bitmap `0x53/13` and require full macro export plus atomic `0x2E` re-enable bits even when the M3 slot appears absent from `0x79/01`, cross-check `0x6C/12` against full paged `0x6C/11`, reject `0x6C/10` payloads over 20 bytes, reject `0x79/01` dumps at 254 or 255 pages, and reject `0x3A` macro steps over 10 keys without issuing any write.
  - Restore active M3 macros strictly via atomic single-packet `0x2E` re-enable with idempotent retry and never fall back to destructive `0x3A` step-0 slot overwrites if readback reveals a concurrent edit; across `KR5`, `KR6`, and `KR7`, retry restores and always surface restore failures even if the test write also failed.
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
