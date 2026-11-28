/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Charging Dock Detection & Auto-Standby / Lift-Off Wake FSM.
 *
 * Charging dock hardware & state machine rules:
 *   - Hardware detection: PB5 (VBUS 5V) == 1 && PA0 (USB-C vs Dock sense, floating input) == 0,
 *     plus belt-and-suspenders !usb_active guard so active USB data sessions never false-trigger.
 *   - On dock (`docked == 1`):
 *       * Always enables PA8 5-LED WS2812 pedestal RGB strip (even when dock_wake == 0).
 *       * When dock_wake == 1: latches dock_standby=1 & emits HW_DOCK_EV_ENTER_STANDBY so
 *         active game Bluetooth links disconnect cleanly while Mobapad App BLE stays reachable.
 *   - On lift-off (`docked` 1 -> 0):
 *       * Immediately blanks PA8 strip.
 *       * When was_docked_active == 1 && dock_wake == 1 && !is_off_switch: clears standby and
 *         emits HW_DOCK_EV_LEAVE_WAKE to wake & auto-reconnect to the paired Switch/PC host.
 */
#ifndef __HW_DOCK_H__
#define __HW_DOCK_H__

#include <stdint.h>

#define HW_DOCK_DEBOUNCE_MS 200U

typedef enum {
    HW_DOCK_EV_NONE = 0,
    HW_DOCK_EV_ENTER_STANDBY,
    HW_DOCK_EV_LEAVE_WAKE,
} hw_dock_event_t;

typedef struct {
    uint8_t vbus_stable;   /* Debounced PB5 5V VBUS detect (1 = 5V present) */
    uint8_t pa0_usb_vbus;  /* Live PA0 digital input (0 = dock pogo, 1 = USB-C cable) */
    uint8_t usb_active;    /* 1 = active USB host session / CDC unlocked (hard guard) */
    uint8_t dock_wake_en;  /* cfg->dock_wake (1 = auto sleep on dock & wake on lift-off) */
    uint8_t is_off_switch; /* 1 = rear 3-pos switch is in OFF */
} hw_dock_in_t;

typedef struct {
    uint8_t  docked;            /* Debounced physical dock presence -> drives PA8 strip */
    uint8_t  dock_standby;      /* 1 = game wireless links suppressed while on dock */
    uint8_t  was_docked_active; /* Latched mirror of Stock 0.22 b[g_ctx+141] */
    uint8_t  raw_cand;          /* Debounce candidate */
    uint32_t cand_ms;           /* Timestamp of last raw_cand change */
    uint32_t enter_cnt;         /* Diagnostic: total standby entries */
    uint32_t wake_cnt;          /* Diagnostic: total lift-off/resume wake events */
} hw_dock_t;

void            hw_dock_init(hw_dock_t *d, uint32_t now_ms);
hw_dock_event_t hw_dock_tick(hw_dock_t *d, uint32_t now_ms, const hw_dock_in_t *in);

#endif /* __HW_DOCK_H__ */
