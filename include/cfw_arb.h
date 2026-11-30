/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired-vs-Wireless Game Link Arbitration Helper (pure host-testable FSM).
 *
 * Guarantees four invariants:
 *   1. Transient USB host bus resets (<= 2500 ms) keep wired mode sticky.
 *   2. Attaching a game USB profile while VBUS is present (e.g., sliding
 *      NS -> OFF -> PC on a USB data host, or hot-plugging USB) holds off
 *      game Bluetooth reconnect/advertising for 1800 ms while USB enumerates,
 *      while charge-only cables cleanly fall back to wireless after 1800 ms.
 *   3. Whenever wired game mode (or its enumeration hold) is active and manual
 *      pairing is not forced, any stray or late-arriving Classic EDR or Xbox
 *      BLE HOGP game link is kicked off (rate-limited every 600 ms) so USB + BT
 *      duplicate controller connections cannot persist.
 *   4. Sliding directly between wireless profiles (NS <-> PC) while a Classic
 *      EDR link is active waits for async HCI/HID teardown (capped at 2000 ms)
 *      and then re-triggers arbitration so the new profile immediately pages
 *      its bonded host.
 */
#ifndef CFW_ARB_H
#define CFW_ARB_H

#include <stdint.h>

#define CFW_ARB_WIRED_DROP_MS      2500U
#define CFW_ARB_USB_ENUM_MS        1800U
#define CFW_ARB_BT_KICK_MS          600U
#define CFW_ARB_EDR_TEARDOWN_MS    2000U

typedef struct {
    uint8_t  wired_debounced;
    uint8_t  wired_drop_active;
    uint32_t wired_drop_start_ms;
    uint8_t  usb_enum_active;
    uint32_t usb_enum_start_ms;
    uint8_t  bt_kick_armed;
    uint32_t last_bt_kick_ms;
    uint8_t  switch_reconn_pending;
    uint32_t switch_reconn_start_ms;
} cfw_arb_t;

typedef struct {
    uint8_t wired_act;         /* 1 = USB game profile is configured (debounced) */
    uint8_t wired_suppress;    /* 1 = suppress game wireless (wired_act OR USB enum hold) */
    uint8_t kick_game_bt;      /* 1 = enforce immediate disconnect + disable of game BT */
    uint8_t wait_edr_teardown; /* 1 = old wireless EDR profile is still disconnecting */
    uint8_t retrigger_arb;     /* 1 = old EDR teardown finished; re-run profile reconnect */
} cfw_arb_out_t;

static inline void cfw_arb_init(cfw_arb_t *a)
{
    a->wired_debounced        = 0U;
    a->wired_drop_active      = 0U;
    a->wired_drop_start_ms    = 0U;
    a->usb_enum_active        = 0U;
    a->usb_enum_start_ms      = 0U;
    a->bt_kick_armed          = 0U;
    a->last_bt_kick_ms        = 0U;
    a->switch_reconn_pending  = 0U;
    a->switch_reconn_start_ms = 0U;
}

static inline void cfw_arb_note_usb_attach(cfw_arb_t *a, uint32_t now_ms,
                                           uint8_t attach_usb, uint8_t is_game_usb)
{
    if (attach_usb && is_game_usb) {
        a->usb_enum_active   = 1U;
        a->usb_enum_start_ms = now_ms;
    } else {
        a->usb_enum_active   = 0U;
        a->wired_debounced   = 0U;
        a->wired_drop_active = 0U;
    }
}

static inline void cfw_arb_note_switch_change(cfw_arb_t *a, uint32_t now_ms,
                                              uint8_t is_off_switch, uint8_t edr_busy)
{
    if (!is_off_switch && edr_busy) {
        a->switch_reconn_pending  = 1U;
        a->switch_reconn_start_ms = now_ms;
    } else {
        a->switch_reconn_pending  = 0U;
    }
}

static inline void cfw_arb_eval(cfw_arb_t *a, uint32_t now_ms,
                                uint8_t vbus_stable, uint8_t usb_configured,
                                uint8_t is_game_usb, uint8_t pair_forced,
                                uint8_t game_bt_active, uint8_t edr_busy,
                                cfw_arb_out_t *out)
{
    uint8_t wired_raw = (vbus_stable && usb_configured && is_game_usb) ? 1U : 0U;

    if (wired_raw) {
        a->wired_debounced   = 1U;
        a->wired_drop_active = 0U;
        a->usb_enum_active   = 0U;
    } else if (!vbus_stable || !is_game_usb) {
        a->wired_debounced   = 0U;
        a->wired_drop_active = 0U;
        a->usb_enum_active   = 0U;
    } else if (a->wired_debounced) {
        if (!a->wired_drop_active) {
            a->wired_drop_active   = 1U;
            a->wired_drop_start_ms = now_ms;
        } else if ((uint32_t)(now_ms - a->wired_drop_start_ms) >= CFW_ARB_WIRED_DROP_MS) {
            a->wired_debounced   = 0U;
            a->wired_drop_active = 0U;
        }
    }

    if (a->usb_enum_active
        && (uint32_t)(now_ms - a->usb_enum_start_ms) >= CFW_ARB_USB_ENUM_MS) {
        a->usb_enum_active = 0U;
    }

    out->wired_act         = a->wired_debounced;
    out->wired_suppress    = (a->wired_debounced || a->usb_enum_active) ? 1U : 0U;
    out->kick_game_bt      = 0U;
    out->wait_edr_teardown = 0U;
    out->retrigger_arb     = 0U;

    if (out->wired_suppress) {
        a->switch_reconn_pending = 0U;
    } else if (a->switch_reconn_pending) {
        if (!edr_busy
            || (uint32_t)(now_ms - a->switch_reconn_start_ms) >= CFW_ARB_EDR_TEARDOWN_MS) {
            a->switch_reconn_pending = 0U;
            out->retrigger_arb       = 1U;
        } else {
            out->wait_edr_teardown   = 1U;
        }
    }

    if (out->wired_suppress && !pair_forced && game_bt_active) {
        if (!a->bt_kick_armed
            || (uint32_t)(now_ms - a->last_bt_kick_ms) >= CFW_ARB_BT_KICK_MS) {
            a->bt_kick_armed   = 1U;
            a->last_bt_kick_ms = now_ms;
            out->kick_game_bt  = 1U;
        }
    } else if (!game_bt_active || !out->wired_suppress) {
        a->bt_kick_armed = 0U;
    }
}

/* Re-enumerate wired Xbox USB (X360 or GIP) whenever its endpoint bInterval changes */
static inline uint8_t cfw_arb_xbox_poll_needs_reenum(uint8_t vbus_stable,
                                                     uint8_t is_xbox_usb,
                                                     uint8_t prev_interval_ms,
                                                     uint8_t new_interval_ms)
{
    return (vbus_stable && is_xbox_usb && prev_interval_ms != new_interval_ms) ? 1U : 0U;
}

#endif /* CFW_ARB_H */
