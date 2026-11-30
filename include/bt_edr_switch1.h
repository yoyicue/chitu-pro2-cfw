/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Nintendo Switch 1 Pro Controller Classic Bluetooth EDR HID Profile (057E:2009).
 *
 * Implements:
 *   - SDP Device ID (PnP 0x1200): USB-IF VID 0x057E, PID 0x2009, Ver 0x0001
 *   - SDP HID (0x1124): Gamepad Subclass 0x08, "Wireless Gamepad", 203-byte Switch Pro Report Map
 *   - Full-MTU L2CAP HIDP Interrupt TX (--wrap=hid_diy_data_try_send bypasses 30B SDK cap)
 *   - Shared Switch 1 Pro protocol engine (0x01/0x10/0x21/0x30 + 6-axis IMU + HD Rumble)
 */
#ifndef __BT_EDR_SWITCH1_H__
#define __BT_EDR_SWITCH1_H__

#include <stdint.h>
#include "gp_state.h"

typedef struct {
    uint16_t hid_cid;
    uint8_t  connected;
    uint8_t  active_profile; /* 0=Switch1 (057E:2009), 1=Xbox (045E:02E0) */
    uint8_t  imu_enabled;
    uint8_t  rumble_enabled;
    uint8_t  led_mask;
    uint32_t rx_cnt;
    uint32_t subcmd_cnt;
    uint32_t tx_ok_cnt;
    uint32_t tx_drop_cnt;
    uint32_t reconn_try_cnt;
} bt_edr_switch1_stats_t;

/* Register Classic EDR HID callbacks (call before btstack_init()) */
void    bt_edr_switch1_init(const uint8_t *factory_mac_le);

/* Select active Classic EDR HID/SDP identity: 0 = Switch 1 Pro, 1 = Xbox 045E:02E0 */
void    bt_edr_set_profile(uint8_t is_xbox);
uint8_t bt_edr_get_profile(void);

/* Classic EDR HID input report TX tick (Switch 0x30/0x31 or Xbox 0x01/0x02/0x04) */
void    bt_edr_switch1_tick(const gp_state_t *st, uint32_t now_ms);

/* Controller-initiated active reconnect (pages bonded Switch/Xbox host & opens PSM 0x11 + 0x13).
 * Safe to call from app_core; executes hid_send_cmd_ioctrl(mac, 8) inside btstack task. */
int     bt_edr_switch1_request_reconnect(const uint8_t *peer_mac_opt);
void    bt_edr_switch1_cancel_reconnect(void);
int     bt_edr_switch1_request_wake(const uint8_t local_mac_le[6], uint16_t timeout_ms);
void    bt_edr_switch1_cancel_wake(void);

/* Called from ble_profile_loop() strictly inside btstack task to dispatch active reconnect. */
void    bt_edr_switch1_run_in_btstack(void);

/* Thread-safe 8-byte Switch HD Rumble handoff -> hw_haptics_set_switch_raw() */
int     bt_edr_switch1_consume_rumble(uint8_t out8[8]);

/* Thread-safe Xbox Classic BT PID Rumble handoff -> hw_haptics_set_xbox() */
int     bt_edr_xbox_consume_rumble(uint8_t *l, uint8_t *r, uint8_t *lt, uint8_t *rt, uint32_t *dur_ms);

/* Returns 1 once when Switch host sends Subcmd 0x06 (Set HCI State = 0x00 sleep)
 * or terminates an active Switch HID session remotely via console power-off. */
int     bt_edr_switch1_consume_sleep_req(void);

/* Notify Switch 1 EDR layer of HCI Disconnection Complete (0x05) so remote console
 * power-off (reason 0x13/0x15) triggers immediate sleep just like Subcmd 0x06 0x00. */
void    bt_edr_switch1_on_hci_disconnect(uint8_t reason, uint8_t local_initiated);

/* Pure host-testable helper: returns 1 when a Switch 1 HID teardown should trigger
 * immediate controller soft power-off (console power button / sleep). */
static inline int bt_edr_switch1_should_sleep_on_disc(uint8_t active_profile,
                                                      uint8_t hid_session_ready,
                                                      uint8_t local_initiated,
                                                      uint8_t hci_reason,
                                                      uint8_t pending_hci_state)
{
    if (active_profile != 0U) {
        return 0;
    }
    if (pending_hci_state == 0x00U) {
        return 1;
    }
    if (hid_session_ready && !local_initiated
        && (hci_reason == 0x13U || hci_reason == 0x15U)) {
        return 1;
    }
    return 0;
}

/* Pure host-testable helpers for Switch 1 Simple HID (0x3F) input-change & pacing gate. */
static inline int bt_edr_switch1_3f_input_changed(uint8_t tx_valid,
                                                  uint32_t eff_btns, uint32_t last_btns,
                                                  uint8_t eff_dpad, uint8_t last_dpad,
                                                  int16_t lx, int16_t last_lx,
                                                  int16_t ly, int16_t last_ly,
                                                  int16_t rx, int16_t last_rx,
                                                  int16_t ry, int16_t last_ry)
{
    return (!tx_valid || eff_btns != last_btns || eff_dpad != last_dpad
            || lx != last_lx || ly != last_ly || rx != last_rx || ry != last_ry) ? 1 : 0;
}

static inline int bt_edr_switch1_should_send_3f(int input_changed, uint32_t dt_tx_ms)
{
    if (!input_changed && dt_tx_ms < 250U) {
        return 0;
    }
    if (dt_tx_ms < 10U) {
        return 0;
    }
    return 1;
}

uint8_t bt_edr_switch1_is_connected(void);
uint8_t bt_edr_switch1_get_led_mask(void);
uint8_t bt_edr_switch1_get_home_led(void);
void    bt_edr_switch1_set_colors(const uint8_t colors13[13]);
int     bt_edr_switch1_consume_colors(uint8_t out13[13]);
void    bt_edr_switch1_set_user_cal(const uint8_t stick22[22], const uint8_t imu26[26]);
int     bt_edr_switch1_consume_user_cal(uint8_t stick22_out[22], uint8_t imu26_out[26]);
void    bt_edr_switch1_get_stats(bt_edr_switch1_stats_t *out);

typedef struct {
    uint32_t ms;
    uint8_t  tag;   /* 1=BT_CON, 2=BT_HCI, 3=HID_MSG, 4=HID_RX, 5=HID_TX_REP */
    uint8_t  a;
    uint16_t b;
    uint8_t  len;
    uint8_t  data[20];
} bt_edr_trace_ev_t;

void     bt_edr_trace_push(uint8_t tag, uint8_t a, uint16_t b, const uint8_t *data, uint8_t len);
uint32_t bt_edr_trace_read(bt_edr_trace_ev_t *out, uint32_t max_n);
void     bt_edr_trace_clear(void);

#endif /* __BT_EDR_SWITCH1_H__ */
