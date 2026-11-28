/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Xbox Series X|S BLE HID-over-GATT (HOGP, 045E:0B13) Profile.
 *
 * Implements:
 *   - GAP  (0x1800): Device Name "Xbox Wireless Controller", Appearance 0x03C4, PPCP 7.5-15ms
 *   - GATT (0x1801): Service Changed (0x2A05)
 *   - DIS  (0x180A): Manufacturer "Microsoft", Firmware Rev "5.17.3202.0", PnP ID 045E:0B13 v0513
 *   - BAS  (0x180F): Battery Level (0x2A19, Read + Notify, live BR23 SARADC VBAT %)
 *   - HID  (0x1812): HID Info, 334-byte Xbox Series Report Map, Control Point, Protocol Mode,
 *                    Report 1 (16B Gamepad Input + Share), Report 2 (1B Consumer Home),
 *                    Report 3 (8B Impulse/Main Rumble Output -> hw_haptics_set_xbox),
 *                    Report 4 (1B Battery Input)
 */
#ifndef __BT_BLE_HOGP_H__
#define __BT_BLE_HOGP_H__

#include <stdint.h>
#include "gp_state.h"

typedef struct {
    uint16_t con_handle;
    uint16_t att_mtu;
    uint16_t conn_interval;
    uint8_t  ccc_rpt1;
    uint8_t  ccc_rpt2;
    uint8_t  ccc_rpt4;
    uint8_t  ccc_bat;
    uint8_t  protocol_mode;
    uint8_t  suspended;
    uint8_t  battery_pct;
    uint8_t  charging;
    uint16_t vbat_mv;
    uint32_t tx_ok_cnt;
    uint32_t tx_drop_cnt;
    uint32_t rumble_rx_cnt;
    uint32_t read_cb_cnt;
    uint32_t write_cb_cnt;
    uint32_t conn_param_req_cnt;
    uint8_t  last_rumble_raw[8];
} bt_ble_hogp_stats_t;

/* Accessors for GATT DB & ATT callbacks wired by bt_core.c */
const uint8_t *bt_ble_hogp_get_gatt_db(void);
uint16_t       bt_ble_hogp_att_read_cb(uint16_t con_handle, uint16_t att_handle,
                                       uint16_t offset, uint8_t *buffer, uint16_t buffer_size);
int            bt_ble_hogp_att_write_cb(uint16_t con_handle, uint16_t att_handle,
                                        uint16_t transaction_mode, uint16_t offset,
                                        uint8_t *buffer, uint16_t buffer_size);

/* Lifecycle hooks called from bt_core.c HCI / ATT / L2CAP event handler */
void bt_ble_hogp_on_connect(uint16_t con_handle);
void bt_ble_hogp_on_disconnect(void);
void bt_ble_hogp_on_mtu_exchange(uint16_t att_mtu);
void bt_ble_hogp_on_encrypt(uint8_t encrypted, uint8_t is_reconnect);
void bt_ble_hogp_on_conn_update(uint16_t interval);
void bt_ble_hogp_on_conn_param_rsp(uint16_t result);

/* Update battery telemetry (called periodically from app_core) */
void bt_ble_hogp_set_battery(uint8_t pct, uint16_t vbat_mv, uint8_t charging);

/* Stage input report for BLE TX (called from app_core; drains in btstack) */
void bt_ble_hogp_tick(const gp_state_t *st, uint32_t now_ms);

/* Drain pending ATT notifications & conn-param requests strictly inside btstack task */
void bt_ble_hogp_run_in_btstack(void);

/* Thread-safe rumble handoff from btstack task -> app_core haptics engine */
int  bt_ble_hogp_consume_rumble(uint8_t *left, uint8_t *right,
                                uint8_t *lt, uint8_t *rt, uint32_t *dur_ms);

/* Diagnostics snapshot for USB CDC `bt` command */
void bt_ble_hogp_get_stats(bt_ble_hogp_stats_t *out);

#endif /* __BT_BLE_HOGP_H__ */
