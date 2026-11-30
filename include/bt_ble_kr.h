/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD BLE `kr` Configuration Service ("Mobapad-Pro2-HD", 0xFF00/FF01/FF02).
 *
 * M3.1: Full ~53-command Mobapad App 2.9.0+ protocol compatibility:
 *   - 0x77/08 142-byte 11-chunk full profile dump (turbo + triggers + sticks + rumble + motion)
 *   - 0x86/01..09 full capability descriptors
 *   - 0x6C/10..12 & 0x3D & 0x50 multi-target & single-key remapping
 *   - 0x37/0x38/0x3A/0x46..0x49/0x4D/0x79/0x80 Turbo & 80-step Macro sync + live recording
 *   - 0x3E/0x3F(0D,0E,12..15)/0x39/0x85(03,04,08) Stick & Trigger response curves
 *   - 0x5B/0x6A Motion aim-assist config + 0x01/0x02/0x07 active Key Test stream
 */
#ifndef __BT_BLE_KR_H__
#define __BT_BLE_KR_H__

#include <stdint.h>
#include "gp_state.h"
#include "cfw_cfg_store.h"

typedef enum {
    KR_CAL_CMD_NONE = 0,
    KR_CAL_STICK_START,
    KR_CAL_STICK_FINISH,
    KR_CAL_IMU_START,
    KR_CAL_IMU_CANCEL,
} kr_cal_cmd_t;

typedef struct {
    uint16_t con_handle;
    uint8_t  ccc_ff02;
    uint8_t  ccc_ff11;
    uint8_t  ccc_bat;
    uint8_t  kb_mode;      /* 0x00=Normal, 0x02=KeyTest(0x07), 0x10=MacroRec */
    uint8_t  battery_pct;
    uint8_t  charging;
    uint8_t  sleep_min;
    uint16_t poll_rate_hz;
    uint8_t  dock_wake;
    uint32_t rx_cmd_cnt;
    uint32_t tx_rsp_cnt;
    uint8_t  last_cmd;
} bt_ble_kr_stats_t;

const uint8_t *bt_ble_kr_get_gatt_db(void);
uint16_t       bt_ble_kr_att_read_cb(uint16_t con_handle, uint16_t att_handle,
                                     uint16_t offset, uint8_t *buffer, uint16_t buffer_size);
int            bt_ble_kr_att_write_cb(uint16_t con_handle, uint16_t att_handle,
                                      uint16_t transaction_mode, uint16_t offset,
                                      uint8_t *buffer, uint16_t buffer_size);

void bt_ble_kr_on_connect(uint16_t con_handle);
void bt_ble_kr_on_disconnect(void);
void bt_ble_kr_set_mac(const uint8_t mac_le[6]);
void bt_ble_kr_set_battery(uint8_t pct, uint8_t charging);
void bt_ble_kr_set_sleep_min(uint8_t mins);
void bt_ble_kr_sync_from_cfg(void);
void bt_ble_kr_set_shutdown_freeze(uint8_t freeze);

/* Also callable from USB HID `0x05` tunnel or unit tests to process a raw `kr` frame */
void bt_ble_kr_process_packet(const uint8_t *buf, uint16_t len);

/* Bidirectional USB HID `0x05` OUT -> `0x04` IN `kr` tunnel (call from app_core, NOT USB ISR) */
void bt_ble_kr_process_usb_packet(const uint8_t *buf, uint16_t len);
int  bt_ble_kr_peek_usb_reply(uint8_t out20[20], uint8_t *len_out);
void bt_ble_kr_consume_usb_reply(void);
int  bt_ble_kr_pop_usb_reply(uint8_t out20[20], uint8_t *len_out);
void bt_ble_kr_reset_usb_tunnel(void);

/* Unsolicited App push notifications (0x43 IMU cal done, 0x57 Stick cal done) */
void bt_ble_kr_notify_imu_cal_done(int ok);
void bt_ble_kr_notify_stick_cal_done(int ok);

/* Drain queued FF02/FF11 notifications strictly inside btstack task (ble_profile_loop) */
void bt_ble_kr_run_in_btstack(void);

/* Build 17B `0x07` Key Test report matching Mobapad App 40-bit layout */
void bt_ble_kr_build_07_test_pkt(const gp_state_t *out_st, const gp_state_t *raw_st,
                                 const cfw_cfg_t *cfg, uint8_t pkt[17]);

/* Call every 8 ms from app_core to process OTA RX, 0x07/0x48 streams & nudge btstack TX */
void bt_ble_kr_tick(const gp_state_t *out_st, const gp_state_t *raw_st, uint32_t now_ms);

/* Thread-safe handoff for runtime actions into app_core */
int  bt_ble_kr_consume_sleep_min(uint8_t *mins_out);
int  bt_ble_kr_consume_poll_rate(uint16_t *hz_out);
int  bt_ble_kr_consume_vib_level(uint8_t *level_pct);
int  bt_ble_kr_consume_vib_levels(uint8_t *left_pct, uint8_t *right_pct);
int  bt_ble_kr_consume_vib_test(uint8_t *left, uint8_t *right, uint32_t *dur_ms);
int  bt_ble_kr_consume_logo_effect(uint8_t *open, uint8_t *bright, uint8_t *speed,
                                   uint8_t *mode, uint8_t *r, uint8_t *g, uint8_t *b);
int  bt_ble_kr_consume_stick_cfg_changed(void);
int  bt_ble_kr_consume_cfg_reset(void);
int  bt_ble_kr_consume_cal_cmd(kr_cal_cmd_t *cmd_out);
int  bt_ble_kr_consume_cdc_req(void);
void bt_ble_kr_reset_macro_rec_owner(void);

void bt_ble_kr_get_stats(bt_ble_kr_stats_t *out);

#endif /* __BT_BLE_KR_H__ */
