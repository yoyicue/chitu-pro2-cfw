/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Dual-Mode Bluetooth (BLE + Classic EDR) core lifecycle and telemetry.
 */
#ifndef __BT_CORE_H__
#define __BT_CORE_H__

#include <stdint.h>
#include "bt_bond_store.h"

#ifndef CF_XBOX_BT_BLE
#define CF_XBOX_BT_BLE 0
#endif

typedef enum {
    BT_BLE_MODE_OFF = 0,
    BT_BLE_MODE_XBOX_HOGP,
    BT_BLE_MODE_MOBAPAD_KR,
} bt_ble_mode_t;

typedef enum {
    BT_EDR_MODE_OFF = 0,
    BT_EDR_MODE_CONNECTABLE,   /* Page scan ON, Inquiry scan OFF (reconnect known host) */
    BT_EDR_MODE_PAIRING,       /* Inquiry scan ON + Page scan ON (discoverable) */
} bt_edr_mode_t;

typedef enum {
    BT_EDR_PROF_SWITCH1 = 0,   /* Nintendo Switch 1 Pro (057E:2009, MAC byte[2]=0x58) */
    BT_EDR_PROF_XBOX    = 1,   /* Xbox Wireless Controller (045E:02E0, MAC byte[2]=0x55) */
} bt_edr_profile_t;

typedef struct {
    uint8_t  started;
    uint8_t  init_ok;
    uint8_t  ble_mode;
    uint8_t  ble_adv_on;
    uint16_t ble_conn_handle;
    uint16_t ble_conn_interval;
    uint8_t  ble_encrypted;
    uint8_t  edr_mode;
    uint8_t  edr_profile;
    uint8_t  edr_connected;
    uint32_t init_ok_ms;
    uint32_t event_cnt;
    uint32_t ble_pkt_cnt;
    uint32_t syscfg_rd_cnt;
    uint32_t syscfg_wr_cnt;
    uint8_t  mac_base[6];   /* Factory base MAC (big-endian display order) */
    uint8_t  mac_ble[6];    /* Active BLE public MAC (big-endian) */
    uint8_t  mac_edr[6];    /* Active Classic EDR MAC (big-endian: 0x58 NS / 0x55 Xbox) */
    uint8_t  mac_kr[6];     /* Mobapad kr BLE MAC (big-endian: 0x59) */
} bt_core_status_t;

/* Initialize BT controller/stack */
void     bt_core_init(const uint8_t *factory_mac_le);

/* Non-blocking async launch of bt_core_init() on dedicated RTOS task */
void     bt_core_start_async(const uint8_t *factory_mac_le);

/* Non-blocking drain of app_core RTOS task queue (SYS_BT_EVENT) */
void     bt_core_poll_events(uint32_t now_ms);

/* Switch BLE advertising & GATT profile (OFF / XBOX_HOGP / MOBAPAD_KR) */
void     bt_core_set_ble_mode(bt_ble_mode_t mode);
void     bt_core_ble_disconnect(void);
void     bt_core_ble_clear_bonds(void);

/* Control Classic EDR profile & discoverable/connectable mode */
void     bt_core_set_edr_profile(bt_edr_profile_t prof);
void     bt_core_set_edr_mode(bt_edr_mode_t mode);
void     bt_core_edr_disconnect(void);
int      bt_core_edr_reconnect(void);
int      bt_core_edr_wake_switch(uint16_t timeout_ms);
void     bt_core_edr_wake_cancel(void);
int      bt_core_edr_wake_is_active(void);
int      bt_core_edr_wake_consume_done(uint8_t *acked_out);
void     bt_core_edr_clear_bonds(void);

/* Atomic Ping-Pong Flash Bond Store bridge (0x0F0000..0x0F1FFF, app_core only) */
int      bt_sdk_bond_init(void);
void     bt_sdk_bond_mark_dirty(uint32_t now_ms);
void     bt_sdk_bond_poll(uint32_t now_ms);
int      bt_sdk_bond_flush_now(void);
int      bt_sdk_bond_clear_all(void);
void     bt_sdk_bond_clear_ble(void);
void     bt_sdk_bond_clear_edr(void);
int      bt_sdk_bond_has_ble(void);
void     bt_sdk_bond_get_stats(bt_bond_store_stats_t *out);

/* Snapshot live BT telemetry for CDC diagnostics */
void     bt_core_get_status(bt_core_status_t *out);

/* Read/clear SDK printf/log ring buffer (captured from putbyte) */
uint32_t bt_sdk_log_read(char *out, uint32_t max_len);
void     bt_sdk_log_clear(void);

/* RTOS / IRQ / SARADC live diagnostics */
typedef struct {
    uint32_t vbg_con;
    uint32_t vbg_res;
    uint32_t vbg_loops;
    uint32_t vbat_con;
    uint32_t vbat_res;
    uint32_t vbat_loops;
    uint32_t bt_con;
    uint32_t bt_res;
    uint32_t bt_loops;
    uint32_t vbg_trim;
    uint32_t vbat_mv;
    uint32_t bt_mv;
    uint32_t pb4_res;
    uint32_t pb4_mv;
} bt_sdk_adc_diag_t;

typedef struct {
    uint32_t stage;
    uint32_t adc_cnt;
    uint32_t adc_last_ch;
    uint32_t syscfg_last_rd;
    uint32_t syscfg_last_wr;
    uint32_t ble_prof_cnt;
    uint32_t last_reti;
} bt_sdk_trace_t;

uint32_t bt_sdk_jiffies(void);
uint32_t bt_sdk_icfg(void);
uint32_t bt_sdk_irq_vec(uint8_t idx);
void     bt_sdk_delay_ticks(int ticks);
void     bt_sdk_adc_diag(bt_sdk_adc_diag_t *out);
void     bt_sdk_sample_battery_raw(uint16_t *pb4_mv_out, uint16_t *sys_vbat_mv_out,
                                   uint16_t *vbg_raw_out, uint16_t *pb4_raw_out);
uint8_t  bt_sdk_read_battery_pct(uint16_t *vbat_mv_out);
void     bt_sdk_get_trace(bt_sdk_trace_t *out);
void     bt_sdk_record_stage(uint32_t stage);
void     bt_sdk_record_ble_prof(void);

/* Internal callbacks shared between bt_sdk_glue.c and bt_core.c */
const uint8_t *bt_core_get_edr_mac_ptr(void);
const uint8_t *bt_core_get_ble_mac_ptr(void);
const char    *bt_core_get_edr_name_ptr(void);
void           bt_core_count_syscfg(int is_write);

#endif /* __BT_CORE_H__ */
