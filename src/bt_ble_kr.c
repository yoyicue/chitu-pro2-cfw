/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD BLE `kr` Configuration Service ("Mobapad-Pro2-HD", 0xFF00/FF01/FF02).
 *
 * M3.1: Full ~53-command Mobapad App 2.9.0+ protocol compatibility.
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "br23_irq.h"
#include "cfw_cfg_store.h"
#include "cfw_input_engine.h"
#include "cfw_ota.h"
#include "cfw_version.h"
#include "hw_input.h"
#include "bt_ble_kr.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);
extern void  stack_run_loop_resume(void);

#define KR_H_GAP_NAME         0x0003U
#define KR_H_GATT_SVC_CHG_CCC 0x000BU
#define KR_H_DIS_MFR          0x0012U
#define KR_H_DIS_FW           0x0014U
#define KR_H_BAS_VAL          0x0022U
#define KR_H_BAS_CCC          0x0023U
#define KR_H_FF01_VAL         0x0032U
#define KR_H_FF02_VAL         0x0034U
#define KR_H_FF02_CCC         0x0035U
#define KR_H_FF11_VAL         0x0042U
#define KR_H_FF11_CCC         0x0043U
#define KR_H_FF12_VAL         0x0045U

/* 48-slot 20B notification queue (handles FF02 bursts & FF11 OTA notifications) */
#define KR_TX_Q_SLOTS     48U
/* 32-slot 20B USB HID `0x04` IN reply queue (handles multi-chunk 0x77/08 over USB) */
#define KR_USB_TX_Q_SLOTS 32U
/* 32-slot async OTA RX queue (decouples btstack ATT writes from app_core Flash erase/write) */
#define OTA_RX_Q_SLOTS    32U

typedef struct {
    uint16_t att_handle;
    uint8_t  len;
    uint8_t  data[20];
} kr_tx_pkt_t;

typedef struct {
    uint8_t is_data; /* 0 = FF11 control, 1 = FF12 data */
    uint8_t len;
    uint8_t data[20];
} ota_rx_pkt_t;

static const uint8_t g_kr_name[] = "Mobapad-Pro2-HD";
static const uint8_t g_kr_mfr[]  = "CHITU-PRO2-CFW";
static const uint8_t g_kr_fw[]   = CFW_VERSION_STR;

/* Compiled JieLi ATT DB for Mobapad `kr` Config (0xFF00) + Safe OTA (0xFF10) Services */
static const uint8_t g_kr_gatt_db[] = {
    /* 0x1800 Generic Access (Name + Appearance + PPCP matching stock 0.22) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x01U, 0x00U, 0x00U, 0x28U, 0x00U, 0x18U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x02U, 0x00U, 0x03U, 0x28U, 0x02U, 0x03U, 0x00U, 0x00U, 0x2AU,
    0x08U, 0x00U, 0x02U, 0x01U, 0x03U, 0x00U, 0x00U, 0x2AU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x04U, 0x00U, 0x03U, 0x28U, 0x02U, 0x05U, 0x00U, 0x01U, 0x2AU,
    0x0AU, 0x00U, 0x02U, 0x00U, 0x05U, 0x00U, 0x01U, 0x2AU, 0xC4U, 0x03U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x06U, 0x00U, 0x03U, 0x28U, 0x02U, 0x07U, 0x00U, 0x04U, 0x2AU,
    0x10U, 0x00U, 0x02U, 0x00U, 0x07U, 0x00U, 0x04U, 0x2AU,
    0x0CU, 0x00U, 0x18U, 0x00U, 0x00U, 0x00U, 0x90U, 0x01U,

    /* 0x1801 Generic Attribute (0x2A05 Service Changed: prevents stale phone GATT cache across 0.22 <-> CFW) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x08U, 0x00U, 0x00U, 0x28U, 0x01U, 0x18U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x09U, 0x00U, 0x03U, 0x28U, 0x20U, 0x0AU, 0x00U, 0x05U, 0x2AU,
    0x08U, 0x00U, 0x20U, 0x00U, 0x0AU, 0x00U, 0x05U, 0x2AU,
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x0BU, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,

    /* 0x180A Device Information (Manufacturer + FW Rev + PnP ID) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x10U, 0x00U, 0x00U, 0x28U, 0x0AU, 0x18U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x11U, 0x00U, 0x03U, 0x28U, 0x02U, 0x12U, 0x00U, 0x29U, 0x2AU,
    0x08U, 0x00U, 0x02U, 0x01U, 0x12U, 0x00U, 0x29U, 0x2AU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x13U, 0x00U, 0x03U, 0x28U, 0x02U, 0x14U, 0x00U, 0x26U, 0x2AU,
    0x08U, 0x00U, 0x02U, 0x01U, 0x14U, 0x00U, 0x26U, 0x2AU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x15U, 0x00U, 0x03U, 0x28U, 0x02U, 0x16U, 0x00U, 0x50U, 0x2AU,
    0x0FU, 0x00U, 0x02U, 0x00U, 0x16U, 0x00U, 0x50U, 0x2AU,
    0x02U, 0x7EU, 0x05U, 0x09U, 0x20U, 0x00U, 0x01U,

    /* 0x180F Battery Service */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x20U, 0x00U, 0x00U, 0x28U, 0x0FU, 0x18U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x21U, 0x00U, 0x03U, 0x28U, 0x12U, 0x22U, 0x00U, 0x19U, 0x2AU,
    0x08U, 0x00U, 0x12U, 0x01U, 0x22U, 0x00U, 0x19U, 0x2AU,
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x23U, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,

    /* 0xFF00 Mobapad kr Config Service (FF01 = WRITE_WITHOUT_RESPONSE 0x04 matching stock 0.22) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x30U, 0x00U, 0x00U, 0x28U, 0x00U, 0xFFU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x31U, 0x00U, 0x03U, 0x28U, 0x04U, 0x32U, 0x00U, 0x01U, 0xFFU,
    0x08U, 0x00U, 0x04U, 0x01U, 0x32U, 0x00U, 0x01U, 0xFFU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x33U, 0x00U, 0x03U, 0x28U, 0x10U, 0x34U, 0x00U, 0x02U, 0xFFU,
    0x08U, 0x00U, 0x10U, 0x00U, 0x34U, 0x00U, 0x02U, 0xFFU,
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x35U, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,

    /* 0xFF10 Safe Bank-A Firmware Upgrade Service (FF11 Control/Notify + FF12 Data) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x40U, 0x00U, 0x00U, 0x28U, 0x10U, 0xFFU,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x41U, 0x00U, 0x03U, 0x28U, 0x1CU, 0x42U, 0x00U, 0x11U, 0xFFU,
    0x08U, 0x00U, 0x1CU, 0x01U, 0x42U, 0x00U, 0x11U, 0xFFU,
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x43U, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,
    0x0DU, 0x00U, 0x02U, 0x00U, 0x44U, 0x00U, 0x03U, 0x28U, 0x0CU, 0x45U, 0x00U, 0x12U, 0xFFU,
    0x08U, 0x00U, 0x0CU, 0x01U, 0x45U, 0x00U, 0x12U, 0xFFU,

    /* End of GATT DB */
    0x00U, 0x00U,
};

static bt_ble_kr_stats_t g_kr = {
    .sleep_min    = 10U,
    .poll_rate_hz = 1000U,
    .dock_wake    = 1U,
};
static uint8_t           g_unit_mac_le[6];

static kr_tx_pkt_t       g_tx_q[KR_TX_Q_SLOTS];
static volatile uint8_t  g_tx_head;
static volatile uint8_t  g_tx_tail;

static uint8_t           g_usb_tx_q[KR_USB_TX_Q_SLOTS][20];
static uint8_t           g_usb_tx_len[KR_USB_TX_Q_SLOTS];
static volatile uint8_t  g_usb_tx_head;
static volatile uint8_t  g_usb_tx_tail;
static uint8_t           g_usb_kr_active;
static uint8_t           g_usb_kb_mode;
static volatile uint8_t  g_macro_rec_owner; /* 0=none, 1=BLE, 2=USB */

typedef enum {
    KR_DST_BLE = 0,
    KR_DST_USB = 1,
} kr_tx_dst_t;

#define KR_PAGED_BUF_CAP      288U
#define KR_PAGED_MAX_PAGES    255U
#define KR_MACRO_79_MAX_BYTES (KR_PAGED_MAX_PAGES * 14U) /* 3570B: fits 3 x 80 single-key slots (1701B) */
#define KR_DEFER_Q_SLOTS      8U
#define KR_DEFER_MAX_CMD_LEN  32U /* Covers BLE long writes e.g. 22B..25B 3-group 0x6C/10 */

/* Capability bits returned by CFW `0x53/13` QueryCfwCapabilities */
#define KR_CAP_FULL_MACRO_EXPORT  0x0001U /* 255-page on-demand 0x79/01 without 1536B cap */
#define KR_CAP_ATOMIC_2E_REENABLE 0x0002U /* 0x2E method 0..2 re-enables untouched macro steps */

typedef struct {
    volatile uint8_t active;
    uint8_t          fmt;           /* 0=sub14, 1=slot13, 2=nosub15, 3=macro79_stream */
    uint8_t          cmd;
    uint8_t          sub;
    uint8_t          slot;
    uint8_t          trail;
    uint8_t          total_pages;
    uint16_t         next_page;     /* 1..total_pages (uint16_t avoids 255->0 wrap!) */
    uint16_t         plen;
    uint8_t          staged_len;    /* Non-zero if staged_pkt awaits TX ring space */
    uint8_t          staged_pkt[20];
    uint8_t          buf[KR_PAGED_BUF_CAP];
    /* Streaming cursor for fmt == 3 (`0x79/01` frozen-snapshot encoder) */
    uint8_t          m79_slot_steps[CFW_MACRO_SLOTS];
    uint8_t          m79_m;
    uint8_t          m79_stage;     /* 0=7B slot header, 1=step record */
    uint8_t          m79_s;
    uint8_t          m79_off;
    uint8_t          m79_step_len;
    uint8_t          m79_step_buf[18];
} kr_paged_stream_t;

typedef struct {
    uint8_t len;
    uint8_t data[KR_DEFER_MAX_CMD_LEN];
} kr_defer_cmd_t;

static kr_paged_stream_t g_ble_pg;
static kr_paged_stream_t g_usb_pg;
static cfw_macro_slot_t  g_ble_m79_snap[CFW_MACRO_SLOTS];
static cfw_macro_slot_t  g_usb_m79_snap[CFW_MACRO_SLOTS];
static volatile uint8_t  g_kr_shutdown_frozen;
static volatile uint8_t  g_kr_cmd_active;
static kr_defer_cmd_t    g_ble_defer_q[KR_DEFER_Q_SLOTS];
static volatile uint8_t  g_ble_defer_head;
static volatile uint8_t  g_ble_defer_tail;
static kr_defer_cmd_t    g_usb_defer_q[KR_DEFER_Q_SLOTS];
static volatile uint8_t  g_usb_defer_head;
static volatile uint8_t  g_usb_defer_tail;

static ota_rx_pkt_t      g_ota_rx_q[OTA_RX_Q_SLOTS];
static volatile uint8_t  g_ota_rx_head;
static volatile uint8_t  g_ota_rx_tail;

static uint8_t           g_ble_prev_test_pkt[17];
static uint32_t          g_ble_last_test_ms;
static uint8_t           g_usb_prev_test_pkt[17];
static uint32_t          g_usb_last_test_ms;

static volatile uint8_t  g_sleep_min_dirty;
static volatile uint8_t  g_poll_rate_dirty;
static volatile uint8_t  g_vib_lvl_dirty;
static volatile uint8_t  g_vib_lvl_l;
static volatile uint8_t  g_vib_lvl_r;
static volatile uint8_t  g_vib_test_dirty;
static volatile uint8_t  g_vib_test_l;
static volatile uint8_t  g_vib_test_r;
static volatile uint32_t g_vib_test_dur_ms;
static volatile uint8_t  g_logo_fx_dirty;
static volatile uint8_t  g_stick_cfg_dirty;
static volatile uint8_t  g_cfg_reset_dirty;
static volatile uint8_t  g_cal_cmd_pending;
static volatile uint8_t  g_cdc_req_pending;
static uint8_t           g_imu_cal_sub;
static uint8_t           g_stick_cal_sub;
static uint8_t           g_bat_push_valid;
static uint8_t           g_last_pushed_bat_pct;
static uint8_t           g_last_pushed_chg;

static uint16_t kr_read_blob(const uint8_t *src, uint16_t src_len,
                             uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    if (buffer == NULL) {
        return src_len;
    }
    if (offset >= src_len) {
        return 0U;
    }
    uint16_t avail = (uint16_t)(src_len - offset);
    uint16_t n = (buffer_size < avail) ? buffer_size : avail;
    memcpy(buffer, &src[offset], n);
    return n;
}

static int kr_ble_tx_try_push(uint16_t att_handle, const uint8_t *pkt, uint16_t len);
static int kr_usb_tx_try_push(const uint8_t *pkt, uint16_t len);
static void kr_paged_pump_ble(void);
static void kr_paged_pump_usb(void);
static void kr_process_packet_dst(const uint8_t *buf, uint16_t len, kr_tx_dst_t dst);

/* Runs STRICTLY inside btstack task (ble_profile_loop / ATT write callback) */
static void kr_drain_tx_q_btstack(void)
{
    if (g_kr.con_handle == 0U) {
        local_irq_disable();
        g_tx_tail           = g_tx_head;
        g_ble_pg.active     = 0U;
        g_ble_pg.staged_len = 0U;
        g_ble_defer_head    = 0U;
        g_ble_defer_tail    = 0U;
        local_irq_enable();
        return;
    }
    for (;;) {
        kr_paged_pump_ble();
        kr_tx_pkt_t pkt;
        uint8_t idx;
        local_irq_disable();
        if (g_tx_tail == g_tx_head) {
            local_irq_enable();
            break;
        }
        idx = g_tx_tail;
        pkt = g_tx_q[idx];
        local_irq_enable();

        if ((pkt.att_handle == KR_H_FF02_VAL && (g_kr.ccc_ff02 & 0x01U) == 0U)
            || (pkt.att_handle == KR_H_FF11_VAL && (g_kr.ccc_ff11 & 0x01U) == 0U)) {
            local_irq_disable();
            if (g_tx_tail == idx) {
                g_tx_tail = (uint8_t)((idx + 1U) % KR_TX_Q_SLOTS);
            }
            local_irq_enable();
            continue;
        }
        int remain = 0;
        (void)ble_op_att_get_remain(&remain);
        if (remain < (int)pkt.len + 4) {
            break;
        }
        if (ble_op_att_send_data(pkt.att_handle, pkt.data, pkt.len,
                                 ATT_OP_AUTO_READ_CCC) == BLE_CMD_RET_SUCESS) {
            local_irq_disable();
            if (g_tx_tail == idx) {
                g_tx_tail = (uint8_t)((idx + 1U) % KR_TX_Q_SLOTS);
            }
            local_irq_enable();
            g_kr.tx_rsp_cnt++;
        } else {
            break;
        }
    }
    kr_paged_pump_ble();
}

void bt_ble_kr_run_in_btstack(void)
{
    kr_drain_tx_q_btstack();
}

static int kr_ble_tx_try_push(uint16_t att_handle, const uint8_t *pkt, uint16_t len)
{
    if (g_kr.con_handle == 0U || pkt == NULL || len == 0U || len > 20U) {
        return 0;
    }
    int ok = 0;
    local_irq_disable();
    uint8_t next = (uint8_t)((g_tx_head + 1U) % KR_TX_Q_SLOTS);
    if (next != g_tx_tail) {
        g_tx_q[g_tx_head].att_handle = att_handle;
        g_tx_q[g_tx_head].len        = (uint8_t)len;
        memcpy(g_tx_q[g_tx_head].data, pkt, len);
        g_tx_head = next;
        ok = 1;
    }
    local_irq_enable();
    return ok;
}

static void kr_notify_handle(uint16_t att_handle, const uint8_t *pkt, uint16_t len)
{
    (void)kr_ble_tx_try_push(att_handle, pkt, len);
}

static int kr_usb_tx_try_push(const uint8_t *pkt, uint16_t len)
{
    if (pkt == NULL || len == 0U || len > 20U) {
        return 0;
    }
    int ok = 0;
    local_irq_disable();
    uint8_t next = (uint8_t)((g_usb_tx_head + 1U) % KR_USB_TX_Q_SLOTS);
    if (next != g_usb_tx_tail) {
        g_usb_tx_len[g_usb_tx_head] = (uint8_t)len;
        memcpy(g_usb_tx_q[g_usb_tx_head], pkt, len);
        g_usb_tx_head = next;
        g_kr.tx_rsp_cnt++;
        ok = 1;
    }
    local_irq_enable();
    return ok;
}

static void kr_usb_tx_push(const uint8_t *pkt, uint16_t len)
{
    (void)kr_usb_tx_try_push(pkt, len);
}

static uint8_t kr_ble_tx_free_slots(void)
{
    local_irq_disable();
    uint8_t used = (uint8_t)((g_tx_head + KR_TX_Q_SLOTS - g_tx_tail) % KR_TX_Q_SLOTS);
    local_irq_enable();
    return (uint8_t)((KR_TX_Q_SLOTS - 1U) - used);
}

static uint8_t kr_usb_tx_free_slots(void)
{
    local_irq_disable();
    uint8_t used = (uint8_t)((g_usb_tx_head + KR_USB_TX_Q_SLOTS - g_usb_tx_tail) % KR_USB_TX_Q_SLOTS);
    local_irq_enable();
    return (uint8_t)((KR_USB_TX_Q_SLOTS - 1U) - used);
}

static void kr_send_pkt(kr_tx_dst_t dst, const uint8_t *pkt, uint16_t len)
{
    if (dst == KR_DST_USB) {
        kr_usb_tx_push(pkt, len);
        return;
    }
    if ((g_kr.ccc_ff02 & 0x01U) == 0U) {
        return;
    }
    kr_notify_handle(KR_H_FF02_VAL, pkt, len);
}

static void kr_push_event(const uint8_t *pkt, uint16_t len)
{
    if (g_kr.con_handle != 0U && (g_kr.ccc_ff02 & 0x01U) != 0U) {
        kr_notify_handle(KR_H_FF02_VAL, pkt, len);
        stack_run_loop_resume();
    }
    if (g_usb_kr_active) {
        kr_usb_tx_push(pkt, len);
    }
}

static void kr_notify_ff11(const uint8_t *pkt, uint16_t len)
{
    if ((g_kr.ccc_ff11 & 0x01U) == 0U) {
        return;
    }
    kr_notify_handle(KR_H_FF11_VAL, pkt, len);
}

static void kr_discard_macro_rec_queue(void)
{
    cfw_ble_macro_step_t tmp;
    while (cfw_input_pop_ble_macro_step(&tmp)) {
    }
    (void)cfw_input_consume_ble_macro_done();
}

static void kr_defer_push(kr_tx_dst_t dst, const uint8_t *buf, uint16_t len)
{
    uint8_t clen = (len > KR_DEFER_MAX_CMD_LEN) ? (uint8_t)KR_DEFER_MAX_CMD_LEN : (uint8_t)len;
    if (dst == KR_DST_USB) {
        uint8_t next = (uint8_t)((g_usb_defer_head + 1U) % KR_DEFER_Q_SLOTS);
        if (next != g_usb_defer_tail) {
            g_usb_defer_q[g_usb_defer_head].len = clen;
            memcpy(g_usb_defer_q[g_usb_defer_head].data, buf, clen);
            g_usb_defer_head = next;
        }
    } else {
        uint8_t next = (uint8_t)((g_ble_defer_head + 1U) % KR_DEFER_Q_SLOTS);
        if (next != g_ble_defer_tail) {
            g_ble_defer_q[g_ble_defer_head].len = clen;
            memcpy(g_ble_defer_q[g_ble_defer_head].data, buf, clen);
            g_ble_defer_head = next;
        }
    }
}

static uint8_t kr_macro_79_next_byte(kr_paged_stream_t *ps, const cfw_macro_slot_t *snap)
{
    while (ps->m79_m < CFW_MACRO_SLOTS) {
        uint8_t m   = ps->m79_m;
        uint8_t cnt = ps->m79_slot_steps[m];
        if (cnt == 0U) {
            ps->m79_m++;
            ps->m79_stage    = 0U;
            ps->m79_s        = 0U;
            ps->m79_off      = 0U;
            ps->m79_step_len = 0U;
            continue;
        }
        const cfw_macro_slot_t *ms = &snap[m];
        if (ps->m79_stage == 0U) {
            uint8_t hdr[7] = {
                (uint8_t)(m + 1U),
                ms->trigger_method,
                (uint8_t)((ms->cycle_ms >> 24) & 0xFFU),
                (uint8_t)((ms->cycle_ms >> 16) & 0xFFU),
                (uint8_t)((ms->cycle_ms >> 8) & 0xFFU),
                (uint8_t)(ms->cycle_ms & 0xFFU),
                cnt,
            };
            uint8_t b = hdr[ps->m79_off++];
            if (ps->m79_off >= 7U) {
                ps->m79_stage    = 1U;
                ps->m79_s        = 0U;
                ps->m79_off      = 0U;
                ps->m79_step_len = 0U;
            }
            return b;
        }
        if (ps->m79_s >= cnt) {
            ps->m79_m++;
            ps->m79_stage    = 0U;
            ps->m79_s        = 0U;
            ps->m79_off      = 0U;
            ps->m79_step_len = 0U;
            continue;
        }
        if (ps->m79_off == 0U) {
            uint8_t  keys[12];
            uint32_t mask = (ps->m79_s < ms->step_count) ? ms->steps[ps->m79_s].key_mask : 0U;
            uint16_t hold = (ps->m79_s < ms->step_count) ? ms->steps[ps->m79_s].hold_ms : 0U;
            uint16_t gap  = (ps->m79_s < ms->step_count) ? ms->steps[ps->m79_s].gap_ms : 0U;
            uint8_t  kcnt = cfw_macro_mask_to_keys(mask, keys, (uint8_t)sizeof(keys));
            ps->m79_step_buf[0] = ps->m79_s;
            ps->m79_step_buf[1] = (uint8_t)(hold >> 8);
            ps->m79_step_buf[2] = (uint8_t)(hold & 0xFFU);
            ps->m79_step_buf[3] = (uint8_t)(gap >> 8);
            ps->m79_step_buf[4] = (uint8_t)(gap & 0xFFU);
            ps->m79_step_buf[5] = kcnt;
            for (uint8_t k = 0U; k < kcnt; k++) {
                ps->m79_step_buf[6U + k] = keys[k];
            }
            ps->m79_step_len = (uint8_t)(6U + kcnt);
        }
        uint8_t b = ps->m79_step_buf[ps->m79_off++];
        if (ps->m79_off >= ps->m79_step_len) {
            ps->m79_s++;
            ps->m79_off      = 0U;
            ps->m79_step_len = 0U;
        }
        return b;
    }
    return 0U;
}

static uint8_t kr_paged_format_page(kr_paged_stream_t *ps, const cfw_macro_slot_t *m79_snap,
                                    uint8_t page, uint8_t pkt[20])
{
    memset(pkt, 0, 20U);
    if (ps->fmt == 3U) {
        uint16_t off  = (uint16_t)(page - 1U) * 14U;
        uint16_t rem  = (off < ps->plen) ? (uint16_t)(ps->plen - off) : 0U;
        uint8_t  dlen = (rem > 14U) ? 14U : (uint8_t)rem;
        pkt[0] = (uint8_t)(dlen + 6U);
        pkt[1] = ps->cmd;
        pkt[2] = ps->sub;
        pkt[3] = ps->total_pages;
        pkt[4] = page;
        for (uint8_t i = 0U; i < dlen; i++) {
            pkt[5U + i] = kr_macro_79_next_byte(ps, m79_snap);
        }
        pkt[5U + dlen] = ps->trail;
        return pkt[0];
    }
    if (ps->fmt == 0U) {
        uint16_t off  = (uint16_t)(page - 1U) * 14U;
        uint16_t rem  = (off < ps->plen) ? (uint16_t)(ps->plen - off) : 0U;
        uint8_t  dlen = (rem > 14U) ? 14U : (uint8_t)rem;
        pkt[0] = (uint8_t)(dlen + 6U);
        pkt[1] = ps->cmd;
        pkt[2] = ps->sub;
        pkt[3] = ps->total_pages;
        pkt[4] = page;
        if (dlen > 0U) {
            memcpy(&pkt[5], &ps->buf[off], dlen);
        }
        pkt[5U + dlen] = ps->trail;
        return pkt[0];
    }
    if (ps->fmt == 1U) {
        uint16_t off  = (uint16_t)(page - 1U) * 13U;
        uint16_t rem  = (off < ps->plen) ? (uint16_t)(ps->plen - off) : 0U;
        uint8_t  dlen = (rem > 13U) ? 13U : (uint8_t)rem;
        pkt[0] = (uint8_t)(dlen + 7U);
        pkt[1] = ps->cmd;
        pkt[2] = ps->sub;
        pkt[3] = ps->slot;
        pkt[4] = ps->total_pages;
        pkt[5] = page;
        if (dlen > 0U) {
            memcpy(&pkt[6], &ps->buf[off], dlen);
        }
        pkt[6U + dlen] = 0x00U;
        return pkt[0];
    }
    uint16_t off  = (uint16_t)(page - 1U) * 15U;
    uint16_t rem  = (off < ps->plen) ? (uint16_t)(ps->plen - off) : 0U;
    uint8_t  dlen = (rem > 15U) ? 15U : (uint8_t)rem;
    pkt[0] = (uint8_t)(dlen + 5U);
    pkt[1] = ps->cmd;
    pkt[2] = ps->total_pages;
    pkt[3] = page;
    if (dlen > 0U) {
        memcpy(&pkt[4], &ps->buf[off], dlen);
    }
    pkt[4U + dlen] = 0x00U;
    return pkt[0];
}

static void kr_paged_pump_ble_only(void)
{
    if (!g_ble_pg.active) {
        return;
    }
    if (g_kr.con_handle == 0U || (g_kr.ccc_ff02 & 0x01U) == 0U) {
        g_ble_pg.active     = 0U;
        g_ble_pg.staged_len = 0U;
        return;
    }
    while (g_ble_pg.active && g_ble_pg.next_page <= (uint16_t)g_ble_pg.total_pages) {
        if (g_ble_pg.staged_len == 0U) {
            g_ble_pg.staged_len = kr_paged_format_page(&g_ble_pg, g_ble_m79_snap,
                                                       (uint8_t)g_ble_pg.next_page, g_ble_pg.staged_pkt);
        }
        if (!kr_ble_tx_try_push(KR_H_FF02_VAL, g_ble_pg.staged_pkt, g_ble_pg.staged_len)) {
            break;
        }
        g_ble_pg.staged_len = 0U;
        if (g_ble_pg.next_page >= (uint16_t)g_ble_pg.total_pages) {
            g_ble_pg.active = 0U;
        } else {
            g_ble_pg.next_page++;
        }
    }
}

static void kr_paged_pump_ble(void)
{
    kr_paged_pump_ble_only();
    while (!g_kr_shutdown_frozen && !g_ble_pg.active
           && g_ble_defer_tail != g_ble_defer_head && kr_ble_tx_free_slots() >= 2U) {
        kr_defer_cmd_t cmd;
        int has_cmd = 0;
        local_irq_disable();
        if (!g_kr_shutdown_frozen && g_ble_defer_tail != g_ble_defer_head) {
            uint8_t idx      = g_ble_defer_tail;
            cmd              = g_ble_defer_q[idx];
            g_ble_defer_tail = (uint8_t)((idx + 1U) % KR_DEFER_Q_SLOTS);
            has_cmd          = 1;
        }
        local_irq_enable();
        if (!has_cmd) {
            break;
        }
        kr_process_packet_dst(cmd.data, cmd.len, KR_DST_BLE);
        kr_paged_pump_ble_only();
    }
}

static void kr_paged_pump_usb_only(void)
{
    if (!g_usb_pg.active) {
        return;
    }
    if (!g_usb_kr_active) {
        g_usb_pg.active     = 0U;
        g_usb_pg.staged_len = 0U;
        return;
    }
    while (g_usb_pg.active && g_usb_pg.next_page <= (uint16_t)g_usb_pg.total_pages) {
        if (g_usb_pg.staged_len == 0U) {
            g_usb_pg.staged_len = kr_paged_format_page(&g_usb_pg, g_usb_m79_snap,
                                                       (uint8_t)g_usb_pg.next_page, g_usb_pg.staged_pkt);
        }
        if (!kr_usb_tx_try_push(g_usb_pg.staged_pkt, g_usb_pg.staged_len)) {
            break;
        }
        g_usb_pg.staged_len = 0U;
        if (g_usb_pg.next_page >= (uint16_t)g_usb_pg.total_pages) {
            g_usb_pg.active = 0U;
        } else {
            g_usb_pg.next_page++;
        }
    }
}

static void kr_paged_pump_usb(void)
{
    kr_paged_pump_usb_only();
    while (!g_kr_shutdown_frozen && !g_usb_pg.active
           && g_usb_defer_tail != g_usb_defer_head && kr_usb_tx_free_slots() >= 2U) {
        kr_defer_cmd_t cmd;
        int has_cmd = 0;
        local_irq_disable();
        if (!g_kr_shutdown_frozen && g_usb_defer_tail != g_usb_defer_head) {
            uint8_t idx      = g_usb_defer_tail;
            cmd              = g_usb_defer_q[idx];
            g_usb_defer_tail = (uint8_t)((idx + 1U) % KR_DEFER_Q_SLOTS);
            has_cmd          = 1;
        }
        local_irq_enable();
        if (!has_cmd) {
            break;
        }
        kr_process_packet_dst(cmd.data, cmd.len, KR_DST_USB);
        kr_paged_pump_usb_only();
    }
}

static void kr_paged_start(kr_tx_dst_t dst, uint8_t fmt, uint8_t cmd, uint8_t sub, uint8_t slot,
                           const uint8_t *payload, uint16_t plen, uint8_t trail)
{
    if (dst == KR_DST_BLE && (g_kr.ccc_ff02 & 0x01U) == 0U) {
        return;
    }
    kr_paged_stream_t *ps = (dst == KR_DST_USB) ? &g_usb_pg : &g_ble_pg;
    if (plen > KR_PAGED_BUF_CAP) {
        plen = KR_PAGED_BUF_CAP;
    }
    uint16_t chunk = (fmt == 0U) ? 14U : ((fmt == 1U) ? 13U : 15U);
    uint16_t pages = (plen == 0U) ? 1U : (uint16_t)((plen + chunk - 1U) / chunk);
    if (pages > KR_PAGED_MAX_PAGES) {
        pages = KR_PAGED_MAX_PAGES;
        plen  = (uint16_t)(KR_PAGED_MAX_PAGES * chunk);
    }
    if (plen > 0U && payload != NULL && payload != ps->buf) {
        memcpy(ps->buf, payload, plen);
    }
    ps->fmt         = fmt;
    ps->cmd         = cmd;
    ps->sub         = sub;
    ps->slot        = slot;
    ps->trail       = trail;
    ps->total_pages = (uint8_t)pages;
    ps->next_page   = 1U;
    ps->plen        = plen;
    ps->staged_len  = 0U;
    ps->active      = 1U;

    if (dst == KR_DST_USB) {
        kr_paged_pump_usb_only();
    } else {
        kr_paged_pump_ble_only();
    }
}

/* Stream 14B/page `[len][cmd][sub][totalPages][pageIdx][data...][trail]` */
static void kr_send_paged_sub_ex(kr_tx_dst_t dst, uint8_t cmd, uint8_t sub, const uint8_t *payload,
                                 uint16_t plen, uint8_t trail)
{
    kr_paged_start(dst, 0U, cmd, sub, 0U, payload, plen, trail);
}

/* Stream 13B/page `[len][cmd][sub][slot][totalPages][pageIdx][data...][trail]` (`0x6C/11`) */
static void kr_send_paged_slot13(kr_tx_dst_t dst, uint8_t cmd, uint8_t sub, uint8_t slot,
                                 const uint8_t *payload, uint16_t plen)
{
    kr_paged_start(dst, 1U, cmd, sub, slot, payload, plen, 0x00U);
}

/* Stream 15B/page `[len][cmd][totalPages][pageIdx][data...][00]` (`0x50`, `0x34`) */
static void kr_send_paged_nosub15(kr_tx_dst_t dst, uint8_t cmd, const uint8_t *payload, uint16_t plen)
{
    kr_paged_start(dst, 2U, cmd, 0U, 0U, payload, plen, 0x00U);
}

static void kr_send_ack4(kr_tx_dst_t dst, uint8_t cmd, uint8_t status, uint8_t sn)
{
    uint8_t rsp[4] = { 0x04U, cmd, status, sn };
    kr_send_pkt(dst, rsp, 4U);
}

static void kr_send_ack6(kr_tx_dst_t dst, uint8_t cmd, uint8_t sub, uint8_t slot, uint8_t val, uint8_t sn)
{
    uint8_t rsp[6] = { 0x06U, cmd, sub, slot, val, sn };
    kr_send_pkt(dst, rsp, 6U);
}

static void kr_stage_logo_from_cfg(void)
{
    local_irq_disable();
    g_logo_fx_dirty = 1U;
    local_irq_enable();
}

static int find_macro_slot_idx(uint8_t mkey)
{
    if (mkey >= KR_KEY_M1 && mkey <= KR_KEY_M3) {
        return (int)(mkey - KR_KEY_M1);
    }
    return -1;
}

/* Build & stream exact 142-byte `0x77/08` full profile dump (11 chunks on FF02) */
static void kr_send_77_08_dump(kr_tx_dst_t dst, const cfw_cfg_t *cfg)
{
    uint8_t d[142];
    memset(d, 0, sizeof(d));

    /* [0] = 0x3C : 60B Turbo table (20 x [kr_key, mode, rate_hz]) */
    d[0] = 0x3CU;
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        d[1U + i * 3U] = cfg->turbo[i].kr_key;
        d[2U + i * 3U] = cfg->turbo[i].mode;
        d[3U + i * 3U] = cfg->turbo[i].rate_hz;
    }

    /* [61] = 0x10 : 16B Trigger table (Left 8B + Right 8B) */
    d[61] = 0x10U;
    for (uint32_t s = 0U; s < 2U; s++) {
        uint32_t b = 62U + s * 8U;
        d[b + 0U] = cfg->trig[s].start;
        d[b + 1U] = cfg->trig[s].end;
        d[b + 2U] = 2U;
        d[b + 3U] = cfg->trig[s].pt_x[0];
        d[b + 4U] = cfg->trig[s].pt_y[0];
        d[b + 5U] = cfg->trig[s].pt_x[1];
        d[b + 6U] = cfg->trig[s].pt_y[1];
        d[b + 7U] = cfg->trig[s].quick_sw ? cfg->trig[s].quick_sw : 2U;
    }

    /* [78] = 0x24 : 36B Stick table (Left 18B + Right 18B, exact QueryMacroHandleInfoReq layout) */
    d[78] = 0x24U;
    for (uint32_t s = 0U; s < 2U; s++) {
        uint32_t b = 79U + s * 18U;
        d[b + 0U]  = (uint8_t)(cfg->stick[s].dead_comp >> 8);
        d[b + 1U]  = (uint8_t)(cfg->stick[s].dead_comp & 0xFFU);
        d[b + 2U]  = (uint8_t)(cfg->stick[s].dead_back_comp >> 8);
        d[b + 3U]  = (uint8_t)(cfg->stick[s].dead_back_comp & 0xFFU);
        d[b + 4U]  = cfg->stick[s].zero_dz ? 0U : cfg->stick[s].inner_dz;
        d[b + 5U]  = cfg->stick[s].outer_max;
        d[b + 6U]  = cfg->stick[s].x_inv;
        d[b + 7U]  = cfg->stick[s].y_inv;
        d[b + 8U]  = cfg->stick[s].method;
        d[b + 9U]  = cfg->stick[s].method_key;
        d[b + 10U] = cfg->stick[s].trajectory;
        d[b + 11U] = 3U;
        d[b + 12U] = cfg->stick[s].pt_x[0];
        d[b + 13U] = cfg->stick[s].pt_y[0];
        d[b + 14U] = cfg->stick[s].pt_x[1];
        d[b + 15U] = cfg->stick[s].pt_y[1];
        d[b + 16U] = cfg->stick[s].pt_x[2];
        d[b + 17U] = cfg->stick[s].pt_y[2];
    }

    /* [115] = 0x02 : 2B Vibration L/R % */
    d[115] = 0x02U;
    d[116] = cfg->vib_left_pct;
    d[117] = cfg->vib_right_pct;

    /* [118] = 0x17 : 23B Motion config ([119..141], exact QueryMacroHandleInfoReq layout) */
    d[118] = 0x17U;
    d[119] = cfg->motion.sw_6axis ? cfg->motion.sw_6axis : 1U;
    d[120] = cfg->motion.map_sw;
    d[121] = cfg->motion.method;
    d[122] = cfg->motion.key;
    d[123] = cfg->motion.deadzone;
    d[124] = (uint8_t)(cfg->motion.sens >> 8);
    d[125] = (uint8_t)(cfg->motion.sens & 0xFFU);
    d[126] = cfg->motion.map_model ? cfg->motion.map_model : 2U;
    d[127] = cfg->motion.horiz_axis;
    d[128] = cfg->motion.x_rev ? cfg->motion.x_rev : 1U;
    d[129] = cfg->motion.y_rev ? cfg->motion.y_rev : 1U;
    d[130] = cfg->motion.dz_comp;
    d[131] = cfg->motion.pt_x[0];
    d[132] = cfg->motion.pt_y[0];
    d[133] = cfg->motion.pt_x[1];
    d[134] = cfg->motion.pt_y[1];
    d[135] = cfg->motion.pt_x[2];
    d[136] = cfg->motion.pt_y[2];
    d[137] = cfg->motion.sec_sw;
    d[138] = cfg->motion.sec_method;
    d[139] = cfg->motion.sec_key;
    d[140] = (uint8_t)(cfg->motion.sec_sens >> 8);
    d[141] = (uint8_t)(cfg->motion.sec_sens & 0xFFU);

    kr_send_paged_sub_ex(dst, 0x77U, 0x08U, d, 142U, 0x01U);
}

/* Measure exact byte count of one `0x6C/11` slot record */
static uint16_t kr_6c_11_slot_bytes(const cfw_remap_slot_t *rs)
{
    if (rs->grp_cnt == 0U || rs->grp[0].cnt == 0U) {
        return 2U;
    }
    uint8_t  gc   = (rs->grp_cnt <= CFW_REMAP_GROUPS) ? rs->grp_cnt : CFW_REMAP_GROUPS;
    uint16_t need = 2U;
    for (uint8_t g = 0U; g < gc; g++) {
        uint8_t kc = (rs->grp[g].cnt <= CFW_REMAP_MAX_TARGETS)
                   ? rs->grp[g].cnt : CFW_REMAP_MAX_TARGETS;
        need = (uint16_t)(need + 2U + kc);
    }
    return need;
}

/* Measure total `0x6C/11` payload bytes (excluding leading 1B length) with optional candidate override */
static uint16_t kr_6c_11_total_bytes(const cfw_cfg_t *cfg, int override_idx,
                                     const cfw_remap_slot_t *override_rs,
                                     int override_gidx, uint8_t override_gdst)
{
    uint16_t tot = 0U;
    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        const cfw_remap_slot_t *rs = ((int)i == override_idx && override_rs != NULL)
                                   ? override_rs : &cfg->remap[i];
        tot = (uint16_t)(tot + kr_6c_11_slot_bytes(rs));
    }
    static const uint8_t grp_keys[3] = { KR_KEY_DPAD, KR_KEY_LSTICK, KR_KEY_RSTICK };
    for (uint32_t g = 0U; g < 3U; g++) {
        uint8_t gdst = ((int)g == override_gidx) ? override_gdst : cfg->stick_group_map[g];
        if (gdst != 0U && gdst != grp_keys[g]) {
            tot = (uint16_t)(tot + 5U);
        }
    }
    return tot;
}

/* Unified `0x6C/11` 254B budget check shared by `0x6C/10` and `0x3D`.
 * Permits any result <= 254B, OR any non-expanding edit (cand <= cur) so legacy
 * oversized configs stored by older firmware can always be cleared/shrunk. */
static int kr_6c_11_budget_ok(const cfw_cfg_t *cfg, int override_idx,
                              const cfw_remap_slot_t *override_rs,
                              int override_gidx, uint8_t override_gdst)
{
    uint16_t cur  = kr_6c_11_total_bytes(cfg, -1, NULL, -1, 0U);
    uint16_t cand = kr_6c_11_total_bytes(cfg, override_idx, override_rs,
                                         override_gidx, override_gdst);
    return (cand <= 254U || cand <= cur) ? 1 : 0;
}

/* Build & stream `0x6C/11` multi-key remap query (QueryMultiMappingKeyReq layout) */
static void kr_send_6c_11_remap(kr_tx_dst_t dst, uint8_t slot, const cfw_cfg_t *cfg)
{
    uint8_t  buf[256];
    uint16_t pos = 1U; /* buf[0] = total entry bytes that follow (<= 254, never split mid-entry) */

    /* Emit ALL 20 button slots in Stock 0.22 / CHITU2HDDefConfig order (including 1:1 defaults & M3) */
    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        const cfw_remap_slot_t *rs = &cfg->remap[i];
        if (rs->grp_cnt == 0U || rs->grp[0].cnt == 0U) {
            /* Unmapped slot (e.g. default M3): emit [orig, typeNum=0] so App gets empty list[]
             * without a phantom 0x00 (' ') slot when the user subsequently maps a key */
            if ((pos + 2U) > 255U) {
                break;
            }
            buf[pos++] = rs->src_kr;
            buf[pos++] = 0U;
            continue;
        }
        uint8_t  gc    = (rs->grp_cnt <= CFW_REMAP_GROUPS) ? rs->grp_cnt : CFW_REMAP_GROUPS;
        uint16_t need  = 2U;
        for (uint8_t g = 0U; g < gc; g++) {
            uint8_t kc = (rs->grp[g].cnt <= CFW_REMAP_MAX_TARGETS)
                       ? rs->grp[g].cnt : CFW_REMAP_MAX_TARGETS;
            need += (uint16_t)(2U + kc);
        }
        if ((pos + need) > 255U) {
            break;
        }
        buf[pos++] = rs->src_kr;
        buf[pos++] = gc;
        for (uint8_t g = 0U; g < gc; g++) {
            uint8_t kc = (rs->grp[g].cnt <= CFW_REMAP_MAX_TARGETS)
                       ? rs->grp[g].cnt : CFW_REMAP_MAX_TARGETS;
            buf[pos++] = rs->grp[g].type;
            buf[pos++] = kc;
            for (uint8_t k = 0U; k < kc; k++) {
                buf[pos++] = rs->grp[g].codes[k];
            }
        }
    }
    /* Also include D-Pad / LStick / RStick group swap if non-identity */
    static const uint8_t grp_keys[3] = { KR_KEY_DPAD, KR_KEY_LSTICK, KR_KEY_RSTICK };
    for (uint32_t g = 0U; g < 3U && (pos + 5U) <= 255U; g++) {
        uint8_t dst = cfg->stick_group_map[g];
        if (dst != 0U && dst != grp_keys[g]) {
            buf[pos++] = grp_keys[g];
            buf[pos++] = 1U;
            buf[pos++] = 0U;
            buf[pos++] = 1U;
            buf[pos++] = dst;
        }
    }
    buf[0] = (uint8_t)(pos - 1U);
    kr_send_paged_slot13(dst, 0x6CU, 0x11U, slot, buf, pos);
}

/* Build & stream `0x79/01` macro steps query from a per-transport frozen snapshot (up to 255 pages / 3570B) */
static void kr_send_79_01_macro(kr_tx_dst_t dst, const cfw_cfg_t *cfg, uint8_t sn)
{
    if (dst == KR_DST_BLE && (g_kr.ccc_ff02 & 0x01U) == 0U) {
        return;
    }
    cfw_macro_slot_t *snap = (dst == KR_DST_USB) ? g_usb_m79_snap : g_ble_m79_snap;
    local_irq_disable();
    memcpy(snap, cfg->macro, sizeof(g_ble_m79_snap));
    local_irq_enable();

    uint16_t total_len = 0U;
    uint8_t  slot_steps[CFW_MACRO_SLOTS] = { 0U, 0U, 0U };

    for (uint8_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
        const cfw_macro_slot_t *ms = &snap[m];
        uint8_t cnt = (ms->enabled && ms->step_count <= CFW_MACRO_MAX_STEPS)
                    ? ms->step_count : 0U;
        if (cnt == 0U) {
            continue;
        }
        if ((uint32_t)total_len + 7U + 6U > KR_MACRO_79_MAX_BYTES) {
            break;
        }
        uint16_t slot_len = 7U;
        uint8_t  emitted  = 0U;
        for (uint8_t s = 0U; s < cnt; s++) {
            uint8_t  keys[12];
            uint8_t  kcnt = cfw_macro_mask_to_keys(ms->steps[s].key_mask, keys, (uint8_t)sizeof(keys));
            uint16_t slen = (uint16_t)(6U + kcnt);
            if ((uint32_t)total_len + (uint32_t)slot_len + (uint32_t)slen > KR_MACRO_79_MAX_BYTES) {
                break;
            }
            slot_len = (uint16_t)(slot_len + slen);
            emitted++;
        }
        if (emitted > 0U) {
            slot_steps[m] = emitted;
            total_len     = (uint16_t)(total_len + slot_len);
        }
    }

    if (total_len == 0U) {
        uint8_t empty1[1] = { 0x00U };
        kr_send_paged_sub_ex(dst, 0x79U, 0x01U, empty1, 1U, sn);
        return;
    }

    kr_paged_stream_t *ps = (dst == KR_DST_USB) ? &g_usb_pg : &g_ble_pg;
    ps->fmt         = 3U;
    ps->cmd         = 0x79U;
    ps->sub         = 0x01U;
    ps->slot        = 0U;
    ps->trail       = sn;
    ps->plen        = total_len;
    ps->total_pages = (uint8_t)((total_len + 13U) / 14U);
    ps->next_page   = 1U;
    ps->staged_len  = 0U;
    for (uint8_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
        ps->m79_slot_steps[m] = slot_steps[m];
    }
    ps->m79_m        = 0U;
    ps->m79_stage    = 0U;
    ps->m79_s        = 0U;
    ps->m79_off      = 0U;
    ps->m79_step_len = 0U;
    ps->active       = 1U;

    if (dst == KR_DST_USB) {
        kr_paged_pump_usb_only();
    } else {
        kr_paged_pump_ble_only();
    }
}

static uint8_t kr_s16_to_u8(int16_t v)
{
    int32_t u = ((int32_t)v + 32768) >> 8;
    if (u < 0) {
        u = 0;
    } else if (u > 255) {
        u = 255;
    }
    return (uint8_t)u;
}

static uint8_t kr_s16_inv_to_u8(int16_t v)
{
    int32_t u = (32768 - (int32_t)v) >> 8;
    if (u < 0) {
        u = 0;
    } else if (u > 255) {
        u = 255;
    }
    return (uint8_t)u;
}

static int kr_aux_slot_is_unmapped(const cfw_cfg_t *cfg, uint8_t macro_idx, uint8_t kr_key)
{
    if (cfg == NULL) {
        return 1;
    }
    if (macro_idx < CFW_MACRO_SLOTS
        && cfg->macro[macro_idx].enabled
        && cfg->macro[macro_idx].step_count > 0U) {
        return 0;
    }
    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        if (cfg->remap[i].src_kr == kr_key) {
            const cfw_remap_slot_t *rs = &cfg->remap[i];
            if (rs->grp_cnt == 0U || rs->grp[0].cnt == 0U) {
                return 1;
            }
            if (rs->grp_cnt == 1U && rs->grp[0].type == 0U
                && rs->grp[0].cnt == 1U && rs->grp[0].codes[0] == kr_key) {
                return 1;
            }
            return 0;
        }
    }
    return 1;
}

/* Build 17B `0x07` active Key Test packet (`kb_mode == 0x02`) matching Mobapad App 40-bit layout:
 *   pkt[2..5] : LX, LY(up=0x00, center=0x80, down=0xFF), RX, RY(up=0x00, center=0x80, down=0xFF)
 *   pkt[6]    : bit0=A, bit1=B, bit2=X, bit3=Y, bit6=DPAD_LEFT, bit7=DPAD_RIGHT
 *   pkt[7]    : bit0=DPAD_UP, bit1=DPAD_DOWN, bit3=PLUS, bit4=L, bit5=ZL, bit6=L3, bit7=R
 *   pkt[8]    : bit0=ZR, bit1=R3, bit4=MINUS, bit5=CAPTURE, bit6=CFG(T), bit7=HOME
 *   pkt[9]    : bit0=M1(GL), bit1=M2(GR), bit2=M3(M) (emitted only when slot is unmapped)
 *   pkt[10..11]: analog L2/R2 (0x00 or 0xFF) */
void bt_ble_kr_build_07_test_pkt(const gp_state_t *out_st, const gp_state_t *raw_st,
                                 const cfw_cfg_t *cfg, uint8_t pkt[17])
{
    memset(pkt, 0, 17U);
    pkt[0] = 0x11U;
    pkt[1] = 0x07U;
    if (out_st == NULL) {
        pkt[2] = 0x80U;
        pkt[3] = 0x80U;
        pkt[4] = 0x80U;
        pkt[5] = 0x80U;
        return;
    }

    pkt[2] = kr_s16_to_u8(out_st->lx);
    pkt[3] = kr_s16_inv_to_u8(out_st->ly);
    pkt[4] = kr_s16_to_u8(out_st->rx);
    pkt[5] = kr_s16_inv_to_u8(out_st->ry);

    uint32_t b    = out_st->buttons;
    uint32_t rawb = (raw_st != NULL) ? raw_st->buttons : out_st->buttons;
    uint8_t  u    = hw_input_dpad_to_udlr(out_st->dpad);
    uint8_t  m0   = 0U, m1 = 0U, m2 = 0U, m3 = 0U;

    if (b & GP_BTN_A)       m0 |= 0x01U; /* bit 0  -> 160 A */
    if (b & GP_BTN_B)       m0 |= 0x02U; /* bit 1  -> 161 B */
    if (b & GP_BTN_X)       m0 |= 0x04U; /* bit 2  -> 162 X */
    if (b & GP_BTN_Y)       m0 |= 0x08U; /* bit 3  -> 163 Y */
    if (u & 0x04U)          m0 |= 0x40U; /* bit 6  -> 209 LEFT */
    if (u & 0x08U)          m0 |= 0x80U; /* bit 7  -> 210 RIGHT */

    if (u & 0x01U)          m1 |= 0x01U; /* bit 8  -> 211 UP */
    if (u & 0x02U)          m1 |= 0x02U; /* bit 9  -> 212 DOWN */
    if (b & GP_BTN_PLUS)    m1 |= 0x08U; /* bit 11 -> 171 PLUS */
    if (b & GP_BTN_L)       m1 |= 0x10U; /* bit 12 -> 164 L */
    if (b & GP_BTN_ZL)      m1 |= 0x20U; /* bit 13 -> 165 ZL */
    if (b & GP_BTN_LS)      m1 |= 0x40U; /* bit 14 -> 166 L3 */
    if (b & GP_BTN_R)       m1 |= 0x80U; /* bit 15 -> 167 R */

    if (b & GP_BTN_ZR)      m2 |= 0x01U; /* bit 16 -> 168 ZR */
    if (b & GP_BTN_RS)      m2 |= 0x02U; /* bit 17 -> 169 R3 */
    if (b & GP_BTN_MINUS)   m2 |= 0x10U; /* bit 20 -> 170 MINUS */
    if (b & GP_BTN_CAPTURE) m2 |= 0x20U; /* bit 21 -> 172 CAPTURE */
    if (rawb & GP_BTN_CFG)  m2 |= 0x40U; /* bit 22 -> 174 TURBO/CFG */
    if (b & GP_BTN_HOME)    m2 |= 0x80U; /* bit 23 -> 173 HOME */

    if ((rawb & GP_BTN_M1) && kr_aux_slot_is_unmapped(cfg, 0U, KR_KEY_M1)) {
        m3 |= 0x01U; /* bit 24 -> 1 GL (M1) */
    }
    if ((rawb & GP_BTN_M2) && kr_aux_slot_is_unmapped(cfg, 1U, KR_KEY_M2)) {
        m3 |= 0x02U; /* bit 25 -> 2 GR (M2) */
    }
    if ((rawb & GP_BTN_M3) && kr_aux_slot_is_unmapped(cfg, 2U, KR_KEY_M3)) {
        m3 |= 0x04U; /* bit 26 -> 3 M  (M3) */
    }

    pkt[6]  = m0;
    pkt[7]  = m1;
    pkt[8]  = m2;
    pkt[9]  = m3;
    pkt[10] = (b & GP_BTN_ZL) ? 0xFFU : 0x00U;
    pkt[11] = (b & GP_BTN_ZR) ? 0xFFU : 0x00U;
}

static void kr_process_packet_dst_inner(const uint8_t *buf, uint16_t len, kr_tx_dst_t dst)
{
    if (buf == NULL || len < 3U) {
        return;
    }
    uint8_t    cmd = buf[1];
    uint8_t    sn  = buf[len - 1U];
    uint32_t   now = br23_millis();
    cfw_cfg_t *cfg = cfw_cfg_mut();

    g_kr.rx_cmd_cnt++;
    g_kr.last_cmd = cmd;

    uint8_t rsp[20];
    memset(rsp, 0, sizeof(rsp));

    if (cmd == 0x01U && len >= 4U) {
        /* SetKeyBoardModeReq: per-transport mode (0x00/0x04=Normal, 0x02=KeyTest, 0x10=MacroRec) */
        if (dst == KR_DST_USB) {
            g_usb_kb_mode = buf[2];
            memset(g_usb_prev_test_pkt, 0xFF, sizeof(g_usb_prev_test_pkt));
            g_usb_last_test_ms = 0U;
        } else {
            g_kr.kb_mode = buf[2];
            memset(g_ble_prev_test_pkt, 0xFF, sizeof(g_ble_prev_test_pkt));
            g_ble_last_test_ms = 0U;
        }
        kr_send_ack4(dst, 0x01U, 0x00U, sn);
    } else if (cmd == 0x02U) {
        kr_send_ack4(dst, 0x02U, (dst == KR_DST_USB) ? g_usb_kb_mode : g_kr.kb_mode, sn);
    } else if (cmd == 0x05U && len >= 4U && buf[2] == 0x01U) {
        uint8_t  slot    = (len >= 5U) ? buf[3] : 0x03U;
        uint16_t prev_hz = g_kr.poll_rate_hz;
        cfw_cfg_reset_defaults(1);
        bt_ble_kr_sync_from_cfg();
        local_irq_disable();
        kr_discard_macro_rec_queue();
        g_macro_rec_owner = 0U;
        g_cfg_reset_dirty = 1U;
        if (g_kr.poll_rate_hz != prev_hz) {
            g_poll_rate_dirty = 1U;
        }
        local_irq_enable();
        kr_send_ack6(dst, 0x05U, 0x01U, slot, 0x00U, sn);
    } else if (cmd == 0x2EU && len >= 7U) {
        /* SetMacroKeyTriggerReq: [07][2E][j2][j1][mKey][method][SN] */
        int m_idx = find_macro_slot_idx(buf[4]);
        if (m_idx >= 0) {
            if (buf[5] == 0xFFU) {
                cfg->macro[m_idx].enabled = 0U;
            } else {
                cfg->macro[m_idx].trigger_method = (buf[5] <= 2U) ? buf[5] : 1U;
                if (cfg->macro[m_idx].step_count > 0U) {
                    cfg->macro[m_idx].enabled = 1U;
                }
            }
            cfw_cfg_mark_dirty(now);
        }
        kr_send_ack4(dst, 0x2EU, 0x00U, sn);
    } else if (cmd == 0x0DU || cmd == 0x1DU || cmd == 0x2DU
               || cmd == 0x51U || cmd == 0x5EU || cmd == 0x5FU) {
        kr_send_ack4(dst, cmd, 0x00U, sn);
    } else if (cmd == 0x1AU && len >= 4U) {
        rsp[0] = 0x06U; rsp[1] = 0x1BU; rsp[2] = buf[2];
        rsp[3] = 0x00U; rsp[4] = 0x01U; rsp[5] = sn;
        kr_send_pkt(dst, rsp, 6U);
    } else if (cmd == 0x2FU) {
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x2FU, 0x00U, sn);
    } else if (cmd == 0x53U && len >= 5U) {
        /* Pipe B Upgrade Control (`0x53/10` hands-free UBOOT & `0x53/11` Bank-A OTA) */
        uint8_t sub = buf[2];
        if (sub == 0x10U && len >= 6U && buf[3] == 0x01U && buf[4] == 0x01U) {
            kr_send_ack6(dst, 0x53U, 0x10U, 0x01U, 0x00U, sn);
            cfw_ota_request_uboot(now);
        } else if (sub == 0x12U && len >= 6U && buf[3] == 0x01U && buf[4] == 0x01U) {
            kr_send_ack6(dst, 0x53U, 0x12U, 0x01U, 0x00U, sn);
            local_irq_disable();
            g_cdc_req_pending = 1U;
            local_irq_enable();
        } else if (sub == 0x11U && buf[3] == 0x01U && len >= 10U) {
            uint16_t exp_crc = (uint16_t)(((uint16_t)buf[4] << 8) | buf[5]);
            uint32_t tot_len = ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 8) | buf[8];
            uint8_t  rc      = cfw_ota_begin(tot_len, exp_crc);
            kr_send_ack6(dst, 0x53U, 0x11U, 0x01U, rc, sn);
        } else if (sub == 0x11U && buf[3] == 0x02U) {
            uint8_t rc = cfw_ota_finalize();
            kr_send_ack6(dst, 0x53U, 0x11U, 0x02U, rc, sn);
            if (rc == (uint8_t)CFW_OTA_OK) {
                cfw_ota_request_reboot(now);
            }
        } else if (sub == 0x13U) {
            /* QueryCfwCapabilities: [08][53][13][00][status=00][cap_lo][cap_hi][SN] */
            uint16_t caps = KR_CAP_FULL_MACRO_EXPORT | KR_CAP_ATOMIC_2E_REENABLE;
            rsp[0] = 0x08U;
            rsp[1] = 0x53U;
            rsp[2] = 0x13U;
            rsp[3] = buf[3];
            rsp[4] = 0x00U;
            rsp[5] = (uint8_t)(caps & 0xFFU);
            rsp[6] = (uint8_t)((caps >> 8) & 0xFFU);
            rsp[7] = sn;
            kr_send_pkt(dst, rsp, 8U);
        } else {
            kr_send_ack6(dst, 0x53U, sub, buf[3], 0x04U, sn);
        }
    } else if (cmd == 0x84U && len >= 4U) {
        uint8_t sub  = buf[2];
        uint8_t slot = (len >= 5U) ? buf[3] : 0x03U;
        if (sub == 0x01U) {
            /* Report CFW version (`CFW_VERSION_MAJOR.CFW_VERSION_KR_MINOR` BCD) + Pro2-HD project 562115 / HW 0113A0 */
            static const uint8_t info_hdr[17] = {
                0x12U, 0x84U, 0x01U, 0x01U,
                0x56U, 0x21U, 0x15U, 0x03U, 0x05U, 0x00U,
                0x00U, CFW_VERSION_MAJOR, 0x00U, CFW_VERSION_KR_MINOR,
                0x01U, 0x13U, 0xA0U
            };
            memcpy(rsp, info_hdr, 17U);
            rsp[17] = sn;
            kr_send_pkt(dst, rsp, 18U);
        } else if (sub == 0x08U && len >= 6U) {
            uint16_t hz = (len >= 7U)
                        ? (uint16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5])
                        : (uint16_t)((buf[4] == 0U) ? 1000U : 250U);
            if (hz > 0U && hz <= 1000U) {
                uint16_t prev_hz  = g_kr.poll_rate_hz;
                g_kr.poll_rate_hz = hz;
                cfg->poll_rate_hz = hz;
                if (hz != prev_hz) {
                    local_irq_disable();
                    g_poll_rate_dirty = 1U;
                    local_irq_enable();
                }
                cfw_cfg_mark_dirty(now);
            }
            kr_send_ack6(dst, 0x84U, 0x08U, slot, 0x00U, sn);
        } else if (sub == 0x09U) {
            rsp[0] = 0x07U; rsp[1] = 0x84U; rsp[2] = 0x09U; rsp[3] = slot;
            rsp[4] = (uint8_t)(g_kr.poll_rate_hz >> 8);
            rsp[5] = (uint8_t)(g_kr.poll_rate_hz & 0xFFU);
            rsp[6] = sn;
            kr_send_pkt(dst, rsp, 7U);
        } else if (sub == 0x0AU && len >= 6U) {
            /* Mobapad App 2.9.0+ SetChargingDockReq:
             * 0x01 = dock auto-sleep/wake ENABLED; 0x00 or 0x02 = DISABLED. */
            g_kr.dock_wake = (buf[4] == 1U) ? 1U : 0U;
            cfg->dock_wake = g_kr.dock_wake;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x84U, 0x0AU, slot, 0x00U, sn);
        } else if (sub == 0x0BU) {
            /* Exact QueryChargingDockReq response (APK: getParam() == 1 ? 1 : 0) */
            kr_send_ack6(dst, 0x84U, 0x0BU, slot, g_kr.dock_wake ? 0x01U : 0x00U, sn);
        } else {
            kr_send_ack6(dst, 0x84U, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x76U) {
        rsp[0]  = 0x11U;
        rsp[1]  = 0x76U;
        rsp[2]  = g_kr.battery_pct;
        rsp[3]  = 0x01U;
        rsp[4]  = 0x00U;
        for (uint32_t i = 0U; i < 6U; i++) {
            rsp[5U + i] = g_unit_mac_le[5U - i];
        }
        rsp[11] = 0x03U;
        rsp[12] = 0x01U;
        rsp[13] = 0x01U;
        rsp[16] = sn;
        kr_send_pkt(dst, rsp, 17U);
    } else if (cmd == 0x31U) {
        rsp[0] = 0x08U;
        rsp[1] = 0x31U;
        rsp[2] = 0x01U;
        rsp[3] = g_kr.charging ? 0x01U : 0x00U;
        rsp[4] = 0x01U;
        rsp[5] = g_kr.battery_pct;
        rsp[6] = (g_kr.battery_pct <= 15U) ? 0x01U : 0x00U;
        rsp[7] = sn;
        kr_send_pkt(dst, rsp, 8U);
    } else if (cmd == 0x32U && len >= 4U && buf[2] == 0x01U) {
        uint8_t slot = (len >= 5U) ? buf[3] : 0x03U;
        kr_send_ack6(dst, 0x32U, 0x01U, slot, g_kr.sleep_min, sn);
    } else if (cmd == 0x33U && len >= 5U && buf[2] == 0x01U) {
        uint8_t slot = (len >= 6U) ? buf[3] : 0x00U;
        uint8_t mins = (len >= 6U) ? buf[4] : buf[3];
        if (mins > 60U) mins = 60U;
        g_kr.sleep_min    = mins;
        cfg->sleep_min    = mins;
        g_sleep_min_dirty = 1U;
        cfw_cfg_mark_dirty(now);
        kr_send_ack6(dst, 0x33U, 0x01U, slot, 0x00U, sn);
    } else if (cmd == 0x55U) {
        rsp[0] = 0x06U;
        rsp[1] = 0x55U;
        rsp[2] = g_kr.sleep_min;
        rsp[3] = g_kr.dock_wake ? 0x01U : 0x02U;
        rsp[4] = (g_kr.poll_rate_hz >= 1000U) ? 0x00U : 0x01U;
        rsp[5] = sn;
        kr_send_pkt(dst, rsp, 6U);
    } else if (cmd == 0x30U) {
        rsp[0] = 0x06U; rsp[1] = 0x30U; rsp[2] = 0x03U;
        rsp[3] = 0x01U; rsp[4] = 0x02U; rsp[5] = sn;
        kr_send_pkt(dst, rsp, 6U);
    } else if (cmd == 0x34U) {
        /* SetMacroProfileEndReq: commit profile changes & ACK */
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x34U, 0x00U, sn);
    } else if (cmd == 0x09U) {
        /* KeyBoardEditionReq (15B response, BCD version MAJOR.KR_MINOR at [8],[10]) */
        static const uint8_t ed_hdr[14] = {
            0x0FU, 0x09U, 0x56U, 0x21U, 0x15U, 0x03U, 0x05U, 0x00U,
            CFW_VERSION_MAJOR, 0x00U, CFW_VERSION_KR_MINOR, 0x01U, 0x13U, 0xA0U
        };
        memcpy(rsp, ed_hdr, 14U);
        rsp[14] = sn;
        kr_send_pkt(dst, rsp, 15U);
    } else if (cmd == 0x44U) {
        kr_send_ack4(dst, 0x44U, 0x01U, sn);
    } else if (cmd == 0x35U && len >= 4U) {
        /* SetVibrationLevelReq: [05][35][leftPct][rightPct][SN] */
        uint8_t vl = buf[2];
        uint8_t vr = (len >= 5U) ? buf[3] : buf[2];
        if (vl <= 4U && vr <= 4U && len == 4U) {
            vl = (uint8_t)(vl * 25U);
            vr = vl;
        }
        if (vl > 100U) vl = 100U;
        if (vr > 100U) vr = 100U;
        cfg->vib_left_pct  = vl;
        cfg->vib_right_pct = vr;
        cfw_cfg_mark_dirty(now);
        local_irq_disable();
        g_vib_lvl_l     = vl;
        g_vib_lvl_r     = vr;
        g_vib_lvl_dirty = 1U;
        local_irq_enable();
        kr_send_ack4(dst, 0x35U, 0x00U, sn);
    } else if (cmd == 0x4CU && len >= 4U) {
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x4CU, 0x00U, sn);
    } else if (cmd == 0x4BU && len >= 4U) {
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x4BU, 0x00U, sn);
    } else if (cmd == 0x45U && len >= 6U) {
        uint8_t l = buf[2];
        uint8_t r = buf[3];
        uint32_t dur_ms = (uint32_t)buf[4] * 10U;
        if (dur_ms == 0U)    dur_ms = 250U;
        if (dur_ms > 2000U) dur_ms = 2000U;
        local_irq_disable();
        g_vib_test_l      = l;
        g_vib_test_r      = r;
        g_vib_test_dur_ms = dur_ms;
        g_vib_test_dirty  = 1U;
        local_irq_enable();
        kr_send_ack4(dst, 0x45U, 0x00U, sn);
    } else if (cmd == 0x36U) {
        kr_send_ack4(dst, 0x36U, 0x00U, sn);
    } else if (cmd == 0x3DU && len >= 5U) {
        /* SetMacroKeyMappingReq: [05][3D][srcKey][dstKey][SN] */
        uint8_t src_k  = (len >= 6U) ? buf[3] : buf[2];
        uint8_t dst_k  = (len >= 6U) ? buf[4] : buf[3];
        uint8_t status = 0x00U;
        if (src_k == KR_KEY_DPAD || src_k == KR_KEY_LSTICK || src_k == KR_KEY_RSTICK) {
            if (dst_k == KR_KEY_DPAD || dst_k == KR_KEY_LSTICK || dst_k == KR_KEY_RSTICK) {
                uint8_t gidx = (src_k == KR_KEY_DPAD) ? 0U : ((src_k == KR_KEY_LSTICK) ? 1U : 2U);
                if (!kr_6c_11_budget_ok(cfg, -1, NULL, (int)gidx, dst_k)) {
                    status = 0x04U;
                } else {
                    (void)cfw_cfg_set_single_remap(src_k, dst_k);
                    cfw_cfg_mark_dirty(now);
                }
            }
        } else {
            int idx = cfw_cfg_find_remap_idx(src_k);
            if (idx >= 0) {
                cfw_remap_slot_t cand;
                memset(&cand, 0, sizeof(cand));
                cand.src_kr = cfg->remap[idx].src_kr;
                if (dst_k != KR_KEY_NONE) {
                    cand.grp_cnt         = 1U;
                    cand.grp[0].type     = 0U;
                    cand.grp[0].cnt      = 1U;
                    cand.grp[0].codes[0] = dst_k;
                }
                if (!kr_6c_11_budget_ok(cfg, idx, &cand, -1, 0U)) {
                    status = 0x04U;
                } else if (cfw_cfg_set_single_remap(src_k, dst_k) == 0) {
                    int m_idx = find_macro_slot_idx(src_k);
                    if (m_idx >= 0 && dst_k != KR_KEY_NONE && dst_k != src_k) {
                        cfg->macro[m_idx].enabled = 0U;
                    }
                    cfw_cfg_mark_dirty(now);
                }
            }
        }
        kr_send_ack4(dst, 0x3DU, status, sn);
    } else if (cmd == 0x50U) {
        uint8_t  triples[1 + CFW_REMAP_SLOTS * 3U];
        uint16_t pos = 1U;
        for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
            uint8_t s = cfg->remap[i].src_kr;
            uint8_t d = cfw_cfg_get_single_remap(s);
            if (d != s) {
                triples[pos++] = 0U;
                triples[pos++] = s;
                triples[pos++] = d;
            }
        }
        triples[0] = (uint8_t)(pos - 1U);
        kr_send_paged_nosub15(dst, 0x50U, triples, pos);
    } else if (cmd == 0x6CU && len >= 5U && buf[2] == 0x10U) {
        /* SetMultiKeyMappingReq: [len][6C][10][slot][origKey][typeNum][type][keyNum][codes...][SN] */
        uint8_t slot    = buf[3];
        uint8_t src_k   = buf[4];
        uint8_t grp_cnt = (len >= 7U) ? buf[5] : 0U;
        uint8_t status  = 0x00U;
        if (src_k == KR_KEY_DPAD || src_k == KR_KEY_LSTICK || src_k == KR_KEY_RSTICK) {
            uint8_t gidx    = (src_k == KR_KEY_DPAD) ? 0U : ((src_k == KR_KEY_LSTICK) ? 1U : 2U);
            uint8_t grp_dst = (len >= 10U && grp_cnt >= 1U && buf[8] != 0U) ? buf[8] : src_k;
            if (grp_cnt >= 1U && len >= 9U && buf[6] != 0x00U) {
                status = 0x02U;
            } else if (!kr_6c_11_budget_ok(cfg, -1, NULL, (int)gidx, grp_dst)) {
                status = 0x04U;
            } else {
                (void)cfw_cfg_set_single_remap(src_k, grp_dst);
                cfw_cfg_mark_dirty(now);
            }
        } else {
            int idx = cfw_cfg_find_remap_idx(src_k);
            if (idx >= 0) {
                cfw_remap_slot_t cand;
                memset(&cand, 0, sizeof(cand));
                cand.src_kr    = cfg->remap[idx].src_kr;
                uint16_t off   = 6U;
                uint8_t  out_g = 0U;
                int      bad_type = 0;
                for (uint8_t g = 0U; g < grp_cnt && (off + 1U) < (len - 1U); g++) {
                    uint8_t gtype = buf[off];
                    uint8_t kcnt  = buf[off + 1U];
                    off += 2U;
                    if (gtype != 0x00U && kcnt > 0U) {
                        bad_type = 1;
                    }
                    uint8_t stored = 0U;
                    for (uint8_t k = 0U; k < kcnt && off < (len - 1U); k++, off++) {
                        if (buf[off] != KR_KEY_NONE) {
                            if (gtype != 0x00U) {
                                bad_type = 1;
                            } else if (out_g < CFW_REMAP_GROUPS && stored < CFW_REMAP_MAX_TARGETS) {
                                cand.grp[out_g].codes[stored++] = buf[off];
                            }
                        }
                    }
                    if (stored > 0U && out_g < CFW_REMAP_GROUPS) {
                        cand.grp[out_g].type = gtype;
                        cand.grp[out_g].cnt  = stored;
                        out_g++;
                    }
                }
                cand.grp_cnt = out_g;
                /* Reject unsupported mouse/keyboard mapping groups (only gamepad type 0x00 has HID output)
                 * and enforce the 1-byte `0x6C/11` wire length ceiling (<= 254B) at write time. */
                if (bad_type) {
                    status = 0x02U;
                } else if (!kr_6c_11_budget_ok(cfg, idx, &cand, -1, 0U)) {
                    status = 0x04U;
                } else {
                    cfg->remap[idx] = cand;
                    int m_idx = find_macro_slot_idx(src_k);
                    if (m_idx >= 0 && out_g > 0U) {
                        cfg->macro[m_idx].enabled = 0U;
                    }
                    cfw_cfg_mark_dirty(now);
                }
            }
        }
        kr_send_ack6(dst, 0x6CU, 0x10U, slot, status, sn);
    } else if (cmd == 0x6CU && len >= 4U && buf[2] == 0x11U) {
        uint8_t slot = (len >= 5U) ? buf[3] : 0x03U;
        kr_send_6c_11_remap(dst, slot, cfg);
    } else if (cmd == 0x6CU && len >= 5U && buf[2] == 0x12U) {
        /* QueryMultiMappingByKeyReq: [06][6C][12][slot][origKey][SN] */
        uint8_t slot  = buf[3];
        uint8_t src_k = (len >= 6U) ? buf[4] : KR_KEY_M1;
        uint8_t pos   = 4U;
        rsp[1] = 0x6CU;
        rsp[2] = 0x12U;
        rsp[3] = slot;
        rsp[pos++] = src_k;
        if (src_k == KR_KEY_DPAD || src_k == KR_KEY_LSTICK || src_k == KR_KEY_RSTICK) {
            uint8_t gidx = (src_k == KR_KEY_DPAD) ? 0U : ((src_k == KR_KEY_LSTICK) ? 1U : 2U);
            uint8_t dst  = cfg->stick_group_map[gidx] ? cfg->stick_group_map[gidx] : src_k;
            rsp[pos++] = 1U;
            rsp[pos++] = 0U;
            rsp[pos++] = 1U;
            rsp[pos++] = dst;
        } else {
            int idx = cfw_cfg_find_remap_idx(src_k);
            if (idx >= 0 && cfg->remap[idx].grp_cnt > 0U && cfg->remap[idx].grp[0].cnt > 0U) {
                const cfw_remap_slot_t *rs = &cfg->remap[idx];
                uint8_t max_g   = (rs->grp_cnt <= CFW_REMAP_GROUPS) ? rs->grp_cnt : CFW_REMAP_GROUPS;
                uint8_t gc_pos  = pos++;
                uint8_t emitted = 0U;
                for (uint8_t g = 0U; g < max_g; g++) {
                    uint8_t kc = (rs->grp[g].cnt <= CFW_REMAP_MAX_TARGETS)
                               ? rs->grp[g].cnt : CFW_REMAP_MAX_TARGETS;
                    if (kc == 0U || ((uint16_t)pos + 2U + (uint16_t)kc + 1U) > sizeof(rsp)) {
                        break;
                    }
                    rsp[pos++] = rs->grp[g].type;
                    rsp[pos++] = kc;
                    for (uint8_t k = 0U; k < kc; k++) {
                        rsp[pos++] = rs->grp[g].codes[k];
                    }
                    emitted++;
                }
                rsp[gc_pos] = emitted;
            } else {
                /* Unmapped slot (e.g. default M3): typeNum=0 -> empty list[] */
                rsp[pos++] = 0U;
            }
        }
        rsp[pos++] = sn;
        rsp[0]     = pos;
        kr_send_pkt(dst, rsp, pos);
    } else if (cmd == 0x37U && len >= 6U) {
        /* SetMacroBurstRateReq: [06][37][keyCode][burstMode 0=semi,1=auto,2=off][rateHz][SN] */
        int idx = cfw_cfg_find_turbo_idx(buf[2]);
        if (idx >= 0) {
            cfg->turbo[idx].mode    = (buf[3] <= 2U) ? buf[3] : 2U;
            cfg->turbo[idx].rate_hz = (buf[4] >= 1U && buf[4] <= 20U) ? buf[4] : 8U;
            cfw_cfg_mark_dirty(now);
        }
        kr_send_ack4(dst, 0x37U, 0x00U, sn);
    } else if (cmd == 0x38U) {
        kr_send_ack4(dst, 0x38U, 0x00U, sn);
    } else if (cmd == 0x3AU && len >= 6U) {
        /* SetMacroSubKeysReq (exact APK layout):
         * [len][3A][mKey 1..3][method 0..2][stepIdx][holdBE16][gapBE16][keys...][SN] */
        int m_idx = find_macro_slot_idx(buf[2]);
        if (m_idx < 0 && buf[2] == 0U) {
            /* Legacy fallback if caller passes 0-based slot in buf[2] + mKey in buf[3] */
            m_idx = find_macro_slot_idx(buf[3]);
        }
        if (m_idx >= 0) {
            cfw_macro_slot_t *ms = &cfg->macro[m_idx];
            if (len < 10U) {
                ms->step_count = 0U;
                ms->enabled    = 0U;
                memset(ms->steps, 0, sizeof(ms->steps));
            } else {
                uint8_t method = buf[3];
                uint8_t s_idx  = buf[4];
                if (method <= 2U) {
                    ms->trigger_method = method;
                }
                if (s_idx == 0U) {
                    memset(ms->steps, 0, sizeof(ms->steps));
                    ms->step_count = 0U;
                }
                if (s_idx < CFW_MACRO_MAX_STEPS) {
                    uint16_t hold = (uint16_t)(((uint16_t)buf[5] << 8) | (uint16_t)buf[6]);
                    uint16_t gap  = (uint16_t)(((uint16_t)buf[7] << 8) | (uint16_t)buf[8]);
                    uint8_t  kcnt = (len > 10U) ? (uint8_t)(len - 10U) : 0U;
                    uint32_t mask = cfw_macro_keys_to_mask(&buf[9], kcnt);
                    if (kcnt == 0U && hold == 0U && gap == 0U && s_idx == 0U) {
                        ms->step_count = 0U;
                        ms->enabled    = 0U;
                    } else {
                        ms->steps[s_idx].hold_ms  = hold;
                        ms->steps[s_idx].gap_ms   = gap;
                        ms->steps[s_idx].key_mask = mask;
                        if ((uint8_t)(s_idx + 1U) > ms->step_count) {
                            ms->step_count = (uint8_t)(s_idx + 1U);
                        }
                        ms->enabled = 1U;
                    }
                }
            }
            cfw_cfg_mark_dirty(now);
        }
        kr_send_ack4(dst, 0x3AU, 0x00U, sn);
    } else if (cmd == 0x3BU) {
        kr_send_ack4(dst, 0x3BU, 0x00U, sn);
    } else if (cmd == 0x3CU) {
        kr_send_ack4(dst, 0x3CU, 0x00U, sn);
    } else if (cmd == 0x46U) {
        uint8_t my_owner = (dst == KR_DST_USB) ? 2U : 1U;
        cfw_input_status_t ist;
        cfw_input_get_status(&ist);
        if (ist.macro_recording != (uint8_t)CFW_MACRO_REC_BLE) {
            g_macro_rec_owner = 0U;
        }
        if (g_macro_rec_owner != 0U && g_macro_rec_owner != my_owner) {
            kr_send_ack4(dst, 0x46U, 0x01U, sn);
        } else {
            local_irq_disable();
            kr_discard_macro_rec_queue();
            g_macro_rec_owner = my_owner;
            cfw_input_ble_macro_start(now);
            local_irq_enable();
            kr_send_ack4(dst, 0x46U, 0x00U, sn);
        }
    } else if (cmd == 0x47U) {
        uint8_t my_owner = (dst == KR_DST_USB) ? 2U : 1U;
        cfw_input_status_t ist;
        cfw_input_get_status(&ist);
        if (ist.macro_recording != (uint8_t)CFW_MACRO_REC_BLE) {
            g_macro_rec_owner = 0U;
        }
        if (g_macro_rec_owner != 0U && g_macro_rec_owner != my_owner) {
            kr_send_ack4(dst, 0x47U, 0x01U, sn);
        } else {
            cfw_input_ble_macro_stop(now);
            kr_send_ack4(dst, 0x47U, 0x00U, sn);
        }
    } else if (cmd == 0x4DU) {
        /* QueryMacroKeyNumRep */
        rsp[0] = 0x07U; rsp[1] = 0x4DU; rsp[2] = 0x01U;
        rsp[3] = KR_KEY_M1; rsp[4] = KR_KEY_M2; rsp[5] = KR_KEY_M3; rsp[6] = sn;
        kr_send_pkt(dst, rsp, 7U);
    } else if (cmd == 0x79U && len >= 4U && buf[2] == 0x01U) {
        kr_send_79_01_macro(dst, cfg, sn);
    } else if (cmd == 0x80U && len >= 4U && buf[2] == 0x01U) {
        /* SetMacroCycleTimeReq: [0A][80][01][slot][mKey(1..3) or mIdx(0..2)][ms3][ms2][ms1][ms0][SN] */
        if (len >= 10U) {
            int m_idx = find_macro_slot_idx(buf[4]);
            if (m_idx < 0 && buf[4] < CFW_MACRO_SLOTS) {
                m_idx = (int)buf[4];
            }
            if (m_idx >= 0) {
                cfg->macro[m_idx].cycle_ms = ((uint32_t)buf[5] << 24) | ((uint32_t)buf[6] << 16)
                                           | ((uint32_t)buf[7] << 8)  | (uint32_t)buf[8];
                cfw_cfg_mark_dirty(now);
            }
        }
        rsp[0] = 0x05U; rsp[1] = 0x80U; rsp[2] = 0x01U; rsp[3] = 0x00U; rsp[4] = sn;
        kr_send_pkt(dst, rsp, 5U);
    } else if (cmd == 0x3EU && len >= 11U) {
        uint8_t dz0 = (buf[2] > 50U) ? 50U : buf[2];
        uint8_t dz1 = (buf[6] > 50U) ? 50U : buf[6];
        cfg->stick[0].outer_max = (buf[3] < 50U) ? 50U : ((buf[3] > 100U) ? 100U : buf[3]);
        cfg->stick[0].x_inv     = buf[4] ? 1U : 0U;
        cfg->stick[0].y_inv     = buf[5] ? 1U : 0U;
        if (dz0 == 0U) {
            cfg->stick[0].zero_dz = 1U;
        } else {
            cfg->stick[0].inner_dz = dz0;
            cfg->stick[0].zero_dz  = 0U;
        }
        cfg->stick[1].outer_max = (buf[7] < 50U) ? 50U : ((buf[7] > 100U) ? 100U : buf[7]);
        cfg->stick[1].x_inv     = buf[8] ? 1U : 0U;
        cfg->stick[1].y_inv     = buf[9] ? 1U : 0U;
        if (dz1 == 0U) {
            cfg->stick[1].zero_dz = 1U;
        } else {
            cfg->stick[1].inner_dz = dz1;
            cfg->stick[1].zero_dz  = 0U;
        }
        cfw_cfg_mark_dirty(now);
        local_irq_disable();
        g_stick_cfg_dirty = 1U;
        local_irq_enable();
        kr_send_ack4(dst, 0x3EU, 0x00U, sn);
    } else if (cmd == 0x3FU && len >= 5U) {
        uint8_t sub  = buf[2];
        uint8_t slot = buf[3];
        if ((sub == 0x0DU || sub == 0x0EU) && len >= 12U) {
            uint32_t s = (sub == 0x0DU) ? 0U : 1U;
            cfg->stick[s].pt_cnt  = 3U;
            cfg->stick[s].pt_x[0] = (buf[5]  > 100U) ? 100U : buf[5];
            cfg->stick[s].pt_y[0] = (buf[6]  > 100U) ? 100U : buf[6];
            cfg->stick[s].pt_x[1] = (buf[7]  > 100U) ? 100U : buf[7];
            cfg->stick[s].pt_y[1] = (buf[8]  > 100U) ? 100U : buf[8];
            cfg->stick[s].pt_x[2] = (buf[9]  > 100U) ? 100U : buf[9];
            cfg->stick[s].pt_y[2] = (buf[10] > 100U) ? 100U : buf[10];
            cfw_cfg_mark_dirty(now);
            /* SetMacroRockerPointReq checks bArr[3] == 0 */
            rsp[0] = 0x05U; rsp[1] = 0x3FU; rsp[2] = sub; rsp[3] = 0x00U; rsp[4] = sn;
            kr_send_pkt(dst, rsp, 5U);
        } else if (sub == 0x12U && len >= 9U) {
            cfg->stick[0].dead_comp = (uint16_t)(((uint16_t)buf[4] << 8) | buf[5]);
            cfg->stick[1].dead_comp = (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]);
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x3FU, 0x12U, slot, 0x00U, sn);
        } else if (sub == 0x13U && len >= 9U) {
            cfg->stick[0].dead_back_comp = (uint16_t)(((uint16_t)buf[4] << 8) | buf[5]);
            cfg->stick[1].dead_back_comp = (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]);
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x3FU, 0x13U, slot, 0x00U, sn);
        } else if (sub == 0x14U && len >= 9U) {
            cfg->stick[0].method     = buf[4];
            cfg->stick[0].method_key = buf[5];
            cfg->stick[1].method     = buf[6];
            cfg->stick[1].method_key = buf[7];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x3FU, 0x14U, slot, 0x00U, sn);
        } else if (sub == 0x15U && len >= 7U) {
            cfg->stick[0].trajectory = buf[4] ? 1U : 0U;
            cfg->stick[1].trajectory = buf[5] ? 1U : 0U;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x3FU, 0x15U, slot, 0x00U, sn);
        } else if (sub == 0x1DU && len >= 7U) {
            /* SetJoystickContraryDeadZoneReq (0x3F/0x1D): [07][3F][1D][side 0=L/1=R][min][max][SN] */
            uint32_t side  = (buf[3] == 1U) ? 1U : 0U;
            uint8_t  in_dz = (buf[4] > 50U) ? 50U : buf[4];
            cfg->stick[side].outer_max = (buf[5] < 50U) ? 50U : ((buf[5] > 100U) ? 100U : buf[5]);
            if (in_dz == 0U) {
                cfg->stick[side].zero_dz = 1U;
            } else {
                cfg->stick[side].inner_dz = in_dz;
                cfg->stick[side].zero_dz  = 0U;
            }
            cfw_cfg_mark_dirty(now);
            local_irq_disable();
            g_stick_cfg_dirty = 1U;
            local_irq_enable();
            kr_send_ack6(dst, 0x3FU, 0x1DU, slot, 0x00U, sn);
        } else if (sub == 0x1EU) {
            /* QueryJoystickContraryDeadZoneReq (0x3F/0x1E): report effective inner deadzone */
            rsp[0] = 0x09U; rsp[1] = 0x3FU; rsp[2] = 0x1EU; rsp[3] = slot;
            rsp[4] = cfg->stick[0].zero_dz ? 0U : cfg->stick[0].inner_dz;
            rsp[5] = cfg->stick[0].outer_max;
            rsp[6] = cfg->stick[1].zero_dz ? 0U : cfg->stick[1].inner_dz;
            rsp[7] = cfg->stick[1].outer_max;
            rsp[8] = sn;
            kr_send_pkt(dst, rsp, 9U);
        } else {
            kr_send_ack6(dst, 0x3FU, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x39U && len >= 7U) {
        cfg->trig[0].start = (buf[2] < 100U) ? buf[2] : 0U;
        cfg->trig[0].end   = (buf[3] <= 100U && buf[3] > cfg->trig[0].start) ? buf[3] : 100U;
        cfg->trig[1].start = (buf[4] < 100U) ? buf[4] : 0U;
        cfg->trig[1].end   = (buf[5] <= 100U && buf[5] > cfg->trig[1].start) ? buf[5] : 100U;
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x39U, 0x00U, sn);
    } else if (cmd == 0x85U && len >= 5U) {
        uint8_t sub  = buf[2];
        uint8_t slot = buf[3];
        if ((sub == 0x03U || sub == 0x04U) && len >= 10U) {
            uint32_t s = (sub == 0x03U) ? 0U : 1U;
            cfg->trig[s].pt_cnt  = 2U;
            cfg->trig[s].pt_x[0] = (buf[5] > 100U) ? 100U : buf[5];
            cfg->trig[s].pt_y[0] = (buf[6] > 100U) ? 100U : buf[6];
            cfg->trig[s].pt_x[1] = (buf[7] > 100U) ? 100U : buf[7];
            cfg->trig[s].pt_y[1] = (buf[8] > 100U) ? 100U : buf[8];
            cfw_cfg_mark_dirty(now);
            /* SetMacroTriggerPointReq checks bArr[3] == 0 */
            rsp[0] = 0x05U; rsp[1] = 0x85U; rsp[2] = sub; rsp[3] = 0x00U; rsp[4] = sn;
            kr_send_pkt(dst, rsp, 5U);
        } else if ((sub == 0x05U || sub == 0x04U) && len >= 7U) {
            /* SetTriggerTripReq: 7B [07][85][05|04][slot][start][end][SN] or 8B [08][85][04][slot][side][start][end][SN]
             * APK SetTriggerTripReq checks (bArr[4] & 0xFF) == 0 ? 1 : 0 -> val=0x01 signals OK */
            if (sub == 0x04U && len >= 8U) {
                uint8_t side = (buf[4] == 1U) ? 1U : 0U;
                cfg->trig[side].start = (buf[5] < 100U) ? buf[5] : 0U;
                cfg->trig[side].end   = (buf[6] <= 100U && buf[6] > cfg->trig[side].start) ? buf[6] : 100U;
            } else {
                uint8_t st_v  = (buf[4] < 100U) ? buf[4] : 0U;
                uint8_t end_v = (buf[5] <= 100U && buf[5] > st_v) ? buf[5] : 100U;
                cfg->trig[0].start = st_v;
                cfg->trig[0].end   = end_v;
                cfg->trig[1].start = st_v;
                cfg->trig[1].end   = end_v;
            }
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x85U, sub, slot, 0x01U, sn);
        } else if (sub == 0x08U && len >= 7U) {
            cfg->trig[0].quick_sw = (buf[4] == 1U) ? 1U : 2U;
            cfg->trig[1].quick_sw = (buf[5] == 1U) ? 1U : 2U;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x85U, 0x08U, slot, 0x00U, sn);
        } else {
            kr_send_ack6(dst, 0x85U, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x67U && len >= 4U) {
        /* Trigger Test / Linked Vibration (sub=0x0B..0x0E) */
        uint8_t sub  = buf[2];
        uint8_t slot = (len >= 5U) ? buf[3] : 0x03U;
        if (sub == 0x0BU && len >= 6U) {
            cfg->trig_test_vib = buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x67U, 0x0BU, slot, 0x00U, sn);
        } else if (sub == 0x0CU) {
            kr_send_ack6(dst, 0x67U, 0x0CU, slot, cfg->trig_test_vib, sn);
        } else if (sub == 0x0DU && len >= 6U) {
            cfg->trig_vib = buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x67U, 0x0DU, slot, 0x00U, sn);
        } else if (sub == 0x0EU) {
            kr_send_ack6(dst, 0x67U, 0x0EU, slot, cfg->trig_vib, sn);
        } else {
            kr_send_ack6(dst, 0x67U, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x5BU && len >= 11U) {
        /* SetKinectConfigReq: [0B][5B][sw6][mapSw][method][key][dz][sensHI][sensLO][model][SN] */
        uint8_t base = (len >= 12U) ? 3U : 2U;
        cfg->motion.sw_6axis  = (buf[base + 0U] == 1U) ? 1U : 2U;
        cfg->motion.map_sw    = buf[base + 1U];
        cfg->motion.method    = buf[base + 2U];
        cfg->motion.key       = buf[base + 3U];
        cfg->motion.deadzone  = (buf[base + 4U] > 100U) ? 100U : buf[base + 4U];
        cfg->motion.sens      = (uint16_t)(((uint16_t)buf[base + 5U] << 8) | buf[base + 6U]);
        cfg->motion.map_model = (buf[base + 7U] == 1U) ? 1U : 2U;
        cfw_cfg_mark_dirty(now);
        kr_send_ack4(dst, 0x5BU, 0x00U, sn);
    } else if (cmd == 0x6AU && len >= 5U) {
        /* Motion sub-protocol (sub=9..42) */
        uint8_t sub  = buf[2];
        uint8_t slot = buf[3];
        if (sub == 0x09U && len >= 6U) {
            cfg->motion.map_type = buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x09U, slot, 0x00U, sn);
        } else if (sub == 0x0AU) {
            uint8_t mt = cfg->motion.map_type ? cfg->motion.map_type : 1U;
            kr_send_ack6(dst, 0x6AU, 0x0AU, slot, mt, sn);
        } else if (sub == 0x0FU && len >= 7U) {
            cfg->motion.x_rev = (buf[4] == 2U) ? 2U : 1U;
            cfg->motion.y_rev = (buf[5] == 2U) ? 2U : 1U;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x0FU, slot, 0x00U, sn);
        } else if (sub == 0x13U && len >= 6U) {
            cfg->motion.dz_comp = (buf[4] > 100U) ? 100U : buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x13U, slot, 0x00U, sn);
        } else if (sub == 0x1AU && len >= 6U) {
            cfg->motion.horiz_axis = buf[4] ? 1U : 0U;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x1AU, slot, 0x00U, sn);
        } else if (sub == 0x1BU) {
            kr_send_ack6(dst, 0x6AU, 0x1BU, slot, cfg->motion.horiz_axis, sn);
        } else if (sub == 0x1CU && len >= 11U) {
            uint8_t pbase = (len >= 12U) ? 5U : 4U;
            cfg->motion.pt_x[0] = buf[pbase + 0U]; cfg->motion.pt_y[0] = buf[pbase + 1U];
            cfg->motion.pt_x[1] = buf[pbase + 2U]; cfg->motion.pt_y[1] = buf[pbase + 3U];
            cfg->motion.pt_x[2] = buf[pbase + 4U]; cfg->motion.pt_y[2] = buf[pbase + 5U];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x1CU, slot, 0x00U, sn);
        } else if (sub == 0x1EU && len >= 10U) {
            cfg->motion.sec_sw     = buf[4];
            cfg->motion.sec_method = buf[5];
            cfg->motion.sec_key    = buf[6];
            cfg->motion.sec_sens   = (uint16_t)(((uint16_t)buf[7] << 8) | buf[8]);
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x1EU, slot, 0x00U, sn);
        } else if (sub == 0x1FU) {
            rsp[0] = 0x0AU; rsp[1] = 0x6AU; rsp[2] = 0x1FU; rsp[3] = slot;
            rsp[4] = cfg->motion.sec_sw;
            rsp[5] = cfg->motion.sec_method;
            rsp[6] = cfg->motion.sec_key;
            rsp[7] = (uint8_t)(cfg->motion.sec_sens >> 8);
            rsp[8] = (uint8_t)(cfg->motion.sec_sens & 0xFFU);
            rsp[9] = sn;
            kr_send_pkt(dst, rsp, 10U);
        } else if (sub == 0x22U && len >= 6U) {
            uint8_t ratio = (buf[4] > 100U) ? 100U : buf[4];
            cfg->motion.x_prop = ratio;
            cfg->motion.y_prop = (uint8_t)(100U - ratio);
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x22U, slot, 0x00U, sn);
        } else if (sub == 0x23U) {
            uint8_t ratio = (cfg->motion.x_prop == 0U && cfg->motion.y_prop == 0U)
                          ? 50U : cfg->motion.x_prop;
            kr_send_ack6(dst, 0x6AU, 0x23U, slot, ratio, sn);
        } else if (sub == 0x24U && len >= 6U) {
            cfg->motion.outer_dz = (buf[4] > 100U) ? 100U : buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x24U, slot, 0x00U, sn);
        } else if (sub == 0x25U) {
            uint8_t odz = cfg->motion.outer_dz ? cfg->motion.outer_dz : 100U;
            kr_send_ack6(dst, 0x6AU, 0x25U, slot, odz, sn);
        } else if (sub == 0x29U && len >= 6U) {
            /* SetSomatosensoryAxialExchangeReq (0x6A/0x29) */
            cfg->motion_axial_exchange = buf[4] ? 1U : 0U;
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x6AU, 0x29U, slot, 0x00U, sn);
        } else if (sub == 0x2AU) {
            /* QuerySomatosensoryAxialExchangeReq (0x6A/0x2A) */
            kr_send_ack6(dst, 0x6AU, 0x2AU, slot, cfg->motion_axial_exchange, sn);
        } else {
            kr_send_ack6(dst, 0x6AU, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x70U && len >= 4U) {
        /* Aisle/Channel LED Brightness (0x70/0A Set, 0x70/0B Query) */
        uint8_t sub  = buf[2];
        uint8_t slot = (len >= 5U) ? buf[3] : 0x00U;
        if (sub == 0x0AU && len >= 6U) {
            cfg->aisle_light_bright = (buf[4] > 100U) ? 100U : buf[4];
            cfw_cfg_mark_dirty(now);
            kr_send_ack6(dst, 0x70U, 0x0AU, slot, 0x00U, sn);
        } else if (sub == 0x0BU) {
            kr_send_ack6(dst, 0x70U, 0x0BU, slot, cfg->aisle_light_bright, sn);
        } else {
            kr_send_ack6(dst, 0x70U, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x77U && len >= 4U) {
        uint8_t sub  = buf[2];
        uint8_t slot = (len >= 5U) ? buf[3] : 0x01U;
        if (sub == 0x03U) {
            kr_send_ack6(dst, 0x77U, 0x03U, slot, 0x01U, sn);
        } else if (sub == 0x08U) {
            kr_send_77_08_dump(dst, cfg);
        } else {
            kr_send_ack6(dst, 0x77U, sub, slot, 0x00U, sn);
        }
    } else if (cmd == 0x41U && len >= 4U) {
        if (len == 4U) {
            uint8_t st = buf[2];
            g_stick_cal_sub = 0U;
            local_irq_disable();
            g_cal_cmd_pending = (st == 0x02U) ? (uint8_t)KR_CAL_STICK_FINISH
                                              : (uint8_t)KR_CAL_STICK_START;
            local_irq_enable();
            kr_send_ack4(dst, 0x41U, 0x00U, sn);
        } else {
            uint8_t sub_id = buf[2];
            rsp[0] = 0x06U; rsp[1] = 0x41U; rsp[2] = sub_id;
            rsp[3] = buf[3]; rsp[4] = 0x01U; rsp[5] = sn;
            kr_send_pkt(dst, rsp, 6U);
            if (sub_id == 0x02U) {
                g_stick_cal_sub = 2U;
                local_irq_disable();
                g_cal_cmd_pending = (uint8_t)KR_CAL_STICK_START;
                local_irq_enable();
            } else if (sub_id == 0x03U) {
                /* Microswitch triggers require no analog travel sweep -> immediate OK push */
                uint8_t trig_ok[7] = { 0x07U, 0x57U, 0x03U, 0x00U, 0x01U, 0x00U, 0x00U };
                kr_send_pkt(dst, trig_ok, 7U);
            } else {
                g_imu_cal_sub = 1U;
                local_irq_disable();
                g_cal_cmd_pending = (uint8_t)KR_CAL_IMU_START;
                local_irq_enable();
            }
        }
    } else if (cmd == 0x42U && len >= 4U) {
        if (len == 4U) {
            uint8_t st = buf[2];
            g_imu_cal_sub = 0U;
            local_irq_disable();
            g_cal_cmd_pending = (st == 0x01U) ? (uint8_t)KR_CAL_IMU_START
                                              : (uint8_t)KR_CAL_IMU_CANCEL;
            local_irq_enable();
            kr_send_ack4(dst, 0x42U, 0x00U, sn);
        } else {
            uint8_t sub_id = buf[2];
            local_irq_disable();
            g_cal_cmd_pending = (sub_id == 0x02U) ? (uint8_t)KR_CAL_STICK_FINISH
                                                  : (uint8_t)KR_CAL_IMU_CANCEL;
            local_irq_enable();
            rsp[0] = 0x06U; rsp[1] = 0x42U; rsp[2] = sub_id;
            rsp[3] = buf[3]; rsp[4] = 0x01U; rsp[5] = sn;
            kr_send_pkt(dst, rsp, 6U);
        }
    } else if (cmd == 0x82U && len >= 4U) {
        uint8_t sub = buf[2];
        if (sub == 0x04U) {
            if (len >= 11U) {
                uint8_t pos = buf[3];
                if (pos == 0x04U) {
                    cfg->logo.sw            = buf[4] ? 1U : 0U;
                    cfg->logo.bright        = (buf[5] > 100U) ? 100U : buf[5];
                    cfg->logo.speed         = (buf[6] > 100U) ? 100U : buf[6];
                    cfg->logo.eff_type      = buf[7];
                    cfg->logo.eff_dir       = buf[8];
                    cfg->logo.color_idx     = buf[9];
                    cfg->logo.custom_active = 1U;
                    cfw_cfg_mark_dirty(now);
                    kr_stage_logo_from_cfg();
                    kr_send_ack6(dst, 0x82U, 0x04U, pos, 0x00U, sn);
                } else if (pos == 0x06U) {
                    cfg->strip.sw        = buf[4] ? 1U : 0U;
                    cfg->strip.bright    = (buf[5] > 100U) ? 100U : buf[5];
                    cfg->strip.speed     = (buf[6] > 100U) ? 100U : buf[6];
                    cfg->strip.eff_type  = buf[7];
                    cfg->strip.eff_dir   = buf[8];
                    cfg->strip.color_idx = buf[9];
                    cfw_cfg_mark_dirty(now);
                    kr_send_ack6(dst, 0x82U, 0x04U, pos, 0x00U, sn);
                } else {
                    kr_send_ack6(dst, 0x82U, 0x04U, pos, 0x04U, sn);
                }
            } else {
                /* QueryLightingPositionGroupReq (paged 6B payload) */
                static const uint8_t grp6[6] = { 0x01U, 0x02U, 0x04U, 0x01U, 0x06U, 0x01U };
                kr_send_paged_sub_ex(dst, 0x82U, 0x04U, grp6, 6U, sn);
            }
        } else if (sub == 0x05U) {
            if (len >= 11U) {
                uint8_t pos     = buf[3];
                uint8_t pkt_idx = (buf[5] > 0U) ? (uint8_t)(buf[5] - 1U) : 0U;
                uint8_t rgb_cnt = buf[6];
                if (pos == 0x04U) {
                    uint32_t base = (uint32_t)pkt_idx * 4U;
                    for (uint8_t i = 0U; i < rgb_cnt && (base + i) < CFW_LOGO_COLOR_SLOTS; i++) {
                        uint16_t off = (uint16_t)(7U + i * 3U);
                        if (off + 3U <= (uint16_t)(len - 1U)) {
                            cfg->logo.rgb[base + i][0] = buf[off];
                            cfg->logo.rgb[base + i][1] = buf[off + 1U];
                            cfg->logo.rgb[base + i][2] = buf[off + 2U];
                        }
                    }
                    cfg->logo.custom_active = 1U;
                    cfw_cfg_mark_dirty(now);
                    kr_stage_logo_from_cfg();
                    kr_send_ack6(dst, 0x82U, 0x05U, pos, 0x00U, sn);
                } else if (pos == 0x06U) {
                    uint32_t base = (uint32_t)pkt_idx * 4U;
                    for (uint8_t i = 0U; i < rgb_cnt && (base + i) < CFW_STRIP_LED_SLOTS; i++) {
                        uint16_t off = (uint16_t)(7U + i * 3U);
                        if (off + 3U <= (uint16_t)(len - 1U)) {
                            cfg->strip.rgb[base + i][0] = buf[off];
                            cfg->strip.rgb[base + i][1] = buf[off + 1U];
                            cfg->strip.rgb[base + i][2] = buf[off + 2U];
                        }
                    }
                    cfw_cfg_mark_dirty(now);
                    kr_send_ack6(dst, 0x82U, 0x05U, pos, 0x00U, sn);
                } else {
                    kr_send_ack6(dst, 0x82U, 0x05U, pos, 0x04U, sn);
                }
            } else {
                /* QueryLightingPositionEffectReq (paged 24B payload) */
                static const uint8_t eff24[24] = {
                    0x01U, 0x04U,
                    0x00U, 0x01U, 0x00U, 0x02U, 0x04U, 0x06U,
                    0x01U, 0x01U, 0x00U, 0x02U, 0x04U, 0x06U,
                    0x02U, 0x01U, 0x00U, 0x01U, 0x06U,
                    0x03U, 0x01U, 0x00U, 0x01U, 0x06U
                };
                kr_send_paged_sub_ex(dst, 0x82U, 0x05U, eff24, 24U, sn);
            }
        } else if (sub == 0x06U) {
            /* QueryCurrentLightingEffectReq (paged 20B LOGO + Strip) */
            uint8_t cidx = (cfg->logo.color_idx < CFW_LOGO_COLOR_SLOTS) ? cfg->logo.color_idx : 0U;
            uint8_t cur20[20];
            cur20[0]  = 0x09U;
            cur20[1]  = cfg->logo.sw;
            cur20[2]  = cfg->logo.bright;
            cur20[3]  = cfg->logo.speed;
            cur20[4]  = cfg->logo.eff_type;
            cur20[5]  = cfg->logo.eff_dir;
            cur20[6]  = 0x01U;
            cur20[7]  = cfg->logo.rgb[cidx][0];
            cur20[8]  = cfg->logo.rgb[cidx][1];
            cur20[9]  = cfg->logo.rgb[cidx][2];
            cur20[10] = 0x09U;
            cur20[11] = cfg->strip.sw;
            cur20[12] = cfg->strip.bright;
            cur20[13] = cfg->strip.speed;
            cur20[14] = cfg->strip.eff_type;
            cur20[15] = cfg->strip.eff_dir;
            cur20[16] = 0x01U;
            cur20[17] = cfg->strip.rgb[0][0];
            cur20[18] = cfg->strip.rgb[0][1];
            cur20[19] = cfg->strip.rgb[0][2];
            kr_send_paged_sub_ex(dst, 0x82U, 0x06U, cur20, 20U, sn);
        }
    } else if (cmd == 0x4EU && len >= 10U && buf[2] == 0x01U) {
        if (buf[3] == 0x04U) {
            uint8_t cidx = (buf[5] < CFW_LOGO_COLOR_SLOTS) ? buf[5] : 0U;
            cfg->logo.rgb[cidx][0]  = buf[6];
            cfg->logo.rgb[cidx][1]  = buf[7];
            cfg->logo.rgb[cidx][2]  = buf[8];
            cfg->logo.color_idx     = cidx;
            cfg->logo.custom_active = 1U;
            cfw_cfg_mark_dirty(now);
            kr_stage_logo_from_cfg();
        } else if (buf[3] == 0x06U) {
            for (uint32_t i = 0U; i < CFW_STRIP_LED_SLOTS; i++) {
                cfg->strip.rgb[i][0] = buf[6];
                cfg->strip.rgb[i][1] = buf[7];
                cfg->strip.rgb[i][2] = buf[8];
            }
            cfw_cfg_mark_dirty(now);
        }
        rsp[0] = 0x05U; rsp[1] = 0x4EU; rsp[2] = 0x01U; rsp[3] = 0x00U; rsp[4] = sn;
        kr_send_pkt(dst, rsp, 5U);
    } else if (cmd == 0x4FU && len >= 10U && buf[2] == 0x01U) {
        /* SetLightGroupEffectReq: [0B][4F][01][pos][groupIdx][openGate][bright][speed][bigMode][smallMode][SN] */
        uint8_t eb = (len >= 11U) ? 5U : 4U;
        if (buf[3] == 0x04U) {
            cfg->logo.sw            = (buf[eb + 0U] != 0U) ? 1U : 0U;
            cfg->logo.bright        = (buf[eb + 1U] > 100U) ? 100U : buf[eb + 1U];
            cfg->logo.speed         = (buf[eb + 2U] > 100U) ? 100U : buf[eb + 2U];
            cfg->logo.eff_type      = buf[eb + 3U];
            if (len >= 11U) {
                cfg->logo.eff_dir   = buf[eb + 4U];
            }
            cfg->logo.custom_active = 1U;
            cfw_cfg_mark_dirty(now);
            kr_stage_logo_from_cfg();
        } else if (buf[3] == 0x06U) {
            cfg->strip.sw       = (buf[eb + 0U] != 0U) ? 1U : 0U;
            cfg->strip.bright   = (buf[eb + 1U] > 100U) ? 100U : buf[eb + 1U];
            cfg->strip.speed    = (buf[eb + 2U] > 100U) ? 100U : buf[eb + 2U];
            cfg->strip.eff_type = buf[eb + 3U];
            if (len >= 11U) {
                cfg->strip.eff_dir = buf[eb + 4U];
            }
            cfw_cfg_mark_dirty(now);
        }
        rsp[0] = 0x05U; rsp[1] = 0x4FU; rsp[2] = 0x01U; rsp[3] = 0x00U; rsp[4] = sn;
        kr_send_pkt(dst, rsp, 5U);
    } else if (cmd == 0x86U && len >= 4U && buf[2] >= 0x01U && buf[2] <= 0x09U) {
        /* Device capability / ability query responses (0x86/01..09) */
        uint8_t sub = buf[2];
        if (sub == 0x01U) {
            /* QueryBurstSupportReq: [semi|auto=0x03, maxRate=20, minRate=5, 20 keys] */
            static const uint8_t burst23[23] = {
                0x03U, 20U, 5U,
                0xA1U, 0xA0U, 0xA3U, 0xA2U, 0xA4U, 0xA5U, 0xA7U, 0xA8U,
                0xD1U, 0xD2U, 0xD3U, 0xD4U, 0xA6U, 0xA9U, 0xAAU, 0xABU,
                0xACU, 0x01U, 0x02U, 0x03U
            };
            kr_send_paged_sub_ex(dst, 0x86U, 0x01U, burst23, 23U, sn);
        } else if (sub == 0x02U) {
            /* QueryMapperSupportReq: [handle=0x01 (gamepad only), 20 keys] */
            static const uint8_t map21[21] = {
                0x01U,
                0xA1U, 0xA0U, 0xA3U, 0xA2U, 0xA4U, 0xA5U, 0xA6U, 0xA7U,
                0xD1U, 0xD2U, 0xD3U, 0xD4U, 0xA8U, 0xA9U, 0xAAU, 0xABU,
                0xACU, 0x01U, 0x02U, 0x03U
            };
            kr_send_paged_sub_ex(dst, 0x86U, 0x02U, map21, 21U, sn);
        } else if (sub == 0x03U) {
            /* QueryMacroSupportReq: [support=1, M1, M2, M3] */
            static const uint8_t mac4[4] = { 0x01U, KR_KEY_M1, KR_KEY_M2, KR_KEY_M3 };
            kr_send_paged_sub_ex(dst, 0x86U, 0x03U, mac4, 4U, sn);
        } else if (sub == 0x04U) {
            /* QueryMapperSettingReq: 16 target keys */
            static const uint8_t mset16[16] = {
                0xA1U, 0xA0U, 0xA3U, 0xA2U, 0xA4U, 0xA5U, 0xA6U, 0xA7U,
                0xD1U, 0xD2U, 0xD3U, 0xD4U, 0xA8U, 0xA9U, 0xAAU, 0xABU
            };
            kr_send_paged_sub_ex(dst, 0x86U, 0x04U, mset16, 16U, sn);
        } else if (sub == 0x05U) {
            /* QueryRecordSupportReq: 13 recordable keys/sticks */
            static const uint8_t rec13[13] = {
                0xA1U, 0xA0U, 0xA3U, 0xA2U, 0xA4U, 0xA5U, 0xA6U, 0xA7U,
                0xA8U, 0xA9U, 0xD0U, 0xE0U, 0xF0U
            };
            kr_send_paged_sub_ex(dst, 0x86U, 0x05U, rec13, 13U, sn);
        } else if (sub == 0x06U) {
            /* QueryHandleTimeReq (12B non-paged) */
            memset(&rsp[3], 0xFF, 8U);
            rsp[0] = 0x0CU; rsp[1] = 0x86U; rsp[2] = 0x06U; rsp[11] = sn;
            kr_send_pkt(dst, rsp, 12U);
        } else if (sub == 0x07U) {
            rsp[0] = 0x05U; rsp[1] = 0x86U; rsp[2] = 0x07U; rsp[3] = 0x50U; rsp[4] = sn;
            kr_send_pkt(dst, rsp, 5U);
        } else if (sub == 0x08U) {
            /* QueryKinectTriggerSupportReq: 16 trigger keys */
            static const uint8_t ktrig16[16] = {
                0xA1U, 0xA0U, 0xA3U, 0xA2U, 0xA4U, 0xA5U, 0xA6U, 0xA7U,
                0xD1U, 0xD2U, 0xD3U, 0xD4U, 0xA8U, 0xA9U, 0xAAU, 0xABU
            };
            kr_send_paged_sub_ex(dst, 0x86U, 0x08U, ktrig16, 16U, sn);
        } else {
            /* QueryKinectMappingModeReq: 0x0006 (LeftStick | RightStick) */
            rsp[0] = 0x06U; rsp[1] = 0x86U; rsp[2] = 0x09U;
            rsp[3] = 0x00U; rsp[4] = 0x06U; rsp[5] = sn;
            kr_send_pkt(dst, rsp, 6U);
        }
    }
}

static void kr_process_packet_dst(const uint8_t *buf, uint16_t len, kr_tx_dst_t dst)
{
    local_irq_disable();
    if (g_kr_shutdown_frozen) {
        local_irq_enable();
        return;
    }
    g_kr_cmd_active++;
    local_irq_enable();

    kr_process_packet_dst_inner(buf, len, dst);

    local_irq_disable();
    if (g_kr_cmd_active > 0U) {
        g_kr_cmd_active--;
    }
    local_irq_enable();
}

#if defined(CONFIG_FREE_RTOS_ENABLE)
extern void os_time_dly(int time_tick);
#endif

void bt_ble_kr_set_shutdown_freeze(uint8_t freeze)
{
    local_irq_disable();
    g_kr_shutdown_frozen = freeze ? 1U : 0U;
    if (freeze) {
        g_ble_defer_head = 0U;
        g_ble_defer_tail = 0U;
        g_usb_defer_head = 0U;
        g_usb_defer_tail = 0U;
        g_ota_rx_head    = 0U;
        g_ota_rx_tail    = 0U;
    }
    local_irq_enable();
    if (freeze) {
        uint32_t t0 = br23_millis();
        while (g_kr_cmd_active != 0U && (uint32_t)(br23_millis() - t0) < 50U) {
#if defined(CONFIG_FREE_RTOS_ENABLE)
            os_time_dly(1);
#else
            break;
#endif
        }
    }
}

void bt_ble_kr_process_packet(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len < 3U || g_kr_shutdown_frozen) {
        return;
    }
    int tx_low = (g_kr.con_handle != 0U && (g_kr.ccc_ff02 & 0x01U) != 0U
                  && kr_ble_tx_free_slots() < 2U) ? 1 : 0;
    if (g_ble_pg.active || g_ble_defer_tail != g_ble_defer_head || tx_low) {
        kr_defer_push(KR_DST_BLE, buf, len);
        return;
    }
    kr_process_packet_dst(buf, len, KR_DST_BLE);
}

const uint8_t *bt_ble_kr_get_gatt_db(void)
{
    return g_kr_gatt_db;
}

uint16_t bt_ble_kr_att_read_cb(uint16_t con_handle, uint16_t att_handle,
                               uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    switch (att_handle) {
    case KR_H_GAP_NAME:
        return kr_read_blob(g_kr_name, (uint16_t)(sizeof(g_kr_name) - 1U), offset, buffer, buffer_size);
    case KR_H_DIS_MFR:
        return kr_read_blob(g_kr_mfr, (uint16_t)(sizeof(g_kr_mfr) - 1U), offset, buffer, buffer_size);
    case KR_H_DIS_FW:
        return kr_read_blob(g_kr_fw, (uint16_t)(sizeof(g_kr_fw) - 1U), offset, buffer, buffer_size);
    case KR_H_BAS_VAL: {
        uint8_t bat = g_kr.battery_pct;
        return kr_read_blob(&bat, 1U, offset, buffer, buffer_size);
    }
    case KR_H_GATT_SVC_CHG_CCC:
    case KR_H_BAS_CCC:
    case KR_H_FF02_CCC:
    case KR_H_FF11_CCC: {
        uint16_t ccc = att_get_ccc_config(att_handle);
        uint8_t tmp[2] = { (uint8_t)(ccc & 0xFFU), (uint8_t)(ccc >> 8) };
        return kr_read_blob(tmp, 2U, offset, buffer, buffer_size);
    }
    default:
        return 0U;
    }
}

int bt_ble_kr_att_write_cb(uint16_t con_handle, uint16_t att_handle,
                           uint16_t transaction_mode, uint16_t offset,
                           uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    (void)transaction_mode;
    (void)offset;
    if (buffer == NULL || buffer_size == 0U) {
        return 0;
    }
    switch (att_handle) {
    case KR_H_GATT_SVC_CHG_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        break;
    case KR_H_BAS_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_kr.ccc_bat = buffer[0];
        break;
    case KR_H_FF02_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_kr.ccc_ff02 = buffer[0];
        kr_drain_tx_q_btstack();
        break;
    case KR_H_FF11_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_kr.ccc_ff11 = buffer[0];
        kr_drain_tx_q_btstack();
        break;
    case KR_H_FF01_VAL:
        bt_ble_kr_process_packet(buffer, buffer_size);
        kr_drain_tx_q_btstack();
        break;
    case KR_H_FF11_VAL:
    case KR_H_FF12_VAL: {
        if (g_kr_shutdown_frozen) {
            break;
        }
        uint8_t clen = (buffer_size > 20U) ? 20U : (uint8_t)buffer_size;
        local_irq_disable();
        uint8_t next = (uint8_t)((g_ota_rx_head + 1U) % OTA_RX_Q_SLOTS);
        if (next != g_ota_rx_tail) {
            g_ota_rx_q[g_ota_rx_head].is_data = (att_handle == KR_H_FF12_VAL) ? 1U : 0U;
            g_ota_rx_q[g_ota_rx_head].len     = clen;
            memcpy(g_ota_rx_q[g_ota_rx_head].data, buffer, clen);
            g_ota_rx_head = next;
        }
        local_irq_enable();
        break;
    }
    default:
        break;
    }
    return 0;
}

void bt_ble_kr_on_connect(uint16_t con_handle)
{
    g_kr.con_handle  = con_handle;
    g_kr.ccc_ff02    = 0U;
    g_kr.ccc_ff11    = 0U;
    g_kr.ccc_bat     = 0U;
    g_kr.kb_mode     = 0U;
    g_bat_push_valid = 0U;
    local_irq_disable();
    g_tx_head           = 0U;
    g_tx_tail           = 0U;
    g_ble_pg.active     = 0U;
    g_ble_pg.staged_len = 0U;
    g_ble_defer_head    = 0U;
    g_ble_defer_tail    = 0U;
    g_ota_rx_head       = 0U;
    g_ota_rx_tail       = 0U;
    local_irq_enable();
    att_ccc_config_init();
}

void bt_ble_kr_on_disconnect(void)
{
    local_irq_disable();
    if (g_macro_rec_owner == 1U) {
        cfw_input_ble_macro_stop(br23_millis());
        kr_discard_macro_rec_queue();
        g_macro_rec_owner = 0U;
    }
    local_irq_enable();
    cfw_ota_abort();
    g_kr.con_handle  = 0U;
    g_kr.ccc_ff02    = 0U;
    g_kr.ccc_ff11    = 0U;
    g_kr.ccc_bat     = 0U;
    g_kr.kb_mode     = 0U;
    g_bat_push_valid = 0U;
    local_irq_disable();
    g_tx_head           = 0U;
    g_tx_tail           = 0U;
    g_ble_pg.active     = 0U;
    g_ble_pg.staged_len = 0U;
    g_ble_defer_head    = 0U;
    g_ble_defer_tail    = 0U;
    g_ota_rx_head       = 0U;
    g_ota_rx_tail       = 0U;
    local_irq_enable();
}

void bt_ble_kr_process_usb_packet(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len < 3U || g_kr_shutdown_frozen) {
        return;
    }
    g_usb_kr_active = 1U;
    kr_paged_pump_usb();
    if (g_usb_pg.active || g_usb_defer_tail != g_usb_defer_head || kr_usb_tx_free_slots() < 2U) {
        kr_defer_push(KR_DST_USB, buf, len);
        return;
    }
    kr_process_packet_dst(buf, len, KR_DST_USB);
}

int bt_ble_kr_peek_usb_reply(uint8_t out20[20], uint8_t *len_out)
{
    kr_paged_pump_usb();
    local_irq_disable();
    if (g_usb_tx_tail == g_usb_tx_head) {
        local_irq_enable();
        return 0;
    }
    uint8_t idx = g_usb_tx_tail;
    uint8_t n   = g_usb_tx_len[idx];
    if (out20 != NULL) {
        memcpy(out20, g_usb_tx_q[idx], n);
    }
    if (len_out != NULL) {
        *len_out = n;
    }
    local_irq_enable();
    return 1;
}

void bt_ble_kr_consume_usb_reply(void)
{
    local_irq_disable();
    if (g_usb_tx_tail != g_usb_tx_head) {
        g_usb_tx_tail = (uint8_t)((g_usb_tx_tail + 1U) % KR_USB_TX_Q_SLOTS);
    }
    local_irq_enable();
    kr_paged_pump_usb();
}

int bt_ble_kr_pop_usb_reply(uint8_t out20[20], uint8_t *len_out)
{
    if (!bt_ble_kr_peek_usb_reply(out20, len_out)) {
        return 0;
    }
    bt_ble_kr_consume_usb_reply();
    return 1;
}

void bt_ble_kr_reset_usb_tunnel(void)
{
    local_irq_disable();
    if (g_macro_rec_owner == 2U) {
        cfw_input_ble_macro_stop(br23_millis());
        kr_discard_macro_rec_queue();
        g_macro_rec_owner = 0U;
    }
    g_usb_tx_head       = 0U;
    g_usb_tx_tail       = 0U;
    g_usb_pg.active     = 0U;
    g_usb_pg.staged_len = 0U;
    g_usb_defer_head    = 0U;
    g_usb_defer_tail    = 0U;
    g_usb_kr_active     = 0U;
    g_usb_kb_mode       = 0U;
    local_irq_enable();
}

void bt_ble_kr_notify_imu_cal_done(int ok)
{
    if (g_imu_cal_sub == 1U) {
        /* Matches APK BleModeEvent Mode(67,1) -> DeviceAlignRsp (bArr[4]==1 -> result 0 OK) */
        uint8_t ev[6] = { 0x06U, 0x43U, 0x01U, 0x00U, ok ? 0x01U : 0x00U, 0x00U };
        kr_push_event(ev, 6U);
    } else {
        /* Matches APK BleModeEvent Mode(67,0) -> EndReportEventRsp (bArr[2]==0 -> OK) */
        uint8_t ev[4] = { 0x04U, 0x43U, ok ? 0x00U : 0x01U, 0x00U };
        kr_push_event(ev, 4U);
    }
}

void bt_ble_kr_notify_stick_cal_done(int ok)
{
    if (g_stick_cal_sub == 2U) {
        /* Matches APK BleModeEvent Mode(87,2) -> DeviceAlignRsp (bArr[4]==1 -> result 0 OK) */
        uint8_t ev[7] = { 0x07U, 0x57U, 0x02U, 0x00U, ok ? 0x01U : 0x00U, 0x00U, 0x00U };
        kr_push_event(ev, 7U);
    } else {
        /* Matches APK BleModeEvent Mode(87,0) -> EndTriggerRockerRsp (bArr[2]==0 -> OK) */
        uint8_t ev[4] = { 0x04U, 0x57U, ok ? 0x00U : 0x01U, 0x00U };
        kr_push_event(ev, 4U);
    }
}

void bt_ble_kr_set_mac(const uint8_t mac_le[6])
{
    if (mac_le != NULL) {
        memcpy(g_unit_mac_le, mac_le, 6U);
    }
}

void bt_ble_kr_set_battery(uint8_t pct, uint8_t charging)
{
    if (pct > 100U) pct = 100U;
    uint8_t chg = charging ? 1U : 0U;
    g_kr.battery_pct = pct;
    g_kr.charging    = chg;

    /* Unsolicited `0x31` ElectricEventRsp push on ACTUAL charge flip or >=5% delta.
     * On first sample after connect (!g_bat_push_valid), seed baseline silently without
     * pushing so we NEVER interrupt Mobapad App's connect-time config read burst! */
    if ((g_kr.con_handle != 0U && (g_kr.ccc_ff02 & 0x01U) != 0U) || g_usb_kr_active) {
        if (!g_bat_push_valid) {
            g_bat_push_valid      = 1U;
            g_last_pushed_bat_pct = pct;
            g_last_pushed_chg     = chg;
        } else {
            int diff = (int)pct - (int)g_last_pushed_bat_pct;
            if (diff < 0) diff = -diff;
            if (chg != g_last_pushed_chg || diff >= 5) {
                g_last_pushed_bat_pct = pct;
                g_last_pushed_chg     = chg;
                uint8_t ev[8] = {
                    0x08U, 0x31U, 0x01U, chg, 0x01U, pct,
                    (pct <= 15U) ? 0x01U : 0x00U, 0x00U
                };
                kr_push_event(ev, 8U);
            }
        }
    }
}

void bt_ble_kr_set_sleep_min(uint8_t mins)
{
    g_kr.sleep_min = mins;
}

void bt_ble_kr_sync_from_cfg(void)
{
    const cfw_cfg_t *cfg = cfw_cfg_get();
    g_kr.sleep_min    = cfg->sleep_min;
    g_kr.poll_rate_hz = cfg->poll_rate_hz;
    g_kr.dock_wake    = cfg->dock_wake;
}

void bt_ble_kr_reset_macro_rec_owner(void)
{
    local_irq_disable();
    kr_discard_macro_rec_queue();
    g_macro_rec_owner = 0U;
    local_irq_enable();
}

static void kr_process_ota_rx_q(uint32_t now_ms)
{
    while (g_ota_rx_tail != g_ota_rx_head) {
        ota_rx_pkt_t p;
        local_irq_disable();
        p = g_ota_rx_q[g_ota_rx_tail];
        g_ota_rx_tail = (uint8_t)((g_ota_rx_tail + 1U) % OTA_RX_Q_SLOTS);
        local_irq_enable();

        if (!p.is_data) {
            /* FF11 Control Commands: 0x50 Ready, 0x51 BlockSize, 0x53 Verify, 0x54 Abort */
            if (p.len >= 2U) {
                uint8_t op = p.data[1];
                if (op == 0x50U && p.len >= 8U) {
                    uint16_t crc = (uint16_t)(((uint16_t)p.data[3] << 8) | p.data[4]);
                    uint32_t tot = ((uint32_t)p.data[5] << 16) | ((uint32_t)p.data[6] << 8) | p.data[7];
                    uint8_t  st  = cfw_ota_begin(tot, crc);
                    uint8_t  rsp[4] = { 0x04U, 0x50U, 0x00U, st };
                    kr_notify_ff11(rsp, 4U);
                } else if (op == 0x51U) {
                    uint8_t rsp[5] = {
                        0x05U, 0x51U, 0x00U,
                        (uint8_t)(CFW_OTA_BLOCK_SIZE >> 8),
                        (uint8_t)(CFW_OTA_BLOCK_SIZE & 0xFFU)
                    };
                    kr_notify_ff11(rsp, 5U);
                } else if (op == 0x53U) {
                    uint8_t st = cfw_ota_finalize();
                    uint8_t rsp[4] = { 0x04U, 0x53U, 0x00U, st };
                    kr_notify_ff11(rsp, 4U);
                    if (st == (uint8_t)CFW_OTA_OK) {
                        cfw_ota_request_reboot(now_ms);
                    }
                } else if (op == 0x54U) {
                    cfw_ota_abort();
                    uint8_t rsp[4] = { 0x04U, 0x54U, 0x00U, 0x00U };
                    kr_notify_ff11(rsp, 4U);
                }
            }
        } else {
            /* FF12 Raw `.enc.bin` Data Chunk */
            uint8_t  ack_now = 0U;
            uint32_t off     = 0U;
            uint8_t  st      = cfw_ota_write_chunk(p.data, p.len, &ack_now, &off);
            if (ack_now) {
                uint8_t rsp[8] = {
                    0x08U, 0x52U, 0x00U, st,
                    (uint8_t)((off >> 24) & 0xFFU),
                    (uint8_t)((off >> 16) & 0xFFU),
                    (uint8_t)((off >> 8)  & 0xFFU),
                    (uint8_t)(off & 0xFFU)
                };
                kr_notify_ff11(rsp, 8U);
            }
        }
    }
}

void bt_ble_kr_tick(const gp_state_t *out_st, const gp_state_t *raw_st, uint32_t now_ms)
{
    if (!g_kr_shutdown_frozen) {
        kr_process_ota_rx_q(now_ms);
    }

    int ble_notify_on = (g_kr.con_handle != 0U && (g_kr.ccc_ff02 & 0x01U) != 0U) ? 1 : 0;

    /* 1. Drain live macro recording steps (`0x48`) & end marker (`0x49`) strictly to owner;
     *    always drain even if both transports are unsubscribed so g_macro_rec_owner never wedges,
     *    and NEVER broadcast orphaned packets to an unrelated transport when owner == 0. */
    for (;;) {
        cfw_ble_macro_step_t mst;
        uint8_t step_owner = 0U;
        int has_step = 0;
        local_irq_disable();
        step_owner = g_macro_rec_owner;
        has_step   = cfw_input_pop_ble_macro_step(&mst);
        local_irq_enable();
        if (!has_step) {
            break;
        }
        if (step_owner == 0U) {
            continue;
        }
        uint8_t pkt[20];
        uint8_t kc = (mst.key_cnt > 12U) ? 12U : mst.key_cnt;
        memset(pkt, 0, sizeof(pkt));
        pkt[0] = (uint8_t)(8U + kc);
        pkt[1] = 0x48U;
        pkt[2] = mst.step_idx;
        pkt[3] = (uint8_t)(mst.hold_ms >> 8);
        pkt[4] = (uint8_t)(mst.hold_ms & 0xFFU);
        pkt[5] = (uint8_t)(mst.gap_ms >> 8);
        pkt[6] = (uint8_t)(mst.gap_ms & 0xFFU);
        if (kc > 0U) {
            memcpy(&pkt[7], mst.keys, kc);
        }
        pkt[7U + kc] = 0x00U;
        if (step_owner == 2U) {
            if (g_usb_kr_active) {
                kr_usb_tx_push(pkt, pkt[0]);
            }
        } else if (step_owner == 1U) {
            if (ble_notify_on) {
                kr_notify_handle(KR_H_FF02_VAL, pkt, pkt[0]);
                stack_run_loop_resume();
            }
        }
    }
    {
        uint8_t done_owner = 0U;
        int has_done = 0;
        local_irq_disable();
        done_owner = g_macro_rec_owner;
        has_done   = cfw_input_consume_ble_macro_done();
        if (has_done && done_owner != 0U) {
            g_macro_rec_owner = 0U;
        }
        local_irq_enable();
        if (has_done && done_owner != 0U) {
            uint8_t done_pkt[4] = { 0x04U, 0x49U, 0x00U, 0x00U };
            if (done_owner == 2U) {
                if (g_usb_kr_active) {
                    kr_usb_tx_push(done_pkt, 4U);
                }
            } else if (done_owner == 1U) {
                if (ble_notify_on) {
                    kr_notify_handle(KR_H_FF02_VAL, done_pkt, 4U);
                    stack_run_loop_resume();
                }
            }
        }
    }

    if (ble_notify_on || g_usb_kr_active) {
        /* 2. Stream active Key Test telemetry (`0x07`) independently per transport */
        int want_ble_07 = (ble_notify_on && g_kr.kb_mode == 0x02U
                           && !g_ble_pg.active && g_ble_defer_tail == g_ble_defer_head) ? 1 : 0;
        int want_usb_07 = (g_usb_kr_active && g_usb_kb_mode == 0x02U
                           && !g_usb_pg.active && g_usb_defer_tail == g_usb_defer_head) ? 1 : 0;
        if ((want_ble_07 || want_usb_07) && out_st != NULL) {
            uint8_t tpkt[17];
            bt_ble_kr_build_07_test_pkt(out_st, raw_st, cfw_cfg_get(), tpkt);
            if (want_ble_07) {
                int btn_diff = (memcmp(&tpkt[6], &g_ble_prev_test_pkt[6], 6U) != 0) ? 1 : 0;
                int any_diff = (memcmp(tpkt, g_ble_prev_test_pkt, 17U) != 0) ? 1 : 0;
                uint32_t dt  = (uint32_t)(now_ms - g_ble_last_test_ms);
                if (btn_diff || (any_diff && dt >= 16U) || dt >= 120U) {
                    if (kr_ble_tx_try_push(KR_H_FF02_VAL, tpkt, 17U)) {
                        memcpy(g_ble_prev_test_pkt, tpkt, 17U);
                        g_ble_last_test_ms = now_ms;
                    }
                }
            }
            if (want_usb_07) {
                int btn_diff = (memcmp(&tpkt[6], &g_usb_prev_test_pkt[6], 6U) != 0) ? 1 : 0;
                int any_diff = (memcmp(tpkt, g_usb_prev_test_pkt, 17U) != 0) ? 1 : 0;
                uint32_t dt  = (uint32_t)(now_ms - g_usb_last_test_ms);
                if (btn_diff || (any_diff && dt >= 16U) || dt >= 120U) {
                    if (kr_usb_tx_try_push(tpkt, 17U)) {
                        memcpy(g_usb_prev_test_pkt, tpkt, 17U);
                        g_usb_last_test_ms = now_ms;
                    }
                }
            }
        }
    }

    kr_paged_pump_usb();

    /* Nudge btstack task (ble_profile_loop -> bt_ble_kr_run_in_btstack) to drain TX queue safely */
    if (g_kr.con_handle != 0U
        && (g_tx_tail != g_tx_head || g_ble_pg.active || g_ble_defer_tail != g_ble_defer_head)) {
        stack_run_loop_resume();
    }
}

int bt_ble_kr_consume_sleep_min(uint8_t *mins_out)
{
    if (!g_sleep_min_dirty) {
        return 0;
    }
    local_irq_disable();
    if (mins_out != NULL) *mins_out = g_kr.sleep_min;
    g_sleep_min_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_poll_rate(uint16_t *hz_out)
{
    if (!g_poll_rate_dirty) {
        return 0;
    }
    local_irq_disable();
    if (hz_out != NULL) *hz_out = g_kr.poll_rate_hz;
    g_poll_rate_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_vib_levels(uint8_t *left_pct, uint8_t *right_pct)
{
    if (!g_vib_lvl_dirty) {
        return 0;
    }
    local_irq_disable();
    if (left_pct  != NULL) *left_pct  = g_vib_lvl_l;
    if (right_pct != NULL) *right_pct = g_vib_lvl_r;
    g_vib_lvl_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_vib_level(uint8_t *level_pct)
{
    uint8_t vl = 0U, vr = 0U;
    if (!bt_ble_kr_consume_vib_levels(&vl, &vr)) {
        return 0;
    }
    if (level_pct != NULL) {
        *level_pct = (vl >= vr) ? vl : vr;
    }
    return 1;
}

int bt_ble_kr_consume_vib_test(uint8_t *left, uint8_t *right, uint32_t *dur_ms)
{
    if (!g_vib_test_dirty) {
        return 0;
    }
    local_irq_disable();
    if (left   != NULL) *left   = g_vib_test_l;
    if (right  != NULL) *right  = g_vib_test_r;
    if (dur_ms != NULL) *dur_ms = g_vib_test_dur_ms;
    g_vib_test_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_logo_effect(uint8_t *open, uint8_t *bright, uint8_t *speed,
                                  uint8_t *mode, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (!g_logo_fx_dirty) {
        return 0;
    }
    const cfw_cfg_t *cfg = cfw_cfg_get();
    uint8_t cidx = (cfg->logo.color_idx < CFW_LOGO_COLOR_SLOTS) ? cfg->logo.color_idx : 0U;
    local_irq_disable();
    if (open   != NULL) *open   = (cfg->logo.sw && cfg->logo.eff_type != 4U) ? 1U : 0U;
    if (bright != NULL) *bright = cfg->logo.bright;
    if (speed  != NULL) *speed  = cfg->logo.speed;
    if (mode   != NULL) *mode   = (cfg->logo.eff_type == 1U) ? 1U : 0U;
    if (r      != NULL) *r      = cfg->logo.rgb[cidx][0];
    if (g      != NULL) *g      = cfg->logo.rgb[cidx][1];
    if (b      != NULL) *b      = cfg->logo.rgb[cidx][2];
    g_logo_fx_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_stick_cfg_changed(void)
{
    if (!g_stick_cfg_dirty) {
        return 0;
    }
    local_irq_disable();
    g_stick_cfg_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_cfg_reset(void)
{
    if (!g_cfg_reset_dirty) {
        return 0;
    }
    local_irq_disable();
    g_cfg_reset_dirty = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_cal_cmd(kr_cal_cmd_t *cmd_out)
{
    if (g_cal_cmd_pending == 0U) {
        return 0;
    }
    local_irq_disable();
    if (cmd_out != NULL) *cmd_out = (kr_cal_cmd_t)g_cal_cmd_pending;
    g_cal_cmd_pending = 0U;
    local_irq_enable();
    return 1;
}

int bt_ble_kr_consume_cdc_req(void)
{
    if (g_cdc_req_pending == 0U) {
        return 0;
    }
    local_irq_disable();
    g_cdc_req_pending = 0U;
    local_irq_enable();
    return 1;
}

void bt_ble_kr_get_stats(bt_ble_kr_stats_t *out)
{
    if (out != NULL) {
        *out = g_kr;
    }
}
