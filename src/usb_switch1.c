/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Nintendo Switch 1 Pro Controller USB HID Profile (VID 0x057E / PID 0x2009).
 *
 * M3.3: Supports full 362-byte Input Report `0x31` (transmitted as 6 consecutive
 * Full-Speed EP1 IN packets: 64+64+64+64+64+42) + Output Report `0x11` NFC/MCU commands.
 */
#include <stdint.h>
#include <stddef.h>
#include "br23_irq.h"
#include "bt_ble_kr.h"
#include "cfw_ota.h"
#include "gp_state.h"
#include "switch1_proto.h"
#include "usb_core.h"
#include "usb_switch1.h"

extern void *memcpy(void *dst, const void *src, size_t n);

#define NS_EP_IN  1U
#define NS_EP_OUT 1U

#define HID_REQ_GET_REPORT   0x01U
#define HID_REQ_GET_IDLE     0x02U
#define HID_REQ_GET_PROTOCOL 0x03U
#define HID_REQ_SET_REPORT   0x09U
#define HID_REQ_SET_IDLE     0x0AU
#define HID_REQ_SET_PROTOCOL 0x0BU

static const uint8_t g_ns_desc_device[18] = {
    18, 0x01,
    0x00, 0x02,
    0x00, 0x00, 0x00,
    64,
    0x7E, 0x05,             /* idVendor  0x057E (Nintendo) */
    0x09, 0x20,             /* idProduct 0x2009 (Pro Controller) */
    0x10, 0x02,             /* bcdDevice 2.10 */
    1, 2, 3,
    1
};

/* Switch Pro Configuration Descriptor (41B) with 16-bit LE wDescriptorLength = SWITCH1_HID_DESC_LEN */
static const uint8_t g_ns_desc_config[41] = {
    9, 0x02, 41, 0,
    1, 1, 0, 0xA0, 250,
    9, 0x04, 0, 0, 2, 0x03, 0x00, 0x00, 0,
    9, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22,
    (uint8_t)(SWITCH1_HID_DESC_LEN & 0xFFU), (uint8_t)(SWITCH1_HID_DESC_LEN >> 8),
    7, 0x05, 0x81, 0x03, 64, 0, 8,
    7, 0x05, 0x01, 0x03, 64, 0, 8
};

/* 16-slot variable-length EP1 IN packet queue (holds 64B ACKs & 6-pkt 362B 0x31 chains) */
#define NS_Q_SIZE 16U
typedef struct {
    uint8_t len;
    uint8_t data[64];
} ns_ep_pkt_t;

static ns_ep_pkt_t      g_q_buf[NS_Q_SIZE];
static volatile uint8_t g_q_head;
static volatile uint8_t g_q_tail;

/* 8-slot async staging ring for USB HID `0x05` OUT -> app_core `kr` processor */
#define NS_KR_RX_SLOTS 8U
static uint8_t          g_kr_rx_buf[NS_KR_RX_SLOTS][20];
static uint8_t          g_kr_rx_len[NS_KR_RX_SLOTS];
static volatile uint8_t g_kr_rx_head;
static volatile uint8_t g_kr_rx_tail;

static switch1_proto_t  g_sw_usb;
static volatile uint8_t g_hid_active;
static uint8_t          g_hid_zero_byte[1];
static uint8_t          g_hid_proto_byte[1] = { 0x01U };
static gp_state_t       g_last_st;
static uint32_t         g_last_31_ms;
static uint8_t          g_prev_sent_kr_04;

static void ns_kick_tx_locked(void)
{
    if (!usb_core_is_configured() || usb_core_ep_tx_busy(NS_EP_IN)) {
        return;
    }
    if (g_q_tail != g_q_head) {
        uint8_t idx = g_q_tail;
        if (usb_core_ep_tx_locked(NS_EP_IN, g_q_buf[idx].data, g_q_buf[idx].len)) {
            g_q_tail = (uint8_t)((idx + 1U) & (NS_Q_SIZE - 1U));
        }
    }
}

static void ns_queue_push_len(const uint8_t *pkt, uint8_t len)
{
    if (len == 0U || len > 64U) {
        return;
    }
    uint8_t next = (uint8_t)((g_q_head + 1U) & (NS_Q_SIZE - 1U));
    if (next == g_q_tail) {
        return;
    }
    g_q_buf[g_q_head].len = len;
    memcpy(g_q_buf[g_q_head].data, pkt, len);
    g_q_head = next;
    ns_kick_tx_locked();
}

static uint8_t ns_queue_free_slots(void)
{
    uint8_t used = (uint8_t)((g_q_head - g_q_tail) & (NS_Q_SIZE - 1U));
    return (uint8_t)(NS_Q_SIZE - 1U - used);
}

static void ns_on_ep_tx_done(uint8_t ep)
{
    if (ep == NS_EP_IN) {
        ns_kick_tx_locked();
    }
}

static void ns_on_reset(void)
{
    uint8_t had_nfc = (g_sw_usb.report_mode == 0x31U || g_sw_usb.mcu_enabled
                       || g_sw_usb.nfc_state != 0U) ? 1U : 0U;
    g_hid_active      = 0U;
    g_q_head          = 0U;
    g_q_tail          = 0U;
    g_kr_rx_head      = 0U;
    g_kr_rx_tail      = 0U;
    g_prev_sent_kr_04 = 0U;
    bt_ble_kr_reset_usb_tunnel();
    switch1_proto_init(&g_sw_usb, 1U);
    if (had_nfc) {
        g_sw_usb.mcu_req_op = (uint8_t)SW1_MCU_REQ_SUSPEND;
    }
    g_sw_usb.rumble_dirty = 1U;
}

static void ns_on_suspend(void)
{
    g_sw_usb.rumble_raw[0] = 0x00U; g_sw_usb.rumble_raw[1] = 0x01U;
    g_sw_usb.rumble_raw[2] = 0x40U; g_sw_usb.rumble_raw[3] = 0x40U;
    g_sw_usb.rumble_raw[4] = 0x00U; g_sw_usb.rumble_raw[5] = 0x01U;
    g_sw_usb.rumble_raw[6] = 0x40U; g_sw_usb.rumble_raw[7] = 0x40U;
    g_sw_usb.rumble_dirty  = 1U;
}

static void ns_on_configured(uint8_t cfg)
{
    (void)cfg;
    usb_core_ep_config_in(NS_EP_IN, 1U);
    usb_core_ep_config_out(NS_EP_OUT, 1U);
}

static int ns_on_ep0_setup(const usb_setup_pkt_t *req)
{
    if ((req->bmRequestType & 0x60U) != 0x20U) {
        return 0;
    }
    switch (req->bRequest) {
    case HID_REQ_SET_IDLE:
    case HID_REQ_SET_PROTOCOL:
        usb_core_ep0_ack();
        return 1;
    case HID_REQ_GET_IDLE:
        usb_core_ep0_send(g_hid_zero_byte, 1U, req->wLength);
        return 1;
    case HID_REQ_GET_PROTOCOL:
        usb_core_ep0_send(g_hid_proto_byte, 1U, req->wLength);
        return 1;
    default:
        return 0;
    }
}

static void ns_on_ep_rx(uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (ep != NS_EP_OUT || len < 2U) {
        return;
    }

    if (data[0] == 0x80U) {
        uint8_t cmd = data[1];
        uint8_t rep[64];
        for (uint32_t i = 0; i < 64U; i++) {
            rep[i] = 0U;
        }
        rep[0] = 0x81U;
        rep[1] = cmd;

        if (cmd == 0x01U || cmd == 0x02U) {
            rep[2] = 0x00U;
            rep[3] = 0x03U;
            for (uint32_t i = 0; i < 6U; i++) {
                rep[4U + i] = g_sw_usb.mac_le[i];
            }
            ns_queue_push_len(rep, 64U);
        } else if (cmd == 0x03U) {
            ns_queue_push_len(rep, 64U);
        } else if (cmd == 0x04U) {
            g_hid_active = 1U;
        } else if (cmd == 0x05U) {
            g_hid_active = 0U;
        }
    } else if (data[0] == 0x05U && len >= 4U) {
        /* Stage vendor USB HID `0x05` -> `kr` command for safe app_core processing */
        uint8_t klen = data[1];
        if (klen >= 3U && klen <= 20U && (uint16_t)(1U + klen) <= len) {
            uint8_t next = (uint8_t)((g_kr_rx_head + 1U) & (NS_KR_RX_SLOTS - 1U));
            if (next != g_kr_rx_tail) {
                g_kr_rx_len[g_kr_rx_head] = klen;
                memcpy(g_kr_rx_buf[g_kr_rx_head], &data[1], klen);
                g_kr_rx_head = next;
            }
        }
    } else if (data[0] == 0x01U || data[0] == 0x10U || data[0] == 0x11U) {
        if (data[0] == 0x01U || data[0] == 0x11U) {
            g_hid_active = 1U;
        }
        uint8_t rep[64];
        if (switch1_proto_handle_output(&g_sw_usb, &g_last_st, data, len, rep, 64U)) {
            ns_queue_push_len(rep, 64U);
        }
    }
}

static const usb_profile_t g_ns_profile = {
    .name                = "SWITCH1",
    .dev_desc            = g_ns_desc_device,
    .cfg_desc            = g_ns_desc_config,
    .cfg_desc_len        = sizeof(g_ns_desc_config),
    .hid_desc            = &g_ns_desc_config[18],
    .hid_desc_len        = 9U,
    .hid_report_desc     = g_switch1_hid_report_desc,
    .hid_report_desc_len = sizeof(g_switch1_hid_report_desc),
    .str_mfg             = "Nintendo Co., Ltd.",
    .str_prod            = "Pro Controller",
    .str_serial_default  = "000000000001",
    .ms_os_vendor_code   = 0,
    .ms_os_compat_desc   = 0,
    .ms_os_compat_len    = 0,
    .on_reset            = ns_on_reset,
    .on_suspend          = ns_on_suspend,
    .on_configured       = ns_on_configured,
    .on_set_interface    = 0,
    .on_ep0_setup        = ns_on_ep0_setup,
    .on_ep_tx_done       = ns_on_ep_tx_done,
    .on_ep_rx            = ns_on_ep_rx,
};

const usb_profile_t *usb_switch1_profile(void)
{
    return &g_ns_profile;
}

void usb_switch1_set_mac(const uint8_t mac_le[6])
{
    switch1_proto_set_mac(&g_sw_usb, mac_le);
}

void usb_switch1_tick(const gp_state_t *st)
{
    switch1_proto_poll_nfc_shutdown(&g_sw_usb);

    if (st == 0 || usb_core_active_profile() != &g_ns_profile || !usb_core_is_configured()) {
        return;
    }
    g_last_st = *st;

    /* 1. Process staged USB HID `0x05` -> `kr` commands cleanly on app_core */
    while (g_kr_rx_tail != g_kr_rx_head) {
        uint8_t kbuf[20];
        uint8_t klen;
        local_irq_disable();
        uint8_t idx = g_kr_rx_tail;
        klen = g_kr_rx_len[idx];
        memcpy(kbuf, g_kr_rx_buf[idx], klen);
        g_kr_rx_tail = (uint8_t)((idx + 1U) & (NS_KR_RX_SLOTS - 1U));
        local_irq_enable();
        bt_ble_kr_process_usb_packet(kbuf, klen);
    }

    /* 2. Do not touch EP1 IN while a previous USB packet is still in flight */
    if (usb_core_ep_tx_busy(NS_EP_IN)) {
        return;
    }

    /* 3. Switch protocol control replies (`0x81`, `0x21`) and `0x31` chunks always go first */
    if (g_q_tail != g_q_head) {
        local_irq_disable();
        ns_kick_tx_locked();
        local_irq_enable();
        g_prev_sent_kr_04 = 0U;
        return;
    }

    /* 4. Fairly arbitrate bidirectional `kr` (`0x04`) vs Switch game input (`0x30`/`0x31`):
     *    When Switch HID streaming is active (`g_hid_active`), never send two consecutive
     *    `0x04` packets back-to-back without yielding at least one slot to game input so
     *    continuous `0x07` stick telemetry or long `0x79/01` dumps can never starve `0x30`. */
    uint8_t want_game_now = 0U;
    if (g_hid_active) {
        if (g_sw_usb.report_mode == 0x31U) {
            uint32_t now_chk = br23_millis();
            if ((uint32_t)(now_chk - g_last_31_ms) >= 16U) {
                want_game_now = 1U;
            }
        } else {
            want_game_now = 1U;
        }
    }

    if (!want_game_now || !g_prev_sent_kr_04) {
        uint8_t kr_rsp[20];
        uint8_t kr_len = 0U;
        if (bt_ble_kr_peek_usb_reply(kr_rsp, &kr_len)) {
            uint8_t rep[64];
            for (uint32_t i = 0U; i < 64U; i++) {
                rep[i] = 0U;
            }
            rep[0] = 0x04U;
            memcpy(&rep[1], kr_rsp, kr_len);
            if (usb_core_ep_tx(NS_EP_IN, rep, sizeof(rep))) {
                bt_ble_kr_consume_usb_reply();
                g_prev_sent_kr_04 = 1U;
            }
            return;
        }
    }

    if (!g_hid_active) {
        return;
    }

    /* Mode `0x31`: build 362B NFC/MCU report and enqueue 6 Full-Speed chunks (64*5 + 42) */
    if (g_sw_usb.report_mode == 0x31U) {
        uint32_t now = br23_millis();
        if ((uint32_t)(now - g_last_31_ms) < 16U) {
            return;
        }
        local_irq_disable();
        uint8_t free_n = ns_queue_free_slots();
        local_irq_enable();
        if (free_n < 6U) {
            return;
        }
        g_last_31_ms      = now;
        g_prev_sent_kr_04 = 0U;

        static uint8_t rpt31[SWITCH1_REPORT31_LEN];
        switch1_proto_build_report31(&g_sw_usb, st, rpt31, now);

        local_irq_disable();
        uint16_t off = 0U;
        while (off < SWITCH1_REPORT31_LEN) {
            uint16_t rem = (uint16_t)(SWITCH1_REPORT31_LEN - off);
            uint8_t  clen = (rem > 64U) ? 64U : (uint8_t)rem;
            ns_queue_push_len(&rpt31[off], clen);
            off = (uint16_t)(off + clen);
        }
        local_irq_enable();
        return;
    }

    uint8_t rpt[64];
    if (g_sw_usb.report_mode == 0x3FU) {
        for (uint32_t i = 0U; i < sizeof(rpt); i++) {
            rpt[i] = 0U;
        }
        switch1_proto_build_report3f(st, rpt);
    } else {
        switch1_proto_build_report30(&g_sw_usb, st, rpt, 64U);
    }
    if (usb_core_ep_tx(NS_EP_IN, rpt, sizeof(rpt))) {
        g_prev_sent_kr_04 = 0U;
    }
}

uint8_t usb_switch1_is_hid_active(void)
{
    return g_hid_active;
}

uint8_t usb_switch1_is_imu_enabled(void)
{
    return g_sw_usb.imu_enabled;
}

uint8_t usb_switch1_get_led_mask(void)
{
    return g_sw_usb.led_mask;
}

uint8_t usb_switch1_get_home_led(void)
{
    return g_sw_usb.home_led_on;
}

int usb_switch1_consume_rumble(uint8_t out8[8])
{
    return switch1_proto_consume_rumble(&g_sw_usb, out8);
}

int usb_switch1_consume_dock_mac(uint8_t mac_out[6])
{
    return switch1_proto_consume_dock_mac(&g_sw_usb, mac_out);
}

void usb_switch1_set_colors(const uint8_t colors13[13])
{
    switch1_proto_set_colors(&g_sw_usb, colors13);
}

int usb_switch1_consume_colors(uint8_t out13[13])
{
    return switch1_proto_consume_colors(&g_sw_usb, out13);
}

void usb_switch1_set_user_cal(const uint8_t stick22[22], const uint8_t imu26[26])
{
    switch1_proto_set_user_cal(&g_sw_usb, stick22, imu26);
}

int usb_switch1_consume_user_cal(uint8_t stick22_out[22], uint8_t imu26_out[26])
{
    return switch1_proto_consume_user_cal(&g_sw_usb, stick22_out, imu26_out);
}
