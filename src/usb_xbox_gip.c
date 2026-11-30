/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Xbox Series X|S GIP USB Profile (VID 0x045E / PID 0x0B12, MS-GIPUSB).
 *
 * Matches:
 *   - macOS XboxGamepad.dext (XboxSeriesXDevice bDeviceClass=0xFF + XboxSeriesXGamepad FF/47)
 *   - Linux xpad (045e:0b12, MAP_SHARE_BUTTON | MAP_SHARE_OFFSET) / xone
 *   - Android Vendor_045e_Product_0b12.kl
 *   - Windows xboxgip via MS OS 1.0 Extended Compat ID ("XGIP10")
 *
 * Note: Intended for PC / macOS / Linux / Android hosts (Xbox consoles require
 * Microsoft's proprietary authentication coprocessor).
 *
 * Endpoints:
 *   EP2 OUT (0x02): Interrupt 64B, 4ms
 *   EP2 IN  (0x82): Interrupt 64B, 4ms (Alt 0) / 2ms (Alt 1)
 */
#include <stdint.h>
#include "br23_irq.h"
#include "gp_state.h"
#include "usb_core.h"
#include "usb_xbox_gip.h"

#define GIP_EP_OUT 2U
#define GIP_EP_IN  2U

/* GIP Command IDs (MS-GIPUSB) */
#define GIP_CMD_ACK             0x01U
#define GIP_CMD_ARRIVAL         0x02U
#define GIP_CMD_STATUS          0x03U
#define GIP_CMD_METADATA        0x04U
#define GIP_CMD_POWER           0x05U
#define GIP_CMD_AUTHENTICATE    0x06U
#define GIP_CMD_GUIDE_BTN       0x07U
#define GIP_CMD_RUMBLE          0x09U
#define GIP_CMD_LED             0x0AU
#define GIP_CMD_SERIAL          0x1EU
#define GIP_CMD_INPUT           0x20U

#define GIP_OPT_ACK             0x10U
#define GIP_OPT_INTERNAL        0x20U
#define GIP_OPT_CHUNK_START     0x40U
#define GIP_OPT_CHUNKED         0x80U

#define GIP_MAX_CHUNK_SIZE      58U /* 64B USB packet - 6B fragmented GIP header */

/* MS-GIPUSB Gamepad Metadata Descriptor (182 bytes, returned for 0x04 Identify/Metadata).
 * Declares "Windows.Xbox.Input.Gamepad", standard Controller/Gamepad/Navigation interface GUIDs,
 * 0x20 Gamepad Input (up to 44B Series payload with Share button), and 0x09 Vibration (60B).
 * Required by Windows 10/11 dc1-controller.sys / xboxgip.sys to spawn the XInput child device. */
static const uint8_t g_gip_metadata_desc[180] = {
    /* Metadata header: device block at 0x10, format 1.0, total 180 (0x00B4) bytes */
    0x10, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB4, 0x00,
    /* Device block: size 0x75, fw/hw/cmd_d2h/cmd_h2d/class/iface offsets, reserved */
    0x75, 0x00, 0x16, 0x00, 0x1B, 0x00, 0x1C, 0x00,
    0x22, 0x00, 0x27, 0x00, 0x44, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    /* Supported firmware: 1 entry (1.2), 0 hardware filters */
    0x01, 0x01, 0x00, 0x02, 0x00, 0x00,
    /* System commands: D2H (5: 01,02,03,04,07 — no 0x06), H2D (4: 01,04,05,0A — no 0x06) */
    0x05, 0x01, 0x02, 0x03, 0x04, 0x07,
    0x04, 0x01, 0x04, 0x05, 0x0A,
    /* 1 class name: "Windows.Xbox.Input.Gamepad" (26 UTF-8 bytes) */
    0x01, 0x1A, 0x00, 0x57, 0x69, 0x6E, 0x64, 0x6F,
    0x77, 0x73, 0x2E, 0x58, 0x62, 0x6F, 0x78, 0x2E,
    0x49, 0x6E, 0x70, 0x75, 0x74, 0x2E, 0x47, 0x61,
    0x6D, 0x65, 0x70, 0x61, 0x64,
    /* 3 interface GUIDs: Controller, Gamepad, Navigation (wire byte order) */
    0x03, 0x56, 0xFF, 0x76, 0x97, 0xFD, 0x9B, 0x81,
    0x45, 0xAD, 0x45, 0xB6, 0x45, 0xBB, 0xA5, 0x26,
    0xD6, 0x2C, 0x40, 0x2E, 0x08, 0xDF, 0x07, 0xE1,
    0x45, 0xA5, 0xAB, 0xA3, 0x12, 0x7A, 0xF1, 0x97,
    0xB5, 0xE7, 0x1F, 0xF3, 0xB8, 0x86, 0x73, 0xE9,
    0x40, 0xA9, 0xF8, 0x2F, 0x21, 0x26, 0x3A, 0xCF,
    0xB7,
    /* 2 message descriptors */
    0x02,
    /* 0x20 input: 14-byte (0x0E) standard Xbox gamepad core, upstream */
    0x17, 0x00, 0x20, 0x0E, 0x00, 0x01, 0x00, 0x10,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    /* 0x09 vibration: up to 60 bytes (0x3C), downstream */
    0x17, 0x00, 0x09, 0x3C, 0x00, 0x01, 0x00, 0x08,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

/* Exact genuine 045E:0B12 Device Descriptor (18B) */
static const uint8_t g_gip_desc_device[18] = {
    18, 0x01,               /* bLength, DEVICE */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0xFF, 0x47, 0xD0,       /* Vendor-specific / GIP */
    64,                     /* bMaxPacketSize0 */
    0x5E, 0x04,             /* idVendor  0x045E (Microsoft) */
    0x12, 0x0B,             /* idProduct 0x0B12 (Xbox Series X|S) */
    0x01, 0x05,             /* bcdDevice 5.01 */
    1, 2, 3,
    1
};

/* Interface 0 (Alt 0 + Alt 1) GIP Interrupt endpoints (55B).
 * Mutable in RAM so `0x84/08` poll_rate_hz dynamically updates IN bInterval (1/2/4/8 ms). */
static uint8_t g_gip_desc_config[55] = {
    /* Configuration Descriptor (9B) */
    9, 0x02, 55, 0,
    1, 1, 0, 0xA0, 250,     /* 1 interface, Bus-powered + Remote Wakeup, 500 mA */

    /* Interface 0 Alt 0: FF/47/D0, 2 Interrupt EPs (9B + 14B) */
    9, 0x04, 0, 0, 2, 0xFF, 0x47, 0xD0, 0,
    7, 0x05, 0x02, 0x03, 64, 0, 8,  /* EP2 OUT 64B, 8ms */
    7, 0x05, 0x82, 0x03, 64, 0, 1,  /* EP2 IN  64B, 1ms (1000 Hz default, matches stock 0.22) */

    /* Interface 0 Alt 1: FF/47/D0, 2 Interrupt EPs (9B + 14B) */
    9, 0x04, 0, 1, 2, 0xFF, 0x47, 0xD0, 0,
    7, 0x05, 0x02, 0x03, 64, 0, 8,  /* EP2 OUT 64B, 8ms */
    7, 0x05, 0x82, 0x03, 64, 0, 1   /* EP2 IN  64B, 1ms */
};

static uint8_t g_gip_poll_ms = 1U;

/* Windows MS OS 1.0 Extended Compat ID Descriptor -> "XGIP10" */
static const uint8_t g_gip_ms_compat[40] = {
    40, 0, 0, 0,
    0x00, 0x01,
    0x04, 0x00,
    0x01,
    0, 0, 0, 0, 0, 0, 0,
    0x00,
    0x01,
    'X', 'G', 'I', 'P', '1', '0', 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0
};

/* Small TX reply queue (for ACKs / Guide button / Serial replies) */
#define GIP_Q_SIZE 4U
static uint8_t           g_q_buf[GIP_Q_SIZE][64];
static uint8_t           g_q_len[GIP_Q_SIZE];
static volatile uint8_t  g_q_head;
static volatile uint8_t  g_q_tail;

static uint8_t           g_mac_le[6] = { 0x01, 0x02, 0x03, 0x54, 0x5A, 0xA0 };
static volatile uint8_t  g_gip_active;
static volatile uint8_t  g_gip_seq = 1U;
static volatile uint8_t  g_gip_led_mask = 0x01U;
static volatile uint8_t  g_gip_rumble_l;
static volatile uint8_t  g_gip_rumble_r;
static volatile uint8_t  g_gip_rumble_lt;
static volatile uint8_t  g_gip_rumble_rt;
static volatile uint32_t g_gip_rumble_dur_ms;
static volatile uint8_t  g_gip_rumble_dirty;
static uint8_t           g_prev_guide;
static uint32_t          g_last_announce_ms;
static uint32_t          g_last_keepalive_ms;
static uint8_t           g_gip_last_rpt[48];
static volatile uint8_t  g_gip_last_valid;

/* Chunked 0x04 Metadata Descriptor TX state */
static volatile uint8_t  g_desc_requested;
static volatile uint8_t  g_desc_sending;
static volatile uint8_t  g_desc_wait_ack;
static volatile uint8_t  g_desc_seq;
static volatile uint16_t g_desc_off;
static volatile uint8_t  g_desc_chunk_idx;
static uint32_t          g_desc_ack_ms;

static uint8_t next_seq(void)
{
    uint8_t s = g_gip_seq++;
    if (s == 0U) {
        s = g_gip_seq++;
    }
    return s;
}

static void gip_kick_tx_locked(void)
{
    if (!usb_core_is_configured() || usb_core_ep_tx_busy(GIP_EP_IN)) {
        return;
    }
    if (g_q_tail != g_q_head) {
        uint8_t idx = g_q_tail;
        if (usb_core_ep_tx_locked(GIP_EP_IN, g_q_buf[idx], g_q_len[idx])) {
            g_q_tail = (uint8_t)((idx + 1U) & (GIP_Q_SIZE - 1U));
        }
        return;
    }
    if (g_gip_active && g_gip_last_valid) {
        g_gip_last_rpt[2] = next_seq();
        (void)usb_core_ep_tx_locked(GIP_EP_IN, g_gip_last_rpt, sizeof(g_gip_last_rpt));
    }
}

static void gip_queue_pkt(const uint8_t *pkt, uint8_t len)
{
    uint8_t next = (uint8_t)((g_q_head + 1U) & (GIP_Q_SIZE - 1U));
    if (next == g_q_tail || len > 64U) {
        return;
    }
    for (uint8_t i = 0; i < len; i++) {
        g_q_buf[g_q_head][i] = pkt[i];
    }
    g_q_len[g_q_head] = len;
    g_q_head = next;
    gip_kick_tx_locked();
}

static void gip_on_ep_tx_done(uint8_t ep)
{
    if (ep == GIP_EP_IN) {
        gip_kick_tx_locked();
    }
}

static void gip_queue_ack(uint8_t rx_cmd, uint8_t rx_flags, uint8_t rx_seq, uint8_t rx_len)
{
    uint8_t ack[13];
    for (uint32_t i = 0; i < sizeof(ack); i++) {
        ack[i] = 0U;
    }
    ack[0] = GIP_CMD_ACK;
    ack[1] = GIP_OPT_INTERNAL;
    ack[2] = rx_seq;
    ack[3] = 0x09U; /* 9-byte payload */
    ack[4] = 0x00U;
    ack[5] = rx_cmd;
    ack[6] = (uint8_t)(rx_flags & GIP_OPT_INTERNAL);
    ack[7] = rx_len;
    gip_queue_pkt(ack, sizeof(ack));
}

static void gip_send_announce(void)
{
    /* MS-GIPUSB 0x02 Hello Device / Arrival (32 bytes = 4B hdr + 28B payload) */
    uint8_t pkt[32];
    for (uint32_t i = 0; i < sizeof(pkt); i++) {
        pkt[i] = 0U;
    }
    pkt[0] = GIP_CMD_ARRIVAL;
    pkt[1] = GIP_OPT_INTERNAL;
    pkt[2] = next_seq();
    pkt[3] = 0x1CU; /* 28 bytes */

    /* 8-byte unique Device ID derived from unit MAC */
    pkt[4]  = g_mac_le[0];
    pkt[5]  = g_mac_le[1];
    pkt[6]  = g_mac_le[2];
    pkt[7]  = g_mac_le[3];
    pkt[8]  = g_mac_le[4];
    pkt[9]  = g_mac_le[5];
    pkt[10] = 0x00U;
    pkt[11] = 0x00U;

    /* VID 0x045E, PID 0x0B12 (LE) */
    pkt[12] = 0x5EU; pkt[13] = 0x04U;
    pkt[14] = 0x12U; pkt[15] = 0x0BU;

    /* Firmware version: 1.2.0.0 (4 x u16 LE, matches g_gip_metadata_desc supported_fw 1.2) */
    pkt[16] = 0x01U; pkt[17] = 0x00U;
    pkt[18] = 0x02U; pkt[19] = 0x00U;
    pkt[20] = 0x00U; pkt[21] = 0x00U;
    pkt[22] = 0x00U; pkt[23] = 0x00U;

    /* Hardware version (2B): 1.0 */
    pkt[24] = 0x01U; pkt[25] = 0x00U;
    /* RF version (2B): 1.0, Security version (2B): 0.0 (no auth chip), GIP version (2B): 1.0 */
    pkt[26] = 0x01U; pkt[27] = 0x00U;
    pkt[28] = 0x00U; pkt[29] = 0x00U;
    pkt[30] = 0x01U; pkt[31] = 0x00U;

    (void)usb_core_ep_tx(GIP_EP_IN, pkt, sizeof(pkt));
}

static void gip_start_metadata_tx(uint8_t seq)
{
    g_desc_requested = 1U;
    g_desc_sending   = 1U;
    g_desc_wait_ack  = 0U;
    g_desc_seq       = (seq != 0U) ? seq : next_seq();
    g_desc_off       = 0U;
    g_desc_chunk_idx = 0U;
    g_desc_ack_ms    = 0U;
}

static uint8_t gip_send_next_metadata_chunk(uint32_t now_ms)
{
    if (!g_desc_sending || usb_core_ep_tx_busy(GIP_EP_IN)) {
        return 0U;
    }
    if (g_desc_wait_ack) {
        if (g_desc_ack_ms != 0U && (uint32_t)(now_ms - g_desc_ack_ms) < 500U) {
            return 0U;
        }
        /* Timeout waiting for ACK -> advance rather than wedging */
        g_desc_wait_ack = 0U;
    }

    uint16_t total = (uint16_t)sizeof(g_gip_metadata_desc);
    uint16_t rem   = (g_desc_off < total) ? (uint16_t)(total - g_desc_off) : 0U;
    uint16_t n     = (rem > GIP_MAX_CHUNK_SIZE) ? GIP_MAX_CHUNK_SIZE : rem;

    uint8_t pkt[64];
    uint8_t flags = GIP_OPT_INTERNAL | GIP_OPT_CHUNKED;
    uint8_t is_start = (g_desc_chunk_idx == 0U) ? 1U : 0U;
    uint8_t needs_ack = 0U;
    if (is_start) {
        flags |= GIP_OPT_CHUNK_START | GIP_OPT_ACK;
        needs_ack = 1U;
    } else if (n > 0U && (rem <= GIP_MAX_CHUNK_SIZE || ((g_desc_chunk_idx + 1U) % 5U) == 0U)) {
        flags |= GIP_OPT_ACK;
        needs_ack = 1U;
    }

    uint16_t tlo = is_start ? total : g_desc_off;
    pkt[0] = GIP_CMD_METADATA;
    pkt[1] = flags;
    pkt[2] = g_desc_seq;
    if (n != 0U && tlo < 0x80U) {
        /* Keep fixed 6-byte fragmented header: 2-byte LEB128 length + 1-byte TLO */
        pkt[3] = (uint8_t)(n | 0x80U);
        pkt[4] = 0x00U;
        pkt[5] = (uint8_t)tlo;
    } else {
        /* 1-byte length + 2-byte LEB128 TLO */
        pkt[3] = (uint8_t)n;
        pkt[4] = (uint8_t)((tlo & 0x7FU) | 0x80U);
        pkt[5] = (uint8_t)(tlo >> 7);
    }
    for (uint16_t i = 0; i < n; i++) {
        pkt[6U + i] = g_gip_metadata_desc[g_desc_off + i];
    }

    if (!usb_core_ep_tx(GIP_EP_IN, pkt, (uint16_t)(6U + n))) {
        return 0U;
    }

    g_desc_off = (uint16_t)(g_desc_off + n);
    if (n == 0U) {
        g_desc_sending  = 0U;
        g_desc_wait_ack = 0U;
    } else {
        g_desc_chunk_idx++;
        if (needs_ack) {
            g_desc_wait_ack = 1U;
            g_desc_ack_ms   = now_ms ? now_ms : 1U;
        }
    }
    return 1U;
}

static void gip_on_reset(void)
{
    g_gip_active    = 0U;
    g_gip_seq       = 1U;
    g_q_head        = 0U;
    g_q_tail        = 0U;
    g_prev_guide    = 0U;
    g_gip_led_mask  = 0x01U;
    g_gip_rumble_l      = 0U;
    g_gip_rumble_r      = 0U;
    g_gip_rumble_lt     = 0U;
    g_gip_rumble_rt     = 0U;
    g_gip_rumble_dur_ms = 0U;
    g_gip_rumble_dirty  = 1U;
    g_last_announce_ms  = 0U;
    g_last_keepalive_ms = 0U;
    g_gip_last_valid    = 0U;
    g_desc_requested    = 0U;
    g_desc_sending      = 0U;
    g_desc_wait_ack     = 0U;
    g_desc_off          = 0U;
    g_desc_chunk_idx    = 0U;
    g_desc_ack_ms       = 0U;
}

static void gip_on_suspend(void)
{
    g_gip_rumble_l      = 0U;
    g_gip_rumble_r      = 0U;
    g_gip_rumble_lt     = 0U;
    g_gip_rumble_rt     = 0U;
    g_gip_rumble_dur_ms = 0U;
    g_gip_rumble_dirty  = 1U;
}

static void gip_on_configured(uint8_t cfg)
{
    (void)cfg;
    usb_core_ep_config_out(GIP_EP_OUT, 1U);
    usb_core_ep_config_in(GIP_EP_IN, 1U);
    g_last_announce_ms = 0U; /* trigger immediate Hello/Announce on next tick */
}

static void gip_on_set_interface(uint8_t iface, uint8_t alt)
{
    (void)iface;
    (void)alt;
    /* Re-arm endpoints cleanly if host switches between Alt 0 and Alt 1 */
    usb_core_ep_config_out(GIP_EP_OUT, 1U);
    usb_core_ep_config_in(GIP_EP_IN, 1U);
}

static void gip_on_ep_rx(uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (ep != GIP_EP_OUT || len < 4U) {
        return;
    }

    uint8_t cmd   = data[0];
    uint8_t flags = data[1];
    uint8_t seq   = data[2];
    uint8_t plen  = data[3];

    if (flags & GIP_OPT_ACK) {
        gip_queue_ack(cmd, flags, seq, plen);
    }

    switch (cmd) {
    case GIP_CMD_ACK:
        g_desc_wait_ack = 0U;
        break;

    case GIP_CMD_METADATA:
        /* Windows dc1-controller.sys / xboxgip.sys requests 182B GIP Metadata Descriptor */
        gip_start_metadata_tx(seq);
        break;

    case GIP_CMD_POWER:
        if (len >= 5U) {
            if (data[4] == 0x00U) {
                /* Power ON -> start streaming 0x20 input reports */
                g_gip_active = 1U;
                g_gip_led_mask = 0x01U;
            } else if (data[4] == 0x04U) {
                g_gip_active        = 0U;
                g_gip_led_mask      = 0x00U;
                g_gip_rumble_l      = 0U;
                g_gip_rumble_r      = 0U;
                g_gip_rumble_lt     = 0U;
                g_gip_rumble_rt     = 0U;
                g_gip_rumble_dur_ms = 0U;
                g_gip_rumble_dirty  = 1U;
            }
        }
        break;

    case GIP_CMD_AUTHENTICATE:
        /* Windows PC dc1-controller.sys sends 06 20 seq 02 01 00 -> echo ready back */
        if (len >= 6U && data[4] == 0x01U && data[5] == 0x00U) {
            uint8_t ar[6] = { GIP_CMD_AUTHENTICATE, GIP_OPT_INTERNAL, seq, 0x02U, 0x01U, 0x00U };
            gip_queue_pkt(ar, sizeof(ar));
        }
        g_gip_active = 1U;
        break;

    case GIP_CMD_LED:
        if (len >= 6U) {
            g_gip_led_mask = (data[5] != 0U) ? 0x01U : 0x00U;
        }
        break;

    case GIP_CMD_RUMBLE:
        /* [09 00 seq 09 00 enable_mask lt_mag rt_mag left_mag right_mag on off rep]
         * Note: MS-GIPUSB motor magnitudes are 0..100 (%). Scale to 0..255 for haptics engine. */
        if (len >= 10U) {
            uint8_t mask = data[5];
            uint32_t lt = (mask & 0x08U) ? data[6] : 0U;
            uint32_t rt = (mask & 0x04U) ? data[7] : 0U;
            uint32_t lm = (mask & 0x02U) ? data[8] : 0U;
            uint32_t rm = (mask & 0x01U) ? data[9] : 0U;
            if (lt > 100U) lt = 100U;
            if (rt > 100U) rt = 100U;
            if (lm > 100U) lm = 100U;
            if (rm > 100U) rm = 100U;
            g_gip_rumble_lt = (uint8_t)((lt * 255U) / 100U);
            g_gip_rumble_rt = (uint8_t)((rt * 255U) / 100U);
            g_gip_rumble_l  = (uint8_t)((lm * 255U) / 100U);
            g_gip_rumble_r  = (uint8_t)((rm * 255U) / 100U);

            uint32_t dur = 0U;
            if (len >= 11U && data[10] > 0U) {
                uint32_t on_ms  = (uint32_t)data[10] * 10U;
                uint32_t off_ms = (len >= 12U) ? ((uint32_t)data[11] * 10U) : 0U;
                uint32_t rep    = (len >= 13U) ? ((uint32_t)data[12] + 1U) : 1U;
                dur = on_ms + (on_ms + off_ms) * (rep - 1U);
                if (dur > 5000U) {
                    dur = 5000U;
                }
            }
            g_gip_rumble_dur_ms = dur;
            g_gip_rumble_dirty  = 1U;
        }
        break;

    case GIP_CMD_SERIAL: {
        /* Host requested serial number -> reply with 0x1E + ASCII serial */
        uint8_t rep[22];
        for (uint32_t i = 0; i < sizeof(rep); i++) {
            rep[i] = 0U;
        }
        rep[0] = GIP_CMD_SERIAL;
        rep[1] = GIP_OPT_INTERNAL;
        rep[2] = seq;
        rep[3] = 0x12U; /* 18B payload: 2B hdr + 14B serial + 2B pad */
        rep[4] = 0x04U;
        rep[5] = 0x0EU;
        const char *ser = usb_core_get_serial();
        for (uint32_t i = 0; i < 14U && ser[i] != '\0'; i++) {
            rep[6U + i] = (uint8_t)ser[i];
        }
        gip_queue_pkt(rep, sizeof(rep));
        break;
    }

    default:
        break;
    }
}

static const usb_profile_t g_gip_profile = {
    .name               = "XBOX_GIP",
    .dev_desc           = g_gip_desc_device,
    .cfg_desc           = g_gip_desc_config,
    .cfg_desc_len       = sizeof(g_gip_desc_config),
    .hid_desc           = 0,
    .hid_desc_len       = 0,
    .hid_report_desc    = 0,
    .hid_report_desc_len = 0,
    .str_mfg            = "Microsoft",
    .str_prod           = "Controller",
    .str_serial_default = 0, /* dynamic unit serial */
    .ms_os_vendor_code  = 0x90U,
    .ms_os_compat_desc  = g_gip_ms_compat,
    .ms_os_compat_len   = sizeof(g_gip_ms_compat),
    .on_reset           = gip_on_reset,
    .on_suspend         = gip_on_suspend,
    .on_configured      = gip_on_configured,
    .on_set_interface   = gip_on_set_interface,
    .on_ep0_setup       = 0,
    .on_ep_tx_done      = gip_on_ep_tx_done,
    .on_ep_rx           = gip_on_ep_rx,
};

const usb_profile_t *usb_xbox_gip_profile(void)
{
    return &g_gip_profile;
}

void usb_xbox_gip_set_mac(const uint8_t mac_le[6])
{
    if (mac_le != 0) {
        for (uint32_t i = 0; i < 6U; i++) {
            g_mac_le[i] = mac_le[i];
        }
    }
}

void usb_xbox_gip_set_poll_rate_hz(uint16_t hz)
{
    uint8_t iv = 1U;
    if (hz >= 1000U) {
        iv = 1U;
    } else if (hz >= 500U) {
        iv = 2U;
    } else if (hz >= 250U) {
        iv = 4U;
    } else {
        iv = 8U;
    }
    g_gip_poll_ms        = iv;
    g_gip_desc_config[31] = iv; /* Interface 0 Alt 0 EP2 IN bInterval */
    g_gip_desc_config[54] = iv; /* Interface 0 Alt 1 EP2 IN bInterval */
}

uint8_t usb_xbox_gip_get_poll_interval_ms(void)
{
    return g_gip_poll_ms;
}

void usb_xbox_gip_tick(const gp_state_t *st, uint32_t now_ms)
{
    if (st == 0 || usb_core_active_profile() != &g_gip_profile || !usb_core_is_configured()) {
        return;
    }

    /* 1. Service queued ACKs / replies & chunked 0x04 Metadata Descriptor first */
    if (g_q_tail != g_q_head) {
        if (!usb_core_ep_tx_busy(GIP_EP_IN)) {
            local_irq_disable();
            gip_kick_tx_locked();
            local_irq_enable();
        }
        return;
    }
    if (g_desc_sending) {
        (void)gip_send_next_metadata_chunk(now_ms);
        return;
    }

    /* 2. Before host powers controller on, announce arrival every 500 ms
     *    (suppress once 0x04 Metadata handshake starts, resume after 3 s if stalled) */
    if (!g_gip_active) {
        if (!usb_core_ep_tx_busy(GIP_EP_IN)) {
            uint32_t period = g_desc_requested ? 3000U : 500U;
            if (g_last_announce_ms == 0U || (uint32_t)(now_ms - g_last_announce_ms) >= period) {
                g_last_announce_ms = now_ms ? now_ms : 1U;
                gip_send_announce();
            }
        }
        return;
    }

    /* 2b. Periodic 0x03 Status Keep-Alive every 15 s while active (Windows xboxgip) */
    if (g_last_keepalive_ms == 0U) {
        g_last_keepalive_ms = now_ms ? now_ms : 1U;
    } else if ((uint32_t)(now_ms - g_last_keepalive_ms) >= 15000U) {
        g_last_keepalive_ms = now_ms;
        local_irq_disable();
        uint8_t ka[8] = { GIP_CMD_STATUS, GIP_OPT_INTERNAL, next_seq(), 0x04U, 0x80U, 0x00U, 0x00U, 0x00U };
        gip_queue_pkt(ka, sizeof(ka));
        local_irq_enable();
    }

    /* 2. Queue dedicated 0x07 Guide Button report on press/release edge */
    uint8_t guide = ((st->buttons & GP_BTN_HOME) != 0U) ? 1U : 0U;
    if (guide != g_prev_guide) {
        g_prev_guide = guide;
        local_irq_disable();
        uint8_t gpkt[6] = {
            GIP_CMD_GUIDE_BTN, GIP_OPT_INTERNAL, next_seq(), 0x02U, guide, 0x5BU
        };
        gip_queue_pkt(gpkt, sizeof(gpkt));
        local_irq_enable();
    }

    /* 3. Build 48-byte Series X|S 0x20 Gamepad Input Report w/ Share Button at byte[22]
     *    (len=48 -> Linux xpad MAP_SHARE_OFFSET reads data[48-26] = data[22] & 1). */
    uint8_t rpt[48];
    for (uint32_t i = 0; i < sizeof(rpt); i++) {
        rpt[i] = 0U;
    }
    rpt[0] = GIP_CMD_INPUT;
    rpt[1] = 0x00U;
    rpt[2] = 0x00U; /* stamped inside gip_kick_tx_locked() under IRQ lock */
    rpt[3] = 0x2CU; /* 44-byte Series X|S payload (Share button at rpt[22] for Linux/macOS) */

    /* Byte 4: Menu, View, A(South), B(East), X(West), Y(North) */
    uint8_t b4 = 0U;
    if (st->buttons & GP_BTN_PLUS)  b4 |= (1U << 2); /* Menu */
    if (st->buttons & GP_BTN_MINUS) b4 |= (1U << 3); /* View */
    if (st->buttons & GP_BTN_B)     b4 |= (1U << 4); /* Xbox A (South) */
    if (st->buttons & GP_BTN_A)     b4 |= (1U << 5); /* Xbox B (East) */
    if (st->buttons & GP_BTN_Y)     b4 |= (1U << 6); /* Xbox X (West) */
    if (st->buttons & GP_BTN_X)     b4 |= (1U << 7); /* Xbox Y (North) */
    rpt[4] = b4;

    /* Byte 5: D-Pad + LB/RB + LS/RS */
    uint8_t b5 = 0U;
    uint8_t d = st->dpad;
    if (d == 0U || d == 1U || d == 7U) b5 |= (1U << 0); /* UP */
    if (d == 3U || d == 4U || d == 5U) b5 |= (1U << 1); /* DOWN */
    if (d == 5U || d == 6U || d == 7U) b5 |= (1U << 2); /* LEFT */
    if (d == 1U || d == 2U || d == 3U) b5 |= (1U << 3); /* RIGHT */
    if (st->buttons & GP_BTN_L)        b5 |= (1U << 4); /* LB */
    if (st->buttons & GP_BTN_R)        b5 |= (1U << 5); /* RB */
    if (st->buttons & GP_BTN_LS)       b5 |= (1U << 6); /* LS */
    if (st->buttons & GP_BTN_RS)       b5 |= (1U << 7); /* RS */
    rpt[5] = b5;

    /* Bytes 6..9: 10-bit triggers (0..1023 LE) */
    uint16_t lt = (st->lt > 1023U) ? 1023U : st->lt;
    uint16_t rt = (st->rt > 1023U) ? 1023U : st->rt;
    rpt[6] = (uint8_t)(lt & 0xFFU);
    rpt[7] = (uint8_t)(lt >> 8);
    rpt[8] = (uint8_t)(rt & 0xFFU);
    rpt[9] = (uint8_t)(rt >> 8);

    /* Bytes 10..17: 4 x s16 LE sticks (X right=+, Y up=+) */
    uint16_t lx = (uint16_t)st->lx;
    uint16_t ly = (uint16_t)st->ly;
    uint16_t rx = (uint16_t)st->rx;
    uint16_t ry = (uint16_t)st->ry;
    rpt[10] = (uint8_t)(lx & 0xFFU);
    rpt[11] = (uint8_t)(lx >> 8);
    rpt[12] = (uint8_t)(ly & 0xFFU);
    rpt[13] = (uint8_t)(ly >> 8);
    rpt[14] = (uint8_t)(rx & 0xFFU);
    rpt[15] = (uint8_t)(rx >> 8);
    rpt[16] = (uint8_t)(ry & 0xFFU);
    rpt[17] = (uint8_t)(ry >> 8);

    /* Byte 22: Series X|S Share Button (Capture) */
    if (st->buttons & GP_BTN_CAPTURE) {
        rpt[22] = 0x01U;
    }

    local_irq_disable();
    for (uint32_t i = 0; i < sizeof(rpt); i++) {
        g_gip_last_rpt[i] = rpt[i];
    }
    g_gip_last_valid = 1U;
    gip_kick_tx_locked();
    local_irq_enable();
}

uint8_t usb_xbox_gip_is_active(void)
{
    return g_gip_active;
}

uint8_t usb_xbox_gip_get_led_mask(void)
{
    return g_gip_led_mask;
}

void usb_xbox_gip_get_rumble(uint8_t *left, uint8_t *right, uint8_t *lt, uint8_t *rt)
{
    if (left  != 0) *left  = g_gip_rumble_l;
    if (right != 0) *right = g_gip_rumble_r;
    if (lt    != 0) *lt    = g_gip_rumble_lt;
    if (rt    != 0) *rt    = g_gip_rumble_rt;
}

int usb_xbox_gip_consume_rumble(uint8_t *left, uint8_t *right,
                                uint8_t *lt, uint8_t *rt, uint32_t *dur_ms)
{
    if (!g_gip_rumble_dirty) {
        return 0;
    }
    local_irq_disable();
    if (left   != 0) *left   = g_gip_rumble_l;
    if (right  != 0) *right  = g_gip_rumble_r;
    if (lt     != 0) *lt     = g_gip_rumble_lt;
    if (rt     != 0) *rt     = g_gip_rumble_rt;
    if (dur_ms != 0) *dur_ms = g_gip_rumble_dur_ms;
    g_gip_rumble_dirty = 0U;
    local_irq_enable();
    return 1;
}
