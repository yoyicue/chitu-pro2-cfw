/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * USB Full-Speed CDC-ACM Virtual Serial Console Profile (VID 0x1209 / PID 0x5242)
 * built on top of pluggable usb_core.
 *
 * Endpoints:
 *   EP1 IN  0x81 : CDC ACM Notification (Interrupt, 8B)
 *   EP2 OUT 0x02 : CDC Data RX (Bulk, 64B)
 *   EP3 IN  0x83 : CDC Data TX (Bulk, 64B)
 */
#include <stdint.h>
#include "board_cfg.h"
#include "br23_irq.h"
#include "usb_core.h"
#include "usb_cdc.h"

#define CDC_REQ_SET_LINE_CODING        0x20U
#define CDC_REQ_GET_LINE_CODING        0x21U
#define CDC_REQ_SET_CONTROL_LINE_STATE 0x22U

#define CDC_EP_INT_IN   1U
#define CDC_EP_BULK_OUT 2U
#define CDC_EP_BULK_IN  3U

#define CDC_RX_RING_SIZE 256U
#define CDC_TX_RING_SIZE 2048U

static const uint8_t g_cdc_desc_device[18] = {
    18, 0x01,               /* bLength, DEVICE */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0xEF, 0x02, 0x01,       /* Misc / Common Class / IAD */
    64,                     /* bMaxPacketSize0 */
    0x09, 0x12,             /* idVendor  0x1209 */
    0x42, 0x52,             /* idProduct 0x5242 */
    0x30, 0x00,             /* bcdDevice 0.30 (M1) */
    1, 2, 3,
    1
};

static const uint8_t g_cdc_desc_config[75] = {
    /* Configuration Descriptor (9B) */
    9, 0x02, 75, 0,
    2, 1, 0, 0x80, 250,

    /* Interface Association Descriptor (8B) */
    8, 0x0B, 0, 2, 0x02, 0x02, 0x01, 0,

    /* Interface 0: CDC Communication Control (9B) */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01,  /* Header */
    5, 0x24, 0x01, 0x00, 1,     /* Call Mgmt */
    4, 0x24, 0x02, 0x02,        /* ACM */
    5, 0x24, 0x06, 0, 1,        /* Union */
    7, 0x05, 0x81, 0x03, 8, 0, 16,

    /* Interface 1: CDC Data (9B) */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    7, 0x05, 0x02, 0x02, 64, 0, 0,
    7, 0x05, 0x83, 0x02, 64, 0, 0
};

static uint8_t           g_rx_ring[CDC_RX_RING_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;

static uint8_t           g_tx_ring[CDC_TX_RING_SIZE];
static volatile uint16_t g_tx_head;
static volatile uint16_t g_tx_tail;
static volatile uint8_t  g_tx_need_zlp;
static volatile uint8_t  g_dtr;

static uint8_t g_line_coding[7] = {
    0x00, 0xC2, 0x01, 0x00, /* 115200 baud LE */
    0x00,                   /* 1 stop bit */
    0x00,                   /* no parity */
    0x08                    /* 8 data bits */
};

static void cdc_kick_tx_locked(void)
{
    if (!usb_core_is_configured() || usb_core_ep_tx_busy(CDC_EP_BULK_IN)) {
        return;
    }

    uint16_t avail = (uint16_t)(g_tx_head - g_tx_tail);
    if (avail == 0U) {
        if (g_tx_need_zlp) {
            g_tx_need_zlp = 0U;
            (void)usb_core_ep_tx_locked(CDC_EP_BULK_IN, 0, 0U);
        }
        return;
    }

    uint8_t  pkt[64];
    uint16_t n = (avail > 64U) ? 64U : avail;
    uint16_t tail = g_tx_tail;
    for (uint16_t i = 0; i < n; i++) {
        pkt[i] = g_tx_ring[(tail + i) & (CDC_TX_RING_SIZE - 1U)];
    }
    g_tx_tail = (uint16_t)(tail + n);
    g_tx_need_zlp = (n == 64U && g_tx_head == g_tx_tail) ? 1U : 0U;
    (void)usb_core_ep_tx_locked(CDC_EP_BULK_IN, pkt, n);
}

static void cdc_on_reset(void)
{
    g_dtr         = 0U;
    g_tx_need_zlp = 0U;
}

static void cdc_on_configured(uint8_t cfg)
{
    (void)cfg;
    g_tx_need_zlp = 0U;
    usb_core_ep_config_in(CDC_EP_INT_IN, 0U);
    usb_core_ep_config_out(CDC_EP_BULK_OUT, 1U);
    usb_core_ep_config_in(CDC_EP_BULK_IN, 1U);
}

static int cdc_on_ep0_setup(const usb_setup_pkt_t *req)
{
    if ((req->bmRequestType & 0x60U) != 0x20U) {
        return 0;
    }
    switch (req->bRequest) {
    case CDC_REQ_SET_LINE_CODING:
        if (req->wLength == 7U) {
            usb_core_ep0_recv(g_line_coding, 7U, 0);
            return 1;
        }
        return 0;
    case CDC_REQ_GET_LINE_CODING:
        usb_core_ep0_send(g_line_coding, sizeof(g_line_coding), req->wLength);
        return 1;
    case CDC_REQ_SET_CONTROL_LINE_STATE:
        g_dtr = (uint8_t)(req->wValue & 0x01U);
        usb_core_ep0_ack();
        return 1;
    default:
        return 0;
    }
}

static void cdc_on_ep_tx_done(uint8_t ep)
{
    if (ep == CDC_EP_BULK_IN) {
        cdc_kick_tx_locked();
    }
}

static void cdc_on_ep_rx(uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (ep != CDC_EP_BULK_OUT) {
        return;
    }
    uint16_t head = g_rx_head;
    for (uint16_t i = 0; i < len; i++) {
        if ((uint16_t)(head - g_rx_tail) < CDC_RX_RING_SIZE) {
            g_rx_ring[head & (CDC_RX_RING_SIZE - 1U)] = data[i];
            head++;
        }
    }
    g_rx_head = head;
}

static const usb_profile_t g_cdc_profile = {
    .name               = "CDC",
    .dev_desc           = g_cdc_desc_device,
    .cfg_desc           = g_cdc_desc_config,
    .cfg_desc_len       = sizeof(g_cdc_desc_config),
    .hid_desc           = 0,
    .hid_desc_len       = 0,
    .hid_report_desc    = 0,
    .hid_report_desc_len = 0,
    .str_mfg            = "CHITU-PRO2-CFW",
    .str_prod           = "CHITU " BOARD_NAME " CDC",
    .str_serial_default = 0, /* use dynamic CHITU-<MAC> */
    .ms_os_vendor_code  = 0,
    .ms_os_compat_desc  = 0,
    .ms_os_compat_len   = 0,
    .on_reset           = cdc_on_reset,
    .on_suspend         = 0,
    .on_configured      = cdc_on_configured,
    .on_set_interface   = 0,
    .on_ep0_setup       = cdc_on_ep0_setup,
    .on_ep_tx_done      = cdc_on_ep_tx_done,
    .on_ep_rx           = cdc_on_ep_rx,
};

const usb_profile_t *usb_cdc_profile(void)
{
    return &g_cdc_profile;
}

void usb_cdc_set_serial(const char *serial)
{
    usb_core_set_serial(serial);
}

void usb_cdc_init(void)
{
    g_rx_head     = 0U;
    g_rx_tail     = 0U;
    g_tx_head     = 0U;
    g_tx_tail     = 0U;
    g_tx_need_zlp = 0U;
    g_dtr         = 0U;
    usb_core_start(&g_cdc_profile);
}

void usb_cdc_deinit(void)
{
    g_dtr = 0U;
    usb_core_stop();
}

int usb_cdc_is_configured(void)
{
    return (usb_core_active_profile() == &g_cdc_profile) && usb_core_is_configured();
}

int usb_cdc_dtr_active(void)
{
    return usb_cdc_is_configured() && (g_dtr != 0U);
}

uint32_t usb_cdc_tx_write(const void *data, uint32_t len)
{
    if (usb_core_active_profile() != &g_cdc_profile) {
        return 0U;
    }
    const uint8_t *src = (const uint8_t *)data;
    uint32_t written = 0U;

    local_irq_disable();
    uint16_t head = g_tx_head;
    for (uint32_t i = 0; i < len; i++) {
        if ((uint16_t)(head - g_tx_tail) >= CDC_TX_RING_SIZE) {
            break;
        }
        g_tx_ring[head & (CDC_TX_RING_SIZE - 1U)] = src[i];
        head++;
        written++;
    }
    g_tx_head = head;
    cdc_kick_tx_locked();
    local_irq_enable();
    return written;
}

static void cdc_write_all_bounded(const uint8_t *src, uint32_t len, uint32_t max_wait_ms)
{
    uint32_t off   = 0U;
    uint32_t start = br23_millis();
    while (off < len) {
        uint32_t n = usb_cdc_tx_write(&src[off], len - off);
        if (n > 0U) {
            off  += n;
            start = br23_millis();
            continue;
        }
        if (!usb_cdc_is_configured() || (uint32_t)(br23_millis() - start) >= max_wait_ms) {
            break;
        }
    }
}

void usb_cdc_putc(char c)
{
    cdc_write_all_bounded((const uint8_t *)&c, 1U, 40U);
}

void usb_cdc_puts(const char *s)
{
    uint32_t len = 0U;
    while (s[len] != '\0') {
        len++;
    }
    if (len > 0U) {
        cdc_write_all_bounded((const uint8_t *)s, len, 40U);
    }
}

void usb_cdc_flush(uint32_t timeout_ms)
{
    uint32_t start = br23_millis();
    while ((uint32_t)(br23_millis() - start) < timeout_ms) {
        if (!usb_cdc_is_configured()) {
            return;
        }
        if (g_tx_head == g_tx_tail && !usb_core_ep_tx_busy(CDC_EP_BULK_IN) && !g_tx_need_zlp) {
            return;
        }
    }
}

uint32_t usb_cdc_rx_available(void)
{
    return (uint16_t)(g_rx_head - g_rx_tail);
}

int usb_cdc_rx_getc(void)
{
    if (g_rx_head == g_rx_tail) {
        return -1;
    }
    local_irq_disable();
    int ch = -1;
    if (g_rx_head != g_rx_tail) {
        ch = (int)g_rx_ring[g_rx_tail & (CDC_RX_RING_SIZE - 1U)];
        g_rx_tail++;
    }
    local_irq_enable();
    return ch;
}

void usb_cdc_get_stats(usb_cdc_stats_t *out)
{
    if (out == 0) {
        return;
    }
    usb_core_stats_t s;
    usb_core_get_stats(&s);
    out->irq_count     = s.irq_count;
    out->reset_count   = s.reset_count;
    out->setup_count   = s.setup_count;
    out->suspend_count = s.suspend_count;
    out->rx_bytes      = s.rx_bytes;
    out->tx_bytes      = s.tx_bytes;
    out->dev_addr      = s.dev_addr;
    out->configured    = s.configured;
    out->dtr           = g_dtr;
}
