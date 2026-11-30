/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Xbox 360 Controller USB Profile (VID 0x045E / PID 0x028E).
 *
 * Matches:
 *   - macOS XboxGamepad.dext (Xbox360Device bDeviceClass=0xFF + Xbox360Gamepad FF/5D/01)
 *   - Linux xpad / Android Vendor_045e_Product_028e.kl
 *   - Windows XUSB via MS OS 1.0 Extended Compat ID ("XUSB10")
 *
 * Endpoints:
 *   EP1 IN  (0x81): Interrupt 32B, 4ms (20B XInput report)
 *   EP1 OUT (0x01): Interrupt 32B, 8ms (LED 01 03 xx & Rumble 00 08 00 L R)
 */
#include <stdint.h>
#include "br23_irq.h"
#include "gp_state.h"
#include "usb_core.h"
#include "usb_xbox360.h"

#define X360_EP_IN  1U
#define X360_EP_OUT 1U

static const uint8_t g_x360_desc_device[18] = {
    18, 0x01,               /* bLength, DEVICE */
    0x00, 0x02,             /* bcdUSB 2.00 */
    0xFF, 0xFF, 0xFF,       /* Vendor-specific (matches Xbox360Device bDeviceClass=0xFF) */
    64,                     /* bMaxPacketSize0 */
    0x5E, 0x04,             /* idVendor  0x045E (Microsoft) */
    0x8E, 0x02,             /* idProduct 0x028E (Xbox 360 Controller) */
    0x14, 0x01,             /* bcdDevice 1.14 */
    1, 2, 3,
    1
};

static uint8_t g_x360_desc_config[49] = {
    /* Configuration Descriptor (9B) */
    9, 0x02, 49, 0,
    1, 1, 0, 0xA0, 250,     /* 1 interface, Bus-powered + Remote Wakeup, 500 mA */

    /* Interface 0: XUSB Gamepad FF/5D/01 (9B) */
    9, 0x04, 0, 0, 2, 0xFF, 0x5D, 0x01, 0,

    /* Genuine Xbox 360 XUSB Class Descriptor 0x21 (17B: IN 0x81 20B, OUT 0x01 8B) */
    17, 0x21, 0x00, 0x01, 0x01, 0x25,
    0x81, 0x14, 0x00, 0x00, 0x00, 0x00, 0x13,
    0x01, 0x08, 0x00, 0x00,

    /* EP1 IN (0x81): Interrupt 32B, 1ms (1000 Hz default, mutable via poll_rate_hz) (7B) */
    7, 0x05, 0x81, 0x03, 32, 0, 1,

    /* EP1 OUT (0x01): Interrupt 32B, 8ms (7B) */
    7, 0x05, 0x01, 0x03, 32, 0, 8
};

static uint8_t g_x360_poll_ms = 1U;

/* Windows MS OS 1.0 Extended Compat ID Descriptor -> "XUSB10" */
static const uint8_t g_x360_ms_compat[40] = {
    40, 0, 0, 0,            /* dwLength = 40 */
    0x00, 0x01,             /* bcdVersion = 1.00 */
    0x04, 0x00,             /* wIndex = Extended Compat ID */
    0x01,                   /* bCount = 1 */
    0, 0, 0, 0, 0, 0, 0,    /* Reserved */
    0x00,                   /* bFirstInterfaceNumber */
    0x01,                   /* Reserved */
    'X', 'U', 'S', 'B', '1', '0', 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0
};

/* XInput GET_CAPABILITIES responses (bmRequestType=0xC1, bRequest=0x01) */
static const uint8_t g_x360_cap_0100[20] = {
    0x00, 0x14, 0xFF, 0xF7, 0xFF, 0xFF,
    0xC0, 0xFF, 0xC0, 0xFF, 0xC0, 0xFF, 0xC0, 0xFF,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
static const uint8_t g_x360_cap_0000[8] = {
    0x00, 0x08, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00
};

static volatile uint8_t g_x360_led_mask = 0x01U; /* P1 default */
static volatile uint8_t g_x360_rumble_l;
static volatile uint8_t g_x360_rumble_r;
static volatile uint8_t g_x360_rumble_dirty;
static uint8_t          g_x360_last_rpt[20];
static volatile uint8_t g_x360_last_valid;

static void x360_kick_tx_locked(void)
{
    if (g_x360_last_valid && usb_core_is_configured() && !usb_core_ep_tx_busy(X360_EP_IN)) {
        (void)usb_core_ep_tx_locked(X360_EP_IN, g_x360_last_rpt, sizeof(g_x360_last_rpt));
    }
}

static void x360_on_ep_tx_done(uint8_t ep)
{
    if (ep == X360_EP_IN) {
        x360_kick_tx_locked();
    }
}

static void x360_on_reset(void)
{
    g_x360_led_mask     = 0x01U;
    g_x360_rumble_l     = 0U;
    g_x360_rumble_r     = 0U;
    g_x360_rumble_dirty = 1U;
    g_x360_last_valid   = 0U;
}

static void x360_on_suspend(void)
{
    g_x360_rumble_l     = 0U;
    g_x360_rumble_r     = 0U;
    g_x360_rumble_dirty = 1U;
}

static void x360_on_configured(uint8_t cfg)
{
    (void)cfg;
    usb_core_ep_config_in(X360_EP_IN, 1U);
    usb_core_ep_config_out(X360_EP_OUT, 1U);
}

static int x360_on_ep0_setup(const usb_setup_pkt_t *req)
{
    if (req->bmRequestType == 0xC1U && req->bRequest == 0x01U) {
        if (req->wValue == 0x0100U) {
            usb_core_ep0_send(g_x360_cap_0100, sizeof(g_x360_cap_0100), req->wLength);
            return 1;
        }
        if (req->wValue == 0x0000U) {
            usb_core_ep0_send(g_x360_cap_0000, sizeof(g_x360_cap_0000), req->wLength);
            return 1;
        }
    }
    return 0;
}

static void x360_on_ep_rx(uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (ep != X360_EP_OUT || len < 3U) {
        return;
    }

    if (data[0] == 0x01U && data[1] == 0x03U) {
        /* Host LED command */
        switch (data[2]) {
        case 0x00U: g_x360_led_mask = 0x00U; break;
        case 0x02U:
        case 0x06U: g_x360_led_mask = 0x01U; break;
        case 0x03U:
        case 0x07U: g_x360_led_mask = 0x02U; break;
        case 0x04U:
        case 0x08U: g_x360_led_mask = 0x04U; break;
        case 0x05U:
        case 0x09U: g_x360_led_mask = 0x08U; break;
        default:    g_x360_led_mask = 0x0FU; break;
        }
    } else if (data[0] == 0x00U && data[1] == 0x08U && len >= 5U) {
        /* Host Rumble command: [00 08 00 big_motor small_motor 00 00 00] */
        g_x360_rumble_l     = data[3];
        g_x360_rumble_r     = data[4];
        g_x360_rumble_dirty = 1U;
    }
}

static const usb_profile_t g_x360_profile = {
    .name               = "XBOX360",
    .dev_desc           = g_x360_desc_device,
    .cfg_desc           = g_x360_desc_config,
    .cfg_desc_len       = sizeof(g_x360_desc_config),
    .hid_desc           = 0,
    .hid_desc_len       = 0,
    .hid_report_desc    = 0,
    .hid_report_desc_len = 0,
    .str_mfg            = "Microsoft Corporation",
    .str_prod           = "Controller",
    .str_serial_default = 0, /* dynamic unit serial */
    .ms_os_vendor_code  = 0x90U,
    .ms_os_compat_desc  = g_x360_ms_compat,
    .ms_os_compat_len   = sizeof(g_x360_ms_compat),
    .on_reset           = x360_on_reset,
    .on_suspend         = x360_on_suspend,
    .on_configured      = x360_on_configured,
    .on_set_interface   = 0,
    .on_ep0_setup       = x360_on_ep0_setup,
    .on_ep_tx_done      = x360_on_ep_tx_done,
    .on_ep_rx           = x360_on_ep_rx,
};

const usb_profile_t *usb_xbox360_profile(void)
{
    return &g_x360_profile;
}

void usb_xbox360_set_poll_rate_hz(uint16_t hz)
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
    g_x360_poll_ms         = iv;
    g_x360_desc_config[41] = iv; /* EP1 IN (0x81) bInterval */
}

uint8_t usb_xbox360_get_poll_interval_ms(void)
{
    return g_x360_poll_ms;
}

void usb_xbox360_tick(const gp_state_t *st)
{
    if (st == 0 || usb_core_active_profile() != &g_x360_profile || !usb_core_is_configured()) {
        return;
    }

    uint8_t rpt[20];
    for (uint32_t i = 0; i < sizeof(rpt); i++) {
        rpt[i] = 0U;
    }
    rpt[0] = 0x00U;
    rpt[1] = 0x14U; /* 20 bytes */

    /* Byte 2: D-Pad + Start/Back + LS/RS */
    uint8_t b2 = 0U;
    uint8_t d = st->dpad;
    if (d == 0U || d == 1U || d == 7U) b2 |= (1U << 0); /* UP */
    if (d == 3U || d == 4U || d == 5U) b2 |= (1U << 1); /* DOWN */
    if (d == 5U || d == 6U || d == 7U) b2 |= (1U << 2); /* LEFT */
    if (d == 1U || d == 2U || d == 3U) b2 |= (1U << 3); /* RIGHT */
    if (st->buttons & GP_BTN_PLUS)     b2 |= (1U << 4); /* START */
    if (st->buttons & GP_BTN_MINUS)    b2 |= (1U << 5); /* BACK */
    if (st->buttons & GP_BTN_LS)       b2 |= (1U << 6); /* LS */
    if (st->buttons & GP_BTN_RS)       b2 |= (1U << 7); /* RS */
    rpt[2] = b2;

    /* Byte 3: LB/RB/Guide + Positional Xbox ABXY (B=South->A, A=East->B, Y=West->X, X=North->Y) */
    uint8_t b3 = 0U;
    if (st->buttons & GP_BTN_L)    b3 |= (1U << 0); /* LB */
    if (st->buttons & GP_BTN_R)    b3 |= (1U << 1); /* RB */
    if (st->buttons & GP_BTN_HOME) b3 |= (1U << 2); /* GUIDE */
    if (st->buttons & GP_BTN_B)    b3 |= (1U << 4); /* Xbox A (South) */
    if (st->buttons & GP_BTN_A)    b3 |= (1U << 5); /* Xbox B (East) */
    if (st->buttons & GP_BTN_Y)    b3 |= (1U << 6); /* Xbox X (West) */
    if (st->buttons & GP_BTN_X)    b3 |= (1U << 7); /* Xbox Y (North) */
    rpt[3] = b3;

    /* Bytes 4..5: 8-bit triggers */
    rpt[4] = (uint8_t)(st->lt >> 2);
    rpt[5] = (uint8_t)(st->rt >> 2);

    /* Bytes 6..13: 4 x s16 LE sticks (X right=+, Y up=+) */
    uint16_t lx = (uint16_t)st->lx;
    uint16_t ly = (uint16_t)st->ly;
    uint16_t rx = (uint16_t)st->rx;
    uint16_t ry = (uint16_t)st->ry;
    rpt[6]  = (uint8_t)(lx & 0xFFU);
    rpt[7]  = (uint8_t)(lx >> 8);
    rpt[8]  = (uint8_t)(ly & 0xFFU);
    rpt[9]  = (uint8_t)(ly >> 8);
    rpt[10] = (uint8_t)(rx & 0xFFU);
    rpt[11] = (uint8_t)(rx >> 8);
    rpt[12] = (uint8_t)(ry & 0xFFU);
    rpt[13] = (uint8_t)(ry >> 8);

    local_irq_disable();
    for (uint32_t i = 0; i < sizeof(rpt); i++) {
        g_x360_last_rpt[i] = rpt[i];
    }
    g_x360_last_valid = 1U;
    x360_kick_tx_locked();
    local_irq_enable();
}

uint8_t usb_xbox360_get_led_mask(void)
{
    return g_x360_led_mask;
}

void usb_xbox360_get_rumble(uint8_t *left_big, uint8_t *right_small)
{
    if (left_big != 0)    *left_big    = g_x360_rumble_l;
    if (right_small != 0) *right_small = g_x360_rumble_r;
}

int usb_xbox360_consume_rumble(uint8_t *left_big, uint8_t *right_small)
{
    if (!g_x360_rumble_dirty) {
        return 0;
    }
    local_irq_disable();
    if (left_big != 0)    *left_big    = g_x360_rumble_l;
    if (right_small != 0) *right_small = g_x360_rumble_r;
    g_x360_rumble_dirty = 0U;
    local_irq_enable();
    return 1;
}
