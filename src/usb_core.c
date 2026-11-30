/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal JieLi BR23 (AC6951C) Pluggable Full-Speed USB Device SIE Core.
 *
 * Hardware register sequences verified against BR23 MaskROM rom.lst
 * (usb_phy.c / msd.c) and live Pro2-HD Unit 1 silicon.
 */
#include <stdint.h>
#include "asm/br23.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "usb_core.h"

/* ---- BR23 Mentor-style Full-Speed USB (MUSB) indirect register indices ---- */
#define MUSB_FADDR          0x00U
#define MUSB_POWER          0x01U
#define MUSB_INTRTX1        0x02U
#define MUSB_INTRTX2        0x03U
#define MUSB_INTRRX1        0x04U
#define MUSB_INTRRX2        0x05U
#define MUSB_INTRUSB        0x06U
#define MUSB_INTRTX1E       0x07U
#define MUSB_INTRTX2E       0x08U
#define MUSB_INTRRX1E       0x09U
#define MUSB_INTRRX2E       0x0AU
#define MUSB_INTRUSBE       0x0BU
#define MUSB_INDEX          0x0EU
#define MUSB_TXMAXP         0x10U
#define MUSB_CSR0           0x11U
#define MUSB_TXCSR1         0x11U
#define MUSB_TXCSR2         0x12U
#define MUSB_RXMAXP         0x13U
#define MUSB_RXCSR1         0x14U
#define MUSB_RXCSR2         0x15U
#define MUSB_COUNT0         0x16U
#define MUSB_RXCOUNT1       0x16U
#define MUSB_RXCOUNT2       0x17U

#define INTRUSB_SUSPEND     0x01U
#define INTRUSB_RESUME      0x02U
#define INTRUSB_RESET       0x04U

#define CSR0_RXPKTRDY       0x01U
#define CSR0_TXPKTRDY       0x02U
#define CSR0_SENTSTALL      0x04U
#define CSR0_DATAEND        0x08U
#define CSR0_SETUPEND       0x10U
#define CSR0_SENDSTALL      0x20U
#define CSR0_CLRRXPKTRDY    0x40U
#define CSR0_CLRSETUPEND    0x80U

#define TXCSR_TXPKTRDY      0x01U
#define TXCSR_FLUSHFIFO     0x08U
#define TXCSR_CLRDATATOG    0x40U

#define RXCSR_RXPKTRDY      0x01U
#define RXCSR_FLUSHFIFO     0x10U
#define RXCSR_CLRDATATOG    0x80U

/* ---- USB Standard Requests & Descriptor Types ---- */
#define USB_REQ_GET_STATUS          0x00U
#define USB_REQ_CLEAR_FEATURE       0x01U
#define USB_REQ_SET_FEATURE         0x03U
#define USB_REQ_SET_ADDRESS         0x05U
#define USB_REQ_GET_DESCRIPTOR      0x06U
#define USB_REQ_GET_CONFIGURATION   0x08U
#define USB_REQ_SET_CONFIGURATION   0x09U
#define USB_REQ_GET_INTERFACE       0x0AU
#define USB_REQ_SET_INTERFACE       0x0BU

#define USB_DESC_DEVICE             0x01U
#define USB_DESC_CONFIGURATION      0x02U
#define USB_DESC_STRING             0x03U
#define USB_DESC_HID                0x21U
#define USB_DESC_HID_REPORT         0x22U

static const uint8_t g_str_langid[4] = { 4, 0x03, 0x09, 0x04 };
static const char   *g_shared_serial = 0;

/* ---- 4-byte aligned SRAM DMA buffers for EP0 + EP1..EP4 IN/OUT ---- */
static uint8_t g_ep0_dma[64]       __attribute__((aligned(4)));
static uint8_t g_ep_tx_dma[5][64]  __attribute__((aligned(4)));
static uint8_t g_ep_rx_dma[5][64]  __attribute__((aligned(4)));

/* ---- EP0 & SIE State ---- */
enum {
    EP0_IDLE = 0,
    EP0_TX   = 1,
    EP0_RX   = 2
};

static const usb_profile_t *g_profile;
static uint8_t          g_ep0_str_buf[64];
static uint8_t          g_ep0_status_buf[2];

static volatile uint8_t  g_ep0_state;
static const uint8_t    *g_ep0_tx_ptr;
static volatile uint16_t g_ep0_tx_rem;
static volatile uint8_t  g_ep0_tx_zlp;
static uint8_t          *g_ep0_rx_dst;
static volatile uint16_t g_ep0_rx_expect;
static void (*g_ep0_rx_cb)(uint16_t got);

static volatile uint8_t  g_pending_addr = 0xFFU;
static volatile uint8_t  g_configured;
static volatile uint8_t  g_alt_setting;
static volatile uint8_t  g_usb_suspended;
static volatile uint8_t  g_ep_tx_busy[5];
static volatile uint8_t  g_tx_intr_mask;
static volatile uint8_t  g_rx_intr_mask;
static volatile usb_core_stats_t g_stats;

/* Persistent ring log of recent EP0 SETUP & EP OUT packets (survives mode switches) */
static usb_log_entry_t   g_usb_log[USB_LOG_CAP];
static volatile uint32_t g_usb_log_wr;
static volatile uint8_t  g_usb_log_prof_id;

static void usb_log_push(uint8_t kind, uint8_t ep, const uint8_t *data, uint16_t len)
{
    uint32_t idx = g_usb_log_wr & (USB_LOG_CAP - 1U);
    g_usb_log[idx].kind       = kind;
    g_usb_log[idx].ep         = ep;
    g_usb_log[idx].len        = (len > 255U) ? 255U : (uint8_t)len;
    g_usb_log[idx].profile_id = g_usb_log_prof_id;
    for (uint32_t i = 0; i < 8U; i++) {
        g_usb_log[idx].data[i] = (i < len) ? data[i] : 0U;
    }
    g_usb_log_wr++;
}

static void mem_copy_u8(uint8_t *dst, const uint8_t *src, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        dst[i] = src[i];
    }
}

/* ---- Low-level BR23 MUSB Indirect Register Helpers ---- */
static uint8_t musb_read(uint8_t reg)
{
    if ((JL_USB->CON0 & (1U << 2)) == 0U) {
        return 0U;
    }
    JL_USB->CON1 = (((uint32_t)(reg & 0x3FU)) << 8) | (1U << 14);
    __asm__ volatile("csync" ::: "memory");
    for (uint32_t t = 0; t < 20000U; t++) {
        uint32_t v = JL_USB->CON1;
        if (v & (1U << 15)) {
            return (uint8_t)(v & 0xFFU);
        }
    }
    return 0U;
}

static void musb_write(uint8_t reg, uint8_t val)
{
    if ((JL_USB->CON0 & (1U << 2)) == 0U) {
        return;
    }
    JL_USB->CON1 = (((uint32_t)(reg & 0x3FU)) << 8) | (uint32_t)val;
    __asm__ volatile("csync" ::: "memory");
    for (uint32_t t = 0; t < 20000U; t++) {
        if (JL_USB->CON1 & (1U << 15)) {
            return;
        }
    }
}

static void musb_select_ep(uint8_t ep)
{
    musb_write(MUSB_INDEX, ep);
}

static uint8_t read_csr0(void)
{
    musb_select_ep(0U);
    return musb_read(MUSB_CSR0);
}

static void write_csr0(uint8_t val)
{
    musb_select_ep(0U);
    musb_write(MUSB_CSR0, val);
}

static uint16_t read_txcsr(uint8_t ep)
{
    musb_select_ep(ep);
    uint16_t lo = musb_read(MUSB_TXCSR1);
    uint16_t hi = musb_read(MUSB_TXCSR2);
    return (uint16_t)(lo | (hi << 8));
}

static void write_txcsr(uint8_t ep, uint16_t val)
{
    musb_select_ep(ep);
    musb_write(MUSB_TXCSR1, (uint8_t)(val & 0xFFU));
    musb_write(MUSB_TXCSR2, (uint8_t)((val >> 8) & 0xFFU));
}

static uint16_t read_rxcsr(uint8_t ep)
{
    musb_select_ep(ep);
    uint16_t lo = musb_read(MUSB_RXCSR1);
    uint16_t hi = musb_read(MUSB_RXCSR2);
    return (uint16_t)(lo | (hi << 8));
}

static void write_rxcsr(uint8_t ep, uint16_t val)
{
    musb_select_ep(ep);
    musb_write(MUSB_RXCSR1, (uint8_t)(val & 0xFFU));
    musb_write(MUSB_RXCSR2, (uint8_t)((val >> 8) & 0xFFU));
}

static void ep_set_tadr_cnt(uint8_t ep, uint32_t addr, uint32_t cnt)
{
    switch (ep) {
    case 1U: JL_USB->EP1_TADR = addr; JL_USB->EP1_CNT = cnt; break;
    case 2U: JL_USB->EP2_TADR = addr; JL_USB->EP2_CNT = cnt; break;
    case 3U: JL_USB->EP3_TADR = addr; JL_USB->EP3_CNT = cnt; break;
    case 4U: JL_USB->EP4_TADR = addr; JL_USB->EP4_CNT = cnt; break;
    default: break;
    }
}

static void ep_set_radr(uint8_t ep, uint32_t addr)
{
    switch (ep) {
    case 1U: JL_USB->EP1_RADR = addr; break;
    case 2U: JL_USB->EP2_RADR = addr; break;
    case 3U: JL_USB->EP3_RADR = addr; break;
    case 4U: JL_USB->EP4_RADR = addr; break;
    default: break;
    }
}

/* ---- Build UTF-16LE USB String Descriptor in g_ep0_str_buf ---- */
static uint16_t build_usb_string(const char *ascii)
{
    uint32_t n = 0;
    if (ascii != 0) {
        while (ascii[n] != '\0' && n < 30U) {
            g_ep0_str_buf[2U + n * 2U] = (uint8_t)ascii[n];
            g_ep0_str_buf[3U + n * 2U] = 0x00U;
            n++;
        }
    }
    uint16_t total = (uint16_t)(2U + n * 2U);
    g_ep0_str_buf[0] = (uint8_t)total;
    g_ep0_str_buf[1] = USB_DESC_STRING;
    return total;
}

static uint16_t build_ms_os_string(uint8_t vendor_code)
{
    /* Standard Microsoft OS 1.0 String Descriptor at index 0xEE ("MSFT100" + vendor_code + pad) */
    static const uint8_t hdr[16] = {
        18, 0x03,
        'M', 0, 'S', 0, 'F', 0, 'T', 0, '1', 0, '0', 0, '0', 0
    };
    mem_copy_u8(g_ep0_str_buf, hdr, 16U);
    g_ep0_str_buf[16] = vendor_code;
    g_ep0_str_buf[17] = 0x00U;
    return 18U;
}

/* ---- EP0 Transfer Helpers ---- */
static void ep0_send_next(void)
{
    uint16_t chunk = (g_ep0_tx_rem > 64U) ? 64U : g_ep0_tx_rem;
    if (chunk > 0U) {
        mem_copy_u8(g_ep0_dma, g_ep0_tx_ptr, chunk);
        g_ep0_tx_ptr += chunk;
        g_ep0_tx_rem = (uint16_t)(g_ep0_tx_rem - chunk);
    }
    JL_USB->EP0_CNT = chunk;

    if (g_ep0_tx_rem == 0U && g_ep0_tx_zlp == 0U) {
        g_ep0_state = EP0_IDLE;
        write_csr0((uint8_t)(CSR0_TXPKTRDY | CSR0_DATAEND));
    } else if (chunk == 0U) {
        g_ep0_tx_zlp = 0U;
        g_ep0_state = EP0_IDLE;
        write_csr0((uint8_t)(CSR0_TXPKTRDY | CSR0_DATAEND));
    } else {
        g_ep0_state = EP0_TX;
        write_csr0(CSR0_TXPKTRDY);
    }
}

void usb_core_ep0_send(const void *data, uint16_t len, uint16_t wLength)
{
    uint16_t total = (len < wLength) ? len : wLength;
    g_ep0_tx_ptr = (const uint8_t *)data;
    g_ep0_tx_rem = total;
    g_ep0_tx_zlp = (total < wLength && total > 0U && ((total & 63U) == 0U)) ? 1U : 0U;

    write_csr0(CSR0_CLRRXPKTRDY);
    ep0_send_next();
}

void usb_core_ep0_recv(void *dst, uint16_t len, void (*on_done)(uint16_t got))
{
    g_ep0_rx_dst    = (uint8_t *)dst;
    g_ep0_rx_expect = (len > 64U) ? 64U : len;
    g_ep0_rx_cb     = on_done;
    g_ep0_state     = EP0_RX;
    write_csr0(CSR0_CLRRXPKTRDY);
}

void usb_core_ep0_ack(void)
{
    g_ep0_state = EP0_IDLE;
    write_csr0((uint8_t)(CSR0_CLRRXPKTRDY | CSR0_DATAEND));
}

void usb_core_ep0_stall(void)
{
    g_ep0_state = EP0_IDLE;
    write_csr0((uint8_t)(CSR0_CLRRXPKTRDY | CSR0_SENDSTALL));
}

static void ep0_handle_setup(void)
{
    uint8_t raw[8];
    mem_copy_u8(raw, g_ep0_dma, 8U);
    g_stats.setup_count++;
    if ((raw[0] & 0x60U) != 0x00U || raw[1] == USB_REQ_SET_CONFIGURATION
        || raw[1] == USB_REQ_SET_INTERFACE || raw[1] == USB_REQ_GET_DESCRIPTOR) {
        /* Log non-standard requests, descriptor queries, and config/alt switches */
        if (g_profile != 0 && g_profile->name != 0 && g_profile->name[0] != 'C') {
            usb_log_push(1U, 0U, raw, 8U);
        }
    }

    usb_setup_pkt_t req;
    req.bmRequestType = raw[0];
    req.bRequest      = raw[1];
    req.wValue        = (uint16_t)raw[2] | ((uint16_t)raw[3] << 8);
    req.wIndex        = (uint16_t)raw[4] | ((uint16_t)raw[5] << 8);
    req.wLength       = (uint16_t)raw[6] | ((uint16_t)raw[7] << 8);

    const usb_profile_t *p = g_profile;
    if (p == 0) {
        usb_core_ep0_stall();
        return;
    }

    uint8_t req_type = req.bmRequestType & 0x60U;

    if (req_type == 0x00U) {
        /* Standard USB Device / Interface / Endpoint Requests */
        switch (req.bRequest) {
        case USB_REQ_GET_DESCRIPTOR: {
            uint8_t desc_type = (uint8_t)(req.wValue >> 8);
            uint8_t desc_idx  = (uint8_t)(req.wValue & 0xFFU);

            if (desc_type == USB_DESC_DEVICE && p->dev_desc != 0) {
                usb_core_ep0_send(p->dev_desc, 18U, req.wLength);
                return;
            }
            if (desc_type == USB_DESC_CONFIGURATION && p->cfg_desc != 0) {
                usb_core_ep0_send(p->cfg_desc, p->cfg_desc_len, req.wLength);
                return;
            }
            if (desc_type == USB_DESC_STRING) {
                if (desc_idx == 0U) {
                    usb_core_ep0_send(g_str_langid, sizeof(g_str_langid), req.wLength);
                    return;
                }
                if (desc_idx == 1U && p->str_mfg != 0) {
                    uint16_t slen = build_usb_string(p->str_mfg);
                    usb_core_ep0_send(g_ep0_str_buf, slen, req.wLength);
                    return;
                }
                if (desc_idx == 2U && p->str_prod != 0) {
                    uint16_t slen = build_usb_string(p->str_prod);
                    usb_core_ep0_send(g_ep0_str_buf, slen, req.wLength);
                    return;
                }
                if (desc_idx == 3U) {
                    const char *ser = (p->str_serial_default != 0)
                                      ? p->str_serial_default
                                      : (g_shared_serial ? g_shared_serial : "CHITU-BR23");
                    /* If profile wants dynamic unit serial, str_serial_default == NULL */
                    if (p->str_serial_default == 0 && g_shared_serial != 0) {
                        ser = g_shared_serial;
                    }
                    uint16_t slen = build_usb_string(ser);
                    usb_core_ep0_send(g_ep0_str_buf, slen, req.wLength);
                    return;
                }
                if (desc_idx == 0xEEU && p->ms_os_vendor_code != 0U) {
                    uint16_t slen = build_ms_os_string(p->ms_os_vendor_code);
                    usb_core_ep0_send(g_ep0_str_buf, slen, req.wLength);
                    return;
                }
            }
            if (desc_type == USB_DESC_HID && p->hid_desc != 0) {
                usb_core_ep0_send(p->hid_desc, p->hid_desc_len, req.wLength);
                return;
            }
            if (desc_type == USB_DESC_HID_REPORT && p->hid_report_desc != 0) {
                usb_core_ep0_send(p->hid_report_desc, p->hid_report_desc_len, req.wLength);
                return;
            }
            /* Explicitly STALL DEVICE_QUALIFIER (0x06), BOS (0x0F), etc. */
            usb_core_ep0_stall();
            return;
        }
        case USB_REQ_SET_ADDRESS:
            g_pending_addr = (uint8_t)(req.wValue & 0x7FU);
            usb_core_ep0_ack();
            return;

        case USB_REQ_SET_CONFIGURATION:
            g_configured    = (uint8_t)(req.wValue & 0xFFU);
            g_alt_setting   = 0U;
            g_usb_suspended = 0U;
            g_stats.configured  = g_configured;
            g_stats.alt_setting = 0U;
            g_tx_intr_mask = 0x01U;
            g_rx_intr_mask = 0x00U;
            for (uint32_t e = 1U; e <= 4U; e++) {
                g_ep_tx_busy[e] = 0U;
            }
            musb_write(MUSB_INTRTX1E, g_tx_intr_mask);
            musb_write(MUSB_INTRRX1E, g_rx_intr_mask);
            if (g_configured != 0U) {
                /* Arm single-shot SUSPEND while configured (remains masked on dumb chargers) */
                musb_write(MUSB_INTRUSBE, (uint8_t)(INTRUSB_RESET | INTRUSB_SUSPEND));
                if (p->on_configured != 0) {
                    p->on_configured(g_configured);
                }
            } else {
                musb_write(MUSB_INTRUSBE, INTRUSB_RESET);
                if (p->on_reset != 0) {
                    p->on_reset();
                }
            }
            usb_core_ep0_ack();
            return;

        case USB_REQ_GET_CONFIGURATION:
            g_ep0_status_buf[0] = g_configured;
            usb_core_ep0_send(g_ep0_status_buf, 1U, req.wLength);
            return;

        case USB_REQ_GET_STATUS:
            g_ep0_status_buf[0] = 0x00U;
            g_ep0_status_buf[1] = 0x00U;
            usb_core_ep0_send(g_ep0_status_buf, 2U, req.wLength);
            return;

        case USB_REQ_GET_INTERFACE:
            g_ep0_status_buf[0] = g_alt_setting;
            usb_core_ep0_send(g_ep0_status_buf, 1U, req.wLength);
            return;

        case USB_REQ_SET_INTERFACE:
            g_alt_setting = (uint8_t)(req.wValue & 0xFFU);
            g_stats.alt_setting = g_alt_setting;
            if (p->on_set_interface != 0) {
                p->on_set_interface((uint8_t)(req.wIndex & 0xFFU), g_alt_setting);
            }
            usb_core_ep0_ack();
            return;

        case USB_REQ_CLEAR_FEATURE:
            /* Handle ENDPOINT_HALT (recipient=Endpoint, wValue=0) cleanly */
            if ((req.bmRequestType & 0x1FU) == 0x02U && req.wValue == 0U) {
                uint8_t ep = (uint8_t)(req.wIndex & 0x0FU);
                if (ep >= 1U && ep <= 4U) {
                    if (req.wIndex & 0x80U) {
                        write_txcsr(ep, (uint16_t)(TXCSR_CLRDATATOG | TXCSR_FLUSHFIFO));
                        g_ep_tx_busy[ep] = 0U;
                    } else {
                        write_rxcsr(ep, (uint16_t)(RXCSR_CLRDATATOG | RXCSR_FLUSHFIFO));
                    }
                }
            }
            usb_core_ep0_ack();
            return;

        case USB_REQ_SET_FEATURE:
            usb_core_ep0_ack();
            return;

        default:
            break;
        }
    } else if (req_type == 0x40U) {
        /* Microsoft OS 1.0 Extended Compat ID Descriptor (wIndex == 0x0004) */
        if (p->ms_os_vendor_code != 0U && req.bRequest == p->ms_os_vendor_code
            && req.wIndex == 0x0004U && p->ms_os_compat_desc != 0) {
            usb_core_ep0_send(p->ms_os_compat_desc, p->ms_os_compat_len, req.wLength);
            return;
        }
    }

    /* Delegate class/vendor/custom requests to active profile */
    if (p->on_ep0_setup != 0 && p->on_ep0_setup(&req)) {
        return;
    }

    usb_core_ep0_stall();
}

static void ep0_isr(void)
{
    /* Apply deferred SET_ADDRESS right after Status IN ZLP completes */
    if (g_pending_addr != 0xFFU) {
        musb_write(MUSB_FADDR, g_pending_addr);
        g_stats.dev_addr = g_pending_addr;
        g_pending_addr = 0xFFU;
    }

    uint8_t csr0 = read_csr0();
    if (csr0 & CSR0_SENTSTALL) {
        write_csr0(0x00U);
        g_ep0_state = EP0_IDLE;
    }
    if (csr0 & CSR0_SETUPEND) {
        write_csr0(CSR0_CLRSETUPEND);
        g_ep0_state = EP0_IDLE;
    }

    if (g_ep0_state == EP0_TX) {
        /* Guard matching MaskROM rom.lst:1202 */
        if (csr0 & CSR0_TXPKTRDY) {
            return;
        }
        ep0_send_next();
        return;
    }

    if (g_ep0_state == EP0_RX) {
        if (csr0 & CSR0_RXPKTRDY) {
            musb_select_ep(0U);
            uint8_t cnt = musb_read(MUSB_COUNT0);
            if (cnt > g_ep0_rx_expect) {
                cnt = (uint8_t)g_ep0_rx_expect;
            }
            if (g_ep0_rx_dst != 0 && cnt > 0U) {
                mem_copy_u8(g_ep0_rx_dst, g_ep0_dma, cnt);
            }
            void (*cb)(uint16_t) = g_ep0_rx_cb;
            g_ep0_rx_cb = 0;
            g_ep0_state = EP0_IDLE;
            write_csr0((uint8_t)(CSR0_CLRRXPKTRDY | CSR0_DATAEND));
            if (cb != 0) {
                cb(cnt);
            }
        }
        return;
    }

    if (csr0 & CSR0_RXPKTRDY) {
        ep0_handle_setup();
    }
}

static void ep_rx_isr(uint8_t ep)
{
    uint16_t rxcsr = read_rxcsr(ep);
    if ((rxcsr & RXCSR_RXPKTRDY) == 0U) {
        return;
    }

    musb_select_ep(ep);
    uint16_t count = (uint16_t)musb_read(MUSB_RXCOUNT1)
                   | ((uint16_t)musb_read(MUSB_RXCOUNT2) << 8);
    if (count > 64U) {
        count = 64U;
    }

    uint8_t local[64];
    mem_copy_u8(local, g_ep_rx_dma[ep], count);
    g_stats.rx_bytes += count;

    /* Exact BR23 OUT ack sequence (rom.lst:548-558) BEFORE callback so EP is re-armed */
    ep_set_radr(ep, (uint32_t)(uintptr_t)g_ep_rx_dma[ep]);
    write_rxcsr(ep, (uint16_t)((rxcsr & 0xFE8BU) | RXCSR_FLUSHFIFO));

    if (g_profile != 0 && g_profile->name != 0 && g_profile->name[0] != 'C') {
        usb_log_push(2U, ep, local, count);
    }

    if (g_profile != 0 && g_profile->on_ep_rx != 0) {
        g_profile->on_ep_rx(ep, local, count);
    }
}

BR23_ISR static void usb_ctrl_isr(void)
{
    __asm__ volatile("ssync" ::: "memory");
    g_stats.irq_count++;

    uint8_t  intr_usb  = musb_read(MUSB_INTRUSB);
    uint16_t intr_tx   = (uint16_t)musb_read(MUSB_INTRTX1)
                       | ((uint16_t)musb_read(MUSB_INTRTX2) << 8);
    uint16_t intr_rx   = (uint16_t)musb_read(MUSB_INTRRX1)
                       | ((uint16_t)musb_read(MUSB_INTRRX2) << 8);

    uint8_t  intr_usbe = musb_read(MUSB_INTRUSBE);
    uint16_t intr_txe  = (uint16_t)musb_read(MUSB_INTRTX1E)
                       | ((uint16_t)musb_read(MUSB_INTRTX2E) << 8);
    uint16_t intr_rxe  = (uint16_t)musb_read(MUSB_INTRRX1E)
                       | ((uint16_t)musb_read(MUSB_INTRRX2E) << 8);

    intr_usb &= intr_usbe;
    intr_tx  &= intr_txe;
    intr_rx  &= intr_rxe;

    if (intr_usb & INTRUSB_RESET) {
        g_stats.reset_count++;
        g_pending_addr  = 0xFFU;
        g_configured    = 0U;
        g_alt_setting   = 0U;
        g_usb_suspended = 0U;
        g_ep0_state     = EP0_IDLE;
        g_ep0_tx_rem    = 0U;
        g_ep0_tx_zlp    = 0U;
        g_ep0_rx_expect = 0U;
        g_ep0_rx_cb     = 0;
        g_tx_intr_mask  = 0x01U;
        g_rx_intr_mask  = 0x00U;
        for (uint32_t e = 1U; e <= 4U; e++) {
            g_ep_tx_busy[e] = 0U;
        }
        g_stats.dev_addr    = 0U;
        g_stats.configured  = 0U;
        g_stats.alt_setting = 0U;

        JL_USB->EP0_ADR = (uint32_t)(uintptr_t)g_ep0_dma;
        musb_write(MUSB_FADDR, 0x00U);
        musb_write(MUSB_INTRUSBE, INTRUSB_RESET);
        musb_write(MUSB_INTRTX1E, 0x01U);
        musb_write(MUSB_INTRTX2E, 0x00U);
        musb_write(MUSB_INTRRX1E, 0x00U);
        musb_write(MUSB_INTRRX2E, 0x00U);

        if (g_profile != 0 && g_profile->on_reset != 0) {
            g_profile->on_reset();
        }
    } else if (intr_usb & INTRUSB_SUSPEND) {
        g_stats.suspend_count++;
        g_usb_suspended = 1U;
        /* Mask SUSPEND while idle so suspended bus cannot storm IRQs; re-arm on RESUME/activity */
        musb_write(MUSB_INTRUSBE, (uint8_t)(INTRUSB_RESET | INTRUSB_RESUME));
        if (g_profile != 0 && g_profile->on_suspend != 0) {
            g_profile->on_suspend();
        }
    } else if ((intr_usb & INTRUSB_RESUME) || (g_usb_suspended && (intr_tx != 0U || intr_rx != 0U))) {
        g_usb_suspended = 0U;
        musb_write(MUSB_INTRUSBE,
                   g_configured ? (uint8_t)(INTRUSB_RESET | INTRUSB_SUSPEND) : INTRUSB_RESET);
    }

    if (intr_tx & (1U << 0)) {
        ep0_isr();
    }

    for (uint8_t ep = 1U; ep <= 4U; ep++) {
        if (intr_tx & (1U << ep)) {
            g_ep_tx_busy[ep] = 0U;
            if (g_profile != 0 && g_profile->on_ep_tx_done != 0) {
                g_profile->on_ep_tx_done(ep);
            }
        }
        if (intr_rx & (1U << ep)) {
            ep_rx_isr(ep);
        }
    }

    __asm__ volatile("csync" ::: "memory");
}

/* ---- Public API ---- */
void usb_core_set_serial(const char *serial)
{
    if (serial != 0 && serial[0] != '\0') {
        g_shared_serial = serial;
    }
}

const char *usb_core_get_serial(void)
{
    return (g_shared_serial != 0) ? g_shared_serial : "CHITU-BR23";
}

void usb_core_ep_config_in(uint8_t ep, uint8_t intr_en)
{
    if (ep < 1U || ep > 4U) {
        return;
    }
    ep_set_tadr_cnt(ep, (uint32_t)(uintptr_t)g_ep_tx_dma[ep], 0U);
    musb_select_ep(ep);
    musb_write(MUSB_TXMAXP, 0xFFU);
    write_txcsr(ep, (uint16_t)(TXCSR_CLRDATATOG | TXCSR_FLUSHFIFO));
    g_ep_tx_busy[ep] = 0U;
    if (intr_en) {
        g_tx_intr_mask |= (uint8_t)(1U << ep);
        musb_write(MUSB_INTRTX1E, g_tx_intr_mask);
    }
}

void usb_core_ep_config_out(uint8_t ep, uint8_t intr_en)
{
    if (ep < 1U || ep > 4U) {
        return;
    }
    ep_set_radr(ep, (uint32_t)(uintptr_t)g_ep_rx_dma[ep]);
    musb_select_ep(ep);
    musb_write(MUSB_RXMAXP, 0xFFU);
    write_rxcsr(ep, (uint16_t)(RXCSR_CLRDATATOG | RXCSR_FLUSHFIFO));
    if (intr_en) {
        g_rx_intr_mask |= (uint8_t)(1U << ep);
        musb_write(MUSB_INTRRX1E, g_rx_intr_mask);
    }
}

int usb_core_ep_tx_busy(uint8_t ep)
{
    if (ep < 1U || ep > 4U) {
        return 1;
    }
    return g_ep_tx_busy[ep] != 0U;
}

int usb_core_ep_tx_locked(uint8_t ep, const void *data, uint16_t len)
{
    if (ep < 1U || ep > 4U || len > 64U) {
        return 0;
    }
    if (!g_configured || g_ep_tx_busy[ep]) {
        return 0;
    }

    if (len > 0U && data != 0) {
        mem_copy_u8(g_ep_tx_dma[ep], (const uint8_t *)data, len);
    }
    g_ep_tx_busy[ep] = 1U;
    g_stats.tx_bytes += len;

    ep_set_tadr_cnt(ep, (uint32_t)(uintptr_t)g_ep_tx_dma[ep], len);
    uint16_t txcsr = read_txcsr(ep);
    write_txcsr(ep, (uint16_t)((txcsr & 0xFFF9U) | TXCSR_TXPKTRDY));
    return 1;
}

int usb_core_ep_tx(uint8_t ep, const void *data, uint16_t len)
{
    local_irq_disable();
    int ok = usb_core_ep_tx_locked(ep, data, len);
    local_irq_enable();
    return ok;
}

void usb_core_stop(void)
{
    const usb_profile_t *prev = g_profile;

    br23_irq_disable_idx(BR23_IRQ_USB_CTRL);
    JL_USB->CON0    = 0U;
    JL_USB_IO->CON1 = 0U;
    /* Keep bit2 (DP DIR=IN) & bit3 (DM DIR=IN) set (0x0C) so DP/DM float cleanly */
    JL_USB_IO->CON0 = (1U << 2) | (1U << 3);
    g_profile       = 0;
    g_configured    = 0U;
    g_alt_setting   = 0U;
    g_usb_suspended = 0U;
    for (uint32_t e = 1U; e <= 4U; e++) {
        g_ep_tx_busy[e] = 0U;
    }
    /* Clear active profile state (e.g. GIP/Switch active flags, TX queues, rumble) */
    if (prev != 0 && prev->on_reset != 0) {
        prev->on_reset();
    }
}

void usb_core_start(const usb_profile_t *profile)
{
    if (profile == 0) {
        return;
    }

    /* 1. Ensure PLL480M/192M outputs & USB PLL48M clock source are enabled */
    JL_CLOCK->PLL_CON1 |= (1U << 24) | (1U << 26);
    JL_CLOCK->CLK_CON1 &= ~0x03U;

    /* 2. Force clean host disconnect edge for 25 ms before re-attaching */
    usb_core_stop();
    br23_delay_ms(25U);

    g_profile       = profile;
    g_usb_log_prof_id = (profile->name != 0) ? (uint8_t)profile->name[0] : (uint8_t)'?';
    g_ep0_state     = EP0_IDLE;
    g_ep0_tx_rem    = 0U;
    g_ep0_tx_zlp    = 0U;
    g_ep0_rx_expect = 0U;
    g_ep0_rx_cb     = 0;
    g_pending_addr  = 0xFFU;
    g_configured    = 0U;
    g_alt_setting   = 0U;
    g_usb_suspended = 0U;
    g_tx_intr_mask  = 0x01U;
    g_rx_intr_mask  = 0x00U;
    g_stats.irq_count     = 0U;
    g_stats.reset_count   = 0U;
    g_stats.setup_count   = 0U;
    g_stats.suspend_count = 0U;
    g_stats.rx_bytes      = 0U;
    g_stats.tx_bytes      = 0U;
    g_stats.dev_addr      = 0U;
    g_stats.configured    = 0U;
    g_stats.alt_setting   = 0U;

    if (profile->on_reset != 0) {
        profile->on_reset();
    }

    /* 3. BR23 Full-Speed USB PHY & SIE bringup */
    local_irq_disable();
    JL_USB_IO->CON0 = (1U << 2) | (1U << 3)       /* DP IN, DM IN */
                    | (1U << 9) | (1U << 10)      /* DPDIE=1, DMDIE=1 */
                    | (1U << 12)                  /* SR=1 */
                    | (1U << 13) | (1U << 14);    /* DPDIEH=1, DMDIEH=1 */
    JL_USB->CON0   &= ~(1U << 9);                 /* PDCHKDP=0 */
    JL_USB->CON0   &= ~0x4036U;
    JL_USB->CON1    = 0U;
    JL_USB->CON0   |=  (1U << 0);                 /* PHY_ON=1 */
    JL_USB_IO->CON0 &= ~0xF0U;
    JL_USB_IO->CON0 |=  (1U << 6);                /* DPPU=1 (1.5k FS pull-up) */
    JL_USB->CON0   |=  0x3CU;                     /* USB_NRST | TM1 | CID | VBUS */

    /* 4. Bind all endpoint DMA buffers to valid aligned SRAM */
    JL_USB->EP0_ADR  = (uint32_t)(uintptr_t)g_ep0_dma;
    JL_USB->EP1_TADR = (uint32_t)(uintptr_t)g_ep_tx_dma[1];
    JL_USB->EP1_RADR = (uint32_t)(uintptr_t)g_ep_rx_dma[1];
    JL_USB->EP2_TADR = (uint32_t)(uintptr_t)g_ep_tx_dma[2];
    JL_USB->EP2_RADR = (uint32_t)(uintptr_t)g_ep_rx_dma[2];
    JL_USB->EP3_TADR = (uint32_t)(uintptr_t)g_ep_tx_dma[3];
    JL_USB->EP3_RADR = (uint32_t)(uintptr_t)g_ep_rx_dma[3];
    JL_USB->EP4_TADR = (uint32_t)(uintptr_t)g_ep_tx_dma[4];
    JL_USB->EP4_RADR = (uint32_t)(uintptr_t)g_ep_rx_dma[4];

    /* 5. MUSB slave init (INTRUSB_RESET only, preventing idle SUSPEND IRQ storm) */
    musb_write(MUSB_FADDR,    0x00U);
    musb_write(MUSB_POWER,    0x40U);
    musb_write(MUSB_INTRUSBE, INTRUSB_RESET);
    musb_write(MUSB_INTRTX1E, 0x01U);
    musb_write(MUSB_INTRTX2E, 0x00U);
    musb_write(MUSB_INTRRX1E, 0x00U);
    musb_write(MUSB_INTRRX2E, 0x00U);

    /* 6. Register USB CTRL IRQ (idx 9, prio 3) and enable SIEIE (bit 11) */
    br23_irq_register(BR23_IRQ_USB_CTRL, 3U, usb_ctrl_isr);
    JL_USB->CON0 |= (1U << 11);
    local_irq_enable();
}

int usb_core_is_configured(void)
{
    return g_configured != 0U;
}

void usb_core_get_stats(usb_core_stats_t *out)
{
    if (out == 0) {
        return;
    }
    local_irq_disable();
    *out = g_stats;
    local_irq_enable();
}

const usb_profile_t *usb_core_active_profile(void)
{
    return g_profile;
}

uint32_t usb_core_get_log(usb_log_entry_t *out, uint32_t max_entries)
{
    if (out == 0 || max_entries == 0U) {
        return 0U;
    }
    local_irq_disable();
    uint32_t total = g_usb_log_wr;
    uint32_t count = (total < USB_LOG_CAP) ? total : USB_LOG_CAP;
    if (count > max_entries) {
        count = max_entries;
    }
    uint32_t start = total - count;
    for (uint32_t i = 0; i < count; i++) {
        out[i] = g_usb_log[(start + i) & (USB_LOG_CAP - 1U)];
    }
    local_irq_enable();
    return count;
}

void usb_core_clear_log(void)
{
    local_irq_disable();
    g_usb_log_wr = 0U;
    local_irq_enable();
}
