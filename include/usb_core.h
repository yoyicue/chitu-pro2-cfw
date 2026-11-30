/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal JieLi BR23 (AC6951C) Pluggable Full-Speed USB Device SIE Core.
 *
 * Supports hot-swappable USB device profiles (CDC-ACM, Xbox 360, Xbox Series GIP,
 * Switch 1 Pro) with simultaneous EP1..EP4 IN/OUT DMA transfers and clean EP0
 * DEVICE_QUALIFIER STALL (fixing stock 0.22's Android/Linux -110 teardown bug).
 */
#ifndef __USB_CORE_H__
#define __USB_CORE_H__

#include <stdint.h>

typedef struct {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} usb_setup_pkt_t;

typedef struct {
    uint32_t irq_count;
    uint32_t reset_count;
    uint32_t setup_count;
    uint32_t suspend_count;
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint8_t  dev_addr;
    uint8_t  configured;
    uint8_t  alt_setting;
} usb_core_stats_t;

typedef struct {
    const char    *name;
    const uint8_t *dev_desc;            /* 18 bytes */
    const uint8_t *cfg_desc;
    uint16_t       cfg_desc_len;
    const uint8_t *hid_desc;            /* optional (9B HID descriptor) */
    uint16_t       hid_desc_len;
    const uint8_t *hid_report_desc;     /* optional (HID report descriptor) */
    uint16_t       hid_report_desc_len;
    const char    *str_mfg;
    const char    *str_prod;
    const char    *str_serial_default;
    uint8_t        ms_os_vendor_code;   /* 0 = disabled, e.g. 0x90 for MS OS 1.0 */
    const uint8_t *ms_os_compat_desc;
    uint16_t       ms_os_compat_len;

    void (*on_reset)(void);
    void (*on_suspend)(void);
    void (*on_configured)(uint8_t cfg);
    void (*on_set_interface)(uint8_t iface, uint8_t alt);
    int  (*on_ep0_setup)(const usb_setup_pkt_t *req);
    void (*on_ep_tx_done)(uint8_t ep);
    void (*on_ep_rx)(uint8_t ep, const uint8_t *data, uint16_t len);
} usb_profile_t;

/* Set shared device serial string (typically "CHITU-<MAC>" from key_mac) */
void usb_core_set_serial(const char *serial);
const char *usb_core_get_serial(void);

/* Start / hot-switch to a USB profile (clean 25ms D+ disconnect before attach) */
void usb_core_start(const usb_profile_t *profile);

/* Cleanly detach from USB bus (floating DP/DM inputs) */
void usb_core_stop(void);

int  usb_core_is_configured(void);
void usb_core_get_stats(usb_core_stats_t *out);
const usb_profile_t *usb_core_active_profile(void);

typedef struct {
    uint8_t  kind;     /* 1 = EP0 SETUP, 2 = EP OUT */
    uint8_t  ep;
    uint8_t  len;
    uint8_t  profile_id;
    uint8_t  data[8];
} usb_log_entry_t;

#define USB_LOG_CAP 16U

/* Read persistent USB event log (survives profile hot-switches for live bringup) */
uint32_t usb_core_get_log(usb_log_entry_t *out, uint32_t max_entries);
void     usb_core_clear_log(void);

/* Endpoint configuration (call from profile->on_configured) */
void usb_core_ep_config_in(uint8_t ep, uint8_t intr_en);
void usb_core_ep_config_out(uint8_t ep, uint8_t intr_en);

/* Non-blocking TX on EP1..EP4 (len 0..64). Returns 1 if started, 0 if busy/unconfigured. */
int  usb_core_ep_tx(uint8_t ep, const void *data, uint16_t len);
int  usb_core_ep_tx_locked(uint8_t ep, const void *data, uint16_t len);
int  usb_core_ep_tx_busy(uint8_t ep);

/* EP0 response helpers (call ONLY from profile->on_ep0_setup) */
void usb_core_ep0_send(const void *data, uint16_t len, uint16_t wLength);
void usb_core_ep0_recv(void *dst, uint16_t len, void (*on_done)(uint16_t got));
void usb_core_ep0_ack(void);
void usb_core_ep0_stall(void);

#endif /* __USB_CORE_H__ */
