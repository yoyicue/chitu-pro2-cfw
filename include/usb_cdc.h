/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal USB CDC-ACM Virtual Serial Console Profile (1209:5242)
 * layered cleanly on top of usb_core.
 */
#ifndef __USB_CDC_H__
#define __USB_CDC_H__

#include <stdint.h>
#include "usb_core.h"

typedef struct {
    uint32_t irq_count;
    uint32_t reset_count;
    uint32_t setup_count;
    uint32_t suspend_count;
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint8_t  dev_addr;
    uint8_t  configured;
    uint8_t  dtr;
} usb_cdc_stats_t;

const usb_profile_t *usb_cdc_profile(void);

/* Convenience start/stop wrappers */
void     usb_cdc_set_serial(const char *serial);
void     usb_cdc_init(void);
void     usb_cdc_deinit(void);

int      usb_cdc_is_configured(void);
int      usb_cdc_dtr_active(void);

uint32_t usb_cdc_tx_write(const void *data, uint32_t len);
void     usb_cdc_putc(char c);
void     usb_cdc_puts(const char *s);
void     usb_cdc_flush(uint32_t timeout_ms);

uint32_t usb_cdc_rx_available(void);
int      usb_cdc_rx_getc(void);

void     usb_cdc_get_stats(usb_cdc_stats_t *out);

#endif /* __USB_CDC_H__ */
