/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Xbox Series X|S GIP USB Profile (045E:0B12, FF/47/D0).
 * Compatible with macOS XboxSeriesXGamepad.dext, Linux xpad/xone, Android, Windows xboxgip.
 */
#ifndef __USB_XBOX_GIP_H__
#define __USB_XBOX_GIP_H__

#include <stdint.h>
#include "gp_state.h"
#include "usb_core.h"

const usb_profile_t *usb_xbox_gip_profile(void);

/* Set 6-byte LE device MAC for unique GIP 0x02 Arrival Device ID */
void usb_xbox_gip_set_mac(const uint8_t mac_le[6]);

/* Set wired USB polling rate in Hz (1000->1ms, 500->2ms, 250->4ms, 125->8ms) */
void    usb_xbox_gip_set_poll_rate_hz(uint16_t hz);
uint8_t usb_xbox_gip_get_poll_interval_ms(void);

/* Call periodically at usb_xbox_gip_get_poll_interval_ms() while GIP profile is active */
void usb_xbox_gip_tick(const gp_state_t *st, uint32_t now_ms);

uint8_t usb_xbox_gip_is_active(void);
uint8_t usb_xbox_gip_get_led_mask(void);
void    usb_xbox_gip_get_rumble(uint8_t *left, uint8_t *right, uint8_t *lt, uint8_t *rt);
int     usb_xbox_gip_consume_rumble(uint8_t *left, uint8_t *right,
                                    uint8_t *lt, uint8_t *rt, uint32_t *dur_ms);

#endif /* __USB_XBOX_GIP_H__ */
