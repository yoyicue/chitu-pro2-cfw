/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Xbox 360 Controller USB Profile (045E:028E, XUSB FF/5D/01).
 * Compatible with macOS Xbox360Gamepad.dext, Linux xpad, Windows xusb22, Android.
 */
#ifndef __USB_XBOX360_H__
#define __USB_XBOX360_H__

#include <stdint.h>
#include "gp_state.h"
#include "usb_core.h"

const usb_profile_t *usb_xbox360_profile(void);

/* Set wired USB polling rate in Hz (1000->1ms, 500->2ms, 250->4ms, 125->8ms) */
void    usb_xbox360_set_poll_rate_hz(uint16_t hz);
uint8_t usb_xbox360_get_poll_interval_ms(void);

/* Call periodically at usb_xbox360_get_poll_interval_ms() while Xbox 360 profile is active */
void usb_xbox360_tick(const gp_state_t *st);

/* Host-requested player LED mask (bits 0..3 -> P1..P4) and rumble motors (0..255) */
uint8_t usb_xbox360_get_led_mask(void);
void    usb_xbox360_get_rumble(uint8_t *left_big, uint8_t *right_small);
int     usb_xbox360_consume_rumble(uint8_t *left_big, uint8_t *right_small);

#endif /* __USB_XBOX360_H__ */
