/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Wired Nintendo Switch 1 Pro Controller USB HID Profile (057E:2009).
 *
 * Fixes all three stock 0.22 wired defects:
 *   1. Standard EP1 IN (0x81) + EP1 OUT (0x01) (matching genuine Pro Controller)
 *   2. Clean EP0 STALL on DEVICE_QUALIFIER (handled by usb_core)
 *   3. Virtual SPI 0x603D stick below/above = 0x7FF (2047) & clean 0x6020 IMU origin=(0,0,0)
 */
#ifndef __USB_SWITCH1_H__
#define __USB_SWITCH1_H__

#include <stdint.h>
#include "gp_state.h"
#include "usb_core.h"

const usb_profile_t *usb_switch1_profile(void);

/* Set 6-byte LE base unit MAC (Switch identity sets byte[3]=0x58 per stock convention) */
void usb_switch1_set_mac(const uint8_t mac_le[6]);

/* Call periodically (8 ms = 125 Hz) while Switch 1 Pro profile is active */
void usb_switch1_tick(const gp_state_t *st);

uint8_t usb_switch1_is_hid_active(void);
uint8_t usb_switch1_is_imu_enabled(void);
uint8_t usb_switch1_get_led_mask(void);
uint8_t usb_switch1_get_home_led(void);

/* Returns 1 and copies latest 8-byte HD rumble payload if a new packet arrived */
int     usb_switch1_consume_rumble(uint8_t out8[8]);

/* Returns 1 and copies Switch Console host MAC captured during Subcmd 0x01 dock pairing */
int     usb_switch1_consume_dock_mac(uint8_t mac_out[6]);

void    usb_switch1_set_colors(const uint8_t colors13[13]);
int     usb_switch1_consume_colors(uint8_t out13[13]);
void    usb_switch1_set_user_cal(const uint8_t stick22[22], const uint8_t imu26[26]);
int     usb_switch1_consume_user_cal(uint8_t stick22_out[22], uint8_t imu26_out[26]);

#endif /* __USB_SWITCH1_H__ */
