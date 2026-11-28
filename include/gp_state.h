/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Canonical gamepad state & pluggable USB/wireless profile interfaces.
 */
#ifndef __GP_STATE_H__
#define __GP_STATE_H__

#include <stdint.h>

/* Canonical button bitmask (protocol-agnostic) */
enum gp_button_bit {
    GP_BTN_A       = (1U << 0),
    GP_BTN_B       = (1U << 1),
    GP_BTN_X       = (1U << 2),
    GP_BTN_Y       = (1U << 3),
    GP_BTN_L       = (1U << 4),
    GP_BTN_R       = (1U << 5),
    GP_BTN_ZL      = (1U << 6),
    GP_BTN_ZR      = (1U << 7),
    GP_BTN_MINUS   = (1U << 8),
    GP_BTN_PLUS    = (1U << 9),
    GP_BTN_LS      = (1U << 10),
    GP_BTN_RS      = (1U << 11),
    GP_BTN_HOME    = (1U << 12),
    GP_BTN_CAPTURE = (1U << 13), /* Switch Capture / Xbox Series Share */
    GP_BTN_CFG     = (1U << 14), /* Front Setting/Gear modifier key (PA12 Phase 1) */
    GP_BTN_M1      = (1U << 15), /* Back Left Paddle GL  (PC2 Phase 1, kr=0x01) */
    GP_BTN_M2      = (1U << 16), /* Back Right Paddle GR (PC1 Phase 1, kr=0x02) */
    GP_BTN_M3      = (1U << 17), /* Front Macro 'M' key  (PC0 Phase 1, kr=0x03) */
};

/* Compatibility alias for legacy references */
#define GP_BTN_PAIR GP_BTN_CFG

typedef struct {
    int16_t ax, ay, az; /* 4096 LSB/g (+Z flat gravity = +4096) */
    int16_t gx, gy, gz; /* Switch Pro standard scale (13371 sens) */
} gp_imu_sample_t;

typedef struct {
    uint32_t buttons;
    uint8_t  dpad;      /* 0..7 clockwise from N, 8 = neutral */
    int16_t  lx, ly;    /* Normalized -32768..32767 */
    int16_t  rx, ry;
    uint16_t lt, rt;    /* 0..1023 */
    gp_imu_sample_t imu_ring[3];
    uint8_t  imu_seq;   /* Wrapping 200 Hz (5 ms) IMU sample counter */
    uint8_t  battery_pct;
    uint8_t  charging;
    uint16_t vbat_mv;
    uint8_t  mode_switch;
} gp_state_t;

typedef struct {
    uint8_t        mode_id;
    const uint8_t *dev_desc;
    const uint8_t *cfg_desc;
    const uint8_t *hid_report_desc;
    uint16_t       hid_report_desc_len;
    void (*on_init)(void);
    void (*on_ep_out)(uint8_t ep, const uint8_t *buf, uint16_t len);
    void (*on_tick_in)(const gp_state_t *st);
} usb_profile_ops_t;

#endif /* __GP_STATE_H__ */
