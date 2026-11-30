/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Atomic Ping-Pong Flash Configuration Store for chitu-pro2-cfw.
 *
 * Strictly confined to 2 x 4 KB unused Flash sectors (0x0F2000..0x0F3FFF):
 *   - Slot 0 : 0x0F2000..0x0F2FFF (4 KB)
 *   - Slot 1 : 0x0F3000..0x0F3FFF (4 KB)
 *
 * Safety guarantees:
 *   - Hard runtime address guard rejects any erase/write outside 0x0F2000 / 0x0F3000.
 *   - ZERO touches to uboot (0x000000), Bank A (0x003000), Bank B stock 0.22 (0x07C000),
 *     BT Bond Store (0x0F0000..0x0F1FFF), Stock VM (0x0F5000..0x0FDFFF), BTIF (0x0FE000),
 *     or factory key_mac (0x0FF000).
 *   - Power-fail atomic: alternates slots with monotonic generation + CRC-16 + readback verify.
 */
#ifndef __CFW_CFG_STORE_H__
#define __CFW_CFG_STORE_H__

#include <stdint.h>
#include "hw_input.h"

#define CFW_CFG_SLOT0_ADDR       0x0F2000U
#define CFW_CFG_SLOT1_ADDR       0x0F3000U
#define CFW_CFG_SECTOR_SIZE      4096U

#define CFW_REMAP_SLOTS          20U
#define CFW_REMAP_GROUPS         3U
#define CFW_REMAP_MAX_TARGETS    4U
#define CFW_TURBO_SLOTS          20U
#define CFW_MACRO_SLOTS          3U   /* 0=GL(0x01), 1=GR(0x02), 2=M(0x03) */
#define CFW_MACRO_MAX_STEPS      80U
#define CFW_LOGO_COLOR_SLOTS     5U
#define CFW_STRIP_LED_SLOTS      15U

/* Canonical 30-bit macro step key_mask layout shared by cfg store & input engine:
 *   bits  0..13 : GP_BTN_A .. GP_BTN_CAPTURE
 *   bits 14..17 : D-Pad  U(0x01), D(0x02), L(0x04), R(0x08)
 *   bits 18..21 : LStick U(0x01), D(0x02), L(0x04), R(0x08)
 *   bits 22..25 : RStick U(0x01), D(0x02), L(0x04), R(0x08) */
#define CFW_MMASK_BTN_ALL        0x00003FFFU
#define CFW_MMASK_DP_SHIFT       14U
#define CFW_MMASK_LS_SHIFT       18U
#define CFW_MMASK_RS_SHIFT       22U

/* Mobapad `kr` 1-byte Key IDs (Mobapad App 2.9.0+ wire format) */
enum cfw_kr_key_id {
    KR_KEY_NONE    = 0x00U,
    KR_KEY_M1      = 0x01U, /* GL (Left Back Paddle) */
    KR_KEY_M2      = 0x02U, /* GR (Right Back Paddle) */
    KR_KEY_M3      = 0x03U, /* M  (Front Macro Key) */
    KR_KEY_M4      = 0x04U,
    KR_KEY_A       = 0xA0U,
    KR_KEY_B       = 0xA1U,
    KR_KEY_X       = 0xA2U,
    KR_KEY_Y       = 0xA3U,
    KR_KEY_L       = 0xA4U,
    KR_KEY_ZL      = 0xA5U,
    KR_KEY_L3      = 0xA6U,
    KR_KEY_R       = 0xA7U,
    KR_KEY_ZR      = 0xA8U,
    KR_KEY_R3      = 0xA9U,
    KR_KEY_MINUS   = 0xAAU,
    KR_KEY_PLUS    = 0xABU,
    KR_KEY_CAPTURE = 0xACU,
    KR_KEY_HOME    = 0xADU,
    KR_KEY_TURBO   = 0xAEU,
    KR_KEY_DPAD    = 0xD0U, /* Whole D-Pad group */
    KR_KEY_LEFT    = 0xD1U,
    KR_KEY_RIGHT   = 0xD2U,
    KR_KEY_UP      = 0xD3U,
    KR_KEY_DOWN    = 0xD4U,
    KR_KEY_DP_LU   = 0xD5U,
    KR_KEY_DP_RU   = 0xD6U,
    KR_KEY_DP_LD   = 0xD7U,
    KR_KEY_DP_RD   = 0xD8U,
    KR_KEY_LSTICK  = 0xE0U, /* Whole Left Stick group */
    KR_KEY_LS_L    = 0xE1U,
    KR_KEY_LS_R    = 0xE2U,
    KR_KEY_LS_U    = 0xE3U,
    KR_KEY_LS_D    = 0xE4U,
    KR_KEY_LS_LU   = 0xE5U,
    KR_KEY_LS_RU   = 0xE6U,
    KR_KEY_LS_LD   = 0xE7U,
    KR_KEY_LS_RD   = 0xE8U,
    KR_KEY_RSTICK  = 0xF0U, /* Whole Right Stick group */
    KR_KEY_RS_L    = 0xF1U,
    KR_KEY_RS_R    = 0xF2U,
    KR_KEY_RS_U    = 0xF3U,
    KR_KEY_RS_D    = 0xF4U,
    KR_KEY_RS_LU   = 0xF5U,
    KR_KEY_RS_RU   = 0xF6U,
    KR_KEY_RS_LD   = 0xF7U,
    KR_KEY_RS_RD   = 0xF8U,
};

typedef struct __attribute__((packed)) {
    uint8_t  inner_dz;       /* 0..50 % (default 5) */
    uint8_t  outer_max;      /* 50..100 % (default 95) */
    uint8_t  x_inv;          /* 0=normal, 1=inverted */
    uint8_t  y_inv;          /* 0=normal, 1=inverted */
    uint16_t dead_comp;      /* 0..100 (0x3F/12) */
    uint16_t dead_back_comp; /* 0..100 (0x3F/13) */
    uint8_t  method;         /* 0=off, 1=hold, 2=toggle (0x3F/14) */
    uint8_t  method_key;     /* kr key ID */
    uint8_t  trajectory;     /* 0=circle, 1=square (0x3F/15) */
    uint8_t  zero_dz;        /* 1=0-deadzone quick toggle active */
    uint8_t  pt_cnt;         /* 3 control points */
    uint8_t  pt_x[3];        /* default {20, 50, 80} */
    uint8_t  pt_y[3];        /* default {20, 50, 80} */
    uint8_t  reserved;
} cfw_stick_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t start;           /* 0..99 % (default 0) */
    uint8_t end;             /* 1..100 % (default 100) */
    uint8_t pt_cnt;          /* 2 control points */
    uint8_t pt_x[2];         /* default {30, 60} */
    uint8_t pt_y[2];         /* default {30, 60} */
    uint8_t quick_sw;        /* 1=Rapid ON, 2=OFF (default 2) */
} cfw_trig_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t  sw_6axis;       /* 1=Switch native 6-axis ON, 2=OFF */
    uint8_t  map_sw;         /* 1=Gyro->Stick mapping ON, 2/0=OFF */
    uint8_t  method;         /* 0=always, 1=hold key, 2=toggle key */
    uint8_t  key;            /* kr activation key */
    uint8_t  deadzone;       /* 0..100 */
    uint16_t sens;           /* 0..50 */
    uint8_t  map_model;      /* 1=Left stick, 2=Right stick */
    uint8_t  horiz_axis;     /* 0=Yaw, 1=Roll */
    uint8_t  x_prop;         /* 0..100 (default 50; x_prop + y_prop == 100) */
    uint8_t  y_prop;         /* 0..100 (default 50; 0/0 falls back to 50/50) */
    uint8_t  x_rev;          /* 1=normal, 2=inverted */
    uint8_t  y_rev;          /* 1=normal, 2=inverted */
    uint8_t  dz_comp;        /* 0..100 */
    uint8_t  pt_x[3];
    uint8_t  pt_y[3];
    uint8_t  sec_sw;         /* 1=ON, 0/2=OFF */
    uint8_t  sec_method;     /* 1=hold, 2=toggle */
    uint8_t  sec_key;
    uint16_t sec_sens;
    uint8_t  map_type;       /* 0x6A/09,0A (default 1) */
    uint8_t  outer_dz;       /* 0x6A/24,25 (default 100) */
} cfw_motion_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t sw;              /* 0=OFF, 1=ON */
    uint8_t bright;          /* 0..100 % */
    uint8_t speed;           /* 0..100 */
    uint8_t eff_type;        /* 0=solid, 1=breath, 4=off */
    uint8_t eff_dir;         /* 0 or 1 */
    uint8_t color_idx;       /* 0..8 (9=cycle) */
    uint8_t custom_active;   /* 1=user configured custom RGB/effect via App */
    uint8_t reserved;
    uint8_t rgb[CFW_LOGO_COLOR_SLOTS][3];
} cfw_logo_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t sw;              /* 0=OFF, 1=ON */
    uint8_t bright;          /* 0..100 % */
    uint8_t speed;           /* 0..100 */
    uint8_t eff_type;        /* 0=solid, 1=breath, 2=spectrum, 3=rainbow_breath, 4=off */
    uint8_t eff_dir;         /* 0=phased flow, 1=sync */
    uint8_t color_idx;
    uint16_t reserved;
    uint8_t rgb[CFW_STRIP_LED_SLOTS][3];
} cfw_strip_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t type;            /* 0=gamepad kr, 1=mouse, 2=keyboard, 3=media */
    uint8_t cnt;             /* 0..CFW_REMAP_MAX_TARGETS */
    uint8_t codes[CFW_REMAP_MAX_TARGETS];
} cfw_remap_grp_t;

typedef struct __attribute__((packed)) {
    uint8_t         src_kr;
    uint8_t         grp_cnt; /* 0=unmapped/disabled, 1..3 */
    cfw_remap_grp_t grp[CFW_REMAP_GROUPS];
} cfw_remap_slot_t;

typedef struct __attribute__((packed)) {
    uint8_t kr_key;
    uint8_t mode;            /* 0=semi-auto (hold), 1=full-auto (toggle), 2=off */
    uint8_t rate_hz;         /* 1..20 Hz (default 8) */
} cfw_turbo_slot_t;

typedef struct __attribute__((packed)) {
    uint32_t key_mask;       /* 30-bit canonical macro key/stick-8way bitmask */
    uint16_t hold_ms;
    uint16_t gap_ms;
} cfw_macro_step_t;

typedef struct __attribute__((packed)) {
    uint8_t          macro_kr;       /* 0x01(M1/GL), 0x02(M2/GR), 0x03(M3/M) */
    uint8_t          enabled;        /* 1=macro active on this key */
    uint8_t          trigger_method; /* 0=loop toggle, 1=play-to-end, 2=hold-to-loop */
    uint8_t          step_count;     /* 0..80 */
    uint32_t         cycle_ms;       /* Loop interval ms */
    uint32_t         reserved;
    cfw_macro_step_t steps[CFW_MACRO_MAX_STEPS];
} cfw_macro_slot_t;

typedef struct __attribute__((packed)) {
    /* 1. User Calibration Overrides (0 = inherit read-only Stock VM37 / VM38) */
    uint8_t          imu_cal_valid;
    uint8_t          stick_cal_valid;
    uint16_t         cal_reserved;
    int16_t          imu_off[6];     /* ax, ay, az(bias vs +4096), gx, gy, gz */
    hw_stick_cal_t   stick_cal;      /* lx, ly, rx, ry {min, center, max} */

    /* 2. System, Power, Rumble & Mode Preferences */
    uint8_t          sleep_min;      /* Auto-sleep minutes (0=never, default 10) */
    uint8_t          dock_wake;      /* Auto wake from charging dock (default 1) */
    uint16_t         poll_rate_hz;   /* Default 1000 */
    uint8_t          vib_left_pct;   /* 0..100 % (default 66) */
    uint8_t          vib_right_pct;  /* 0..100 % (default 66) */
    uint8_t          pc_use_x360;    /* 0=Xbox 360 XInput (default, Windows/Linux/macOS/Android), 1=Xbox Series GIP */
    uint8_t          turbo_preset;   /* 0=5Hz, 1=8Hz, 2=12Hz (default 1) */
    uint8_t          stick_group_map[3]; /* [0]=D0(DPad), [1]=E0(LS), [2]=F0(RS) swap */
    uint8_t          trig_test_vib;          /* 0x67/0B,0C */
    uint8_t          trig_vib;               /* 0x67/0D,0E */
    uint8_t          aisle_light_bright;     /* 0x70/0A,0B (0..100 %, default 100) */
    uint8_t          motion_axial_exchange;  /* 0x6A/29,2A (0=normal, 1=exchanged) */
    uint8_t          sys_reserved;

    /* 3. Stick, Trigger & Motion Parameters */
    cfw_stick_cfg_t  stick[2];       /* 0=Left, 1=Right */
    cfw_trig_cfg_t   trig[2];        /* 0=Left(ZL), 1=Right(ZR) */
    cfw_motion_cfg_t motion;

    /* 4. Lighting & Switch Virtual SPI 0x6050 Colors */
    cfw_logo_cfg_t   logo;
    cfw_strip_cfg_t  strip;
    uint8_t          spi_colors[13];
    uint8_t          light_reserved[3];

    /* 5. Key Remap, Turbo & 3-Key Macro Tables */
    cfw_remap_slot_t remap[CFW_REMAP_SLOTS];
    cfw_turbo_slot_t turbo[CFW_TURBO_SLOTS];
    cfw_macro_slot_t macro[CFW_MACRO_SLOTS];

    /* 6. Switch Virtual SPI User Calibration (0x8010 Stick 22B + 0x8026 IMU 26B; 0xFF=unset) */
    uint8_t          spi_stick_user[22];
    uint8_t          spi_imu_user[26];
} cfw_cfg_t;

typedef struct {
    uint8_t  ready;
    uint8_t  loaded_from_flash;
    uint8_t  active_slot;    /* 0 or 1 (0xFF if none committed yet) */
    uint8_t  dirty;
    uint32_t generation;
    uint32_t save_ok_cnt;
    uint32_t save_err_cnt;
    uint32_t record_bytes;
} cfw_cfg_stats_t;

/* Ordered tables of the 20 Turbo keys (0x77/08 order) & 20 Remap slots */
extern const uint8_t g_cfw_turbo_key_order[CFW_TURBO_SLOTS];
extern const uint8_t g_cfw_remap_key_order[CFW_REMAP_SLOTS];

int              cfw_cfg_store_init(void);
const cfw_cfg_t *cfw_cfg_get(void);
cfw_cfg_t       *cfw_cfg_mut(void);
void             cfw_cfg_mark_dirty(uint32_t now_ms);
void             cfw_cfg_poll(uint32_t now_ms);
int              cfw_cfg_flush_now(void);
int              cfw_cfg_flush_until_clean(void);
void             cfw_cfg_reset_defaults(int keep_calibration);
int              cfw_cfg_erase_all(void);
void             cfw_cfg_get_stats(cfw_cfg_stats_t *out);

/* Helpers to look up / modify remap & turbo entries by Mobapad `kr` Key ID */
int              cfw_cfg_find_remap_idx(uint8_t src_kr);
int              cfw_cfg_find_turbo_idx(uint8_t kr_key);
int              cfw_cfg_set_single_remap(uint8_t src_kr, uint8_t dst_kr);
uint8_t          cfw_cfg_get_single_remap(uint8_t src_kr);

/* Convert between Mobapad `kr` 1-byte Key ID and gp_state_t buttons/dpad */
uint32_t         cfw_kr_to_gp_btn(uint8_t kr_code, uint8_t *dpad_mask_out);

#endif /* __CFW_CFG_STORE_H__ */
