/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Advanced Gamepad Input Engine for chitu-pro2-cfw (M3.1):
 *   - Stick 3-segment response curves, deadzone compensation, & circle/square trajectory
 *   - Trigger start/end window, 2-segment response curves, & rapid trigger
 *   - D-Pad / L-Stick / R-Stick group swap (0xD0 / 0xE0 / 0xF0)
 *   - 20-slot multi-target key remapping (buttons + 8-way D-Pad / sticks)
 *   - 20-key Semi-Auto & Full-Auto Turbo engine (1..20 Hz)
 *   - 3-slot (GL / GR / M) 80-step Macro Playback & On-Controller / BLE Live Recording
 *   - Optional 6-axis Gyro -> Stick aim assist mapping (0x5B / 0x6A)
 *   - Official Pro2-HD `CFG(Gear)` physical quick combos
 */
#ifndef __CFW_INPUT_ENGINE_H__
#define __CFW_INPUT_ENGINE_H__

#include <stdint.h>
#include "gp_state.h"
#include "cfw_cfg_store.h"

typedef enum {
    CFW_MACRO_REC_IDLE = 0,
    CFW_MACRO_REC_ON_CTRL,
    CFW_MACRO_REC_BLE,
} cfw_macro_rec_mode_t;

typedef struct {
    uint8_t  turbo_firing;         /* 1 = at least one key actively pulsing via Turbo */
    uint8_t  turbo_rate_hz;        /* Rate (Hz) of active Turbo key for P1-P4 blink */
    uint8_t  macro_recording;      /* cfw_macro_rec_mode_t (1=on-ctrl Purple LED, 2=BLE) */
    uint8_t  macro_rec_steps;      /* Steps captured so far in active recording */
    uint8_t  macro_playing_mask;   /* Bitmask bit0=GL, bit1=GR, bit2=M currently playing */
    uint8_t  macro_looping_mask;   /* Bitmask bit0=GL, bit1=GR, bit2=M in infinite loop */
    uint8_t  motion_map_active;    /* 1 = Gyro->Stick aim assist currently active */
    uint8_t  zero_dz_mask;         /* bit0=Left 0-DZ, bit1=Right 0-DZ */
} cfw_input_status_t;

typedef struct {
    uint8_t  step_idx;             /* 0..79 */
    uint16_t hold_ms;
    uint16_t gap_ms;
    uint8_t  key_cnt;
    uint8_t  keys[12];
} cfw_ble_macro_step_t;

void cfw_input_engine_init(void);
void cfw_input_engine_reset_state(void);

/* Sync low-level stick inner/outer deadzone & 0-DZ overrides to hw_input */
void cfw_input_sync_hw_params(void);

/* Run full 250 Hz (4 ms) input pipeline: raw_in -> out */
void cfw_input_engine_tick(const gp_state_t *raw_in, gp_state_t *out, uint32_t now_ms);

/* BLE Live Macro Recording control (`kr` 0x46 / 0x47 -> 0x48 / 0x49) */
void cfw_input_ble_macro_start(uint32_t now_ms);
void cfw_input_ble_macro_stop(uint32_t now_ms);
int  cfw_input_pop_ble_macro_step(cfw_ble_macro_step_t *out_step);
int  cfw_input_consume_ble_macro_done(void);

/* Consume physical combo UI feedback events in app_core (rumble + op-confirm LED blinks) */
int  cfw_input_consume_op_flash(uint8_t *blink_count_out);
int  cfw_input_consume_rumble_cue(uint16_t *hz_out, uint8_t *pct_out, uint16_t *ms_out);

/* Returns 1 when 200 Hz IMU polling is required (always outside wired Xbox, or whenever
 * native 6-axis, gyro-to-stick aim assist, or IMU calibration is active). */
int  cfw_input_needs_imu_sample(int wired_xbox, int imu_cal_active);

/* Returns 1 while the current CFG press has already been used for tuning or combined
 * with non-Home inputs, inhibiting solo-CFG pairing until CFG is released. */
uint8_t cfw_input_cfg_pair_inhibited(void);

void cfw_input_get_status(cfw_input_status_t *out);

/* Canonical 30-bit macro mask <-> Mobapad `kr` key code array helpers */
uint32_t cfw_macro_keys_to_mask(const uint8_t *kr_keys, uint8_t cnt);
uint8_t  cfw_macro_mask_to_keys(uint32_t mask, uint8_t *out_keys, uint8_t max_keys);

#endif /* __CFW_INPUT_ENGINE_H__ */
