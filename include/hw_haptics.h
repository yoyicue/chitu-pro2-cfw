/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal BR23 Stereo Audio DAC (DACL/DACR) HD Linear Motor Haptics Engine.
 *
 * Hardware safety guarantees:
 *   - Hardware digital gain (JL_AUDIO->DAC_VL0) is HARD-CAPPED at <= 13107 / 16384 (80.0%).
 *   - Pure AC zero-DC dual-band integer sine synthesis at 8000 Hz stereo 16-bit PCM.
 *   - Smooth per-sample amplitude slewing prevents clicks/pops on start, stop, or freq change.
 *   - Factory VM ID 92 DC offset trim applied to JL_AUDIO->DAC_TM0 before analog unmute.
 */
#ifndef __HW_HAPTICS_H__
#define __HW_HAPTICS_H__

#include <stdint.h>

typedef struct {
    uint8_t  initialized;
    uint8_t  active;
    uint8_t  source;          /* 0=idle, 1=switch_hd, 2=xbox_erm, 3=test_tone */
    uint8_t  master_level;    /* 0..100 max(level_l, level_r) summary */
    uint8_t  level_l;         /* 0..100 left motor user scaling */
    uint8_t  level_r;         /* 0..100 right motor user scaling */
    uint16_t gain_l;          /* Current DAC_VL0 left  (<= HD_MOTOR_MAX_GAIN = 13107) */
    uint16_t gain_r;          /* Current DAC_VL0 right (<= HD_MOTOR_MAX_GAIN = 13107) */
    int16_t  trim_l;
    int16_t  trim_r;
    uint16_t freq_l_lo;       /* Active left low-band Hz */
    uint16_t freq_l_hi;       /* Active left high-band Hz */
    uint16_t freq_r_lo;       /* Active right low-band Hz */
    uint16_t freq_r_hi;       /* Active right high-band Hz */
    uint16_t amp_l_lo;        /* Q14 target amplitude (0..16384) */
    uint16_t amp_l_hi;
    uint16_t amp_r_lo;
    uint16_t amp_r_hi;
    uint32_t frames_written;  /* Total stereo frames fed into DAC DMA ring */
    uint32_t underruns;       /* Count of DMA ring empty events */
    uint32_t sw_rx_cnt;       /* Switch HD rumble packets received */
    uint32_t xb_rx_cnt;       /* Xbox rumble packets received */
    /* Live hardware register snapshot */
    uint32_t reg_dac_con;
    uint32_t reg_dac_vl0;
    uint32_t reg_dac_tm0;
    uint16_t reg_dac_hrp;
    uint16_t reg_dac_swp;
    uint16_t reg_dac_swn;
    uint32_t reg_daa_con0;
    uint32_t reg_daa_con1;
    uint32_t reg_pll_con1;
} hw_haptics_info_t;

/* Initialize BR23 stereo Audio DAC @ 8000 Hz with anti-pop silence prime & hard 80% cap */
void hw_haptics_init(int16_t trim_l, int16_t trim_r);

/* Call every 4 ms from main loop to feed 8000 Hz stereo PCM into DMA ring buffer */
void hw_haptics_tick(uint32_t now_ms);

/* Immediately ramp both linear motors smoothly to silence (e.g. USB reset / mode switch) */
void hw_haptics_stop(void);

/* Power down Audio DAC digital + analog stages before entering P33 deep sleep */
void hw_haptics_shutdown(void);

/* Returns 1 if either LRA motor is currently oscillating (suppresses VBAT sag misreads) */
uint8_t hw_haptics_is_active(void);

/* Set independent left/right intensity percentages (0..100; 100 maps to hard ceiling 13107 = 80%) */
void hw_haptics_set_lr_level(uint8_t left_pct, uint8_t right_pct);

/* Set user master intensity percentage on both motors (0..100; 100 maps to hard ceiling 13107 = 80%) */
void hw_haptics_set_master_level(uint8_t level_pct);

/* Feed native Nintendo Switch 8-byte HD Rumble packet (4B Left + 4B Right) */
void hw_haptics_set_switch_raw(const uint8_t rumble8[8], uint32_t now_ms);

/* Sentinel duration_ms for wired Xbox 360 XInput continuous motor state (until host sends 0 or USB resets/unplugs) */
#define HW_HAPTICS_DUR_CONTINUOUS  0xFFFFFFFFU

/* Feed Xbox 360 / Xbox Series GIP motor levels (0..255 each) with duration_ms (0=5s watchdog, HW_HAPTICS_DUR_CONTINUOUS=hold) */
void hw_haptics_set_xbox(uint8_t left_big, uint8_t right_small,
                         uint8_t lt_imp, uint8_t rt_imp,
                         uint32_t duration_ms, uint32_t now_ms);

/* Trigger a bounded diagnostic sine pulse on ch_mask (1=L, 2=R, 3=L+R) */
void hw_haptics_test_pulse(uint8_t ch_mask, uint16_t freq_hz, uint8_t amp_pct,
                           uint32_t duration_ms, uint32_t now_ms);

/* Trigger a brief left->right resonance sweep (60..320 Hz) for hardware bringup check */
void hw_haptics_test_sweep(uint32_t now_ms);

/* Copy live haptics state + hardware DAC register snapshot for CDC diagnostics */
void hw_haptics_get_info(hw_haptics_info_t *out);

#endif /* __HW_HAPTICS_H__ */
