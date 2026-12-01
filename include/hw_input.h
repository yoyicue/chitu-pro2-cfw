/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Hardware Input Driver:
 *   - Time-multiplexed 14-way active-LOW + 9-way active-HIGH button/switch matrix
 *   - Direct microswitch triggers (PA10=ZL, PB3=ZR) & P33 shoulders (PR1=L, PR0=R)
 *   - External 12-bit dual Hall stick ADC (PB8=CS, PA6=CLK, PA5=DAT, 13B frame)
 *   - Interactive 4-axis Hall stick calibration & configurable deadzones
 *   - VBUS detect (PB5)
 */
#ifndef __HW_INPUT_H__
#define __HW_INPUT_H__

#include <stdint.h>
#include "gp_state.h"

/* 3-position rear mode switch values */
#define MODE_SW_SWITCH  1U  /* PA3 active-HIGH */
#define MODE_SW_PC_BT   3U  /* PC3 active-HIGH */
#define MODE_SW_OFF     4U  /* neither active */

typedef struct {
    uint16_t min;
    uint16_t center;
    uint16_t max;
} hw_axis_cal_t;

typedef struct {
    hw_axis_cal_t lx;
    hw_axis_cal_t ly;
    hw_axis_cal_t rx;
    hw_axis_cal_t ry;
} hw_stick_cal_t;

typedef struct {
    /* Raw button/switch telemetry for bringup & diagnostics */
    uint32_t low14_mask;    /* bit i = index i in 14-way active-LOW scan table */
    uint16_t high9_mask;    /* bit i = index i in 9-way active-HIGH scan table */
    uint8_t  zl_pressed;
    uint8_t  zr_pressed;
    uint8_t  vbus_present;  /* PB5 */
    uint8_t  pa0_usb_vbus;  /* PA0 (0 = docked on pedestal when PB5=1, 1 = USB-C cable) */
    uint8_t  mode_switch;   /* MODE_SW_SWITCH / MODE_SW_PC_BT / MODE_SW_OFF */
    uint16_t scan_pa7_low_us; /* Hardware JL_TIMER0 duration of PA7=LOW (>=300us WS2812 reset) */
    uint16_t scan_irq_off_us; /* Hardware JL_TIMER0 duration of local_irq_disable() (<=35us) */

    /* External 12-bit stick ADC telemetry */
    uint16_t raw_lx;        /* 0..4095 */
    uint16_t raw_ly;
    uint16_t raw_rx;
    uint16_t raw_ry;
    uint8_t  stick_frame[13];
    uint8_t  stick_err_frame[13];
    uint8_t  stick_valid;
    uint16_t stick_irq_off_us;
    uint32_t stick_ok_cnt;
    uint32_t stick_err_cnt;
    uint32_t stick_consec_err;
    uint32_t stick_max_consec_err;
    uint32_t stick_resync_cnt;
} hw_input_raw_t;

void    hw_input_init(void);
void    hw_input_auto_center_boot(void);
void    hw_input_set_led_mask(uint8_t led_mask4);
void    hw_input_set_home_led(uint8_t on);
void    hw_input_set_stick_cal(const hw_stick_cal_t *cal);
void    hw_input_get_stick_cal(hw_stick_cal_t *out);

/* Configure stick inner/outer deadzone percentages (0..50%, 50..100%) and X/Y inversion */
void    hw_input_set_stick_params(uint8_t inner_l_pct, uint8_t outer_l_pct,
                                  uint8_t x_inv_l,     uint8_t y_inv_l,
                                  uint8_t inner_r_pct, uint8_t outer_r_pct,
                                  uint8_t x_inv_r,     uint8_t y_inv_r);

/* Interactive 4-axis stick range & center calibration (`kr` 0x41 / CDC / button combo) */
void    hw_input_stick_cal_start(void);
void    hw_input_stick_cal_cancel(void);
int     hw_input_stick_cal_finish(hw_stick_cal_t *out_cal);
uint8_t hw_input_stick_cal_is_active(void);

/* Scan buttons + mode switch + triggers (safely time-muxed with PC0..PC5/PA12 LEDs) */
void    hw_input_scan_buttons(gp_state_t *st, hw_input_raw_t *raw);

/* Read one 13-byte frame from external 12-bit stick ADC and update st->{lx,ly,rx,ry} */
int     hw_input_read_sticks(gp_state_t *st, hw_input_raw_t *raw);

/* Validate and unpack one 13-byte stick ADC frame into 4x 12-bit channels (RX, RY, LX, LY) */
int     hw_input_parse_stick_frame(const uint8_t buf[13], uint16_t ch4_out[4]);

/* Return 1 when consecutive stick frame error streak should trigger a bus resync window */
int     hw_input_stick_err_should_resync(uint32_t consec_err);

/* Return 1 when sustained stick bus fault should auto-center outputs to neutral (0) */
int     hw_input_stick_err_should_center(uint32_t consec_err);

/* Return 1 when the external stick co-processor needs a cold-wake settle after an idle gap */
int     hw_input_stick_needs_cold_wake(uint8_t ever_read, uint32_t last_ms, uint32_t now_ms);

/* Return 1 while a non-blocking bus-silent stick resync window is still in progress */
int     hw_input_stick_resync_active(uint8_t active, uint32_t until_ms, uint32_t now_ms);

/* Normalize one 12-bit stick ADC sample with endpoint saturation & deadzone scaling */
int16_t hw_input_normalize_axis(uint16_t raw, const hw_axis_cal_t *c,
                                int hw_invert, uint8_t user_inv,
                                uint8_t inner_pct, uint8_t outer_pct);

/* Convert 4-bit UDLR bitmask (bit0=U, bit1=D, bit2=L, bit3=R) to 0..8 hat code */
uint8_t hw_input_udlr_to_dpad(uint8_t udlr_mask);
uint8_t hw_input_dpad_to_udlr(uint8_t dpad);

typedef struct {
    uint8_t  init;
    uint32_t btn_cand;
    uint32_t btn_stable;
    uint8_t  udlr_cand;
    uint8_t  udlr_stable;
    uint8_t  cfg_cnt;
} hw_input_debounce_t;

static inline void hw_input_debounce_step(hw_input_debounce_t *db, uint32_t btn, uint8_t udlr)
{
    if (!db->init) {
        db->init        = 1U;
        db->btn_cand    = btn;
        db->btn_stable  = btn & ~GP_BTN_CFG;
        db->udlr_cand   = udlr;
        db->udlr_stable = udlr;
        db->cfg_cnt     = 0U;
        return;
    }
    uint32_t btn_matched = ~(btn ^ db->btn_cand);
    db->btn_stable       = (db->btn_stable & ~btn_matched) | (btn & btn_matched);
    db->btn_cand         = btn;

    uint8_t udlr_matched = (uint8_t)(~(udlr ^ db->udlr_cand));
    db->udlr_stable      = (uint8_t)((db->udlr_stable & ~udlr_matched) | (udlr & udlr_matched));
    db->udlr_cand        = udlr;

    /* Guard initial CFG assertion against PA12 DPAD_DOWN crosstalk, while preserving an
     * already-held CFG press so CFG + D-Pad Down shortcuts work without dropping CFG. */
    uint8_t cfg_held = (db->cfg_cnt >= 3U) ? 1U : 0U;
    if ((btn & GP_BTN_CFG) != 0U && (cfg_held || (udlr & 0x02U) == 0U)) {
        if (db->cfg_cnt < 3U) {
            db->cfg_cnt++;
        }
    } else {
        db->cfg_cnt = 0U;
    }
    if (db->cfg_cnt >= 3U) {
        db->btn_stable |= GP_BTN_CFG;
    } else {
        db->btn_stable &= ~GP_BTN_CFG;
    }
}

/* Fast-scan (1..4 ms) button rising-edge latch consumed by the 200 ms combo/arbitration loop so
 * brief taps of A (save stick calibration) or Home (wireless reconnect) are never dropped. */
typedef struct {
    uint32_t prev_btns;
    uint8_t  stick_cal_a_rise;
    uint8_t  home_rise;
} hw_input_fast_edge_t;

static inline void hw_input_fast_edge_init(hw_input_fast_edge_t *fe, uint32_t initial_btns)
{
    fe->prev_btns        = initial_btns;
    fe->stick_cal_a_rise = 0U;
    fe->home_rise        = 0U;
}

static inline void hw_input_fast_edge_sample(hw_input_fast_edge_t *fe, uint32_t raw_btns,
                                             uint8_t stick_cal_active)
{
    uint32_t rise = raw_btns & ~fe->prev_btns;
    fe->prev_btns = raw_btns;
    if (!stick_cal_active) {
        fe->stick_cal_a_rise = 0U;
    } else if ((rise & GP_BTN_A) != 0U && (raw_btns & (GP_BTN_CFG | GP_BTN_HOME)) == 0U) {
        fe->stick_cal_a_rise = 1U;
    }
    if ((rise & GP_BTN_HOME) != 0U && (raw_btns & (GP_BTN_X | GP_BTN_Y | GP_BTN_CFG)) == 0U) {
        fe->home_rise = 1U;
    }
}

static inline int hw_input_fast_edge_consume_stick_cal_a(hw_input_fast_edge_t *fe)
{
    int v = fe->stick_cal_a_rise ? 1 : 0;
    fe->stick_cal_a_rise = 0U;
    return v;
}

static inline int hw_input_fast_edge_consume_home(hw_input_fast_edge_t *fe)
{
    int v = fe->home_rise ? 1 : 0;
    fe->home_rise = 0U;
    return v;
}

#endif /* __HW_INPUT_H__ */
