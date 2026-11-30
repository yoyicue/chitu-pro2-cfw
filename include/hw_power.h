/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Power Management, PB4 Battery/Charge FSM & P33 Deep Sleep.
 *
 * Hardware power management and P33 wakeup thresholds:
 *   - Battery ADC: PB4 (AD_CH_PB4=7) 1:2 divider + charger IC pull-down detection
 *     * Unplugged (PB5=0): vbat_mv = pb4_mv * 2; low <= 3.58V (1790mV), crit <= 3.39V (1694mV)
 *     * Plugged   (PB5=1): pb4_mv >= 1800mV -> charge full; < 1800mV -> actively charging
 *   - P33 Soft Poweroff: 8-step anti-leakage peripheral shutdown (PA7/PA8/PB11/DAC/ADC/
 *     USB/NFC/IMU/Stick/Buttons/Triggers) + hardware wakeup on PB5 (VBUS RISING) & PB1 (Home FALLING).
 *   - Safety: Never enters hard P33 poweroff while VBUS is HIGH (uses Off-Charge state instead),
 *     always flushes dirty Flash BT bonds before sleep.
 */
#ifndef __HW_POWER_H__
#define __HW_POWER_H__

#include <stdint.h>

typedef enum {
    HW_SLEEP_NONE = 0,
    HW_SLEEP_SWITCH_OFF,
    HW_SLEEP_IDLE_TIMEOUT,
    HW_SLEEP_DISCONN_TIMEOUT,
    HW_SLEEP_CRIT_LOW_BATT,
    HW_SLEEP_HOST_HCI_SLEEP,
    HW_SLEEP_CDC_MANUAL,
} hw_sleep_reason_t;

typedef enum {
    HW_PWR_ACTIVE = 0,
    HW_PWR_OFF_CHARGE,
    HW_PWR_CRIT_SHUTDOWN,
} hw_power_state_t;

typedef struct {
    uint8_t  reset_src;          /* BR23 P3_RST_SRC snapshot at boot */
    uint8_t  wkup_src;           /* BR23 P3_WKUP_SRC snapshot at boot */
    uint8_t  state;              /* hw_power_state_t */
    uint8_t  sleep_min;          /* Idle auto-sleep minutes (default 10; 0 = disabled) */
    uint8_t  vbus_online;        /* Live PB5 VBUS 5V detect */
    uint8_t  charging;           /* 1 = actively charging (VBUS=1 & !full) */
    uint8_t  charge_full;        /* 1 = battery full while VBUS=1 */
    uint8_t  low_batt;           /* 1 = battery <= 3.58V (unplugged) */
    uint8_t  crit_low_batt;      /* 1 = sustained <= 3.39V -> imminent auto-poweroff */
    uint8_t  battery_pct;        /* Smoothed 0..100% */
    uint8_t  using_pb4;          /* 1 = Pro2-HD PB4 external divider active, 0 = internal VBAT */
    uint16_t vbg_raw;            /* Latest 10-bit VBG raw */
    uint16_t pb4_raw;            /* Latest 10-bit PB4 raw */
    uint16_t pb4_mv;             /* Latest PB4 pin voltage (mV) */
    uint16_t pb4_avg_mv;         /* 4-sample smoothed PB4 voltage (mV) */
    uint16_t sys_vbat_mv;        /* Latest internal 1/4 VBAT * 4 (mV) */
    uint16_t filt_vbat_mv;       /* Estimated LiPo cell voltage (mV) */
    uint32_t idle_ms;            /* Elapsed inactivity time (ms) */
    uint32_t sleep_timeout_ms;   /* Effective current sleep deadline (0 = disabled) */
    uint32_t sample_cnt;         /* Total battery poll samples */
    uint8_t  low_cnt;
    uint8_t  crit_cnt;
    uint8_t  full_cnt;
    uint8_t  chg_cnt;
} hw_power_info_t;

/* Release BR23 P33 IO pad latch, register wakeup table & capture reset/wakeup source.
 * Must run BEFORE board GPIO init or peripheral/switch scans on soft-poweroff cold wake. */
void hw_power_early_init(void);

/* Initialize power/battery state machine & take initial battery reading */
void hw_power_init(uint8_t init_vbus);

/* Poll PB4 + internal VBAT SARADC (call every 500 ms when BT RF cal is not running) */
void hw_power_poll_battery(uint32_t now_ms, uint8_t vbus, uint8_t motor_busy);

/* Notify power manager of user/host activity (resets idle auto-sleep timer) */
void hw_power_note_activity(uint32_t now_ms);

/* Configure idle auto-sleep minutes (0 = never, 1..60; default 10 min) */
void hw_power_set_sleep_min(uint8_t mins);
uint8_t hw_power_get_sleep_min(void);

/* Update state (ACTIVE / OFF_CHARGE / CRIT_SHUTDOWN) & evaluate auto-sleep timeouts.
 * Returns non-zero hw_sleep_reason_t if caller should immediately enter P33 soft poweroff. */
hw_sleep_reason_t hw_power_eval_sleep(uint32_t now_ms, uint8_t vbus,
                                      uint8_t is_off_switch, uint8_t is_connected);

/* Consume 1-shot plug-in double-flash event for the LED state machine */
int hw_power_consume_plug_flash(void);

/* Execute 8-step anti-leakage peripheral shutdown & enter BR23 P33 µA soft poweroff.
 * Returns -1 without sleeping if VBUS is HIGH and force_with_vbus == 0 (caller enters Off-Charge). */
int hw_power_enter_soft_poweroff(hw_sleep_reason_t reason, int force_with_vbus);

/* Snapshot live power/battery/charge/sleep telemetry */
void hw_power_get_info(hw_power_info_t *out);

/* Human-readable short reason name for CDC diagnostics */
const char *hw_power_reason_str(hw_sleep_reason_t r);

/* Disconnected wireless idle timeout (30 s) & OFF-switch slide debounce (700 ms) */
#define HW_POWER_DISCONN_SLEEP_MS      30000U
#define HW_POWER_OFF_SW_SLEEP_DELAY_MS 700U
#define HW_POWER_STICK_ACT_THRESH      4900
#define HW_POWER_GYRO_ACT_THRESH       400 /* ~28 deg/s, safely above <=250 LSB desk noise */

static inline uint8_t hw_power_input_is_active(uint32_t raw_buttons, uint8_t raw_dpad,
                                               int16_t lx, int16_t ly, int16_t rx, int16_t ry,
                                               uint8_t gyro_en,
                                               int16_t gx, int16_t gy, int16_t gz)
{
    if (raw_buttons != 0U || raw_dpad != 8U ||
        lx > HW_POWER_STICK_ACT_THRESH || lx < -HW_POWER_STICK_ACT_THRESH ||
        ly > HW_POWER_STICK_ACT_THRESH || ly < -HW_POWER_STICK_ACT_THRESH ||
        rx > HW_POWER_STICK_ACT_THRESH || rx < -HW_POWER_STICK_ACT_THRESH ||
        ry > HW_POWER_STICK_ACT_THRESH || ry < -HW_POWER_STICK_ACT_THRESH) {
        return 1U;
    }
    if (gyro_en && (gx > HW_POWER_GYRO_ACT_THRESH || gx < -HW_POWER_GYRO_ACT_THRESH ||
                    gy > HW_POWER_GYRO_ACT_THRESH || gy < -HW_POWER_GYRO_ACT_THRESH ||
                    gz > HW_POWER_GYRO_ACT_THRESH || gz < -HW_POWER_GYRO_ACT_THRESH)) {
        return 1U;
    }
    return 0U;
}

/* Pure host-testable auto-sleep timer FSM (used directly by hw_power.c) */
typedef struct {
    uint32_t last_act_ms;
    uint32_t disconn_start_ms;
    uint32_t crit_start_ms;
    uint32_t off_start_ms;
    uint8_t  crit_timer_active;
    uint8_t  off_timer_active;
    uint8_t  prev_connected;
    uint8_t  prev_vbus;
} hw_power_sleep_fsm_t;

static inline void hw_power_sleep_fsm_init(hw_power_sleep_fsm_t *fsm,
                                           uint32_t now_ms, uint8_t init_vbus)
{
    fsm->last_act_ms       = now_ms;
    fsm->disconn_start_ms  = now_ms;
    fsm->crit_start_ms     = 0U;
    fsm->off_start_ms      = 0U;
    fsm->crit_timer_active = 0U;
    fsm->off_timer_active  = 0U;
    fsm->prev_connected    = 0U;
    fsm->prev_vbus         = init_vbus ? 1U : 0U;
}

static inline void hw_power_sleep_fsm_note_activity(hw_power_sleep_fsm_t *fsm, uint32_t now_ms)
{
    fsm->last_act_ms      = now_ms;
    fsm->disconn_start_ms = now_ms;
}

static inline hw_sleep_reason_t hw_power_sleep_fsm_eval(hw_power_sleep_fsm_t *fsm,
                                                        uint32_t now_ms,
                                                        uint8_t vbus,
                                                        uint8_t is_off_switch,
                                                        uint8_t is_connected,
                                                        uint8_t crit_low_batt,
                                                        uint8_t sleep_min,
                                                        uint8_t *state_out,
                                                        uint32_t *idle_ms_out,
                                                        uint32_t *timeout_ms_out)
{
    uint8_t vbus_on = vbus ? 1U : 0U;
    uint8_t conn_on = is_connected ? 1U : 0U;

    /* 1. Plugged into USB (VBUS=1): NEVER enter P33 soft poweroff; use Off-Charge if switch=OFF */
    if (vbus_on) {
        fsm->crit_timer_active = 0U;
        fsm->off_timer_active  = 0U;
        fsm->prev_connected    = conn_on;
        fsm->prev_vbus         = 1U;
        fsm->disconn_start_ms  = now_ms;
        if (state_out)      *state_out      = is_off_switch ? (uint8_t)HW_PWR_OFF_CHARGE : (uint8_t)HW_PWR_ACTIVE;
        if (idle_ms_out)    *idle_ms_out    = (uint32_t)(now_ms - fsm->last_act_ms);
        if (timeout_ms_out) *timeout_ms_out = 0U;
        return HW_SLEEP_NONE;
    }

    /* Freshly unplugged from USB (1 -> 0): start a fresh grace/idle window */
    if (fsm->prev_vbus) {
        fsm->prev_vbus        = 0U;
        fsm->last_act_ms      = now_ms;
        fsm->disconn_start_ms = now_ms;
    }

    /* 2. Unplugged + rear switch sustained in OFF (>= 700 ms) -> P33 soft poweroff */
    if (is_off_switch) {
        fsm->prev_connected   = conn_on;
        fsm->disconn_start_ms = now_ms;
        if (state_out)      *state_out      = (uint8_t)HW_PWR_ACTIVE;
        if (idle_ms_out)    *idle_ms_out    = (uint32_t)(now_ms - fsm->last_act_ms);
        if (timeout_ms_out) *timeout_ms_out = HW_POWER_OFF_SW_SLEEP_DELAY_MS;
        if (!fsm->off_timer_active) {
            fsm->off_timer_active = 1U;
            fsm->off_start_ms     = now_ms;
        }
        if ((uint32_t)(now_ms - fsm->off_start_ms) >= HW_POWER_OFF_SW_SLEEP_DELAY_MS) {
            return HW_SLEEP_SWITCH_OFF;
        }
        return HW_SLEEP_NONE;
    }
    fsm->off_timer_active = 0U;

    /* 3. Unplugged + sustained critical low battery (<= 3.39 V) -> 2s fast red flash -> poweroff */
    if (crit_low_batt) {
        if (state_out) *state_out = (uint8_t)HW_PWR_CRIT_SHUTDOWN;
        if (!fsm->crit_timer_active) {
            fsm->crit_timer_active = 1U;
            fsm->crit_start_ms     = now_ms;
        }
        if (idle_ms_out)    *idle_ms_out    = (uint32_t)(now_ms - fsm->last_act_ms);
        if (timeout_ms_out) *timeout_ms_out = 2000U;
        if ((uint32_t)(now_ms - fsm->crit_start_ms) >= 2000U) {
            return HW_SLEEP_CRIT_LOW_BATT;
        }
        return HW_SLEEP_NONE;
    }
    fsm->crit_timer_active = 0U;
    if (state_out) *state_out = (uint8_t)HW_PWR_ACTIVE;

    /* 4. Unplugged idle auto-sleep timer */
    uint32_t limit_ms = (uint32_t)sleep_min * 60000U;
    uint32_t elapsed_ms;
    if (conn_on) {
        fsm->prev_connected   = 1U;
        fsm->disconn_start_ms = now_ms;
        elapsed_ms            = (uint32_t)(now_ms - fsm->last_act_ms);
    } else {
        /* On wireless disconnect (1 -> 0), grant a full fresh DISCONN_SLEEP_MS reconnect window
         * instead of inheriting prior connected idle_ms and sleeping immediately. */
        if (fsm->prev_connected) {
            fsm->prev_connected   = 0U;
            fsm->disconn_start_ms = now_ms;
            fsm->last_act_ms      = now_ms;
        }
        if (limit_ms == 0U || limit_ms > HW_POWER_DISCONN_SLEEP_MS) {
            limit_ms = HW_POWER_DISCONN_SLEEP_MS;
        }
        elapsed_ms = (uint32_t)(now_ms - fsm->disconn_start_ms);
    }

    if (idle_ms_out)    *idle_ms_out    = elapsed_ms;
    if (timeout_ms_out) *timeout_ms_out = limit_ms;

    if (limit_ms > 0U && elapsed_ms >= limit_ms) {
        return conn_on ? HW_SLEEP_IDLE_TIMEOUT : HW_SLEEP_DISCONN_TIMEOUT;
    }
    return HW_SLEEP_NONE;
}

#endif /* __HW_POWER_H__ */
