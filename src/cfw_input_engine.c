/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Advanced Gamepad Input Engine for chitu-pro2-cfw (M3.1).
 */
#include <stdint.h>
#include <stddef.h>
#include "hw_haptics.h"
#include "hw_input.h"
#include "cfw_input_engine.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);

/* Canonical 30-bit macro bitmask aliases (defined in cfw_cfg_store.h) */
#define MMASK_BTN_ALL   CFW_MMASK_BTN_ALL
#define MMASK_DP_SHIFT  CFW_MMASK_DP_SHIFT
#define MMASK_LS_SHIFT  CFW_MMASK_LS_SHIFT
#define MMASK_RS_SHIFT  CFW_MMASK_RS_SHIFT

#define STICK_MACRO_THRESH   18000  /* ~55% deflection for macro stick 8-way capture */
#define STICK_COMBO_HI       21000  /* ~64% deflection to trigger CFG+Stick step */
#define STICK_COMBO_LO       10000  /* hysteresis release threshold */
#define MACRO_REC_HOLD_MS    3000U  /* Hold M (M3) alone 3.0s -> on-controller macro record */
#define MACRO_CLEAR_HOLD_MS  6000U  /* Hold M (M3) alone 6.0s -> clear all paddle macros */
#define MACRO_REC_TIMEOUT_MS 30000U /* Auto-abort recording after 30s idle */
#define BLE_STEP_Q_CAP       16U

typedef struct {
    uint8_t  active;
    uint8_t  looping;
    uint8_t  in_gap;
    uint8_t  step_idx;
    uint32_t phase_start_ms;
} macro_play_rt_t;

typedef struct {
    uint8_t          mode;          /* cfw_macro_rec_mode_t */
    uint8_t          step_cnt;
    uint8_t          has_prev;
    uint8_t          wait_release;  /* Wait for trigger button release on entry */
    uint32_t         start_ms;
    uint32_t         state_ms;
    uint32_t         cur_mask;
    cfw_macro_step_t steps[CFW_MACRO_MAX_STEPS];
} macro_rec_rt_t;

static uint32_t             g_prev_raw_btns;
static uint8_t              g_prev_raw_udlr;

/* CFG & M3 on-controller shortcut modifier tracking */
static uint8_t              g_cfg_prev_down;
static uint8_t              g_cfg_mod_blocked;
static uint8_t              g_cfg_pair_inhibited;
static uint8_t              g_cfg_rs_y_latch;
static uint8_t              g_cfg_ls_y_latch;
static uint8_t              g_m3_hold_active;
static uint8_t              g_m3_hold_aborted;
static uint8_t              g_m3_rec_triggered;
static uint8_t              g_m3_short_release;
static uint8_t              g_m3_cancel_consumed;
static uint8_t              g_m_combo_consumed[CFW_MACRO_SLOTS];
static uint32_t             g_m3_down_ms;

/* Curve & motion toggle latches */
static uint8_t              g_stick_method_latched[2];
static uint8_t              g_prev_stick_mkey[2];
static uint8_t              g_motion_latched;
static uint8_t              g_prev_motion_key;
static uint8_t              g_motion_sec_latched;
static uint8_t              g_prev_motion_sec_key;

/* 20-slot Turbo runtime state */
static uint8_t              g_turbo_prev_pressed[CFW_TURBO_SLOTS];
static uint8_t              g_turbo_auto_on[CFW_TURBO_SLOTS];
static uint8_t              g_turbo_combo_lock[CFW_TURBO_SLOTS];
static uint32_t             g_turbo_phase_ms[CFW_TURBO_SLOTS];
static uint8_t              g_turbo_firing_now;
static uint8_t              g_turbo_rate_now;

/* 3-slot Macro playback + recording runtime state */
static uint8_t              g_macro_prev_key[CFW_MACRO_SLOTS];
static macro_play_rt_t      g_macro_play[CFW_MACRO_SLOTS];
static macro_rec_rt_t       g_macro_rec;

/* BLE live macro step ring (`0x48` / `0x49`) */
static cfw_ble_macro_step_t g_ble_step_q[BLE_STEP_Q_CAP];
static uint8_t              g_ble_q_head;
static uint8_t              g_ble_q_tail;
static uint8_t              g_ble_rec_done;

/* UI feedback cues for main loop */
static uint8_t              g_op_flash_cnt;
static uint8_t              g_rumble_cue_pending;
static uint16_t             g_rumble_cue_hz;
static uint8_t              g_rumble_cue_pct;
static uint16_t             g_rumble_cue_ms;

static void stage_rumble(uint16_t hz, uint8_t pct, uint16_t ms)
{
    g_rumble_cue_hz      = hz;
    g_rumble_cue_pct     = pct;
    g_rumble_cue_ms      = ms;
    g_rumble_cue_pending = 1U;
}

static void stage_op_flash(uint8_t blinks)
{
    g_op_flash_cnt = blinks;
}

static uint32_t isqrt32(uint32_t n)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30;
    while (bit > n) {
        bit >>= 2;
    }
    while (bit != 0U) {
        if (n >= res + bit) {
            n -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

static int16_t clamp_i16(int32_t v)
{
    if (v > 32767)  return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static uint8_t preset_to_hz(uint8_t preset)
{
    if (preset == 0U) return 5U;
    if (preset == 2U) return 12U;
    return 8U;
}

static uint8_t udlr_from_axes(int16_t x, int16_t y, int16_t thresh)
{
    uint8_t m = 0U;
    if (y >  thresh) m |= 0x01U; /* UP */
    if (y < -thresh) m |= 0x02U; /* DOWN */
    if (x < -thresh) m |= 0x04U; /* LEFT */
    if (x >  thresh) m |= 0x08U; /* RIGHT */
    return m;
}

static void axes_from_udlr(uint8_t m, int16_t *ox, int16_t *oy)
{
    int32_t x = 0, y = 0;
    if (m & 0x04U) x -= 32767;
    if (m & 0x08U) x += 32767;
    if (m & 0x02U) y -= 32767;
    if (m & 0x01U) y += 32767;
    if (x != 0 && y != 0) {
        /* ~0.7071 circular full deflection */
        x = (x * 23170) / 32767;
        y = (y * 23170) / 32767;
    }
    *ox = clamp_i16(x);
    *oy = clamp_i16(y);
}

static uint8_t kr_dir_to_udlr(uint8_t low_nib)
{
    switch (low_nib) {
    case 1U: return 0x04U; /* L */
    case 2U: return 0x08U; /* R */
    case 3U: return 0x01U; /* U */
    case 4U: return 0x02U; /* D */
    case 5U: return 0x05U; /* LU */
    case 6U: return 0x09U; /* RU */
    case 7U: return 0x06U; /* LD */
    case 8U: return 0x0AU; /* RD */
    default: return 0U;
    }
}

static uint8_t udlr_to_kr_dir(uint8_t udlr, uint8_t base_hi)
{
    switch (udlr & 0x0FU) {
    case 0x04U: return (uint8_t)(base_hi | 0x01U); /* L */
    case 0x08U: return (uint8_t)(base_hi | 0x02U); /* R */
    case 0x01U: return (uint8_t)(base_hi | 0x03U); /* U */
    case 0x02U: return (uint8_t)(base_hi | 0x04U); /* D */
    case 0x05U: return (uint8_t)(base_hi | 0x05U); /* LU */
    case 0x09U: return (uint8_t)(base_hi | 0x06U); /* RU */
    case 0x06U: return (uint8_t)(base_hi | 0x07U); /* LD */
    case 0x0AU: return (uint8_t)(base_hi | 0x08U); /* RD */
    default:    return 0U;
    }
}

uint32_t cfw_macro_keys_to_mask(const uint8_t *kr_keys, uint8_t cnt)
{
    uint32_t mask = 0U;
    if (kr_keys == NULL) {
        return 0U;
    }
    for (uint8_t i = 0U; i < cnt; i++) {
        uint8_t k = kr_keys[i];
        if (k >= 0xD1U && k <= 0xD8U) {
            mask |= ((uint32_t)kr_dir_to_udlr((uint8_t)(k - 0xD0U)) << MMASK_DP_SHIFT);
        } else if (k >= 0xE1U && k <= 0xE8U) {
            mask |= ((uint32_t)kr_dir_to_udlr((uint8_t)(k - 0xE0U)) << MMASK_LS_SHIFT);
        } else if (k >= 0xF1U && k <= 0xF8U) {
            mask |= ((uint32_t)kr_dir_to_udlr((uint8_t)(k - 0xF0U)) << MMASK_RS_SHIFT);
        } else {
            uint8_t d = 0U;
            uint32_t b = cfw_kr_to_gp_btn(k, &d);
            mask |= (b & MMASK_BTN_ALL);
            mask |= ((uint32_t)d << MMASK_DP_SHIFT);
        }
    }
    return mask;
}

uint8_t cfw_macro_mask_to_keys(uint32_t mask, uint8_t *out_keys, uint8_t max_keys)
{
    if (out_keys == NULL || max_keys == 0U) {
        return 0U;
    }
    static const struct { uint32_t bit; uint8_t kr; } bmap[] = {
        { GP_BTN_A, KR_KEY_A },       { GP_BTN_B, KR_KEY_B },
        { GP_BTN_X, KR_KEY_X },       { GP_BTN_Y, KR_KEY_Y },
        { GP_BTN_L, KR_KEY_L },       { GP_BTN_R, KR_KEY_R },
        { GP_BTN_ZL, KR_KEY_ZL },     { GP_BTN_ZR, KR_KEY_ZR },
        { GP_BTN_LS, KR_KEY_L3 },     { GP_BTN_RS, KR_KEY_R3 },
        { GP_BTN_MINUS, KR_KEY_MINUS }, { GP_BTN_PLUS, KR_KEY_PLUS },
        { GP_BTN_CAPTURE, KR_KEY_CAPTURE }, { GP_BTN_HOME, KR_KEY_HOME },
    };
    uint8_t n = 0U;
    for (uint32_t i = 0U; i < (sizeof(bmap) / sizeof(bmap[0])) && n < max_keys; i++) {
        if (mask & bmap[i].bit) {
            out_keys[n++] = bmap[i].kr;
        }
    }
    uint8_t dp = udlr_to_kr_dir((uint8_t)((mask >> MMASK_DP_SHIFT) & 0x0FU), 0xD0U);
    if (dp != 0U && n < max_keys) out_keys[n++] = dp;
    uint8_t ls = udlr_to_kr_dir((uint8_t)((mask >> MMASK_LS_SHIFT) & 0x0FU), 0xE0U);
    if (ls != 0U && n < max_keys) out_keys[n++] = ls;
    uint8_t rs = udlr_to_kr_dir((uint8_t)((mask >> MMASK_RS_SHIFT) & 0x0FU), 0xF0U);
    if (rs != 0U && n < max_keys) out_keys[n++] = rs;
    return n;
}

static int raw_kr_is_pressed(uint8_t kr_code, uint32_t btns, uint8_t udlr)
{
    if (kr_code == KR_KEY_NONE) {
        return 0;
    }
    uint8_t d = 0U;
    uint32_t b = cfw_kr_to_gp_btn(kr_code, &d);
    if (b != 0U) {
        return ((btns & b) != 0U) ? 1 : 0;
    }
    if (d != 0U) {
        return ((udlr & d) == d) ? 1 : 0;
    }
    return 0;
}

/* Evaluate 3-point piecewise-linear curve on input `in_1000` (0..1000 -> 0..1000) */
static uint32_t eval_curve3_1000(uint32_t in_1000, const uint8_t px[3], const uint8_t py[3])
{
    uint32_t x[5] = { 0U, (uint32_t)px[0] * 10U, (uint32_t)px[1] * 10U, (uint32_t)px[2] * 10U, 1000U };
    uint32_t y[5] = { 0U, (uint32_t)py[0] * 10U, (uint32_t)py[1] * 10U, (uint32_t)py[2] * 10U, 1000U };

    /* Guard monotonic X knots; fall back to linear if malformed */
    for (uint32_t i = 1U; i < 5U; i++) {
        if (x[i] < x[i - 1U] || y[i] > 1000U) {
            return in_1000;
        }
    }
    if (in_1000 >= 1000U) {
        return 1000U;
    }
    for (uint32_t s = 0U; s < 4U; s++) {
        if (in_1000 <= x[s + 1U]) {
            uint32_t dx = x[s + 1U] - x[s];
            if (dx == 0U) {
                return y[s + 1U];
            }
            int32_t dy = (int32_t)y[s + 1U] - (int32_t)y[s];
            int32_t out = (int32_t)y[s] + ((int32_t)(in_1000 - x[s]) * dy) / (int32_t)dx;
            if (out < 0)     return 0U;
            if (out > 1000)  return 1000U;
            return (uint32_t)out;
        }
    }
    return in_1000;
}

static uint32_t eval_curve2_1000(uint32_t in_1000, const uint8_t px[2], const uint8_t py[2])
{
    uint8_t x3[3] = { px[0], px[1], 100U };
    uint8_t y3[3] = { py[0], py[1], 100U };
    return eval_curve3_1000(in_1000, x3, y3);
}

/* Compute radial magnitude of (x, y) without 32-bit squaring overflow */
static uint32_t radial_mag_u32(int32_t x, int32_t y)
{
    uint32_t ux = (x < 0) ? (0U - (uint32_t)x) : (uint32_t)x;
    uint32_t uy = (y < 0) ? (0U - (uint32_t)y) : (uint32_t)y;
    uint32_t shift = 0U;
    while ((ux > 32767U || uy > 32767U) && shift < 16U) {
        ux >>= 1;
        uy >>= 1;
        shift++;
    }
    uint32_t mag = isqrt32(ux * ux + uy * uy);
    if (shift > 0U && mag > (0xFFFFFFFFU >> shift)) {
        return 0xFFFFFFFFU;
    }
    return mag << shift;
}

/* Rescale (x, y) radially to target_mag while preserving exact vector angle */
static void radial_scale_i32(int32_t *io_x, int32_t *io_y, uint32_t target_mag)
{
    int32_t  x  = *io_x;
    int32_t  y  = *io_y;
    uint32_t ux = (x < 0) ? (0U - (uint32_t)x) : (uint32_t)x;
    uint32_t uy = (y < 0) ? (0U - (uint32_t)y) : (uint32_t)y;
    while (ux > 32767U || uy > 32767U) {
        x /= 2;
        y /= 2;
        ux = (x < 0) ? (0U - (uint32_t)x) : (uint32_t)x;
        uy = (y < 0) ? (0U - (uint32_t)y) : (uint32_t)y;
    }
    uint32_t mag = isqrt32(ux * ux + uy * uy);
    if (mag == 0U) {
        *io_x = 0;
        *io_y = 0;
        return;
    }
    *io_x = (x * (int32_t)target_mag) / (int32_t)mag;
    *io_y = (y * (int32_t)target_mag) / (int32_t)mag;
}

/* Evaluate 3-point piecewise-linear curve directly on [0..max_mag] with exact identity preservation */
static uint32_t eval_curve3_mag(uint32_t mag, uint32_t max_mag,
                                const uint8_t px[3], const uint8_t py[3])
{
    if (mag == 0U || max_mag == 0U) {
        return 0U;
    }
    if (mag >= max_mag) {
        return max_mag;
    }
    if (px[0] == py[0] && px[1] == py[1] && px[2] == py[2]
        && px[0] <= px[1] && px[1] <= px[2] && px[2] <= 100U) {
        return mag;
    }
    for (uint32_t i = 0U; i < 3U; i++) {
        if (px[i] > 100U || py[i] > 100U) {
            return mag;
        }
    }
    uint32_t x[5] = {
        0U,
        (max_mag * (uint32_t)px[0]) / 100U,
        (max_mag * (uint32_t)px[1]) / 100U,
        (max_mag * (uint32_t)px[2]) / 100U,
        max_mag
    };
    uint32_t y[5] = {
        0U,
        (max_mag * (uint32_t)py[0]) / 100U,
        (max_mag * (uint32_t)py[1]) / 100U,
        (max_mag * (uint32_t)py[2]) / 100U,
        max_mag
    };
    for (uint32_t i = 1U; i < 5U; i++) {
        if (x[i] < x[i - 1U]) {
            return mag;
        }
    }
    for (uint32_t s = 0U; s < 4U; s++) {
        if (mag <= x[s + 1U]) {
            uint32_t dx = x[s + 1U] - x[s];
            if (dx == 0U) {
                return y[s + 1U];
            }
            int32_t dy = (int32_t)y[s + 1U] - (int32_t)y[s];
            int32_t out = (int32_t)y[s] + ((int32_t)(mag - x[s]) * dy) / (int32_t)dx;
            if (out < 0)                return 0U;
            if (out > (int32_t)max_mag) return max_mag;
            return (uint32_t)out;
        }
    }
    return mag;
}

static void shape_stick_pair(int16_t *io_x, int16_t *io_y, uint32_t s_idx,
                             const cfw_stick_cfg_t *sc, uint32_t raw_btns, uint8_t raw_udlr)
{
    /* Update curve activation / toggle key latch BEFORE zero-coordinate early return
     * so tapping the toggle key while the stick is centered still latches cleanly. */
    int curve_on = 1;
    if (sc->method == 1U) {
        curve_on                      = raw_kr_is_pressed(sc->method_key, raw_btns, raw_udlr);
        g_prev_stick_mkey[s_idx]      = 0U;
        g_stick_method_latched[s_idx] = 0U;
    } else if (sc->method == 2U) {
        int now_m = raw_kr_is_pressed(sc->method_key, raw_btns, raw_udlr);
        if (now_m && !g_prev_stick_mkey[s_idx]) {
            g_stick_method_latched[s_idx] ^= 1U;
        }
        g_prev_stick_mkey[s_idx] = (uint8_t)now_m;
        curve_on                 = g_stick_method_latched[s_idx] ? 1 : 0;
    } else {
        g_prev_stick_mkey[s_idx]      = 0U;
        g_stick_method_latched[s_idx] = 0U;
    }

    int32_t x = *io_x;
    int32_t y = *io_y;
    if (x == 0 && y == 0) {
        return;
    }

    uint32_t ux  = (uint32_t)((x < 0) ? -x : x);
    uint32_t uy  = (uint32_t)((y < 0) ? -y : y);
    uint32_t mag = isqrt32(ux * ux + uy * uy);
    if (mag == 0U) {
        return;
    }

    uint32_t in_1000  = (mag >= 32767U) ? 1000U : ((mag * 1000U) / 32767U);
    uint32_t out_1000 = curve_on ? eval_curve3_1000(in_1000, sc->pt_x, sc->pt_y) : in_1000;

    if (sc->dead_comp > 0U && out_1000 > 0U) {
        uint32_t dc = ((sc->dead_comp > 100U) ? 100U : (uint32_t)sc->dead_comp) * 10U;
        out_1000 = dc + ((out_1000 * (1000U - dc)) / 1000U);
    }
    if (sc->dead_back_comp > 0U && out_1000 > 0U) {
        uint32_t bc = ((sc->dead_back_comp > 100U) ? 100U : (uint32_t)sc->dead_back_comp) * 10U;
        if (bc >= 1000U || out_1000 >= (1000U - bc)) {
            out_1000 = 1000U;
        } else {
            out_1000 = (out_1000 * 1000U) / (1000U - bc);
        }
    }

    uint32_t new_mag = (out_1000 * 32767U) / 1000U;
    int32_t  nx      = (x * (int32_t)new_mag) / (int32_t)mag;
    int32_t  ny      = (y * (int32_t)new_mag) / (int32_t)mag;

    /* Square trajectory expansion (`0x3F/15` = 1): project circle onto square perimeter */
    if (sc->trajectory == 1U) {
        uint32_t anx = (uint32_t)((nx < 0) ? -nx : nx);
        uint32_t any = (uint32_t)((ny < 0) ? -ny : ny);
        uint32_t mxy = (anx >= any) ? anx : any;
        if (mxy > 0U && new_mag > 0U) {
            nx = (nx * (int32_t)new_mag) / (int32_t)mxy;
            ny = (ny * (int32_t)new_mag) / (int32_t)mxy;
        }
    }

    *io_x = clamp_i16(nx);
    *io_y = clamp_i16(ny);
}

static uint16_t shape_trigger(uint16_t raw_1023, const cfw_trig_cfg_t *tc)
{
    if (raw_1023 == 0U) {
        return 0U;
    }
    if (tc->quick_sw == 1U) {
        return 1023U;
    }
    uint32_t in_1000 = ((uint32_t)raw_1023 * 1000U) / 1023U;
    uint32_t s_1000  = (uint32_t)((tc->start < 99U) ? tc->start : 0U) * 10U;
    uint32_t e_1000  = (uint32_t)((tc->end > tc->start && tc->end <= 100U) ? tc->end : 100U) * 10U;
    if (in_1000 <= s_1000) {
        return 0U;
    }
    if (in_1000 >= e_1000) {
        in_1000 = 1000U;
    } else {
        in_1000 = ((in_1000 - s_1000) * 1000U) / (e_1000 - s_1000);
    }
    uint32_t out_1000 = (tc->pt_cnt >= 2U) ? eval_curve2_1000(in_1000, tc->pt_x, tc->pt_y) : in_1000;
    uint32_t out_1023 = (out_1000 * 1023U) / 1000U;
    return (out_1023 > 1023U) ? 1023U : (uint16_t)out_1023;
}

static void push_ble_macro_step(uint8_t idx, const cfw_macro_step_t *st)
{
    uint8_t next = (uint8_t)((g_ble_q_head + 1U) % BLE_STEP_Q_CAP);
    if (next == g_ble_q_tail) {
        return;
    }
    cfw_ble_macro_step_t *dst = &g_ble_step_q[g_ble_q_head];
    dst->step_idx = idx;
    dst->hold_ms  = st->hold_ms;
    dst->gap_ms   = st->gap_ms;
    dst->key_cnt  = cfw_macro_mask_to_keys(st->key_mask, dst->keys, (uint8_t)sizeof(dst->keys));
    g_ble_q_head  = next;
}

static void macro_rec_start_internal(cfw_macro_rec_mode_t mode, uint32_t now_ms)
{
    memset(&g_macro_rec, 0, sizeof(g_macro_rec));
    g_macro_rec.mode         = (uint8_t)mode;
    g_macro_rec.wait_release = 1U;
    g_macro_rec.start_ms     = now_ms;
    g_macro_rec.state_ms     = now_ms;
}

static void macro_rec_finalize_tail(uint32_t now_ms)
{
    if (!g_macro_rec.has_prev || g_macro_rec.step_cnt == 0U) {
        return;
    }
    uint32_t dt = now_ms - g_macro_rec.state_ms;
    if (dt > 30000U) dt = 30000U;
    cfw_macro_step_t *last = &g_macro_rec.steps[g_macro_rec.step_cnt - 1U];
    if (g_macro_rec.cur_mask != 0U) {
        last->hold_ms = (dt < 8U) ? 8U : (uint16_t)dt;
    } else {
        last->gap_ms = (uint16_t)dt;
    }
    if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
        push_ble_macro_step((uint8_t)(g_macro_rec.step_cnt - 1U), last);
    }
    g_macro_rec.has_prev = 0U;
}

static void macro_rec_step_tick(const gp_state_t *raw_in, uint32_t now_ms)
{
    if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_IDLE) {
        return;
    }
    if ((uint32_t)(now_ms - g_macro_rec.start_ms) >= MACRO_REC_TIMEOUT_MS) {
        if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
            macro_rec_finalize_tail(now_ms);
            g_ble_rec_done = 1U;
        }
        g_macro_rec.mode = (uint8_t)CFW_MACRO_REC_IDLE;
        stage_rumble(120U, 40U, 100U);
        return;
    }

    uint32_t rb = raw_in->buttons;
    if (g_macro_rec.wait_release) {
        /* Keep holding M to 6.0s total -> clear all paddle macros */
        if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_ON_CTRL && (rb & GP_BTN_M3)) {
            if ((uint32_t)(now_ms - g_m3_down_ms) >= MACRO_CLEAR_HOLD_MS) {
                cfw_cfg_t *cfg = cfw_cfg_mut();
                for (uint32_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
                    cfg->macro[m].enabled    = 0U;
                    cfg->macro[m].step_count = 0U;
                    memset(cfg->macro[m].steps, 0, sizeof(cfg->macro[m].steps));
                    g_macro_play[m].active  = 0U;
                    g_macro_play[m].looping = 0U;
                }
                cfw_cfg_mark_dirty(now_ms);
                g_macro_rec.mode       = (uint8_t)CFW_MACRO_REC_IDLE;
                g_m_combo_consumed[2]  = 1U;
                stage_rumble(140U, 60U, 200U);
                stage_op_flash(3U);
            }
            return;
        }
        if ((rb & (GP_BTN_CFG | GP_BTN_M1 | GP_BTN_M2 | GP_BTN_M3)) == 0U) {
            g_macro_rec.wait_release = 0U;
            g_macro_rec.state_ms     = now_ms;
        }
        return;
    }

    /* On-controller save/cancel triggers (Stock 0.22: GL/GR binds & saves, M or CFG cancels) */
    if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_ON_CTRL) {
        if (rb & (GP_BTN_CFG | GP_BTN_M3)) {
            g_macro_rec.mode = (uint8_t)CFW_MACRO_REC_IDLE;
            if (rb & GP_BTN_M3) {
                g_m_combo_consumed[2] = 1U;
            }
            stage_rumble(120U, 35U, 80U);
            return;
        }
        int save_slot = -1;
        if (rb & GP_BTN_M1)      save_slot = 0;
        else if (rb & GP_BTN_M2) save_slot = 1;

        if (save_slot >= 0) {
            macro_rec_finalize_tail(now_ms);
            cfw_cfg_t        *cfg = cfw_cfg_mut();
            cfw_macro_slot_t *ms  = &cfg->macro[save_slot];
            memset(ms->steps, 0, sizeof(ms->steps));
            ms->step_count = g_macro_rec.step_cnt;
            if (ms->step_count > 0U) {
                memcpy(ms->steps, g_macro_rec.steps,
                       (size_t)ms->step_count * sizeof(cfw_macro_step_t));
                ms->enabled        = 1U;
                ms->trigger_method = 1U; /* Play-to-End default; CFG+Key toggles loop */
            } else {
                ms->enabled        = 0U;
            }
            cfw_cfg_mark_dirty(now_ms);
            g_macro_rec.mode                = (uint8_t)CFW_MACRO_REC_IDLE;
            g_m_combo_consumed[save_slot]   = 1U;
            g_macro_play[save_slot].active  = 0U;
            g_macro_play[save_slot].looping = 0U;
            stage_rumble(200U, 55U, 150U);
            stage_op_flash(ms->enabled ? 2U : 1U);
            return;
        }
    }

    /* Build current recordable 30-bit input mask (buttons + DPad + 8-way sticks) */
    uint8_t  dp_m = hw_input_dpad_to_udlr(raw_in->dpad);
    uint8_t  ls_m = udlr_from_axes(raw_in->lx, raw_in->ly, STICK_MACRO_THRESH);
    uint8_t  rs_m = udlr_from_axes(raw_in->rx, raw_in->ry, STICK_MACRO_THRESH);
    uint32_t mask = (rb & (MMASK_BTN_ALL & ~GP_BTN_HOME))
                  | ((uint32_t)dp_m << MMASK_DP_SHIFT)
                  | ((uint32_t)ls_m << MMASK_LS_SHIFT)
                  | ((uint32_t)rs_m << MMASK_RS_SHIFT);

    if (mask == g_macro_rec.cur_mask) {
        return;
    }

    uint32_t dt = now_ms - g_macro_rec.state_ms;
    if (dt > 30000U) dt = 30000U;

    if (g_macro_rec.cur_mask != 0U && g_macro_rec.step_cnt > 0U) {
        /* Closing active key hold interval */
        g_macro_rec.steps[g_macro_rec.step_cnt - 1U].hold_ms = (dt < 8U) ? 8U : (uint16_t)dt;
    } else if (g_macro_rec.cur_mask == 0U && g_macro_rec.has_prev && g_macro_rec.step_cnt > 0U) {
        /* Closing gap interval before next key press -> emit BLE 0x48 for completed step */
        cfw_macro_step_t *prev = &g_macro_rec.steps[g_macro_rec.step_cnt - 1U];
        prev->gap_ms = (uint16_t)dt;
        if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
            push_ble_macro_step((uint8_t)(g_macro_rec.step_cnt - 1U), prev);
        }
    }

    if (mask != 0U) {
        if (g_macro_rec.cur_mask != 0U && g_macro_rec.step_cnt > 0U
            && g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
            /* Direct transition chord A -> chord B with 0ms gap */
            push_ble_macro_step((uint8_t)(g_macro_rec.step_cnt - 1U),
                                &g_macro_rec.steps[g_macro_rec.step_cnt - 1U]);
        }
        if (g_macro_rec.step_cnt < CFW_MACRO_MAX_STEPS) {
            cfw_macro_step_t *ns = &g_macro_rec.steps[g_macro_rec.step_cnt++];
            ns->key_mask         = mask;
            ns->hold_ms          = 20U;
            ns->gap_ms           = 0U;
            g_macro_rec.has_prev = 1U;
        } else if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
            g_ble_rec_done   = 1U;
            g_macro_rec.mode = (uint8_t)CFW_MACRO_REC_IDLE;
            return;
        }
    }

    g_macro_rec.cur_mask = mask;
    g_macro_rec.state_ms = now_ms;
}

static void toggle_turbo_key(uint8_t kr_key, uint32_t now_ms)
{
    cfw_cfg_t *cfg = cfw_cfg_mut();
    int idx = cfw_cfg_find_turbo_idx(kr_key);
    if (idx < 0) {
        return;
    }
    /* Cycle Off(2) -> Semi-Auto(0) -> Full-Auto(1) -> Off(2) */
    uint8_t cur = cfg->turbo[idx].mode;
    uint8_t nxt = (cur == 2U) ? 0U : ((cur == 0U) ? 1U : 2U);
    cfg->turbo[idx].mode    = nxt;
    cfg->turbo[idx].rate_hz = preset_to_hz(cfg->turbo_preset);
    g_turbo_auto_on[idx]    = 0U;
    g_turbo_combo_lock[idx] = 1U;
    cfw_cfg_mark_dirty(now_ms);
    stage_rumble((nxt == 2U) ? 130U : 190U, 45U, 90U);
    stage_op_flash((nxt == 2U) ? 1U : ((nxt == 0U) ? 2U : 3U));
}

static void handle_cfg_combos(const gp_state_t *raw_in, uint32_t raw_btns, uint8_t raw_udlr,
                              uint32_t rise_btns, uint8_t rise_udlr, uint32_t now_ms)
{
    cfw_cfg_t *cfg = cfw_cfg_mut();

    /* Lock out M1/M2/M3 until fully released whenever pressed alongside CFG (prevents
     * releasing CFG before M3 from looking like a fresh M3 tap and firing a macro). */
    static const uint32_t m_phys_bits[CFW_MACRO_SLOTS] = { GP_BTN_M1, GP_BTN_M2, GP_BTN_M3 };
    for (uint32_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
        if ((raw_btns & m_phys_bits[m]) == 0U) {
            g_m_combo_consumed[m] = 0U;
        } else if ((raw_btns & GP_BTN_CFG) != 0U) {
            g_m_combo_consumed[m] = 1U;
        }
    }
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        if (g_turbo_combo_lock[i] && !raw_kr_is_pressed(cfg->turbo[i].kr_key, raw_btns, raw_udlr)) {
            g_turbo_combo_lock[i] = 0U;
        }
    }

    /* Hold front M (M3) alone for 3.0s -> start On-Controller Macro Recording.
     * Suppressed when M3 is configured as Hold-to-Loop (trigger_method == 2) OR when
     * M3 has Semi-Auto Hold-to-Turbo enabled (mode == 0 without an active M3 macro),
     * so holding M3 to fire turbo or loop a macro never enters recording at 3s or wipes macros at 6s! */
    int m3_has_macro = (cfg->macro[2].enabled && cfg->macro[2].step_count > 0U) ? 1 : 0;
    int m3_hold_loop = (m3_has_macro && cfg->macro[2].trigger_method == 2U) ? 1 : 0;
    int m3_tidx      = cfw_cfg_find_turbo_idx(KR_KEY_M3);
    int m3_hold_turbo = (!m3_has_macro && m3_tidx >= 0 && cfg->turbo[m3_tidx].mode == 0U) ? 1 : 0;
    int m3_suppress_hold_rec = (m3_hold_loop || m3_hold_turbo) ? 1 : 0;
    g_m3_short_release = 0U;
    if (!m3_suppress_hold_rec && !g_m_combo_consumed[2]
        && (raw_btns & GP_BTN_M3) != 0U && (raw_btns & GP_BTN_CFG) == 0U) {
        if (!g_m3_hold_active && (rise_btns & GP_BTN_M3) != 0U) {
            g_m3_hold_active     = 1U;
            g_m3_hold_aborted    = 0U;
            g_m3_rec_triggered   = 0U;
            g_m3_cancel_consumed = 0U;
            g_m3_down_ms         = now_ms;
        }
        if (g_m3_hold_active) {
            if ((raw_btns & ~GP_BTN_M3) != 0U || raw_udlr != 0U
                || raw_in->lx < -12000 || raw_in->lx > 12000 || raw_in->ly < -12000 || raw_in->ly > 12000
                || raw_in->rx < -12000 || raw_in->rx > 12000 || raw_in->ry < -12000 || raw_in->ry > 12000) {
                g_m3_hold_aborted = 1U;
            } else if (!g_m3_hold_aborted && !g_m3_rec_triggered
                       && g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_IDLE
                       && (uint32_t)(now_ms - g_m3_down_ms) >= MACRO_REC_HOLD_MS) {
                g_m3_rec_triggered = 1U;
                macro_rec_start_internal(CFW_MACRO_REC_ON_CTRL, now_ms);
                stage_rumble(180U, 55U, 150U);
                return;
            }
        }
    } else {
        if (g_m3_hold_active && !m3_suppress_hold_rec && !g_m_combo_consumed[2]
            && !g_m3_rec_triggered && !g_m3_cancel_consumed
            && (raw_btns & GP_BTN_M3) == 0U
            && (uint32_t)(now_ms - g_m3_down_ms) < 800U) {
            g_m3_short_release = 1U;
        }
        g_m3_hold_active     = 0U;
        g_m3_hold_aborted    = 0U;
        g_m3_rec_triggered   = 0U;
        g_m3_cancel_consumed = 0U;
    }

    int cfg_now = ((raw_btns & GP_BTN_CFG) != 0U) ? 1 : 0;
    if (!cfg_now) {
        g_cfg_rs_y_latch = 0U;
        g_cfg_ls_y_latch = 0U;
        return;
    }

    if (raw_btns & GP_BTN_HOME) {
        return;
    }

    /* 1. CFG + L3 / R3 (while stick near center): toggle 0-deadzone mode */
    if ((rise_btns & GP_BTN_LS) && raw_in->lx > -11000 && raw_in->lx < 11000
        && raw_in->ly > -11000 && raw_in->ly < 11000) {
        cfg->stick[0].zero_dz = cfg->stick[0].zero_dz ? 0U : 1U;
        cfw_input_sync_hw_params();
        cfw_cfg_mark_dirty(now_ms);
        stage_rumble(180U, 45U, 100U);
        stage_op_flash(cfg->stick[0].zero_dz ? 2U : 1U);
        return;
    }
    if ((rise_btns & GP_BTN_RS) && raw_in->rx > -11000 && raw_in->rx < 11000
        && raw_in->ry > -11000 && raw_in->ry < 11000) {
        cfg->stick[1].zero_dz = cfg->stick[1].zero_dz ? 0U : 1U;
        cfw_input_sync_hw_params();
        cfw_cfg_mark_dirty(now_ms);
        stage_rumble(180U, 45U, 100U);
        stage_op_flash(cfg->stick[1].zero_dz ? 2U : 1U);
        return;
    }

    /* 2. CFG + Right Stick Up / Down: step global Turbo preset 5 <-> 8 <-> 12 Hz */
    if (!g_cfg_rs_y_latch && (raw_in->ry < -STICK_COMBO_HI || raw_in->ry > STICK_COMBO_HI)) {
        g_cfg_rs_y_latch = 1U;
        if (raw_in->ry > STICK_COMBO_HI && cfg->turbo_preset < 2U) {
            cfg->turbo_preset++;
        } else if (raw_in->ry < -STICK_COMBO_HI && cfg->turbo_preset > 0U) {
            cfg->turbo_preset--;
        }
        uint8_t hz = preset_to_hz(cfg->turbo_preset);
        for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
            cfg->turbo[i].rate_hz = hz;
        }
        cfw_cfg_mark_dirty(now_ms);
        stage_rumble(170U, 40U, 80U);
        stage_op_flash((uint8_t)(cfg->turbo_preset + 1U));
    } else if (raw_in->ry > -STICK_COMBO_LO && raw_in->ry < STICK_COMBO_LO) {
        g_cfg_rs_y_latch = 0U;
    }

    /* 3. CFG + Left Stick Down / Up: step master Rumble 0% <-> 33% <-> 66% <-> 100% */
    if (!g_cfg_ls_y_latch && (raw_in->ly < -STICK_COMBO_HI || raw_in->ly > STICK_COMBO_HI)) {
        static const uint8_t vib_steps[4] = { 0U, 33U, 66U, 100U };
        g_cfg_ls_y_latch = 1U;
        uint8_t cur = (cfg->vib_left_pct >= cfg->vib_right_pct) ? cfg->vib_left_pct : cfg->vib_right_pct;
        uint8_t tier = (cur == 0U) ? 0U : ((cur <= 40U) ? 1U : ((cur <= 80U) ? 2U : 3U));
        if (raw_in->ly > STICK_COMBO_HI && tier < 3U) {
            tier++;
        } else if (raw_in->ly < -STICK_COMBO_HI && tier > 0U) {
            tier--;
        }
        cfg->vib_left_pct  = vib_steps[tier];
        cfg->vib_right_pct = vib_steps[tier];
        hw_haptics_set_master_level(vib_steps[tier]);
        cfw_cfg_mark_dirty(now_ms);
        if (vib_steps[tier] > 0U) {
            stage_rumble(165U, 55U, 120U);
        }
        stage_op_flash((uint8_t)(tier + 1U));
    } else if (raw_in->ly > -STICK_COMBO_LO && raw_in->ly < STICK_COMBO_LO) {
        g_cfg_ls_y_latch = 0U;
    }

    /* 4. CFG + GL/GR/M: toggle Macro Loop if macro exists on that slot; else toggle Turbo */
    static const uint32_t m_bits[3] = { GP_BTN_M1, GP_BTN_M2, GP_BTN_M3 };
    static const uint8_t  m_krs[3]  = { KR_KEY_M1, KR_KEY_M2, KR_KEY_M3 };
    for (uint32_t m = 0U; m < 3U; m++) {
        if (rise_btns & m_bits[m]) {
            if (cfg->macro[m].enabled && cfg->macro[m].step_count > 0U) {
                cfg->macro[m].trigger_method = (cfg->macro[m].trigger_method == 0U) ? 1U : 0U;
                g_macro_play[m].looping = 0U;
                g_macro_play[m].active  = 0U;
                cfw_cfg_mark_dirty(now_ms);
                stage_rumble(195U, 50U, 110U);
                stage_op_flash((cfg->macro[m].trigger_method == 0U) ? 2U : 1U);
            } else {
                toggle_turbo_key(m_krs[m], now_ms);
            }
            return;
        }
    }

    /* 5. CFG + Action Key / D-Pad: cycle key Turbo Off -> Semi -> Auto -> Off */
    static const struct { uint32_t bit; uint8_t kr; } act_btns[] = {
        { GP_BTN_A, KR_KEY_A },         { GP_BTN_B, KR_KEY_B },
        { GP_BTN_X, KR_KEY_X },         { GP_BTN_Y, KR_KEY_Y },
        { GP_BTN_L, KR_KEY_L },         { GP_BTN_R, KR_KEY_R },
        { GP_BTN_ZL, KR_KEY_ZL },       { GP_BTN_ZR, KR_KEY_ZR },
        { GP_BTN_MINUS, KR_KEY_MINUS }, { GP_BTN_PLUS, KR_KEY_PLUS },
        { GP_BTN_CAPTURE, KR_KEY_CAPTURE },
    };
    for (uint32_t i = 0U; i < (sizeof(act_btns) / sizeof(act_btns[0])); i++) {
        if (rise_btns & act_btns[i].bit) {
            toggle_turbo_key(act_btns[i].kr, now_ms);
            return;
        }
    }
    if (rise_udlr & 0x01U) { toggle_turbo_key(KR_KEY_UP,    now_ms); return; }
    if (rise_udlr & 0x02U) { toggle_turbo_key(KR_KEY_DOWN,  now_ms); return; }
    if (rise_udlr & 0x04U) { toggle_turbo_key(KR_KEY_LEFT,  now_ms); return; }
    if (rise_udlr & 0x08U) { toggle_turbo_key(KR_KEY_RIGHT, now_ms); return; }
}

static void collect_remap_targets(const cfw_remap_slot_t *slot,
                                  uint32_t *btns_out, uint8_t *dp_out,
                                  uint8_t *ls_out, uint8_t *rs_out)
{
    for (uint8_t g = 0U; g < slot->grp_cnt && g < CFW_REMAP_GROUPS; g++) {
        if (slot->grp[g].type != 0U) {
            continue;
        }
        for (uint8_t k = 0U; k < slot->grp[g].cnt && k < CFW_REMAP_MAX_TARGETS; k++) {
            uint8_t dst = slot->grp[g].codes[k];
            if (dst >= 0xE1U && dst <= 0xE8U) {
                *ls_out |= kr_dir_to_udlr((uint8_t)(dst - 0xE0U));
            } else if (dst >= 0xF1U && dst <= 0xF8U) {
                *rs_out |= kr_dir_to_udlr((uint8_t)(dst - 0xF0U));
            } else {
                uint8_t dst_d = 0U;
                *btns_out |= cfw_kr_to_gp_btn(dst, &dst_d);
                *dp_out   |= dst_d;
            }
        }
    }
}

void cfw_input_engine_init(void)
{
    cfw_input_engine_reset_state();
}

void cfw_input_engine_reset_state(void)
{
    g_prev_raw_btns       = 0U;
    g_prev_raw_udlr       = 0U;
    g_cfg_prev_down       = 0U;
    g_cfg_mod_blocked     = 0U;
    g_cfg_pair_inhibited  = 0U;
    g_cfg_rs_y_latch      = 0U;
    g_cfg_ls_y_latch      = 0U;
    g_m3_hold_active      = 0U;
    g_m3_hold_aborted     = 0U;
    g_m3_rec_triggered    = 0U;
    g_m3_short_release    = 0U;
    g_m3_cancel_consumed  = 0U;
    memset(g_m_combo_consumed, 0, sizeof(g_m_combo_consumed));
    g_turbo_firing_now    = 0U;
    g_turbo_rate_now      = 8U;
    g_motion_latched      = 0U;
    g_motion_sec_latched  = 0U;
    memset(g_stick_method_latched, 0, sizeof(g_stick_method_latched));
    memset(g_turbo_prev_pressed, 0, sizeof(g_turbo_prev_pressed));
    memset(g_turbo_auto_on, 0, sizeof(g_turbo_auto_on));
    memset(g_turbo_combo_lock, 0, sizeof(g_turbo_combo_lock));
    memset(g_macro_prev_key, 0, sizeof(g_macro_prev_key));
    memset(g_macro_play, 0, sizeof(g_macro_play));
    memset(&g_macro_rec, 0, sizeof(g_macro_rec));
}

void cfw_input_sync_hw_params(void)
{
    const cfw_cfg_t *cfg = cfw_cfg_get();
    uint8_t in_l = cfg->stick[0].zero_dz ? 0U : cfg->stick[0].inner_dz;
    uint8_t in_r = cfg->stick[1].zero_dz ? 0U : cfg->stick[1].inner_dz;
    hw_input_set_stick_params(
        in_l, cfg->stick[0].outer_max, cfg->stick[0].x_inv, cfg->stick[0].y_inv,
        in_r, cfg->stick[1].outer_max, cfg->stick[1].x_inv, cfg->stick[1].y_inv);
}

void cfw_input_engine_tick(const gp_state_t *raw_in, gp_state_t *out, uint32_t now_ms)
{
    *out = *raw_in;
    const cfw_cfg_t *cfg = cfw_cfg_get();

    /* Uniformly mask native 6-axis IMU output before any early-return branch
     * (stick calibration, on-controller macro record, CFG modifier hold) */
    if (cfg->motion.sw_6axis == 2U) {
        for (uint32_t s = 0U; s < 3U; s++) {
            out->imu_ring[s] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, 0 };
        }
    }

    /* 0. Suppress gameplay output while Hall stick calibration is sampling */
    if (hw_input_stick_cal_is_active()) {
        out->buttons = 0U;
        out->dpad    = 8U;
        out->lx = out->ly = out->rx = out->ry = 0;
        out->lt = out->rt = 0U;
        return;
    }

    uint32_t raw_btns  = raw_in->buttons;
    uint8_t  raw_udlr  = hw_input_dpad_to_udlr(raw_in->dpad);
    uint32_t rise_btns = raw_btns & ~g_prev_raw_btns;
    uint8_t  rise_udlr = raw_udlr & (uint8_t)(~g_prev_raw_udlr);

    /* 1. Macro Recording (captures raw inputs; on-controller mode suppresses gameplay output) */
    if (g_macro_rec.mode != (uint8_t)CFW_MACRO_REC_IDLE) {
        if ((raw_btns & GP_BTN_CFG) != 0U) {
            g_cfg_pair_inhibited = 1U;
        }
        uint8_t was_on_ctrl = (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_ON_CTRL) ? 1U : 0U;
        macro_rec_step_tick(raw_in, now_ms);
        g_prev_raw_btns = raw_btns;
        g_prev_raw_udlr = raw_udlr;
        if (was_on_ctrl || g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_ON_CTRL) {
            out->buttons = raw_btns & GP_BTN_HOME;
            out->dpad    = 8U;
            out->lx = out->ly = out->rx = out->ry = 0;
            out->lt = out->rt = 0U;
            return;
        }
    }

    /* Guard CFG modifier against mid-gameplay brush/crosstalk: if any gameplay button,
     * trigger, or D-Pad was already held BEFORE CFG rose, ignore CFG until released so
     * held inputs never drop to zero and subsequent button presses never toggle Turbo. */
    uint8_t cfg_phys = ((raw_btns & GP_BTN_CFG) != 0U) ? 1U : 0U;
    if (!cfg_phys) {
        g_cfg_prev_down      = 0U;
        g_cfg_mod_blocked    = 0U;
        g_cfg_pair_inhibited = 0U;
    } else {
        if (!g_cfg_prev_down) {
            g_cfg_prev_down   = 1U;
            g_cfg_mod_blocked = (((raw_btns & g_prev_raw_btns & ~GP_BTN_CFG) != 0U)
                                 || ((raw_udlr & g_prev_raw_udlr) != 0U)) ? 1U : 0U;
        }
        if (g_cfg_mod_blocked
            || (raw_btns & ~(GP_BTN_CFG | GP_BTN_HOME)) != 0U
            || raw_udlr != 0U
            || raw_in->lx < -STICK_COMBO_LO || raw_in->lx > STICK_COMBO_LO
            || raw_in->ly < -STICK_COMBO_LO || raw_in->ly > STICK_COMBO_LO
            || raw_in->rx < -STICK_COMBO_LO || raw_in->rx > STICK_COMBO_LO
            || raw_in->ry < -STICK_COMBO_LO || raw_in->ry > STICK_COMBO_LO) {
            g_cfg_pair_inhibited = 1U;
        }
    }

    uint32_t eff_raw_btns  = g_cfg_mod_blocked ? (raw_btns & ~GP_BTN_CFG) : raw_btns;
    uint32_t eff_rise_btns = g_cfg_mod_blocked ? (rise_btns & ~GP_BTN_CFG) : rise_btns;

    /* 2. Physical `CFG(Gear)` quick combos */
    handle_cfg_combos(raw_in, eff_raw_btns, raw_udlr, eff_rise_btns, rise_udlr, now_ms);

    g_prev_raw_btns = raw_btns;
    g_prev_raw_udlr = raw_udlr;

    /* While valid CFG modifier is held, suppress gameplay button/stick output cleanly */
    if (eff_raw_btns & GP_BTN_CFG) {
        out->buttons = eff_raw_btns & GP_BTN_CFG;
        out->dpad    = 8U;
        out->lx = out->ly = out->rx = out->ry = 0;
        out->lt = out->rt = 0U;
        return;
    }

    /* 3. Stick 3-segment response curves, deadzone compensation, & square/circle trajectory */
    int16_t lx = raw_in->lx;
    int16_t ly = raw_in->ly;
    int16_t rx = raw_in->rx;
    int16_t ry = raw_in->ry;
    shape_stick_pair(&lx, &ly, 0U, &cfg->stick[0], raw_btns, raw_udlr);
    shape_stick_pair(&rx, &ry, 1U, &cfg->stick[1], raw_btns, raw_udlr);

    /* 4. 20-Slot Multi-Target Key Remap (skipping keys whose output is driven by Macro or Turbo) */
    uint32_t mapped_btns = raw_btns & GP_BTN_HOME;
    uint8_t  mapped_dp   = 0U;
    uint8_t  mapped_ls   = 0U;
    uint8_t  mapped_rs   = 0U;

    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        uint8_t src_kr = cfg->remap[i].src_kr;
        if (src_kr >= KR_KEY_M1 && src_kr <= KR_KEY_M3) {
            uint32_t m_idx = (uint32_t)(src_kr - KR_KEY_M1);
            if (g_m_combo_consumed[m_idx]
                || (cfg->macro[m_idx].enabled && cfg->macro[m_idx].step_count > 0U)) {
                continue;
            }
        }
        int tidx = cfw_cfg_find_turbo_idx(src_kr);
        if (tidx >= 0 && cfg->turbo[tidx].mode < 2U) {
            continue;
        }
        if (!raw_kr_is_pressed(src_kr, raw_btns, raw_udlr) || cfg->remap[i].grp_cnt == 0U) {
            continue;
        }
        collect_remap_targets(&cfg->remap[i], &mapped_btns, &mapped_dp, &mapped_ls, &mapped_rs);
    }

    /* 5. 20-Key Semi-Auto & Full-Auto Turbo Engine (triggered by physical source key, pulsing
     *    all remapped targets additively so OFF-phase never strips other physically held keys) */
    g_turbo_firing_now = 0U;
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        uint8_t mode = cfg->turbo[i].mode;
        if (mode >= 2U) {
            g_turbo_auto_on[i]      = 0U;
            g_turbo_prev_pressed[i] = 0U;
            continue;
        }
        uint8_t kr_k = cfg->turbo[i].kr_key;
        int is_down = 0;
        if (g_turbo_combo_lock[i]) {
            is_down = 0;
        } else if (kr_k >= KR_KEY_M1 && kr_k <= KR_KEY_M3) {
            uint32_t m_idx = (uint32_t)(kr_k - KR_KEY_M1);
            is_down = (!g_m_combo_consumed[m_idx]
                       && raw_kr_is_pressed(kr_k, raw_btns, raw_udlr)) ? 1 : 0;
        } else {
            is_down = raw_kr_is_pressed(kr_k, raw_btns, raw_udlr);
        }

        int rising = (is_down && !g_turbo_prev_pressed[i]) ? 1 : 0;
        g_turbo_prev_pressed[i] = (uint8_t)is_down;

        int burst_active = 0;
        if (mode == 0U) {
            /* Semi-Auto: burst while held */
            if (rising) {
                g_turbo_phase_ms[i] = now_ms;
            }
            burst_active = is_down;
        } else {
            /* Full-Auto: rising edge toggles continuous auto-fire */
            if (rising) {
                g_turbo_auto_on[i] ^= 1U;
                g_turbo_phase_ms[i] = now_ms;
            }
            burst_active = g_turbo_auto_on[i] ? 1 : 0;
        }

        if (!burst_active) {
            continue;
        }

        uint32_t t_bt = 0U;
        uint8_t  t_dp = 0U;
        uint8_t  t_ls = 0U;
        uint8_t  t_rs = 0U;
        int r_idx = cfw_cfg_find_remap_idx(kr_k);
        if (kr_k >= KR_KEY_M1 && kr_k <= KR_KEY_M3) {
            uint32_t m_idx = (uint32_t)(kr_k - KR_KEY_M1);
            if (cfg->macro[m_idx].enabled && cfg->macro[m_idx].step_count > 0U) {
                continue;
            }
        }
        if (r_idx >= 0) {
            collect_remap_targets(&cfg->remap[r_idx], &t_bt, &t_dp, &t_ls, &t_rs);
        } else {
            t_bt = cfw_kr_to_gp_btn(kr_k, &t_dp);
        }
        if (t_bt == 0U && t_dp == 0U && t_ls == 0U && t_rs == 0U) {
            continue;
        }

        uint8_t  hz     = (cfg->turbo[i].rate_hz >= 1U && cfg->turbo[i].rate_hz <= 25U)
                        ? cfg->turbo[i].rate_hz : 8U;
        uint32_t period = 1000U / (uint32_t)hz;
        if (period < 16U) period = 16U;
        uint32_t on_dur = period / 2U;
        uint32_t phase  = (now_ms - g_turbo_phase_ms[i]) % period;
        int      pulse  = (phase < on_dur) ? 1 : 0;

        g_turbo_firing_now = 1U;
        g_turbo_rate_now   = hz;

        if (pulse) {
            mapped_btns |= t_bt;
            mapped_dp   |= t_dp;
            mapped_ls   |= t_ls;
            mapped_rs   |= t_rs;
        }
    }

    /* 6. 3-Slot (`GL` / `GR` / `M`) 80-Step Macro Playback Engine */
    static const uint32_t macro_phys_bits[3] = { GP_BTN_M1, GP_BTN_M2, GP_BTN_M3 };
    uint32_t non_macro_rise = rise_btns & ~(GP_BTN_M1 | GP_BTN_M2 | GP_BTN_M3 | GP_BTN_LS | GP_BTN_RS);

    for (uint32_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
        const cfw_macro_slot_t *ms = &cfg->macro[m];
        macro_play_rt_t        *rt = &g_macro_play[m];

        if (!ms->enabled || ms->step_count == 0U) {
            rt->active          = 0U;
            rt->looping         = 0U;
            g_macro_prev_key[m] = 0U;
            continue;
        }

        int m_down = (!g_m_combo_consumed[m] && (raw_btns & macro_phys_bits[m]) != 0U) ? 1 : 0;
        int m_rise = (m_down && !g_macro_prev_key[m]) ? 1 : 0;
        g_macro_prev_key[m] = (uint8_t)m_down;

        if (ms->trigger_method == 0U) {
            /* Loop-Toggle: M1/M2 trigger immediately on press; M3 triggers on short-press
             * release (<800ms) so holding M3 3s/6s for macro record/clear never starts the loop.
             * Any non-stick button or D-Pad press cancels an active Loop-Toggle macro. */
            if (rt->looping && (non_macro_rise != 0U || rise_udlr != 0U)) {
                rt->active  = 0U;
                rt->looping = 0U;
            } else if (m == 2U) {
                if (m_rise && rt->active) {
                    rt->active           = 0U;
                    rt->looping          = 0U;
                    g_m3_cancel_consumed = 1U;
                } else if (g_m3_short_release && !rt->active) {
                    rt->active         = 1U;
                    rt->looping        = 1U;
                    rt->in_gap         = 0U;
                    rt->step_idx       = 0U;
                    rt->phase_start_ms = now_ms;
                }
            } else if (m_rise) {
                if (rt->active) {
                    rt->active  = 0U;
                    rt->looping = 0U;
                } else {
                    rt->active         = 1U;
                    rt->looping        = 1U;
                    rt->in_gap         = 0U;
                    rt->step_idx       = 0U;
                    rt->phase_start_ms = now_ms;
                }
            }
        } else if (ms->trigger_method == 2U) {
            /* Hold-to-Loop */
            if (m_rise) {
                rt->active         = 1U;
                rt->looping        = 1U;
                rt->in_gap         = 0U;
                rt->step_idx       = 0U;
                rt->phase_start_ms = now_ms;
            } else if (!m_down) {
                rt->active  = 0U;
                rt->looping = 0U;
            }
        } else {
            /* Play-to-End: M1/M2 trigger immediately on press; M3 triggers on short-press
             * release (<800ms) so holding M3 3s/6s for macro record/clear never fires it. */
            rt->looping = 0U;
            if (m == 2U) {
                if (m_rise && rt->active) {
                    rt->active           = 0U;
                    g_m3_cancel_consumed = 1U;
                } else if (g_m3_short_release && !rt->active) {
                    rt->active         = 1U;
                    rt->in_gap         = 0U;
                    rt->step_idx       = 0U;
                    rt->phase_start_ms = now_ms;
                }
            } else if (m_rise) {
                if (rt->active) {
                    rt->active = 0U;
                } else {
                    rt->active         = 1U;
                    rt->in_gap         = 0U;
                    rt->step_idx       = 0U;
                    rt->phase_start_ms = now_ms;
                }
            }
        }

        if (!rt->active || rt->step_idx >= ms->step_count) {
            rt->active = 0U;
            continue;
        }

        const cfw_macro_step_t *st = &ms->steps[rt->step_idx];
        uint32_t elapsed = now_ms - rt->phase_start_ms;

        if (!rt->in_gap) {
            uint32_t h_ms = (st->hold_ms == 0U) ? 16U : (uint32_t)st->hold_ms;
            if (elapsed < h_ms) {
                mapped_btns |= (st->key_mask & MMASK_BTN_ALL);
                mapped_dp   |= (uint8_t)((st->key_mask >> MMASK_DP_SHIFT) & 0x0FU);
                mapped_ls   |= (uint8_t)((st->key_mask >> MMASK_LS_SHIFT) & 0x0FU);
                mapped_rs   |= (uint8_t)((st->key_mask >> MMASK_RS_SHIFT) & 0x0FU);
                continue;
            }
            rt->in_gap         = 1U;
            rt->phase_start_ms = now_ms;
            elapsed            = 0U;
        }

        uint32_t g_ms = st->gap_ms;
        if (rt->step_idx + 1U >= ms->step_count && rt->looping && ms->cycle_ms > g_ms) {
            g_ms = ms->cycle_ms;
        }
        if (elapsed >= g_ms) {
            rt->in_gap         = 0U;
            rt->phase_start_ms = now_ms;
            rt->step_idx++;
            if (rt->step_idx >= ms->step_count) {
                if (rt->looping) {
                    rt->step_idx = 0U;
                } else {
                    rt->active = 0U;
                }
            }
            /* Immediately assert new step's inputs so 0ms-gap combos have zero neutral drop */
            if (rt->active && rt->step_idx < ms->step_count) {
                const cfw_macro_step_t *nst = &ms->steps[rt->step_idx];
                mapped_btns |= (nst->key_mask & MMASK_BTN_ALL);
                mapped_dp   |= (uint8_t)((nst->key_mask >> MMASK_DP_SHIFT) & 0x0FU);
                mapped_ls   |= (uint8_t)((nst->key_mask >> MMASK_LS_SHIFT) & 0x0FU);
                mapped_rs   |= (uint8_t)((nst->key_mask >> MMASK_RS_SHIFT) & 0x0FU);
            }
        }
    }

    /* Overlay virtual stick 8-way directions injected by remap / macro */
    if (mapped_ls != 0U) {
        axes_from_udlr(mapped_ls, &lx, &ly);
    }
    if (mapped_rs != 0U) {
        axes_from_udlr(mapped_rs, &rx, &ry);
    }

    /* 7. Group Swap (`stick_group_map[0..2]` for D0=DPad, E0=LStick, F0=RStick) */
    if (cfg->stick_group_map[0] != KR_KEY_DPAD
        || cfg->stick_group_map[1] != KR_KEY_LSTICK
        || cfg->stick_group_map[2] != KR_KEY_RSTICK) {
        uint8_t src_dp = mapped_dp;
        int16_t src_lx = lx, src_ly = ly, src_rx = rx, src_ry = ry;
        uint8_t dst_dp = 0U;
        int16_t dst_lx = 0, dst_ly = 0, dst_rx = 0, dst_ry = 0;

        for (uint32_t g = 0U; g < 3U; g++) {
            uint8_t target = cfg->stick_group_map[g];
            int16_t gx = 0, gy = 0;
            uint8_t gu = 0U;
            if (g == 0U) {
                gu = src_dp;
                axes_from_udlr(src_dp, &gx, &gy);
            } else if (g == 1U) {
                gx = src_lx; gy = src_ly;
                gu = udlr_from_axes(src_lx, src_ly, 16000);
            } else {
                gx = src_rx; gy = src_ry;
                gu = udlr_from_axes(src_rx, src_ry, 16000);
            }

            if (target == KR_KEY_DPAD) {
                dst_dp |= gu;
            } else if (target == KR_KEY_LSTICK) {
                dst_lx = clamp_i16((int32_t)dst_lx + gx);
                dst_ly = clamp_i16((int32_t)dst_ly + gy);
            } else if (target == KR_KEY_RSTICK) {
                dst_rx = clamp_i16((int32_t)dst_rx + gx);
                dst_ry = clamp_i16((int32_t)dst_ry + gy);
            }
        }
        mapped_dp = dst_dp;
        lx = dst_lx; ly = dst_ly;
        rx = dst_rx; ry = dst_ry;
    }

    /* 8. Optional 6-Axis Gyro -> Stick Aim Assist (`0x5B` / `0x6A`) */
    int motion_on = 0;
    if (cfg->motion.map_sw == 1U) {
        if (cfg->motion.method == 0U) {
            motion_on = 1;
        } else {
            int mk = raw_kr_is_pressed(cfg->motion.key, raw_btns, raw_udlr);
            if (cfg->motion.method == 1U) {
                motion_on = mk;
            } else if (cfg->motion.method == 2U) {
                if (mk && !g_prev_motion_key) {
                    g_motion_latched ^= 1U;
                }
                g_prev_motion_key = (uint8_t)mk;
                motion_on = g_motion_latched ? 1 : 0;
            }
        }
    } else {
        g_motion_latched = 0U;
    }

    if (motion_on) {
        uint16_t sens = cfg->motion.sens;
        if (cfg->motion.sec_sw == 1U) {
            int sk = raw_kr_is_pressed(cfg->motion.sec_key, raw_btns, raw_udlr);
            int sec_on = 0;
            if (cfg->motion.sec_method == 1U) {
                sec_on = sk;
            } else if (cfg->motion.sec_method == 2U) {
                if (sk && !g_prev_motion_sec_key) {
                    g_motion_sec_latched ^= 1U;
                }
                g_prev_motion_sec_key = (uint8_t)sk;
                sec_on = g_motion_sec_latched ? 1 : 0;
            }
            if (sec_on) {
                sens = cfg->motion.sec_sens;
            }
        }

        const gp_imu_sample_t *imu = &raw_in->imu_ring[2];
        int32_t gh = (cfg->motion.horiz_axis == 0U) ? -(int32_t)imu->gz : (int32_t)imu->gy;
        int32_t gv = (int32_t)imu->gx;
        int32_t dz = (int32_t)cfg->motion.deadzone * 12;
        if (gh > -dz && gh < dz) gh = 0;
        if (gv > -dz && gv < dz) gv = 0;
        if (cfg->motion_axial_exchange != 0U) {
            int32_t tmp = gh;
            gh = gv;
            gv = tmp;
        }

        int32_t xp = (int32_t)cfg->motion.x_prop;
        int32_t yp = (int32_t)cfg->motion.y_prop;
        if (xp == 0 && yp == 0) {
            xp = 50;
            yp = 50;
        }
        int32_t dx = (gh * (int32_t)sens * xp) / 160;
        int32_t dy = (gv * (int32_t)sens * yp) / 160;
        if (cfg->motion.x_rev == 2U) dx = -dx;
        if (cfg->motion.y_rev == 2U) dy = -dy;
        if (dx != 0 || dy != 0) {
            uint32_t mag = radial_mag_u32(dx, dy);
            if (mag > 0U) {
                uint32_t mag_in  = (mag > 32767U) ? 32767U : mag;
                uint32_t new_mag = eval_curve3_mag(mag_in, 32767U,
                                                   cfg->motion.pt_x, cfg->motion.pt_y);
                if (new_mag != mag) {
                    radial_scale_i32(&dx, &dy, new_mag);
                }
            }
        }
        if (cfg->motion.dz_comp > 0U && (dx != 0 || dy != 0)) {
            int32_t comp = (int32_t)cfg->motion.dz_comp * 160;
            if (dx > 0) dx += comp; else if (dx < 0) dx -= comp;
            if (dy > 0) dy += comp; else if (dy < 0) dy -= comp;
        }
        uint32_t odz = (cfg->motion.outer_dz >= 1U && cfg->motion.outer_dz <= 100U)
                     ? (uint32_t)cfg->motion.outer_dz : 100U;
        if (odz < 100U && (dx != 0 || dy != 0)) {
            uint32_t max_mag = (32767U * odz) / 100U;
            uint32_t mag     = radial_mag_u32(dx, dy);
            if (mag > max_mag) {
                radial_scale_i32(&dx, &dy, max_mag);
            }
        }
        if (cfg->motion.map_model == 1U) {
            lx = clamp_i16((int32_t)lx + dx);
            ly = clamp_i16((int32_t)ly + dy);
        } else {
            rx = clamp_i16((int32_t)rx + dx);
            ry = clamp_i16((int32_t)ry + dy);
        }
    }

    /* 9. Trigger Range, 2-Segment Curve & Output Commit */
    uint16_t raw_lt = (mapped_btns & GP_BTN_ZL) ? 1023U : 0U;
    uint16_t raw_rt = (mapped_btns & GP_BTN_ZR) ? 1023U : 0U;
    out->lt = shape_trigger(raw_lt, &cfg->trig[0]);
    out->rt = shape_trigger(raw_rt, &cfg->trig[1]);
    if (out->lt == 0U) mapped_btns &= ~GP_BTN_ZL;
    if (out->rt == 0U) mapped_btns &= ~GP_BTN_ZR;

    /* Strip internal M1/M2/M3/CFG bits from external HID button bitmask */
    out->buttons = mapped_btns & ~(GP_BTN_CFG | GP_BTN_M1 | GP_BTN_M2 | GP_BTN_M3);
    out->dpad    = hw_input_udlr_to_dpad(mapped_dp);
    out->lx      = lx;
    out->ly      = ly;
    out->rx      = rx;
    out->ry      = ry;
}

void cfw_input_ble_macro_start(uint32_t now_ms)
{
    g_ble_q_head   = 0U;
    g_ble_q_tail   = 0U;
    g_ble_rec_done = 0U;
    macro_rec_start_internal(CFW_MACRO_REC_BLE, now_ms);
}

void cfw_input_ble_macro_stop(uint32_t now_ms)
{
    if (g_macro_rec.mode == (uint8_t)CFW_MACRO_REC_BLE) {
        macro_rec_finalize_tail(now_ms);
        g_macro_rec.mode = (uint8_t)CFW_MACRO_REC_IDLE;
        g_ble_rec_done   = 1U;
    }
}

int cfw_input_pop_ble_macro_step(cfw_ble_macro_step_t *out_step)
{
    if (g_ble_q_tail == g_ble_q_head) {
        return 0;
    }
    if (out_step != NULL) {
        *out_step = g_ble_step_q[g_ble_q_tail];
    }
    g_ble_q_tail = (uint8_t)((g_ble_q_tail + 1U) % BLE_STEP_Q_CAP);
    return 1;
}

int cfw_input_consume_ble_macro_done(void)
{
    if (!g_ble_rec_done) {
        return 0;
    }
    g_ble_rec_done = 0U;
    return 1;
}

int cfw_input_consume_op_flash(uint8_t *blink_count_out)
{
    if (g_op_flash_cnt == 0U) {
        return 0;
    }
    if (blink_count_out != NULL) {
        *blink_count_out = g_op_flash_cnt;
    }
    g_op_flash_cnt = 0U;
    return 1;
}

int cfw_input_consume_rumble_cue(uint16_t *hz_out, uint8_t *pct_out, uint16_t *ms_out)
{
    if (!g_rumble_cue_pending) {
        return 0;
    }
    if (hz_out  != NULL) *hz_out  = g_rumble_cue_hz;
    if (pct_out != NULL) *pct_out = g_rumble_cue_pct;
    if (ms_out  != NULL) *ms_out  = g_rumble_cue_ms;
    g_rumble_cue_pending = 0U;
    return 1;
}

int cfw_input_needs_imu_sample(int wired_xbox, int imu_cal_active)
{
    const cfw_cfg_t *cfg = cfw_cfg_get();
    if (!wired_xbox || imu_cal_active) {
        return 1;
    }
    /* Wired Xbox USB carries no native Switch 6-axis IMU; only sample for gyro aim-assist */
    return (cfg->motion.map_sw == 1U) ? 1 : 0;
}

uint8_t cfw_input_cfg_pair_inhibited(void)
{
    return g_cfg_pair_inhibited;
}

void cfw_input_get_status(cfw_input_status_t *out)
{
    if (out == NULL) {
        return;
    }
    const cfw_cfg_t *cfg = cfw_cfg_get();
    uint8_t play_m = 0U, loop_m = 0U;
    for (uint32_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
        if (g_macro_play[m].active)  play_m |= (uint8_t)(1U << m);
        if (g_macro_play[m].looping) loop_m |= (uint8_t)(1U << m);
    }
    out->turbo_firing       = g_turbo_firing_now;
    out->turbo_rate_hz      = g_turbo_rate_now;
    out->macro_recording    = g_macro_rec.mode;
    out->macro_rec_steps    = g_macro_rec.step_cnt;
    out->macro_playing_mask = play_m;
    out->macro_looping_mask = loop_m;
    out->motion_map_active  = (cfg->motion.map_sw == 1U) ? 1U : 0U;
    out->zero_dz_mask       = (uint8_t)((cfg->stick[0].zero_dz ? 1U : 0U)
                                      | (cfg->stick[1].zero_dz ? 2U : 0U));
}
