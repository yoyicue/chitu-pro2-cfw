/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Complete 12-Tier LOGO WS2812 + P1-P4 Player LED
 * State Machine & PA8 5-LED Dock Strip Engine (M3.2).
 */
#include <stdint.h>
#include <stddef.h>
#include "board_cfg.h"
#include "br23_irq.h"
#include "cfw_cfg_store.h"
#include "hw_input.h"
#include "hw_led.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

#define STRIP_PHY_LEDS 5U /* 5 WS2812 RGB LEDs on charging pedestal = 15 GRB bytes */

#if defined(BOARD_PRO2HD)
static uint32_t        g_cpu_mhz = 96U;
#endif
static hw_led_status_t g_led;
static uint8_t         g_logo_valid;
static uint8_t         g_last_r;
static uint8_t         g_last_g;
static uint8_t         g_last_b;
static uint8_t         g_last_p4;
static uint8_t         g_last_home_led;

static uint8_t         g_strip_valid;
static uint8_t         g_last_strip_grb[STRIP_PHY_LEDS * 3U];

/* Animation state (driven at 50 ms tick = 20 Hz) */
static uint32_t        g_tick_cnt;
static uint8_t         g_plug_flash_rem;   /* Remaining 250ms edges for 2x plug-in notice */
static uint8_t         g_op_flash_edges;   /* Remaining 150ms edges for 1x/2x/3x op confirm */
static uint16_t        g_low_win_ticks;    /* 0..1199 (60 s @ 50 ms); alert on 0..199 (10 s) */
static uint16_t        g_breath_val = 255U;
static uint8_t         g_breath_dir = 1U;  /* 1 = down, 2 = up */
static uint16_t        g_logo_hue;         /* 0..1535 (6 x 256 HSV wheel) */

static uint16_t        g_strip_breath = 254U;
static uint8_t         g_strip_bdir   = 1U;
static uint16_t        g_strip_hue;        /* 0..1535 */
static uint8_t         g_strip_prev_eff = 0xFFU;
static uint8_t         g_strip_prev_dir = 0xFFU;

/* 5-pixel phase offsets across the 1536-step HSV wheel:
 *   dir=0: forward flow [752, 564, 376, 188, 0]; dir=1: reverse flow [0, 188, 376, 564, 752] */
static const uint16_t  g_strip_phase_fwd[STRIP_PHY_LEDS] = {
    752U, 564U, 376U, 188U, 0U
};
static const uint16_t  g_strip_phase_rev[STRIP_PHY_LEDS] = {
    0U, 188U, 376U, 564U, 752U
};

/* 6-sector integer HSV (hue 0..1535, sat=255, val=255) -> RGB */
static void hsv_wheel_1536(uint16_t hue, uint8_t *r_out, uint8_t *g_out, uint8_t *b_out)
{
    uint16_t h      = (uint16_t)(hue % 1536U);
    uint8_t  sector = (uint8_t)(h >> 8);
    uint8_t  frac   = (uint8_t)(h & 0xFFU);
    uint8_t  inv    = (uint8_t)(255U - frac);

    switch (sector) {
    case 0U: *r_out = 255U; *g_out = frac; *b_out = 0U;   break; /* Red -> Yellow */
    case 1U: *r_out = inv;  *g_out = 255U; *b_out = 0U;   break; /* Yellow -> Green */
    case 2U: *r_out = 0U;   *g_out = 255U; *b_out = frac; break; /* Green -> Cyan */
    case 3U: *r_out = 0U;   *g_out = inv;  *b_out = 255U; break; /* Cyan -> Blue */
    case 4U: *r_out = frac; *g_out = 0U;   *b_out = 255U; break; /* Blue -> Magenta */
    default: *r_out = 255U; *g_out = 0U;   *b_out = inv;  break; /* Magenta -> Red */
    }
}

static uint8_t step_triangle_wave(uint16_t *val, uint8_t *dir, uint8_t speed, uint16_t min_val)
{
    uint16_t step = (uint16_t)((uint32_t)speed / 8U + 3U);
    uint8_t  hit_bottom = 0U;
    if (*dir == 2U) {
        if (*val + step >= 254U) {
            *val = 254U;
            *dir = 1U;
        } else {
            *val = (uint16_t)(*val + step);
        }
    } else {
        if (*val <= (uint16_t)(min_val + step)) {
            *val = min_val;
            *dir = 2U;
            hit_bottom = 1U;
        } else {
            *val = (uint16_t)(*val - step);
        }
    }
    return hit_bottom;
}

#if defined(BOARD_PRO2HD)
#if defined(CONFIG_CPU_BR23)
#define WS2812_RAM_FN __attribute__((section(".volatile_ram_code"), noinline))
#else
#define WS2812_RAM_FN __attribute__((noinline))
#endif

#define NOP2()  __asm__ volatile("nop\n\tnop" ::: "memory")
#define NOP4()  __asm__ volatile("nop\n\tnop\n\tnop\n\tnop" ::: "memory")
#define NOP8()  do { NOP4(); NOP4(); } while (0)
#define NOP16() do { NOP8(); NOP8(); } while (0)
#define NOP32() do { NOP16(); NOP16(); } while (0)

/*
 * Shared multi-byte GRB WS2812 shifter on any JL_PORTA pin (PA7=LOGO 3B, PA8=Strip 15B).
 * Placed in .volatile_ram_code (SRAM) so XIP SPI Flash
 * cache misses never stretch early bytes while leaving later bytes (like Blue) under-spec.
 *
 * Calibrated at 96 MHz (10.4 ns/cycle) to WS2812B / Stock 0.22 timings:
 *   T0H ~ 310 ns (~28 NOPs + store), T0L ~ 920 ns (~84 NOPs + loop)
 *   T1H ~ 830 ns (~76 NOPs + store), T1L ~ 420 ns (~36 NOPs + loop)
 */
static WS2812_RAM_FN
void ws2812_shift_bytes_pa(uint32_t bit,
                           const uint8_t *grb_bytes,
                           uint32_t num_bytes)
{
    uint32_t mhz  = g_cpu_mhz;
    uint32_t mask = 1U << bit;

    gpio_init_output(JL_PORTA, bit, 0);
    /* Ensure >= 340 us (> 280 us WS2812B-V5 max spec) LOW reset before shifting */
    br23_delay_us(340U);

    local_irq_disable();
    for (uint32_t b_idx = 0U; b_idx < num_bytes; b_idx++) {
        uint8_t cur = grb_bytes[b_idx];
        if (mhz <= 32U) {
            for (int i = 7; i >= 0; i--) {
                if ((cur >> i) & 1U) {
                    JL_PORTA->OUT |= mask;
                    NOP16(); NOP4();
                    JL_PORTA->OUT &= ~mask;
                    NOP8();
                } else {
                    JL_PORTA->OUT |= mask;
                    NOP4(); NOP2();
                    JL_PORTA->OUT &= ~mask;
                    NOP16(); NOP4();
                }
            }
        } else if (mhz <= 64U) {
            for (int i = 7; i >= 0; i--) {
                if ((cur >> i) & 1U) {
                    JL_PORTA->OUT |= mask;
                    NOP32(); NOP8();
                    JL_PORTA->OUT &= ~mask;
                    NOP16();
                } else {
                    JL_PORTA->OUT |= mask;
                    NOP8(); NOP4();
                    JL_PORTA->OUT &= ~mask;
                    NOP32(); NOP8();
                }
            }
        } else if (mhz <= 128U) {
            for (int i = 7; i >= 0; i--) {
                if ((cur >> i) & 1U) {
                    JL_PORTA->OUT |= mask;
                    NOP32(); NOP32(); NOP8(); NOP4();
                    JL_PORTA->OUT &= ~mask;
                    NOP32(); NOP4();
                } else {
                    JL_PORTA->OUT |= mask;
                    NOP16(); NOP8(); NOP4();
                    JL_PORTA->OUT &= ~mask;
                    NOP32(); NOP32(); NOP16(); NOP4();
                }
            }
        } else {
            for (int i = 7; i >= 0; i--) {
                if ((cur >> i) & 1U) {
                    JL_PORTA->OUT |= mask;
                    NOP32(); NOP32(); NOP32(); NOP32(); NOP16();
                    JL_PORTA->OUT &= ~mask;
                    NOP32(); NOP32();
                } else {
                    JL_PORTA->OUT |= mask;
                    NOP32(); NOP16(); NOP8();
                    JL_PORTA->OUT &= ~mask;
                    NOP32(); NOP32(); NOP32(); NOP32(); NOP32();
                }
            }
        }
    }
    JL_PORTA->OUT &= ~mask;
    local_irq_enable();

    /* Hold >= 340 us LOW latch (> 280 us WS2812B-V5 spec) with IRQs enabled */
    br23_delay_us(340U);
}

static void ws2812_write_pa7(uint8_t r, uint8_t g, uint8_t b, int restore_anode)
{
    uint8_t grb[3] = { g, r, b };
    ws2812_shift_bytes_pa(PIN_RGB_LOGO_BIT, grb, 3U);
    if (restore_anode && (g_last_p4 != 0U || g_last_home_led != 0U)) {
        board_leds_power_on();
    }
}

static void ws2812_write_pa8_strip(const uint8_t grb15[STRIP_PHY_LEDS * 3U])
{
    ws2812_shift_bytes_pa(PIN_RGB_RING_BIT, grb15, STRIP_PHY_LEDS * 3U);
    /* Explicitly leave PA8 driven OUTPUT LOW so Phase-2 active-LOW button scan is unaffected */
    gpio_init_output(PIN_RGB_RING_PORT, PIN_RGB_RING_BIT, 0);
}
#else
static inline void ws2812_write_pa7(uint8_t r, uint8_t g, uint8_t b, int restore_anode)
{
    (void)r; (void)g; (void)b; (void)restore_anode;
}

static inline void ws2812_write_pa8_strip(const uint8_t grb15[STRIP_PHY_LEDS * 3U])
{
    (void)grb15;
}
#endif

static void commit_logo_if_changed(uint8_t r, uint8_t g, uint8_t b)
{
    g_led.cur_r = r;
    g_led.cur_g = g;
    g_led.cur_b = b;
    /* Refresh unchanged solid color every 10 ticks (500 ms) for ESD self-healing */
    if (g_logo_valid && r == g_last_r && g == g_last_g && b == g_last_b
        && (g_tick_cnt % 10U) != 0U) {
        return;
    }
    g_last_r     = r;
    g_last_g     = g;
    g_last_b     = b;
    g_logo_valid = 1U;
    ws2812_write_pa7(r, g, b, 1);
}

static void commit_strip_if_changed(const uint8_t rgb5[STRIP_PHY_LEDS][3], int allow_periodic_refresh)
{
    uint8_t grb[STRIP_PHY_LEDS * 3U];
    for (uint32_t i = 0U; i < STRIP_PHY_LEDS; i++) {
        g_led.strip_rgb[i][0] = rgb5[i][0];
        g_led.strip_rgb[i][1] = rgb5[i][1];
        g_led.strip_rgb[i][2] = rgb5[i][2];
        grb[i * 3U + 0U] = rgb5[i][1]; /* G */
        grb[i * 3U + 1U] = rgb5[i][0]; /* R */
        grb[i * 3U + 2U] = rgb5[i][2]; /* B */
    }
    /* Refresh unchanged static frames every 10 ticks (500 ms) while docked for pogo ESD self-healing */
    if (g_strip_valid && memcmp(grb, g_last_strip_grb, sizeof(grb)) == 0
        && (!allow_periodic_refresh || (g_tick_cnt % 10U) != 0U)) {
        return;
    }
    memcpy(g_last_strip_grb, grb, sizeof(grb));
    g_strip_valid = 1U;
    g_led.strip_tx_cnt++;
    ws2812_write_pa8_strip(grb);
}

static void render_dock_strip(const hw_led_input_t *in)
{
    int allow = 0;
    if (g_led.strip_gate == (uint8_t)HW_STRIP_GATE_FORCE_ON) {
        allow = 1;
    } else if (g_led.strip_gate == (uint8_t)HW_STRIP_GATE_AUTO && in->docked) {
        allow = 1;
    }

    if (!allow) {
        if (g_led.strip_active) {
            uint8_t off_rgb[STRIP_PHY_LEDS][3];
            memset(off_rgb, 0, sizeof(off_rgb));
            g_strip_valid = 0U;
            commit_strip_if_changed(off_rgb, 0);
            g_led.strip_active = 0U;
        }
        return;
    }

    g_led.strip_active = 1U;
    const cfw_strip_cfg_t *sc = &cfw_cfg_get()->strip;
    uint8_t out[STRIP_PHY_LEDS][3];
    memset(out, 0, sizeof(out));

    /* Reset animation phase cleanly when eff_type or eff_dir changes */
    if (sc->eff_type != g_strip_prev_eff || sc->eff_dir != g_strip_prev_dir) {
        g_strip_prev_eff = sc->eff_type;
        g_strip_prev_dir = sc->eff_dir;
        g_strip_hue      = 0U;
        g_strip_breath   = 254U;
        g_strip_bdir     = 1U;
        g_strip_valid    = 0U;
    }

    if (!sc->sw || sc->eff_type >= 4U || sc->bright == 0U) {
        commit_strip_if_changed(out, 1);
        return;
    }

    uint32_t br  = (sc->bright > 100U) ? 100U : sc->bright;
    uint8_t  spd = (sc->speed  > 100U) ? 100U : sc->speed;

    if (sc->eff_type == 2U) {
        /* Mode 2: Phased 5-LED HSV Rainbow Flow
         *   eff_dir == 0: L->R [752, 564, 376, 188, 0]; eff_dir == 1: R->L [0, 188, 376, 564, 752] */
        const uint16_t *phases = (sc->eff_dir == 1U) ? g_strip_phase_rev : g_strip_phase_fwd;
        for (uint32_t i = 0U; i < STRIP_PHY_LEDS; i++) {
            uint16_t h = (uint16_t)((g_strip_hue + phases[i]) % 1536U);
            uint8_t r = 0U, g = 0U, b = 0U;
            hsv_wheel_1536(h, &r, &g, &b);
            out[i][0] = (uint8_t)(((uint32_t)r * br) / 100U);
            out[i][1] = (uint8_t)(((uint32_t)g * br) / 100U);
            out[i][2] = (uint8_t)(((uint32_t)b * br) / 100U);
        }
        g_strip_hue = (uint16_t)((g_strip_hue + (uint16_t)(spd / 3U + 4U)) % 1536U);
    } else if (sc->eff_type == 3U) {
        /* Mode 3: Synchronized 5-LED HSV Spectrum Cycle */
        uint8_t r = 0U, g = 0U, b = 0U;
        hsv_wheel_1536(g_strip_hue, &r, &g, &b);
        uint8_t sr = (uint8_t)(((uint32_t)r * br) / 100U);
        uint8_t sg = (uint8_t)(((uint32_t)g * br) / 100U);
        uint8_t sb = (uint8_t)(((uint32_t)b * br) / 100U);
        for (uint32_t i = 0U; i < STRIP_PHY_LEDS; i++) {
            out[i][0] = sr;
            out[i][1] = sg;
            out[i][2] = sb;
        }
        g_strip_hue = (uint16_t)((g_strip_hue + (uint16_t)(spd / 3U + 4U)) % 1536U);
    } else {
        /* Mode 0 (Solid) or Mode 1 (Breathing 0..254) */
        uint32_t scale = br;
        if (sc->eff_type == 1U) {
            (void)step_triangle_wave(&g_strip_breath, &g_strip_bdir, spd, 0U);
            scale = (br * (uint32_t)g_strip_breath) / 254U;
        }
        for (uint32_t i = 0U; i < STRIP_PHY_LEDS; i++) {
            out[i][0] = (uint8_t)(((uint32_t)sc->rgb[i][0] * scale) / 100U);
            out[i][1] = (uint8_t)(((uint32_t)sc->rgb[i][1] * scale) / 100U);
            out[i][2] = (uint8_t)(((uint32_t)sc->rgb[i][2] * scale) / 100U);
        }
    }

    commit_strip_if_changed(out, 1);
}

void hw_led_set_p4(uint8_t mask4)
{
    mask4 &= 0x0FU;
    g_led.cur_p4_mask = mask4;
    g_last_p4 = mask4;
    hw_input_set_led_mask(mask4);
    board_leds_show(mask4);
}

void hw_led_set_logo_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    g_logo_valid = 0U;
    commit_logo_if_changed(r, g, b);
}

void hw_led_init(uint32_t cpu_mhz)
{
#if defined(BOARD_PRO2HD)
    g_cpu_mhz = (cpu_mhz > 0U) ? cpu_mhz : 96U;
#else
    (void)cpu_mhz;
#endif
    memset(&g_led, 0, sizeof(g_led));
    g_led.kr_open    = 1U;
    g_led.kr_bright  = 80U;
    g_led.kr_speed   = 50U;
    g_led.strip_gate = (uint8_t)HW_STRIP_GATE_AUTO;
    g_logo_valid     = 0U;
    g_strip_valid    = 0U;
    g_tick_cnt       = 0U;
    g_plug_flash_rem = 0U;
    g_op_flash_edges = 0U;
    g_low_win_ticks  = 0U;
    g_breath_val     = 255U;
    g_breath_dir     = 1U;
    g_strip_breath   = 254U;
    g_strip_bdir     = 1U;
    g_strip_hue      = 0U;
    g_strip_prev_eff = 0xFFU;
    g_strip_prev_dir = 0xFFU;
}

void hw_led_set_manual(int enable)
{
    g_led.manual = enable ? 1U : 0U;
    if (!enable) {
        g_logo_valid  = 0U;
        g_strip_valid = 0U;
    }
}

void hw_led_set_strip_gate(hw_strip_gate_t gate)
{
    g_led.strip_gate = (uint8_t)gate;
    g_strip_valid    = 0U;
}

void hw_led_apply_kr_effect(uint8_t open, uint8_t bright, uint8_t speed, uint8_t mode,
                            uint8_t r, uint8_t g, uint8_t b)
{
    g_led.kr_override = 1U;
    g_led.kr_open     = open ? 1U : 0U;
    g_led.kr_bright   = (bright > 100U) ? 100U : bright;
    g_led.kr_speed    = speed;
    g_led.kr_mode     = mode;
    g_led.kr_r        = r;
    g_led.kr_g        = g;
    g_led.kr_b        = b;
    g_logo_valid      = 0U;
}

void hw_led_clear_kr_override(void)
{
    g_led.kr_override = 0U;
    g_logo_valid      = 0U;
}

static void mode_base_rgb(uint8_t mode, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch ((hw_led_mode_t)mode) {
    case HW_LED_MODE_XBOX360:  *r = 0x00U; *g = 0xB0U; *b = 0x00U; break; /* Xbox Green (default PC) */
    case HW_LED_MODE_XBOX_GIP: *r = 0x40U; *g = 0xB0U; *b = 0x00U; break; /* Xbox Series Lime (optional GIP) */
    case HW_LED_MODE_SWITCH1:  *r = 0x00U; *g = 0x30U; *b = 0xF0U; break; /* Vivid Switch Blue */
    case HW_LED_MODE_KR_BLE:   *r = 0x00U; *g = 0x90U; *b = 0xA0U; break; /* Mobapad kr Cyan */
    default:                   *r = 0xFFU; *g = 0x48U; *b = 0x00U; break; /* CDC Vivid Orange */
    }
}

void hw_led_tick(uint32_t now_ms, const hw_led_input_t *in)
{
    (void)now_ms;
    if (in == NULL) {
        return;
    }

    g_tick_cnt++;

    if (in->plug_flash_trig && !in->off_charge && !in->dock_standby) {
        g_plug_flash_rem = 5U;
    }
    if (in->op_flash_blinks > 0U) {
        uint8_t blinks = (in->op_flash_blinks > 4U) ? 4U : in->op_flash_blinks;
        g_op_flash_edges = (uint8_t)(blinks * 2U);
    }

    /* Always service PA8 Dock Strip cleanly alongside LOGO / P1-P4 */
    render_dock_strip(in);

    /* Tier 1: Manual CDC override */
    if (g_led.manual) {
        g_led.active_tier = 1U;
        return;
    }

    /* Tier 2: UBOOT recovery hold warning (Purple + P1-P4 alternate every 200ms) */
    if (in->uboot_combo_cnt > 0U) {
        g_led.active_tier = 2U;
        uint8_t p4 = ((g_tick_cnt >> 2) & 1U) ? 0x0FU : 0x00U;
        commit_logo_if_changed(0xA0U, 0x00U, 0xC0U);
        hw_led_set_p4(p4);
        return;
    }

    /* Tier 3: Stick calibration active (Yellow #FFFF00 1.0 Hz + P1P2 0x03 <-> P3P4 0x0C) */
    if (in->stick_cal_active) {
        g_led.active_tier = 3U;
        uint8_t logo_on = (uint8_t)(((g_tick_cnt / 10U) & 1U) == 0U);
        uint8_t p4      = (((g_tick_cnt / 5U) & 1U) == 0U) ? 0x03U : 0x0CU;
        commit_logo_if_changed(logo_on ? 0xFFU : 0x00U, logo_on ? 0xFFU : 0x00U, 0x00U);
        hw_led_set_p4(p4);
        return;
    }

    /* Tier 4: 6-axis IMU calibration active (Cyan #00FFFF 0.83 Hz + P1P4 0x09 <-> P2P3 0x06) */
    if (in->imu_cal_active) {
        g_led.active_tier = 4U;
        uint8_t logo_on = (uint8_t)(((g_tick_cnt / 12U) & 1U) == 0U);
        uint8_t p4      = (((g_tick_cnt / 6U) & 1U) == 0U) ? 0x09U : 0x06U;
        commit_logo_if_changed(0x00U, logo_on ? 0xFFU : 0x00U, logo_on ? 0xFFU : 0x00U);
        hw_led_set_p4(p4);
        return;
    }

    /* Tier 5: Critical low battery pre-shutdown (Red 2 Hz fast flash) */
    if (in->crit_low_batt) {
        g_led.active_tier = 5U;
        uint8_t on = (uint8_t)(((g_tick_cnt / 5U) & 1U) == 0U);
        commit_logo_if_changed(on ? 0xE0U : 0x00U, 0x00U, 0x00U);
        hw_led_set_p4(on ? 0x0FU : 0x00U);
        return;
    }

    /* Tier 6: Off-Charge or Dock-Standby (P1-P4 OFF, Solid Red only while actively
     * charging; OFF when full or unplugged while awaiting OFF-switch sleep;
     * PA8 5-LED dock strip runs independently while seated on dock) */
    if (in->off_charge || in->dock_standby) {
        g_led.active_tier = 6U;
        hw_led_set_p4(0x00U);
        if (in->charging && !in->charge_full) {
            commit_logo_if_changed(0xC0U, 0x00U, 0x00U);
        } else {
            commit_logo_if_changed(0x00U, 0x00U, 0x00U);
        }
        return;
    }

    /* Tier 7: CDC interactive debug console (Vivid Orange; White while Home held) */
    if (in->mode == (uint8_t)HW_LED_MODE_CDC) {
        g_led.active_tier = 7U;
        if (in->home_pressed) {
            commit_logo_if_changed(0xE0U, 0xE0U, 0xE0U);
        } else {
            commit_logo_if_changed(0xFFU, 0x48U, 0x00U);
        }
        uint8_t step = (uint8_t)((g_tick_cnt >> 2) & 3U);
        hw_led_set_p4((uint8_t)(1U << step));
        return;
    }

    /* Tier 8: Operation confirmation flash (1x / 2x / 3x crisp White blink @ 150ms/edge) */
    if (g_op_flash_edges > 0U) {
        g_led.active_tier = 8U;
        uint8_t on = (uint8_t)((g_op_flash_edges & 1U) == 0U);
        if ((g_tick_cnt % 3U) == 0U) {
            g_op_flash_edges--;
        }
        commit_logo_if_changed(on ? 0xE0U : 0x00U, on ? 0xE0U : 0x00U, on ? 0xE0U : 0x00U);
        hw_led_set_p4(on ? 0x0FU : 0x00U);
        return;
    }

    /* Tier 9: Macro recording active (Solid Purple #FF00FF per official manual p.8) */
    if (in->macro_rec_active) {
        g_led.active_tier = 9U;
        commit_logo_if_changed(0xFFU, 0x00U, 0xFFU);
        hw_led_set_p4(0x09U);
        return;
    }

    /* Tier 12 Base: Active Gamepad Mode LOGO color / custom `kr` RGB + Breath / Spectrum */
    g_led.active_tier = 12U;
    uint8_t r = 0U, g = 0U, b = 0U;
    const cfw_logo_cfg_t *lc = &cfw_cfg_get()->logo;
    if (g_led.kr_override) {
        if (g_led.kr_open && lc->eff_type != 4U) {
            uint32_t sc = g_led.kr_bright;
            uint8_t  br_r = g_led.kr_r, br_g = g_led.kr_g, br_b = g_led.kr_b;
            if (lc->color_idx == 9U || lc->eff_type == 2U) {
                g_logo_hue = (uint16_t)((g_logo_hue + (uint16_t)(g_led.kr_speed / 4U + 6U)) % 1536U);
                hsv_wheel_1536(g_logo_hue, &br_r, &br_g, &br_b);
            }
            r = (uint8_t)(((uint32_t)br_r * sc) / 100U);
            g = (uint8_t)(((uint32_t)br_g * sc) / 100U);
            b = (uint8_t)(((uint32_t)br_b * sc) / 100U);
            if (g_led.kr_mode == 1U || lc->eff_type == 1U) {
                (void)step_triangle_wave(&g_breath_val, &g_breath_dir, g_led.kr_speed, 20U);
                r = (uint8_t)(((uint32_t)r * g_breath_val) >> 8);
                g = (uint8_t)(((uint32_t)g * g_breath_val) >> 8);
                b = (uint8_t)(((uint32_t)b * g_breath_val) >> 8);
            }
        }
    } else {
        mode_base_rgb(in->mode, &r, &g, &b);
    }

    /* Disconnected state: LOGO blinks 1.0 Hz (reconnecting) / 2.0 Hz (pairing) */
    if (!in->connected) {
        if (r == 0U && g == 0U && b == 0U) {
            mode_base_rgb(in->mode, &r, &g, &b);
        }
        uint32_t div = in->pairing ? 5U : 10U; /* 5*50ms=250ms (2Hz) / 10*50ms=500ms (1Hz) */
        if (((g_tick_cnt / div) & 1U) != 0U) {
            r = 0U; g = 0U; b = 0U;
        }
    }

    /* Tier 10 Overlay: Plug-in charge double-flash (2x Red @ 2 Hz) */
    if (g_plug_flash_rem > 0U) {
        g_led.active_tier = 10U;
        if ((g_tick_cnt % 5U) == 0U) {
            g_plug_flash_rem--;
        }
        if (g_plug_flash_rem & 1U) {
            r = 0xD0U; g = 0x00U; b = 0x00U;
        } else {
            r = 0x00U; g = 0x00U; b = 0x00U;
        }
    } else if (in->low_batt && !in->charging && !in->charge_full) {
        /* Tier 11 Overlay: Low-battery periodic alert (2 Hz for 10 s every 60 s) */
        g_low_win_ticks++;
        if (g_low_win_ticks >= 1200U) {
            g_low_win_ticks = 0U;
        }
        if (g_low_win_ticks < 200U) {
            g_led.active_tier = 11U;
            if (((g_tick_cnt / 5U) & 1U) == 0U) {
                r = 0xD0U; g = 0x00U; b = 0x00U;
            } else {
                r = 0x00U; g = 0x00U; b = 0x00U;
            }
        }
    } else {
        g_low_win_ticks = 0U;
    }

    commit_logo_if_changed(r, g, b);

    /* Player 1-4 LEDs (+ Active Turbo rate blink overlay; brightness 0 turns P1-P4 off) */
    uint8_t p4 = 0x01U;
    if (in->connected) {
        if (cfw_cfg_get()->aisle_light_bright == 0U && !in->turbo_firing) {
            p4 = 0x00U;
        } else {
            p4 = (in->host_led_mask != 0U) ? (in->host_led_mask & 0x0FU) : 0x01U;
            if (in->turbo_firing) {
                /* Blink assigned player mask at active Turbo rate (clamped to 20 Hz tick resolution) */
                uint32_t hz  = (in->turbo_rate_hz > 0U) ? in->turbo_rate_hz : 8U;
                uint32_t div = (hz >= 10U) ? 1U : (10U / hz);
                if (((g_tick_cnt / div) & 1U) != 0U) {
                    p4 = 0x00U;
                }
            }
        }
    } else if (in->mode == (uint8_t)HW_LED_MODE_SWITCH1) {
        static const uint8_t chase6[6] = { 0x01U, 0x02U, 0x04U, 0x08U, 0x04U, 0x02U };
        p4 = chase6[(g_tick_cnt / (in->pairing ? 5U : 10U)) % 6U];
    } else {
        uint32_t div = in->pairing ? 5U : 10U;
        p4 = (((g_tick_cnt / div) & 1U) == 0U) ? 0x01U : 0x00U;
    }

    if (p4 != g_last_p4) {
        hw_led_set_p4(p4);
    }

    /* Switch Subcmd 0x38 HOME Light -> EXT6 LED (PA12) */
    uint8_t home_on = (in->connected && in->mode == (uint8_t)HW_LED_MODE_SWITCH1
                       && in->switch_home_led) ? 1U : 0U;
    if (home_on != g_last_home_led) {
        g_last_home_led = home_on;
        hw_input_set_home_led(home_on);
#if defined(BOARD_PRO2HD)
        gpio_init_output(PIN_LED_EXT6_PORT, PIN_LED_EXT6_BIT, home_on ? 0 : 1);
        if (home_on) {
            board_leds_power_on();
        }
#endif
    }
}

void hw_led_poweroff_blank(void)
{
    hw_led_set_p4(0x00U);
    g_last_home_led = 0U;
    hw_input_set_home_led(0U);
#if defined(BOARD_PRO2HD)
    gpio_init_output(PIN_LED_EXT6_PORT, PIN_LED_EXT6_BIT, 1);
#endif
    g_logo_valid  = 0U;
    g_strip_valid = 0U;
    g_last_r = g_last_g = g_last_b = 0U;
    g_led.cur_r = g_led.cur_g = g_led.cur_b = 0U;
    if (g_led.strip_active) {
        uint8_t zero15[STRIP_PHY_LEDS * 3U];
        memset(zero15, 0, sizeof(zero15));
        ws2812_write_pa8_strip(zero15);
        g_led.strip_active = 0U;
    }
    /* Send (0,0,0) to WS2812 and keep PA7 driven LOW (do NOT restore LED anode rail) */
    ws2812_write_pa7(0U, 0U, 0U, 0);
}

void hw_led_blank_boot(void)
{
    g_logo_valid = 0U;
    g_last_r = g_last_g = g_last_b = 0U;
    g_led.cur_r = g_led.cur_g = g_led.cur_b = 0U;
    ws2812_write_pa7(0U, 0U, 0U, 0);
}

void hw_led_get_status(hw_led_status_t *out)
{
    if (out != NULL) {
        *out = g_led;
    }
}
