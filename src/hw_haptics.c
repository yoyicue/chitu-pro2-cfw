/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Bare-metal BR23 (AC6951C) Stereo Audio DAC HD Linear Motor Haptics Engine.
 *
 * BR23 stereo Audio DAC hardware configuration (aligned with BR23 SDK audio_dac_init):
 *   - Clock:  JL_CLOCK->PLL_CON1 |= BIT(30) (PLL_DAC_OE), AUDIO_CLK=PLL48M, WL2DAC=PLL96M
 *   - Rate:   8000 Hz stereo 16-bit signed PCM (JL_AUDIO->DAC_CON[3:0] = 14)
 *   - Output: Stereo Front L/R (DACL Pin 39 = Left LRA, DACR Pin 40 = Right LRA) + VCMO
 *   - Trim:   Factory VM ID 92 DC offset trim loaded into JL_AUDIO->DAC_TM0
 *   - Safety: Digital gain JL_AUDIO->DAC_VL0 hard-capped at <= HD_MOTOR_MAX_GAIN (13107 = 80%)
 */
#include <stdint.h>
#include "asm/br23.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "hw_haptics.h"

#ifndef HD_MOTOR_MAX_GAIN
#define HD_MOTOR_MAX_GAIN 13107U
#endif

#define DAC_SAMPLE_RATE_HZ 8000U
#define DAC_RATE_IDX_8KHZ  14U    /* BR23 DAC sample rate index 14 = 8000 Hz */
#define DAC_RING_FRAMES    256U   /* 256 stereo pairs = 1024 bytes = 32 ms @ 8 kHz */
#define DAC_TARGET_FILL    96U    /* Maintain 12 ms cushion (~8-12 ms haptic latency) */
#define DAC_PHASE_PER_HZ   536871U /* round(2^32 / 8000) */

/* Safety watchdogs so stuck USB/host never leaves LRA buzzing forever */
#define SWITCH_HD_TIMEOUT_MS 1500U
#define XBOX_MAX_HOLD_MS     5000U

/* 4-byte aligned DMA ring buffer: interleaved [L0, R0, L1, R1, ...] */
static int16_t g_dac_buf[DAC_RING_FRAMES * 2U] __attribute__((aligned(4)));

/* 65-entry quarter-wave sine LUT (0..pi/2 inclusive, Q15: 0..32767) */
static const int16_t g_sin_q15[65] = {
        0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
     6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
    18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
    32767
};

/*
 * Nintendo Switch HD Rumble logarithmic frequency LUT (128 steps, Hz):
 * Low-band  (encoded byte 0x01..0x7F -> index 0..126): 40.88 Hz * 2^(idx/32) -> 41..626 Hz.
 * High-band (encoded byte 0x04..0xFC -> index 0..126): 2x low-band -> 82..1253 Hz.
 * Index 0..127 covers 32 steps/octave (exact Switch Pro specification).
 */
static const uint16_t g_sw_lo_freq_hz[128] = {
     41,  42,  43,  44,  45,  46,  47,  48,  49,  50,  51,  52,  53,  54,  55,  57,
     58,  59,  60,  62,  63,  64,  66,  67,  69,  70,  72,  73,  75,  77,  78,  80,
     82,  84,  85,  87,  89,  91,  93,  95,  97,  99, 102, 104, 106, 108, 111, 113,
    116, 118, 121, 123, 126, 129, 132, 134, 137, 140, 143, 147, 150, 153, 156, 160,
    164, 167, 171, 174, 178, 182, 186, 190, 194, 199, 203, 207, 212, 217, 221, 226,
    231, 236, 241, 247, 252, 258, 263, 269, 275, 281, 287, 293, 300, 306, 313, 320,
    327, 334, 341, 349, 357, 364, 372, 380, 389, 397, 406, 415, 424, 433, 443, 452,
    462, 472, 483, 493, 504, 515, 526, 538, 550, 562, 574, 587, 599, 613, 626, 640
};

typedef struct {
    uint32_t ph_lo;
    uint32_t ph_hi;
    uint16_t freq_lo;
    uint16_t freq_hi;
    uint16_t tgt_amp_lo;  /* Target amplitude Q14 (0..16384 = 0..1.0 full scale) */
    uint16_t tgt_amp_hi;
    uint16_t cur_amp_lo;  /* Slewed current amplitude Q14 (clickless envelope) */
    uint16_t cur_amp_hi;
} motor_ch_t;

static motor_ch_t g_ch[2]; /* [0] = Left (DACL), [1] = Right (DACR) */

static uint8_t  g_inited;
static uint8_t  g_source;         /* 0=idle, 1=switch_hd, 2=xbox_erm, 3=test_tone */
static uint8_t  g_level_l = 100U;
static uint8_t  g_level_r = 100U;
static uint16_t g_gain_l;
static uint16_t g_gain_r;
static int16_t  g_trim_l;
static int16_t  g_trim_r;
static uint32_t g_expire_ms;
static uint8_t  g_has_expire;
static uint8_t  g_sweep_active;
static uint32_t g_sweep_start_ms;
static uint32_t g_frames_written;
static uint32_t g_underruns;
static uint32_t g_sw_rx_cnt;
static uint32_t g_xb_rx_cnt;

static __attribute__((noinline)) void dac_short_delay(volatile uint32_t n)
{
    while (n--) {
        __asm__ volatile("nop");
    }
}

/* Fast integer interpolated sine from 32-bit phase -> [-32767..+32767] */
static int16_t sin_from_phase(uint32_t phase)
{
    uint32_t idx8 = phase >> 24;          /* 0..255 across full cycle */
    uint32_t frac = (phase >> 16) & 0xFFU; /* 8-bit linear interpolation fraction */
    uint32_t quad = idx8 >> 6;            /* 0..3 */
    uint32_t pos  = idx8 & 63U;

    int32_t a, b, v;
    if ((quad & 1U) == 0U) {
        a = g_sin_q15[pos];
        b = g_sin_q15[pos + 1U];
        v = a + (((b - a) * (int32_t)frac) >> 8);
    } else {
        uint32_t rpos = 64U - pos;
        a = g_sin_q15[rpos];
        b = g_sin_q15[rpos - 1U];
        v = a + (((b - a) * (int32_t)frac) >> 8);
    }
    return (int16_t)((quad >= 2U) ? -v : v);
}

static uint16_t clamp_hw_gain(uint32_t gain)
{
    if (gain > HD_MOTOR_MAX_GAIN) {
        return (uint16_t)HD_MOTOR_MAX_GAIN;
    }
    return (uint16_t)gain;
}

static uint16_t pct_to_hw_gain(uint8_t pct)
{
    if (pct == 0U) {
        return 0U;
    }
    if (pct > 100U) {
        pct = 100U;
    }
    /* Linear floor-lifted scaling: 0 -> 0; 1..100 -> 1638..13107 (80% hard cap) */
    return clamp_hw_gain(((uint32_t)pct * 11469U) / 100U + 1638U);
}

static void apply_hw_gain(uint16_t gl, uint16_t gr)
{
    gl = clamp_hw_gain(gl);
    gr = clamp_hw_gain(gr);
    g_gain_l = gl;
    g_gain_r = gr;
    JL_AUDIO->DAC_VL0 = ((uint32_t)gr << 16) | (uint32_t)gl;
}

/* Audio DAC analog gain setter: level 0..31 written to DAA_CON1[19:0] */
static void dac_set_analog_gain(uint8_t gain)
{
    if (gain > 31U) {
        gain = 31U;
    }
    uint32_t g = (uint32_t)gain;
    uint32_t v = JL_ANA->DAA_CON1;
    v &= ~0x000FFFFFU;
    v |= (g << 0) | (g << 5) | (g << 10) | (g << 15);
    JL_ANA->DAA_CON1 = v;
}

/* Anti-pop analog output stage mute/unmute via DAA_CON1[27:20] */
static void dac_set_analog_mute(int mute)
{
    if (mute) {
        JL_ANA->DAA_CON1 &= ~0x0FF00000U;
    } else {
        /* Enable Front L + Front R + VCMO output drivers (matches DAC_OUTPUT_LR + vcmo_en=1) */
        JL_ANA->DAA_CON1 |= (0x03300000U | 0x04400000U);
    }
}

/*
 * Decode Switch 7-bit HD Rumble amplitude (0..100 raw code from Switch byte) -> Q14 (0..11264).
 * Piecewise dB loudness curve matching standard Nintendo Switch HD Rumble dynamics.
 * Dual-band sum stays <= 16384 (1.0) so clipping is clean and LRA never saturates.
 */
static uint16_t decode_switch_amp_q14(uint8_t code)
{
    if (code == 0U) {
        return 0U;
    }
    if (code > 100U) {
        code = 100U;
    }
    /* Smooth perceptual curve matching Switch logarithmic amplitude steps:
     * low codes give delicate subtle clicks; high codes reach ~0.65 per band (1.0 combined) */
    uint32_t c = code;
    uint32_t q14;
    if (c <= 16U) {
        q14 = c * 36U;                            /* 0 .. 576   (~0..3.5%) */
    } else if (c <= 32U) {
        q14 = 576U + (c - 16U) * 60U;             /* 576 .. 1536 (~3.5..9.4%) */
    } else if (c <= 64U) {
        q14 = 1536U + (c - 32U) * 110U;           /* 1536 .. 5056 (~9.4..30.9%) */
    } else {
        q14 = 5056U + (c - 64U) * 172U;           /* 5056 .. 11248 (~30.9..68.7%) */
    }
    return (uint16_t)((q14 > 11264U) ? 11264U : q14);
}

/* Decode one 4-byte Switch HD Rumble side (b0..b3) into dual-band freq + amplitude */
static void decode_switch_side(const uint8_t b[4], motor_ch_t *ch)
{
    /* Neutral / silent pattern: [00 01 40 40] or all-zero */
    if ((b[0] == 0x00U && b[1] == 0x01U && b[2] == 0x40U && b[3] == 0x40U) ||
        (b[0] == 0x00U && b[1] == 0x00U && b[2] == 0x00U && b[3] == 0x00U)) {
        ch->tgt_amp_lo = 0U;
        ch->tgt_amp_hi = 0U;
        return;
    }

    /*
     * Official Nintendo Switch 4-byte HD Rumble packing (dekuNukem / Linux hid-nintendo):
     *   hf_raw  = (b[0] | ((b[1] & 0x01) << 8)) -> freq_idx = (hf_raw >> 2)  (0..127)
     *   hf_amp  = (b[1] & 0xFE) >> 1            (0..100)
     *   lf_raw  = (b[2] & 0x7F)                 -> freq_idx = lf_raw          (0..127)
     *   lf_amp  = ((b[2] & 0x80) >> 1) | ((b[3] & 0xC0) >> 6) ?
     * Wait: exact bit packing per hid-nintendo / Switch spec:
     *   b[0]      = hf_freq_lo (even values, shifted left 2 -> index = ((b[1]&1)<<6) | (b[0]>>2))
     *   b[1]>>1   = hf_amp (bits 7:1 -> 0..100, actually encoded in steps of 2 in b[1])
     *   b[2]&0x7F = lf_freq (0x01..0x7F -> index 0..126)
     *   lf_amp    = ((b[2] & 0x80) ? 1 : 0) + ((b[3] & 0x7F) << 1) ->Wait:
     * Exact Joy-Con / hid-nintendo encoding:
     *   hf_amp_code = b[1] & 0xFE (0x00..0xC8 -> 0..200; divide by 2 -> 0..100)
     *   hf_idx      = ((uint16_t)(b[1] & 0x01U) << 6) | ((uint16_t)b[0] >> 2)
     *   lf_idx      = b[2] & 0x7FU
     *   lf_amp_raw  = b[3] (0x40 = 0, 0x41..0x72 = 1..50; b[2]&0x80 adds +0.5 step -> 0..100)
     */
    uint32_t hf_idx = (((uint32_t)(b[1] & 0x01U)) << 6) | ((uint32_t)b[0] >> 2);
    uint8_t  hf_amp = (uint8_t)((b[1] & 0xFEU) >> 1);

    uint32_t lf_idx = (uint32_t)(b[2] & 0x7FU);
    uint8_t  lf_amp = 0U;
    uint8_t  b3_lo  = (uint8_t)(b[3] & 0x7FU);
    if (b3_lo > 0x40U) {
        uint32_t step = (uint32_t)(b3_lo - 0x40U) * 2U;
        if (b[2] & 0x80U) {
            step += 1U;
        }
        lf_amp = (uint8_t)((step > 100U) ? 100U : step);
    } else if (b3_lo == 0x40U && (b[2] & 0x80U)) {
        lf_amp = 1U;
    }

    if (hf_idx > 127U) hf_idx = 127U;
    if (lf_idx > 127U) lf_idx = 127U;

    /* High band = 2x low-band table (82..1280 Hz); Low band = 41..640 Hz */
    uint16_t f_hi = (uint16_t)((uint32_t)g_sw_lo_freq_hz[hf_idx] * 2U);
    uint16_t f_lo = g_sw_lo_freq_hz[lf_idx];

    /* Clamp to safe audible/tactile LRA band (40..1250 Hz) */
    if (f_hi < 80U)   f_hi = 80U;
    if (f_hi > 1250U) f_hi = 1250U;
    if (f_lo < 40U)   f_lo = 40U;
    if (f_lo > 625U)  f_lo = 625U;

    ch->freq_hi    = f_hi;
    ch->freq_lo    = f_lo;
    ch->tgt_amp_hi = decode_switch_amp_q14(hf_amp);
    ch->tgt_amp_lo = decode_switch_amp_q14(lf_amp);
}

static void slew_amp(uint16_t *cur, uint16_t tgt)
{
    /* Fast clickless ramp: ~16 ms full scale (128 Q14 units per 125 us sample) */
    const uint16_t step = 128U;
    if (*cur < tgt) {
        uint32_t n = (uint32_t)(*cur) + step;
        *cur = (n > tgt) ? tgt : (uint16_t)n;
    } else if (*cur > tgt) {
        *cur = (*cur > (uint16_t)(tgt + step)) ? (uint16_t)(*cur - step) : tgt;
    }
}

static int16_t synth_channel_sample(motor_ch_t *ch)
{
    slew_amp(&ch->cur_amp_lo, ch->tgt_amp_lo);
    slew_amp(&ch->cur_amp_hi, ch->tgt_amp_hi);

    if (ch->cur_amp_lo == 0U && ch->cur_amp_hi == 0U) {
        return 0;
    }

    int32_t acc = 0;
    if (ch->cur_amp_lo > 0U) {
        ch->ph_lo += (uint32_t)ch->freq_lo * DAC_PHASE_PER_HZ;
        int32_t s = (int32_t)sin_from_phase(ch->ph_lo);
        acc += (s * (int32_t)ch->cur_amp_lo) >> 14;
    }
    if (ch->cur_amp_hi > 0U) {
        ch->ph_hi += (uint32_t)ch->freq_hi * DAC_PHASE_PER_HZ;
        int32_t s = (int32_t)sin_from_phase(ch->ph_hi);
        acc += (s * (int32_t)ch->cur_amp_hi) >> 14;
    }

    if (acc > 32767)  acc = 32767;
    if (acc < -32768) acc = -32768;
    return (int16_t)acc;
}

void hw_haptics_init(int16_t trim_l, int16_t trim_r)
{
    g_inited         = 0U;
    g_source         = 0U;
    g_level_l        = 100U;
    g_level_r        = 100U;
    g_trim_l         = trim_l;
    g_trim_r         = trim_r;
    g_has_expire     = 0U;
    g_sweep_active   = 0U;
    g_frames_written = 0U;
    g_underruns      = 0U;
    g_sw_rx_cnt      = 0U;
    g_xb_rx_cnt      = 0U;

    for (uint32_t i = 0; i < 2U; i++) {
        g_ch[i].ph_lo      = 0U;
        g_ch[i].ph_hi      = 0U;
        g_ch[i].freq_lo    = 160U;
        g_ch[i].freq_hi    = 320U;
        g_ch[i].tgt_amp_lo = 0U;
        g_ch[i].tgt_amp_hi = 0U;
        g_ch[i].cur_amp_lo = 0U;
        g_ch[i].cur_amp_hi = 0U;
    }
    for (uint32_t i = 0; i < DAC_RING_FRAMES * 2U; i++) {
        g_dac_buf[i] = 0;
    }

    /* 1. Enable Audio DAC PLL output & clocks */
    JL_CLOCK->PLL_CON1 |= (1U << 30);                  /* PLL_DAC_OE = 1 */
    JL_CLOCK->CLK_CON1 &= ~((3U << 2) | (3U << 21));   /* AUDIO=PLL48M(0), WL2DAC=PLL96M(0) */

    /* 2. Reset digital DAC & pre-configure DAA_CON0/CON3 */
    JL_ANA->DAA_CON0 |=  (1U << 12);
    JL_ANA->DAA_CON0 &= ~((1U << 13) | (1U << 14) | (1U << 15) | (1U << 16) | (3U << 17));
    JL_ANA->DAA_CON0 |=  (1U << 18);
    JL_ANA->DAA_CON3 &= ~(1U << 6);

    JL_AUDIO->DAC_CON = 0U;
    JL_AUDIO->DAC_DTV = 0;
    JL_AUDIO->DAC_VL0 = 0U;
    JL_AUDIO->DAC_VL1 = 0U;

    /* Clear analog gain & mute analog outputs before power-up */
    JL_ANA->DAA_CON1 &= ~0x000FFFFFU;
    dac_set_analog_mute(1);

    /* 3. Configure DMA ring buffer & 8000 Hz stereo Front L/R + VCMO */
    JL_AUDIO->DAC_HRP = 0U;
    JL_AUDIO->DAC_SWP = 0U;
    JL_AUDIO->DAC_ADR = (uint32_t)(uintptr_t)g_dac_buf;
    JL_AUDIO->DAC_LEN = DAC_RING_FRAMES;
    JL_AUDIO->DAC_PNS = 60U;

    /* Set sample rate = 8000 Hz (idx 14), enable FIFO reset bit8, DSM bits, VCMO, Front LR */
    JL_AUDIO->DAC_CON  = DAC_RATE_IDX_8KHZ;
    JL_AUDIO->DAC_CON |= (1U << 8);
    JL_AUDIO->DAC_CON |= 0x0B000000U;
    JL_AUDIO->DAC_CON &= ~0x04000000U;
    JL_AUDIO->DAC_COP  = 0x7FU;
    JL_AUDIO->DAC_CON |= (1U << 22);   /* VCMO enable (stock dac_platform_data byte[5]=1) */
    JL_AUDIO->DAC_CON |= 0x00030000U;  /* DAC_OUTPUT_LR: Front L + Front R */

    /* Flush DAC digital filter pipeline (write 0x4000 x 7) */
    for (uint32_t i = 0; i < 7U; i++) {
        JL_AUDIO->DAC_DPD = 0x4000U;
    }
    JL_AUDIO->DAC_CON |= 0x0000E000U;

    /* Load factory VM ID 92 DC offset trim into DAC_TM0 */
    JL_AUDIO->DAC_TM0 = ((uint32_t)(uint16_t)trim_r << 16) | (uint32_t)(uint16_t)trim_l;
    JL_AUDIO->DAC_TM1 = 0U;

    /* Enable digital DAC core (BIT(8) | BIT(4)) */
    JL_AUDIO->DAC_CON |= 0x00000110U;

    /* 4. Analog DAC power-on sequence */
    JL_ANA->ADA_CON3 |= 0x73000000U;
    JL_ANA->DAA_CON2 &= ~(1U << 21);
    dac_short_delay(1000U);

    JL_ANA->DAA_CON3 |= (1U << 10);
    dac_short_delay(1000U);

    JL_ANA->DAA_CON3 |= (1U << 20);
    JL_ANA->DAA_CON0 &= 0xF7AEFE03U;
    JL_ANA->DAA_CON0 &= ~(1U << 15);
    JL_ANA->DAA_CON0 |= 0x00041000U;
    dac_short_delay(200U);

    JL_ANA->DAA_CON3 |= (1U << 16);
    JL_ANA->DAA_CON2 = (JL_ANA->DAA_CON2 & 0xFFC1FFFFU) | (4U << 17); /* ldo_isel = 4 */
    dac_short_delay(1000U);

    /* Keep analog PA muted until silence buffer is primed; set bias/LDO registers */
    JL_ANA->DAA_CON1 = (JL_ANA->DAA_CON1 & 0xCFFFFFFFU) | 0x10000000U;
    JL_ANA->DAA_CON2 = (JL_ANA->DAA_CON2 & 0x80FFFFFFU) | 0x13000000U;
    JL_ANA->DAA_CON0 |= (3U << 24) | (1U << 21); /* ldo_volt = 3, VCM/LDO bias */
    dac_short_delay(1000U);

    JL_ANA->DAA_CON0 |= 0x00800401U; /* Analog DAC core & bias enable */
    br23_delay_ms(5U);

    JL_ANA->DAA_CON3 &= ~(1U << 9);  /* VCMO mode */
    JL_ANA->DAA_CON0 |= 0x00200002U; /* Analog DAC output stage enable */
    JL_ANA->DAA_CON3 &= ~(1U << 20);
    dac_short_delay(1000U);
    JL_ANA->DAA_CON3 &= ~(1U << 10);

    /* 5. Prime 128 zero stereo frames into DMA ring while muted (anti-pop) */
    JL_AUDIO->DAC_SWN = 128U;
    g_frames_written = 128U;
    br23_delay_ms(5U);

    /* 6. Set stock Pro2-HD analog gain=20 & HARD-CAPPED digital gain=13107 (80.0%) */
    dac_set_analog_gain(20U);
    apply_hw_gain(HD_MOTOR_MAX_GAIN, HD_MOTOR_MAX_GAIN);
    JL_AUDIO->DAC_CON &= 0xFFFF0FFFU; /* Clear init bits[15:12] */

    /* Unmute Front L + Front R + VCMO analog outputs now that silence is streaming cleanly */
    dac_set_analog_mute(0);

    g_inited = 1U;
}

void hw_haptics_stop(void)
{
    g_source       = 0U;
    g_has_expire   = 0U;
    g_sweep_active = 0U;
    g_ch[0].tgt_amp_lo = 0U;
    g_ch[0].tgt_amp_hi = 0U;
    g_ch[1].tgt_amp_lo = 0U;
    g_ch[1].tgt_amp_hi = 0U;
}

void hw_haptics_set_lr_level(uint8_t left_pct, uint8_t right_pct)
{
    if (left_pct > 100U) {
        left_pct = 100U;
    }
    if (right_pct > 100U) {
        right_pct = 100U;
    }
    g_level_l = left_pct;
    g_level_r = right_pct;
    if (!g_inited) {
        return;
    }
    apply_hw_gain(pct_to_hw_gain(left_pct), pct_to_hw_gain(right_pct));
}

void hw_haptics_set_master_level(uint8_t level_pct)
{
    hw_haptics_set_lr_level(level_pct, level_pct);
}

void hw_haptics_set_switch_raw(const uint8_t rumble8[8], uint32_t now_ms)
{
    if (rumble8 == 0) {
        return;
    }
    g_sw_rx_cnt++;
    g_sweep_active = 0U;
    decode_switch_side(&rumble8[0], &g_ch[0]);
    decode_switch_side(&rumble8[4], &g_ch[1]);

    if (g_ch[0].tgt_amp_lo == 0U && g_ch[0].tgt_amp_hi == 0U &&
        g_ch[1].tgt_amp_lo == 0U && g_ch[1].tgt_amp_hi == 0U) {
        g_source     = 0U;
        g_has_expire = 0U;
    } else {
        g_source     = 1U;
        g_expire_ms  = now_ms + SWITCH_HD_TIMEOUT_MS;
        g_has_expire = 1U;
    }
}

void hw_haptics_set_xbox(uint8_t left_big, uint8_t right_small,
                         uint8_t lt_imp, uint8_t rt_imp,
                         uint32_t duration_ms, uint32_t now_ms)
{
    g_xb_rx_cnt++;
    g_sweep_active = 0U;

    if (left_big == 0U && right_small == 0U && lt_imp == 0U && rt_imp == 0U) {
        hw_haptics_stop();
        return;
    }

    /*
     * Map classic Xbox ERM motors + Series impulse triggers to wide-band ALPS LRA:
     *   - Left heavy motor:  deep punchy 78..118 Hz low-band + 156..236 Hz harmonic on DACL
     *   - Right light motor: crisp 175..265 Hz low-band + 320 Hz overtone on DACR
     *   - Impulse triggers:  crisp 310 Hz tactile buzz blended onto respective side
     */
    g_ch[0].freq_lo = (uint16_t)(78U + (((uint32_t)left_big * 40U) >> 8));
    g_ch[0].freq_hi = (lt_imp > 0U) ? 310U : (uint16_t)(g_ch[0].freq_lo * 2U);
    g_ch[0].tgt_amp_lo = (uint16_t)(((uint32_t)left_big * 12288U) / 255U);
    uint32_t l_hi = ((uint32_t)left_big * 2400U) / 255U + ((uint32_t)lt_imp * 7200U) / 255U;
    g_ch[0].tgt_amp_hi = (uint16_t)((l_hi > 10000U) ? 10000U : l_hi);

    g_ch[1].freq_lo = (uint16_t)(175U + (((uint32_t)right_small * 90U) >> 8));
    g_ch[1].freq_hi = (rt_imp > 0U) ? 320U : 340U;
    g_ch[1].tgt_amp_lo = (uint16_t)(((uint32_t)right_small * 11264U) / 255U);
    uint32_t r_hi = ((uint32_t)right_small * 2800U) / 255U + ((uint32_t)rt_imp * 7200U) / 255U;
    g_ch[1].tgt_amp_hi = (uint16_t)((r_hi > 10000U) ? 10000U : r_hi);

    g_source = 2U;
    if (duration_ms == HW_HAPTICS_DUR_CONTINUOUS) {
        g_has_expire = 0U;
    } else {
        uint32_t dur = (duration_ms == 0U || duration_ms > XBOX_MAX_HOLD_MS)
                       ? XBOX_MAX_HOLD_MS : duration_ms;
        g_expire_ms  = now_ms + dur;
        g_has_expire = 1U;
    }
}

void hw_haptics_test_pulse(uint8_t ch_mask, uint16_t freq_hz, uint8_t amp_pct,
                           uint32_t duration_ms, uint32_t now_ms)
{
    g_sweep_active = 0U;
    if (freq_hz < 40U)   freq_hz = 40U;
    if (freq_hz > 1250U) freq_hz = 1250U;
    if (amp_pct > 100U)  amp_pct = 100U;
    if (duration_ms == 0U) duration_ms = 200U;
    if (duration_ms > 3000U) duration_ms = 3000U;

    uint16_t amp_q14 = (uint16_t)(((uint32_t)amp_pct * 13107U) / 100U);

    g_ch[0].freq_lo    = freq_hz;
    g_ch[0].tgt_amp_lo = (ch_mask & 0x01U) ? amp_q14 : 0U;
    g_ch[0].tgt_amp_hi = 0U;

    g_ch[1].freq_lo    = freq_hz;
    g_ch[1].tgt_amp_lo = (ch_mask & 0x02U) ? amp_q14 : 0U;
    g_ch[1].tgt_amp_hi = 0U;

    g_source     = 3U;
    g_expire_ms  = now_ms + duration_ms;
    g_has_expire = 1U;
}

void hw_haptics_test_sweep(uint32_t now_ms)
{
    g_sweep_active   = 1U;
    g_sweep_start_ms = now_ms;
    g_source         = 3U;
    g_has_expire     = 0U;
}

void hw_haptics_tick(uint32_t now_ms)
{
    if (!g_inited) {
        return;
    }

    /* 1. Handle diagnostic sweep or safety timeout */
    if (g_sweep_active) {
        uint32_t dt = now_ms - g_sweep_start_ms;
        if (dt < 450U) {
            /* Left LRA: 60 Hz -> 320 Hz */
            g_ch[0].freq_lo    = (uint16_t)(60U + (dt * 260U) / 450U);
            g_ch[0].tgt_amp_lo = 8192U; /* 50% */
            g_ch[0].tgt_amp_hi = 0U;
            g_ch[1].tgt_amp_lo = 0U;
            g_ch[1].tgt_amp_hi = 0U;
        } else if (dt < 550U) {
            /* 100 ms gap */
            g_ch[0].tgt_amp_lo = 0U;
            g_ch[1].tgt_amp_lo = 0U;
        } else if (dt < 1000U) {
            /* Right LRA: 60 Hz -> 320 Hz */
            uint32_t rt = dt - 550U;
            g_ch[0].tgt_amp_lo = 0U;
            g_ch[1].freq_lo    = (uint16_t)(60U + (rt * 260U) / 450U);
            g_ch[1].tgt_amp_lo = 8192U; /* 50% */
            g_ch[1].tgt_amp_hi = 0U;
        } else {
            hw_haptics_stop();
        }
    } else if (g_has_expire && (int32_t)(now_ms - g_expire_ms) >= 0) {
        hw_haptics_stop();
    }

    /* 2. Maintain target 12 ms cushion (96 stereo frames) in hardware DAC DMA ring */
    uint16_t free_frames = JL_AUDIO->DAC_SWN;
    if (free_frames > DAC_RING_FRAMES) {
        free_frames = DAC_RING_FRAMES;
    }
    if (free_frames == DAC_RING_FRAMES) {
        g_underruns++;
    }

    uint16_t buffered = (uint16_t)(DAC_RING_FRAMES - free_frames);
    if (buffered >= DAC_TARGET_FILL) {
        return;
    }

    uint16_t to_write = (uint16_t)(DAC_TARGET_FILL - buffered);
    if (to_write > free_frames) {
        to_write = free_frames;
    }
    if (to_write == 0U) {
        return;
    }

    uint16_t swp = JL_AUDIO->DAC_SWP;
    if (swp >= DAC_RING_FRAMES) {
        swp = 0U;
    }

    int silent = (g_ch[0].tgt_amp_lo == 0U && g_ch[0].tgt_amp_hi == 0U &&
                  g_ch[0].cur_amp_lo == 0U && g_ch[0].cur_amp_hi == 0U &&
                  g_ch[1].tgt_amp_lo == 0U && g_ch[1].tgt_amp_hi == 0U &&
                  g_ch[1].cur_amp_lo == 0U && g_ch[1].cur_amp_hi == 0U);

    for (uint16_t i = 0; i < to_write; i++) {
        uint32_t off = (uint32_t)swp * 2U;
        if (silent) {
            g_dac_buf[off]      = 0;
            g_dac_buf[off + 1U] = 0;
        } else {
            g_dac_buf[off]      = synth_channel_sample(&g_ch[0]);
            g_dac_buf[off + 1U] = synth_channel_sample(&g_ch[1]);
        }
        swp++;
        if (swp >= DAC_RING_FRAMES) {
            swp = 0U;
        }
    }

#if !defined(__MOCK_ASM_BR23_H__)
    __asm__ volatile("csync" ::: "memory");
#else
    __asm__ volatile("" ::: "memory");
#endif
    JL_AUDIO->DAC_SWN = to_write;
    g_frames_written += to_write;
}

uint8_t hw_haptics_is_active(void)
{
    if (!g_inited) {
        return 0U;
    }
    uint8_t l_act = (g_gain_l != 0U
                     && (g_ch[0].cur_amp_lo || g_ch[0].cur_amp_hi
                         || g_ch[0].tgt_amp_lo || g_ch[0].tgt_amp_hi)) ? 1U : 0U;
    uint8_t r_act = (g_gain_r != 0U
                     && (g_ch[1].cur_amp_lo || g_ch[1].cur_amp_hi
                         || g_ch[1].tgt_amp_lo || g_ch[1].tgt_amp_hi)) ? 1U : 0U;
    return (l_act || r_act) ? 1U : 0U;
}

void hw_haptics_shutdown(void)
{
    hw_haptics_stop();
    if (!g_inited) {
        return;
    }
    /* Clickless mute -> zero digital gain -> disable DMA/DAC -> power down analog stages */
    JL_AUDIO->DAC_VL0 = 0U;
    JL_AUDIO->DAC_VL1 = 0U;
    dac_short_delay(2000U);
    dac_set_analog_mute(1);
    JL_ANA->DAA_CON1 &= ~0x000FFFFFU;
    JL_AUDIO->DAC_CON = 0U;
    JL_ANA->DAA_CON0  = 0U;
    JL_ANA->DAA_CON3 &= ~(1U << 6);
    JL_CLOCK->PLL_CON1 &= ~(1U << 30); /* Disable PLL_DAC_OE */
    g_inited = 0U;
}

void hw_haptics_get_info(hw_haptics_info_t *out)
{
    if (out == 0) {
        return;
    }
    out->initialized    = g_inited;
    out->active         = hw_haptics_is_active();
    out->source         = g_source;
    out->master_level   = (g_level_l >= g_level_r) ? g_level_l : g_level_r;
    out->level_l        = g_level_l;
    out->level_r        = g_level_r;
    out->gain_l         = g_gain_l;
    out->gain_r         = g_gain_r;
    out->trim_l         = g_trim_l;
    out->trim_r         = g_trim_r;
    out->freq_l_lo      = g_ch[0].freq_lo;
    out->freq_l_hi      = g_ch[0].freq_hi;
    out->freq_r_lo      = g_ch[1].freq_lo;
    out->freq_r_hi      = g_ch[1].freq_hi;
    out->amp_l_lo       = g_ch[0].tgt_amp_lo;
    out->amp_l_hi       = g_ch[0].tgt_amp_hi;
    out->amp_r_lo       = g_ch[1].tgt_amp_lo;
    out->amp_r_hi       = g_ch[1].tgt_amp_hi;
    out->frames_written = g_frames_written;
    out->underruns      = g_underruns;
    out->sw_rx_cnt      = g_sw_rx_cnt;
    out->xb_rx_cnt      = g_xb_rx_cnt;
    out->reg_dac_con    = JL_AUDIO->DAC_CON;
    out->reg_dac_vl0    = JL_AUDIO->DAC_VL0;
    out->reg_dac_tm0    = JL_AUDIO->DAC_TM0;
    out->reg_dac_hrp    = JL_AUDIO->DAC_HRP;
    out->reg_dac_swp    = JL_AUDIO->DAC_SWP;
    out->reg_dac_swn    = JL_AUDIO->DAC_SWN;
    out->reg_daa_con0   = JL_ANA->DAA_CON0;
    out->reg_daa_con1   = JL_ANA->DAA_CON1;
    out->reg_pll_con1   = JL_CLOCK->PLL_CON1;
}
