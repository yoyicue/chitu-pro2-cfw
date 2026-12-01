/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Hardware Input Driver:
 *   - Time-multiplexed button, paddle, and rear 3-position switch scan
 *   - Direct microswitch triggers (PA10=ZL, PB3=ZR) & P33 shoulders (PR1=L, PR0=R)
 *   - External 12-bit dual Hall stick ADC (PB8=CS, PA6=CLK, PA5=DAT, 13-byte frame)
 *   - Interactive 4-axis Hall stick self-calibration & configurable deadzone/inversion
 */
#include <stdint.h>
#include "asm/br23.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "hw_input.h"

extern uint8_t p33_rx_1byte(uint16_t addr);
extern void    p33_tx_1byte(uint16_t addr, uint8_t data);

/* P33 RTC-domain PR0/PR1 registers (asm/power/p33.h) */
#define R3_PR_IN_ADDR   0x8098U
#define R3_PR_DIR_ADDR  0x809AU
#define R3_PR_DIE_ADDR  0x809BU
#define R3_PR_PU_ADDR   0x809CU
#define R3_PR_PD_ADDR   0x809DU

static uint8_t        g_led_mask4 = 0x00U;
static uint8_t        g_home_led  = 0x00U;
static hw_stick_cal_t g_stick_cal = {
    .lx = { 750U, 2048U, 3250U },
    .ly = { 750U, 2048U, 3250U },
    .rx = { 750U, 2048U, 3250U },
    .ry = { 750U, 2048U, 3250U },
};
static uint8_t  g_inner_dz_pct[2]  = { 5U, 5U };
static uint8_t  g_outer_max_pct[2] = { 95U, 95U };
static uint8_t  g_axis_inv[4]      = { 0U, 0U, 0U, 0U }; /* LX, LY, RX, RY user invert */

/* Interactive stick calibration tracking state */
static uint8_t  g_scal_active;
static uint8_t  g_scal_cen_cnt;
static uint32_t g_scal_cen_sum[4];
static uint16_t g_scal_min[4];
static uint16_t g_scal_max[4];
static uint16_t g_scal_cen[4];

static uint16_t g_prev_raw[4] = { 2048U, 2048U, 2048U, 2048U };
static uint8_t  g_prev_valid  = 0U;
static uint32_t g_stick_consec_err;
static uint32_t g_stick_max_consec_err;
static uint32_t g_stick_resync_cnt;
static uint8_t  g_stick_err_frame[13];
static uint8_t  g_stick_ever_read;
static uint32_t g_stick_last_ms;
static uint8_t  g_stick_resync_active;
static uint32_t g_stick_resync_until_ms;

int hw_input_parse_stick_frame(const uint8_t buf[13], uint16_t ch4_out[4])
{
    if (buf == 0) {
        return 0;
    }
    /* Reserved tail bytes [8..11] are always 0x00 and 12-bit channel high nibbles are 0x0;
     * enforcing both prevents floating-line noise edges from passing the 8-bit sum check. */
    if ((buf[8] | buf[9] | buf[10] | buf[11]) != 0U) {
        return 0;
    }
    if (((buf[1] | buf[3] | buf[5] | buf[7]) & 0xF0U) != 0U) {
        return 0;
    }
    uint8_t sum     = 0U;
    uint8_t or_axes = 0U;
    for (uint32_t i = 0U; i < 8U; i++) {
        sum     = (uint8_t)(sum + buf[i]);
        or_axes |= buf[i];
    }
    if (or_axes == 0U || sum != buf[12]) {
        return 0;
    }
    if (ch4_out != 0) {
        for (uint32_t c = 0U; c < 4U; c++) {
            ch4_out[c] = (uint16_t)buf[c * 2U]
                       | (uint16_t)((buf[c * 2U + 1U] & 0x0FU) << 8);
        }
    }
    return 1;
}

int hw_input_stick_err_should_resync(uint32_t consec_err)
{
    if (consec_err < 8U) {
        return 0;
    }
    return (((consec_err - 8U) % 16U) == 0U) ? 1 : 0;
}

int hw_input_stick_err_should_center(uint32_t consec_err)
{
    return (consec_err >= 32U) ? 1 : 0;
}

int hw_input_stick_needs_cold_wake(uint8_t ever_read, uint32_t last_ms, uint32_t now_ms)
{
    if (!ever_read) {
        return 1;
    }
    return ((uint32_t)(now_ms - last_ms) >= 10U) ? 1 : 0;
}

int hw_input_stick_resync_active(uint8_t active, uint32_t until_ms, uint32_t now_ms)
{
    if (!active) {
        return 0;
    }
    return ((int32_t)(now_ms - until_ms) < 0) ? 1 : 0;
}

static __attribute__((noinline)) void short_delay(volatile uint32_t loops)
{
    while (loops--) {
        __asm__ volatile("nop");
    }
}

int16_t hw_input_normalize_axis(uint16_t raw, const hw_axis_cal_t *c,
                                int hw_invert, uint8_t user_inv,
                                uint8_t inner_pct, uint8_t outer_pct)
{
    int32_t v   = (int32_t)raw;
    int32_t cen = (int32_t)c->center;
    int32_t out;

    if (v >= cen) {
        int32_t span = (int32_t)c->max - cen;
        if (span < 64) {
            span = 1024;
        }
        int32_t delta = v - cen;
        if (delta >= span) {
            out = 32767;
        } else {
            out = (delta * 32767) / span;
        }
    } else {
        int32_t span = cen - (int32_t)c->min;
        if (span < 64) {
            span = 1024;
        }
        int32_t delta = cen - v;
        if (delta >= span) {
            out = -32768;
        } else {
            out = -((delta * 32768) / span);
        }
    }

    if (hw_invert ^ (user_inv ? 1 : 0)) {
        out = (out <= -32768) ? 32767 : -out;
    }

    int32_t dz  = ((int32_t)((inner_pct > 45U) ? 45U : inner_pct) * 32767) / 100;
    int32_t top = ((int32_t)((outer_pct < 55U) ? 55U : ((outer_pct > 100U) ? 100U : outer_pct)) * 32767) / 100;
    if (top <= dz + 512) {
        top = dz + 512;
    }

    if (out > -dz && out < dz) {
        return 0;
    }
    if (out > 0) {
        out = ((out - dz) * 32767) / (top - dz);
    } else {
        out = ((out + dz) * 32768) / (top - dz);
    }
    if (out > 32767) {
        out = 32767;
    } else if (out < -32768) {
        out = -32768;
    }
    return (int16_t)out;
}

uint8_t hw_input_udlr_to_dpad(uint8_t udlr_mask)
{
    int up    = (udlr_mask & 0x01U) ? 1 : 0;
    int down  = (udlr_mask & 0x02U) ? 1 : 0;
    int left  = (udlr_mask & 0x04U) ? 1 : 0;
    int right = (udlr_mask & 0x08U) ? 1 : 0;
    if (up && down)    { up = 0; down = 0; }
    if (left && right) { left = 0; right = 0; }
    if (up && right)   return 1U;
    if (up && left)    return 7U;
    if (down && right) return 3U;
    if (down && left)  return 5U;
    if (up)            return 0U;
    if (right)         return 2U;
    if (down)          return 4U;
    if (left)          return 6U;
    return 8U;
}

uint8_t hw_input_dpad_to_udlr(uint8_t dpad)
{
    switch (dpad) {
    case 0U: return 0x01U; /* N  */
    case 1U: return 0x09U; /* NE */
    case 2U: return 0x08U; /* E  */
    case 3U: return 0x0AU; /* SE */
    case 4U: return 0x02U; /* S  */
    case 5U: return 0x06U; /* SW */
    case 6U: return 0x04U; /* W  */
    case 7U: return 0x05U; /* NW */
    default: return 0x00U;
    }
}

void hw_input_set_led_mask(uint8_t led_mask4)
{
    g_led_mask4 = led_mask4 & 0x0FU;
}

void hw_input_set_home_led(uint8_t on)
{
    g_home_led = on ? 1U : 0U;
}

void hw_input_set_stick_cal(const hw_stick_cal_t *cal)
{
    if (cal != 0) {
        g_stick_cal = *cal;
    }
}

void hw_input_get_stick_cal(hw_stick_cal_t *out)
{
    if (out != 0) {
        *out = g_stick_cal;
    }
}

void hw_input_set_stick_params(uint8_t inner_l_pct, uint8_t outer_l_pct,
                               uint8_t x_inv_l,     uint8_t y_inv_l,
                               uint8_t inner_r_pct, uint8_t outer_r_pct,
                               uint8_t x_inv_r,     uint8_t y_inv_r)
{
    g_inner_dz_pct[0]  = (inner_l_pct > 50U)  ? 50U  : inner_l_pct;
    g_outer_max_pct[0] = (outer_l_pct < 50U)  ? 50U  : ((outer_l_pct > 100U) ? 100U : outer_l_pct);
    g_inner_dz_pct[1]  = (inner_r_pct > 50U)  ? 50U  : inner_r_pct;
    g_outer_max_pct[1] = (outer_r_pct < 50U)  ? 50U  : ((outer_r_pct > 100U) ? 100U : outer_r_pct);
    g_axis_inv[0]      = x_inv_l ? 1U : 0U;
    g_axis_inv[1]      = y_inv_l ? 1U : 0U;
    g_axis_inv[2]      = x_inv_r ? 1U : 0U;
    g_axis_inv[3]      = y_inv_r ? 1U : 0U;
}

void hw_input_stick_cal_start(void)
{
    g_scal_active  = 1U;
    g_scal_cen_cnt = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
        g_scal_cen_sum[i] = 0U;
        g_scal_min[i]     = 4095U;
        g_scal_max[i]     = 0U;
        g_scal_cen[i]     = 2048U;
    }
}

void hw_input_stick_cal_cancel(void)
{
    g_scal_active = 0U;
}

uint8_t hw_input_stick_cal_is_active(void)
{
    return g_scal_active;
}

int hw_input_stick_cal_finish(hw_stick_cal_t *out_cal)
{
    if (!g_scal_active) {
        return 0;
    }
    g_scal_active = 0U;

    /* If center was captured and user rotated sticks through full travel (>=420 LSB each side),
     * commit full min/center/max; if user only rested sticks (center-only quick cal), update centers! */
    if (g_scal_cen_cnt < 8U) {
        return 0;
    }

    hw_stick_cal_t next = g_stick_cal;
    hw_axis_cal_t *dst[4] = { &next.lx, &next.ly, &next.rx, &next.ry };
    int full_ok = 1;
    for (uint32_t i = 0U; i < 4U; i++) {
        uint16_t cen = g_scal_cen[i];
        if (cen < 1100U || cen > 3000U) {
            return 0;
        }
        dst[i]->center = cen;
        if (g_scal_max[i] > cen + 420U && cen > g_scal_min[i] + 420U) {
            dst[i]->min = g_scal_min[i];
            dst[i]->max = g_scal_max[i];
        } else {
            full_ok = 0;
            /* Ensure existing min/max stay safely outside the new rest center */
            if (dst[i]->min + 300U > cen) {
                dst[i]->min = (cen > 950U) ? (uint16_t)(cen - 950U) : 400U;
            }
            if (dst[i]->max < cen + 300U) {
                dst[i]->max = (cen + 950U < 3950U) ? (uint16_t)(cen + 950U) : 3950U;
            }
        }
    }

    (void)full_ok;
    g_stick_cal = next;
    if (out_cal != 0) {
        *out_cal = next;
    }
    return 1;
}

static void stick_cal_feed(uint16_t lx, uint16_t ly, uint16_t rx, uint16_t ry)
{
    uint16_t v[4] = { lx, ly, rx, ry };
    if (g_scal_cen_cnt < 16U) {
        for (uint32_t i = 0U; i < 4U; i++) {
            g_scal_cen_sum[i] += v[i];
        }
        g_scal_cen_cnt++;
        if (g_scal_cen_cnt == 16U) {
            for (uint32_t i = 0U; i < 4U; i++) {
                g_scal_cen[i] = (uint16_t)(g_scal_cen_sum[i] / 16U);
                g_scal_min[i] = g_scal_cen[i];
                g_scal_max[i] = g_scal_cen[i];
            }
        }
        return;
    }
    for (uint32_t i = 0U; i < 4U; i++) {
        if (v[i] < g_scal_min[i]) g_scal_min[i] = v[i];
        if (v[i] > g_scal_max[i]) g_scal_max[i] = v[i];
    }
}

#if defined(BOARD_PRO2HD)

static inline void pin_cfg_in_pd(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->DIE |=  m;
    port->DIR |=  m;
    port->PU  &= ~m;
    port->PD  |=  m;
}

static inline void pin_cfg_in_pu(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->DIE |=  m;
    port->DIR |=  m;
    port->PD  &= ~m;
    port->PU  |=  m;
}

static void pr01_init_input_pu(void)
{
    p33_tx_1byte(R3_PR_DIE_ADDR, (uint8_t)(p33_rx_1byte(R3_PR_DIE_ADDR) | 0x03U));
    p33_tx_1byte(R3_PR_DIR_ADDR, (uint8_t)(p33_rx_1byte(R3_PR_DIR_ADDR) | 0x03U));
    p33_tx_1byte(R3_PR_PD_ADDR,  (uint8_t)(p33_rx_1byte(R3_PR_PD_ADDR)  & ~0x03U));
    p33_tx_1byte(R3_PR_PU_ADDR,  (uint8_t)(p33_rx_1byte(R3_PR_PU_ADDR)  | 0x03U));
}

static void pa7_led_rail_low(void)
{
    uint32_t m = 1U << PIN_RGB_LOGO_BIT;
    JL_PORTA->HD  |=  m;
    JL_PORTA->PD  |=  m;
    JL_PORTA->PU  &= ~m;
    JL_PORTA->OUT &= ~m;
    JL_PORTA->DIR &= ~m;
}

static void pa8_strobe_high(void)
{
    uint32_t m = 1U << PIN_RGB_RING_BIT;
    JL_PORTA->HD  |=  m;
    JL_PORTA->PD  &= ~m;
    JL_PORTA->PU  &= ~m;
    JL_PORTA->OUT |=  m;
    JL_PORTA->DIR &= ~m;
}

static void pa8_strobe_low(void)
{
    uint32_t m = 1U << PIN_RGB_RING_BIT;
    JL_PORTA->PD  &= ~m;
    JL_PORTA->PU  &= ~m;
    JL_PORTA->OUT &= ~m;
    JL_PORTA->DIR &= ~m;
}

static void restore_leds_after_scan(void)
{
    gpio_init_output(PIN_LED_AUX0_PORT, PIN_LED_AUX0_BIT, 1);
    gpio_init_output(PIN_LED_AUX1_PORT, PIN_LED_AUX1_BIT, 1);
    gpio_init_output(PIN_LED_P1_PORT,   PIN_LED_P1_BIT,   (g_led_mask4 & 0x01U) ? 0 : 1);
    gpio_init_output(PIN_LED_P2_PORT,   PIN_LED_P2_BIT,   (g_led_mask4 & 0x02U) ? 0 : 1);
    gpio_init_output(PIN_LED_P3_PORT,   PIN_LED_P3_BIT,   (g_led_mask4 & 0x04U) ? 0 : 1);
    gpio_init_output(PIN_LED_P4_PORT,   PIN_LED_P4_BIT,   (g_led_mask4 & 0x08U) ? 0 : 1);
    gpio_init_output(PIN_LED_EXT6_PORT, PIN_LED_EXT6_BIT, g_home_led ? 0 : 1);
    if (g_led_mask4 != 0U || g_home_led != 0U) {
        board_leds_power_on();
    } else {
        pa7_led_rail_low();
    }

    /* Keep NFC_CS (PB6) idle HIGH so shared IMU/NFC bus stays cleanly deselected */
    gpio_init_output(PIN_NFC_CS_PORT, PIN_NFC_CS_BIT, 1);
}

void hw_input_init(void)
{
    pr01_init_input_pu();

    pin_cfg_in_pu(PIN_BTN_ZL_PORT,   PIN_BTN_ZL_BIT);
    pin_cfg_in_pu(PIN_BTN_ZR_PORT,   PIN_BTN_ZR_BIT);
    pin_cfg_in_pu(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT);

    /* VBUS 5V sense (PB5) + USB Type-C vs Dock sense (PA0):
     * Both PB5 and PA0 MUST be configured as pure floating
     * digital inputs with internal PU=0 & PD=0 so an external PCB network cleanly drives
     * PA0=1 on USB-C cable vs PA0=0 on charging dock pogo pins (internal PD would drag
     * a high-impedance USB-C sense divider low and cause false dock detection!). */
    JL_PORTB->DIE |=  (1U << PIN_VBUS_DET_BIT);
    JL_PORTB->DIR |=  (1U << PIN_VBUS_DET_BIT);
    JL_PORTB->PU  &= ~(1U << PIN_VBUS_DET_BIT);
    JL_PORTB->PD  &= ~(1U << PIN_VBUS_DET_BIT);

    JL_PORTA->DIE |=  (1U << 0);
    JL_PORTA->DIR |=  (1U << 0);
    JL_PORTA->PU  &= ~(1U << 0);
    JL_PORTA->PD  &= ~(1U << 0);

    /* External 12-bit stick ADC SPI Mode 0 pins (PB8=CS_N active-LOW, PA6=CLK, PA5=DAT) */
    JL_PORTB->DIE |=  (1U << PIN_STICK_CS_BIT);
    JL_PORTB->DIR &= ~(1U << PIN_STICK_CS_BIT);
    JL_PORTB->OUT &= ~(1U << PIN_STICK_CS_BIT);

    JL_PORTA->DIE |=  (1U << PIN_STICK_CLK_BIT);
    JL_PORTA->DIR &= ~(1U << PIN_STICK_CLK_BIT);
    JL_PORTA->OUT &= ~(1U << PIN_STICK_CLK_BIT);

    JL_PORTA->DIE |=  (1U << PIN_STICK_DAT_BIT);
    JL_PORTA->DIR |=  (1U << PIN_STICK_DAT_BIT);
    JL_PORTA->PU  &= ~(1U << PIN_STICK_DAT_BIT);
    JL_PORTA->PD  &= ~(1U << PIN_STICK_DAT_BIT);

    g_stick_consec_err      = 0U;
    g_stick_max_consec_err  = 0U;
    g_stick_resync_cnt      = 0U;
    g_stick_ever_read       = 0U;
    g_stick_last_ms         = 0U;
    g_stick_resync_active   = 0U;
    g_stick_resync_until_ms = 0U;

    gpio_init_output(PIN_NFC_CS_PORT, PIN_NFC_CS_BIT, 1);
}

void hw_input_auto_center_boot(void)
{
    uint32_t sum[4] = { 0U, 0U, 0U, 0U };
    uint32_t got    = 0U;
    hw_input_raw_t tmp;
    for (uint32_t i = 0U; i < sizeof(tmp); i++) {
        ((uint8_t *)&tmp)[i] = 0U;
    }

    for (uint32_t attempt = 0U; attempt < 20U && got < 8U; attempt++) {
        br23_delay_ms(2U);
        if (hw_input_read_sticks(0, &tmp)) {
            sum[0] += tmp.raw_lx;
            sum[1] += tmp.raw_ly;
            sum[2] += tmp.raw_rx;
            sum[3] += tmp.raw_ry;
            got++;
        }
    }
    if (got < 4U) {
        return;
    }

    hw_axis_cal_t *axes[4] = {
        &g_stick_cal.lx, &g_stick_cal.ly, &g_stick_cal.rx, &g_stick_cal.ry
    };
    for (uint32_t a = 0U; a < 4U; a++) {
        uint16_t avg = (uint16_t)(sum[a] / got);
        int32_t diff = (int32_t)avg - (int32_t)axes[a]->center;
        if (diff < 0) {
            diff = -diff;
        }
        if (diff <= 220 && avg > axes[a]->min + 200U && avg + 200U < axes[a]->max) {
            axes[a]->center = avg;
        }
    }
}

static hw_input_debounce_t g_btn_db;

void hw_input_scan_buttons(gp_state_t *st, hw_input_raw_t *raw)
{
    uint32_t btn   = 0U;
    uint32_t low14 = 0U;
    uint16_t high9 = 0U;

    /* Pull PA7 (WS2812 LOGO DIN + P1-P4 anode) & PA8 LOW and switch PB6 (MINUS / NFC_CS)
     * to IN+PU BEFORE masking IRQs, holding PA7 LOW for >= 330 us via hardware JL_TIMER0:
     *   1. Guarantees > 280 us WS2812B-V5 RET reset on EVERY scan so the single PA7 HIGH->LOW
     *      edge (< 24 bits) always resets WS2812's bit counter without ever latching stray bits!
     *   2. Gives PB6's series isolation resistor + filter cap > 330 us to discharge below V_IL!
     *   3. Keeps BT/BLE Sniff interrupts 100% unmasked throughout the 330 us settle window! */
    uint32_t t_pa7_0 = br23_timer0_cnt();
    pa7_led_rail_low();
    pa8_strobe_low();
    pin_cfg_in_pu(JL_PORTB, 6U);

    pin_cfg_in_pd(JL_PORTC, 4U);
    pin_cfg_in_pd(JL_PORTC, 5U);
    pin_cfg_in_pd(JL_PORTC, 0U);
    pin_cfg_in_pd(JL_PORTC, 2U);
    pin_cfg_in_pd(JL_PORTC, 1U);
    pin_cfg_in_pd(JL_PORTC, 3U);
    pin_cfg_in_pd(JL_PORTA, 3U);
    pin_cfg_in_pd(JL_PORTA, 12U);

    uint8_t  pr_in = p33_rx_1byte(R3_PR_IN_ADDR);
    br23_delay_us(330U);

    uint32_t t_irq_0 = br23_timer0_cnt();
    local_irq_disable();
    pa8_strobe_low();

    /* Sample PB6 (MINUS) after ~340 us discharge and IMMEDIATELY restore NFC_CS=HIGH
     * immediately after sampling so MFRC522 tri-states MISO (PB7)
     * before PB7 (PLUS) is sampled in Phase 2! */
    uint32_t pb_pre = JL_PORTB->IN;
    gpio_init_output(PIN_NFC_CS_PORT, PIN_NFC_CS_BIT, 1);

    pa8_strobe_high();
    short_delay(48U);

    uint32_t pc_hi = JL_PORTC->IN;
    uint32_t pa_hi = JL_PORTA->IN;

    if (pc_hi & (1U << 4))  { high9 |= (1U << 0); btn |= GP_BTN_RS;  }
    if (pc_hi & (1U << 5))  { high9 |= (1U << 1); btn |= GP_BTN_LS;  }
    if (pc_hi & (1U << 0))  { high9 |= (1U << 2); btn |= GP_BTN_M3;  }
    if (pc_hi & (1U << 2))  { high9 |= (1U << 4); btn |= GP_BTN_M1;  }
    if (pc_hi & (1U << 1))  { high9 |= (1U << 5); btn |= GP_BTN_M2;  }
    if (pc_hi & (1U << 3))  { high9 |= (1U << 6); }
    if (pa_hi & (1U << 3))  { high9 |= (1U << 7); }
    if (pa_hi & (1U << 12)) { high9 |= (1U << 8); btn |= GP_BTN_CFG; }

    uint8_t mode_sw = MODE_SW_OFF;
    if (high9 & (1U << 7)) {
        mode_sw = MODE_SW_SWITCH;
    } else if (high9 & (1U << 6)) {
        mode_sw = MODE_SW_PC_BT;
    }

    /* ---- Phase 2: PA8=LOW, configure remaining 11 GPIO pins as IN + PU for active-LOW ---- */
    pa8_strobe_low();

    pin_cfg_in_pu(JL_PORTC, 4U);  /* [3]  X (NS) */
    pin_cfg_in_pu(JL_PORTC, 3U);  /* [4]  Y (NS) */
    pin_cfg_in_pu(JL_PORTA, 2U);  /* [5]  CAPTURE */
    pin_cfg_in_pu(JL_PORTB, 1U);  /* [6]  HOME */
    pin_cfg_in_pu(JL_PORTA, 3U);  /* [7]  A (NS) */
    pin_cfg_in_pu(JL_PORTC, 5U);  /* [8]  B (NS) */
    pin_cfg_in_pu(JL_PORTC, 1U);  /* [9]  DPAD LEFT */
    pin_cfg_in_pu(JL_PORTA, 12U); /* [10] DPAD DOWN */
    pin_cfg_in_pu(JL_PORTC, 2U);  /* [11] DPAD UP */
    pin_cfg_in_pu(JL_PORTC, 0U);  /* [12] DPAD RIGHT */
    pin_cfg_in_pu(JL_PORTB, 7U);  /* [13] PLUS (+) */

    short_delay(80U);

    uint32_t pa_lo = JL_PORTA->IN;
    uint32_t pb_lo = JL_PORTB->IN;
    uint32_t pc_lo = JL_PORTC->IN;

    /* ---- Phase 4: Immediately restore LED push-pull outputs & PA7 HIGH before bit unpacking ---- */
    restore_leds_after_scan();
    uint32_t t_end = br23_timer0_cnt();
    local_irq_enable();

    uint8_t udlr = 0U;

    if ((pr_in & (1U << 1)) == 0U)   { low14 |= (1U << 0);  btn |= GP_BTN_L; }
    if ((pr_in & (1U << 0)) == 0U)   { low14 |= (1U << 1);  btn |= GP_BTN_R; }
    if ((pb_pre & (1U << 6)) == 0U)  { low14 |= (1U << 2);  btn |= GP_BTN_MINUS; }
    if ((pc_lo & (1U << 4)) == 0U)   { low14 |= (1U << 3);  btn |= GP_BTN_X; }
    if ((pc_lo & (1U << 3)) == 0U)   { low14 |= (1U << 4);  btn |= GP_BTN_Y; }
    if ((pa_lo & (1U << 2)) == 0U)   { low14 |= (1U << 5);  btn |= GP_BTN_CAPTURE; }
    if ((pb_lo & (1U << 1)) == 0U)   { low14 |= (1U << 6);  btn |= GP_BTN_HOME; }
    if ((pa_lo & (1U << 3)) == 0U)   { low14 |= (1U << 7);  btn |= GP_BTN_A; }
    if ((pc_lo & (1U << 5)) == 0U)   { low14 |= (1U << 8);  btn |= GP_BTN_B; }
    if ((pc_lo & (1U << 1)) == 0U)   { low14 |= (1U << 9);  udlr |= 0x04U; }
    if ((pa_lo & (1U << 12)) == 0U) { low14 |= (1U << 10); udlr |= 0x02U; }
    if ((pc_lo & (1U << 2)) == 0U)  { low14 |= (1U << 11); udlr |= 0x01U; }
    if ((pc_lo & (1U << 0)) == 0U)  { low14 |= (1U << 12); udlr |= 0x08U; }
    if ((pb_lo & (1U << 7)) == 0U)  { low14 |= (1U << 13); btn |= GP_BTN_PLUS; }

    /* ---- Phase 3: Direct triggers (PA10=ZL, PB3=ZR), VBUS (PB5), USB-C sense (PA0) ---- */
    uint8_t zl   = ((pa_lo & (1U << PIN_BTN_ZL_BIT)) == 0U) ? 1U : 0U;
    uint8_t zr   = ((pb_lo & (1U << PIN_BTN_ZR_BIT)) == 0U) ? 1U : 0U;
    uint8_t vbus = ((pb_lo & (1U << PIN_VBUS_DET_BIT)) != 0U) ? 1U : 0U;
    uint8_t pa0  = ((pa_lo & 1U) != 0U) ? 1U : 0U;

    if (zl) { btn |= GP_BTN_ZL; }
    if (zr) { btn |= GP_BTN_ZR; }

    uint16_t pa7_us = (uint16_t)br23_timer0_span_us(t_pa7_0, t_end);
    uint16_t irq_us = (uint16_t)br23_timer0_span_us(t_irq_0, t_end);

    /* Per-bit 2-sample consecutive debounce for microswitches/triggers + 3-sample guard on CFG */
    hw_input_debounce_step(&g_btn_db, btn, udlr);

    uint32_t db_btn  = g_btn_db.btn_stable;
    uint8_t  db_udlr = g_btn_db.udlr_stable;
    uint8_t  db_zl   = ((db_btn & GP_BTN_ZL) != 0U) ? 1U : 0U;
    uint8_t  db_zr   = ((db_btn & GP_BTN_ZR) != 0U) ? 1U : 0U;

    if (st != 0) {
        st->buttons     = db_btn;
        st->dpad        = hw_input_udlr_to_dpad(db_udlr);
        st->lt          = db_zl ? 1023U : 0U;
        st->rt          = db_zr ? 1023U : 0U;
        st->mode_switch = mode_sw;
    }

    if (raw != 0) {
        raw->low14_mask   = low14;
        raw->high9_mask   = high9;
        raw->zl_pressed   = db_zl;
        raw->zr_pressed   = db_zr;
        raw->vbus_present    = vbus;
        raw->pa0_usb_vbus    = pa0;
        raw->mode_switch     = mode_sw;
        raw->scan_pa7_low_us = pa7_us;
        raw->scan_irq_off_us = irq_us;
    }
}

static inline void stick_clk_pulse_high(uint32_t clk_m)
{
    JL_PORTA->OUT |= clk_m;
    JL_PORTA->OUT |= clk_m;
    JL_PORTA->OUT |= clk_m;
}

static inline void stick_clk_pulse_low(uint32_t clk_m)
{
    JL_PORTA->OUT &= ~clk_m;
    JL_PORTA->OUT &= ~clk_m;
    JL_PORTA->OUT &= ~clk_m;
}

static uint16_t stick_xfer_13b_atomic(uint8_t buf[13])
{
    uint32_t cs_m  = 1U << PIN_STICK_CS_BIT;
    uint32_t clk_m = 1U << PIN_STICK_CLK_BIT;
    uint32_t dat_m = 1U << PIN_STICK_DAT_BIT;

    /* Keep PB8=LOW (active), PA6=LOW (CLK idle), PA5=IN (DAT) */
    JL_PORTB->DIE |=  cs_m;
    JL_PORTA->DIE |=  clk_m | dat_m;
    JL_PORTB->DIR &= ~cs_m;
    JL_PORTA->DIR &= ~clk_m;
    JL_PORTA->DIR |=  dat_m;
    JL_PORTA->OUT &= ~clk_m;
    if ((JL_PORTB->OUT & cs_m) != 0U) {
        JL_PORTB->OUT &= ~cs_m;
        br23_delay_us(15U);
    }

    /* Clock all 13 bytes atomically (~117 us IRQ-off) with generous inter-byte
     * CLK=LOW margin so BT/USB interrupts can never stretch PA6 mid-frame. */
    uint32_t t0 = br23_timer0_cnt();
    local_irq_disable();
    JL_PORTB->OUT &= ~cs_m;
    JL_PORTA->OUT &= ~clk_m;

    for (uint32_t i = 0; i < 13U; i++) {
        uint8_t val = 0U;
        stick_clk_pulse_low(clk_m);
        stick_clk_pulse_low(clk_m);
        for (uint32_t b = 0; b < 8U; b++) {
            stick_clk_pulse_high(clk_m);
            uint32_t bit = (JL_PORTA->IN >> PIN_STICK_DAT_BIT) & 1U;
            val = (uint8_t)((val << 1) | bit);
            stick_clk_pulse_low(clk_m);
        }
        buf[i] = val;
    }
    uint32_t t1 = br23_timer0_cnt();
    local_irq_enable();

    return (uint16_t)br23_timer0_span_us(t0, t1);
}

int hw_input_read_sticks(gp_state_t *st, hw_input_raw_t *raw)
{
    uint8_t  buf[13];
    uint16_t ch[4];
    uint32_t cs_m   = 1U << PIN_STICK_CS_BIT;
    uint32_t clk_m  = 1U << PIN_STICK_CLK_BIT;
    uint32_t now_ms = br23_millis();

    /* Non-blocking 30 ms bus-silent resync window after a consecutive error streak:
     * hold PB8=HIGH & PA6=LOW with zero CPU/IRQ stall so the slave co-processor's
     * idle timeout resets its SPI state machine cleanly back to byte 0. */
    if (g_stick_resync_active) {
        if (hw_input_stick_resync_active(g_stick_resync_active, g_stick_resync_until_ms, now_ms)) {
            JL_PORTA->OUT &= ~clk_m;
            JL_PORTB->OUT |=  cs_m;
            return 0;
        }
        g_stick_resync_active = 0U;
        g_stick_ever_read     = 0U;
    }

    int cold_wake   = hw_input_stick_needs_cold_wake(g_stick_ever_read, g_stick_last_ms, now_ms);
    uint16_t irq_us = stick_xfer_13b_atomic(buf);
    int parsed      = hw_input_parse_stick_frame(buf, ch);

    /* After any >=10 ms polling gap (boot, USB mode switch, NFC scan, post-resync),
     * the external stick co-processor's idle-reset state machine can emit a single
     * priming frame with byte 1 duplicated at byte 2; wait 1.2 ms with IRQs enabled
     * and perform one follow-up read so callers receive a clean frame immediately. */
    if (!parsed && cold_wake) {
        br23_delay_us(1200U);
        irq_us = stick_xfer_13b_atomic(buf);
        parsed = hw_input_parse_stick_frame(buf, ch);
    }

    g_stick_ever_read = 1U;
    g_stick_last_ms   = br23_millis();

    if (raw != 0) {
        for (uint32_t i = 0; i < 13U; i++) {
            raw->stick_frame[i] = buf[i];
        }
        raw->stick_irq_off_us = irq_us;
    }

    if (!parsed) {
        g_stick_consec_err++;
        if (g_stick_consec_err > g_stick_max_consec_err) {
            g_stick_max_consec_err = g_stick_consec_err;
        }
        for (uint32_t i = 0; i < 13U; i++) {
            g_stick_err_frame[i] = buf[i];
        }
        if (hw_input_stick_err_should_resync(g_stick_consec_err)) {
            /* Enter non-blocking 30 ms bus-silent resync window (PB8=HIGH, PA6=LOW) */
            JL_PORTA->OUT &= ~clk_m;
            JL_PORTB->OUT |=  cs_m;
            g_stick_resync_active   = 1U;
            g_stick_resync_until_ms = now_ms + 30U;
            g_stick_resync_cnt++;
        }
        if (st != 0 && hw_input_stick_err_should_center(g_stick_consec_err)) {
            /* Sustained bus fault: neutralize sticks so a disconnected ADC never locks full tilt */
            st->lx = 0;
            st->ly = 0;
            st->rx = 0;
            st->ry = 0;
        }
        if (raw != 0) {
            raw->stick_valid          = 0U;
            raw->stick_err_cnt++;
            raw->stick_consec_err     = g_stick_consec_err;
            raw->stick_max_consec_err = g_stick_max_consec_err;
            raw->stick_resync_cnt     = g_stick_resync_cnt;
            for (uint32_t i = 0; i < 13U; i++) {
                raw->stick_err_frame[i] = g_stick_err_frame[i];
            }
        }
        return 0;
    }

    g_stick_consec_err = 0U;
    for (uint32_t c = 0; c < 4U; c++) {
        uint16_t v = ch[c];
        if (g_prev_valid) {
            uint16_t diff = (v > g_prev_raw[c]) ? (uint16_t)(v - g_prev_raw[c])
                                                : (uint16_t)(g_prev_raw[c] - v);
            if (diff < 40U) {
                v = (uint16_t)((v + (uint32_t)g_prev_raw[c] * 2U) / 3U);
            }
        }
        g_prev_raw[c] = v;
        ch[c] = v;
    }
    g_prev_valid = 1U;

    uint16_t rx = ch[0];
    uint16_t ry = ch[1];
    uint16_t lx = ch[2];
    uint16_t ly = ch[3];

    if (g_scal_active) {
        stick_cal_feed(lx, ly, rx, ry);
    }

    if (raw != 0) {
        raw->raw_lx               = lx;
        raw->raw_ly               = ly;
        raw->raw_rx               = rx;
        raw->raw_ry               = ry;
        raw->stick_valid          = 1U;
        raw->stick_ok_cnt++;
        raw->stick_consec_err     = 0U;
        raw->stick_max_consec_err = g_stick_max_consec_err;
        raw->stick_resync_cnt     = g_stick_resync_cnt;
    }

    if (st != 0) {
        st->lx = hw_input_normalize_axis(lx, &g_stick_cal.lx, 0, g_axis_inv[0], g_inner_dz_pct[0], g_outer_max_pct[0]);
        st->ly = hw_input_normalize_axis(ly, &g_stick_cal.ly, 1, g_axis_inv[1], g_inner_dz_pct[0], g_outer_max_pct[0]);
        st->rx = hw_input_normalize_axis(rx, &g_stick_cal.rx, 1, g_axis_inv[2], g_inner_dz_pct[1], g_outer_max_pct[1]);
        st->ry = hw_input_normalize_axis(ry, &g_stick_cal.ry, 1, g_axis_inv[3], g_inner_dz_pct[1], g_outer_max_pct[1]);
    }
    return 1;
}

#else /* BOARD_DEVBOARD minimal stub */

void hw_input_init(void)
{
    (void)g_led_mask4;
    (void)g_home_led;
    (void)short_delay;
    (void)stick_cal_feed;
    (void)g_prev_raw;
    (void)g_prev_valid;
    (void)g_stick_consec_err;
    (void)g_stick_max_consec_err;
    (void)g_stick_resync_cnt;
    (void)g_stick_err_frame;
    (void)g_stick_ever_read;
    (void)g_stick_last_ms;
    (void)g_stick_resync_active;
    (void)g_stick_resync_until_ms;
}

void hw_input_auto_center_boot(void)
{
}

void hw_input_scan_buttons(gp_state_t *st, hw_input_raw_t *raw)
{
    if (st != 0) {
        st->buttons = 0U;
        st->dpad = 8U;
        st->lt = 0U;
        st->rt = 0U;
        st->mode_switch = MODE_SW_PC_BT;
    }
    if (raw != 0) {
        raw->low14_mask = 0U;
        raw->high9_mask = 0U;
        raw->mode_switch = MODE_SW_PC_BT;
    }
}

int hw_input_read_sticks(gp_state_t *st, hw_input_raw_t *raw)
{
    if (st != 0) {
        st->lx = 0; st->ly = 0; st->rx = 0; st->ry = 0;
    }
    if (raw != 0) {
        raw->stick_valid = 0U;
    }
    return 0;
}

#endif
