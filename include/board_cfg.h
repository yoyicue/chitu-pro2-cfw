/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Board configuration dispatcher (BOARD_PRO2HD vs BOARD_DEVBOARD).
 */
#ifndef __BOARD_CFG_H__
#define __BOARD_CFG_H__

#include <stdint.h>
#include "asm/br23.h"

#if defined(BOARD_DEVBOARD)
  #include "board_devboard_cfg.h"
#elif defined(BOARD_PRO2HD)
  #include "board_pro2hd_cfg.h"
#else
  #error "Define either BOARD_PRO2HD=1 or BOARD_DEVBOARD=1"
#endif

/* ---- Minimal Bare-Metal GPIO Helpers (matches BR23 JL_PORT_FLASH_TypeDef) ---- */
static inline void gpio_init_output(JL_PORT_FLASH_TypeDef *port, uint32_t bit, int high)
{
    uint32_t mask = 1U << bit;
    port->PU  &= ~mask;
    port->PD  &= ~mask;
    port->HD  |=  mask;
    port->DIE |=  mask;
    if (high) {
        port->OUT |= mask;
    } else {
        port->OUT &= ~mask;
    }
    port->DIR &= ~mask; /* 0 = output */
}

static inline void gpio_init_output_maxdrive(JL_PORT_FLASH_TypeDef *port, uint32_t bit, int high)
{
    uint32_t mask = 1U << bit;
    port->PU  &= ~mask;
    port->PD  &= ~mask;
    port->HD0 |=  mask;
    port->HD  |=  mask;
    port->DIE |=  mask;
    if (high) {
        port->OUT |= mask;
    } else {
        port->OUT &= ~mask;
    }
    port->DIR &= ~mask;
}

static inline void gpio_write(JL_PORT_FLASH_TypeDef *port, uint32_t bit, int high)
{
    uint32_t mask = 1U << bit;
    if (high) {
        port->OUT |= mask;
    } else {
        port->OUT &= ~mask;
    }
}

static inline void gpio_toggle(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    port->OUT ^= (1U << bit);
}

static inline void gpio_init_input_pu(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t mask = 1U << bit;
    port->DIR |=  mask; /* 1 = input */
    port->PD  &= ~mask;
    port->PU  |=  mask;
    port->DIE |=  mask;
}

static inline int gpio_read(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    return (int)((port->IN >> bit) & 1U);
}

/*
 * Read live BR23 CPU/HSB frequency in MHz from JL_CLOCK (matches clock_hw.h).
 * Handles RC (16M), BTOSC (24M), and PLL (192/137/320/480M / div) across both
 * uboot.boot cold boot and br23loader.bin SRAM probes (48 MHz).
 */
static inline uint32_t board_cpu_mhz(void)
{
    uint32_t con0 = JL_CLOCK->CLK_CON0;
    uint32_t main_sel = (con0 >> 6) & 7U;
    uint32_t src_mhz = 48U;

    if (main_sel == 0U) {
        src_mhz = (con0 & 2U) ? 16U : 1U;
    } else if (main_sel == 4U) {
        src_mhz = 24U;
    } else if (main_sel == 7U) {
        static const uint16_t pll_base_mhz[4] = { 192U, 137U, 320U, 480U };
        static const uint8_t  pll_div1[4]     = { 1U, 3U, 5U, 7U };
        uint32_t con2 = JL_CLOCK->CLK_CON2;
        uint32_t base = pll_base_mhz[con2 & 3U];
        uint32_t dcode = (con2 >> 2) & 0x0FU;
        uint32_t div = (uint32_t)pll_div1[dcode & 3U] << (dcode >> 2);
        src_mhz = (div != 0U) ? (base / div) : 48U;
    }

    uint32_t hsb_div = (JL_CLOCK->SYS_DIV & 0xFFU) + 1U;
    uint32_t mhz = src_mhz / hsb_div;
    return (mhz > 0U) ? mhz : 1U;
}

/*
 * Assert or release BR23 Full-Speed USB 1.5k DP pull-up.
 * Matches official cpu.a usb_g_sie_init() on enable and cleanly detaches DP/DM on disable.
 * Lets a connected USB host (Linux dmesg / macOS) objectively confirm firmware execution
 * even before the full USB SIE protocol stack is enabled in M1.
 */
static inline void board_usb_dp_pullup(int enable)
{
    if (enable) {
        JL_USB_IO->CON0 |=  (1U << 2) | (1U << 3);   /* DP/DM DIR = IN */
        JL_USB_IO->CON0 |=  (1U << 9) | (1U << 10);  /* DPDIE=1, DMDIE=1 */
        JL_USB->CON0    &= ~(1U << 9);               /* PDCHKDP = 0 */
        JL_USB_IO->CON0 &= ~(1U << 11);              /* IO_MODE = 0 (USB PHY owns DP/DM) */
        JL_USB_IO->CON0 |=  (1U << 12);              /* SR = 1 */
        JL_USB->CON0    &= ~0x4034U;                 /* clear SIE_PND, VBUS, CID, USB_NRST */
        JL_USB->CON1     = 0U;
        JL_USB->CON0    |=  (1U << 0);               /* PHY_ON = 1 */
        JL_USB_IO->CON0 &= ~((1U << 4) | (1U << 5)); /* DPPD = 0, DMPD = 0 */
        JL_USB_IO->CON0 &= ~((1U << 6) | (1U << 7)); /* DPPU = 0, DMPU = 0 */
        JL_USB_IO->CON0 |=  (1U << 6);               /* DPPU = 1 (1.5k FS pull-up) */
        JL_USB->CON0    |=  0x3CU;                   /* USB_NRST | TM1 | CID | VBUS */
    } else {
        JL_USB->CON0    = 0U;
        JL_USB_IO->CON1 = 0U;
        JL_USB_IO->CON0 = (1U << 2) | (1U << 3);     /* DP/DM DIR = IN (floating) */
    }
}

/*
 * Pro2-HD PA7 dual-purpose LED_CTRL power rail:
 * Keeping PA7 HIGH (HD=1, PU=1, PD=0, OUT=1, DIR=0) powers the P1-P4 (PC5..PC2)
 * common-anode rail without disturbing the latched WS2812 LOGO RGB state.
 */
static inline void board_leds_power_on(void)
{
#if defined(BOARD_PRO2HD)
    uint32_t mask = 1U << PIN_RGB_LOGO_BIT;
    PIN_RGB_LOGO_PORT->HD  |=  mask;
    PIN_RGB_LOGO_PORT->PD  &= ~mask;
    PIN_RGB_LOGO_PORT->PU  |=  mask;
    PIN_RGB_LOGO_PORT->OUT |=  mask;
    PIN_RGB_LOGO_PORT->DIR &= ~mask;
#endif
}

/* ---- Board-Abstracted Indicator & Input Helpers for M0 Bringup ---- */
static inline void board_leds_init(void)
{
#if defined(BOARD_PRO2HD)
    /* Keep PA7 (WS2812 LOGO DIN + P1-P4 anode) and PA8 key-scan strobe cleanly LOW
     * BEFORE enabling PB11 3.3V peripheral rail so WS2812 never sees DIN=HIGH across POR. */
    gpio_init_output(PIN_RGB_LOGO_PORT, PIN_RGB_LOGO_BIT, 0);
    gpio_init_output(PIN_RGB_RING_PORT, PIN_RGB_RING_BIT, 0);

    /* All 7 single-color LEDs: Active-LOW push-pull (start OFF=1) */
    gpio_init_output(PIN_LED_AUX0_PORT, PIN_LED_AUX0_BIT, 1);
    gpio_init_output(PIN_LED_AUX1_PORT, PIN_LED_AUX1_BIT, 1);
    gpio_init_output(PIN_LED_P1_PORT,   PIN_LED_P1_BIT,   1);
    gpio_init_output(PIN_LED_P2_PORT,   PIN_LED_P2_BIT,   1);
    gpio_init_output(PIN_LED_P3_PORT,   PIN_LED_P3_BIT,   1);
    gpio_init_output(PIN_LED_P4_PORT,   PIN_LED_P4_BIT,   1);
    gpio_init_output(PIN_LED_EXT6_PORT, PIN_LED_EXT6_BIT, 1);

    /* Home button (PB1, Pin 9): active-LOW input with internal pull-up */
    gpio_init_input_pu(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT);

    /* Enable PB11 3.3V peripheral rail (HD+HD0 HIGH) after all control lines are safe */
    gpio_init_output_maxdrive(PIN_PWR_EN_PORT, PIN_PWR_EN_BIT, 1);
#else
    /* Red AC6951C V1.1 devboard: PA7 alternates LED1 (active-HIGH) & LED2 (active-LOW) */
    gpio_init_output(PIN_STATUS_LED_PORT, PIN_STATUS_LED_BIT, 1);
#endif
}

static inline void board_leds_show(uint8_t mask4)
{
#if defined(BOARD_PRO2HD)
    gpio_write(PIN_LED_P1_PORT, PIN_LED_P1_BIT, (mask4 & 0x01U) ? 0 : 1);
    gpio_write(PIN_LED_P2_PORT, PIN_LED_P2_BIT, (mask4 & 0x02U) ? 0 : 1);
    gpio_write(PIN_LED_P3_PORT, PIN_LED_P3_BIT, (mask4 & 0x04U) ? 0 : 1);
    gpio_write(PIN_LED_P4_PORT, PIN_LED_P4_BIT, (mask4 & 0x08U) ? 0 : 1);
    gpio_write(PIN_LED_AUX0_PORT, PIN_LED_AUX0_BIT, 1);
    gpio_write(PIN_LED_AUX1_PORT, PIN_LED_AUX1_BIT, 1);
    gpio_write(PIN_LED_EXT6_PORT, PIN_LED_EXT6_BIT, 1);
    if (mask4 != 0U) {
        board_leds_power_on();
    } else {
        gpio_init_output(PIN_RGB_LOGO_PORT, PIN_RGB_LOGO_BIT, 0);
    }
#else
    gpio_write(PIN_STATUS_LED_PORT, PIN_STATUS_LED_BIT, (mask4 & 0x01U) ? 1 : 0);
#endif
}

static inline int board_home_pressed(void)
{
#if defined(BOARD_PRO2HD)
    return gpio_read(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT) == 0;
#else
    return 0;
#endif
}

#endif /* __BOARD_CFG_H__ */
