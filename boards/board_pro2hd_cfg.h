/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (HW 0113A0, AC6951C / BR23 / LQFP48 7x7mm) BSP Pin Map.
 */
#ifndef __BOARD_PRO2HD_CFG_H__
#define __BOARD_PRO2HD_CFG_H__

#define BOARD_NAME          "PRO2HD-0113A0"

/* ---- Heartbeat / Status LED (Player 1 LED on PC5, Active-LOW) ---- */
#define PIN_STATUS_LED_PORT JL_PORTC
#define PIN_STATUS_LED_BIT  5

/* ---- Player & Aux Single-Color LEDs (Active-LOW: OUT=0 turns LED ON) ---- */
#define PIN_LED_AUX0_PORT   JL_PORTC
#define PIN_LED_AUX0_BIT    0   /* PC0 (LED[0]) */
#define PIN_LED_AUX1_PORT   JL_PORTC
#define PIN_LED_AUX1_BIT    1   /* PC1 (LED[1]) */
#define PIN_LED_P1_PORT     JL_PORTC
#define PIN_LED_P1_BIT      5   /* PC5 (LED[2]) */
#define PIN_LED_P2_PORT     JL_PORTC
#define PIN_LED_P2_BIT      4   /* PC4 (LED[3]) */
#define PIN_LED_P3_PORT     JL_PORTC
#define PIN_LED_P3_BIT      3   /* PC3 (LED[4], shared with 3-pos switch detect) */
#define PIN_LED_P4_PORT     JL_PORTC
#define PIN_LED_P4_BIT      2   /* PC2 (LED[5]) */
#define PIN_LED_EXT6_PORT   JL_PORTA
#define PIN_LED_EXT6_BIT    12  /* PA12 (LED[6]) */

/* ---- Peripheral / Amp Power Enable (PB11 HIGH, HD+HD0) ---- */
#define PIN_PWR_EN_PORT     JL_PORTB
#define PIN_PWR_EN_BIT      11  /* PB11 (Pin 42) */

/* ---- Dual-Purpose LED_CTRL / RGB WS2812 & Key Scan Strobe ---- */
#define PIN_RGB_LOGO_PORT   JL_PORTA
#define PIN_RGB_LOGO_BIT    7   /* PA7: WS2812 LOGO RGB + P1-P4 common-anode enable (HIGH=ON) */
#define PIN_RGB_RING_PORT   JL_PORTA
#define PIN_RGB_RING_BIT    8   /* PA8: key/mode-switch scan strobe (idle LOW) + 5-LED WS2812 dock strip */

/* ---- P33 Deep-Sleep Wakeup & Power ---- */
#define PIN_BTN_HOME_PORT   JL_PORTB
#define PIN_BTN_HOME_BIT    1   /* PB1 (Pin 9, P33 FALLING wakeup & HW Reset) */
#define PIN_VBUS_DET_PORT   JL_PORTB
#define PIN_VBUS_DET_BIT    5   /* PB5 (Pin 48, P33 RISING wakeup) */
#define PIN_VBAT_ADC_PORT   JL_PORTB
#define PIN_VBAT_ADC_BIT    4   /* PB4 (VBAT ADC divider) */

/* ---- Shoulder / Trigger / Mode Switch ---- */
#define PIN_BTN_ZL_PORT     JL_PORTA
#define PIN_BTN_ZL_BIT      10  /* PA10 */
#define PIN_BTN_ZR_PORT     JL_PORTB
#define PIN_BTN_ZR_BIT      3   /* PB3 */
#define PIN_MODE_SW1_PORT   JL_PORTA
#define PIN_MODE_SW1_BIT    3   /* PA3 */

/* ---- External 12-bit Stick ADC (13-byte serial frame) ---- */
#define PIN_STICK_CS_PORT   JL_PORTB
#define PIN_STICK_CS_BIT    8   /* PB8 */
#define PIN_STICK_CLK_PORT  JL_PORTA
#define PIN_STICK_CLK_BIT   6   /* PA6 */
#define PIN_STICK_DAT_PORT  JL_PORTA
#define PIN_STICK_DAT_BIT   5   /* PA5 */

/* ---- Shared IMU (I2C) / NFC MFRC522 (SPI) Bus ---- */
#define PIN_IMU_NFC_A_PORT  JL_PORTB
#define PIN_IMU_NFC_A_BIT   7   /* PB7 */
#define PIN_IMU_NFC_B_PORT  JL_PORTB
#define PIN_IMU_NFC_B_BIT   9   /* PB9 */
#define PIN_NFC_SCK_PORT    JL_PORTA
#define PIN_NFC_SCK_BIT     2   /* PA2 */
#define PIN_NFC_CS_PORT     JL_PORTB
#define PIN_NFC_CS_BIT      6   /* PB6 */

/* ---- Audio DAC HD Linear Motors (DACL Pin 39, DACR Pin 40) ---- */
#define HD_MOTOR_MAX_GAIN   13107U /* Hard 80% ceiling (13107 / 16384) */

#endif /* __BOARD_PRO2HD_CFG_H__ */
