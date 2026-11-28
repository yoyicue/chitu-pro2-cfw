/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Red AC6951C V1.1 DevBoard (AC6951C8, internal 1 MiB Flash) BSP Pin Map.
 *
 * Hardware notes (from MO_AC6951C V1.1 schematic):
 *   - USB2 (Type-C) is +5V POWER ONLY (no DP/DM).
 *   - USB1 (USB-A female) & J4 (VCC/DM/DP/GND) carry Pin 23/24 USBDM/USBDP.
 *   - PA7 jumper drives LED1 (active-HIGH) & LED2 (active-LOW) in alternation.
 *   - Pin 30 (PA4/PA5) routes to the 2-pin "串口打印" UART TX debug header.
 *   - DACL/DACR (Pin 39/40) route via 10uF caps to the 3.5mm headphone jack.
 */
#ifndef __BOARD_DEVBOARD_CFG_H__
#define __BOARD_DEVBOARD_CFG_H__

#define BOARD_NAME          "AC6951C-DEV-V1.1"

/* ---- Heartbeat / Status LED (PA7 alternates onboard LED1 & LED2) ---- */
#define PIN_STATUS_LED_PORT JL_PORTA
#define PIN_STATUS_LED_BIT  7

/* ---- Single-Wire UART Debug TX Header (PA5 / Pin 30) ---- */
#define PIN_UART_TX_PORT    JL_PORTA
#define PIN_UART_TX_BIT     5

/* ---- Onboard ADKEY Ladder (8 buttons, 0R..51K) ---- */
#define PIN_ADKEY_PORT      JL_PORTA
#define PIN_ADKEY_BIT       10

/* ---- Audio DAC Output (3.5mm headphone jack for safe haptics tuning) ---- */
#define HD_MOTOR_MAX_GAIN   13107U

#endif /* __BOARD_DEVBOARD_CFG_H__ */
