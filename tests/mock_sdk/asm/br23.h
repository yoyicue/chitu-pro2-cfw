/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Host unit-test RAM mock for BR23 MMIO registers (used only by `make test`).
 */
#ifndef __MOCK_ASM_BR23_H__
#define __MOCK_ASM_BR23_H__

#include <stdint.h>

typedef struct {
    volatile uint32_t OUT;
    volatile uint32_t IN;
    volatile uint32_t DIR;
    volatile uint32_t DIE;
    volatile uint32_t PU;
    volatile uint32_t PD;
    volatile uint32_t HD0;
    volatile uint32_t HD;
} JL_PORT_FLASH_TypeDef;

typedef struct {
    volatile uint32_t CLK_CON0;
    volatile uint32_t CLK_CON1;
    volatile uint32_t CLK_CON2;
    volatile uint32_t SYS_DIV;
    volatile uint32_t PLL_CON1;
} JL_CLOCK_TypeDef;

typedef struct {
    volatile uint32_t DAC_CON;
    volatile uint32_t DAC_DTV;
    volatile uint32_t DAC_VL0;
    volatile uint32_t DAC_VL1;
    volatile uint16_t DAC_HRP;
    volatile uint16_t DAC_SWP;
    volatile uint16_t DAC_SWN;
    volatile uint32_t DAC_ADR;
    volatile uint32_t DAC_LEN;
    volatile uint32_t DAC_PNS;
    volatile uint32_t DAC_COP;
    volatile uint32_t DAC_DPD;
    volatile uint32_t DAC_TM0;
    volatile uint32_t DAC_TM1;
} JL_AUDIO_TypeDef;

typedef struct {
    volatile uint32_t DAA_CON0;
    volatile uint32_t DAA_CON1;
    volatile uint32_t DAA_CON2;
    volatile uint32_t DAA_CON3;
    volatile uint32_t ADA_CON3;
} JL_ANA_TypeDef;

typedef struct {
    volatile uint32_t CON0;
    volatile uint32_t CON1;
} JL_USB_TypeDef;

extern JL_PORT_FLASH_TypeDef g_mock_porta, g_mock_portb, g_mock_portc, g_mock_portd;
extern JL_CLOCK_TypeDef      g_mock_clock;
extern JL_AUDIO_TypeDef      g_mock_audio;
extern JL_ANA_TypeDef        g_mock_ana;
extern JL_USB_TypeDef        g_mock_usb, g_mock_usb_io;

#define JL_PORTA  (&g_mock_porta)
#define JL_PORTB  (&g_mock_portb)
#define JL_PORTC  (&g_mock_portc)
#define JL_PORTD  (&g_mock_portd)
#define JL_CLOCK  (&g_mock_clock)
#define JL_AUDIO  (&g_mock_audio)
#define JL_ANA    (&g_mock_ana)
#define JL_USB    (&g_mock_usb)
#define JL_USB_IO (&g_mock_usb_io)

#endif /* __MOCK_ASM_BR23_H__ */
