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
    volatile uint32_t CLK_CON2;
    volatile uint32_t SYS_DIV;
} JL_CLOCK_TypeDef;

typedef struct {
    volatile uint32_t CON0;
    volatile uint32_t CON1;
} JL_USB_TypeDef;

extern JL_PORT_FLASH_TypeDef g_mock_porta, g_mock_portb, g_mock_portc, g_mock_portd;
extern JL_CLOCK_TypeDef      g_mock_clock;
extern JL_USB_TypeDef        g_mock_usb, g_mock_usb_io;

#define JL_PORTA  (&g_mock_porta)
#define JL_PORTB  (&g_mock_portb)
#define JL_PORTC  (&g_mock_portc)
#define JL_PORTD  (&g_mock_portd)
#define JL_CLOCK  (&g_mock_clock)
#define JL_USB    (&g_mock_usb)
#define JL_USB_IO (&g_mock_usb_io)

#endif /* __MOCK_ASM_BR23_H__ */
