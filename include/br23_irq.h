/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * BR23 (AC6951C / pi32v2) interrupt controller, 1ms Timer0 tick, and soft reset.
 */
#ifndef __BR23_IRQ_H__
#define __BR23_IRQ_H__

#include <stdint.h>

/* BR23 hardware IRQ vector numbers (verified against sdk asm/hwi.h & rom.lst) */
#define BR23_IRQ_TIME0      4U
#define BR23_IRQ_USB_SOF    8U
#define BR23_IRQ_USB_CTRL   9U

/* Hardware IRQ handler function attribute for pi32v2 (emits rti + register save) */
#define BR23_ISR __attribute__((interrupt("")))

void     br23_irq_init(void);
void     br23_irq_register(uint8_t idx, uint8_t priority, void (*handler)(void));
void     br23_irq_disable_idx(uint8_t idx);
void     br23_irq_enable_global(void);

/* Nested IRQ critical section (also satisfies official cpu.a p33/wdt hooks) */
void     local_irq_disable(void);
void     local_irq_enable(void);

/* Hardware 1ms Timer0 tick (JL_TIMER0, IRQ 4) & 0.125us hardware stopwatch */
uint32_t br23_lsb_hz(uint32_t cpu_mhz);
void     br23_timer0_init_1ms(uint32_t lsb_hz);
uint32_t br23_millis(void);
uint32_t br23_timer0_irq_count(void);
uint32_t br23_last_reti(void);
uint32_t br23_timer0_cnt(void);
uint32_t br23_timer0_span_us(uint32_t cnt_start, uint32_t cnt_end);
void     br23_delay_us(uint32_t us);
void     br23_delay_ms(uint32_t ms);

/* MaskROM soft reset & direct software jump into BR23UBOOT1.00 (4c4a:2342) */
void     br23_reboot(void);
void     br23_reboot_to_uboot(void);

#endif /* __BR23_IRQ_H__ */
