/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * BR23 (AC6951C / pi32v2) IRQ bridge to JieLi SDK HWI + 1ms Timer0 + reset.
 *
 * Bridges M1/M2.1 drivers (USB, IMU, Input, Haptics) seamlessly onto JieLi SDK's
 * request_irq / unrequest_irq / local_irq_disable / local_irq_enable while keeping
 * dedicated 1ms Timer0 (IRQ 4) separate from FreeRTOS tick timer (IRQ 3).
 */
#include <stdint.h>
#include "asm/br23.h"
#include "asm/csfr.h"
#include "br23_irq.h"

/* MaskROM & SDK P33 / HWI hooks */
extern void    nvram_set_boot_state(uint32_t mode);
extern uint8_t p33_rx_1byte(uint16_t addr);
extern void    p33_tx_1byte(uint16_t addr, uint8_t data);
extern void    request_irq(uint8_t index, uint8_t priority, void (*handler)(void), uint8_t cpu_id);
extern void    unrequest_irq(uint8_t index);

static volatile uint32_t g_irq_global_ready;
static volatile uint32_t g_uptime_ms;
static volatile uint32_t g_timer0_irqs;
static volatile uint32_t g_timer0_ready;
static volatile uint32_t g_last_reti;
static uint32_t          g_cached_cpu_mhz = 96U;
static uint32_t          g_ticks_per_us   = 8U;

BR23_ISR static void timer0_isr(void)
{
    uint32_t pc;
    __asm__ volatile("%0 = reti" : "=r"(pc));
    g_last_reti = pc;
    JL_TIMER0->CON |= (1U << 14); /* clear Timer0 pending flag */
    g_uptime_ms++;
    g_timer0_irqs++;
}

void br23_irq_init(void)
{
    /* RTOS setup_arch() + tick_timer_init() already own 0x2BF00 vector table. */
    g_irq_global_ready = 1U;
}

void br23_irq_register(uint8_t idx, uint8_t priority, void (*handler)(void))
{
    if (idx >= 64U || handler == 0) {
        return;
    }
    request_irq(idx, priority, handler, 0U);
}

void br23_irq_disable_idx(uint8_t idx)
{
    if (idx >= 64U) {
        return;
    }
    unrequest_irq(idx);
}

void br23_irq_enable_global(void)
{
    /*
     * Ensure both icfg[9:8] (0x300) are set on BR23 q32DSP before hardware
     * IRQs fire (verified on AC6951C Unit 1 Probe 8b).
     */
    uint32_t v;
    q32DSP(0)->IPMASK = 0U;
    g_irq_global_ready = 1U;
    __asm__ volatile(
        "%0 = icfg\n\t"
        "%0 |= 0x300\n\t"
        "icfg = %0\n\t"
        "csync\n\t"
        "sti"
        : "=&r"(v)
        :
        : "memory"
    );
}

uint32_t br23_lsb_hz(uint32_t cpu_mhz)
{
    if (cpu_mhz == 0U) {
        cpu_mhz = 96U;
    }
    g_cached_cpu_mhz = cpu_mhz;
    uint32_t lsb_div = ((JL_CLOCK->SYS_DIV >> 8) & 7U) + 1U;
    return (cpu_mhz * 1000000U) / lsb_div;
}

void br23_timer0_init_1ms(uint32_t lsb_hz)
{
    /*
     * BR23 JL_TIMER0->CON:
     *   bits[1:0] = 01 : timer mode
     *   bits[3:2] = 00 : LSB clock source
     *   bits[7:4] = 01 : prescaler /4
     *   bit[14]   = 1  : clear pending flag
     */
    uint32_t prd = lsb_hz / 4000U;
    if (prd < 10U) {
        prd = 12000U;
    }

    g_ticks_per_us = (lsb_hz >= 4000000U) ? (lsb_hz / 4000000U) : 8U;
    JL_TIMER0->CON = (1U << 14);
    JL_TIMER0->CNT = 0U;
    JL_TIMER0->PRD = prd;
    g_uptime_ms = 0U;
    g_timer0_irqs = 0U;

    br23_irq_register(BR23_IRQ_TIME0, 1U, timer0_isr);
    JL_TIMER0->CON = (1U << 14) | (1U << 4) | (1U << 0);
    g_timer0_ready = 1U;
}

uint32_t br23_timer0_cnt(void)
{
    return JL_TIMER0->CNT;
}

uint32_t br23_timer0_span_us(uint32_t cnt_start, uint32_t cnt_end)
{
    uint32_t prd = JL_TIMER0->PRD;
    if (!g_timer0_ready || prd == 0U || g_ticks_per_us == 0U) {
        return 0U;
    }
    uint32_t ticks = (cnt_end >= cnt_start)
                   ? (cnt_end - cnt_start)
                   : (prd - cnt_start + cnt_end);
    return ticks / g_ticks_per_us;
}

static __attribute__((noinline)) void raw_busy_loops(volatile uint32_t loops);

void br23_delay_us(uint32_t us)
{
    if (us == 0U) {
        return;
    }
    uint32_t prd = JL_TIMER0->PRD;
    if (g_timer0_ready != 0U && prd > 0U && g_ticks_per_us > 0U) {
        uint32_t need = us * g_ticks_per_us;
        uint32_t acc  = 0U;
        uint32_t prev = JL_TIMER0->CNT;
        while (acc < need) {
            uint32_t cur = JL_TIMER0->CNT;
            uint32_t dt  = (cur >= prev) ? (cur - prev) : (prd - prev + cur);
            prev = cur;
            acc += dt;
        }
    } else {
        raw_busy_loops((us * g_cached_cpu_mhz) / 7U + 1U);
    }
}

uint32_t br23_millis(void)
{
    return g_uptime_ms;
}

uint32_t br23_timer0_irq_count(void)
{
    return g_timer0_irqs;
}

uint32_t br23_last_reti(void)
{
    return g_last_reti;
}

static __attribute__((noinline)) void raw_busy_loops(volatile uint32_t loops)
{
    while (loops--) {
        __asm__ volatile("nop");
    }
}

void br23_delay_ms(uint32_t ms)
{
    if (ms == 0U) {
        return;
    }
    if (g_irq_global_ready != 0U && g_timer0_ready != 0U && g_timer0_irqs != 0U) {
        uint32_t start = g_uptime_ms;
        while ((uint32_t)(g_uptime_ms - start) < ms) {
            __asm__ volatile("nop");
        }
    } else if (g_timer0_ready != 0U) {
        /* Exact hardware Timer0 CNT poll before first 1ms ISR tick fires */
        while (ms--) {
            br23_delay_us(1000U);
        }
    } else {
        raw_busy_loops(ms * g_cached_cpu_mhz * 125U);
    }
}

void br23_reboot(void)
{
    local_irq_disable();
    JL_USB->CON0 = 0U;
    JL_USB_IO->CON1 = 0U;
    JL_USB_IO->CON0 = (1U << 2) | (1U << 3);
    raw_busy_loops(100000U);
    uint8_t pr = p33_rx_1byte(0x00A0U);
    p33_tx_1byte(0x00A0U, (uint8_t)(pr | 0x10U));
    for (;;) {
        __asm__ volatile("nop");
    }
}

void br23_reboot_to_uboot(void)
{
    local_irq_disable();
    JL_USB->CON0 = 0U;
    JL_USB_IO->CON1 = 0U;
    JL_USB_IO->CON0 = (1U << 2) | (1U << 3);
    raw_busy_loops(200000U);
    nvram_set_boot_state(2U);
    uint8_t pr = p33_rx_1byte(0x00A0U);
    p33_tx_1byte(0x00A0U, (uint8_t)(pr | 0x10U));
    for (;;) {
        __asm__ volatile("nop");
    }
}
