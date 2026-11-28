/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * C runtime initialization (.ram_code, .data, .bss, .bss1), early Home-key
 * UBOOT rescue hatch, and boot_info capture.
 *
 * Copies .ram_code (linked at 25-bit PC alias 0x02000000) to physical SRAM 0x00000000,
 * copies .data to _data_vma, zeroes .bss/.bss1, checks PB1 (Home) for immediate
 * pre-RTOS UBOOT entry, captures uboot BOOT_DEVICE_INFO, and jumps to main().
 */
#include <stddef.h>
#include <stdint.h>
#include "board_cfg.h"
#include "br23_irq.h"
#include "hw_nvram.h"

extern uint32_t _ram_code_lma[];
extern uint32_t _ram_code_size[];
extern uint32_t _data_lma[];
extern uint32_t _data_vma[];
extern uint32_t _data_end[];
extern uint32_t _bss_start[];
extern uint32_t _bss_end[];
extern uint32_t _bss1_start[];
extern uint32_t _bss1_end[];

extern void boot_info_init(void *arg);
extern int  main(void);

volatile uint32_t g_uboot_arg;

#if defined(BOARD_PRO2HD)
static void early_uboot_rescue_check(void)
{
    /* NEVER hijack battery/wireless Home-button wakeups into UBOOT!
     * Only allow pre-RTOS escape when USB VBUS (PB5) is HIGH AND ZL + ZR + Home
     * are all held simultaneously during Reset/plug-in. */
    uint32_t vbus_m = 1U << PIN_VBUS_DET_BIT;
    PIN_VBUS_DET_PORT->DIE |=  vbus_m;
    PIN_VBUS_DET_PORT->DIR |=  vbus_m;
    PIN_VBUS_DET_PORT->PU  &= ~vbus_m;
    PIN_VBUS_DET_PORT->PD  &= ~vbus_m;
    for (volatile uint32_t d = 0U; d < 200U; d++) {
        __asm__ volatile("nop");
    }
    if ((PIN_VBUS_DET_PORT->IN & vbus_m) == 0U) {
        return;
    }

    /* Power external pull-ups (PB11 HIGH) briefly so PB3 (ZR) reads accurately */
    gpio_init_output_maxdrive(PIN_PWR_EN_PORT, PIN_PWR_EN_BIT, 1);
    gpio_init_input_pu(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT);
    gpio_init_input_pu(PIN_BTN_ZL_PORT,   PIN_BTN_ZL_BIT);
    gpio_init_input_pu(PIN_BTN_ZR_PORT,   PIN_BTN_ZR_BIT);
    for (volatile uint32_t d = 0U; d < 4000U; d++) {
        __asm__ volatile("nop");
    }

    uint32_t held_cnt = 0U;
    for (uint32_t i = 0U; i < 64U; i++) {
        for (volatile uint32_t d = 0U; d < 200U; d++) {
            __asm__ volatile("nop");
        }
        if ((PIN_VBUS_DET_PORT->IN & vbus_m) != 0U
            && gpio_read(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT) == 0
            && gpio_read(PIN_BTN_ZL_PORT,   PIN_BTN_ZL_BIT)   == 0
            && gpio_read(PIN_BTN_ZR_PORT,   PIN_BTN_ZR_BIT)   == 0) {
            held_cnt++;
        }
    }
    if (held_cnt >= 56U) {
        /* Immediate pre-RTOS escape to BR23UBOOT1.00 (4c4a:2342) */
        br23_reboot_to_uboot();
    }
}
#endif

void cfw_crt_entry(uint32_t boot_arg)
{
    /* 1. Copy SRAM-resident executable code (.ram_code) to physical 0x00000000 */
    volatile uint32_t *rc_dst = (volatile uint32_t *)0x00000000U;
    const uint32_t *rc_src    = _ram_code_lma;
    uint32_t rc_words         = ((uint32_t)(uintptr_t)_ram_code_size) >> 2;
    for (uint32_t i = 0U; i < rc_words; i++) {
        rc_dst[i] = rc_src[i];
    }

    /* 2. Copy initialized .data right after .ram_code */
    volatile uint32_t *dst = _data_vma;
    const uint32_t *src    = _data_lma;
    while (dst < _data_end) {
        *dst++ = *src++;
    }

    /* 3. Zero .bss (ram0) and .bss1 (ram1) */
    volatile uint32_t *bss = _bss_start;
    while (bss < _bss_end) {
        *bss++ = 0U;
    }
    volatile uint32_t *bss1 = _bss1_start;
    while (bss1 < _bss1_end) {
        *bss1++ = 0U;
    }

#if defined(BOARD_PRO2HD)
    /* 3b. Pre-RTOS rescue hatch: VBUS=1 + hold ZL + ZR + Home during Reset -> UBOOT */
    early_uboot_rescue_check();
#endif

    /* 4. Capture uboot BOOT_DEVICE_INFO for both JieLi SDK and CFW hw_nvram */
    g_uboot_arg = boot_arg;
    if (boot_arg != 0U) {
        boot_info_init((void *)(uintptr_t)boot_arg);
    }
    hw_nvram_capture_uboot_info(boot_arg);

    /* 5. Enter JieLi RTOS main() -> setup_arch() -> app_core -> cfw_main() */
    (void)main();

    for (;;) {
        __asm__ volatile("nop");
    }
}
