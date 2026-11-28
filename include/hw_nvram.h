/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Read-only BR23 XIP Flash reader for Pro2-HD factory calibration & identity:
 *   - key_mac @ 0x0FFF40 (6B LE BD_ADDR + 2B BE MaskROM CRC-16)
 *   - VM      @ 0x0F5000..0x0FDFFF (36 KB, read-only scan for latest ID 37 & ID 38)
 *
 * Never suspends SFC or writes/erases Flash; strictly read-only.
 */
#ifndef __HW_NVRAM_H__
#define __HW_NVRAM_H__

#include <stdint.h>
#include "hw_input.h"

typedef struct {
    uint32_t sfc_base_addr;      /* From uboot.boot BOOT_DEVICE_INFO */
    uint32_t app_cpu_addr;       /* From uboot.boot BOOT_DEVICE_INFO */
    uint32_t flash_size;
    uint16_t chip_id;
    uint16_t trim_value;

    uint32_t bank_flash_base;    /* 0x003020 (Bank A) or 0x07C020 (Bank B) */
    uint8_t  mac_valid;
    uint8_t  mac_le[6];          /* Raw 6B LE stored at 0x0FFF40 */
    uint16_t mac_crc;
    char     mac_str[18];        /* "AA:BB:CC:DD:EE:FF" */
    char     usb_serial[20];     /* "CHITU-AABBCCDDEEFF" */

    uint8_t        vm_active;
    uint32_t       vm37_flash_off;
    uint8_t        vm37_valid;
    int16_t        imu_off[6];   /* ax, ay, az, gx, gy, gz (BE in VM ID 37) */

    uint32_t       vm38_flash_off;
    uint8_t        vm38_valid;
    hw_stick_cal_t stick_cal;

    uint32_t       vm92_flash_off;
    uint8_t        vm92_valid;
    int16_t        dac_trim_l;   /* Factory Audio DAC DC offset trim (VM ID 92) */
    int16_t        dac_trim_r;
} hw_nvram_info_t;

/* Capture BOOT_DEVICE_INFO from uboot_arg BEFORE br23_irq_init() overwrites 0x2BF00! */
void hw_nvram_capture_uboot_info(uint32_t uboot_arg);

/* Parse captured key_mac & read-only scan VM ID 37/38. Strictly read-only. */
void hw_nvram_init(void);

/* Copy parsed NVRAM info */
void hw_nvram_get_info(hw_nvram_info_t *out);

#endif /* __HW_NVRAM_H__ */
