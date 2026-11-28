/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Read-only BR23 Boot Info & Flash NVRAM reader:
 *   - Captures uboot.boot BOOT_DEVICE_INFO (include_lib/system/boot.h) BEFORE
 *     br23_irq_init() initializes the vector table at 0x0002BF00.
 *   - Reads unencrypted Flash partitions (key_mac @0x0FFF40, VM @0x0F5000..0x0FDFFF)
 *     directly via SFC XIP while reversing BR23 hardware SFCENC stream XOR
 *     (32-byte blocks keyed by chip_id ^ ((rel_off >> 2) & 0xFFFF)) in software.
 *   - Strictly read-only: never suspends SFC or writes/erases Flash.
 */
#include <stdint.h>
#include "hw_nvram.h"

extern uint16_t chip_crc16(const void *ptr, uint32_t len);

/* Matches JieLi SDK include_lib/system/boot.h BOOT_DEVICE_INFO */
typedef struct {
    uint32_t fs_info_ptr;
    uint32_t sfc_base_addr;
    uint32_t app_addr;
    uint16_t chip_id;
    uint16_t trim_value;
    uint8_t  bt_mac_addr[8];
} br23_boot_dev_info_t;

#define XIP_CPU_BASE        0x01E00000U
#define BANK_A_FLASH_BASE   0x00003020U
#define FLASH_KEY_MAC_OFF   0x000FFF40U
#define FLASH_VM_START_OFF  0x000F5000U
#define FLASH_VM_SIZE       0x00009000U

static hw_nvram_info_t g_nvram;
static uint8_t         g_captured;
static uint8_t         g_uboot_mac_raw[8];

/*
 * Read raw Flash bytes through BR23 SFC XIP and undo hardware SFCENC XOR.
 * Hardware SFCENC applies a 32-byte CRC-16 LFSR keystream per block starting at
 * reg = chip_id ^ ((rel_blk >> 2) & 0xFFFF), where rel_blk = (flash_off - sfc_base) & ~31.
 * Because XOR is its own inverse, re-applying the exact stream recovers plaintext
 * for unencrypted Flash partitions (VM & key_mac) without ever suspending SFC.
 */
static void xip_read_unenc(uint32_t cpu_base, uint32_t flash_base, uint16_t chip_key,
                           uint32_t flash_off, uint8_t *dst, uint32_t len, int undo_sfcenc)
{
    const volatile uint8_t *src =
        (const volatile uint8_t *)(uintptr_t)(cpu_base + (flash_off - flash_base));

    if (!undo_sfcenc) {
        for (uint32_t i = 0; i < len; i++) {
            dst[i] = src[i];
        }
        return;
    }

    uint32_t pos = 0U;
    while (pos < len) {
        uint32_t rel     = (flash_off - flash_base) + pos;
        uint32_t blk     = rel & ~31U;
        uint32_t in_blk  = rel & 31U;
        uint32_t chunk   = 32U - in_blk;
        if (chunk > (len - pos)) {
            chunk = len - pos;
        }

        uint16_t reg = (uint16_t)(chip_key ^ ((blk >> 2) & 0xFFFFU));
        for (uint32_t k = 0; k < in_blk; k++) {
            reg = (uint16_t)((reg << 1) ^ ((reg & 0x8000U) ? 0x1021U : 0U));
        }
        for (uint32_t k = 0; k < chunk; k++) {
            dst[pos + k] = (uint8_t)(src[pos + k] ^ (uint8_t)(reg & 0xFFU));
            reg = (uint16_t)((reg << 1) ^ ((reg & 0x8000U) ? 0x1021U : 0U));
        }
        pos += chunk;
    }
}

static uint16_t read_u16_be(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static int validate_mac8(const uint8_t buf[8], uint8_t mac_out[6], uint16_t *crc_out)
{
    uint8_t or_all = 0U;
    uint8_t and_all = 0xFFU;
    for (uint32_t i = 0; i < 6U; i++) {
        or_all |= buf[i];
        and_all &= buf[i];
    }
    if (or_all == 0U || and_all == 0xFFU) {
        return 0;
    }

    uint16_t stored_be = read_u16_be(&buf[6]);
    uint16_t stored_le = (uint16_t)buf[6] | ((uint16_t)buf[7] << 8);
    uint16_t calc      = chip_crc16(buf, 6U);
    if (stored_be != calc && stored_le != calc) {
        return 0;
    }

    for (uint32_t i = 0; i < 6U; i++) {
        mac_out[i] = buf[i];
    }
    *crc_out = calc;
    return 1;
}

static void format_mac_strings(const uint8_t mac_le[6], char mac_str[18], char usb_serial[20])
{
    static const char hex[] = "0123456789ABCDEF";
    uint32_t m = 0U;
    usb_serial[0] = 'C';
    usb_serial[1] = 'H';
    usb_serial[2] = 'I';
    usb_serial[3] = 'T';
    usb_serial[4] = 'U';
    usb_serial[5] = '-';
    uint32_t s = 6U;

    for (int i = 5; i >= 0; i--) {
        char hi = hex[(mac_le[i] >> 4) & 0x0FU];
        char lo = hex[mac_le[i] & 0x0FU];
        mac_str[m++] = hi;
        mac_str[m++] = lo;
        if (i > 0) {
            mac_str[m++] = ':';
        }
        usb_serial[s++] = hi;
        usb_serial[s++] = lo;
    }
    mac_str[m] = '\0';
    usb_serial[s] = '\0';
}

static int parse_vm37(const uint8_t *pl, int16_t off6[6])
{
    uint8_t sum = 0U;
    for (uint32_t i = 0; i < 36U; i++) {
        sum = (uint8_t)(sum + pl[i]);
    }
    if (sum != pl[36]) {
        return 0;
    }
    for (uint32_t i = 0; i < 6U; i++) {
        off6[i] = (int16_t)read_u16_be(&pl[i * 2U]);
    }
    return 1;
}

static int parse_vm38(const uint8_t *pl, hw_stick_cal_t *cal)
{
    if (pl[0] != 0x12U || pl[10] != 0xAAU) {
        return 0;
    }
    uint8_t sum = 0U;
    for (uint32_t i = 0; i < 53U; i++) {
        sum = (uint8_t)(sum + pl[i]);
    }
    if (sum != pl[53]) {
        return 0;
    }

    hw_axis_cal_t *axes[4] = { &cal->lx, &cal->ly, &cal->rx, &cal->ry };
    for (uint32_t a = 0; a < 4U; a++) {
        const uint8_t *p = &pl[12U + a * 6U];
        uint16_t v_max = read_u16_be(&p[0]);
        uint16_t v_min = read_u16_be(&p[2]);
        uint16_t v_cen = read_u16_be(&p[4]);
        if (v_max <= v_min || v_max > 4095U || v_cen <= v_min || v_cen >= v_max) {
            return 0;
        }
        axes[a]->max    = v_max;
        axes[a]->min    = v_min;
        axes[a]->center = v_cen;
    }
    return 1;
}

static int parse_vm92(const uint8_t *pl, int16_t *trim_l, int16_t *trim_r)
{
    int16_t l = (int16_t)((uint16_t)pl[0] | ((uint16_t)pl[1] << 8));
    int16_t r = (int16_t)((uint16_t)pl[2] | ((uint16_t)pl[3] << 8));
    if (l == 0 || r == 0 || l < -4096 || l > 4096 || r < -4096 || r > 4096) {
        return 0;
    }
    *trim_l = l;
    *trim_r = r;
    return 1;
}

/* Stream VM 4KB sectors through a small 256B sliding window (64B overlap) to keep RAM tiny */
static void scan_vm_region(uint32_t cpu_base, uint32_t flash_base, uint16_t chip_key)
{
    int undo_enc = -1;
    uint8_t hdr[8];

    /* Auto-detect whether XIP applies SFCENC to VM sectors (check magic 55 AA AA 55) */
    for (int mode = 1; mode >= 0 && undo_enc < 0; mode--) {
        for (uint32_t sec = 0U; sec < FLASH_VM_SIZE; sec += 0x1000U) {
            xip_read_unenc(cpu_base, flash_base, chip_key,
                           FLASH_VM_START_OFF + sec, hdr, 8U, mode);
            if (hdr[0] == 0x55U && hdr[1] == 0xAAU
                && hdr[2] == 0xAAU && hdr[3] == 0x55U) {
                undo_enc = mode;
                break;
            }
        }
    }

    if (undo_enc < 0) {
        g_nvram.vm_active = 0U;
        return;
    }
    g_nvram.vm_active = 1U;

    /* Scan active 4KB VM sectors in 256B chunks (with 64B overlap so 59B records never split) */
    uint8_t win[320];
    for (uint32_t sec = 0U; sec < FLASH_VM_SIZE; sec += 0x1000U) {
        xip_read_unenc(cpu_base, flash_base, chip_key,
                       FLASH_VM_START_OFF + sec, hdr, 8U, undo_enc);
        if (hdr[0] == 0xFFU && hdr[1] == 0xFFU && hdr[2] == 0xFFU && hdr[3] == 0xFFU) {
            continue;
        }

        for (uint32_t blk = 0U; blk < 0x1000U; blk += 256U) {
            uint32_t read_off = FLASH_VM_START_OFF + sec + blk;
            uint32_t max_rem  = (FLASH_VM_START_OFF + FLASH_VM_SIZE) - read_off;
            uint32_t read_len = (max_rem < 320U) ? max_rem : 320U;
            xip_read_unenc(cpu_base, flash_base, chip_key, read_off, win, read_len, undo_enc);

            uint32_t scan_end = (read_len < 256U) ? read_len : 256U;
            for (uint32_t i = 0U; i < scan_end && i + 5U < read_len; i++) {
                uint8_t vid = win[i + 2U];
                if (vid != 37U && vid != 38U && vid != 92U) {
                    continue;
                }
                uint16_t flen = (uint16_t)win[i + 3U] | ((uint16_t)win[i + 4U] << 8);
                uint16_t len  = (uint16_t)((flen >> 4) & 0x0FFFU);

                if (vid == 37U && len == 37U && i + 5U + 37U <= read_len) {
                    int16_t tmp_off[6];
                    if (parse_vm37(&win[i + 5U], tmp_off)) {
                        for (uint32_t k = 0; k < 6U; k++) {
                            g_nvram.imu_off[k] = tmp_off[k];
                        }
                        g_nvram.vm37_flash_off = read_off + i;
                        g_nvram.vm37_valid = 1U;
                    }
                } else if (vid == 38U && len == 54U && i + 5U + 54U <= read_len) {
                    hw_stick_cal_t tmp_cal;
                    if (parse_vm38(&win[i + 5U], &tmp_cal)) {
                        g_nvram.stick_cal = tmp_cal;
                        g_nvram.vm38_flash_off = read_off + i;
                        g_nvram.vm38_valid = 1U;
                    }
                } else if (vid == 92U && len == 8U && i + 5U + 8U <= read_len) {
                    int16_t tl = 0, tr = 0;
                    if (parse_vm92(&win[i + 5U], &tl, &tr)) {
                        g_nvram.dac_trim_l     = tl;
                        g_nvram.dac_trim_r     = tr;
                        g_nvram.vm92_flash_off = read_off + i;
                        g_nvram.vm92_valid     = 1U;
                    }
                }
            }
        }
    }
}

void hw_nvram_capture_uboot_info(uint32_t uboot_arg)
{
    g_captured = 0U;
    if (uboot_arg >= 0x00001000U && uboot_arg < 0x0002FFE0U && ((uboot_arg & 3U) == 0U)) {
        const volatile br23_boot_dev_info_t *bd =
            (const volatile br23_boot_dev_info_t *)(uintptr_t)uboot_arg;
        g_nvram.sfc_base_addr = bd->sfc_base_addr;
        g_nvram.app_cpu_addr  = bd->app_addr;
        g_nvram.chip_id       = bd->chip_id;
        g_nvram.trim_value    = bd->trim_value;
        for (uint32_t i = 0; i < 8U; i++) {
            g_uboot_mac_raw[i] = bd->bt_mac_addr[i];
        }
        if (bd->fs_info_ptr >= 0x00001000U && bd->fs_info_ptr < 0x0002FFE0U) {
            const volatile uint32_t *fs =
                (const volatile uint32_t *)(uintptr_t)bd->fs_info_ptr;
            g_nvram.flash_size = fs[2];
        }
        g_captured = 1U;
    }
}

void hw_nvram_init(void)
{
    uint32_t cpu_base   = (g_captured && g_nvram.app_cpu_addr >= 0x01000000U)
                          ? g_nvram.app_cpu_addr : XIP_CPU_BASE;
    uint32_t flash_base = (g_captured && g_nvram.sfc_base_addr < 0x00100000U)
                          ? g_nvram.sfc_base_addr : BANK_A_FLASH_BASE;
    uint16_t chip_key   = (g_captured && g_nvram.chip_id != 0U)
                          ? g_nvram.chip_id : 0xA80FU;

    g_nvram.bank_flash_base = flash_base;
    g_nvram.mac_valid       = 0U;
    g_nvram.vm_active       = 0U;
    g_nvram.vm37_valid      = 0U;
    g_nvram.vm38_valid      = 0U;
    g_nvram.vm92_valid      = 0U;
    g_nvram.dac_trim_l      = 0;
    g_nvram.dac_trim_r      = 0;
    g_nvram.mac_str[0]      = '\0';
    g_nvram.usb_serial[0]   = '\0';

    /* Read key_mac via XIP with SFCENC undo */
    uint8_t xip_mac[8];
    xip_read_unenc(cpu_base, flash_base, chip_key,
                   FLASH_KEY_MAC_OFF, xip_mac, 8U, 1);

    if (g_captured && validate_mac8(g_uboot_mac_raw, g_nvram.mac_le, &g_nvram.mac_crc)) {
        g_nvram.mac_valid = 1U;
    } else if (validate_mac8(xip_mac, g_nvram.mac_le, &g_nvram.mac_crc)) {
        g_nvram.mac_valid = 1U;
    }

    if (g_nvram.mac_valid) {
        format_mac_strings(g_nvram.mac_le, g_nvram.mac_str, g_nvram.usb_serial);
    }

    scan_vm_region(cpu_base, flash_base, chip_key);
}

void hw_nvram_get_info(hw_nvram_info_t *out)
{
    if (out != 0) {
        *out = g_nvram;
    }
}
