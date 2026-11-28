/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Safe Dual-Bank Firmware Upgrade Engine for chitu-pro2-cfw (M3.4).
 */
#include <stdint.h>
#include <stddef.h>
#include "cfw_ota.h"

extern uint16_t chip_crc16(const void *ptr, uint32_t len);
extern int      norflash_init(const void *dev_node, void *arg);
extern int      norflash_ioctl(void *device, uint32_t cmd, uintptr_t arg);
extern int      norflash_origin_read(uint8_t *buf, uint32_t offset, uint32_t len);
extern int      norflash_write(void *device, void *buf, uint32_t len, uint32_t offset);

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

#define JL_IOCTL_ERASE_SECTOR 200U
#define OTA_SECTOR_SIZE       4096U
#define OTA_ENC_KEY           0xA80FU
#define OTA_DUAL_BANK_FLAG    0xFE7FU
#define OTA_RESET_DELAY_MS    120U

static const uint8_t g_dual_bank_tail20[20] = {
    0xA9U, 0x52U, 0x85U, 0x2BU, 0x77U, 0xCFU, 0x9EU, 0x1DU, 0x3AU, 0x74U,
    0xE8U, 0xD0U, 0xA0U, 0x01U, 0xE2U, 0x55U, 0xFFU, 0xB9U, 0x61U, 0x2DU
};

static const uint8_t g_app_head_magic[13] = {
    'a', 'p', 'p', '_', 'a', 'r', 'e', 'a', '_', 'h', 'e', 'a', 'd'
};

static cfw_ota_info_t g_ota;
static uint8_t        g_hdr_stage[192];
static uint16_t       g_hdr_stage_len;
static uint8_t        g_hdr_validated;
static uint32_t       g_erased_until;   /* Exclusive upper Flash address erased so far */
static uint32_t       g_block_accum;    /* Bytes accumulated in current 400B block */
static uint32_t       g_reset_due_ms;

static uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void wr_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

void cfw_ota_enc_scramble(uint8_t *buf, uint32_t len, uint32_t file_offset, uint16_t key)
{
    if (buf == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < len; i++) {
        uint32_t abs_off   = file_offset + i;
        uint32_t blk_start = abs_off & ~31U;
        uint32_t blk_idx   = abs_off & 31U;
        uint16_t reg       = (uint16_t)(key ^ (uint16_t)(blk_start >> 2));
        for (uint32_t s = 0U; s < blk_idx; s++) {
            reg = (uint16_t)(((reg << 1) & 0xFFFFU) ^ ((reg & 0x8000U) ? 0x1021U : 0U));
        }
        buf[i] ^= (uint8_t)(reg & 0xFFU);
    }
}

void cfw_ota_xor32_ffff(uint8_t block32[32])
{
    uint16_t reg = 0xFFFFU;
    for (uint32_t i = 0U; i < 32U; i++) {
        block32[i] ^= (uint8_t)(reg & 0xFFU);
        reg = (uint16_t)(((reg << 1) & 0xFFFFU) ^ ((reg & 0x8000U) ? 0x1021U : 0U));
    }
}

void cfw_ota_build_bank_header(uint16_t enc_crc16, uint32_t enc_len,
                               uint16_t seq, uint8_t out_hdr32[32])
{
    memset(out_hdr32, 0, 32U);
    wr_le16(&out_hdr32[2], OTA_DUAL_BANK_FLAG);
    wr_le16(&out_hdr32[4], enc_crc16);
    wr_le16(&out_hdr32[6], seq);
    wr_le32(&out_hdr32[8], enc_len);
    memcpy(&out_hdr32[12], g_dual_bank_tail20, 20U);
    uint16_t hcrc = chip_crc16(&out_hdr32[2], 30U);
    wr_le16(&out_hdr32[0], hcrc);
    cfw_ota_xor32_ffff(out_hdr32);
}

int cfw_ota_addr_is_permitted(uint32_t flash_addr, uint32_t len, uint32_t active_bank_base)
{
    /* Hard guard 1: NEVER write Bank A while CPU is XIP-executing from Bank A (0x003020) */
    if (active_bank_base == CFW_OTA_BANK_A_ENC_ADDR) {
        return 0;
    }
    if (len == 0U || len > CFW_OTA_BANK_A_MAX_BYTES) {
        return 0;
    }
    /* Hard guard 2: Strictly confine every byte to Bank A [0x003000, 0x07C000) */
    if (flash_addr < CFW_OTA_BANK_A_HDR_ADDR) {
        return 0;
    }
    if (flash_addr >= CFW_OTA_BANK_A_END_ADDR) {
        return 0;
    }
    if (len > (CFW_OTA_BANK_A_END_ADDR - flash_addr)) {
        return 0;
    }
    return 1;
}

int cfw_ota_validate_enc_header192(const uint8_t enc192[192], uint32_t expected_total_len)
{
    if (enc192 == NULL || expected_total_len < 192U
        || expected_total_len > (CFW_OTA_BANK_A_MAX_BYTES - 32U)) {
        return 0;
    }
    uint8_t dec[192];
    memcpy(dec, enc192, 192U);
    cfw_ota_enc_scramble(dec, 192U, 0U, OTA_ENC_KEY);

    if (memcmp(&dec[16], g_app_head_magic, 13U) != 0) {
        return 0;
    }

    /* Validate CRC-16 of all 6 JieLi ISD directory entries (`0x00..0xBF`) */
    for (uint32_t i = 0U; i < 6U; i++) {
        const uint8_t *e = &dec[i * 32U];
        uint16_t hcrc = rd_le16(&e[0]);
        uint16_t calc = chip_crc16(&e[2], 30U);
        if (hcrc != calc) {
            return 0;
        }
    }

    uint32_t head_size = rd_le32(&dec[8]);
    if (head_size != expected_total_len) {
        return 0;
    }
    return 1;
}

static int ensure_sectors_erased(uint32_t start_addr, uint32_t end_addr)
{
    uint32_t sec = start_addr & ~(OTA_SECTOR_SIZE - 1U);
    if (sec < g_erased_until) {
        sec = g_erased_until;
    }
    while (sec < end_addr) {
        if (!cfw_ota_addr_is_permitted(sec, OTA_SECTOR_SIZE, g_ota.active_bank_base)) {
            return 0;
        }
        if (norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, (uintptr_t)sec) != 0) {
            return 0;
        }
        sec += OTA_SECTOR_SIZE;
        g_erased_until = sec;
    }
    return 1;
}

static int write_flash_guarded(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (!cfw_ota_addr_is_permitted(addr, len, g_ota.active_bank_base)) {
        return 0;
    }
    if (!ensure_sectors_erased(addr, addr + len)) {
        return 0;
    }
    uint8_t tmp[192];
    uint32_t off = 0U;
    while (off < len) {
        uint32_t n = ((len - off) > sizeof(tmp)) ? (uint32_t)sizeof(tmp) : (len - off);
        memcpy(tmp, &data[off], n);
        if (norflash_write(NULL, tmp, n, addr + off) != (int)n) {
            return 0;
        }
        off += n;
    }
    return 1;
}

static uint16_t choose_next_bank_a_seq(void)
{
    uint8_t b_hdr[32];
    memset(b_hdr, 0xFF, sizeof(b_hdr));
    (void)norflash_origin_read(b_hdr, CFW_OTA_BANK_B_HDR_ADDR, 32U);
    cfw_ota_xor32_ffff(b_hdr);
    uint16_t hcrc = rd_le16(&b_hdr[0]);
    uint16_t flag = rd_le16(&b_hdr[2]);
    uint16_t seq  = rd_le16(&b_hdr[6]);
    if (flag == OTA_DUAL_BANK_FLAG && hcrc == chip_crc16(&b_hdr[2], 30U)) {
        uint16_t next = (uint16_t)(seq + 1U);
        return (next < 3U) ? 3U : next;
    }
    return 3U;
}

void cfw_ota_init(uint32_t active_bank_base)
{
    memset(&g_ota, 0, sizeof(g_ota));
    g_ota.active_bank_base = active_bank_base;
    g_ota.bank_a_writable  = (active_bank_base != CFW_OTA_BANK_A_ENC_ADDR) ? 1U : 0U;
    g_erased_until         = CFW_OTA_BANK_A_HDR_ADDR;
}

uint8_t cfw_ota_begin(uint32_t total_len, uint16_t expected_crc16)
{
    g_hdr_stage_len = 0U;
    g_hdr_validated = 0U;
    g_block_accum   = 0U;
    g_erased_until  = CFW_OTA_BANK_A_HDR_ADDR;

    if (!g_ota.bank_a_writable) {
        /* Running in Bank A: refuse direct Flash overwrite so Bank B Stock 0.22 stays untouched */
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_ACTIVE_BANK_PROTECTED;
        return (uint8_t)CFW_OTA_ERR_ACTIVE_BANK_PROTECTED;
    }

    if (total_len < 192U || total_len > (CFW_OTA_BANK_A_MAX_BYTES - 32U)) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_INVALID_SIZE;
        return (uint8_t)CFW_OTA_ERR_INVALID_SIZE;
    }

    if (norflash_init(NULL, NULL) != 0) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_FLASH_IO;
        return (uint8_t)CFW_OTA_ERR_FLASH_IO;
    }

    g_ota.state          = (uint8_t)CFW_OTA_STATE_RECEIVING;
    g_ota.last_err       = (uint8_t)CFW_OTA_OK;
    g_ota.expected_crc16 = expected_crc16;
    g_ota.total_bytes    = total_len;
    g_ota.written_bytes  = 0U;
    return (uint8_t)CFW_OTA_OK;
}

uint8_t cfw_ota_write_chunk(const uint8_t *data, uint16_t len,
                            uint8_t *notify_block_ack_out, uint32_t *offset_out)
{
    if (notify_block_ack_out != NULL) *notify_block_ack_out = 0U;
    if (offset_out != NULL)           *offset_out           = g_ota.written_bytes;

    if (g_ota.state != (uint8_t)CFW_OTA_STATE_RECEIVING || data == NULL || len == 0U) {
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_INVALID_STATE;
        return (uint8_t)CFW_OTA_ERR_INVALID_STATE;
    }
    if (g_ota.written_bytes + len > g_ota.total_bytes) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_INVALID_SIZE;
        return (uint8_t)CFW_OTA_ERR_INVALID_SIZE;
    }

    uint16_t consumed = 0U;

    /* Stage & preflight first 192 bytes in RAM BEFORE touching Flash */
    if (!g_hdr_validated) {
        uint16_t need = (uint16_t)(192U - g_hdr_stage_len);
        uint16_t take = (len < need) ? len : need;
        memcpy(&g_hdr_stage[g_hdr_stage_len], data, take);
        g_hdr_stage_len = (uint16_t)(g_hdr_stage_len + take);
        consumed        = take;

        if (g_hdr_stage_len == 192U) {
            if (!cfw_ota_validate_enc_header192(g_hdr_stage, g_ota.total_bytes)) {
                g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
                g_ota.last_err = (uint8_t)CFW_OTA_ERR_BAD_HEADER;
                if (notify_block_ack_out != NULL) *notify_block_ack_out = 1U;
                return (uint8_t)CFW_OTA_ERR_BAD_HEADER;
            }
            /* Header valid! Erase first sector (leaving 0x003000..0x00301F = 0xFF) & write 192B */
            if (!write_flash_guarded(CFW_OTA_BANK_A_ENC_ADDR, g_hdr_stage, 192U)) {
                g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
                g_ota.last_err = (uint8_t)CFW_OTA_ERR_FLASH_IO;
                if (notify_block_ack_out != NULL) *notify_block_ack_out = 1U;
                return (uint8_t)CFW_OTA_ERR_FLASH_IO;
            }
            g_hdr_validated = 1U;
        }
    }

    if (g_hdr_validated && consumed < len) {
        uint32_t dst_addr = CFW_OTA_BANK_A_ENC_ADDR + g_ota.written_bytes + consumed;
        uint16_t rem      = (uint16_t)(len - consumed);
        if (!write_flash_guarded(dst_addr, &data[consumed], rem)) {
            g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
            g_ota.last_err = (uint8_t)CFW_OTA_ERR_FLASH_IO;
            if (notify_block_ack_out != NULL) *notify_block_ack_out = 1U;
            return (uint8_t)CFW_OTA_ERR_FLASH_IO;
        }
    }

    g_ota.written_bytes += len;
    g_block_accum       += len;
    if (offset_out != NULL) {
        *offset_out = g_ota.written_bytes;
    }

    if (g_block_accum >= CFW_OTA_BLOCK_SIZE || g_ota.written_bytes == g_ota.total_bytes) {
        g_block_accum = g_block_accum % CFW_OTA_BLOCK_SIZE;
        if (notify_block_ack_out != NULL) {
            *notify_block_ack_out = 1U;
        }
    }
    return (uint8_t)CFW_OTA_OK;
}

/* Incremental MaskROM-compatible CRC-16-CCITT (poly 0x1021, init 0x0000) for chunked readback */
static uint16_t crc16_update(uint16_t crc, const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= ((uint16_t)buf[i] << 8);
        for (uint8_t b = 0U; b < 8U; b++) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint8_t cfw_ota_finalize(void)
{
    if (g_ota.state != (uint8_t)CFW_OTA_STATE_RECEIVING
        || !g_hdr_validated
        || g_ota.written_bytes != g_ota.total_bytes) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_INVALID_STATE;
        return (uint8_t)CFW_OTA_ERR_INVALID_STATE;
    }

    /* Full readback CRC-16 verification across all written `.enc.bin` bytes in Bank A */
    uint8_t  rb[128];
    uint16_t calc_crc = 0x0000U;
    uint32_t off      = 0U;
    while (off < g_ota.total_bytes) {
        uint32_t n = ((g_ota.total_bytes - off) > sizeof(rb))
                   ? (uint32_t)sizeof(rb) : (g_ota.total_bytes - off);
        memset(rb, 0xFF, n);
        (void)norflash_origin_read(rb, CFW_OTA_BANK_A_ENC_ADDR + off, n);
        calc_crc = crc16_update(calc_crc, rb, n);
        off += n;
    }

    if (calc_crc != g_ota.expected_crc16) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_CRC_MISMATCH;
        return (uint8_t)CFW_OTA_ERR_CRC_MISMATCH;
    }

    /* Commit 32-byte `0xFE7F` Dual-Bank selector header at 0x003000 LAST */
    uint16_t seq = choose_next_bank_a_seq();
    uint8_t  hdr32[32];
    cfw_ota_build_bank_header(calc_crc, g_ota.total_bytes, seq, hdr32);
    if (!cfw_ota_addr_is_permitted(CFW_OTA_BANK_A_HDR_ADDR, 32U, g_ota.active_bank_base)
        || norflash_write(NULL, hdr32, 32U, CFW_OTA_BANK_A_HDR_ADDR) != 32) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_FLASH_IO;
        return (uint8_t)CFW_OTA_ERR_FLASH_IO;
    }

    uint8_t chk32[32];
    memset(chk32, 0, sizeof(chk32));
    (void)norflash_origin_read(chk32, CFW_OTA_BANK_A_HDR_ADDR, 32U);
    if (memcmp(hdr32, chk32, 32U) != 0) {
        g_ota.state    = (uint8_t)CFW_OTA_STATE_ERROR;
        g_ota.last_err = (uint8_t)CFW_OTA_ERR_FLASH_IO;
        return (uint8_t)CFW_OTA_ERR_FLASH_IO;
    }

    g_ota.committed_seq = seq;
    g_ota.state         = (uint8_t)CFW_OTA_STATE_VERIFIED;
    g_ota.last_err      = (uint8_t)CFW_OTA_OK;
    return (uint8_t)CFW_OTA_OK;
}

void cfw_ota_abort(void)
{
    g_ota.state         = (uint8_t)CFW_OTA_STATE_IDLE;
    g_ota.written_bytes = 0U;
    g_hdr_stage_len     = 0U;
    g_hdr_validated     = 0U;
    g_block_accum       = 0U;
}

void cfw_ota_request_uboot(uint32_t now_ms)
{
    g_ota.uboot_req = 1U;
    g_reset_due_ms  = now_ms + OTA_RESET_DELAY_MS;
}

void cfw_ota_request_reboot(uint32_t now_ms)
{
    g_ota.reboot_req = 1U;
    g_reset_due_ms   = now_ms + OTA_RESET_DELAY_MS;
}

int cfw_ota_poll_pending_reset(uint32_t now_ms, int *to_uboot_out)
{
    if (!g_ota.uboot_req && !g_ota.reboot_req) {
        return 0;
    }
    if ((int32_t)(now_ms - g_reset_due_ms) < 0) {
        return 0;
    }
    int to_uboot = g_ota.uboot_req ? 1 : 0;
    g_ota.uboot_req  = 0U;
    g_ota.reboot_req = 0U;
    if (to_uboot_out != NULL) {
        *to_uboot_out = to_uboot;
    }
    return 1;
}

void cfw_ota_get_info(cfw_ota_info_t *out)
{
    if (out != NULL) {
        *out = g_ota;
    }
}
