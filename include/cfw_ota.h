/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Safe Dual-Bank Firmware Upgrade Engine for chitu-pro2-cfw (M3.4).
 *
 * SACRED HARDWARE RED LINES (enforced by hard runtime guards):
 *   1. NEVER erase or write Bank B (`0x07C000..0x0D7FFF` — factory Stock 0.22 golden backup).
 *   2. NEVER erase or write UBOOT (`0x000000..0x002FFF`), Bond/Cfg (`0x0F0000..0x0F3FFF`),
 *      Stock VM (`0x0F5000..0x0FDFFF`), BTIF (`0x0FE000`), or `key_mac` (`0x0FF000`).
 *   3. ONLY Bank A (`0x003000..0x07BFFF`) is ever writable, AND ONLY when the CPU is NOT
 *      currently XIP-executing from Bank A (`bank_flash_base != 0x003020`).
 *   4. Preflights the first 192B (`0xC0`) of incoming `.enc.bin` (`0xA80F` descramble +
 *      `app_area_head` CRC-16 check) BEFORE erasing a single sector of Bank A.
 *   5. Leaves `0x003000..0x00301F` `0xFF` (unbootable) during streaming, writing the
 *      `0xFE7F` `0xFFFF`-scrambled Dual-Bank selector header LAST only after full Flash
 *      readback CRC-16 verification passes.
 */
#ifndef __CFW_OTA_H__
#define __CFW_OTA_H__

#include <stdint.h>

#define CFW_OTA_BANK_A_HDR_ADDR  0x003000U
#define CFW_OTA_BANK_A_ENC_ADDR  0x003020U
#define CFW_OTA_BANK_A_END_ADDR  0x07C000U
#define CFW_OTA_BANK_A_MAX_BYTES (CFW_OTA_BANK_A_END_ADDR - CFW_OTA_BANK_A_HDR_ADDR) /* 0x79000 */
#define CFW_OTA_BANK_B_HDR_ADDR  0x07C000U
#define CFW_OTA_BLOCK_SIZE       400U

typedef enum {
    CFW_OTA_OK                         = 0x00U,
    CFW_OTA_ERR_INVALID_STATE          = 0x01U,
    CFW_OTA_ERR_INVALID_SIZE           = 0x02U,
    CFW_OTA_ERR_ACTIVE_BANK_PROTECTED  = 0x03U, /* Running in Bank A; Bank B write forbidden */
    CFW_OTA_ERR_BAD_HEADER             = 0x04U,
    CFW_OTA_ERR_FLASH_IO               = 0x05U,
    CFW_OTA_ERR_CRC_MISMATCH           = 0x06U,
} cfw_ota_status_t;

typedef enum {
    CFW_OTA_STATE_IDLE = 0U,
    CFW_OTA_STATE_RECEIVING,
    CFW_OTA_STATE_VERIFIED,
    CFW_OTA_STATE_ERROR,
} cfw_ota_state_t;

typedef struct {
    uint8_t  state;            /* cfw_ota_state_t */
    uint8_t  last_err;         /* cfw_ota_status_t */
    uint8_t  bank_a_writable;  /* 1 if sfc_base != 0x003020, 0 if XIP-running in Bank A */
    uint8_t  uboot_req;        /* 1 = deferred 0x53/10 jump to BR23UBOOT1.00 armed */
    uint8_t  reboot_req;       /* 1 = deferred post-OTA reboot armed */
    uint16_t expected_crc16;
    uint16_t committed_seq;
    uint32_t active_bank_base; /* 0x003020 (Bank A) or 0x07C020 (Bank B) */
    uint32_t total_bytes;
    uint32_t written_bytes;
} cfw_ota_info_t;

/* Pure helpers exposed for deterministic verification & host unit tests */
void cfw_ota_enc_scramble(uint8_t *buf, uint32_t len, uint32_t file_offset, uint16_t key);
void cfw_ota_xor32_ffff(uint8_t block32[32]);
void cfw_ota_build_bank_header(uint16_t enc_crc16, uint32_t enc_len,
                               uint16_t seq, uint8_t out_hdr32[32]);
int  cfw_ota_addr_is_permitted(uint32_t flash_addr, uint32_t len, uint32_t active_bank_base);
int  cfw_ota_validate_enc_header192(const uint8_t enc192[192], uint32_t expected_total_len);

/* Initialize OTA subsystem with active XIP bank base (from hw_nvram_info_t.bank_flash_base) */
void cfw_ota_init(uint32_t active_bank_base);

/* Pipe A (`FF11`/`FF12`) & Pipe B (`0x53/11`) state machine */
uint8_t cfw_ota_begin(uint32_t total_len, uint16_t expected_crc16);
uint8_t cfw_ota_write_chunk(const uint8_t *data, uint16_t len,
                            uint8_t *notify_block_ack_out, uint32_t *offset_out);
uint8_t cfw_ota_finalize(void);
void    cfw_ota_abort(void);

/* Deferred reboot / UBOOT handoff (`0x53 0x10 0x01 0x01` or post-`0x53` verify) */
void cfw_ota_request_uboot(uint32_t now_ms);
void cfw_ota_request_reboot(uint32_t now_ms);
int  cfw_ota_poll_pending_reset(uint32_t now_ms, int *to_uboot_out);

void cfw_ota_get_info(cfw_ota_info_t *out);

#endif /* __CFW_OTA_H__ */
