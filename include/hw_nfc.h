/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) MFRC522 NFC (ISO14443A / NTAG215 Amiibo) Driver
 * & Shared PB7/PB9 IMU-I2C / NFC-SPI Bus Arbitrator (M3.3).
 *
 * Shared Pin Topology (Pro2-HD 0113A0):
 *   - PA2 : NFC_SCK  (shared with Capture button Phase-2 active-LOW scan)
 *   - PB6 : NFC_CS   (active-LOW, shared with Minus '-' button Phase-2 scan)
 *   - PB9 : NFC_MOSI (shared with IMU I2C SDA)
 *   - PB7 : NFC_MISO (shared with IMU I2C SCL & Plus '+' button Phase-2 scan)
 */
#ifndef __HW_NFC_H__
#define __HW_NFC_H__

#include <stdint.h>

#define HW_NFC_UID_LEN       7U
#define HW_NFC_SIG_LEN       32U
#define HW_NFC_NTAG215_PAGES 135U
#define HW_NFC_NTAG215_BYTES 540U /* 135 pages x 4 bytes */

typedef enum {
    HW_BUS_IDLE = 0,
    HW_BUS_IMU  = 1,
    HW_BUS_NFC  = 2,
} hw_bus_owner_t;

typedef struct {
    uint8_t  detected;         /* 1 = MFRC522 responded on SPI */
    uint8_t  version_reg;      /* MFRC522 VersionReg (0x37): e.g. 0x91/0x92/0x88/0x18 */
    uint8_t  rf_active;        /* 1 = 13.56 MHz RF antenna active */
    uint8_t  sim_enabled;      /* 1 = Virtual NTAG215 test tag active */
    uint8_t  tag_present;      /* 1 = ISO14443A 7B UID tag currently in field */
    uint8_t  last_tmod;        /* Last TModeReg (0x2A) readback during probe */
    uint8_t  last_cmd_rb;      /* CommandReg (0x01) readback after RF wake */
    uint8_t  last_txc_rb;      /* TxControlReg (0x14) readback after RF init */
    uint8_t  last_stage;       /* 0=idle 1=WUPA 2=CL1A 3=CL1S 4=CL2A 5=CL2S 6=OK */
    uint8_t  last_irq;         /* Last ComIrqReg (0x04) in transceive */
    uint8_t  last_err;         /* Last ErrorReg (0x06) in transceive */
    uint8_t  last_fifo;        /* Last FIFOLevelReg (0x0A) in transceive */
    uint8_t  last_auth_ok;     /* 1 = NTAG215 PWD_AUTH returned 2B PACK */
    uint8_t  last_sig_len;     /* Bytes returned by READ_SIG (0x3C 0x00) */
    uint8_t  last_atqa[2];     /* Last ATQA bytes received */
    uint8_t  last_uid[HW_NFC_UID_LEN];
    uint32_t detect_ms;        /* Boot uptime (ms) when MFRC522 first responded */
    uint32_t probe_cnt;        /* Total SPI probe attempts */
    uint32_t poll_cnt;
    uint32_t tag_hit_cnt;
    uint32_t read540_ok_cnt;
    uint32_t write_ok_cnt;
    uint32_t spi_err_cnt;
} hw_nfc_info_t;

/* Shared PB7/PB9 bus mutex called by both hw_imu.c and hw_nfc.c */
int            hw_shared_bus_acquire(hw_bus_owner_t requester);
void           hw_shared_bus_release(hw_bus_owner_t requester);
hw_bus_owner_t hw_shared_bus_owner(void);

/* MFRC522 lifecycle, non-blocking cold-boot auto-probe & power management */
int  hw_nfc_init(void);
void hw_nfc_tick(uint32_t now_ms);
void hw_nfc_power_down(void);

/* Poll field once (~3 ms) for an ISO14443A Type-2 / NTAG215 tag; returns 1 + 7B UID if present */
int  hw_nfc_poll_uid(uint8_t uid_out[HW_NFC_UID_LEN]);

/* Read full 540-byte NTAG215 image (135 pages) + 32B ECC originality signature + 7B UID */
int  hw_nfc_read_ntag215(uint8_t uid_out[HW_NFC_UID_LEN],
                         uint8_t sig_out[HW_NFC_SIG_LEN],
                         uint8_t data_out[HW_NFC_NTAG215_BYTES]);

/* Write one 4-byte NTAG215 user page (pages 4..129 permitted; lock/CFG pages blocked for safety) */
int  hw_nfc_write_ntag215_page(const uint8_t uid[HW_NFC_UID_LEN],
                               uint8_t page, const uint8_t data4[4]);

/* Virtual NTAG215 Amiibo tag slot for deterministic host/bench verification */
void hw_nfc_set_virtual_tag(int enable, const uint8_t *uid7_opt, const uint8_t *data540_opt);

/* Read single MFRC522 register for CDC diagnostics (returns 0 if not detected) */
uint8_t hw_nfc_read_reg(uint8_t reg);

/* Poll field continuously keeping RF active; returns 1 + 7B UID as soon as a tag responds */
int  hw_nfc_poll_uid_keep_rf(uint8_t uid_out[HW_NFC_UID_LEN]);

void hw_nfc_get_info(hw_nfc_info_t *out);

#endif /* __HW_NFC_H__ */
