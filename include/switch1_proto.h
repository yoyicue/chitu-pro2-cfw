/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Shared Nintendo Switch 1 Pro Controller (057E:2009) Protocol + NFC/MCU Engine (M3.3).
 *
 * Used identically by both:
 *   - Wired USB HID transport (usb_switch1.c: 64B 0x30/0x21 + 6-packet 362B 0x31)
 *   - Classic Bluetooth EDR HID transport (bt_edr_switch1.c: 50B 0x30/0x21 + 363B 0x31)
 */
#ifndef __SWITCH1_PROTO_H__
#define __SWITCH1_PROTO_H__

#include <stdint.h>
#include "gp_state.h"
#include "hw_nfc.h"

#define SWITCH1_REPORT30_LEN    49U
#define SWITCH1_REPORT31_LEN    362U
#define SWITCH1_HID_DESC_LEN    330U

/* 330-byte (0x014A) Switch Pro USB HID Report Descriptor (all IN reports 64B: 0x30/0x3F/0x21/0x81/0x04 + OUT 0x01/0x10/0x11/0x05/0x80/0x82) */
extern const uint8_t g_switch1_hid_report_desc[SWITCH1_HID_DESC_LEN];

typedef enum {
    SW1_MCU_REQ_NONE        = 0U,
    SW1_MCU_REQ_STATUS_01   = 1U,
    SW1_MCU_REQ_NFC_START   = 2U,
    SW1_MCU_REQ_NFC_STOP    = 3U,
    SW1_MCU_REQ_NFC_STATUS  = 4U,
    SW1_MCU_REQ_NFC_READ    = 5U,
    SW1_MCU_REQ_NFC_WRITE   = 6U,
    SW1_MCU_REQ_SUSPEND     = 7U,
} sw1_mcu_req_t;

typedef struct {
    uint8_t          mac_le[6];       /* Switch identity MAC (LE, byte[3]=0x58) */
    uint8_t          spi_colors[13];  /* Virtual SPI 0x6050..0x605C (writable via Subcmd 0x11) */
    uint8_t          spi_stick_user[22]; /* Virtual SPI 0x8010..0x8025 User Stick cal */
    uint8_t          spi_imu_user[26];/* Virtual SPI 0x8026..0x803F User IMU cal */
    uint8_t          spi_user_cal_inited;
    volatile uint8_t colors_dirty;
    volatile uint8_t user_cal_dirty;
    uint8_t          dock_host_mac[6];/* Switch host MAC captured via Subcmd 0x01 */
    volatile uint8_t dock_host_valid;
    volatile uint8_t hci_state_req;   /* Pending Subcmd 0x06 request (0xFF = none) */
    volatile uint8_t hci_state_dirty; /* 1 = real Subcmd 0x06 received (zero-init BSS safe) */
    volatile uint8_t imu_enabled;
    volatile uint8_t rumble_enabled;
    volatile uint8_t report_mode;     /* 0x30=Standard, 0x31=NFC/MCU(362B), 0x3F=Simple */
    volatile uint8_t led_mask;        /* P1..P4 bitmask (bit0..3) */
    volatile uint8_t home_led_on;     /* Subcmd 0x38 Set HOME Light state (0=off, 1=on) */
    uint8_t          timer_cnt;
    uint8_t          has_imu_seq;
    uint8_t          is_usb;          /* 1=USB powered nibble, 0=BT battery nibble */
    uint8_t          rumble_raw[8];
    volatile uint8_t rumble_dirty;

    /* M3.3 Switch MCU & NFC/Amiibo state machine (`Subcmd 0x21/0x22`, `Out 0x11`, `In 0x31`) */
    volatile uint8_t mcu_enabled;     /* Subcmd 0x22: 0=suspended, 1=active */
    volatile uint8_t mcu_state;       /* 0x01=Standby, 0x04=NFC, 0x06=Busy */
    volatile uint8_t nfc_state;       /* 0x00=Idle, 0x01=Poll, 0x02=Read, 0x04=Done, 0x09=Tag */
    volatile uint8_t mcu_req_op;      /* sw1_mcu_req_t staged from RX cb -> app_core */
    volatile uint8_t mcu_seq;
    volatile uint8_t nfc_read_spec_valid;
    uint8_t          nfc_read_spec[9];/* 9-byte read range header from Out 0x11 (02 06) data[26..34] */
    uint8_t          nfc_read_frag;   /* 0=none, 1=send frag1, 2=send frag2 */
    uint8_t          nfc_frag_rep;    /* Repeat counter per 0x3A fragment (Stock 0.22 = 3x) */
    uint8_t          nfc_miss_cnt;    /* Consecutive poll misses before declaring tag removed */
    uint8_t          nfc_uid[HW_NFC_UID_LEN];
    uint8_t          nfc_wr_page;
    uint8_t          nfc_wr_data[4];
    uint32_t         last_nfc_poll_ms;
} switch1_proto_t;

/* CRC-8-SMBUS (`poly = 0x07`, `init = 0x00`) used by Switch Subcmd 0x21 & Input Report 0x31 */
uint8_t switch1_crc8_smbus(const uint8_t *data, uint16_t len);

/* Reset protocol runtime state (preserves configured mac_le, colors, and is_usb) */
void switch1_proto_init(switch1_proto_t *ctx, uint8_t is_usb);

/* Set Switch identity MAC from factory key_mac little-endian bytes (sets byte[3]=0x58) */
void switch1_proto_set_mac(switch1_proto_t *ctx, const uint8_t mac_le[6]);

/* Fill 49-byte 0x30 Standard Full Input Report */
void switch1_proto_build_report30(switch1_proto_t *ctx, const gp_state_t *st,
                                  uint8_t *out, uint16_t out_len);

/* Execute any pending NFC RF suspend/stop request safely on app_core (even outside 0x31 mode) */
void switch1_proto_poll_nfc_shutdown(switch1_proto_t *ctx);

/* Fill 362-byte 0x31 NFC/MCU Input Report (safe to call from app_core tick) */
void switch1_proto_build_report31(switch1_proto_t *ctx, const gp_state_t *st,
                                  uint8_t out362[SWITCH1_REPORT31_LEN], uint32_t now_ms);

/* Fill 12-byte 0x3F Simple HID Input Report */
void switch1_proto_build_report3f(const gp_state_t *st, uint8_t out12[12]);

/* Process incoming Output Report 0x01 (Subcmd), 0x10 (Rumble), or 0x11 (MCU/NFC cmd).
 * Returns 1 if a 49B 0x21 ACK reply was written to reply_out, else 0. */
int  switch1_proto_handle_output(switch1_proto_t *ctx, const gp_state_t *st,
                                 const uint8_t *data, uint16_t len,
                                 uint8_t *reply_out, uint16_t reply_len);

int  switch1_proto_consume_rumble(switch1_proto_t *ctx, uint8_t out8[8]);
int  switch1_proto_consume_hci_state(switch1_proto_t *ctx, uint8_t *state_out);
int  switch1_proto_consume_dock_mac(switch1_proto_t *ctx, uint8_t mac_out[6]);

void switch1_proto_set_colors(switch1_proto_t *ctx, const uint8_t colors13[13]);
int  switch1_proto_consume_colors(switch1_proto_t *ctx, uint8_t out13[13]);

void switch1_proto_set_user_cal(switch1_proto_t *ctx, const uint8_t stick22[22], const uint8_t imu26[26]);
int  switch1_proto_consume_user_cal(switch1_proto_t *ctx, uint8_t stick22_out[22], uint8_t imu26_out[26]);

#endif /* __SWITCH1_PROTO_H__ */
