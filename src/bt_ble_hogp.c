/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Xbox Series X|S BLE HID-over-GATT (HOGP, 045E:0B13) Profile Implementation.
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "btstack/le/le_user.h"
#include "br23_irq.h"
#include "bt_ble_hogp.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);
extern void  stack_run_loop_resume(void);

/* ---- GATT Attribute Handles ---- */
#define HOGP_H_GAP_NAME           0x0003U
#define HOGP_H_GATT_SVC_CHG_CCC   0x000BU
#define HOGP_H_DIS_MFR            0x0012U
#define HOGP_H_DIS_FW_REV         0x0014U
#define HOGP_H_BAS_LVL_VAL        0x0022U
#define HOGP_H_BAS_LVL_CCC        0x0023U
#define HOGP_H_HID_REPORT_MAP     0x0034U
#define HOGP_H_HID_CTRL_PT        0x0036U
#define HOGP_H_HID_PROTO_MODE     0x0038U
#define HOGP_H_RPT1_VAL           0x003AU
#define HOGP_H_RPT1_CCC           0x003BU
#define HOGP_H_RPT2_VAL           0x003EU
#define HOGP_H_RPT2_CCC           0x003FU
#define HOGP_H_RPT3_VAL           0x0042U
#define HOGP_H_RPT4_VAL           0x0045U
#define HOGP_H_RPT4_CCC           0x0046U

/* ---- Static Identity Strings ---- */
static const uint8_t g_gap_name[]   = "Xbox Wireless Controller";
static const uint8_t g_dis_mfr[]    = "Microsoft";
static const uint8_t g_dis_fw_rev[] = "5.17.3202.0";

/*
 * 334-byte Xbox Series X|S BLE HID Report Map (045E:0B13 fw 5.x):
 *   Report 1 (Input,  16B): LX/LY (u16), RX/RY (u16), LT/RT (u10+6pad),
 *                           Hat 1..8 (4b+4pad), 15 Buttons (15b+1pad),
 *                           Consumer 0x00B2 Record/Share (1b+7pad)
 *   Report 2 (Input,   1B): Consumer 0x0223 AC Home (1b+7pad)
 *   Report 3 (Output,  8B): PID DC Enable Actuators (4b+4pad), 4x Magnitude 0..100,
 *                           Duration (10ms), Start Delay (10ms), Loop Count
 *   Report 4 (Input,   1B): Generic Device Controls Battery Strength (0x06/0x20)
 */
static const uint8_t g_xbox_hid_report_map[334] = {
    0x05U, 0x01U, 0x09U, 0x05U, 0xA1U, 0x01U, 0x85U, 0x01U,
    0x09U, 0x01U, 0xA1U, 0x00U, 0x09U, 0x30U, 0x09U, 0x31U,
    0x15U, 0x00U, 0x27U, 0xFFU, 0xFFU, 0x00U, 0x00U, 0x95U,
    0x02U, 0x75U, 0x10U, 0x81U, 0x02U, 0xC0U, 0x09U, 0x01U,
    0xA1U, 0x00U, 0x09U, 0x32U, 0x09U, 0x35U, 0x15U, 0x00U,
    0x27U, 0xFFU, 0xFFU, 0x00U, 0x00U, 0x95U, 0x02U, 0x75U,
    0x10U, 0x81U, 0x02U, 0xC0U, 0x05U, 0x02U, 0x09U, 0xC5U,
    0x15U, 0x00U, 0x26U, 0xFFU, 0x03U, 0x95U, 0x01U, 0x75U,
    0x0AU, 0x81U, 0x02U, 0x15U, 0x00U, 0x25U, 0x00U, 0x75U,
    0x06U, 0x95U, 0x01U, 0x81U, 0x03U, 0x05U, 0x02U, 0x09U,
    0xC4U, 0x15U, 0x00U, 0x26U, 0xFFU, 0x03U, 0x95U, 0x01U,
    0x75U, 0x0AU, 0x81U, 0x02U, 0x15U, 0x00U, 0x25U, 0x00U,
    0x75U, 0x06U, 0x95U, 0x01U, 0x81U, 0x03U, 0x05U, 0x01U,
    0x09U, 0x39U, 0x15U, 0x01U, 0x25U, 0x08U, 0x35U, 0x00U,
    0x46U, 0x3BU, 0x01U, 0x66U, 0x14U, 0x00U, 0x75U, 0x04U,
    0x95U, 0x01U, 0x81U, 0x42U, 0x75U, 0x04U, 0x95U, 0x01U,
    0x15U, 0x00U, 0x25U, 0x00U, 0x35U, 0x00U, 0x45U, 0x00U,
    0x65U, 0x00U, 0x81U, 0x03U, 0x05U, 0x09U, 0x19U, 0x01U,
    0x29U, 0x0FU, 0x15U, 0x00U, 0x25U, 0x01U, 0x75U, 0x01U,
    0x95U, 0x0FU, 0x81U, 0x02U, 0x15U, 0x00U, 0x25U, 0x00U,
    0x75U, 0x01U, 0x95U, 0x01U, 0x81U, 0x03U, 0x05U, 0x0CU,
    0x0AU, 0xB2U, 0x00U, 0x15U, 0x00U, 0x25U, 0x01U, 0x95U,
    0x01U, 0x75U, 0x01U, 0x81U, 0x02U, 0x15U, 0x00U, 0x25U,
    0x00U, 0x75U, 0x07U, 0x95U, 0x01U, 0x81U, 0x03U, 0x05U,
    0x0CU, 0x09U, 0x01U, 0x85U, 0x02U, 0xA1U, 0x01U, 0x05U,
    0x0CU, 0x0AU, 0x23U, 0x02U, 0x15U, 0x00U, 0x25U, 0x01U,
    0x95U, 0x01U, 0x75U, 0x01U, 0x81U, 0x02U, 0x15U, 0x00U,
    0x25U, 0x00U, 0x75U, 0x07U, 0x95U, 0x01U, 0x81U, 0x03U,
    0xC0U, 0x05U, 0x0FU, 0x09U, 0x21U, 0x85U, 0x03U, 0xA1U,
    0x02U, 0x09U, 0x97U, 0x15U, 0x00U, 0x25U, 0x01U, 0x75U,
    0x04U, 0x95U, 0x01U, 0x91U, 0x02U, 0x15U, 0x00U, 0x25U,
    0x00U, 0x75U, 0x04U, 0x95U, 0x01U, 0x91U, 0x03U, 0x09U,
    0x70U, 0x15U, 0x00U, 0x25U, 0x64U, 0x75U, 0x08U, 0x95U,
    0x04U, 0x91U, 0x02U, 0x09U, 0x50U, 0x66U, 0x01U, 0x10U,
    0x55U, 0x0EU, 0x15U, 0x00U, 0x26U, 0xFFU, 0x00U, 0x75U,
    0x08U, 0x95U, 0x01U, 0x91U, 0x02U, 0x09U, 0xA7U, 0x15U,
    0x00U, 0x26U, 0xFFU, 0x00U, 0x75U, 0x08U, 0x95U, 0x01U,
    0x91U, 0x02U, 0x65U, 0x00U, 0x55U, 0x00U, 0x09U, 0x7CU,
    0x15U, 0x00U, 0x26U, 0xFFU, 0x00U, 0x75U, 0x08U, 0x95U,
    0x01U, 0x91U, 0x02U, 0xC0U, 0x85U, 0x04U, 0x05U, 0x06U,
    0x09U, 0x20U, 0x15U, 0x00U, 0x26U, 0xFFU, 0x00U, 0x75U,
    0x08U, 0x95U, 0x01U, 0x81U, 0x02U, 0xC0U,
};

/*
 * Compiled JieLi BTstack ATT Database for Xbox Series BLE HOGP (045E:0B13).
 * Record format: [len16_le, flags16_le, handle16_le, uuid16_le, value...]
 */
static const uint8_t g_xbox_hogp_gatt_db[] = {
    /* ==== 0x1800 Generic Access Profile ==== */
    /* 0x0001 PRIMARY_SERVICE 0x1800 */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x01U, 0x00U, 0x00U, 0x28U, 0x00U, 0x18U,
    /* 0x0002 CHARACTERISTIC 0x2A00 (Device Name, READ) -> 0x0003 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x02U, 0x00U, 0x03U, 0x28U, 0x02U, 0x03U, 0x00U, 0x00U, 0x2AU,
    /* 0x0003 VALUE 0x2A00 (READ | DYNAMIC) */
    0x08U, 0x00U, 0x02U, 0x01U, 0x03U, 0x00U, 0x00U, 0x2AU,
    /* 0x0004 CHARACTERISTIC 0x2A01 (Appearance, READ) -> 0x0005 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x04U, 0x00U, 0x03U, 0x28U, 0x02U, 0x05U, 0x00U, 0x01U, 0x2AU,
    /* 0x0005 VALUE 0x2A01 = 0x03C4 (Gamepad) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x05U, 0x00U, 0x01U, 0x2AU, 0xC4U, 0x03U,
    /* 0x0006 CHARACTERISTIC 0x2A04 (PPCP, READ) -> 0x0007 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x06U, 0x00U, 0x03U, 0x28U, 0x02U, 0x07U, 0x00U, 0x04U, 0x2AU,
    /* 0x0007 VALUE 0x2A04: min=6 (7.5ms), max=12 (15ms), latency=0, timeout=400 (4s) */
    0x10U, 0x00U, 0x02U, 0x00U, 0x07U, 0x00U, 0x04U, 0x2AU,
    0x06U, 0x00U, 0x0CU, 0x00U, 0x00U, 0x00U, 0x90U, 0x01U,

    /* ==== 0x1801 Generic Attribute Profile ==== */
    /* 0x0008 PRIMARY_SERVICE 0x1801 */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x08U, 0x00U, 0x00U, 0x28U, 0x01U, 0x18U,
    /* 0x0009 CHARACTERISTIC 0x2A05 (Service Changed, INDICATE) -> 0x000A */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x09U, 0x00U, 0x03U, 0x28U, 0x20U, 0x0AU, 0x00U, 0x05U, 0x2AU,
    /* 0x000A VALUE 0x2A05 (INDICATE) */
    0x08U, 0x00U, 0x20U, 0x00U, 0x0AU, 0x00U, 0x05U, 0x2AU,
    /* 0x000B CCCD 0x2902 (READ | WRITE | DYNAMIC) */
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x0BU, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,

    /* ==== 0x180A Device Information Service ==== */
    /* 0x0010 PRIMARY_SERVICE 0x180A */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x10U, 0x00U, 0x00U, 0x28U, 0x0AU, 0x18U,
    /* 0x0011 CHARACTERISTIC 0x2A29 (Manufacturer Name, READ) -> 0x0012 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x11U, 0x00U, 0x03U, 0x28U, 0x02U, 0x12U, 0x00U, 0x29U, 0x2AU,
    /* 0x0012 VALUE 0x2A29 (READ | DYNAMIC) */
    0x08U, 0x00U, 0x02U, 0x01U, 0x12U, 0x00U, 0x29U, 0x2AU,
    /* 0x0013 CHARACTERISTIC 0x2A26 (Firmware Revision, READ) -> 0x0014 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x13U, 0x00U, 0x03U, 0x28U, 0x02U, 0x14U, 0x00U, 0x26U, 0x2AU,
    /* 0x0014 VALUE 0x2A26 (READ | DYNAMIC) */
    0x08U, 0x00U, 0x02U, 0x01U, 0x14U, 0x00U, 0x26U, 0x2AU,
    /* 0x0015 CHARACTERISTIC 0x2A50 (PnP ID, READ) -> 0x0016 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x15U, 0x00U, 0x03U, 0x28U, 0x02U, 0x16U, 0x00U, 0x50U, 0x2AU,
    /* 0x0016 VALUE 0x2A50: USB-IF (0x02), VID 0x045E, PID 0x0B13, Ver 0x0513 */
    0x0FU, 0x00U, 0x02U, 0x00U, 0x16U, 0x00U, 0x50U, 0x2AU,
    0x02U, 0x5EU, 0x04U, 0x13U, 0x0BU, 0x13U, 0x05U,

    /* ==== 0x180F Battery Service ==== */
    /* 0x0020 PRIMARY_SERVICE 0x180F */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x20U, 0x00U, 0x00U, 0x28U, 0x0FU, 0x18U,
    /* 0x0021 CHARACTERISTIC 0x2A19 (Battery Level, READ | NOTIFY) -> 0x0022 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x21U, 0x00U, 0x03U, 0x28U, 0x12U, 0x22U, 0x00U, 0x19U, 0x2AU,
    /* 0x0022 VALUE 0x2A19 (READ | NOTIFY | DYNAMIC) */
    0x08U, 0x00U, 0x12U, 0x01U, 0x22U, 0x00U, 0x19U, 0x2AU,
    /* 0x0023 CCCD 0x2902 (READ | WRITE | DYNAMIC) */
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x23U, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,

    /* ==== 0x1812 Human Interface Device Service ==== */
    /* 0x0030 PRIMARY_SERVICE 0x1812 */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x30U, 0x00U, 0x00U, 0x28U, 0x12U, 0x18U,

    /* 0x0031 CHARACTERISTIC 0x2A4A (HID Information, READ) -> 0x0032 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x31U, 0x00U, 0x03U, 0x28U, 0x02U, 0x32U, 0x00U, 0x4AU, 0x2AU,
    /* 0x0032 VALUE 0x2A4A: bcdHID=0x0111, country=0x00, flags=0x03 */
    0x0CU, 0x00U, 0x02U, 0x00U, 0x32U, 0x00U, 0x4AU, 0x2AU, 0x11U, 0x01U, 0x00U, 0x03U,

    /* 0x0033 CHARACTERISTIC 0x2A4B (Report Map, READ) -> 0x0034 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x33U, 0x00U, 0x03U, 0x28U, 0x02U, 0x34U, 0x00U, 0x4BU, 0x2AU,
    /* 0x0034 VALUE 0x2A4B (READ | DYNAMIC) */
    0x08U, 0x00U, 0x02U, 0x01U, 0x34U, 0x00U, 0x4BU, 0x2AU,

    /* 0x0035 CHARACTERISTIC 0x2A4C (HID Control Point, WRITE_WITHOUT_RESPONSE) -> 0x0036 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x35U, 0x00U, 0x03U, 0x28U, 0x04U, 0x36U, 0x00U, 0x4CU, 0x2AU,
    /* 0x0036 VALUE 0x2A4C (WRITE_WITHOUT_RESPONSE | DYNAMIC) */
    0x08U, 0x00U, 0x04U, 0x01U, 0x36U, 0x00U, 0x4CU, 0x2AU,

    /* 0x0037 CHARACTERISTIC 0x2A4E (Protocol Mode, READ | WRITE_WITHOUT_RESPONSE) -> 0x0038 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x37U, 0x00U, 0x03U, 0x28U, 0x06U, 0x38U, 0x00U, 0x4EU, 0x2AU,
    /* 0x0038 VALUE 0x2A4E (READ | WRITE_WITHOUT_RESPONSE | DYNAMIC) */
    0x08U, 0x00U, 0x06U, 0x01U, 0x38U, 0x00U, 0x4EU, 0x2AU,

    /* Report 1: Gamepad Input (16B) */
    /* 0x0039 CHARACTERISTIC 0x2A4D (READ | NOTIFY) -> 0x003A */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x39U, 0x00U, 0x03U, 0x28U, 0x12U, 0x3AU, 0x00U, 0x4DU, 0x2AU,
    /* 0x003A VALUE 0x2A4D (READ | NOTIFY | DYNAMIC) */
    0x08U, 0x00U, 0x12U, 0x01U, 0x3AU, 0x00U, 0x4DU, 0x2AU,
    /* 0x003B CCCD 0x2902 (READ | WRITE | DYNAMIC) */
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x3BU, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,
    /* 0x003C REPORT_REFERENCE 0x2908: ID=1, Type=1 (Input) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x3CU, 0x00U, 0x08U, 0x29U, 0x01U, 0x01U,

    /* Report 2: Consumer Home Input (1B) */
    /* 0x003D CHARACTERISTIC 0x2A4D (READ | NOTIFY) -> 0x003E */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x3DU, 0x00U, 0x03U, 0x28U, 0x12U, 0x3EU, 0x00U, 0x4DU, 0x2AU,
    /* 0x003E VALUE 0x2A4D (READ | NOTIFY | DYNAMIC) */
    0x08U, 0x00U, 0x12U, 0x01U, 0x3EU, 0x00U, 0x4DU, 0x2AU,
    /* 0x003F CCCD 0x2902 (READ | WRITE | DYNAMIC) */
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x3FU, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,
    /* 0x0040 REPORT_REFERENCE 0x2908: ID=2, Type=1 (Input) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x40U, 0x00U, 0x08U, 0x29U, 0x02U, 0x01U,

    /* Report 3: Rumble / Impulse Haptics Output (8B) */
    /* 0x0041 CHARACTERISTIC 0x2A4D (READ | WRITE_WITHOUT_RESPONSE | WRITE) -> 0x0042 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x41U, 0x00U, 0x03U, 0x28U, 0x0EU, 0x42U, 0x00U, 0x4DU, 0x2AU,
    /* 0x0042 VALUE 0x2A4D (READ | WRITE_WITHOUT_RESPONSE | WRITE | DYNAMIC) */
    0x08U, 0x00U, 0x0EU, 0x01U, 0x42U, 0x00U, 0x4DU, 0x2AU,
    /* 0x0043 REPORT_REFERENCE 0x2908: ID=3, Type=2 (Output) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x43U, 0x00U, 0x08U, 0x29U, 0x03U, 0x02U,

    /* Report 4: Battery Input (1B) */
    /* 0x0044 CHARACTERISTIC 0x2A4D (READ | NOTIFY) -> 0x0045 */
    0x0DU, 0x00U, 0x02U, 0x00U, 0x44U, 0x00U, 0x03U, 0x28U, 0x12U, 0x45U, 0x00U, 0x4DU, 0x2AU,
    /* 0x0045 VALUE 0x2A4D (READ | NOTIFY | DYNAMIC) */
    0x08U, 0x00U, 0x12U, 0x01U, 0x45U, 0x00U, 0x4DU, 0x2AU,
    /* 0x0046 CCCD 0x2902 (READ | WRITE | DYNAMIC) */
    0x0AU, 0x00U, 0x0AU, 0x01U, 0x46U, 0x00U, 0x02U, 0x29U, 0x00U, 0x00U,
    /* 0x0047 REPORT_REFERENCE 0x2908: ID=4, Type=1 (Input) */
    0x0AU, 0x00U, 0x02U, 0x00U, 0x47U, 0x00U, 0x08U, 0x29U, 0x04U, 0x01U,

    /* End of GATT DB */
    0x00U, 0x00U,
};

/* ---- Preferred Low-Latency BLE Connection Parameters (1.25 ms units) ---- */
static const struct conn_update_param_t g_hogp_conn_params[3] = {
    {  6U,  9U, 0U, 400U }, /* 7.5 - 11.25 ms (133 Hz on Linux/Win/Android) */
    {  6U, 12U, 0U, 400U }, /* 7.5 - 15.0 ms (Apple HID spec) */
    { 12U, 16U, 0U, 400U }, /* 15.0 - 20.0 ms fallback */
};

/* ---- Runtime State ---- */
static bt_ble_hogp_stats_t g_hogp;
static uint8_t  g_last_rpt1[16];
static uint8_t  g_last_sent_rpt1[16];
static volatile uint8_t  g_last_rpt1_valid;
static volatile uint32_t g_last_rpt1_tx_ms;
static uint8_t  g_tx_rpt1_buf[16];
static volatile uint8_t  g_tx_rpt1_pending;
static uint8_t  g_last_rpt2;
static uint8_t  g_last_sent_rpt2;
static volatile uint8_t  g_last_rpt2_valid;
static volatile uint8_t  g_tx_rpt2_val;
static volatile uint8_t  g_tx_rpt2_pending;
static uint8_t  g_last_bat_sent;
static volatile uint8_t  g_bat_dirty;
static volatile uint16_t g_conn_interval;
static volatile uint8_t  g_encrypted;
static volatile uint8_t  g_cp_idx;
static volatile uint8_t  g_cp_state; /* 0=idle/ready, 1=in_flight, 2=settled */
static volatile uint8_t  g_cp_req_pending;
static uint32_t g_conn_start_ms;
static uint32_t g_enc_start_ms;
static uint32_t g_cp_req_ms;

/* Thread-safe rumble handoff (written in btstack task, consumed in app_core) */
static volatile uint8_t  g_rumble_dirty;
static volatile uint8_t  g_rumble_l;
static volatile uint8_t  g_rumble_r;
static volatile uint8_t  g_rumble_lt;
static volatile uint8_t  g_rumble_rt;
static volatile uint32_t g_rumble_dur_ms;

/* ---- Helpers ---- */
static uint16_t att_read_blob(const uint8_t *src, uint16_t src_len,
                              uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    if (buffer == NULL) {
        return src_len;
    }
    if (offset >= src_len) {
        return 0U;
    }
    uint16_t avail = (uint16_t)(src_len - offset);
    uint16_t n = (buffer_size < avail) ? buffer_size : avail;
    memcpy(buffer, &src[offset], n);
    return n;
}

static uint8_t scale_100_to_255(uint8_t v)
{
    if (v >= 100U) {
        return 255U;
    }
    return (uint8_t)(((uint32_t)v * 255U + 50U) / 100U);
}

/* Microsoft Xbox HID Report 4 (0x06/0x20 Battery Strength) status bitfield:
 *   bits[1:0]: 0=empty, 1=low, 2=medium, 3=full
 *   bits[3:2]: 10=rechargeable Li-Ion/NiMH (0x08); bit[4]: charging (0x10); bit[7]: online (0x80) */
static uint8_t pack_xbox_rpt4_battery(uint8_t pct, uint8_t charging)
{
    uint8_t lvl = 3U;
    if (pct <= 10U)      lvl = 0U;
    else if (pct <= 35U) lvl = 1U;
    else if (pct <= 70U) lvl = 2U;
    return (uint8_t)((charging ? 0x98U : 0x88U) | lvl);
}

static void request_next_conn_params(uint32_t now_ms)
{
    uint8_t idx = g_cp_idx;
    if (g_hogp.con_handle == 0U || idx >= 3U) {
        return;
    }
    g_cp_state       = 1U;
    g_cp_req_ms      = now_ms;
    g_cp_req_pending = 1U;
    stack_run_loop_resume();
}

static void pack_xbox_ble_report1(const gp_state_t *st, uint8_t out[16])
{
    /* Sticks: u16 LE, X left=0 right=65535, HID Y up=0 down=65535 */
    uint16_t lx = (uint16_t)((int32_t)st->lx + 32768);
    uint16_t ly = (uint16_t)(32767 - (int32_t)st->ly);
    uint16_t rx = (uint16_t)((int32_t)st->rx + 32768);
    uint16_t ry = (uint16_t)(32767 - (int32_t)st->ry);

    out[0] = (uint8_t)(lx & 0xFFU);
    out[1] = (uint8_t)(lx >> 8);
    out[2] = (uint8_t)(ly & 0xFFU);
    out[3] = (uint8_t)(ly >> 8);
    out[4] = (uint8_t)(rx & 0xFFU);
    out[5] = (uint8_t)(rx >> 8);
    out[6] = (uint8_t)(ry & 0xFFU);
    out[7] = (uint8_t)(ry >> 8);

    /* 10-bit triggers (0..1023 LE) */
    uint16_t lt = (st->lt > 1023U) ? 1023U : st->lt;
    uint16_t rt = (st->rt > 1023U) ? 1023U : st->rt;
    out[8]  = (uint8_t)(lt & 0xFFU);
    out[9]  = (uint8_t)((lt >> 8) & 0x03U);
    out[10] = (uint8_t)(rt & 0xFFU);
    out[11] = (uint8_t)((rt >> 8) & 0x03U);

    /* Hat switch: 0=neutral, 1=N..8=NW */
    out[12] = (st->dpad < 8U) ? (uint8_t)(st->dpad + 1U) : 0U;

    /* 15-bit Xbox Series BLE button bitmask (matches 045E:0B13 fw 5.x) */
    uint16_t btns = 0U;
    if (st->buttons & GP_BTN_B)     btns |= (1U << 0);  /* Xbox A (South) */
    if (st->buttons & GP_BTN_A)     btns |= (1U << 1);  /* Xbox B (East)  */
    if (st->buttons & GP_BTN_Y)     btns |= (1U << 3);  /* Xbox X (West)  */
    if (st->buttons & GP_BTN_X)     btns |= (1U << 4);  /* Xbox Y (North) */
    if (st->buttons & GP_BTN_L)     btns |= (1U << 6);  /* LB */
    if (st->buttons & GP_BTN_R)     btns |= (1U << 7);  /* RB */
    if (st->buttons & GP_BTN_MINUS) btns |= (1U << 10); /* View / Select */
    if (st->buttons & GP_BTN_PLUS)  btns |= (1U << 11); /* Menu / Start */
    if (st->buttons & GP_BTN_HOME)  btns |= (1U << 12); /* Xbox Guide */
    if (st->buttons & GP_BTN_LS)    btns |= (1U << 13); /* LS */
    if (st->buttons & GP_BTN_RS)    btns |= (1U << 14); /* RS */
    out[13] = (uint8_t)(btns & 0xFFU);
    out[14] = (uint8_t)(btns >> 8);

    /* Byte 15 bit 0: Consumer Record (0x00B2) = Xbox Series Share button */
    out[15] = ((st->buttons & GP_BTN_CAPTURE) != 0U) ? 0x01U : 0x00U;
}

/* ---- Public Accessors & ATT Callbacks ---- */
const uint8_t *bt_ble_hogp_get_gatt_db(void)
{
    return g_xbox_hogp_gatt_db;
}

uint16_t bt_ble_hogp_att_read_cb(uint16_t con_handle, uint16_t att_handle,
                                 uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    g_hogp.read_cb_cnt++;

    switch (att_handle) {
    case HOGP_H_GAP_NAME:
        return att_read_blob(g_gap_name, (uint16_t)(sizeof(g_gap_name) - 1U),
                             offset, buffer, buffer_size);
    case HOGP_H_DIS_MFR:
        return att_read_blob(g_dis_mfr, (uint16_t)(sizeof(g_dis_mfr) - 1U),
                             offset, buffer, buffer_size);
    case HOGP_H_DIS_FW_REV:
        return att_read_blob(g_dis_fw_rev, (uint16_t)(sizeof(g_dis_fw_rev) - 1U),
                             offset, buffer, buffer_size);
    case HOGP_H_HID_REPORT_MAP:
        return att_read_blob(g_xbox_hid_report_map, (uint16_t)sizeof(g_xbox_hid_report_map),
                             offset, buffer, buffer_size);
    case HOGP_H_HID_PROTO_MODE: {
        uint8_t pm = g_hogp.protocol_mode;
        return att_read_blob(&pm, 1U, offset, buffer, buffer_size);
    }
    case HOGP_H_BAS_LVL_VAL: {
        uint8_t bat = g_hogp.battery_pct;
        return att_read_blob(&bat, 1U, offset, buffer, buffer_size);
    }
    case HOGP_H_RPT4_VAL: {
        uint8_t rpt4 = pack_xbox_rpt4_battery(g_hogp.battery_pct, g_hogp.charging);
        return att_read_blob(&rpt4, 1U, offset, buffer, buffer_size);
    }
    case HOGP_H_RPT1_VAL:
        return att_read_blob(g_last_rpt1, sizeof(g_last_rpt1), offset, buffer, buffer_size);
    case HOGP_H_RPT2_VAL: {
        uint8_t rpt2 = g_last_rpt2;
        return att_read_blob(&rpt2, 1U, offset, buffer, buffer_size);
    }
    case HOGP_H_RPT3_VAL:
        return att_read_blob(g_hogp.last_rumble_raw, 8U, offset, buffer, buffer_size);

    case HOGP_H_GATT_SVC_CHG_CCC:
    case HOGP_H_BAS_LVL_CCC:
    case HOGP_H_RPT1_CCC:
    case HOGP_H_RPT2_CCC:
    case HOGP_H_RPT4_CCC: {
        uint16_t ccc = att_get_ccc_config(att_handle);
        uint8_t tmp[2] = { (uint8_t)(ccc & 0xFFU), (uint8_t)(ccc >> 8) };
        return att_read_blob(tmp, 2U, offset, buffer, buffer_size);
    }
    default:
        return 0U;
    }
}

int bt_ble_hogp_att_write_cb(uint16_t con_handle, uint16_t att_handle,
                             uint16_t transaction_mode, uint16_t offset,
                             uint8_t *buffer, uint16_t buffer_size)
{
    (void)con_handle;
    (void)transaction_mode;
    (void)offset;
    g_hogp.write_cb_cnt++;

    if (buffer == NULL || buffer_size == 0U) {
        return 0;
    }

    switch (att_handle) {
    case HOGP_H_GATT_SVC_CHG_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        break;
    case HOGP_H_BAS_LVL_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_hogp.ccc_bat = buffer[0];
        if (buffer[0] & 0x01U) {
            g_bat_dirty = 1U;
        }
        break;
    case HOGP_H_RPT1_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_hogp.ccc_rpt1 = buffer[0];
        g_last_rpt1_valid = 0U;
        break;
    case HOGP_H_RPT2_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_hogp.ccc_rpt2   = buffer[0];
        g_last_rpt2_valid = 0U;
        break;
    case HOGP_H_RPT4_CCC:
        att_set_ccc_config(att_handle, buffer[0]);
        g_hogp.ccc_rpt4 = buffer[0];
        if (buffer[0] & 0x01U) {
            g_bat_dirty = 1U;
        }
        break;
    case HOGP_H_HID_CTRL_PT:
        g_hogp.suspended = (buffer[0] == 0U) ? 1U : 0U;
        break;
    case HOGP_H_HID_PROTO_MODE:
        g_hogp.protocol_mode = buffer[0];
        break;
    case HOGP_H_RPT3_VAL: {
        /* 8-byte Xbox BLE rumble output report (or 9-byte if host prepended Report ID 0x03) */
        const uint8_t *p = buffer;
        uint16_t len = buffer_size;
        if (len >= 9U && p[0] == 0x03U) {
            p++;
            len--;
        }
        uint8_t raw[8];
        memset(raw, 0, sizeof(raw));
        uint16_t copy_n = (len < 8U) ? len : 8U;
        memcpy(raw, p, copy_n);
        memcpy(g_hogp.last_rumble_raw, raw, 8U);
        g_hogp.rumble_rx_cnt++;

        uint8_t mask = raw[0] & 0x0FU;
        uint8_t lt   = (mask & 0x08U) ? scale_100_to_255(raw[1]) : 0U;
        uint8_t rt   = (mask & 0x04U) ? scale_100_to_255(raw[2]) : 0U;
        uint8_t l    = (mask & 0x02U) ? scale_100_to_255(raw[3]) : 0U;
        uint8_t r    = (mask & 0x01U) ? scale_100_to_255(raw[4]) : 0U;

        uint32_t dur_ms = (uint32_t)raw[5] * 10U;
        if (dur_ms > 0U && raw[7] > 0U) {
            uint32_t loops = (uint32_t)raw[7] + 1U;
            if (loops > 20U) loops = 20U;
            dur_ms *= loops;
        }
        if (dur_ms > 5000U) {
            dur_ms = 5000U;
        }

        local_irq_disable();
        g_rumble_l      = l;
        g_rumble_r      = r;
        g_rumble_lt     = lt;
        g_rumble_rt     = rt;
        g_rumble_dur_ms = dur_ms;
        g_rumble_dirty  = 1U;
        local_irq_enable();
        break;
    }
    default:
        break;
    }

    return 0;
}

/* ---- Lifecycle Hooks ---- */
void bt_ble_hogp_on_connect(uint16_t con_handle)
{
    g_hogp.con_handle    = con_handle;
    g_hogp.att_mtu       = 23U;
    g_hogp.conn_interval = 0U;
    g_hogp.protocol_mode = 1U;
    g_hogp.suspended     = 0U;
    g_hogp.ccc_rpt1      = 0U;
    g_hogp.ccc_rpt2      = 0U;
    g_hogp.ccc_rpt4      = 0U;
    g_hogp.ccc_bat       = 0U;
    memset(g_last_sent_rpt1, 0, sizeof(g_last_sent_rpt1));
    g_last_rpt1_valid    = 0U;
    g_last_rpt1_tx_ms    = 0U;
    g_tx_rpt1_pending    = 0U;
    g_last_rpt2          = 0U;
    g_last_sent_rpt2     = 0U;
    g_last_rpt2_valid    = 0U;
    g_tx_rpt2_val        = 0U;
    g_tx_rpt2_pending    = 0U;
    g_conn_interval      = 0U;
    g_encrypted          = 0U;
    g_cp_idx             = 0U;
    g_cp_state           = 0U;
    g_cp_req_pending     = 0U;
    g_conn_start_ms      = 0U;
    g_enc_start_ms       = 0U;
    g_cp_req_ms          = 0U;
    g_bat_dirty          = 1U;
    att_ccc_config_init();
}

void bt_ble_hogp_on_disconnect(void)
{
    g_hogp.con_handle    = 0U;
    g_hogp.conn_interval = 0U;
    g_hogp.ccc_rpt1      = 0U;
    g_hogp.ccc_rpt2      = 0U;
    g_hogp.ccc_rpt4      = 0U;
    g_hogp.ccc_bat       = 0U;
    memset(g_last_sent_rpt1, 0, sizeof(g_last_sent_rpt1));
    g_last_rpt1_valid    = 0U;
    g_last_rpt1_tx_ms    = 0U;
    g_tx_rpt1_pending    = 0U;
    g_last_rpt2          = 0U;
    g_last_sent_rpt2     = 0U;
    g_last_rpt2_valid    = 0U;
    g_tx_rpt2_val        = 0U;
    g_tx_rpt2_pending    = 0U;
    g_conn_interval      = 0U;
    g_encrypted          = 0U;
    g_cp_idx             = 0U;
    g_cp_state           = 0U;
    g_cp_req_pending     = 0U;
    g_conn_start_ms      = 0U;
    g_enc_start_ms       = 0U;
    g_cp_req_ms          = 0U;

    /* Ensure motors stop cleanly on link loss (only if rumble was active) */
    local_irq_disable();
    if (g_rumble_l != 0U || g_rumble_r != 0U || g_rumble_lt != 0U || g_rumble_rt != 0U) {
        g_rumble_l      = 0U;
        g_rumble_r      = 0U;
        g_rumble_lt     = 0U;
        g_rumble_rt     = 0U;
        g_rumble_dur_ms = 0U;
        g_rumble_dirty  = 1U;
    }
    local_irq_enable();
}

void bt_ble_hogp_on_mtu_exchange(uint16_t att_mtu)
{
    g_hogp.att_mtu = att_mtu;
}

void bt_ble_hogp_on_encrypt(uint8_t encrypted, uint8_t is_reconnect)
{
    g_encrypted = encrypted ? 1U : 0U;
    if (encrypted) {
        g_enc_start_ms = 0U;
        /* Bluetooth Core Spec GATT CCCD persistence: bonded hosts (Windows 11 / macOS /
         * Android) skip rewriting CCCD 0x2902 after LTK re-encryption, expecting the HOGP
         * peripheral to restore notification subscriptions immediately on link encryption. */
        if (is_reconnect) {
            att_set_ccc_config(HOGP_H_RPT1_CCC, 0x0001U);
            att_set_ccc_config(HOGP_H_RPT2_CCC, 0x0001U);
            att_set_ccc_config(HOGP_H_RPT4_CCC, 0x0001U);
            att_set_ccc_config(HOGP_H_BAS_LVL_CCC, 0x0001U);
            g_hogp.ccc_rpt1   = 0x01U;
            g_hogp.ccc_rpt2   = 0x01U;
            g_hogp.ccc_rpt4   = 0x01U;
            g_hogp.ccc_bat    = 0x01U;
            g_last_rpt1_valid = 0U;
            g_last_rpt2_valid = 0U;
            g_bat_dirty       = 1U;
            stack_run_loop_resume();
        }
        if (g_conn_interval == 0U || g_conn_interval > 6U) {
            g_cp_idx   = 0U;
            g_cp_state = 0U;
        }
    }
}

void bt_ble_hogp_on_conn_update(uint16_t interval)
{
    g_conn_interval      = interval;
    g_hogp.conn_interval = interval;
    if (interval > 0U && interval <= 6U) {
        g_cp_state = 2U; /* Achieved 7.5 ms */
    } else if (g_cp_idx >= 1U && interval > 0U && interval <= 12U) {
        g_cp_state = 2U; /* Achieved 11.25-15 ms fallback (macOS/iOS) */
    }
}

void bt_ble_hogp_on_conn_param_rsp(uint16_t result)
{
    if (result != 0U) {
        /* Host rejected this tier; step down to next preferred tier in tick() */
        if (g_cp_idx < 3U) {
            g_cp_idx++;
        }
        g_cp_state = 0U;
    }
}

void bt_ble_hogp_set_battery(uint8_t pct, uint16_t vbat_mv, uint8_t charging)
{
    if (pct > 100U) {
        pct = 100U;
    }
    uint8_t chg = charging ? 1U : 0U;
    g_hogp.vbat_mv = vbat_mv;
    if (g_hogp.charging != chg) {
        g_hogp.charging = chg;
        g_bat_dirty = 1U;
    }
    if (g_hogp.battery_pct != pct) {
        uint8_t diff = (pct > g_last_bat_sent)
                     ? (uint8_t)(pct - g_last_bat_sent)
                     : (uint8_t)(g_last_bat_sent - pct);
        g_hogp.battery_pct = pct;
        if (diff >= 2U || g_last_bat_sent == 0U) {
            g_bat_dirty = 1U;
        }
    }
}

void bt_ble_hogp_tick(const gp_state_t *st, uint32_t now_ms)
{
    if (st == NULL || g_hogp.con_handle == 0U || g_hogp.suspended) {
        return;
    }

    /* Post-encryption / post-connect low-latency connection interval negotiation (7.5 ms target) */
    if (g_conn_start_ms == 0U) {
        g_conn_start_ms = now_ms;
    }
    if (g_encrypted && g_enc_start_ms == 0U) {
        g_enc_start_ms = now_ms;
    }
    if (g_cp_state != 2U && g_cp_idx < 3U) {
        if (g_conn_interval > 0U && g_conn_interval <= 6U) {
            g_cp_state = 2U;
        } else if (g_cp_state == 0U) {
            int settled = (g_encrypted && (uint32_t)(now_ms - g_enc_start_ms) >= 800U)
                       || (!g_encrypted && (g_hogp.ccc_rpt1 & 0x01U)
                           && (uint32_t)(now_ms - g_conn_start_ms) >= 1500U);
            int paced   = (g_cp_req_ms == 0U || (uint32_t)(now_ms - g_cp_req_ms) >= 400U);
            if (settled && paced) {
                request_next_conn_params(now_ms);
            }
        } else if (g_cp_state == 1U) {
            if ((uint32_t)(now_ms - g_cp_req_ms) >= 1800U) {
                if (g_conn_interval > 0U && g_conn_interval <= 12U) {
                    g_cp_state = 2U;
                } else {
                    g_cp_idx++;
                    g_cp_state = 0U;
                }
            }
        }
    }

    uint8_t rpt1[16];
    pack_xbox_ble_report1(st, rpt1);
    uint8_t rpt2 = (st->buttons & GP_BTN_HOME) ? 0x01U : 0x00U;

    int wake = 0;
    local_irq_disable();
    memcpy(g_last_rpt1, rpt1, sizeof(rpt1));
    if (g_hogp.ccc_rpt1 & 0x01U) {
        int changed   = (!g_last_rpt1_valid
                         || memcmp(rpt1, g_last_sent_rpt1, sizeof(rpt1)) != 0);
        int keepalive = ((uint32_t)(now_ms - g_last_rpt1_tx_ms) >= 250U);

        if (changed || keepalive || g_tx_rpt1_pending) {
            memcpy(g_tx_rpt1_buf, rpt1, sizeof(rpt1));
            g_tx_rpt1_pending = 1U;
            wake = 1;
        }
    }
    g_last_rpt2 = rpt2;
    if (g_hogp.ccc_rpt2 & 0x01U) {
        if (!g_last_rpt2_valid || rpt2 != g_last_sent_rpt2 || g_tx_rpt2_pending) {
            g_tx_rpt2_val     = rpt2;
            g_tx_rpt2_pending = 1U;
            wake = 1;
        }
    }
    local_irq_enable();

    if (g_bat_dirty && ((g_hogp.ccc_bat & 0x01U) || (g_hogp.ccc_rpt4 & 0x01U))) {
        wake = 1;
    }

    if (wake) {
        stack_run_loop_resume();
    }
}

/* Runs STRICTLY inside btstack task (ble_profile_loop) for 100% thread-safe ATT/LL ops */
void bt_ble_hogp_run_in_btstack(void)
{
    uint16_t handle = g_hogp.con_handle;
    if (handle == 0U || g_hogp.suspended) {
        g_tx_rpt1_pending = 0U;
        g_tx_rpt2_pending = 0U;
        g_cp_req_pending  = 0U;
        return;
    }

    if (g_cp_req_pending) {
        g_cp_req_pending = 0U;
        uint8_t idx = g_cp_idx;
        if (idx < 3U) {
            g_hogp.conn_param_req_cnt++;
            ble_op_conn_param_request(handle, (void *)&g_hogp_conn_params[idx]);
        }
    }

    if (g_tx_rpt1_pending && (g_hogp.ccc_rpt1 & 0x01U)) {
        int remain = 0;
        (void)ble_op_att_get_remain(&remain);
        if (remain >= 20) {
            uint8_t rpt1[16];
            local_irq_disable();
            memcpy(rpt1, g_tx_rpt1_buf, sizeof(rpt1));
            g_tx_rpt1_pending = 0U;
            local_irq_enable();
            ble_cmd_ret_e ret = ble_op_att_send_data(HOGP_H_RPT1_VAL, rpt1,
                                                     (uint16_t)sizeof(rpt1),
                                                     ATT_OP_AUTO_READ_CCC);
            if (ret == BLE_CMD_RET_SUCESS) {
                g_hogp.tx_ok_cnt++;
                local_irq_disable();
                memcpy(g_last_sent_rpt1, rpt1, sizeof(rpt1));
                g_last_rpt1_valid = 1U;
                g_last_rpt1_tx_ms = br23_millis();
                if (memcmp(g_last_rpt1, g_last_sent_rpt1, sizeof(rpt1)) != 0) {
                    memcpy(g_tx_rpt1_buf, g_last_rpt1, sizeof(rpt1));
                    g_tx_rpt1_pending = 1U;
                }
                local_irq_enable();
            } else {
                /* Re-arm immediately with freshest state so a dropped key release never stalls 250 ms */
                g_hogp.tx_drop_cnt++;
                local_irq_disable();
                memcpy(g_tx_rpt1_buf, g_last_rpt1, sizeof(rpt1));
                g_tx_rpt1_pending = 1U;
                local_irq_enable();
            }
        } else {
            g_hogp.tx_drop_cnt++;
        }
    }

    if (g_tx_rpt2_pending && (g_hogp.ccc_rpt2 & 0x01U)) {
        int remain = 0;
        (void)ble_op_att_get_remain(&remain);
        if (remain >= 8) {
            uint8_t rpt2;
            local_irq_disable();
            rpt2 = g_tx_rpt2_val;
            g_tx_rpt2_pending = 0U;
            local_irq_enable();
            ble_cmd_ret_e ret = ble_op_att_send_data(HOGP_H_RPT2_VAL, &rpt2, 1U,
                                                     ATT_OP_AUTO_READ_CCC);
            if (ret == BLE_CMD_RET_SUCESS) {
                g_hogp.tx_ok_cnt++;
                local_irq_disable();
                g_last_sent_rpt2  = rpt2;
                g_last_rpt2_valid = 1U;
                if (g_last_rpt2 != g_last_sent_rpt2) {
                    g_tx_rpt2_val     = g_last_rpt2;
                    g_tx_rpt2_pending = 1U;
                }
                local_irq_enable();
            } else {
                g_hogp.tx_drop_cnt++;
                local_irq_disable();
                g_tx_rpt2_val     = g_last_rpt2;
                g_tx_rpt2_pending = 1U;
                local_irq_enable();
            }
        } else {
            g_hogp.tx_drop_cnt++;
        }
    }

    if (g_bat_dirty && ((g_hogp.ccc_bat & 0x01U) || (g_hogp.ccc_rpt4 & 0x01U))) {
        int remain = 0;
        (void)ble_op_att_get_remain(&remain);
        if (remain >= 8) {
            uint8_t bat  = g_hogp.battery_pct;
            uint8_t rpt4 = pack_xbox_rpt4_battery(bat, g_hogp.charging);
            if (g_hogp.ccc_bat & 0x01U) {
                (void)ble_op_att_send_data(HOGP_H_BAS_LVL_VAL, &bat, 1U, ATT_OP_AUTO_READ_CCC);
            }
            if (g_hogp.ccc_rpt4 & 0x01U) {
                (void)ble_op_att_send_data(HOGP_H_RPT4_VAL, &rpt4, 1U, ATT_OP_AUTO_READ_CCC);
            }
            g_last_bat_sent = bat;
            g_bat_dirty = 0U;
        }
    }
}

int bt_ble_hogp_consume_rumble(uint8_t *left, uint8_t *right,
                               uint8_t *lt, uint8_t *rt, uint32_t *dur_ms)
{
    if (!g_rumble_dirty) {
        return 0;
    }
    local_irq_disable();
    if (left   != NULL) *left   = g_rumble_l;
    if (right  != NULL) *right  = g_rumble_r;
    if (lt     != NULL) *lt     = g_rumble_lt;
    if (rt     != NULL) *rt     = g_rumble_rt;
    if (dur_ms != NULL) *dur_ms = g_rumble_dur_ms;
    g_rumble_dirty = 0U;
    local_irq_enable();
    return 1;
}

void bt_ble_hogp_get_stats(bt_ble_hogp_stats_t *out)
{
    if (out != NULL) {
        *out = g_hogp;
    }
}
