/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Comprehensive Host-Side Native Automated Test Suite for chitu-pro2-cfw (M2.5 + M3.1..M3.4).
 *
 * Compiles the actual firmware C modules natively on macOS/Linux against a 1 MiB
 * mock SPI NOR Flash + mock BLE ATT capture harness to verify:
 *   1. M2.5: Ping-Pong Flash Config Store (0x0F2000..0x0F3FFF), CRC/power-fail recovery,
 *            zero writes outside permitted sectors, VM37 Z-axis gravity bias, & Stick cal.
 *   2. M3.1: 20-slot multi-key remap, group swap, 3-seg stick curve & square trajectory,
 *            Semi/Full-Auto Turbo, 80-step Macro record/play, & ~53-cmd `kr` (incl. 142B 0x77/08).
 *   3. M3.2: 12-Tier LED priority cascade (Stick Yellow, IMU Cyan, Macro Solid Purple, Op Flash,
 *            Turbo blink) & PA8 5-LED WS2812 Dock Strip gating.
 *   4. M3.3: PB7/PB9 bus arbitrator, CRC-8-SMBUS (0x62 vector), & Switch 0x31 362B 2-fragment
 *            540B NTAG215 Amiibo read/write state machine.
 *   5. M3.4: Hard Bank-B write protection, Bank-A XIP active-bank refusal (0x03), 192B ENC
 *            header preflight, & bit-exact full-image Bank-A OTA commit vs `pack_chitu.py`.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "asm/br23.h"
#include "bt_bond_store.h"
#include "bt_edr_xbox.h"
#include "cfw_arb.h"
#include "bt_edr_switch1.h"
#include "bt_edr_switch_wake.h"
#include "cfw_version.h"
#include "cfw_cfg_store.h"
#include "cfw_input_engine.h"
#include "cfw_ota.h"
#include "bt_ble_hogp.h"
#include "bt_ble_kr.h"
#include "hw_dock.h"
#include "hw_haptics.h"
#include "hw_imu.h"
#include "hw_input.h"
#include "hw_led.h"
#include "hw_nfc.h"
#include "hw_power.h"
#include "switch1_proto.h"
#include "usb_core.h"
#include "usb_cdc.h"
#include "usb_switch1.h"
#include "usb_xbox360.h"
#include "usb_xbox_gip.h"

/* ---- Mock Hardware / SDK Primitives for Host Execution ---- */
JL_PORT_FLASH_TypeDef g_mock_porta, g_mock_portb, g_mock_portc, g_mock_portd;
JL_CLOCK_TypeDef      g_mock_clock;
JL_AUDIO_TypeDef      g_mock_audio;
JL_ANA_TypeDef        g_mock_ana;
JL_USB_TypeDef        g_mock_usb, g_mock_usb_io;

uint8_t p33_rx_1byte(uint16_t addr) { (void)addr; return 0x03U; }
void    p33_tx_1byte(uint16_t addr, uint8_t data) { (void)addr; (void)data; }

#define MOCK_FLASH_SIZE 0x00100000U
static uint8_t  g_mock_flash[MOCK_FLASH_SIZE];
static uint32_t g_mock_ms = 1000U;

static void (*g_mock_millis_hook)(void);

uint32_t br23_millis(void)
{
    if (g_mock_millis_hook != NULL) {
        void (*fn)(void) = g_mock_millis_hook;
        g_mock_millis_hook = NULL;
        fn();
    }
    return g_mock_ms;
}
uint32_t br23_timer0_cnt(void) { return 0U; }
uint32_t br23_timer0_span_us(uint32_t cnt_start, uint32_t cnt_end) { (void)cnt_start; (void)cnt_end; return 340U; }
void     br23_delay_us(uint32_t us) { (void)us; }
void     br23_delay_ms(uint32_t ms) { g_mock_ms += ms; }
void     local_irq_disable(void) {}
void     local_irq_enable(void) {}

uint16_t chip_crc16(const void *ptr, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)ptr;
    uint16_t crc = 0x0000U;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= ((uint16_t)p[i] << 8);
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

int norflash_init(const void *dev, void *arg)
{
    (void)dev; (void)arg;
    return 0;
}

int norflash_ioctl(void *dev, uint32_t cmd, uintptr_t arg)
{
    (void)dev;
    if (cmd == 103U) { /* GET_CAPACITY */
        *(uint32_t *)arg = MOCK_FLASH_SIZE;
        return 0;
    }
    if (cmd == 200U) { /* ERASE_SECTOR */
        if (arg >= MOCK_FLASH_SIZE || (arg & 0xFFFU) != 0U) {
            return -1;
        }
        memset(&g_mock_flash[arg], 0xFF, 4096U);
        return 0;
    }
    return -1;
}

int norflash_origin_read(uint8_t *buf, uint32_t offset, uint32_t len)
{
    assert(offset + len <= MOCK_FLASH_SIZE);
    memcpy(buf, &g_mock_flash[offset], len);
    return (int)len;
}

static void (*g_mock_flash_write_hook)(void);

int norflash_write(void *dev, void *buf, uint32_t len, uint32_t offset)
{
    (void)dev;
    assert(offset + len <= MOCK_FLASH_SIZE);
    const uint8_t *src = (const uint8_t *)buf;
    for (uint32_t i = 0U; i < len; i++) {
        /* Real NOR Flash semantics: bits can only transition 1 -> 0 without erase! */
        g_mock_flash[offset + i] &= src[i];
    }
    if (g_mock_flash_write_hook != NULL) {
        void (*fn)(void) = g_mock_flash_write_hook;
        g_mock_flash_write_hook = NULL;
        fn();
    }
    return (int)len;
}

/* Mock USB SIE core for host testing of usb_switch1.c EP1 IN arbitration */
static const usb_profile_t *g_mock_usb_profile;
static uint8_t  g_mock_usb_configured;
static uint8_t  g_mock_usb_tx_busy;
static uint8_t  g_mock_usb_fail_next_tx;
static uint32_t g_mock_usb_tx_cnt;
static uint8_t  g_mock_usb_tx_ids[256];
static uint8_t  g_mock_usb_tx_kr_cmds[256];
static uint8_t  g_mock_cdc_tx_buf[2048];
static uint32_t g_mock_cdc_tx_len;

const usb_profile_t *usb_core_active_profile(void) { return g_mock_usb_profile; }
int  usb_core_is_configured(void) { return g_mock_usb_configured ? 1 : 0; }
const char *usb_core_get_serial(void) { return "000000000000"; }
void usb_core_set_serial(const char *serial) { (void)serial; }
void usb_core_start(const usb_profile_t *profile)
{
    g_mock_usb_profile    = profile;
    g_mock_usb_configured = 1U;
    g_mock_usb_tx_busy    = 0U;
    if (profile != NULL && profile->on_reset != NULL) {
        profile->on_reset();
    }
    if (profile != NULL && profile->on_configured != NULL) {
        profile->on_configured(1U);
    }
}
void usb_core_stop(void)
{
    g_mock_usb_profile    = NULL;
    g_mock_usb_configured = 0U;
    g_mock_usb_tx_busy    = 0U;
}
void usb_core_get_stats(usb_core_stats_t *out)
{
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->configured = g_mock_usb_configured;
    }
}
void usb_core_ep_config_in(uint8_t ep, uint8_t intr_en) { (void)ep; (void)intr_en; }
void usb_core_ep_config_out(uint8_t ep, uint8_t intr_en) { (void)ep; (void)intr_en; }
void usb_core_ep0_ack(void) {}
void usb_core_ep0_recv(void *dst, uint16_t len, void (*on_done)(uint16_t got))
{
    (void)dst; (void)len; (void)on_done;
}
void usb_core_ep0_send(const void *data, uint16_t len, uint16_t wLength)
{
    (void)data; (void)len; (void)wLength;
}
int usb_core_ep_tx_busy(uint8_t ep) { (void)ep; return g_mock_usb_tx_busy ? 1 : 0; }
int usb_core_ep_tx_locked(uint8_t ep, const void *data, uint16_t len)
{
    if (g_mock_usb_fail_next_tx) {
        g_mock_usb_fail_next_tx = 0U;
        return 0;
    }
    if (!g_mock_usb_configured || g_mock_usb_tx_busy) {
        return 0;
    }
    if (data == NULL || len == 0U) {
        g_mock_usb_tx_busy = 1U;
        return 1;
    }
    const uint8_t *b = (const uint8_t *)data;
    if (ep == 3U && g_mock_cdc_tx_len + len <= sizeof(g_mock_cdc_tx_buf)) {
        memcpy(&g_mock_cdc_tx_buf[g_mock_cdc_tx_len], b, len);
        g_mock_cdc_tx_len += len;
    }
    if (g_mock_usb_tx_cnt < 256U) {
        g_mock_usb_tx_ids[g_mock_usb_tx_cnt]     = b[0];
        g_mock_usb_tx_kr_cmds[g_mock_usb_tx_cnt] = (len >= 3U) ? b[2] : 0U;
    }
    g_mock_usb_tx_cnt++;
    g_mock_usb_tx_busy = 1U;
    return 1;
}
int usb_core_ep_tx(uint8_t ep, const void *data, uint16_t len)
{
    return usb_core_ep_tx_locked(ep, data, len);
}

/* Mock BLE ATT layer to capture FF02 & FF11 notifications */
#define CAP_PKTS_MAX 300
typedef struct {
    uint16_t handle;
    uint8_t  len;
    uint8_t  data[20];
} cap_ble_pkt_t;

static cap_ble_pkt_t g_cap_pkts[CAP_PKTS_MAX];
static uint32_t      g_cap_cnt;
static uint32_t      g_run_loop_resumes;
static uint16_t      g_ccc_map[128];

void     stack_run_loop_resume(void) { g_run_loop_resumes++; }
void     att_ccc_config_init(void) { memset(g_ccc_map, 0, sizeof(g_ccc_map)); }
void     att_set_ccc_config(uint16_t h, uint16_t v) { if (h < 128U) g_ccc_map[h] = v; }
uint16_t att_get_ccc_config(uint16_t h) { return (h < 128U) ? g_ccc_map[h] : 0U; }
static int g_mock_att_remain = 512;
static int g_mock_att_fail_next;
int      ble_op_att_get_remain(int *rem) { *rem = g_mock_att_remain; return 0; }
int      ble_op_conn_param_request(uint16_t handle, void *param) { (void)handle; (void)param; return 0; }

int ble_op_att_send_data(uint16_t hdl, uint8_t *data, uint16_t len, uint8_t op)
{
    (void)op;
    if (g_mock_att_fail_next) {
        g_mock_att_fail_next = 0;
        return -1;
    }
    if (g_cap_cnt < CAP_PKTS_MAX) {
        g_cap_pkts[g_cap_cnt].handle = hdl;
        g_cap_pkts[g_cap_cnt].len    = (uint8_t)len;
        memcpy(g_cap_pkts[g_cap_cnt].data, data, len);
        g_cap_cnt++;
    }
    return 0; /* BLE_CMD_RET_SUCESS */
}

static void assert_sacred_regions_untouched(uint8_t sentinel)
{
    /* UBOOT 0x000000..0x002FFF */
    for (uint32_t a = 0x000000U; a < 0x003000U; a++) assert(g_mock_flash[a] == sentinel);
    /* Bank B Stock 0.22 0x07C000..0x0D7FFF */
    for (uint32_t a = 0x07C000U; a < 0x0D8000U; a++) assert(g_mock_flash[a] == sentinel);
    /* Stock VM 0x0F5000..0x0FDFFF, BTIF 0x0FE000, key_mac 0x0FF000 */
    for (uint32_t a = 0x0F5000U; a < 0x100000U; a++) assert(g_mock_flash[a] == sentinel);
}

static void test_m25_cfg_and_calibration(void)
{
    assert(sizeof(cfw_cfg_t) == 2695U);
    memset(g_mock_flash, 0xA5, sizeof(g_mock_flash));
    assert(cfw_cfg_store_init() == 0);
    assert(cfw_cfg_get()->sleep_min == 10U);
    assert(cfw_cfg_get_single_remap(KR_KEY_M1) == KR_KEY_B);
    assert(cfw_cfg_get_single_remap(KR_KEY_M2) == KR_KEY_A);

    /* Alternate 5 saves across Slot 0 (0x0F2000) & Slot 1 (0x0F3000) */
    for (uint32_t g = 1U; g <= 5U; g++) {
        cfw_cfg_mut()->sleep_min     = (uint8_t)(10U + g);
        cfw_cfg_mut()->imu_cal_valid = 1U;
        cfw_cfg_mut()->imu_off[2]    = -404;
        assert(cfw_cfg_flush_now() == 0);
    }
    cfw_cfg_stats_t cs;
    cfw_cfg_get_stats(&cs);
    assert(cs.generation == 5U && cs.active_slot == 0U && cs.record_bytes == 2715U);
    assert_sacred_regions_untouched(0xA5U);

    /* Simulate power-fail tearing in Slot 0 (gen 5) -> must recover Slot 1 (gen 4)! */
    g_mock_flash[CFW_CFG_SLOT0_ADDR + 24U] ^= 0xFFU;
    assert(cfw_cfg_store_init() == 0);
    cfw_cfg_get_stats(&cs);
    assert(cs.loaded_from_flash == 1U && cs.generation == 4U && cs.active_slot == 1U);
    assert(cfw_cfg_get()->sleep_min == 14U);

    /* Reset defaults with keep_calibration=1 preserves imu_cal_valid */
    cfw_cfg_reset_defaults(1);
    assert(cfw_cfg_get()->sleep_min == 10U && cfw_cfg_get()->imu_cal_valid == 1U);

    /* Verify Stock VM37 raw Z (+3692) -> -404 bias conversion */
    int16_t vm37[6] = { 12, -18, 3692, 3, -4, 5 };
    hw_imu_set_vm37_offsets(vm37);
    hw_imu_info_t ii;
    hw_imu_get_info(&ii);
    assert(ii.off[2] == -404);
    assert((3692 - ii.off[2]) == 4096);
    printf("[PASS] M2.5 Ping-Pong Config Store, Power-Fail Recovery & VM37 Z-Bias\n");
}

static void test_m31_input_and_kr_protocol(void)
{
    cfw_cfg_reset_defaults(0);
    cfw_input_engine_init();

    /* 1. Default GL(M1)->B, GR(M2)->A remap */
    gp_state_t raw, out;
    memset(&raw, 0, sizeof(raw));
    raw.dpad    = 8U;
    raw.buttons = GP_BTN_M1;
    cfw_input_engine_tick(&raw, &out, 1000U);
    assert((out.buttons & GP_BTN_B) != 0U && (out.buttons & GP_BTN_M1) == 0U);

    /* 2. Physical CFG + A toggles Semi-Auto Turbo on A, then pulses ON/OFF */
    raw.buttons = GP_BTN_CFG;
    cfw_input_engine_tick(&raw, &out, 1010U);
    raw.buttons = GP_BTN_CFG | GP_BTN_A;
    cfw_input_engine_tick(&raw, &out, 1020U);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 1030U);
    int tidx = cfw_cfg_find_turbo_idx(KR_KEY_A);
    assert(tidx >= 0 && cfw_cfg_get()->turbo[tidx].mode == 0U);

    raw.buttons = GP_BTN_A;
    cfw_input_engine_tick(&raw, &out, 1040U);
    assert((out.buttons & GP_BTN_A) != 0U); /* First half of 125ms @ 8Hz -> ON */
    cfw_input_engine_tick(&raw, &out, 1115U);
    assert((out.buttons & GP_BTN_A) == 0U); /* Second half of 125ms @ 8Hz -> OFF */
    cfw_cfg_mut()->turbo[tidx].mode = 2U;

    /* 3. Square trajectory (`0x3F/15` = 1) expands 45-deg diagonal to full corner */
    cfw_cfg_mut()->stick[0].trajectory = 1U;
    raw.buttons = 0U;
    raw.lx = 23170; raw.ly = 23170; /* r ~= 32767 on circle */
    cfw_input_engine_tick(&raw, &out, 1200U);
    assert(out.lx >= 32760 && out.ly >= 32760);
    cfw_cfg_mut()->stick[0].trajectory = 0U;

    /* 4. BLE `kr` GATT 0x1801 Service Changed + 0x84/01 v1.00 + exact 7-step App pipeline */
    const uint8_t *kr_db = bt_ble_kr_get_gatt_db();
    assert(kr_db != NULL);
    /* Walk compiled ATT DB records: verify 0x1801/0x2A05 Service Changed & 0x180A/0x2A50 PnP ID */
    int found_1801 = 0, found_2a05 = 0, found_2a50 = 0, found_ff00 = 0;
    for (uint32_t off = 0U; ; ) {
        uint16_t rlen = (uint16_t)kr_db[off] | ((uint16_t)kr_db[off + 1U] << 8);
        if (rlen == 0U) break;
        uint16_t hdl  = (uint16_t)kr_db[off + 4U] | ((uint16_t)kr_db[off + 5U] << 8);
        uint16_t uuid = (uint16_t)kr_db[off + 6U] | ((uint16_t)kr_db[off + 7U] << 8);
        if (uuid == 0x2800U && rlen >= 10U) {
            uint16_t svc = (uint16_t)kr_db[off + 8U] | ((uint16_t)kr_db[off + 9U] << 8);
            if (svc == 0x1801U) found_1801 = 1;
            if (svc == 0xFF00U) found_ff00 = 1;
        }
        if (uuid == 0x2A05U && hdl == 0x000AU) found_2a05 = 1;
        if (uuid == 0x2A50U && hdl == 0x0016U) found_2a50 = 1;
        off += rlen;
    }
    assert(found_1801 && found_2a05 && found_2a50 && found_ff00);

    bt_ble_kr_on_connect(0x0040U);
    uint8_t en_ind[2] = { 0x02U, 0x00U };
    bt_ble_kr_att_write_cb(0x0040U, 0x000BU, 0U, 0U, en_ind, 2U); /* 0x2A05 Service Changed CCCD */
    uint8_t ccc_rd[2] = { 0U, 0U };
    assert(bt_ble_kr_att_read_cb(0x0040U, 0x000BU, 0U, ccc_rd, 2U) == 2U && ccc_rd[0] == 0x02U);

    uint8_t en_ccc[2] = { 0x01U, 0x00U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, en_ccc, 2U); /* FF02 CCCD */

    /* Verify single-task TX separation: bt_ble_kr_process_packet enqueues only (0 ATT TX until btstack drains) */
    g_cap_cnt = 0U;
    g_run_loop_resumes = 0U;
    uint8_t q84_01[5] = { 0x05U, 0x84U, 0x01U, 0x00U, 0x08U };
    bt_ble_kr_process_packet(q84_01, 5U);
    assert(g_cap_cnt == 0U);
    bt_ble_kr_tick(&raw, &raw, 1210U); /* app_core must NOT call ble_op_att_send_data directly, only resume btstack! */
    assert(g_cap_cnt == 0U && g_run_loop_resumes == 1U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 18U);
    assert(g_cap_pkts[0].data[10] == 0x00U && g_cap_pkts[0].data[11] == CFW_VERSION_MAJOR
           && g_cap_pkts[0].data[12] == 0x00U && g_cap_pkts[0].data[13] == CFW_VERSION_KR_MINOR);

    /* Step 1: 0x77/08 exact 142-byte 11-chunk dump via FF01 ATT write callback (runs inside btstack) */
    g_cap_cnt = 0U;
    uint8_t q77[5] = { 0x05U, 0x77U, 0x08U, 0x03U, 0x09U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q77, 5U);
    assert(g_cap_cnt == 11U);
    uint8_t reasm[142];
    uint32_t rpos = 0U;
    for (uint32_t p = 0U; p < 11U; p++) {
        assert(g_cap_pkts[p].data[1] == 0x77U && g_cap_pkts[p].data[2] == 0x08U);
        assert(g_cap_pkts[p].data[3] == 11U   && g_cap_pkts[p].data[4] == (p + 1U));
        uint8_t dlen = (uint8_t)(g_cap_pkts[p].len - 6U);
        memcpy(&reasm[rpos], &g_cap_pkts[p].data[5], dlen);
        rpos += dlen;
    }
    assert(rpos == 142U);
    assert(reasm[0] == 0x3CU && reasm[61] == 0x10U && reasm[78] == 0x24U
           && reasm[115] == 0x02U && reasm[118] == 0x17U);
    assert(reasm[79 + 4] == 5U && reasm[79 + 5] == 95U && reasm[79 + 11] == 3U);
    assert(reasm[97 + 4] == 5U && reasm[97 + 5] == 95U && reasm[97 + 11] == 3U);
    assert(reasm[131] == 20U && reasm[133] == 50U && reasm[135] == 80U);

    /* Step 2a: 0x79/01 default macro stream -> factory 5-step M3 Switch sleep macro (42B across 3 pages) */
    g_cap_cnt = 0U;
    uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0x0AU };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, 5U);
    assert(g_cap_cnt == 3U && g_cap_pkts[0].data[3] == 3U
           && g_cap_pkts[0].data[5] == KR_KEY_M3
           && g_cap_pkts[0].data[6] == 1U
           && g_cap_pkts[0].data[11] == 5U);

    /* Clearing M3 via 0x2E (0xFF) -> 0x79/01 empty 1-page {0x00} (len <= 7 -> App result = 0) */
    uint8_t clr_m3[7] = { 0x07U, 0x2EU, 0x00U, 0x00U, KR_KEY_M3, 0xFFU, 0x0BU };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, clr_m3, sizeof(clr_m3));
    g_cap_cnt = 0U;
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, 5U);
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 7U && g_cap_pkts[0].data[5] == 0x00U);

    /* Upload 2-step macro on GL (0x01) via exact APK SetMacroSubKeysReq layout & play back */
    uint8_t m_s0[12] = { 12U, 0x3AU, KR_KEY_M1, 0x01U, 0U, 0x00U, 50U, 0x00U, 20U, KR_KEY_X, KR_KEY_Y, 0x11U };
    uint8_t m_s1[11] = { 11U, 0x3AU, KR_KEY_M1, 0x01U, 1U, 0x00U, 40U, 0x00U, 10U, KR_KEY_LS_RU, 0x12U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, m_s0, sizeof(m_s0));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, m_s1, sizeof(m_s1));
    assert(cfw_cfg_get()->macro[0].enabled == 1U && cfw_cfg_get()->macro[0].step_count == 2U
           && cfw_cfg_get()->macro[0].trigger_method == 1U);

    /* 0x80/01 SetMacroCycleTimeReq (1-based KR_KEY_M1=1 -> macro[0], KR_KEY_M2=2 -> macro[1]) */
    uint8_t m_cyc1[10] = { 10U, 0x80U, 0x01U, 0x03U, KR_KEY_M1, 0x00U, 0x00U, 0x01U, 0xF4U, 0x13U };
    uint8_t m_cyc2[10] = { 10U, 0x80U, 0x01U, 0x03U, KR_KEY_M2, 0x00U, 0x00U, 0x03U, 0xE8U, 0x14U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, m_cyc1, sizeof(m_cyc1));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, m_cyc2, sizeof(m_cyc2));
    assert(cfw_cfg_get()->macro[0].cycle_ms == 500U && cfw_cfg_get()->macro[1].cycle_ms == 1000U);

    /* 0x85/05 SetTriggerTripReq (standard 7-byte APK frame: [07][85][05][slot][start][end][SN]) */
    g_cap_cnt = 0U;
    uint8_t t_trip[7] = { 0x07U, 0x85U, 0x05U, 0x00U, 10U, 85U, 0x15U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, t_trip, sizeof(t_trip));
    assert(cfw_cfg_get()->trig[0].start == 10U && cfw_cfg_get()->trig[0].end == 85U);
    assert(cfw_cfg_get()->trig[1].start == 10U && cfw_cfg_get()->trig[1].end == 85U);
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 6U && g_cap_pkts[0].data[4] == 0x01U);

    /* Step 2b: 0x79/01 with active 2-step M1 macro -> 22B (2 chunks, mIdx=1, cnt=2) */
    g_cap_cnt = 0U;
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, 5U);
    assert(g_cap_cnt == 2U && g_cap_pkts[0].data[3] == 2U && g_cap_pkts[0].data[5] == 1U
           && g_cap_pkts[0].data[11] == 2U);

    /* Steps 3..7 of `readDeviceInfoPro2HD` + `0x86/01..09` abilities */
    g_cap_cnt = 0U;
    uint8_t q6a_0a[5] = { 0x05U, 0x6AU, 0x0AU, 0x03U, 0x20U };
    uint8_t q6a_23[5] = { 0x05U, 0x6AU, 0x23U, 0x03U, 0x21U };
    uint8_t q6a_25[5] = { 0x05U, 0x6AU, 0x25U, 0x03U, 0x22U };
    uint8_t q67_0c[5] = { 0x05U, 0x67U, 0x0CU, 0x03U, 0x23U };
    uint8_t q84_09[5] = { 0x05U, 0x84U, 0x09U, 0x03U, 0x24U };
    uint8_t q32_01[5] = { 0x05U, 0x32U, 0x01U, 0x03U, 0x25U };
    uint8_t q82_04[4] = { 0x04U, 0x82U, 0x04U, 0x26U };
    uint8_t q82_05[4] = { 0x04U, 0x82U, 0x05U, 0x27U };
    uint8_t q82_06[4] = { 0x04U, 0x82U, 0x06U, 0x28U };
    uint8_t q84_0b[5] = { 0x05U, 0x84U, 0x0BU, 0x03U, 0x29U };
    uint8_t q6c_11[5] = { 0x05U, 0x6CU, 0x11U, 0x03U, 0x2AU };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q6a_0a, 5U);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q6a_23, 5U);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q6a_25, 5U);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q67_0c, 5U);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q84_09, 5U);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q32_01, 5U);
    assert(g_cap_cnt == 6U);
    assert(g_cap_pkts[0].data[4] == 1U   && g_cap_pkts[1].data[4] == 50U
           && g_cap_pkts[2].data[4] == 100U && g_cap_pkts[3].len == 6U
           && g_cap_pkts[4].len == 7U    && g_cap_pkts[5].data[4] == 10U);

    g_cap_cnt = 0U;
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q82_04, 4U); /* 1 page (6B) */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q82_05, 4U); /* 2 pages (24B) */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q82_06, 4U); /* 2 pages (20B LOGO + Strip) */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q84_0b, 5U); /* 1 pkt (6B) */
    assert(g_cap_cnt == 6U);
    assert(g_cap_pkts[0].data[3] == 1U && g_cap_pkts[0].data[4] == 1U);
    assert(g_cap_pkts[1].data[3] == 2U && g_cap_pkts[2].data[4] == 2U);
    assert(g_cap_pkts[3].data[3] == 2U && g_cap_pkts[4].data[4] == 2U);

    /* 0x6C/11 QueryMultiMappingKeyReq: exact Stock 0.22 20-key 8-page (101B) reassembly & Java parser check */
    g_cap_cnt = 0U;
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q6c_11, 5U);
    assert(g_cap_cnt == 8U);
    uint8_t map_reasm[256];
    uint32_t mpos = 0U;
    for (uint32_t p = 0U; p < g_cap_cnt; p++) {
        assert(g_cap_pkts[p].data[1] == 0x6CU && g_cap_pkts[p].data[2] == 0x11U);
        assert(g_cap_pkts[p].data[4] == 8U    && g_cap_pkts[p].data[5] == (p + 1U));
        uint8_t dlen = (uint8_t)(g_cap_pkts[p].len - 7U);
        memcpy(&map_reasm[mpos], &g_cap_pkts[p].data[6], dlen);
        mpos += dlen;
    }
    assert(mpos == 98U && map_reasm[0] == 97U);
    /* Mirror exact QueryMultiMappingKeyReq.handleResponse() loop */
    uint32_t m_entries = 0U, mi2 = 0U, m_seen_m1 = 0U, m_seen_m3 = 0U;
    while ((mi2 + 1U) < map_reasm[0]) {
        uint8_t orig = map_reasm[mi2 + 1U];
        mi2 += 2U;
        uint8_t tnum = map_reasm[mi2];
        if (orig == KR_KEY_M3) {
            assert(tnum == 0U);
            m_seen_m3 = 1U;
        } else {
            assert(tnum == 1U);
            for (uint8_t t = 0U; t < tnum; t++) {
                uint8_t gtype = map_reasm[mi2 + 1U];
                (void)gtype;
                mi2 += 2U;
                uint8_t knum = map_reasm[mi2];
                assert(knum == 1U);
                mi2++;
                uint8_t dst = map_reasm[mi2];
                if (orig == KR_KEY_M1) { assert(dst == KR_KEY_B); m_seen_m1 = 1U; }
            }
        }
        m_entries++;
    }
    assert(m_entries == 20U && m_seen_m1 == 1U && m_seen_m3 == 1U);

    /* 0x6C/10 -> 0x6C/12 round-trip + 0x70/0A,0B + 0x6A/29,2A + 0x3F/1D,1E */
    g_cap_cnt = 0U;
    uint8_t set_m3[11] = { 11U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 1U, 0U, 2U, KR_KEY_L, KR_KEY_R, 0x2BU };
    uint8_t qry_m3[6]  = { 6U,  0x6CU, 0x12U, 0x00U, KR_KEY_M3, 0x2CU };
    uint8_t set_70[6]  = { 6U,  0x70U, 0x0AU, 0x00U, 75U, 0x2DU };
    uint8_t qry_70[5]  = { 5U,  0x70U, 0x0BU, 0x00U, 0x2EU };
    uint8_t set_6a29[6]= { 6U,  0x6AU, 0x29U, 0x00U, 1U,  0x2FU };
    uint8_t qry_6a2a[5]= { 5U,  0x6AU, 0x2AU, 0x00U, 0x30U };
    uint8_t set_3f1d[7]= { 7U,  0x3FU, 0x1DU, 0x00U, 8U, 92U, 0x31U };
    uint8_t qry_3f1e[5]= { 5U,  0x3FU, 0x1EU, 0x00U, 0x32U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_m3, sizeof(set_m3));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_m3, sizeof(qry_m3));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_70, sizeof(set_70));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_70, sizeof(qry_70));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_6a29, sizeof(set_6a29));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_6a2a, sizeof(qry_6a2a));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_3f1d, sizeof(set_3f1d));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_3f1e, sizeof(qry_3f1e));
    assert(g_cap_cnt == 8U);
    assert(g_cap_pkts[0].data[1] == 0x6CU && g_cap_pkts[0].data[4] == 0x00U);
    assert(g_cap_pkts[1].data[1] == 0x6CU && g_cap_pkts[1].data[4] == KR_KEY_M3
           && g_cap_pkts[1].data[7] == 2U && g_cap_pkts[1].data[8] == KR_KEY_L && g_cap_pkts[1].data[9] == KR_KEY_R);
    assert(g_cap_pkts[3].data[1] == 0x70U && g_cap_pkts[3].data[2] == 0x0BU && g_cap_pkts[3].data[4] == 75U);
    assert(g_cap_pkts[5].data[1] == 0x6AU && g_cap_pkts[5].data[2] == 0x2AU && g_cap_pkts[5].data[4] == 1U);
    assert(g_cap_pkts[7].data[1] == 0x3FU && g_cap_pkts[7].data[2] == 0x1EU
           && g_cap_pkts[7].data[4] == 8U && g_cap_pkts[7].data[5] == 92U);

    for (uint8_t sub = 1U; sub <= 9U; sub++) {
        g_cap_cnt = 0U;
        uint8_t q86[4] = { 0x04U, 0x86U, sub, (uint8_t)(0x30U + sub) };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q86, 4U);
        assert(g_cap_cnt >= 1U && g_cap_pkts[0].data[1] == 0x86U && g_cap_pkts[0].data[2] == sub);
    }

    raw.lx = 0; raw.ly = 0; raw.buttons = GP_BTN_M1;
    cfw_input_engine_tick(&raw, &out, 2000U);
    assert((out.buttons & (GP_BTN_X | GP_BTN_Y)) == (GP_BTN_X | GP_BTN_Y));
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 2055U); /* End of 50ms hold -> enters 20ms gap */
    assert((out.buttons & (GP_BTN_X | GP_BTN_Y)) == 0U);
    cfw_input_engine_tick(&raw, &out, 2080U); /* End of 20ms gap -> Step 1: LS_RU immediately active! */
    assert(out.lx > 20000 && out.ly > 20000);
    cfw_input_engine_tick(&raw, &out, 2130U);

    /* 5. Stock 0.22 physical combos: CFG + Right Stick Up (Turbo 8Hz->12Hz), CFG + Plus, & M3 3s/6s Macro */
    assert(cfw_cfg_get()->turbo_preset == 1U);
    raw.buttons = GP_BTN_CFG; raw.ry = 28000;
    cfw_input_engine_tick(&raw, &out, 2200U);
    assert(cfw_cfg_get()->turbo_preset == 2U); /* 12 Hz */
    raw.buttons = 0U; raw.ry = 0;
    cfw_input_engine_tick(&raw, &out, 2220U);

    /* CFG + Plus immediate Turbo toggle (from clean neutral state) */
    raw.buttons = GP_BTN_CFG | GP_BTN_PLUS;
    cfw_input_engine_tick(&raw, &out, 2240U);
    int pidx = cfw_cfg_find_turbo_idx(KR_KEY_PLUS);
    assert(pidx >= 0 && cfw_cfg_get()->turbo[pidx].mode == 0U && cfw_cfg_get()->turbo[pidx].rate_hz == 12U);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 2260U);

    /* Pre-held gameplay guard: holding ZR first, then brushing CFG + pressing B must NEVER
     * drop ZR/B outputs ("失效") and must NEVER toggle Turbo on ZR or B ("黏连")! */
    int bidx  = cfw_cfg_find_turbo_idx(KR_KEY_B);
    int zridx = cfw_cfg_find_turbo_idx(KR_KEY_ZR);
    assert(bidx >= 0 && zridx >= 0);
    assert(cfw_cfg_get()->turbo[bidx].mode == 2U && cfw_cfg_get()->turbo[zridx].mode == 2U);
    raw.buttons = GP_BTN_ZR; raw.rt = 1023U;
    cfw_input_engine_tick(&raw, &out, 2270U);
    assert((out.buttons & GP_BTN_ZR) != 0U && out.rt == 1023U);
    raw.buttons = GP_BTN_ZR | GP_BTN_CFG;
    cfw_input_engine_tick(&raw, &out, 2274U);
    assert((out.buttons & GP_BTN_ZR) != 0U && out.rt == 1023U); /* ZR stays live! */
    raw.buttons = GP_BTN_ZR | GP_BTN_CFG | GP_BTN_B;
    cfw_input_engine_tick(&raw, &out, 2278U);
    assert((out.buttons & (GP_BTN_ZR | GP_BTN_B)) == (GP_BTN_ZR | GP_BTN_B));
    assert(cfw_cfg_get()->turbo[bidx].mode == 2U && cfw_cfg_get()->turbo[zridx].mode == 2U);
    raw.buttons = 0U; raw.rt = 0U;
    cfw_input_engine_tick(&raw, &out, 2282U);
    assert(out.buttons == 0U && out.rt == 0U);

    /* Front M (M3) held 3.0s -> On-Controller Macro Record -> record B -> GL(M1) saves! */
    cfw_input_status_t ist;
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 3000U);
    cfw_input_engine_tick(&raw, &out, 6005U);
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 6020U);
    raw.buttons = GP_BTN_B;
    cfw_input_engine_tick(&raw, &out, 6050U);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 6100U);
    raw.buttons = GP_BTN_M1;
    cfw_input_engine_tick(&raw, &out, 6130U);
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);
    assert(cfw_cfg_get()->macro[0].enabled == 1U && cfw_cfg_get()->macro[0].step_count == 1U);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 6150U);

    /* Hold M (M3) continuously for 6.0s -> clears all macro slots! */
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 7000U);
    cfw_input_engine_tick(&raw, &out, 10005U); /* 3.0s -> enters wait_release */
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL);
    cfw_input_engine_tick(&raw, &out, 13010U); /* 6.0s -> clears all macros */
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);
    assert(cfw_cfg_get()->macro[0].enabled == 0U && cfw_cfg_get()->macro[0].step_count == 0U);
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 13030U);

    printf("[PASS] M3.1 Input Engine, Stock 0.22 Combos & Full Mobapad App BLE kr Pipeline (v%s)\n", CFW_VERSION_STR);
}

static void test_m32_led_cascade_and_strip(void)
{
    hw_led_init(96U);
    hw_led_input_t li;
    memset(&li, 0, sizeof(li));
    li.mode          = (uint8_t)HW_LED_MODE_SWITCH1;
    li.connected     = 1U;
    li.host_led_mask = 0x01U;

    /* Tier 9: Macro recording -> Solid Purple #FF00FF */
    li.macro_rec_active = 1U;
    hw_led_tick(3000U, &li);
    hw_led_status_t ls;
    hw_led_get_status(&ls);
    assert(ls.active_tier == 9U && ls.cur_r == 0xFFU && ls.cur_g == 0x00U && ls.cur_b == 0xFFU);

    /* Tier 4 overrides Tier 9: IMU calibration -> Cyan */
    li.imu_cal_active = 1U;
    hw_led_tick(3050U, &li);
    hw_led_get_status(&ls);
    assert(ls.active_tier == 4U && ls.cur_r == 0x00U && ls.cur_g == 0xFFU && ls.cur_b == 0xFFU);

    /* Tier 3 overrides Tier 4: Stick calibration -> Yellow */
    li.stick_cal_active = 1U;
    hw_led_tick(3100U, &li);
    hw_led_get_status(&ls);
    assert(ls.active_tier == 3U && ls.cur_r == 0xFFU && ls.cur_g == 0xFFU && ls.cur_b == 0x00U);
    assert(ls.strip_tx_cnt == 0U); /* Undocked -> zero PA8 strip traffic! */

    /* Docked -> PA8 5-LED spectrum shifts 15 GRB bytes */
    li.docked = 1U;
    hw_led_tick(3150U, &li);
    hw_led_get_status(&ls);
    assert(ls.strip_active == 1U && ls.strip_tx_cnt == 1U);

    /* Tier 12 Disconnected: LOGO blinks 2.0 Hz when pairing (5 ticks on / 5 ticks off) */
    hw_led_init(96U);
    memset(&li, 0, sizeof(li));
    li.mode      = (uint8_t)HW_LED_MODE_XBOX360;
    li.connected = 0U;
    li.pairing   = 1U;
    hw_led_tick(4000U, &li); /* tick 1 -> (1/5)&1 == 0 -> Xbox Green ON */
    hw_led_get_status(&ls);
    assert(ls.cur_g == 0xB0U && ls.cur_r == 0x00U && ls.cur_b == 0x00U);
    for (uint32_t k = 0U; k < 4U; k++) hw_led_tick(4050U + k * 50U, &li); /* tick 5 -> (5/5)&1 == 1 -> OFF */
    hw_led_get_status(&ls);
    assert(ls.cur_r == 0x00U && ls.cur_g == 0x00U && ls.cur_b == 0x00U);

    /* Switch mode disconnected blink also toggles crisp color <-> OFF */
    hw_led_init(96U);
    memset(&li, 0, sizeof(li));
    li.mode      = (uint8_t)HW_LED_MODE_SWITCH1;
    li.connected = 0U;
    li.pairing   = 1U;
    hw_led_tick(4500U, &li);
    hw_led_get_status(&ls);
    assert(ls.cur_r == 0x00U && ls.cur_g == 0x30U && ls.cur_b == 0xF0U);
    for (uint32_t k = 0U; k < 4U; k++) hw_led_tick(4550U + k * 50U, &li);
    hw_led_get_status(&ls);
    assert(ls.cur_r == 0x00U && ls.cur_g == 0x00U && ls.cur_b == 0x00U);

    printf("[PASS] M3.2 12-Tier LED Priority Cascade, Disconnected Blink & PA8 Strip\n");
}

static void test_m33_nfc_and_switch_0x31(void)
{
    /* Verify exact CRC-8-SMBUS vector from Switch Subcmd 0x21 spec -> 0x62! */
    uint8_t v21[33];
    memset(v21, 0, sizeof(v21));
    v21[0] = 0x01U; v21[2] = 0xFFU; v21[4] = 0x03U; v21[6] = 0x05U; v21[7] = 0x06U;
    assert(switch1_crc8_smbus(v21, 33U) == 0x62U);

    /* Enable Virtual NTAG215 Amiibo tag & drive full Switch 0x31 handshake */
    uint8_t custom_540[HW_NFC_NTAG215_BYTES];
    for (uint32_t i = 0U; i < HW_NFC_NTAG215_BYTES; i++) {
        custom_540[i] = (uint8_t)((i * 7U + 0x3DU) & 0xFFU);
    }
    static const uint8_t test_uid[7] = { 0x04U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x80U };
    hw_nfc_set_virtual_tag(1, test_uid, custom_540);

    switch1_proto_t sw;
    memset(&sw, 0, sizeof(sw));
    switch1_proto_init(&sw, 1U);

    gp_state_t st;
    memset(&st, 0, sizeof(st));
    st.dpad = 8U; st.battery_pct = 90U;
    uint8_t rep21[64];

    /* 1) Subcmd 0x03 -> mode 0x31 */
    uint8_t cmd_mode31[12] = { 0x01U, 0U, 0,0,0,0,0,0,0,0, 0x03U, 0x31U };
    assert(switch1_proto_handle_output(&sw, &st, cmd_mode31, 12U, rep21, 64U) == 1);
    assert(sw.report_mode == 0x31U);

    /* 2) Subcmd 0x22 -> Resume MCU (1) */
    uint8_t cmd_mcu_on[12] = { 0x01U, 1U, 0,0,0,0,0,0,0,0, 0x22U, 0x01U };
    assert(switch1_proto_handle_output(&sw, &st, cmd_mcu_on, 12U, rep21, 64U) == 1);

    /* 3) Subcmd 0x21 -> Set MCU NFC mode (0x04) & verify CRC8==0x62 on standby query */
    uint8_t cmd_21_stby[14] = { 0x01U, 2U, 0,0,0,0,0,0,0,0, 0x21U, 0x21U, 0x00U, 0x00U };
    assert(switch1_proto_handle_output(&sw, &st, cmd_21_stby, 14U, rep21, 64U) == 1);
    assert(rep21[13] == 0xA0U && rep21[14] == 0x21U && rep21[48] == 0x62U);

    uint8_t cmd_21_nfc[14] = { 0x01U, 3U, 0,0,0,0,0,0,0,0, 0x21U, 0x21U, 0x00U, 0x04U };
    assert(switch1_proto_handle_output(&sw, &st, cmd_21_nfc, 14U, rep21, 64U) == 1);

    /* 4) Output 0x11: StartPolling (02 01) -> 0x31 reports 0x2A state 0x09 + header@11 + 7B UID@16! */
    uint8_t out11_poll[13] = { 0x11U, 4U, 0,0,0,0,0,0,0,0, 0x02U, 0x01U, 0x01U };
    (void)switch1_proto_handle_output(&sw, &st, out11_poll, 13U, rep21, 64U);

    uint8_t in31[SWITCH1_REPORT31_LEN];
    switch1_proto_build_report31(&sw, &st, in31, 5000U);
    assert(in31[0] == 0x31U && in31[49] == 0x2AU && in31[49 + 7] == 0x09U);
    assert(in31[49 + 8] == 0x00U && in31[49 + 9] == 0x00U && in31[49 + 10] == 0x00U);
    assert(in31[49 + 11] == 0x01U && in31[49 + 12] == 0x01U && in31[49 + 13] == 0x02U
           && in31[49 + 14] == 0x00U && in31[49 + 15] == 0x07U);
    assert(memcmp(&in31[49 + 16], test_uid, 7U) == 0);
    assert(in31[361] == switch1_crc8_smbus(&in31[49], 312U));

    /* 5a) Output 0x11: Single-block read (page 0..0 = 4B) -> single final 0x3A with len 0x0840! */
    uint8_t out11_rd1[35];
    memset(out11_rd1, 0, sizeof(out11_rd1));
    out11_rd1[0] = 0x11U; out11_rd1[10] = 0x02U; out11_rd1[11] = 0x06U;
    out11_rd1[26] = 0x01U; out11_rd1[27] = 0x00U; out11_rd1[28] = 0x00U;
    (void)switch1_proto_handle_output(&sw, &st, out11_rd1, sizeof(out11_rd1), rep21, 64U);
    /* Verify intervening 02 04 status poll does NOT overwrite queued 02 06 read! */
    uint8_t out11_stat[13] = { 0x11U, 6U, 0,0,0,0,0,0,0,0, 0x02U, 0x04U, 0x01U };
    (void)switch1_proto_handle_output(&sw, &st, out11_stat, sizeof(out11_stat), rep21, 64U);
    for (uint32_t r = 0U; r < 3U; r++) {
        switch1_proto_build_report31(&sw, &st, in31, 5010U + r * 16U);
        assert(in31[49] == 0x3AU && in31[49 + 3] == 0x01U
               && in31[49 + 5] == 0x08U && in31[49 + 6] == 0x40U);
        assert(in31[49 + 26] == 0xA5U && in31[49 + 58] == 0x01U);
        assert(memcmp(&in31[49 + 67], &custom_540[0], 4U) == 0);
        assert(in31[361] == switch1_crc8_smbus(&in31[49], 312U));
    }

    /* 5b) Output 0x11: Full 2-block ReadAllData (00..3B + 3C..86 = 540B) -> Frag 1 (01 31) + Frag 2 (09 27)! */
    uint8_t out11_read[35];
    memset(out11_read, 0, sizeof(out11_read));
    out11_read[0] = 0x11U; out11_read[10] = 0x02U; out11_read[11] = 0x06U;
    out11_read[26] = 0x02U; out11_read[27] = 0x00U; out11_read[28] = 0x3BU;
    out11_read[29] = 0x3CU; out11_read[30] = 0x86U;
    (void)switch1_proto_handle_output(&sw, &st, out11_read, sizeof(out11_read), rep21, 64U);

    uint8_t rx_540[HW_NFC_NTAG215_BYTES];
    for (uint32_t r = 0U; r < 3U; r++) {
        switch1_proto_build_report31(&sw, &st, in31, 5100U + r * 16U);
        assert(in31[49] == 0x3AU && in31[49 + 3] == 0x01U
               && in31[49 + 5] == 0x01U && in31[49 + 6] == 0x31U);
        assert(in31[49 + 22] == 0x00U && in31[49 + 26] == 0xA5U && in31[49 + 58] == 0x02U);
        assert(in31[361] == switch1_crc8_smbus(&in31[49], 312U));
    }
    memcpy(&rx_540[0], &in31[49 + 67], 245U);

    for (uint32_t r = 0U; r < 3U; r++) {
        switch1_proto_build_report31(&sw, &st, in31, 5160U + r * 16U);
        assert(in31[49] == 0x3AU && in31[49 + 3] == 0x02U
               && in31[49 + 5] == 0x09U && in31[49 + 6] == 0x27U);
        assert(in31[361] == switch1_crc8_smbus(&in31[49], 312U));
    }
    memcpy(&rx_540[245], &in31[49 + 7], 295U);

    assert(memcmp(rx_540, custom_540, HW_NFC_NTAG215_BYTES) == 0);
    printf("[PASS] M3.3 Switch 0x31 362B 1/2-Fragment 540B Amiibo Pipeline & CRC8-SMBUS\n");
}

static void test_m34_safe_ota_and_bank_b_protection(const char *enc_path, const char *banka_path)
{
    memset(g_mock_flash, 0x5AU, sizeof(g_mock_flash));

    /* 1. Verify hard address guard rejects ALL forbidden regions & active Bank-A XIP */
    assert(cfw_ota_addr_is_permitted(0x000000U, 4096U, 0x07C020U) == 0); /* UBOOT */
    assert(cfw_ota_addr_is_permitted(0x07C000U, 4096U, 0x07C020U) == 0); /* Bank B! */
    assert(cfw_ota_addr_is_permitted(0x07B000U, 8192U, 0x07C020U) == 0); /* Spill into Bank B! */
    assert(cfw_ota_addr_is_permitted(0x0F5000U, 4096U, 0x07C020U) == 0); /* Stock VM */
    assert(cfw_ota_addr_is_permitted(0x0FF000U, 4096U, 0x07C020U) == 0); /* key_mac */
    assert(cfw_ota_addr_is_permitted(0x003000U, 4096U, 0x003020U) == 0); /* Active Bank-A XIP! */

    /* When running in Bank A (0x003020), cfw_ota_begin MUST refuse with 0x03 */
    cfw_ota_init(0x003020U);
    assert(cfw_ota_begin(4096U, 0x1234U) == (uint8_t)CFW_OTA_ERR_ACTIVE_BANK_PROTECTED);

    /* 2. Simulate running from Bank B (seq=2 @ 0x07C000) and streaming REAL M3.4 .enc.bin! */
    FILE *fe = fopen(enc_path, "rb");
    FILE *fb = fopen(banka_path, "rb");
    assert(fe != NULL && fb != NULL);
    fseek(fe, 0, SEEK_END); uint32_t enc_len = (uint32_t)ftell(fe); fseek(fe, 0, SEEK_SET);
    fseek(fb, 0, SEEK_END); uint32_t bnk_len = (uint32_t)ftell(fb); fseek(fb, 0, SEEK_SET);
    assert(bnk_len == enc_len + 32U);

    uint8_t *enc_buf = (uint8_t *)malloc(enc_len);
    uint8_t *bnk_buf = (uint8_t *)malloc(bnk_len);
    assert(fread(enc_buf, 1, enc_len, fe) == enc_len);
    assert(fread(bnk_buf, 1, bnk_len, fb) == bnk_len);
    fclose(fe);
    fclose(fb);

    /* Plant Bank B header at seq = max(2, bnk_seq - 1) at 0x07C000 so `make BANK_SEQ=N test`
     * verifies byte-exact Bank-A header + ENC match for any BANK_SEQ >= 3, and snapshot Bank B
     * to verify 0 touches. */
    uint8_t bnk_hdr_dec[32];
    memcpy(bnk_hdr_dec, bnk_buf, 32U);
    cfw_ota_xor32_ffff(bnk_hdr_dec);
    uint16_t bnk_seq     = (uint16_t)(bnk_hdr_dec[6] | ((uint16_t)bnk_hdr_dec[7] << 8));
    uint16_t plant_b_seq = (bnk_seq > 3U) ? (uint16_t)(bnk_seq - 1U) : 2U;
    uint8_t bank_b_hdr[32];
    cfw_ota_build_bank_header(0xBEEFU, 0x5B000U, plant_b_seq, bank_b_hdr);
    memcpy(&g_mock_flash[CFW_OTA_BANK_B_HDR_ADDR], bank_b_hdr, 32U);
    uint8_t bank_b_copy[32];
    memcpy(bank_b_copy, &g_mock_flash[CFW_OTA_BANK_B_HDR_ADDR], 32U);

    cfw_ota_init(0x07C020U);
    uint16_t exp_crc = chip_crc16(enc_buf, enc_len);
    assert(cfw_ota_begin(enc_len, exp_crc) == (uint8_t)CFW_OTA_OK);

    /* Stream in 20B BLE FF12-sized chunks */
    uint32_t pos = 0U;
    while (pos < enc_len) {
        uint16_t clen = ((enc_len - pos) > 20U) ? 20U : (uint16_t)(enc_len - pos);
        uint8_t  ack = 0U;
        uint32_t woff = 0U;
        assert(cfw_ota_write_chunk(&enc_buf[pos], clen, &ack, &woff) == (uint8_t)CFW_OTA_OK);
        pos += clen;
    }

    /* Before finalize(), 0x003000..0x00301F MUST still be 0xFF (unbootable safety invariant!) */
    for (uint32_t i = 0U; i < 32U; i++) {
        assert(g_mock_flash[CFW_OTA_BANK_A_HDR_ADDR + i] == 0xFFU);
    }

    /* Finalize verifies full readback CRC-16 and writes seq=3 0xFE7F header @ 0x003000! */
    assert(cfw_ota_finalize() == (uint8_t)CFW_OTA_OK);

    /* Written Bank A (32B header + ENC) must match pack_chitu.py _bankA.bin BYTE-FOR-BYTE! */
    assert(memcmp(&g_mock_flash[CFW_OTA_BANK_A_HDR_ADDR], bnk_buf, bnk_len) == 0);
    /* Bank B header & entire Bank B region must be 100% untouched! */
    assert(memcmp(&g_mock_flash[CFW_OTA_BANK_B_HDR_ADDR], bank_b_copy, 32U) == 0);
    for (uint32_t a = 0x07C020U; a < 0x0D8000U; a++) assert(g_mock_flash[a] == 0x5AU);

    free(enc_buf);
    free(bnk_buf);
    printf("[PASS] M3.4 Safe OTA (Bank-B Guard + 192B Preflight + Bit-Exact _bankA.bin Match)\n");
}

static void test_dual_edr_bond_and_xbox_02e0(void)
{
    /* 1. Dual-profile bt_bond_store: independent Switch (is_xbox=0) & Xbox (is_xbox=1) EDR MACs */
    memset(g_mock_flash, 0xC3U, sizeof(g_mock_flash));
    bt_bond_slot_t slots[BT_BOND_MAX_SLOTS];
    memset(slots, 0, sizeof(slots));
    assert(bt_bond_store_init(slots, BT_BOND_MAX_SLOTS) == 0);

    const uint8_t sw_mac[6] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U };
    const uint8_t xb_mac[6] = { 0xAAU, 0xBBU, 0xCCU, 0xDDU, 0xEEU, 0x01U };
    assert(bt_bond_store_set_last_edr_ex(0U, sw_mac) == 1);
    assert(bt_bond_store_set_last_edr_ex(1U, xb_mac) == 1);
    slots[0].id = 15U; slots[0].len = 4U; slots[0].data[0] = 0x55U;
    assert(bt_bond_store_save(slots, BT_BOND_MAX_SLOTS) == 0);
    assert_sacred_regions_untouched(0xC3U);

    memset(slots, 0, sizeof(slots));
    assert(bt_bond_store_init(slots, BT_BOND_MAX_SLOTS) == 0);
    uint8_t out_sw[6] = {0}, out_xb[6] = {0};
    assert(bt_bond_store_get_last_edr_ex(0U, out_sw) == 1 && memcmp(out_sw, sw_mac, 6U) == 0);
    assert(bt_bond_store_get_last_edr_ex(1U, out_xb) == 1 && memcmp(out_xb, xb_mac, 6U) == 0);

    /* Clearing Xbox EDR bond leaves Switch EDR bond intact */
    bt_bond_store_clear_last_edr_ex(1U);
    assert(bt_bond_store_save(slots, BT_BOND_MAX_SLOTS) == 0);
    assert(bt_bond_store_init(slots, BT_BOND_MAX_SLOTS) == 0);
    assert(bt_bond_store_get_last_edr_ex(0U, out_sw) == 1 && memcmp(out_sw, sw_mac, 6U) == 0);
    assert(bt_bond_store_get_last_edr_ex(1U, out_xb) == 0);

    /* 2. Classic BT Xbox Wireless Controller (045E:02E0) SDP & HID Reports */
    uint16_t hid_len = 0U, pnp_len = 0U;
    const uint8_t *hid_rec = bt_edr_xbox_get_sdp_hid_record(&hid_len);
    const uint8_t *pnp_rec = bt_edr_xbox_get_sdp_pnp_record(&pnp_len);
    assert(hid_rec != NULL && hid_len == 548U);
    assert(hid_rec[0] == 0x36U && (((uint16_t)hid_rec[1] << 8) | hid_rec[2]) + 5U == hid_len);
    assert(pnp_rec != NULL && pnp_len == 72U);
    assert(pnp_rec[0] == 0x36U && (((uint16_t)pnp_rec[1] << 8) | pnp_rec[2]) + 5U == pnp_len);
    /* PnP VID=0x045E, PID=0x02E0 (consistent across all SDP queries) */
    assert(pnp_rec[45] == 0x04U && pnp_rec[46] == 0x5EU && pnp_rec[51] == 0x02U && pnp_rec[52] == 0xE0U);

    gp_state_t gs;
    memset(&gs, 0, sizeof(gs));
    gs.lx = 0; gs.ly = 32767; gs.rx = -32768; gs.ry = -32768;
    gs.lt = 1023U; gs.rt = 512U; gs.dpad = 2U; /* Right -> Hat=3 */
    gs.buttons = GP_BTN_B | GP_BTN_X | GP_BTN_L | GP_BTN_PLUS | GP_BTN_RS | GP_BTN_HOME;

    uint8_t rpt1[BT_EDR_XBOX_RPT1_PKT_LEN];
    bt_edr_xbox_build_rpt1(&gs, rpt1);
    assert(rpt1[0] == 0xA1U && rpt1[1] == 0x01U);
    assert(((uint16_t)rpt1[2] | ((uint16_t)rpt1[3] << 8)) == 32768U); /* Center LX */
    assert(((uint16_t)rpt1[4] | ((uint16_t)rpt1[5] << 8)) == 0U);     /* Stick Up -> HID Y=0 */
    assert(((uint16_t)rpt1[6] | ((uint16_t)rpt1[7] << 8)) == 0U);     /* Left RX -> 0 */
    assert(((uint16_t)rpt1[8] | ((uint16_t)rpt1[9] << 8)) == 65535U); /* Stick Down -> HID Y=65535 */
    assert(((uint16_t)rpt1[10] | ((uint16_t)rpt1[11] << 8)) == 1023U);
    assert(((uint16_t)rpt1[12] | ((uint16_t)rpt1[13] << 8)) == 512U);
    assert(rpt1[14] == 3U);
    uint16_t b10 = (uint16_t)rpt1[15] | ((uint16_t)rpt1[16] << 8);
    /* A(bit0=GP_BTN_B), Y(bit3=GP_BTN_X), LB(bit4), Menu(bit7), RS(bit9) */
    assert(b10 == ((1U << 0) | (1U << 3) | (1U << 4) | (1U << 7) | (1U << 9)));

    uint8_t rpt2[BT_EDR_XBOX_RPT2_PKT_LEN], rpt4[BT_EDR_XBOX_RPT4_PKT_LEN];
    bt_edr_xbox_build_rpt2_guide(&gs, rpt2);
    assert(rpt2[0] == 0xA1U && rpt2[1] == 0x02U && rpt2[2] == 0x01U);
    bt_edr_xbox_build_rpt4_battery(85U, 1U, rpt4);
    assert(rpt4[0] == 0xA1U && rpt4[1] == 0x04U && rpt4[2] == 0x9BU);
    bt_edr_xbox_build_rpt4_battery(85U, 0U, rpt4);
    assert(rpt4[0] == 0xA1U && rpt4[1] == 0x04U && rpt4[2] == 0x8BU);

    uint8_t out_rumble[10] = { 0xA2U, 0x03U, 0x03U, 0U, 0U, 100U, 50U, 25U, 0U, 1U };
    uint8_t rl = 0U, rr = 0U, rlt = 0U, rrt = 0U;
    uint32_t rdur = 0U;
    assert(bt_edr_xbox_parse_output(out_rumble, 10U, &rl, &rr, &rlt, &rrt, &rdur) == 1);
    assert(rl == 255U && rr >= 127U && rlt == 0U && rrt == 0U && rdur == 500U);

    /* Control-channel SET_REPORT (0x52) must also parse identically */
    uint8_t out_rumble_ctrl[10] = { 0x52U, 0x03U, 0x03U, 0U, 0U, 50U, 100U, 10U, 0U, 1U };
    assert(bt_edr_xbox_parse_output(out_rumble_ctrl, 10U, &rl, &rr, &rlt, &rrt, &rdur) == 1);
    assert(rl >= 127U && rr == 255U && rdur == 200U);

    printf("[PASS] Dual-Profile Bond Store & Classic BT Xbox 045E:02E0 SDP/HID Reports\n");
}

static void test_stock022_parity_extensions(void)
{
    /* 1. Dynamic poll_rate_hz via 0x84/08 & 0x84/09 + consume_poll_rate handoff */
    bt_ble_kr_on_connect(0x0040U);
    uint8_t ccc_on[2] = { 0x01U, 0x00U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0, 0, ccc_on, 2U);
    uint16_t polled_hz = 0U;
    (void)bt_ble_kr_consume_poll_rate(&polled_hz);

    uint8_t set_500[7] = { 0x07U, 0x84U, 0x08U, 0x03U, 0x01U, 0xF4U, 0x31U }; /* 500 Hz */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0, 0, set_500, sizeof(set_500));
    assert(bt_ble_kr_consume_poll_rate(&polled_hz) == 1 && polled_hz == 500U);
    assert(bt_ble_kr_consume_poll_rate(&polled_hz) == 0);
    uint8_t set_1000[7] = { 0x07U, 0x84U, 0x08U, 0x03U, 0x03U, 0xE8U, 0x32U }; /* 1000 Hz */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0, 0, set_1000, sizeof(set_1000));
    assert(bt_ble_kr_consume_poll_rate(&polled_hz) == 1 && polled_hz == 1000U);

    /* 2. Switch Subcmd 0x38 Set HOME Light -> home_led_on toggle & reset clear */
    switch1_proto_t sw;
    switch1_proto_init(&sw, 1U);
    assert(sw.home_led_on == 0U);
    gp_state_t gs;
    memset(&gs, 0, sizeof(gs));
    uint8_t cmd38_on[16]  = { 0x01U, 0,0,0,0,0,0,0,0,0, 0x38U, 0x01U, 0xF0U, 0xF0U, 0x00U, 0x00U };
    uint8_t cmd38_off[16] = { 0x01U, 0,0,0,0,0,0,0,0,0, 0x38U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U };
    uint8_t rep[64];
    assert(switch1_proto_handle_output(&sw, &gs, cmd38_on, sizeof(cmd38_on), rep, sizeof(rep)) == 1);
    assert(rep[13] == 0x80U && rep[14] == 0x38U && sw.home_led_on == 1U);
    assert(switch1_proto_handle_output(&sw, &gs, cmd38_off, sizeof(cmd38_off), rep, sizeof(rep)) == 1);
    assert(sw.home_led_on == 0U);
    assert(switch1_proto_handle_output(&sw, &gs, cmd38_on, sizeof(cmd38_on), rep, sizeof(rep)) == 1);
    assert(sw.home_led_on == 1U);
    switch1_proto_init(&sw, 1U);
    assert(sw.home_led_on == 0U);

    /* 3. Unsolicited BLE push events: 0x43 (IMU cal), 0x57 (Stick cal), 0x31 (Battery/Charge) */
    g_cap_cnt = 0U;
    uint8_t cal_imu_start[5] = { 0x05U, 0x41U, 0x01U, 0x00U, 0x40U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0, 0, cal_imu_start, sizeof(cal_imu_start));
    kr_cal_cmd_t cc = KR_CAL_CMD_NONE;
    assert(bt_ble_kr_consume_cal_cmd(&cc) == 1 && cc == KR_CAL_IMU_START);
    g_cap_cnt = 0U;
    bt_ble_kr_notify_imu_cal_done(1);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 6U
           && g_cap_pkts[0].data[1] == 0x43U && g_cap_pkts[0].data[2] == 0x01U
           && g_cap_pkts[0].data[4] == 0x01U);

    uint8_t cal_stk_start[5] = { 0x05U, 0x41U, 0x02U, 0x00U, 0x41U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0, 0, cal_stk_start, sizeof(cal_stk_start));
    assert(bt_ble_kr_consume_cal_cmd(&cc) == 1 && cc == KR_CAL_STICK_START);
    g_cap_cnt = 0U;
    bt_ble_kr_notify_stick_cal_done(1);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 7U
           && g_cap_pkts[0].data[1] == 0x57U && g_cap_pkts[0].data[2] == 0x02U
           && g_cap_pkts[0].data[4] == 0x01U);

    /* Battery push: initial connect seeds baseline silently (no mid-handshake 0x31!),
     * small 2% drift suppressed -> >=5% drop or charge edge pushes */
    g_cap_cnt = 0U;
    bt_ble_kr_set_battery(80U, 0U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 0U);
    bt_ble_kr_set_battery(78U, 0U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 0U);
    bt_ble_kr_set_battery(75U, 0U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x31U && g_cap_pkts[0].data[5] == 75U);
    g_cap_cnt = 0U;
    bt_ble_kr_set_battery(75U, 1U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x31U && g_cap_pkts[0].data[3] == 1U);

    /* 4. Bidirectional USB `kr` tunnel (works with BLE completely disconnected!) */
    bt_ble_kr_on_disconnect();
    bt_ble_kr_reset_usb_tunnel();
    uint8_t usb_q84[5] = { 0x05U, 0x84U, 0x01U, 0x01U, 0x77U };
    bt_ble_kr_process_usb_packet(usb_q84, sizeof(usb_q84));
    uint8_t ursp[20];
    uint8_t ulen = 0U;
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1);
    assert(ulen == 18U && ursp[1] == 0x84U && ursp[2] == 0x01U && ursp[17] == 0x77U);
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 0);

    /* Multi-chunk 11-page 0x77/08 profile dump over USB `kr` tunnel */
    uint8_t usb_q77[5] = { 0x05U, 0x77U, 0x08U, 0x01U, 0x88U };
    bt_ble_kr_process_usb_packet(usb_q77, sizeof(usb_q77));
    uint32_t usb_pages = 0U;
    while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
        assert(ulen >= 6U && ursp[1] == 0x77U && ursp[2] == 0x08U);
        usb_pages++;
    }
    assert(usb_pages == 11U);
    bt_ble_kr_reset_usb_tunnel();

    /* 5. Stock 0.22 per-chip IMU PCB orientation normalization (chip_id 1/13/19/21/22) */
    {
        int16_t s1[6]  = { 100, -200, 4096, 10, -20, 30 };
        hw_imu_normalize_axes(1U, s1);   /* LSM330TR: ax'=-ay, ay'=ax, gx'=-gy, gy'=gx */
        assert(s1[0] == 200 && s1[1] == 100 && s1[2] == 4096
               && s1[3] == 20 && s1[4] == 10 && s1[5] == 30);

        int16_t s13[6] = { -32768, -32768, 4096, 50, -32768, -60 };
        hw_imu_normalize_axes(13U, s13); /* BMI160: saturates -(-32768) -> 32767 */
        assert(s13[0] == 32767 && s13[1] == -32768 && s13[2] == 4096
               && s13[3] == 32767 && s13[4] == 50 && s13[5] == -60);

        int16_t s19[6] = { 100, -200, 4096, 10, -20, 30 };
        hw_imu_normalize_axes(19U, s19); /* LSM6DS0: ax'=ay, ay'=-ax, gx'=gy, gy'=-gx */
        assert(s19[0] == -200 && s19[1] == -100 && s19[2] == 4096
               && s19[3] == -20 && s19[4] == -10 && s19[5] == 30);

        int16_t s21[6] = { 100, -200, 4096, 10, -20, 30 };
        hw_imu_normalize_axes(21U, s21); /* LSM6DSV16: swap accel X <-> Z */
        assert(s21[0] == 4096 && s21[1] == -200 && s21[2] == 100
               && s21[3] == 10 && s21[4] == -20 && s21[5] == 30);

        int16_t s22[6] = { 100, -200, 4096, 10, -20, 30 };
        hw_imu_normalize_axes(22U, s22); /* SC7I22: identity */
        assert(s22[0] == 100 && s22[1] == -200 && s22[2] == 4096
               && s22[3] == 10 && s22[4] == -20 && s22[5] == 30);

        /* 22-chip gyro sensitivity scaling to Switch Pro standard 14.2857 LSB/dps */
        assert(hw_imu_scale_gyro(14U, 1000) == 901);   /* QMI8658:  1000 * 230 / 255 = 901 */
        assert(hw_imu_scale_gyro(13U, 1000) == 878);   /* BMI160:   1000 * 224 / 255 = 878 */
        assert(hw_imu_scale_gyro(16U, 1000) == 996);   /* LSM6DS3:  1000 * 254 / 255 = 996 */
        assert(hw_imu_scale_gyro(2U, -1000) == -886);  /* ICM20600: -1000 * 226 / 255 = -886 */

        /* 90-deg CCW Switch Pro 0x30 IMU frame & 0x8026 user IMU cal */
        switch1_proto_t sw_imu;
        memset(&sw_imu, 0, sizeof(sw_imu));
        switch1_proto_init(&sw_imu, 0U);
        sw_imu.imu_enabled = 1U;

        gp_state_t gst;
        memset(&gst, 0, sizeof(gst));
        gst.imu_seq     = 42U;
        gst.imu_ring[0] = (gp_imu_sample_t){  100,  200, 4096,  300, -400,  500 };
        gst.imu_ring[1] = (gp_imu_sample_t){ -150,  250, 4090, -350,  450, -550 };
        gst.imu_ring[2] = (gp_imu_sample_t){ -32768, 0,  4096, -32768, 10,   20 };

        uint8_t r30[SWITCH1_REPORT30_LEN];
        switch1_proto_build_report30(&sw_imu, &gst, r30, sizeof(r30));
        assert(r30[0] == 0x30U && r30[1] == 42U);
        /* Sample 0: sw_ax=+ay(200), sw_ay=-ax(-100), sw_az=+az(4096), sw_gx=+gy(-400), sw_gy=-gx(-300), sw_gz=+gz(500) */
        assert((int16_t)(r30[13] | (r30[14] << 8)) ==  200);
        assert((int16_t)(r30[15] | (r30[16] << 8)) == -100);
        assert((int16_t)(r30[17] | (r30[18] << 8)) ==  4096);
        assert((int16_t)(r30[19] | (r30[20] << 8)) == -400);
        assert((int16_t)(r30[21] | (r30[22] << 8)) == -300);
        assert((int16_t)(r30[23] | (r30[24] << 8)) ==  500);
        /* Sample 2 saturation guard: -(-32768) -> +32767 */
        assert((int16_t)(r30[39] | (r30[40] << 8)) == 32767);
        assert((int16_t)(r30[45] | (r30[46] << 8)) == 32767);

        /* Switch System Settings user IMU cal @0x8026: default FF..FF -> writable via Subcmd 0x11 */
        uint8_t rd_8026[16] = { 0x01U, 1U, 0,0,0,0,0,0,0,0, 0x10U, 0x26U, 0x80U, 0x00U, 0x00U, 26U };
        uint8_t ack21[64];
        assert(switch1_proto_handle_output(&sw_imu, &gst, rd_8026, 16U, ack21, 64U) == 1);
        assert(ack21[13] == 0x90U && ack21[14] == 0x10U && ack21[20] == 0xFFU && ack21[21] == 0xFFU);

        uint8_t wr_8026[20] = { 0x01U, 2U, 0,0,0,0,0,0,0,0, 0x11U, 0x26U, 0x80U, 0x00U, 0x00U, 4U,
                                0xB2U, 0xA1U, 0x12U, 0x34U };
        assert(switch1_proto_handle_output(&sw_imu, &gst, wr_8026, 20U, ack21, 64U) == 1);
        assert(switch1_proto_handle_output(&sw_imu, &gst, rd_8026, 16U, ack21, 64U) == 1);
        assert(ack21[20] == 0xB2U && ack21[21] == 0xA1U && ack21[22] == 0x12U && ack21[23] == 0x34U);

        /* Zero-initialized .bss switch1_proto_t must NEVER trigger phantom Subcmd 0x06 HCI sleep */
        switch1_proto_t sw_bss;
        memset(&sw_bss, 0, sizeof(sw_bss));
        uint8_t hci_req = 0xAAU;
        assert(switch1_proto_consume_hci_state(&sw_bss, &hci_req) == 0);
        assert(hci_req == 0xAAU);
        uint8_t sub06_sleep[12] = { 0x01U, 3U, 0,0,0,0,0,0,0,0, 0x06U, 0x00U };
        assert(switch1_proto_handle_output(&sw_bss, &gst, sub06_sleep, 12U, ack21, 64U) == 1);
        assert(ack21[13] == 0x80U && ack21[14] == 0x06U);
        assert(switch1_proto_consume_hci_state(&sw_bss, &hci_req) == 1 && hci_req == 0x00U);
        assert(switch1_proto_consume_hci_state(&sw_bss, &hci_req) == 0);
    }

    printf("[PASS] Stock 0.22 Parity (1000Hz Poll, Switch 0x38 HOME LED, 0x43/0x57/0x31 Push, USB kr Tunnel, IMU Axis Norm)\n");
}

static void test_charging_dock_022_parity(void)
{
    /* 1. PA0 GPIO hardware config: floating digital input (DIE=1, DIR=1, PU=0, PD=0) */
    memset(&g_mock_porta, 0, sizeof(g_mock_porta));
    memset(&g_mock_portb, 0, sizeof(g_mock_portb));
    g_mock_porta.PU = 1U;
    g_mock_porta.PD = 1U;
    hw_input_init();
    assert((g_mock_porta.DIE & 1U) == 1U && (g_mock_porta.DIR & 1U) == 1U);
    assert((g_mock_porta.PU  & 1U) == 0U && (g_mock_porta.PD  & 1U) == 0U);

    /* 2. Mobapad `kr` 0x84/0A (SetChargingDockReq) & 0x84/0B (Query) & 0x55:
     *    0x01 = ON; 0x02 (App OFF) & 0x00 MUST BOTH disable dock_wake! */
    cfw_cfg_reset_defaults(0);
    bt_ble_kr_sync_from_cfg();
    bt_ble_kr_on_connect(0x0040U);
    uint8_t ccc_on[2] = { 0x01U, 0x00U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

    g_cap_cnt = 0U;
    uint8_t dock_off2[6] = { 0x06U, 0x84U, 0x0AU, 0x00U, 0x02U, 0x51U }; /* App OFF = 0x02 */
    uint8_t dock_qry[5]  = { 0x05U, 0x84U, 0x0BU, 0x00U, 0x52U };
    uint8_t q55[4]       = { 0x04U, 0x55U, 0x00U, 0x53U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, dock_off2, sizeof(dock_off2));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, dock_qry,  sizeof(dock_qry));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q55,       sizeof(q55));
    assert(cfw_cfg_get()->dock_wake == 0U);
    assert(g_cap_cnt == 3U);
    assert(g_cap_pkts[1].data[1] == 0x84U && g_cap_pkts[1].data[2] == 0x0BU && g_cap_pkts[1].data[4] == 0x00U);
    assert(g_cap_pkts[2].data[1] == 0x55U && g_cap_pkts[2].data[3] == 0x02U);

    g_cap_cnt = 0U;
    uint8_t dock_on[6] = { 0x06U, 0x84U, 0x0AU, 0x00U, 0x01U, 0x54U }; /* ON = 0x01 */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, dock_on,  sizeof(dock_on));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, dock_qry, sizeof(dock_qry));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q55,      sizeof(q55));
    assert(cfw_cfg_get()->dock_wake == 1U);
    assert(g_cap_pkts[1].data[4] == 0x01U && g_cap_pkts[2].data[3] == 0x01U);

    uint8_t dock_off0[6] = { 0x06U, 0x84U, 0x0AU, 0x00U, 0x00U, 0x55U }; /* OFF = 0x00 */
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, dock_off0, sizeof(dock_off0));
    assert(cfw_cfg_get()->dock_wake == 0U);

    /* 3. Charging Dock Auto-Standby / Lift-Off Wake FSM */
    hw_dock_t dk;
    hw_dock_init(&dk, 0U);
    hw_dock_in_t di = { .vbus_stable = 1U, .pa0_usb_vbus = 1U, .usb_active = 0U,
                        .dock_wake_en = 1U, .is_off_switch = 0U };
    /* USB-C cable (PA0=1) NEVER docks even after 1s */
    assert(hw_dock_tick(&dk, 0U,    &di) == HW_DOCK_EV_NONE);
    assert(hw_dock_tick(&dk, 1000U, &di) == HW_DOCK_EV_NONE);
    assert(dk.docked == 0U && dk.dock_standby == 0U);

    /* Active USB data session guard blocks false dock even if PA0=0 */
    di.pa0_usb_vbus = 0U; di.usb_active = 1U;
    assert(hw_dock_tick(&dk, 1200U, &di) == HW_DOCK_EV_NONE);
    assert(hw_dock_tick(&dk, 1600U, &di) == HW_DOCK_EV_NONE);
    assert(dk.docked == 0U && dk.dock_standby == 0U);

    /* Seated on dock (PB5=1, PA0=0, !USB, dock_wake=1): debounces 200ms then enters standby */
    di.usb_active = 0U;
    assert(hw_dock_tick(&dk, 2000U, &di) == HW_DOCK_EV_NONE);
    assert(hw_dock_tick(&dk, 2150U, &di) == HW_DOCK_EV_NONE);
    assert(dk.docked == 0U);
    assert(hw_dock_tick(&dk, 2200U, &di) == HW_DOCK_EV_ENTER_STANDBY);
    assert(dk.docked == 1U && dk.dock_standby == 1U && dk.was_docked_active == 1U && dk.enter_cnt == 1U);
    /* Steady on dock -> no repeated events */
    assert(hw_dock_tick(&dk, 2500U, &di) == HW_DOCK_EV_NONE);

    /* Lifted off dock in NS/PC mode (VBUS drops 1->0) -> instant LEAVE_WAKE + undocked */
    di.vbus_stable = 0U;
    assert(hw_dock_tick(&dk, 2700U, &di) == HW_DOCK_EV_LEAVE_WAKE);
    assert(dk.docked == 0U && dk.dock_standby == 0U && dk.was_docked_active == 0U && dk.wake_cnt == 1U);

    /* Seated on dock in OFF switch -> lifted off -> NO wake event (lets P33 sleep cleanly) */
    di.vbus_stable = 1U; di.is_off_switch = 1U;
    assert(hw_dock_tick(&dk, 3000U, &di) == HW_DOCK_EV_NONE);
    assert(hw_dock_tick(&dk, 3200U, &di) == HW_DOCK_EV_ENTER_STANDBY);
    di.vbus_stable = 0U;
    assert(hw_dock_tick(&dk, 3400U, &di) == HW_DOCK_EV_NONE);
    assert(dk.docked == 0U && dk.dock_standby == 0U && dk.wake_cnt == 1U);

    /* Seated on dock with dock_wake=0 -> PA8 strip active (docked=1), NO standby */
    di.vbus_stable = 1U; di.is_off_switch = 0U; di.dock_wake_en = 0U;
    assert(hw_dock_tick(&dk, 4000U, &di) == HW_DOCK_EV_NONE);
    assert(hw_dock_tick(&dk, 4200U, &di) == HW_DOCK_EV_NONE);
    assert(dk.docked == 1U && dk.dock_standby == 0U);

    /* Toggling dock_wake 0->1 then 1->0 while seated on dock */
    di.dock_wake_en = 1U;
    assert(hw_dock_tick(&dk, 4400U, &di) == HW_DOCK_EV_ENTER_STANDBY);
    assert(dk.docked == 1U && dk.dock_standby == 1U);
    di.dock_wake_en = 0U;
    assert(hw_dock_tick(&dk, 4600U, &di) == HW_DOCK_EV_LEAVE_WAKE);
    assert(dk.docked == 1U && dk.dock_standby == 0U && dk.wake_cnt == 2U);

    /* 4. Dock-Standby Tier 6 LOGO (Red charging / OFF full) + PA8 Strip Modes 0..4 + Blank on Undock */
    cfw_cfg_reset_defaults(0);
    hw_led_init(96U);
    hw_led_input_t li;
    hw_led_status_t ls;
    memset(&li, 0, sizeof(li));
    li.mode         = (uint8_t)HW_LED_MODE_SWITCH1;
    li.docked       = 1U;
    li.dock_standby = 1U;
    li.charging     = 1U;
    li.charge_full  = 0U;

    /* Mode 0: Solid Cyan (0x00, 0xC8, 0x64) @ 50% -> (0, 100, 50) across all 5 LEDs + Tier 6 Red LOGO */
    uint8_t set_col[10] = { 0x0AU, 0x4EU, 0x01U, 0x06U, 0x00U, 0x00U, 0x00U, 0xC8U, 0x64U, 0x60U };
    uint8_t set_eff[11] = { 0x0BU, 0x4FU, 0x01U, 0x06U, 0x00U, 0x01U, 50U, 40U, 0U, 0U, 0x61U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_col, sizeof(set_col));
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_eff, sizeof(set_eff));
    hw_led_tick(5000U, &li);
    hw_led_get_status(&ls);
    assert(ls.active_tier == 6U && ls.cur_r == 0xC0U && ls.cur_g == 0x00U && ls.cur_b == 0x00U && ls.cur_p4_mask == 0x00U);
    assert(ls.strip_active == 1U);
    for (uint32_t i = 0U; i < 5U; i++) {
        assert(ls.strip_rgb[i][0] == 0U && ls.strip_rgb[i][1] == 100U && ls.strip_rgb[i][2] == 50U);
    }

    /* Full charge in dock_standby -> Tier 6 LOGO OFF while PA8 strip stays lit */
    li.charging = 0U; li.charge_full = 1U;
    hw_led_tick(5050U, &li);
    hw_led_get_status(&ls);
    assert(ls.active_tier == 6U && ls.cur_r == 0U && ls.cur_g == 0U && ls.cur_b == 0U && ls.strip_active == 1U);

    /* Unplugged OFF-switch hold (off_charge=1, charging=0, charge_full=0) -> LOGO OFF (no red flash) */
    {
        hw_led_input_t off_li = li;
        off_li.docked       = 0U;
        off_li.dock_standby = 0U;
        off_li.off_charge   = 1U;
        off_li.charging     = 0U;
        off_li.charge_full  = 0U;
        hw_led_tick(5060U, &off_li);
        hw_led_get_status(&ls);
        assert(ls.active_tier == 6U && ls.cur_r == 0U && ls.cur_g == 0U && ls.cur_b == 0U && ls.cur_p4_mask == 0U);
        /* Plugged OFF-charge (charging=1, charge_full=0) -> Solid Red charging LOGO */
        off_li.charging = 1U;
        hw_led_tick(5070U, &off_li);
        hw_led_get_status(&ls);
        assert(ls.active_tier == 6U && ls.cur_r == 0xC0U && ls.cur_g == 0U && ls.cur_b == 0U && ls.cur_p4_mask == 0U);
    }
    /* Restore dock_standby state for Mode 1..4 strip checks below */
    hw_led_tick(5080U, &li);

    /* Mode 1: Single-Color Breathing dims smoothly across ticks */
    cfw_cfg_mut()->strip.eff_type = 1U;
    cfw_cfg_mut()->strip.speed    = 80U;
    hw_led_tick(5100U, &li);
    hw_led_get_status(&ls);
    uint8_t b0 = ls.strip_rgb[0][1];
    hw_led_tick(5150U, &li);
    hw_led_get_status(&ls);
    assert(ls.strip_rgb[0][1] < b0);

    /* Mode 2: Phased Rainbow Flow dir=0 vs dir=1 reverses 5-LED phase order */
    cfw_cfg_mut()->strip.eff_type = 2U;
    cfw_cfg_mut()->strip.eff_dir  = 0U;
    cfw_cfg_mut()->strip.bright   = 100U;
    hw_led_tick(5200U, &li);
    hw_led_get_status(&ls);
    uint8_t fwd_led0[3] = { ls.strip_rgb[0][0], ls.strip_rgb[0][1], ls.strip_rgb[0][2] };
    uint8_t fwd_led4[3] = { ls.strip_rgb[4][0], ls.strip_rgb[4][1], ls.strip_rgb[4][2] };
    assert(memcmp(fwd_led0, fwd_led4, 3U) != 0);

    cfw_cfg_mut()->strip.eff_dir = 1U;
    hw_led_tick(5250U, &li);
    hw_led_get_status(&ls);
    assert(memcmp(ls.strip_rgb[0], fwd_led4, 3U) == 0);
    assert(memcmp(ls.strip_rgb[4], fwd_led0, 3U) == 0);

    /* Mode 3: Synchronized 5-LED HSV Spectrum Cycle (all 5 LEDs identical, shifts hue on next tick) */
    cfw_cfg_mut()->strip.eff_type = 3U;
    cfw_cfg_mut()->strip.eff_dir  = 0U;
    hw_led_tick(5300U, &li);
    hw_led_get_status(&ls);
    for (uint32_t i = 1U; i < 5U; i++) {
        assert(memcmp(ls.strip_rgb[i], ls.strip_rgb[0], 3U) == 0);
    }
    uint8_t sync0[3] = { ls.strip_rgb[0][0], ls.strip_rgb[0][1], ls.strip_rgb[0][2] };
    hw_led_tick(5350U, &li);
    hw_led_get_status(&ls);
    assert(memcmp(ls.strip_rgb[0], sync0, 3U) != 0);

    /* Mode 4: Off -> all 5 LEDs zero */
    cfw_cfg_mut()->strip.eff_type = 4U;
    hw_led_tick(5400U, &li);
    hw_led_get_status(&ls);
    for (uint32_t i = 0U; i < 5U; i++) {
        assert(ls.strip_rgb[i][0] == 0U && ls.strip_rgb[i][1] == 0U && ls.strip_rgb[i][2] == 0U);
    }

    /* Undock -> single 15B zero blank TX, then zero subsequent PA8 traffic */
    cfw_cfg_mut()->strip.eff_type = 0U;
    hw_led_tick(5450U, &li);
    hw_led_get_status(&ls);
    uint32_t tx_before_undock = ls.strip_tx_cnt;
    li.docked = 0U; li.dock_standby = 0U;
    hw_led_tick(5500U, &li);
    hw_led_get_status(&ls);
    assert(ls.strip_active == 0U && ls.strip_tx_cnt == tx_before_undock + 1U);
    for (uint32_t i = 0U; i < 5U; i++) {
        assert(ls.strip_rgb[i][0] == 0U && ls.strip_rgb[i][1] == 0U && ls.strip_rgb[i][2] == 0U);
    }
    hw_led_tick(5550U, &li);
    hw_led_get_status(&ls);
    assert(ls.strip_tx_cnt == tx_before_undock + 1U);

    printf("[PASS] Charging Dock 0.22 Parity (PA0 Init, 0x84/0A-0B, Standby/Wake FSM, Tier-6 & PA8 Modes 0..4)\n");
}

static void test_usb_bt_arbitration(void)
{
    cfw_arb_t arb;
    cfw_arb_out_t out;
    cfw_arb_init(&arb);

    /* 1. Sliding NS -> OFF -> PC while plugged into a USB data host:
     *    OFF clears wired_debounced; landing on PC arms 1800 ms USB enum hold so
     *    no spurious BT reconnect fires while host finishes SET_CONFIGURATION. */
    cfw_arb_note_usb_attach(&arb, 1000U, 1U, 1U);
    cfw_arb_eval(&arb, 1000U, 1U, 1U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U && out.kick_game_bt == 0U);

    /* Passing through OFF (non-game USB) drops wired cleanly */
    cfw_arb_note_usb_attach(&arb, 1200U, 0U, 0U);
    cfw_arb_eval(&arb, 1200U, 1U, 0U, 0U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 0U && out.wired_suppress == 0U && out.kick_game_bt == 0U);

    /* Landing on PC attaches USB (usb_configured=0 for 600 ms while enumerating) */
    cfw_arb_note_usb_attach(&arb, 1400U, 1U, 1U);
    cfw_arb_eval(&arb, 1600U, 1U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 0U && out.wired_suppress == 1U && out.kick_game_bt == 0U);
    cfw_arb_eval(&arb, 2000U, 1U, 1U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U && out.kick_game_bt == 0U);

    /* 2. Late-arriving / stray BT game link while wired: continuous 600 ms kick guard */
    cfw_arb_eval(&arb, 2200U, 1U, 1U, 1U, 0U, 1U, 1U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U && out.kick_game_bt == 1U);
    cfw_arb_eval(&arb, 2400U, 1U, 1U, 1U, 0U, 1U, 1U, &out);
    assert(out.kick_game_bt == 0U); /* rate-limited */
    cfw_arb_eval(&arb, 2800U, 1U, 1U, 1U, 0U, 1U, 1U, &out);
    assert(out.kick_game_bt == 1U); /* re-kicked after 600 ms until link drops */
    cfw_arb_eval(&arb, 3000U, 1U, 1U, 1U, 0U, 0U, 0U, &out);
    assert(out.kick_game_bt == 0U);

    /* 3. Transient host USB bus reset (1000 ms < 2500 ms) keeps wired sticky */
    cfw_arb_eval(&arb, 4000U, 1U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U);
    cfw_arb_eval(&arb, 5000U, 1U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U);
    cfw_arb_eval(&arb, 5200U, 1U, 1U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 1U && out.wired_suppress == 1U);

    /* 4. USB unplug drops wired_suppress immediately (zero extra latency) */
    cfw_arb_eval(&arb, 6000U, 0U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 0U && out.wired_suppress == 0U && out.kick_game_bt == 0U);

    /* 5. Charge-only USB cable (VBUS=1, usb_configured=0 forever) falls back to BT at 1800 ms */
    cfw_arb_note_usb_attach(&arb, 7000U, 1U, 1U);
    cfw_arb_eval(&arb, 8600U, 1U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 0U && out.wired_suppress == 1U);
    cfw_arb_eval(&arb, 8800U, 1U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wired_act == 0U && out.wired_suppress == 0U && out.kick_game_bt == 0U);

    /* 6. Direct wireless profile slide (NS -> PC) while old EDR link is tearing down:
     *    waits while edr_busy=1, then fires retrigger_arb once ACL+HID finishes closing. */
    cfw_arb_note_switch_change(&arb, 10000U, 0U, 1U);
    cfw_arb_eval(&arb, 10050U, 0U, 0U, 1U, 0U, 1U, 1U, &out);
    assert(out.wait_edr_teardown == 1U && out.retrigger_arb == 0U);
    cfw_arb_eval(&arb, 10200U, 0U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wait_edr_teardown == 0U && out.retrigger_arb == 1U);
    /* Subsequent ticks are idle (one-shot retrigger) */
    cfw_arb_eval(&arb, 10400U, 0U, 0U, 1U, 0U, 0U, 0U, &out);
    assert(out.wait_edr_teardown == 0U && out.retrigger_arb == 0U);

    /* Defensive timeout: if edr_busy stalls >= 2000 ms, unblock automatically */
    cfw_arb_note_switch_change(&arb, 12000U, 0U, 1U);
    cfw_arb_eval(&arb, 13800U, 0U, 0U, 1U, 0U, 1U, 1U, &out);
    assert(out.wait_edr_teardown == 1U && out.retrigger_arb == 0U);
    cfw_arb_eval(&arb, 14000U, 0U, 0U, 1U, 0U, 1U, 1U, &out);
    assert(out.wait_edr_teardown == 0U && out.retrigger_arb == 1U);

    printf("[PASS] USB-vs-BT Arbitration (Switch-Slide Enum Grace, Stray BT Kick, Direct NS<->PC Reconnect, Bus Reset, Unplug & Charge-Only)\n");
}

static void test_switch_wake_helpers(void)
{
    /* 1. BR23 RF synthesizer channel mapping: even -> ch/2, odd -> ch/2 + 40 */
    assert(bt_sw_wake_chan_to_rf(0U)  == 0U);
    assert(bt_sw_wake_chan_to_rf(78U) == 39U);
    assert(bt_sw_wake_chan_to_rf(1U)  == 40U);
    assert(bt_sw_wake_chan_to_rf(77U) == 78U);

    /* 2. Inverted-BCH prefix transform: bytes 0..3 inverted, byte 4 preserved */
    uint8_t bch[5] = { 0x12U, 0x34U, 0x56U, 0x78U, 0x03U };
    bt_sw_wake_invert_bch(bch);
    assert(bch[0] == 0xEDU && bch[1] == 0xCBU && bch[2] == 0xA9U
           && bch[3] == 0x87U && bch[4] == 0x03U);

    /* 3. RX fine bit-offset alignment with 625 us slot wraparound & even/odd polarity */
    assert(bt_sw_wake_adjust_bitoff(83U) == 0U);
    assert(bt_sw_wake_adjust_bitoff(200U) == 117U);
    assert(bt_sw_wake_adjust_bitoff(0U) == 542U);
    assert(bt_sw_wake_adjust_bitoff(82U) == 624U);
    assert(bt_sw_wake_adjust_bitoff(0xFC00U | 100U) == 17U);

    uint16_t bo = 0U;
    uint8_t  mode = 0xFFU;
    /* Same slot (bo >= 83) -> invert RX slot LSB */
    bt_sw_wake_rx1_align(200U, 0x100U, &bo, &mode);
    assert(bo == 117U && mode == 1U);
    bt_sw_wake_rx1_align(200U, 0x101U, &bo, &mode);
    assert(bo == 117U && mode == 0U);
    /* Wrapped slot (bo < 83) -> preserve RX slot LSB */
    bt_sw_wake_rx1_align(10U, 0x100U, &bo, &mode);
    assert(bo == 552U && mode == 0U);
    bt_sw_wake_rx1_align(10U, 0x101U, &bo, &mode);
    assert(bo == 552U && mode == 1U);

    /* 4. 8-bit sum checksum of 6-byte local Pro Controller BD_ADDR (LE) */
    const uint8_t mac_a[6] = { 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U };
    assert(bt_sw_wake_mac_sum8(mac_a) == 0x15U);
    const uint8_t mac_b[6] = { 0xFFU, 0xFFU, 0x01U, 0x00U, 0x00U, 0x02U };
    assert(bt_sw_wake_mac_sum8(mac_b) == 0x01U);

    /* 5. Switch 1 console sleep/power-button disconnect decision matrix:
     *    - Fast HID teardown (<80ms) after Subcmd 0x06 0x00 -> sleep immediately
     *    - Remote HCI 0x13/0x15 after an active Switch HID session -> sleep immediately
     *    - Out-of-range 0x08, local disconnect, wake ACL (no HID), or Xbox profile -> stay awake */
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 0U, 0U, 0x00U, 0x00U) == 1);
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 1U, 0U, 0x13U, 0xFFU) == 1);
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 1U, 0U, 0x15U, 0xFFU) == 1);
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 1U, 0U, 0x08U, 0xFFU) == 0);
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 1U, 1U, 0x13U, 0xFFU) == 0);
    assert(bt_edr_switch1_should_sleep_on_disc(0U, 0U, 0U, 0x13U, 0xFFU) == 0);
    assert(bt_edr_switch1_should_sleep_on_disc(1U, 1U, 0U, 0x13U, 0xFFU) == 0);
    assert(bt_edr_switch1_should_sleep_on_disc(1U, 1U, 0U, 0x13U, 0x00U) == 0);

    /* 6. Clean boot LED blank leaves LOGO RGB at (0,0,0) */
    hw_led_blank_boot();
    {
        hw_led_status_t ls;
        hw_led_get_status(&ls);
        assert(ls.cur_r == 0U && ls.cur_g == 0U && ls.cur_b == 0U);
    }

    printf("[PASS] Switch 1 Sleep Remote Wake-Up & Power-Off Helpers (RF Chan Map, Inverted BCH, MAC Sum8, 625us Align, Sleep-on-Disc & Boot Blank)\n");
}

/* Clean-room reference decoder matching Mobapad App TestModeKeyEventRsp (40-bit bitmask -> App key IDs) */
static uint8_t decode_app_07_keys(const uint8_t pkt[17], uint8_t out_codes[32])
{
    static const struct { uint8_t bit; uint8_t app_code; } app_bit_map[] = {
        {  0U, KR_KEY_A       }, {  1U, KR_KEY_B       }, {  2U, KR_KEY_X       }, {  3U, KR_KEY_Y       },
        {  6U, KR_KEY_LEFT    }, {  7U, KR_KEY_RIGHT   }, {  8U, KR_KEY_UP      }, {  9U, KR_KEY_DOWN    },
        { 11U, KR_KEY_PLUS    }, { 12U, KR_KEY_L       }, { 13U, KR_KEY_ZL      }, { 14U, KR_KEY_L3      },
        { 15U, KR_KEY_R       }, { 16U, KR_KEY_ZR      }, { 17U, KR_KEY_R3      }, { 20U, KR_KEY_MINUS   },
        { 21U, KR_KEY_CAPTURE }, { 22U, KR_KEY_TURBO   }, { 23U, KR_KEY_HOME    },
        { 24U, KR_KEY_M1      }, { 25U, KR_KEY_M2      }, { 26U, KR_KEY_M3      },
    };
    uint64_t mask = ((uint64_t)pkt[6])
                  | ((uint64_t)pkt[7]  << 8)
                  | ((uint64_t)pkt[8]  << 16)
                  | ((uint64_t)pkt[9]  << 24)
                  | ((uint64_t)pkt[12] << 32);
    uint8_t cnt = 0U;
    for (uint32_t i = 0U; i < (sizeof(app_bit_map) / sizeof(app_bit_map[0])); i++) {
        if (mask & (1ULL << app_bit_map[i].bit)) {
            out_codes[cnt++] = app_bit_map[i].app_code;
        }
    }
    /* Reject any stray/unrecognized bits outside the known 22-button table */
    uint64_t known = 0ULL;
    for (uint32_t i = 0U; i < (sizeof(app_bit_map) / sizeof(app_bit_map[0])); i++) {
        known |= (1ULL << app_bit_map[i].bit);
    }
    assert((mask & ~known) == 0ULL);
    return cnt;
}

static void test_kr_app_parity_matrix(void)
{
    uint8_t pkt[17];
    uint8_t codes[32];

    /* 1. Neutral rest packet: sticks MUST be exact 0x80 (128) so App isEnd() returns true */
    gp_state_t st;
    memset(&st, 0, sizeof(st));
    st.dpad = 8U;
    bt_ble_kr_build_07_test_pkt(&st, &st, NULL, pkt);
    assert(pkt[0] == 0x11U && pkt[1] == 0x07U);
    assert(pkt[2] == 0x80U && pkt[3] == 0x80U && pkt[4] == 0x80U && pkt[5] == 0x80U);
    assert(pkt[6] == 0U && pkt[7] == 0U && pkt[8] == 0U && pkt[9] == 0U);
    assert(pkt[10] == 0U && pkt[11] == 0U && pkt[12] == 0U);
    assert(decode_app_07_keys(pkt, codes) == 0U);

    /* 2. Stick 4-axis extremes & Y-axis inversion (Up=+32767 -> 0x00, Down=-32768 -> 0xFF) */
    st.lx = -32768; st.ly =  32767; st.rx =  32767; st.ry = -32768;
    bt_ble_kr_build_07_test_pkt(&st, &st, NULL, pkt);
    assert(pkt[2] == 0x00U && pkt[3] == 0x00U && pkt[4] == 0xFFU && pkt[5] == 0xFFU);
    st.lx =  32767; st.ly = -32768; st.rx = -32768; st.ry =  32767;
    bt_ble_kr_build_07_test_pkt(&st, &st, NULL, pkt);
    assert(pkt[2] == 0xFFU && pkt[3] == 0xFFU && pkt[4] == 0x00U && pkt[5] == 0x00U);

    /* 3. Exhaustive 22-button single-bit golden matrix (every physical key -> exact unique App code) */
    static const struct {
        uint32_t btn;
        uint8_t  dpad;
        uint8_t  expected_kr;
        uint8_t  exp_l2;
        uint8_t  exp_r2;
    } k_matrix[22] = {
        { GP_BTN_A,       8U, KR_KEY_A,       0x00U, 0x00U },
        { GP_BTN_B,       8U, KR_KEY_B,       0x00U, 0x00U },
        { GP_BTN_X,       8U, KR_KEY_X,       0x00U, 0x00U },
        { GP_BTN_Y,       8U, KR_KEY_Y,       0x00U, 0x00U },
        { GP_BTN_L,       8U, KR_KEY_L,       0x00U, 0x00U },
        { GP_BTN_ZL,      8U, KR_KEY_ZL,      0xFFU, 0x00U },
        { GP_BTN_LS,      8U, KR_KEY_L3,      0x00U, 0x00U },
        { GP_BTN_R,       8U, KR_KEY_R,       0x00U, 0x00U },
        { GP_BTN_ZR,      8U, KR_KEY_ZR,      0x00U, 0xFFU },
        { GP_BTN_RS,      8U, KR_KEY_R3,      0x00U, 0x00U },
        { GP_BTN_MINUS,   8U, KR_KEY_MINUS,   0x00U, 0x00U },
        { GP_BTN_PLUS,    8U, KR_KEY_PLUS,    0x00U, 0x00U },
        { GP_BTN_CAPTURE, 8U, KR_KEY_CAPTURE, 0x00U, 0x00U },
        { GP_BTN_HOME,    8U, KR_KEY_HOME,    0x00U, 0x00U },
        { GP_BTN_CFG,     8U, KR_KEY_TURBO,   0x00U, 0x00U },
        { 0U,             6U, KR_KEY_LEFT,    0x00U, 0x00U },
        { 0U,             2U, KR_KEY_RIGHT,   0x00U, 0x00U },
        { 0U,             0U, KR_KEY_UP,      0x00U, 0x00U },
        { 0U,             4U, KR_KEY_DOWN,    0x00U, 0x00U },
        { GP_BTN_M1,      8U, KR_KEY_M1,      0x00U, 0x00U },
        { GP_BTN_M2,      8U, KR_KEY_M2,      0x00U, 0x00U },
        { GP_BTN_M3,      8U, KR_KEY_M3,      0x00U, 0x00U },
    };
    for (uint32_t i = 0U; i < 22U; i++) {
        memset(&st, 0, sizeof(st));
        st.buttons = k_matrix[i].btn;
        st.dpad    = k_matrix[i].dpad;
        bt_ble_kr_build_07_test_pkt(&st, &st, NULL, pkt);
        uint8_t n = decode_app_07_keys(pkt, codes);
        assert(n == 1U && codes[0] == k_matrix[i].expected_kr);
        assert(pkt[10] == k_matrix[i].exp_l2 && pkt[11] == k_matrix[i].exp_r2);
    }

    /* 4. Factory default M1(GL->B), M2(GR->A), and M3(Switch one-key sleep 5-step macro) end-to-end */
    cfw_cfg_reset_defaults(0);
    cfw_input_engine_reset_state();
    gp_state_t raw, out;
    memset(&raw, 0, sizeof(raw));
    raw.dpad = 8U;

    /* Default GL -> B (only B lights up, NOT raw GL) */
    raw.buttons = GP_BTN_M1;
    cfw_input_engine_tick(&raw, &out, 100U);
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_B);

    /* Default GR -> A (only A lights up, NOT raw GR) */
    raw.buttons = GP_BTN_M2;
    cfw_input_engine_tick(&raw, &out, 120U);
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_A);

    /* Default M3 short tap (press 200ms -> release 300ms): fires 5-step macro HOME -> D -> D -> R -> A */
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 150U);
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 200U);
    assert(out.buttons == 0U && out.dpad == 8U); /* Must NOT fire while held (protects 3s record hold) */
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 300U); /* Step 0: HOME hold 200ms */
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_HOME);
    cfw_input_engine_tick(&raw, &out, 500U); /* Step 0 gap starts (600ms) */
    assert(out.buttons == 0U && out.dpad == 8U);
    cfw_input_engine_tick(&raw, &out, 1100U); /* Step 1: DOWN hold 200ms */
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_DOWN);
    cfw_input_engine_tick(&raw, &out, 1300U); /* Step 1 gap (100ms) */
    cfw_input_engine_tick(&raw, &out, 1400U); /* Step 2: DOWN hold 200ms */
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_DOWN);
    cfw_input_engine_tick(&raw, &out, 1600U); /* Step 2 gap (100ms) */
    cfw_input_engine_tick(&raw, &out, 1700U); /* Step 3: RIGHT hold 200ms */
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_RIGHT);
    cfw_input_engine_tick(&raw, &out, 1900U); /* Step 3 gap (100ms) */
    cfw_input_engine_tick(&raw, &out, 2000U); /* Step 4: A hold 200ms */
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_A);
    cfw_input_engine_tick(&raw, &out, 2200U); /* Step 4 gap (100ms) */
    cfw_input_engine_tick(&raw, &out, 2300U); /* Done -> idle */
    assert(out.buttons == 0U && out.dpad == 8U);

    /* Default M3 3.0s hold -> enters on-controller macro recording WITHOUT firing HOME */
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 3000U);
    assert(out.buttons == 0U);
    cfw_input_engine_tick(&raw, &out, 6010U);
    cfw_input_status_t ist;
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL);
    assert(out.buttons == 0U);
    /* Cancel recording cleanly */
    raw.buttons = 0U;
    cfw_input_engine_tick(&raw, &out, 6050U);
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 6100U);
    cfw_input_get_status(&ist);
    assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);

    /* Unmapped GL/GR/M -> emit raw M1/M2/M3 bits in pkt[9] */
    (void)cfw_cfg_set_single_remap(KR_KEY_M1, KR_KEY_NONE);
    (void)cfw_cfg_set_single_remap(KR_KEY_M2, KR_KEY_NONE);
    cfw_cfg_mut()->macro[2].enabled = 0U;
    raw.buttons = GP_BTN_M1;
    cfw_input_engine_tick(&raw, &out, 7000U);
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_M1);
    raw.buttons = GP_BTN_M2;
    cfw_input_engine_tick(&raw, &out, 7020U);
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_M2);
    raw.buttons = GP_BTN_M3;
    cfw_input_engine_tick(&raw, &out, 7040U);
    bt_ble_kr_build_07_test_pkt(&out, &raw, cfw_cfg_get(), pkt);
    assert(decode_app_07_keys(pkt, codes) == 1U && codes[0] == KR_KEY_M3);

    /* 5. Live 0x07 streaming over BOTH BLE GATT and USB HID `kr` tunnel (`0x01 02` -> `0x07` -> `0x01 04`) */
    bt_ble_kr_on_connect(0x0040U);
    uint8_t ccc_on[2] = { 0x01U, 0x00U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
    uint8_t mode_test[4] = { 0x04U, 0x01U, 0x02U, 0x60U };
    uint8_t mode_norm[4] = { 0x04U, 0x01U, 0x04U, 0x61U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, mode_test, 4U);
    g_cap_cnt = 0U;
    memset(&st, 0, sizeof(st));
    st.dpad = 8U;
    st.buttons = GP_BTN_L | GP_BTN_PLUS;
    bt_ble_kr_tick(&st, &st, 8000U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 17U && g_cap_pkts[0].data[1] == 0x07U);
    assert(decode_app_07_keys(g_cap_pkts[0].data, codes) == 2U
           && codes[0] == KR_KEY_PLUS && codes[1] == KR_KEY_L);
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, mode_norm, 4U);
    g_cap_cnt = 0U;
    st.buttons = GP_BTN_R;
    bt_ble_kr_tick(&st, &st, 8200U);
    bt_ble_kr_run_in_btstack();
    assert(g_cap_cnt == 0U);

    /* USB HID `kr` tunnel 0x07 streaming with BLE disconnected */
    bt_ble_kr_on_disconnect();
    bt_ble_kr_reset_usb_tunnel();
    bt_ble_kr_process_usb_packet(mode_test, 4U);
    uint8_t ursp[20];
    uint8_t ulen = 0U;
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x01U);
    st.buttons = GP_BTN_CAPTURE | GP_BTN_MINUS;
    bt_ble_kr_tick(&st, &st, 9000U);
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ulen == 17U && ursp[1] == 0x07U);
    assert(decode_app_07_keys(ursp, codes) == 2U
           && codes[0] == KR_KEY_MINUS && codes[1] == KR_KEY_CAPTURE);
    bt_ble_kr_process_usb_packet(mode_norm, 4U);
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x01U);
    st.buttons = GP_BTN_X;
    bt_ble_kr_tick(&st, &st, 9200U);
    assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 0);
    bt_ble_kr_reset_usb_tunnel();

    printf("[PASS] Mobapad App kr Parity Matrix (22-Key 0x07 Bitmask, Stick 0x80 Rest, Default M3 Macro & BLE/USB 0x07 Stream)\n");
}

static void hook_concurrent_ble_sleep_update(void)
{
    cfw_cfg_mut()->sleep_min = 25U;
    cfw_cfg_mark_dirty(5555U);
}

static void hook_ble_preempt_set_keytest(void)
{
    uint8_t ble_test[4] = { 0x04U, 0x01U, 0x02U, 0x66U };
    bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, ble_test, sizeof(ble_test));
}

static void test_review_regression_gates(void)
{
    /* 1. [P1] USB `0x07` continuous stick sweep MUST NOT starve Switch wired `0x30` game input */
    {
        const usb_profile_t *prof = usb_switch1_profile();
        cfw_cfg_reset_defaults(0);
        bt_ble_kr_on_disconnect();
        g_mock_usb_profile    = prof;
        g_mock_usb_configured = 1U;
        g_mock_usb_tx_busy    = 0U;
        g_mock_usb_tx_cnt     = 0U;
        prof->on_reset();
        prof->on_configured(1U);

        /* Enable Switch USB HID streaming (`0x80 0x04`) and USB `kr` Key Test (`0x05, 0x04, 0x01, 0x02, SN`) */
        uint8_t sw_en[2] = { 0x80U, 0x04U };
        prof->on_ep_rx(1U, sw_en, sizeof(sw_en));
        uint8_t usb_kr_on[5] = { 0x05U, 0x04U, 0x01U, 0x02U, 0x11U };
        prof->on_ep_rx(1U, usb_kr_on, sizeof(usb_kr_on));

        /* Drain initial ACK packet so the 64-tick window tests pure steady-state arbitration */
        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        g_mock_usb_tx_busy = 0U;
        usb_switch1_tick(&st);
        g_mock_usb_tx_busy = 0U;
        g_mock_usb_tx_cnt  = 0U;

        uint32_t cnt_30 = 0U, cnt_04_07 = 0U;
        for (uint32_t t = 0U; t < 64U; t++) {
            uint32_t now = 10000U + t * 8U;
            st.lx = (int16_t)((t * 900U) % 30000U - 15000);
            st.ly = (int16_t)((t * 700U) % 30000U - 15000);
            bt_ble_kr_tick(&st, &st, now);
            g_mock_usb_tx_busy = 0U;
            usb_switch1_tick(&st);
        }
        assert(g_mock_usb_tx_cnt == 64U);
        for (uint32_t i = 0U; i < g_mock_usb_tx_cnt; i++) {
            if (g_mock_usb_tx_ids[i] == 0x30U) {
                cnt_30++;
            } else if (g_mock_usb_tx_ids[i] == 0x04U && g_mock_usb_tx_kr_cmds[i] == 0x07U) {
                cnt_04_07++;
            }
        }
        assert(cnt_30 >= 32U && cnt_04_07 >= 16U);
        prof->on_reset();
    }

    /* 2. [P2] Factory default M3 explicit remap (`0x6C/10` -> X) overrides default sleep macro immediately */
    {
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        uint8_t map_m3_x[10] = { 10U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 1U, 0U, 1U, KR_KEY_X, 0x31U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map_m3_x, sizeof(map_m3_x));
        assert(cfw_cfg_get()->macro[2].enabled == 0U);

        gp_state_t raw, out;
        memset(&raw, 0, sizeof(raw));
        raw.dpad = 8U;
        raw.buttons = GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 100U);
        assert((out.buttons & GP_BTN_X) != 0U && (out.buttons & GP_BTN_HOME) == 0U);
        raw.buttons = 0U;
        cfw_input_engine_tick(&raw, &out, 200U);
        assert((out.buttons & GP_BTN_HOME) == 0U);
    }

    /* 3. [P2] `CFG + M` toggles M3 to Loop-Toggle (0); holding M3 3.0s enters recording WITHOUT firing HOME */
    {
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
        gp_state_t raw, out;
        memset(&raw, 0, sizeof(raw));
        raw.dpad = 8U;

        raw.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw, &out, 100U);
        raw.buttons = GP_BTN_CFG | GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 120U);
        assert(cfw_cfg_get()->macro[2].trigger_method == 0U);
        raw.buttons = 0U;
        cfw_input_engine_tick(&raw, &out, 160U);

        /* Hold M3 3.0s -> must NOT emit HOME on frame 0, must enter on-controller record at 3.0s */
        raw.buttons = GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 200U);
        assert(out.buttons == 0U);
        cfw_input_engine_tick(&raw, &out, 1200U);
        assert(out.buttons == 0U);
        cfw_input_engine_tick(&raw, &out, 3210U);
        cfw_input_status_t ist;
        cfw_input_get_status(&ist);
        assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL && out.buttons == 0U);
    }

    /* 4. [P2] Phone BLE connect/disconnect MUST NOT cancel active USB Key Test (`0x01 0x02`) */
    {
        cfw_cfg_reset_defaults(0);
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t mode_test[4] = { 0x04U, 0x01U, 0x02U, 0x41U };
        uint8_t q_mode[3]    = { 0x03U, 0x02U, 0x42U };
        uint8_t ursp[20];
        uint8_t ulen = 0U;

        bt_ble_kr_process_usb_packet(mode_test, sizeof(mode_test));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x01U);

        /* Phone connects and disconnects BLE while USB Key Test is active */
        bt_ble_kr_on_connect(0x0041U);
        bt_ble_kr_on_disconnect();

        bt_ble_kr_process_usb_packet(q_mode, sizeof(q_mode));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x02U && ursp[2] == 0x02U);

        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        st.buttons = GP_BTN_Y;
        bt_ble_kr_tick(&st, &st, 5000U);
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ulen == 17U && ursp[1] == 0x07U);
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 5. [P1] Macro readback stack bounds guard: cfw_macro_mask_to_keys honors max_keys strictly */
    {
        struct {
            uint8_t guard_lo[4];
            uint8_t buf[10];
            uint8_t guard_hi[4];
        } box;
        memset(&box, 0xA5, sizeof(box));
        uint32_t full_mask = 0x00003FFFU
                           | (0x01U << CFW_MMASK_DP_SHIFT)
                           | (0x01U << CFW_MMASK_LS_SHIFT)
                           | (0x01U << CFW_MMASK_RS_SHIFT);
        uint8_t kcnt = cfw_macro_mask_to_keys(full_mask, box.buf, (uint8_t)sizeof(box.buf));
        assert(kcnt == 10U);
        for (uint32_t i = 0U; i < 4U; i++) {
            assert(box.guard_lo[i] == 0xA5U && box.guard_hi[i] == 0xA5U);
        }
    }

    /* 6. [P1] Concurrent config write during `cfw_cfg_flush_now()` keeps `g_dirty` set (zero lost settings) */
    {
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        assert(cfw_cfg_store_init() == 0);
        cfw_cfg_mut()->sleep_min = 15U;
        cfw_cfg_mark_dirty(1000U);
        g_mock_flash_write_hook = hook_concurrent_ble_sleep_update;
        assert(cfw_cfg_flush_now() == 0);

        cfw_cfg_stats_t cs;
        cfw_cfg_get_stats(&cs);
        assert(cs.dirty == 1U); /* Must remain dirty because sleep_min changed 15 -> 25 mid-flush! */
        assert(cfw_cfg_flush_now() == 0);
        cfw_cfg_get_stats(&cs);
        assert(cs.dirty == 0U);

        /* Simulate cold reboot: reload from Flash -> MUST see 25, NOT stale 15! */
        assert(cfw_cfg_store_init() == 0);
        assert(cfw_cfg_get()->sleep_min == 25U);
    }

    /* 7. [P2] `0x6C/12` preserves all 3 remap groups & `0x3F/1D-1E` preserves `zero_dz` */
    {
        cfw_cfg_reset_defaults(0);
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        uint8_t set3[16] = {
            16U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 3U,
            0x00U, 1U, KR_KEY_A,
            0x00U, 1U, KR_KEY_B,
            0x00U, 1U, KR_KEY_X,
            0x51U
        };
        uint8_t qry3[6] = { 6U, 0x6CU, 0x12U, 0x00U, KR_KEY_M3, 0x52U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set3, sizeof(set3));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry3, sizeof(qry3));
        assert(g_cap_cnt == 2U && g_cap_pkts[1].len == 16U
               && g_cap_pkts[1].data[5] == 3U
               && g_cap_pkts[1].data[12] == 0x00U && g_cap_pkts[1].data[14] == KR_KEY_X);

        /* Left stick 0-DZ ON (inner_dz=5, zero_dz=1) -> 0x3F/1E reports 0 -> 0x3F/1D(0,92) keeps zero_dz=1 & inner_dz=5 */
        cfw_cfg_mut()->stick[0].inner_dz = 5U;
        cfw_cfg_mut()->stick[0].zero_dz  = 1U;
        g_cap_cnt = 0U;
        uint8_t q_dz[5] = { 5U, 0x3FU, 0x1EU, 0x00U, 0x53U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q_dz, sizeof(q_dz));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 0U);
        uint8_t s_dz[7] = { 7U, 0x3FU, 0x1DU, 0x00U, 0U, 92U, 0x54U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, s_dz, sizeof(s_dz));
        assert(cfw_cfg_get()->stick[0].zero_dz == 1U
               && cfw_cfg_get()->stick[0].inner_dz == 5U
               && cfw_cfg_get()->stick[0].outer_max == 92U);
    }

    /* 8. [P2] Full 80-step macro (41 pages = 567B) streams completely over BOTH USB & BLE without drop */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled        = 1U;
        c->macro[0].trigger_method = 1U;
        c->macro[0].cycle_ms       = 800U;
        c->macro[0].step_count     = CFW_MACRO_MAX_STEPS; /* 80 steps */
        c->macro[2].enabled        = 0U;
        for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
            c->macro[0].steps[s] = (cfw_macro_step_t){ GP_BTN_A, 50U, 20U };
        }

        /* 8a. USB `0x79/01`: 7 + 80*7 = 567B = 41 pages (exceeds 32-slot USB ring -> must stream all 41!) */
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0x77U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        uint8_t  ursp[20];
        uint8_t  ulen = 0U;
        uint32_t pages = 0U;
        uint32_t total_payload = 0U;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            pages++;
            assert(ulen >= 6U && ursp[1] == 0x79U && ursp[2] == 0x01U);
            assert(ursp[3] == 41U && ursp[4] == pages);
            total_payload += (uint32_t)(ulen - 6U);
        }
        assert(pages == 41U && total_payload == 567U);
        bt_ble_kr_reset_usb_tunnel();

        /* 8b. BLE `0x79/01`: all 41 pages delivered cleanly in sequence */
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, sizeof(q79));
        assert(g_cap_cnt == 41U);
        uint32_t ble_payload = 0U;
        for (uint32_t i = 0U; i < 41U; i++) {
            assert(g_cap_pkts[i].data[3] == 41U && g_cap_pkts[i].data[4] == (i + 1U));
            ble_payload += (uint32_t)(g_cap_pkts[i].len - 6U);
        }
        assert(ble_payload == 567U);
    }

    /* 9. [P1] 3 x 80-step full macro table (1701B = 122 pages) streams completely without 1536B truncation */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        static const uint32_t slot_btn[3] = { GP_BTN_A, GP_BTN_B, GP_BTN_X };
        for (uint8_t m = 0U; m < 3U; m++) {
            c->macro[m].enabled        = 1U;
            c->macro[m].trigger_method = 1U;
            c->macro[m].cycle_ms       = 800U + m * 100U;
            c->macro[m].step_count     = CFW_MACRO_MAX_STEPS; /* 80 steps each = 240 steps total */
            for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
                c->macro[m].steps[s] = (cfw_macro_step_t){ slot_btn[m], (uint16_t)(30U + s), 15U };
            }
        }

        /* 9a. USB 122-page dump */
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0x78U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        uint8_t  reasm[2048];
        uint32_t rpos  = 0U;
        uint32_t pages = 0U;
        uint8_t  ursp[20];
        uint8_t  ulen = 0U;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            pages++;
            assert(ulen >= 6U && ursp[1] == 0x79U && ursp[2] == 0x01U);
            assert(ursp[3] == 122U && ursp[4] == pages);
            uint8_t dlen = (uint8_t)(ulen - 6U);
            assert(rpos + dlen <= sizeof(reasm));
            memcpy(&reasm[rpos], &ursp[5], dlen);
            rpos += dlen;
        }
        assert(pages == 122U && rpos == 1701U);
        /* Verify slot 0 (M1), slot 1 (M2), AND slot 2 (M3) all emitted 80/80 steps intact */
        assert(reasm[0] == KR_KEY_M1 && reasm[6] == 80U);
        assert(reasm[567] == KR_KEY_M2 && reasm[567 + 6] == 80U);
        assert(reasm[1134] == KR_KEY_M3 && reasm[1134 + 6] == 80U);
        /* Check very last step (step 79 of M3): idx=79, hold=109 (0x006D), gap=15, kcnt=1, key=X(0xA2) */
        uint32_t last_off = 1134U + 7U + 79U * 7U;
        assert(reasm[last_off] == 79U && reasm[last_off + 2] == 109U
               && reasm[last_off + 5] == 1U && reasm[last_off + 6] == KR_KEY_X);
        bt_ble_kr_reset_usb_tunnel();

        /* 9b. BLE 122-page dump */
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, sizeof(q79));
        assert(g_cap_cnt == 122U);
        uint32_t ble_bytes = 0U;
        for (uint32_t i = 0U; i < 122U; i++) {
            assert(g_cap_pkts[i].data[3] == 122U && g_cap_pkts[i].data[4] == (i + 1U));
            ble_bytes += (uint32_t)(g_cap_pkts[i].len - 6U);
        }
        assert(ble_bytes == 1701U);
    }

    /* 10. [P1] M3 Hold-to-Loop (trigger_method==2) held 6.5s MUST NOT enter record or wipe macros,
     *     AND `CFG + M3` releasing CFG before M3 MUST NOT trigger default sleep macro / HOME! */
    {
        /* 10a. Hold-to-Loop on M3 held past 3s and 6s */
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled = 1U; c->macro[0].step_count = 1U;
        c->macro[0].steps[0] = (cfw_macro_step_t){ GP_BTN_A, 100U, 50U };
        c->macro[1].enabled = 1U; c->macro[1].step_count = 1U;
        c->macro[1].steps[0] = (cfw_macro_step_t){ GP_BTN_B, 100U, 50U };
        c->macro[2].enabled = 1U; c->macro[2].trigger_method = 2U; /* Hold-to-Loop */
        c->macro[2].step_count = 1U;
        c->macro[2].steps[0] = (cfw_macro_step_t){ GP_BTN_Y, 100U, 50U };

        gp_state_t raw, out;
        memset(&raw, 0, sizeof(raw));
        raw.dpad = 8U;
        raw.buttons = GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 100U);
        assert((out.buttons & GP_BTN_Y) != 0U);
        cfw_input_engine_tick(&raw, &out, 3200U); /* Past 3.0s record hold */
        cfw_input_status_t ist;
        cfw_input_get_status(&ist);
        assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);
        cfw_input_engine_tick(&raw, &out, 6600U); /* Past 6.0s clear hold */
        cfw_input_get_status(&ist);
        assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);
        assert(c->macro[0].enabled == 1U && c->macro[1].enabled == 1U && c->macro[2].enabled == 1U);
        assert(c->macro[0].step_count == 1U && c->macro[1].step_count == 1U && c->macro[2].step_count == 1U);
        raw.buttons = 0U;
        cfw_input_engine_tick(&raw, &out, 6700U);
        assert(out.buttons == 0U);

        /* 10b. `CFG + M3` releasing CFG BEFORE M3 must NOT fire default sleep macro (HOME) */
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
        raw.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw, &out, 100U);
        raw.buttons = GP_BTN_CFG | GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 120U);
        assert(cfw_cfg_get()->macro[2].trigger_method == 0U);
        raw.buttons = GP_BTN_M3; /* Release CFG first while M3 is still held! */
        cfw_input_engine_tick(&raw, &out, 160U);
        assert((out.buttons & GP_BTN_HOME) == 0U);
        raw.buttons = 0U; /* Now release M3 (<800ms after CFG release) */
        cfw_input_engine_tick(&raw, &out, 240U);
        assert((out.buttons & GP_BTN_HOME) == 0U);
        cfw_input_engine_tick(&raw, &out, 280U);
        assert((out.buttons & GP_BTN_HOME) == 0U);
        /* Subsequent fresh short tap of M3 still starts macro normally */
        raw.buttons = GP_BTN_M3;
        cfw_input_engine_tick(&raw, &out, 400U);
        raw.buttons = 0U;
        cfw_input_engine_tick(&raw, &out, 480U);
        assert((out.buttons & GP_BTN_HOME) != 0U);
    }

    /* 11. [P2] Concurrent BLE preemption during USB query MUST NOT cross-route replies/modes,
     *     AND BLE disconnect MUST NOT stop active USB macro recording! */
    {
        /* 11a. BLE preempts mid-USB query */
        cfw_cfg_reset_defaults(0);
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        bt_ble_kr_reset_usb_tunnel();
        g_cap_cnt = 0U;

        uint8_t usb_ver[5] = { 0x05U, 0x84U, 0x01U, 0x03U, 0x91U };
        g_mock_millis_hook = hook_ble_preempt_set_keytest;
        bt_ble_kr_process_usb_packet(usb_ver, sizeof(usb_ver));

        /* BLE MUST have received its 0x01 ACK & changed ONLY BLE kb_mode -> 0x02 */
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x01U);
        bt_ble_kr_stats_t ks;
        bt_ble_kr_get_stats(&ks);
        assert(ks.kb_mode == 0x02U);

        /* USB MUST have received ONLY its 0x84/01 reply & kept USB kb_mode == 0x00 */
        uint8_t ursp[20];
        uint8_t ulen = 0U;
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x84U && ursp[2] == 0x01U);
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 0);
        uint8_t usb_qmode[3] = { 0x03U, 0x02U, 0x92U };
        bt_ble_kr_process_usb_packet(usb_qmode, sizeof(usb_qmode));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x02U && ursp[2] == 0x00U);

        /* 11b. BLE disconnect while USB live macro recording is active */
        cfw_input_engine_reset_state();
        uint8_t rec_start[4] = { 0x04U, 0x46U, 0x00U, 0x93U };
        uint8_t rec_stop[4]  = { 0x04U, 0x47U, 0x00U, 0x94U };
        bt_ble_kr_process_usb_packet(rec_start, sizeof(rec_start));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x46U);
        gp_state_t raw, out;
        memset(&raw, 0, sizeof(raw));
        raw.dpad = 8U;
        uint32_t t0 = g_mock_ms;
        cfw_input_engine_tick(&raw, &out, t0 + 100U); /* wait_release clears */
        raw.buttons = GP_BTN_A;
        cfw_input_engine_tick(&raw, &out, t0 + 150U);

        bt_ble_kr_on_disconnect(); /* Phone disconnects BLE mid-USB recording! */
        cfw_input_status_t ist;
        cfw_input_get_status(&ist);
        assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_BLE); /* MUST stay active! */
        bt_ble_kr_tick(&out, &raw, t0 + 160U);
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 0); /* No spurious 0x49! */

        g_mock_ms = t0 + 200U;
        bt_ble_kr_process_usb_packet(rec_stop, sizeof(rec_stop));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x47U);
        bt_ble_kr_tick(&out, &raw, t0 + 200U);
        int saw_48 = 0, saw_49 = 0;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            if (ursp[1] == 0x48U) saw_48 = 1;
            if (ursp[1] == 0x49U) saw_49 = 1;
        }
        assert(saw_48 && saw_49);
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 12. [P2] Back-to-back USB paged queries (41-page 0x79/01 + 11-page 0x77/08) preserve ALL 52 pages,
     *     AND Switch EP1 IN TX failure retries the peeked USB kr reply on the next poll! */
    {
        /* 12a. Back-to-back 0x79/01 (41 pages) + 0x77/08 (11 pages) */
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled = 1U; c->macro[0].step_count = CFW_MACRO_MAX_STEPS;
        c->macro[2].enabled = 0U;
        for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
            c->macro[0].steps[s] = (cfw_macro_step_t){ GP_BTN_A, 50U, 20U };
        }
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0xA1U };
        uint8_t q77[5] = { 0x05U, 0x77U, 0x08U, 0x03U, 0xA2U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        bt_ble_kr_process_usb_packet(q77, sizeof(q77)); /* Sent immediately before draining q79! */
        uint8_t  ursp[20];
        uint8_t  ulen = 0U;
        uint32_t cnt_79 = 0U, cnt_77 = 0U;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            if (ursp[1] == 0x79U && ursp[2] == 0x01U) {
                cnt_79++;
                assert(cnt_77 == 0U && ursp[3] == 41U && ursp[4] == cnt_79);
            } else if (ursp[1] == 0x77U && ursp[2] == 0x08U) {
                cnt_77++;
                assert(cnt_79 == 41U && ursp[3] == 11U && ursp[4] == cnt_77);
            } else {
                assert(0);
            }
        }
        assert(cnt_79 == 41U && cnt_77 == 11U);
        bt_ble_kr_reset_usb_tunnel();

        /* 12b. EP1 IN preemption fails usb_core_ep_tx once -> peeked kr reply MUST retry & succeed */
        const usb_profile_t *prof = usb_switch1_profile();
        g_mock_usb_profile      = prof;
        g_mock_usb_configured   = 1U;
        g_mock_usb_tx_busy      = 0U;
        g_mock_usb_fail_next_tx = 0U;
        g_mock_usb_tx_cnt       = 0U;
        prof->on_reset();
        prof->on_configured(1U);
        uint8_t usb_ver[6] = { 0x05U, 0x05U, 0x84U, 0x01U, 0x03U, 0xA3U };
        prof->on_ep_rx(1U, usb_ver, sizeof(usb_ver));

        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        g_mock_usb_fail_next_tx = 1U; /* Simulate Switch control reply preempting EP1 IN */
        usb_switch1_tick(&st);
        assert(g_mock_usb_tx_cnt == 0U);

        g_mock_usb_tx_busy = 0U;
        usb_switch1_tick(&st); /* Next poll MUST retransmit the exact 0x04 0x84/01 reply! */
        assert(g_mock_usb_tx_cnt == 1U
               && g_mock_usb_tx_ids[0] == 0x04U
               && g_mock_usb_tx_kr_cmds[0] == 0x84U);
        prof->on_reset();
    }

    /* 13. [P1] 255-page `0x79/01` macro ceiling terminates cleanly without uint8_t wrap (USB & BLE) */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        /* 3 slots x 80 steps x 9 keys (15B/step -> >3570B -> clamps cleanly at 255 pages) */
        uint32_t mask9 = GP_BTN_A | GP_BTN_B | GP_BTN_X | GP_BTN_Y
                       | GP_BTN_L | GP_BTN_R | GP_BTN_ZL | GP_BTN_ZR | GP_BTN_PLUS;
        for (uint8_t m = 0U; m < 3U; m++) {
            c->macro[m].enabled        = 1U;
            c->macro[m].trigger_method = 1U;
            c->macro[m].cycle_ms       = 800U;
            c->macro[m].step_count     = CFW_MACRO_MAX_STEPS;
            for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
                c->macro[m].steps[s] = (cfw_macro_step_t){ mask9, 40U, 20U };
            }
        }
        /* 13a. USB 255-page dump followed immediately by `0x02` mode query */
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5]   = { 0x05U, 0x79U, 0x01U, 0x03U, 0xB1U };
        uint8_t qmode[3] = { 0x03U, 0x02U, 0xB2U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        bt_ble_kr_process_usb_packet(qmode, sizeof(qmode));
        uint8_t  ursp[20];
        uint8_t  ulen = 0U;
        uint32_t cnt_79 = 0U, cnt_02 = 0U, guard = 0U;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen) && guard < 300U) {
            guard++;
            if (ursp[1] == 0x79U && ursp[2] == 0x01U) {
                cnt_79++;
                assert(ursp[3] == 255U && ursp[4] == cnt_79);
            } else if (ursp[1] == 0x02U) {
                cnt_02++;
                assert(cnt_79 == 255U);
            } else {
                assert(0);
            }
        }
        assert(cnt_79 == 255U && cnt_02 == 1U && guard == 256U);
        bt_ble_kr_reset_usb_tunnel();

        /* 13b. BLE 255-page dump followed by `0x02` mode query */
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        g_cap_cnt = 0U;
        g_mock_att_remain = 512;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, sizeof(q79));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qmode, sizeof(qmode));
        assert(g_cap_cnt == 256U);
        for (uint32_t i = 0U; i < 255U; i++) {
            assert(g_cap_pkts[i].data[1] == 0x79U && g_cap_pkts[i].data[3] == 255U
                   && g_cap_pkts[i].data[4] == (i + 1U));
        }
        assert(g_cap_pkts[255].data[1] == 0x02U);
    }

    /* 14. [P2] USB `0x79/01` uses frozen snapshot: concurrent BLE edit mid-export cannot desync steps */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled = 1U; c->macro[0].step_count = CFW_MACRO_MAX_STEPS;
        c->macro[2].enabled = 0U;
        for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
            c->macro[0].steps[s] = (cfw_macro_step_t){ GP_BTN_A, 50U, 20U };
        }
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0xB3U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        uint8_t  ursp[20], reasm[640];
        uint8_t  ulen = 0U;
        uint32_t rpos = 0U, pages = 0U;
        while (pages < 5U && bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            pages++;
            memcpy(&reasm[rpos], &ursp[5], (size_t)(ulen - 6U));
            rpos += (uint32_t)(ulen - 6U);
        }
        /* Mutate M1 step 70 via BLE 0x3A into a 4-key chord while USB is still streaming! */
        uint8_t edit70[14] = {
            14U, 0x3AU, KR_KEY_M1, 1U, 70U, 0U, 50U, 0U, 20U,
            KR_KEY_A, KR_KEY_B, KR_KEY_X, KR_KEY_Y, 0xB4U
        };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, edit70, sizeof(edit70));
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            pages++;
            memcpy(&reasm[rpos], &ursp[5], (size_t)(ulen - 6U));
            rpos += (uint32_t)(ulen - 6U);
        }
        /* Snapshot stream MUST remain exact 41 pages = 567B with 80 single-key steps! */
        assert(pages == 41U && rpos == 567U && reasm[6] == 80U);
        assert(reasm[7U + 70U * 7U + 5U] == 1U && reasm[7U + 70U * 7U + 6U] == KR_KEY_A);
        /* Live config MUST reflect the BLE 4-key edit */
        assert(cfw_cfg_get()->macro[0].steps[70].key_mask == (GP_BTN_A | GP_BTN_B | GP_BTN_X | GP_BTN_Y));
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 15. [P2] 22-byte BLE `0x6C/10` 3x3 remap queued in `g_ble_defer_q` preserves all 3x3 keys + SN */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled = 1U; c->macro[0].step_count = CFW_MACRO_MAX_STEPS;
        c->macro[1].enabled = 1U; c->macro[1].step_count = CFW_MACRO_MAX_STEPS;
        c->macro[2].enabled = 0U;
        for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
            c->macro[0].steps[s] = (cfw_macro_step_t){ GP_BTN_A, 50U, 20U };
            c->macro[1].steps[s] = (cfw_macro_step_t){ GP_BTN_B, 50U, 20U };
        }
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        g_cap_cnt = 0U;
        g_mock_att_remain = 0; /* Stall BLE drain so 82-page 0x79/01 keeps g_ble_pg.active = 1 */
        uint8_t q79[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0xB5U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79, sizeof(q79));
        uint8_t map22[22] = {
            22U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 3U,
            0x00U, 3U, KR_KEY_A, KR_KEY_B, KR_KEY_X,
            0x00U, 3U, KR_KEY_Y, KR_KEY_L, KR_KEY_R,
            0x00U, 3U, KR_KEY_ZL, KR_KEY_ZR, KR_KEY_UP,
            0x52U
        };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map22, sizeof(map22));
        g_mock_att_remain = 512;
        bt_ble_kr_run_in_btstack();
        int m3_idx = cfw_cfg_find_remap_idx(KR_KEY_M3);
        assert(m3_idx >= 0);
        const cfw_remap_slot_t *m3s = &cfw_cfg_get()->remap[m3_idx];
        assert(m3s->grp_cnt == 3U && m3s->grp[0].cnt == 3U
               && m3s->grp[1].cnt == 3U && m3s->grp[2].cnt == 3U
               && m3s->grp[2].codes[2] == KR_KEY_UP);
        /* Last BLE reply MUST be 0x6C/10 ACK with exact SN 0x52 (2*567B = 1134B = 81 pages + 1 ACK) */
        assert(g_cap_cnt == 81U + 1U);
        assert(g_cap_pkts[81].data[1] == 0x6CU && g_cap_pkts[81].data[2] == 0x10U
               && g_cap_pkts[81].data[4] == 0x00U && g_cap_pkts[81].data[5] == 0x52U);
    }

    /* 16. [P2] USB 31-page query filling all 31 TX slots + immediate `0x01 0x02` preserves ACK */
    {
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t *c = cfw_cfg_mut();
        c->macro[0].enabled = 1U; c->macro[0].step_count = 60U; /* 7 + 60*7 = 427B = EXACTLY 31 pages! */
        c->macro[2].enabled = 0U;
        for (uint8_t s = 0U; s < 60U; s++) {
            c->macro[0].steps[s] = (cfw_macro_step_t){ GP_BTN_A, 50U, 20U };
        }
        bt_ble_kr_on_disconnect();
        bt_ble_kr_reset_usb_tunnel();
        uint8_t q79[5]   = { 0x05U, 0x79U, 0x01U, 0x03U, 0xC1U };
        uint8_t mode2[4] = { 0x04U, 0x01U, 0x02U, 0xC2U };
        bt_ble_kr_process_usb_packet(q79, sizeof(q79));
        bt_ble_kr_process_usb_packet(mode2, sizeof(mode2)); /* Arrives when TX ring has 0 free slots! */
        uint8_t  ursp[20];
        uint8_t  ulen = 0U;
        uint32_t cnt_79 = 0U, cnt_01 = 0U;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            if (ursp[1] == 0x79U && ursp[2] == 0x01U) {
                cnt_79++;
            } else if (ursp[1] == 0x01U && ursp[3] == 0xC2U) {
                cnt_01++;
                assert(cnt_79 == 31U);
            } else {
                assert(0);
            }
        }
        assert(cnt_79 == 31U && cnt_01 == 1U);
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 17. [P2] Concurrent BLE `0x46`/`0x47` MUST NOT clobber or fake-stop active USB recording */
    {
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        bt_ble_kr_reset_usb_tunnel();
        g_cap_cnt = 0U;

        uint8_t rec_start[4] = { 0x04U, 0x46U, 0x00U, 0xD1U };
        uint8_t rec_stop[4]  = { 0x04U, 0x47U, 0x00U, 0xD2U };
        uint8_t ursp[20];
        uint8_t ulen = 0U;
        bt_ble_kr_process_usb_packet(rec_start, sizeof(rec_start));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x46U && ursp[2] == 0x00U);

        gp_state_t raw, out;
        memset(&raw, 0, sizeof(raw));
        raw.dpad = 8U;
        uint32_t t0 = g_mock_ms;
        cfw_input_engine_tick(&raw, &out, t0 + 50U);
        raw.buttons = GP_BTN_A;
        cfw_input_engine_tick(&raw, &out, t0 + 100U);

        /* BLE attempts to hijack recording (0x46) & stop recording (0x47) -> BOTH rejected with 0x01! */
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, rec_start, sizeof(rec_start));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, rec_stop, sizeof(rec_stop));
        assert(g_cap_cnt == 2U && g_cap_pkts[0].data[1] == 0x46U && g_cap_pkts[0].data[2] == 0x01U);
        assert(g_cap_pkts[1].data[1] == 0x47U && g_cap_pkts[1].data[2] == 0x01U);

        /* USB stops recording cleanly & receives its original recorded step A (not wiped!) */
        g_mock_ms = t0 + 160U;
        bt_ble_kr_process_usb_packet(rec_stop, sizeof(rec_stop));
        assert(bt_ble_kr_pop_usb_reply(ursp, &ulen) == 1 && ursp[1] == 0x47U && ursp[2] == 0x00U);
        bt_ble_kr_tick(&out, &raw, t0 + 160U);
        int saw_48_a = 0, saw_49 = 0;
        while (bt_ble_kr_pop_usb_reply(ursp, &ulen)) {
            if (ursp[1] == 0x48U && ursp[7] == KR_KEY_A) saw_48_a = 1;
            if (ursp[1] == 0x49U) saw_49 = 1;
        }
        assert(saw_48_a && saw_49);
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 18. [P1/P2] `0x53/13` capability flags, atomic `0x2E` M3 re-enable, & `0x6C/10` 254B budget */
    {
        cfw_cfg_reset_defaults(0);
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        g_cap_cnt = 0U;

        uint8_t qcaps[5] = { 0x05U, 0x53U, 0x13U, 0x00U, 0xE1U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qcaps, sizeof(qcaps));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].len == 8U
               && g_cap_pkts[0].data[1] == 0x53U && g_cap_pkts[0].data[2] == 0x13U
               && g_cap_pkts[0].data[4] == 0x00U && g_cap_pkts[0].data[5] == 0x03U);

        /* Disable default 5-step M3 macro via `0x6C/10` -> restore remap -> atomic `0x2E` re-enables all 5 steps! */
        uint8_t map_m3[11] = { 11U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 1U, 0U, 2U, KR_KEY_L, KR_KEY_R, 0xE2U };
        uint8_t clr_m3[7]  = { 7U,  0x6CU, 0x10U, 0x00U, KR_KEY_M3, 0U, 0xE3U };
        uint8_t ren_m3[7]  = { 7U,  0x2EU, 0x00U, 0x00U, KR_KEY_M3, 1U, 0xE4U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map_m3, sizeof(map_m3));
        assert(cfw_cfg_get()->macro[2].enabled == 0U && cfw_cfg_get()->macro[2].step_count == 5U);
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, clr_m3, sizeof(clr_m3));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, ren_m3, sizeof(ren_m3));
        assert(cfw_cfg_get()->macro[2].enabled == 1U && cfw_cfg_get()->macro[2].step_count == 5U);

        /* Enforce `0x6C/11` 254B table ceiling in `0x6C/10`: overfilling rejects with status 0x04
         * and `0x6C/11` ALWAYS exports all 20 slots cleanly without dropping tail slots! */
        uint32_t accepted = 0U, rejected = 0U;
        for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
            uint8_t set19[19] = {
                19U, 0x6CU, 0x10U, 0x00U, g_cfw_remap_key_order[i], 3U,
                0x00U, 2U, KR_KEY_A, KR_KEY_B,
                0x00U, 2U, KR_KEY_X, KR_KEY_Y,
                0x00U, 2U, KR_KEY_L, KR_KEY_R,
                (uint8_t)(0x10U + i)
            };
            g_cap_cnt = 0U;
            bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set19, sizeof(set19));
            assert(g_cap_cnt == 1U);
            if (g_cap_pkts[0].data[4] == 0x00U) {
                accepted++;
            } else {
                assert(g_cap_pkts[0].data[4] == 0x04U);
                rejected++;
            }
        }
        assert(accepted >= 16U && rejected > 0U);
        /* Reassemble `0x6C/11` and confirm ALL 20 slots are present! */
        g_cap_cnt = 0U;
        uint8_t q6c11[5] = { 0x05U, 0x6CU, 0x11U, 0x03U, 0xE5U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q6c11, sizeof(q6c11));
        uint8_t r6c[300];
        uint32_t rlen = 0U;
        for (uint32_t i = 0U; i < g_cap_cnt; i++) {
            uint8_t dlen = (uint8_t)(g_cap_pkts[i].len - 7U);
            memcpy(&r6c[rlen], &g_cap_pkts[i].data[6], dlen);
            rlen += dlen;
        }
        assert(rlen >= 2U && (uint32_t)r6c[0] + 1U == rlen && r6c[0] <= 254U);
        uint32_t pos = 1U, parsed_slots = 0U;
        while (pos < rlen) {
            uint8_t gc = r6c[pos + 1U];
            pos += 2U;
            for (uint8_t g = 0U; g < gc; g++) {
                uint8_t kc = r6c[pos + 1U];
                pos += 2U + kc;
            }
            parsed_slots++;
        }
        assert(parsed_slots == 20U);
    }

    /* 19. [P2] Shutdown `cfw_cfg_flush_until_clean()` drains mid-flush concurrent write before poweroff */
    {
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        assert(cfw_cfg_store_init() == 0);
        cfw_cfg_mut()->sleep_min = 15U;
        cfw_cfg_mark_dirty(1000U);
        g_mock_flash_write_hook = hook_concurrent_ble_sleep_update;
        assert(cfw_cfg_flush_until_clean() == 0);
        cfw_cfg_stats_t cs;
        cfw_cfg_get_stats(&cs);
        assert(cs.dirty == 0U);
        assert(cfw_cfg_store_init() == 0);
        assert(cfw_cfg_get()->sleep_min == 25U);
    }

    /* 20. [P2] Unified `0x3D` + `0x6C/10` 254B budget & legacy >254B shrink allowance */
    {
        cfw_cfg_reset_defaults(1);
        cfw_cfg_t *cfg = cfw_cfg_mut();
        for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
            cfg->remap[i].grp_cnt = 0U;
            memset(cfg->remap[i].grp, 0, sizeof(cfg->remap[i].grp));
        }
        /* Build exact 253B table: 14 x 17B (3x3) + 1 x 5B (1x1) + 5 x 2B (empty, incl. M3) = 253B */
        for (uint32_t i = 0U; i < 14U; i++) {
            cfg->remap[i].grp_cnt = 3U;
            for (uint8_t g = 0U; g < 3U; g++) {
                cfg->remap[i].grp[g].type     = g;
                cfg->remap[i].grp[g].cnt      = 3U;
                cfg->remap[i].grp[g].codes[0] = KR_KEY_A;
                cfg->remap[i].grp[g].codes[1] = KR_KEY_B;
                cfg->remap[i].grp[g].codes[2] = KR_KEY_X;
            }
        }
        cfg->remap[14].grp_cnt         = 1U;
        cfg->remap[14].grp[0].type     = 0U;
        cfg->remap[14].grp[0].cnt      = 1U;
        cfg->remap[14].grp[0].codes[0] = KR_KEY_Y;

        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* `0x3D` M3 -> A (+3B -> 256B > 254B) MUST be rejected with status 0x04 without mutating M3 */
        g_cap_cnt = 0U;
        uint8_t set3d_over[5] = { 0x05U, 0x3DU, KR_KEY_M3, KR_KEY_A, 0xA1U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set3d_over, sizeof(set3d_over));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x3DU && g_cap_pkts[0].data[2] == 0x04U);
        assert(cfw_cfg_get_single_remap(KR_KEY_M3) == KR_KEY_NONE);

        /* Legacy oversized 280B config (16 x 17B + 4 x 2B = 280B): MUST allow shrinking/clearing
         * via `0x6C/10` and `0x3D`, while still rejecting any expanding write above current size */
        for (uint32_t i = 14U; i < 16U; i++) {
            cfg->remap[i].grp_cnt = 3U;
            for (uint8_t g = 0U; g < 3U; g++) {
                cfg->remap[i].grp[g].type     = g;
                cfg->remap[i].grp[g].cnt      = 3U;
                cfg->remap[i].grp[g].codes[0] = KR_KEY_A;
                cfg->remap[i].grp[g].codes[1] = KR_KEY_B;
                cfg->remap[i].grp[g].codes[2] = KR_KEY_X;
            }
        }
        /* Clear slot 0 via `0x6C/10` (280B -> 265B, shrinking) -> MUST succeed (0x00) */
        g_cap_cnt = 0U;
        uint8_t clr0[7] = { 0x07U, 0x6CU, 0x10U, 0x00U, cfg->remap[0].src_kr, 0x00U, 0xA2U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, clr0, sizeof(clr0));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x6CU && g_cap_pkts[0].data[4] == 0x00U);
        assert(cfg->remap[0].grp_cnt == 0U);

        /* While still >254B (265B), expanding M3 (265B -> 269B) MUST be rejected (0x04) */
        g_cap_cnt = 0U;
        uint8_t exp_m3[11] = { 0x0BU, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 0x01U, 0x00U, 0x02U, KR_KEY_L, KR_KEY_R, 0xA3U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, exp_m3, sizeof(exp_m3));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x6CU && g_cap_pkts[0].data[4] == 0x04U);

        /* Clear slot 1 via `0x3D` (265B -> 250B <= 254B) -> MUST succeed (0x00) */
        g_cap_cnt = 0U;
        uint8_t clr1_3d[5] = { 0x05U, 0x3DU, cfg->remap[1].src_kr, KR_KEY_NONE, 0xA4U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, clr1_3d, sizeof(clr1_3d));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x3DU && g_cap_pkts[0].data[2] == 0x00U);
        assert(cfg->remap[1].grp_cnt == 0U);
    }

    /* 21. [P2] USB stalled `0x79/01` NEVER blocks concurrent BLE `0x79/01` or BLE `0x02` GetMode */
    {
        cfw_cfg_reset_defaults(1);
        cfw_cfg_t *cfg = cfw_cfg_mut();
        for (uint8_t m = 0U; m < CFW_MACRO_SLOTS; m++) {
            cfg->macro[m].enabled        = 1U;
            cfg->macro[m].trigger_method = 1U;
            cfg->macro[m].cycle_ms       = 500U + m;
            cfg->macro[m].step_count     = CFW_MACRO_MAX_STEPS;
            for (uint8_t s = 0U; s < CFW_MACRO_MAX_STEPS; s++) {
                cfg->macro[m].steps[s].hold_ms  = 25U;
                cfg->macro[m].steps[s].gap_ms   = 25U;
                cfg->macro[m].steps[s].key_mask = GP_BTN_A;
            }
        }
        bt_ble_kr_reset_usb_tunnel();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Start USB 0x79/01 and DO NOT pop USB replies (USB host paused polling!) */
        uint8_t q79_usb[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0xB1U };
        bt_ble_kr_process_usb_packet(q79_usb, sizeof(q79_usb));

        /* Immediately issue BLE 0x79/01 + BLE 0x02 GetMode while USB is still stalled */
        g_cap_cnt = 0U;
        uint8_t q79_ble[5] = { 0x05U, 0x79U, 0x01U, 0x03U, 0xB2U };
        uint8_t q02_ble[3] = { 0x03U, 0x02U, 0xB3U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q79_ble, sizeof(q79_ble));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q02_ble, sizeof(q02_ble));
        for (uint32_t i = 0U; i < 16U; i++) {
            bt_ble_kr_run_in_btstack();
        }
        /* BLE MUST complete all 122 pages of 0x79/01 AND answer 0x02 while USB is still stalled! */
        assert(g_cap_cnt == 123U);
        assert(g_cap_pkts[0].data[1] == 0x79U && g_cap_pkts[0].data[3] == 122U && g_cap_pkts[0].data[4] == 1U);
        assert(g_cap_pkts[121].data[1] == 0x79U && g_cap_pkts[121].data[4] == 122U);
        assert(g_cap_pkts[122].data[1] == 0x02U && g_cap_pkts[122].data[3] == 0xB3U);

        /* Now resume USB draining -> USB STILL gets all 122 intact pages from its own snapshot */
        uint32_t usb_pages = 0U;
        uint8_t up[20], ulen = 0U;
        while (bt_ble_kr_pop_usb_reply(up, &ulen)) {
            assert(up[1] == 0x79U && up[2] == 0x01U && up[3] == 122U);
            usb_pages++;
            assert(up[4] == (uint8_t)usb_pages);
        }
        assert(usb_pages == 122U);
        bt_ble_kr_reset_usb_tunnel();
    }

    /* 22. [P2] Disconnecting BLE (or USB) during macro recording NEVER leaks 0x48/0x49 to other transport */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        bt_ble_kr_reset_usb_tunnel();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Activate unrelated USB kr client */
        uint8_t q02_usb[3] = { 0x03U, 0x02U, 0xC1U };
        bt_ble_kr_process_usb_packet(q02_usb, sizeof(q02_usb));
        uint8_t up[20], ulen = 0U;
        while (bt_ble_kr_pop_usb_reply(up, &ulen)) {}

        /* Start BLE macro recording, capture 1 step, then disconnect BLE BEFORE bt_ble_kr_tick() */
        uint8_t rec_start[4] = { 0x04U, 0x46U, 0x00U, 0xC2U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, rec_start, sizeof(rec_start));
        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        raw_st.buttons = GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 220U);
        bt_ble_kr_on_disconnect();

        /* Tick kr -> unrelated USB client MUST receive ZERO 0x48 or 0x49 tail packets! */
        bt_ble_kr_tick(&out_st, &raw_st, 240U);
        bt_ble_kr_tick(&out_st, &raw_st, 260U);
        assert(!bt_ble_kr_pop_usb_reply(up, &ulen));

        /* Symmetric: USB starts recording, records 1 step, USB resets -> BLE gets ZERO 0x48/0x49 */
        bt_ble_kr_on_connect(0x0040U);
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        bt_ble_kr_process_usb_packet(rec_start, sizeof(rec_start));
        while (bt_ble_kr_pop_usb_reply(up, &ulen)) {}
        raw_st.buttons = GP_BTN_B;
        cfw_input_engine_tick(&raw_st, &out_st, 300U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 420U);
        bt_ble_kr_reset_usb_tunnel();
        g_cap_cnt = 0U;
        bt_ble_kr_tick(&out_st, &raw_st, 440U);
        bt_ble_kr_run_in_btstack();
        assert(g_cap_cnt == 0U);
    }

    /* 23. [P2] Pre-reset shutdown freeze rejects late BLE & USB writes during post-flush delay window */
    {
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        assert(cfw_cfg_store_init() == 0);
        bt_ble_kr_reset_usb_tunnel();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Normal write before freeze succeeds & persists */
        uint8_t set15[6] = { 0x06U, 0x33U, 0x01U, 0x00U, 15U, 0xD1U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set15, sizeof(set15));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x33U && g_cap_pkts[0].data[4] == 0x00U);

        /* Freeze + final flush (exact sequence before 20ms/80ms/250ms reboot wait) */
        bt_ble_kr_set_shutdown_freeze(1U);
        assert(cfw_cfg_flush_until_clean() == 0);

        /* Late BLE & USB writes during post-flush delay MUST NOT be ACKed or mutate persisted config */
        uint8_t set25_ble[6] = { 0x06U, 0x33U, 0x01U, 0x00U, 25U, 0xD2U };
        uint8_t set30_usb[6] = { 0x06U, 0x33U, 0x01U, 0x00U, 30U, 0xD3U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set25_ble, sizeof(set25_ble));
        bt_ble_kr_process_usb_packet(set30_usb, sizeof(set30_usb));
        uint8_t up[20], ulen = 0U;
        assert(g_cap_cnt == 0U);
        assert(!bt_ble_kr_pop_usb_reply(up, &ulen));
        assert(cfw_cfg_get()->sleep_min == 15U);
        cfw_cfg_stats_t cs;
        cfw_cfg_get_stats(&cs);
        assert(cs.dirty == 0U);

        /* Simulated reboot reads back 15m cleanly */
        assert(cfw_cfg_store_init() == 0);
        assert(cfw_cfg_get()->sleep_min == 15U);
        bt_ble_kr_set_shutdown_freeze(0U);
    }

    /* 24. Wired Xbox gyro-to-stick aim assist stays sampled when native sw_6axis is OFF & returns to center on stop */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->motion.sw_6axis   = 2U; /* Native Switch 6-axis OFF */
        cfg->motion.map_sw     = 1U; /* Gyro-to-stick aim assist ON */
        cfg->motion.method     = 0U; /* Always active */
        cfg->motion.map_model  = 2U; /* Map to Right Stick */
        cfg->motion.horiz_axis = 0U; /* Yaw (gz) -> horizontal */
        cfg->motion.sens       = 40U;
        cfg->motion.deadzone   = 0U;

        /* MUST still require IMU polling in wired Xbox mode! */
        assert(cfw_input_needs_imu_sample(1, 0) == 1);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -400 };
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        /* Right stick deflects cleanly while native 6-axis output remains neutral */
        assert(out_st.rx > 1000);
        assert(out_st.imu_ring[2].gz == 0);

        /* Stopping controller rotation immediately returns right stick to 0 (no stuck deflection) */
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, 0 };
        cfw_input_engine_tick(&raw_st, &out_st, 105U);
        assert(out_st.rx == 0 && out_st.ry == 0);

        /* Turning BOTH sw_6axis OFF and map_sw OFF restores wired Xbox 1000Hz zero-I2C-stall fast path */
        cfg->motion.map_sw = 0U;
        assert(cfw_input_needs_imu_sample(1, 0) == 0);
        assert(cfw_input_needs_imu_sample(1, 1) == 1); /* IMU cal still samples */
        assert(cfw_input_needs_imu_sample(0, 0) == 1); /* Non-Xbox still samples */
    }

    /* 25. Stick curve toggle key (`method == 2`) latches cleanly when tapped while stick is centered */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->stick[0].zero_dz    = 1U;
        cfg->stick[0].outer_max  = 100U;
        cfg->stick[0].method     = 2U;        /* Toggle mode */
        cfg->stick[0].method_key = KR_KEY_L3; /* Press L3 to toggle curve */
        cfg->stick[0].pt_cnt     = 3U;
        cfg->stick[0].pt_x[0]    = 25U; cfg->stick[0].pt_y[0] = 5U;
        cfg->stick[0].pt_x[1]    = 50U; cfg->stick[0].pt_y[1] = 10U; /* Half-throw -> 10% */
        cfg->stick[0].pt_x[2]    = 75U; cfg->stick[0].pt_y[2] = 50U;

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* 1. Tap & release L3 while stick is centered (lx=0, ly=0) */
        raw_st.buttons = GP_BTN_LS;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 120U);

        /* 2. Push stick halfway (~50%) -> curve MUST be latched ON (~10% = ~3276, NOT ~16384!) */
        raw_st.lx = 16384;
        cfw_input_engine_tick(&raw_st, &out_st, 140U);
        assert(out_st.lx > 2500 && out_st.lx < 4200);

        /* 3. Center stick, tap & release L3 again -> curve MUST toggle back OFF (~50%) */
        raw_st.lx = 0;
        raw_st.buttons = GP_BTN_LS;
        cfw_input_engine_tick(&raw_st, &out_st, 160U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 180U);
        raw_st.lx = 16384;
        cfw_input_engine_tick(&raw_st, &out_st, 200U);
        assert(out_st.lx > 15500 && out_st.lx < 17200);
    }

    /* 26. Independent L/R haptics gain from `0x35` reaches DAC_VL0 left/right channels separately */
    {
        cfw_cfg_reset_defaults(1);
        hw_haptics_init(0, 0);
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Left=0%, Right=100% -> DAC_VL0 MUST mute Left (0) while keeping Right at 13107 */
        uint8_t set_0_100[5] = { 0x05U, 0x35U, 0U, 100U, 0xF1U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_0_100, sizeof(set_0_100));
        uint8_t vl = 99U, vr = 99U;
        assert(bt_ble_kr_consume_vib_levels(&vl, &vr) == 1 && vl == 0U && vr == 100U);
        assert(cfw_cfg_get()->vib_left_pct == 0U && cfw_cfg_get()->vib_right_pct == 100U);
        hw_haptics_set_lr_level(vl, vr);
        hw_haptics_info_t hi;
        hw_haptics_get_info(&hi);
        assert(hi.level_l == 0U && hi.level_r == 100U);
        assert(hi.gain_l == 0U && hi.gain_r == 13107U);
        assert(JL_AUDIO->DAC_VL0 == (((uint32_t)13107U << 16) | 0U));

        /* Left=100%, Right=0% -> DAC_VL0 MUST set Left=13107 and Right=0 */
        uint8_t set_100_0[5] = { 0x05U, 0x35U, 100U, 0U, 0xF2U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_100_0, sizeof(set_100_0));
        assert(bt_ble_kr_consume_vib_levels(&vl, &vr) == 1 && vl == 100U && vr == 0U);
        hw_haptics_set_lr_level(vl, vr);
        hw_haptics_get_info(&hi);
        assert(hi.level_l == 100U && hi.level_r == 0U);
        assert(hi.gain_l == 13107U && hi.gain_r == 0U);
        assert(JL_AUDIO->DAC_VL0 == 13107U);

        /* Asymmetric intermediate values (50%, 25%) apply distinct non-zero DAC gains <= 13107 */
        uint8_t set_50_25[5] = { 0x05U, 0x35U, 50U, 25U, 0xF3U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_50_25, sizeof(set_50_25));
        assert(bt_ble_kr_consume_vib_levels(&vl, &vr) == 1 && vl == 50U && vr == 25U);
        hw_haptics_set_lr_level(vl, vr);
        hw_haptics_get_info(&hi);
        assert(hi.gain_l > hi.gain_r && hi.gain_r > 0U && hi.gain_l <= 13107U);
        assert(JL_AUDIO->DAC_VL0 == (((uint32_t)hi.gain_r << 16) | (uint32_t)hi.gain_l));

        /* Legacy 4-byte `0x35` tier (2 -> 50%) sets both channels equally */
        uint8_t set_legacy[4] = { 0x04U, 0x35U, 2U, 0xF4U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_legacy, sizeof(set_legacy));
        assert(bt_ble_kr_consume_vib_levels(&vl, &vr) == 1 && vl == 50U && vr == 50U);
        hw_haptics_set_lr_level(vl, vr);
        hw_haptics_get_info(&hi);
        assert(hi.gain_l == hi.gain_r && hi.gain_l > 0U && hi.gain_l < 13107U);
    }

    /* 27. Hold-to-Loop (`method == 2`) survives other buttons/D-Pad while held; Loop-Toggle (`method == 0`) cancels on button or D-Pad */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->macro[0].enabled        = 1U;
        cfg->macro[0].trigger_method = 2U; /* Hold-to-Loop on GL (M1) */
        cfg->macro[0].cycle_ms       = 20U;
        cfg->macro[0].step_count     = 1U;
        cfg->macro[0].steps[0]       = (cfw_macro_step_t){ GP_BTN_X, 30U, 20U };

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* 1. Hold GL -> starts looping X (30ms hold, 20ms gap) */
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert((out_st.buttons & GP_BTN_X) != 0U);

        /* 2. Tap A & D-Pad UP while still holding GL -> MUST NOT cancel Hold-to-Loop! */
        raw_st.buttons = GP_BTN_M1 | GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 110U);
        assert((out_st.buttons & GP_BTN_X) != 0U);

        raw_st.buttons = GP_BTN_M1;
        raw_st.dpad    = 0U; /* D-Pad UP */
        cfw_input_engine_tick(&raw_st, &out_st, 120U);
        assert((out_st.buttons & GP_BTN_X) != 0U);

        /* Advance through gap (130..149ms) into 2nd loop cycle (>=150ms) */
        raw_st.dpad = 8U;
        cfw_input_engine_tick(&raw_st, &out_st, 135U); /* In gap */
        assert((out_st.buttons & GP_BTN_X) == 0U);
        cfw_input_engine_tick(&raw_st, &out_st, 160U); /* Advances to next cycle */
        cfw_input_engine_tick(&raw_st, &out_st, 165U); /* Active in 2nd cycle hold phase */
        assert((out_st.buttons & GP_BTN_X) != 0U);

        /* 3. Release GL -> Hold-to-Loop stops immediately */
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 170U);
        assert((out_st.buttons & GP_BTN_X) == 0U);

        /* 4. Loop-Toggle (`method == 0`): D-Pad UP MUST cancel active loop; LS click MUST NOT */
        cfg->macro[0].trigger_method = 0U;
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 200U);
        assert((out_st.buttons & GP_BTN_X) != 0U);

        /* Release GL & click LS -> Loop-Toggle stays active */
        raw_st.buttons = GP_BTN_LS;
        cfw_input_engine_tick(&raw_st, &out_st, 208U);
        assert((out_st.buttons & GP_BTN_X) != 0U);

        /* Press D-Pad UP -> Loop-Toggle cancels immediately */
        raw_st.buttons = 0U;
        raw_st.dpad    = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 215U);
        assert((out_st.buttons & GP_BTN_X) == 0U);

        /* Restart Loop-Toggle, then press A -> Loop-Toggle cancels immediately */
        raw_st.dpad    = 8U;
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 300U);
        assert((out_st.buttons & GP_BTN_X) != 0U);
        raw_st.buttons = GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 310U);
        assert((out_st.buttons & GP_BTN_X) == 0U);
    }

    /* 28. Switch Classic BT 0x3F simple mode reports stick-only 80 ms flick & return within 10 ms */
    {
        uint32_t last_tx_ms = 0U;
        uint8_t  tx_valid   = 1U;
        int16_t  last_lx = 0, last_ly = 0, last_rx = 0, last_ry = 0;
        int      saw_deflected = 0, saw_recentered = 0;
        uint32_t first_deflect_ms = 0U;

        /* Idle for 20 ms -> no extra report before 250 ms keepalive */
        for (uint32_t t = 1U; t <= 20U; t++) {
            int chg = bt_edr_switch1_3f_input_changed(tx_valid, 0U, 0U, 8U, 8U,
                                                      0, last_lx, 0, last_ly, 0, last_rx, 0, last_ry);
            assert(!bt_edr_switch1_should_send_3f(chg, t - last_tx_ms));
        }
        /* Push LX to +32767 for 80 ms (t=21..100), then recenter (t=101..140) */
        for (uint32_t t = 21U; t <= 140U; t++) {
            int16_t lx = (t <= 100U) ? 32767 : 0;
            int chg = bt_edr_switch1_3f_input_changed(tx_valid, 0U, 0U, 8U, 8U,
                                                      lx, last_lx, 0, last_ly, 0, last_rx, 0, last_ry);
            if (bt_edr_switch1_should_send_3f(chg, t - last_tx_ms)) {
                last_tx_ms = t;
                last_lx    = lx;
                if (lx == 32767 && !saw_deflected) {
                    saw_deflected = 1;
                    first_deflect_ms = t;
                } else if (lx == 0 && saw_deflected) {
                    saw_recentered = 1;
                }
            }
        }
        assert(saw_deflected && first_deflect_ms == 21U && saw_recentered);

        /* Verify all four stick axes (LY, RX, RY) also trigger immediate 0x3F transmission */
        assert(bt_edr_switch1_3f_input_changed(1U, 0U, 0U, 8U, 8U, 0, 0, -16000, 0, 0, 0, 0, 0) == 1);
        assert(bt_edr_switch1_3f_input_changed(1U, 0U, 0U, 8U, 8U, 0, 0, 0, 0, 12000, 0, 0, 0) == 1);
        assert(bt_edr_switch1_3f_input_changed(1U, 0U, 0U, 8U, 8U, 0, 0, 0, 0, 0, 0, -12000, 0) == 1);
        assert(bt_edr_switch1_should_send_3f(1, 9U) == 0);
        assert(bt_edr_switch1_should_send_3f(1, 10U) == 1);
        assert(bt_edr_switch1_should_send_3f(0, 249U) == 0);
        assert(bt_edr_switch1_should_send_3f(0, 250U) == 1);
    }

    /* 29. Fast-scan edge latch captures 80 ms short A (stick cal save) & Home (reconnect) inside 200 ms window */
    {
        hw_input_fast_edge_t fe;
        hw_input_fast_edge_init(&fe, 0U);

        /* 29a. 80 ms (20 x 4 ms) A press strictly inside (0..200 ms) while stick cal is active */
        for (uint32_t t = 4U; t <= 196U; t += 4U) {
            uint32_t btns = (t >= 40U && t < 120U) ? GP_BTN_A : 0U;
            hw_input_fast_edge_sample(&fe, btns, 1U);
        }
        /* At t=200 ms raw button is already 0, yet latched A edge MUST be consumed once! */
        assert(hw_input_fast_edge_consume_stick_cal_a(&fe) == 1);
        assert(hw_input_fast_edge_consume_stick_cal_a(&fe) == 0);

        /* 29b. A pressed while stick cal is INACTIVE MUST NOT leak stale edge when cal starts later */
        hw_input_fast_edge_sample(&fe, GP_BTN_A, 0U);
        hw_input_fast_edge_sample(&fe, 0U, 0U);
        assert(hw_input_fast_edge_consume_stick_cal_a(&fe) == 0);

        /* 29c. CFG+A or Home+A during stick cal MUST NOT trigger save */
        hw_input_fast_edge_sample(&fe, GP_BTN_CFG | GP_BTN_A, 1U);
        hw_input_fast_edge_sample(&fe, 0U, 1U);
        assert(hw_input_fast_edge_consume_stick_cal_a(&fe) == 0);

        /* 29d. 80 ms (20 x 4 ms) Home press strictly inside (0..200 ms) latches reconnect edge */
        for (uint32_t t = 4U; t <= 196U; t += 4U) {
            uint32_t btns = (t >= 40U && t < 120U) ? GP_BTN_HOME : 0U;
            hw_input_fast_edge_sample(&fe, btns, 0U);
        }
        assert(hw_input_fast_edge_consume_home(&fe) == 1);
        assert(hw_input_fast_edge_consume_home(&fe) == 0);

        /* 29e. Holding Home across two 200 ms ticks triggers edge ONLY on first tick */
        hw_input_fast_edge_sample(&fe, GP_BTN_HOME, 0U);
        assert(hw_input_fast_edge_consume_home(&fe) == 1);
        hw_input_fast_edge_sample(&fe, GP_BTN_HOME, 0U);
        assert(hw_input_fast_edge_consume_home(&fe) == 0);
        hw_input_fast_edge_sample(&fe, 0U, 0U);

        /* 29f. X+Y+Home or CFG+Home combos MUST NOT latch standalone Home reconnect */
        hw_input_fast_edge_sample(&fe, GP_BTN_X | GP_BTN_Y | GP_BTN_HOME, 0U);
        hw_input_fast_edge_sample(&fe, 0U, 0U);
        hw_input_fast_edge_sample(&fe, GP_BTN_CFG | GP_BTN_HOME, 0U);
        hw_input_fast_edge_sample(&fe, 0U, 0U);
        assert(hw_input_fast_edge_consume_home(&fe) == 0);
    }

    /* 30. Exiting Amiibo 0x31 -> 0x30 (or MCU suspend / USB reset) immediately powers down NFC RF */
    {
        uint8_t tag_uid[HW_NFC_UID_LEN] = { 0x04U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U };
        uint8_t tag_buf[HW_NFC_NTAG215_BYTES];
        memset(tag_buf, 0xA5, sizeof(tag_buf));
        hw_nfc_set_virtual_tag(1, tag_uid, tag_buf);
        hw_nfc_power_down();

        /* 30a. Classic BT / protocol path: 0x31 poll -> 0x22(suspend) + 0x03(0x30) -> RF off immediately */
        switch1_proto_t sw_bt;
        switch1_proto_init(&sw_bt, 0U);
        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        uint8_t rep[64];
        uint8_t r31[SWITCH1_REPORT31_LEN];
        uint8_t r30[49];

        uint8_t cmd_mode31[12]   = { 0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x03U, 0x31U };
        uint8_t cmd_mcu_res[12]  = { 0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x22U, 0x01U };
        uint8_t cmd_nfc_cfg[15]  = { 0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x21U, 0x21U, 0x00U, 0x04U, 0x00U };
        uint8_t cmd_nfc_go[13]   = { 0x11U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x02U, 0x01U, 0x00U };
        uint8_t cmd_mcu_susp[12] = { 0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x22U, 0x00U };
        uint8_t cmd_mode30[12]   = { 0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0x03U, 0x30U };

        switch1_proto_handle_output(&sw_bt, &st, cmd_mode31, sizeof(cmd_mode31), rep, sizeof(rep));
        switch1_proto_handle_output(&sw_bt, &st, cmd_mcu_res, sizeof(cmd_mcu_res), rep, sizeof(rep));
        switch1_proto_handle_output(&sw_bt, &st, cmd_nfc_cfg, sizeof(cmd_nfc_cfg), rep, sizeof(rep));
        switch1_proto_handle_output(&sw_bt, &st, cmd_nfc_go, sizeof(cmd_nfc_go), rep, sizeof(rep));
        switch1_proto_build_report31(&sw_bt, &st, r31, 1000U);
        hw_nfc_info_t ni;
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 1U && sw_bt.nfc_state == 0x09U);

        /* An unrelated idle context MUST NOT turn off the active NFC RF! */
        switch1_proto_t sw_idle;
        switch1_proto_init(&sw_idle, 0U);
        switch1_proto_poll_nfc_shutdown(&sw_idle);
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 1U);

        /* Suspend MCU + immediately switch back to 0x30 -> RF MUST shut down without another 0x31! */
        switch1_proto_handle_output(&sw_bt, &st, cmd_mcu_susp, sizeof(cmd_mcu_susp), rep, sizeof(rep));
        switch1_proto_handle_output(&sw_bt, &st, cmd_mode30, sizeof(cmd_mode30), rep, sizeof(rep));
        switch1_proto_build_report30(&sw_bt, &st, r30, sizeof(r30));
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 0U && sw_bt.nfc_state == 0x00U);

        /* 30b. USB Switch path: 0x31 active RF -> 0x22(0) + 0x03(0x30) -> usb_switch1_tick turns RF off */
        const usb_profile_t *prof = usb_switch1_profile();
        g_mock_usb_profile = prof;
        g_mock_usb_configured = 1U;
        g_mock_usb_tx_busy = 0U;
        prof->on_reset();
        prof->on_configured(1U);
        prof->on_ep_rx(1U, cmd_mode31, sizeof(cmd_mode31));
        prof->on_ep_rx(1U, cmd_mcu_res, sizeof(cmd_mcu_res));
        prof->on_ep_rx(1U, cmd_nfc_cfg, sizeof(cmd_nfc_cfg));
        prof->on_ep_rx(1U, cmd_nfc_go, sizeof(cmd_nfc_go));
        g_mock_ms = 2000U;
        for (uint32_t k = 0U; k < 16U; k++) {
            g_mock_usb_tx_busy = 0U;
            g_mock_ms += 20U;
            usb_switch1_tick(&st);
        }
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 1U);

        prof->on_ep_rx(1U, cmd_mcu_susp, sizeof(cmd_mcu_susp));
        prof->on_ep_rx(1U, cmd_mode30, sizeof(cmd_mode30));
        g_mock_usb_tx_busy = 0U;
        g_mock_ms += 20U;
        usb_switch1_tick(&st);
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 0U);

        /* 30c. USB reset while 0x31 RF is active also powers down RF on next tick */
        prof->on_ep_rx(1U, cmd_mode31, sizeof(cmd_mode31));
        prof->on_ep_rx(1U, cmd_mcu_res, sizeof(cmd_mcu_res));
        prof->on_ep_rx(1U, cmd_nfc_cfg, sizeof(cmd_nfc_cfg));
        prof->on_ep_rx(1U, cmd_nfc_go, sizeof(cmd_nfc_go));
        for (uint32_t k = 0U; k < 16U; k++) {
            g_mock_usb_tx_busy = 0U;
            g_mock_ms += 20U;
            usb_switch1_tick(&st);
        }
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 1U);
        prof->on_reset();
        g_mock_usb_configured = 0U;
        usb_switch1_tick(&st);
        hw_nfc_get_info(&ni);
        assert(ni.rf_active == 0U);
        g_mock_usb_configured = 1U;
    }

    /* 31. App motion axial exchange (`0x6A/0x29`) swaps horizontal & vertical aim-assist stick axes */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->motion.map_sw     = 1U;
        cfg->motion.method     = 0U; /* Always active */
        cfg->motion.map_model  = 2U; /* Right stick */
        cfg->motion.horiz_axis = 0U; /* Yaw (gz) */
        cfg->motion.sens       = 45U;
        cfg->motion.deadzone   = 0U;
        cfg->motion.x_prop     = 50U;
        cfg->motion.y_prop     = 50U;

        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* OFF: pure horizontal yaw (gz=-400) -> (+X, 0); pure pitch (gx=+400) -> (0, +Y) */
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -400 };
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert(out_st.rx == 5625 && out_st.ry == 0);

        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 400, 0, 0 };
        cfw_input_engine_tick(&raw_st, &out_st, 105U);
        assert(out_st.rx == 0 && out_st.ry == 5625);

        /* Enable axial exchange via BLE `0x6A/0x29` -> query `0x6A/0x2A` reads back 1 */
        uint8_t set_ax[6] = { 0x06U, 0x6AU, 0x29U, 0x00U, 0x01U, 0x91U };
        uint8_t qry_ax[5] = { 0x05U, 0x6AU, 0x2AU, 0x00U, 0x92U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_ax, sizeof(set_ax));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_ax, sizeof(qry_ax));
        assert(g_cap_cnt == 2U && g_cap_pkts[1].data[1] == 0x6AU
               && g_cap_pkts[1].data[2] == 0x2AU && g_cap_pkts[1].data[4] == 0x01U);

        /* ON: same horizontal yaw (gz=-400) MUST map to (0, +Y); same pitch (gx=+400) -> (+X, 0)! */
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -400 };
        cfw_input_engine_tick(&raw_st, &out_st, 110U);
        assert(out_st.rx == 0 && out_st.ry == 5625);

        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 400, 0, 0 };
        cfw_input_engine_tick(&raw_st, &out_st, 115U);
        assert(out_st.rx == 5625 && out_st.ry == 0);
    }

    /* 32. Wireless disconnect after >30 s connected idle gets full 30 s reconnect grace window */
    {
        hw_power_sleep_fsm_t fsm;
        hw_power_sleep_fsm_init(&fsm, 1000U, 0U);
        uint8_t  st_out = 0U;
        uint32_t idle_out = 0U, lim_out = 0U;

        /* Connected & idle for 45 s (sleep_min = 10 min -> still awake) */
        assert(hw_power_sleep_fsm_eval(&fsm, 1200U, 0U, 0U, 1U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(hw_power_sleep_fsm_eval(&fsm, 46000U, 0U, 0U, 1U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(idle_out == 45000U && lim_out == 600000U);

        /* Wireless link drops at t=46,200 ms -> MUST NOT sleep immediately! */
        assert(hw_power_sleep_fsm_eval(&fsm, 46200U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(idle_out == 0U && lim_out == HW_POWER_DISCONN_SLEEP_MS);

        /* Still awake throughout the 30 s disconnect grace window (up to t=76,000 ms) */
        assert(hw_power_sleep_fsm_eval(&fsm, 76000U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);

        /* Sleeps cleanly with HW_SLEEP_DISCONN_TIMEOUT once full 30 s elapsed (t=76,200 ms) */
        assert(hw_power_sleep_fsm_eval(&fsm, 76200U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_DISCONN_TIMEOUT);

        /* Unplugging from USB charge-only cable after 60 s idle also gets full 30 s grace */
        hw_power_sleep_fsm_init(&fsm, 1000U, 1U);
        assert(hw_power_sleep_fsm_eval(&fsm, 61000U, 1U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(hw_power_sleep_fsm_eval(&fsm, 61200U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(hw_power_sleep_fsm_eval(&fsm, 91000U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_NONE);
        assert(hw_power_sleep_fsm_eval(&fsm, 91200U, 0U, 0U, 0U, 0U, 10U,
                                       &st_out, &idle_out, &lim_out) == HW_SLEEP_DISCONN_TIMEOUT);
    }

    /* 33. Xbox BLE HOGP retries dropped/deferred key-release on next 4 ms tick (never stalls 250 ms) */
    {
        bt_ble_hogp_on_disconnect();
        bt_ble_hogp_on_connect(0x0041U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_hogp_att_write_cb(0x0041U, 0x003BU, 0U, 0U, ccc_on, 2U); /* HOGP_H_RPT1_CCC */

        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        g_mock_att_remain    = 512;
        g_mock_att_fail_next = 0;
        g_cap_cnt            = 0U;

        /* 33a. Press Xbox B (GP_BTN_A -> bit1 in byte 13) -> delivered immediately */
        st.buttons = GP_BTN_A;
        g_mock_ms  = 5000U;
        bt_ble_hogp_tick(&st, g_mock_ms);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 1U && g_cap_pkts[0].handle == 0x003AU
               && (g_cap_pkts[0].data[13] & 0x02U) != 0U);

        /* Release A while ATT TX buffer is temporarily full (remain=0) -> deferred */
        st.buttons        = 0U;
        g_mock_att_remain = 0;
        g_mock_ms         = 5004U;
        bt_ble_hogp_tick(&st, g_mock_ms);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 1U);

        /* 4 ms later (5008 ms, NOT 5250 ms!), buffer frees -> tick wakes btstack & delivers release! */
        g_mock_att_remain = 512;
        g_mock_ms         = 5008U;
        uint32_t wakes_before = g_run_loop_resumes;
        bt_ble_hogp_tick(&st, g_mock_ms);
        assert(g_run_loop_resumes > wakes_before);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 2U && g_cap_pkts[1].handle == 0x003AU
               && g_cap_pkts[1].data[13] == 0x00U);

        /* 33b. Transient ble_op_att_send_data failure on release ALSO retries in 4 ms (not 250 ms)! */
        st.buttons = GP_BTN_A;
        g_mock_ms  = 5020U;
        bt_ble_hogp_tick(&st, g_mock_ms);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 3U && (g_cap_pkts[2].data[13] & 0x02U) != 0U);

        st.buttons           = 0U;
        g_mock_att_fail_next = 1;
        g_mock_ms            = 5024U;
        bt_ble_hogp_tick(&st, g_mock_ms);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 3U);

        g_mock_ms = 5028U;
        wakes_before = g_run_loop_resumes;
        bt_ble_hogp_tick(&st, g_mock_ms);
        assert(g_run_loop_resumes > wakes_before);
        bt_ble_hogp_run_in_btstack();
        assert(g_cap_cnt == 4U && g_cap_pkts[3].data[13] == 0x00U);

        bt_ble_hogp_on_disconnect();
    }

    /* 34. Back-paddle multi-key combo turbo pulses ALL mapped targets (buttons + D-Pad + stick) */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Remap M1 (GL) via 0x6C/10 to 3-key combo: A + B + D-Pad UP (plus 2nd group LStick Right 0xE2) */
        uint8_t map_m1[15] = {
            15U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 2U,
            0x00U, 3U, KR_KEY_A, KR_KEY_B, KR_KEY_UP,
            0x00U, 1U, 0xE2U,
            0x95U
        };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map_m1, sizeof(map_m1));

        /* Enable Semi-Auto Turbo (10 Hz -> 100 ms period: 0..49 ON, 50..99 OFF) on M1 */
        int tidx = cfw_cfg_find_turbo_idx(KR_KEY_M1);
        assert(tidx >= 0);
        cfw_cfg_mut()->turbo[tidx].mode    = 0U;  /* Semi-Auto */
        cfw_cfg_mut()->turbo[tidx].rate_hz = 10U; /* 100 ms period */

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad    = 8U;
        raw_st.buttons = GP_BTN_M1;

        /* ON phase (t=100, phase=0 < 50): ALL mapped targets MUST be asserted */
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U && out_st.lx == 32767);

        /* OFF phase (t=160, phase=60 >= 50): ALL mapped targets MUST clear (not just first key A!) */
        cfw_input_engine_tick(&raw_st, &out_st, 160U);
        assert(out_st.buttons == 0U && out_st.dpad == 8U && out_st.lx == 0);

        /* Next ON phase (t=210, phase=10 < 50): ALL mapped targets pulse back ON together */
        cfw_input_engine_tick(&raw_st, &out_st, 210U);
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U && out_st.lx == 32767);

        /* Release M1, switch to Full-Auto Turbo (`mode == 1`), tap M1 once -> latches ALL targets */
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 220U);
        cfw_cfg_mut()->turbo[tidx].mode = 1U;
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 300U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 310U); /* phase=10 -> ON while M1 released */
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U && out_st.lx == 32767);
        cfw_input_engine_tick(&raw_st, &out_st, 360U); /* phase=60 -> OFF while M1 released */
        assert(out_st.buttons == 0U && out_st.dpad == 8U && out_st.lx == 0);
    }

    /* 35. Muted haptics channels (`gain == 0`) report inactive so low-battery protection still runs */
    {
        hw_haptics_init(0, 0);
        hw_haptics_set_lr_level(0U, 0U);
        hw_haptics_set_xbox(255U, 255U, 0U, 0U, 500U, 1000U);
        assert(hw_haptics_is_active() == 0U);

        /* Left=0%, Right=100%: left-only rumble is inactive, right rumble is active */
        hw_haptics_set_lr_level(0U, 100U);
        hw_haptics_set_xbox(255U, 0U, 0U, 0U, 500U, 1100U);
        assert(hw_haptics_is_active() == 0U);
        hw_haptics_set_xbox(0U, 255U, 0U, 0U, 500U, 1200U);
        assert(hw_haptics_is_active() == 1U);

        /* Left=100%, Right=0%: right-only rumble is inactive, left rumble is active */
        hw_haptics_set_lr_level(100U, 0U);
        hw_haptics_set_xbox(0U, 255U, 0U, 0U, 500U, 1300U);
        assert(hw_haptics_is_active() == 0U);
        hw_haptics_set_xbox(255U, 0U, 0U, 0U, 500U, 1400U);
        assert(hw_haptics_is_active() == 1U);

        hw_haptics_stop();
        assert(hw_haptics_is_active() == 0U);
    }

    /* 36. Back-paddle combo turbo OFF-phase never drops physically held buttons */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* Remap GL (M1) to A + B + D-Pad UP, enable 10 Hz Full-Auto Turbo on GL */
        uint8_t map_m1[12] = { 12U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 1U, 0x00U, 3U, KR_KEY_A, KR_KEY_B, KR_KEY_UP, 0x96U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map_m1, sizeof(map_m1));
        int tidx = cfw_cfg_find_turbo_idx(KR_KEY_M1);
        assert(tidx >= 0);
        cfw_cfg_mut()->turbo[tidx].mode    = 1U;  /* Full-Auto */
        cfw_cfg_mut()->turbo[tidx].rate_hz = 10U; /* 100 ms period */

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* Hold physical B, tap & release GL to start Full-Auto turbo while keeping physical B held */
        raw_st.buttons = GP_BTN_B;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert(out_st.buttons == GP_BTN_B);

        raw_st.buttons = GP_BTN_B | GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 200U); /* phase=0 -> ON */
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U);

        raw_st.buttons = GP_BTN_B; /* GL released, physical B STILL held */
        cfw_input_engine_tick(&raw_st, &out_st, 260U); /* phase=60 -> OFF */
        /* Physical B MUST remain held; GL's A and D-Pad UP cleanly drop! */
        assert(out_st.buttons == GP_BTN_B && out_st.dpad == 8U);

        cfw_input_engine_tick(&raw_st, &out_st, 310U); /* phase=10 -> ON */
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U);

        /* Release physical B: now OFF phase clears all outputs cleanly */
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 360U); /* phase=60 -> OFF */
        assert(out_st.buttons == 0U && out_st.dpad == 8U);

        /* Same guarantee in Semi-Auto (`mode == 0`) while holding GL + physical B */
        cfw_cfg_mut()->turbo[tidx].mode = 0U;
        raw_st.buttons = GP_BTN_B | GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 500U); /* ON */
        assert(out_st.buttons == (GP_BTN_A | GP_BTN_B) && out_st.dpad == 0U);
        cfw_input_engine_tick(&raw_st, &out_st, 560U); /* OFF */
        assert(out_st.buttons == GP_BTN_B && out_st.dpad == 8U);
    }

    /* 37. Releasing CFG before GL (or action key) after CFG+key Full-Auto toggle never starts turbo prematurely */
    {
        cfw_cfg_reset_defaults(1); /* Default GL (M1) -> B */
        cfw_input_engine_init();
        int m1_tidx = cfw_cfg_find_turbo_idx(KR_KEY_M1);
        int a_tidx  = cfw_cfg_find_turbo_idx(KR_KEY_A);
        assert(m1_tidx >= 0 && a_tidx >= 0);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* 37a. CFG+GL twice: Off -> Semi-Auto -> Full-Auto, releasing CFG BEFORE GL on the 2nd toggle */
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        raw_st.buttons = GP_BTN_CFG | GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 110U); /* Off -> Semi */
        assert(cfw_cfg_get()->turbo[m1_tidx].mode == 0U);
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 120U);
        raw_st.buttons = GP_BTN_CFG | GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 130U); /* Semi -> Full-Auto */
        assert(cfw_cfg_get()->turbo[m1_tidx].mode == 1U);

        /* Release CFG FIRST while GL stays held -> MUST NOT start Full-Auto or output B */
        cfw_input_status_t ist;
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 140U);
        cfw_input_get_status(&ist);
        assert(out_st.buttons == 0U && ist.turbo_firing == 0U);

        /* Release GL (hands off) -> MUST stay completely idle */
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 150U);
        cfw_input_engine_tick(&raw_st, &out_st, 200U);
        cfw_input_get_status(&ist);
        assert(out_st.buttons == 0U && ist.turbo_firing == 0U);

        /* Next fresh GL press & release -> NOW Full-Auto starts cleanly */
        raw_st.buttons = GP_BTN_M1;
        cfw_input_engine_tick(&raw_st, &out_st, 300U);
        cfw_input_get_status(&ist);
        assert(out_st.buttons == GP_BTN_B && ist.turbo_firing == 1U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 310U);
        cfw_input_get_status(&ist);
        assert(out_st.buttons == GP_BTN_B && ist.turbo_firing == 1U);

        /* 37b. Same guard for CFG+A switching A to Full-Auto with CFG released before A */
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 400U);
        raw_st.buttons = GP_BTN_CFG | GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 410U); /* Off -> Semi */
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 420U);
        raw_st.buttons = GP_BTN_CFG | GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 430U); /* Semi -> Full-Auto */
        assert(cfw_cfg_get()->turbo[a_tidx].mode == 1U);

        raw_st.buttons = GP_BTN_A; /* Release CFG first while A stays held */
        cfw_input_engine_tick(&raw_st, &out_st, 440U);
        raw_st.buttons = 0U; /* Release A (hands off) */
        cfw_input_engine_tick(&raw_st, &out_st, 450U);
        assert((out_st.buttons & GP_BTN_A) == 0U);
        /* Next fresh tap on A starts Full-Auto cleanly */
        raw_st.buttons = GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 500U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 510U);
        assert((out_st.buttons & GP_BTN_A) != 0U);
    }

    /* 38. [P1] Holding front M (M3) for Semi-Auto Turbo NEVER enters 3s recording or clears GL/GR macros at 6s */
    {
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        assert(cfw_cfg_store_init() == 0);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();

        /* Save active macros on GL (M1) and GR (M2) */
        cfg->macro[0].enabled        = 1U;
        cfg->macro[0].trigger_method = 1U;
        cfg->macro[0].step_count     = 1U;
        cfg->macro[0].steps[0]       = (cfw_macro_step_t){ GP_BTN_X, 40U, 20U };
        cfg->macro[1].enabled        = 1U;
        cfg->macro[1].trigger_method = 1U;
        cfg->macro[1].step_count     = 1U;
        cfg->macro[1].steps[0]       = (cfw_macro_step_t){ GP_BTN_Y, 40U, 20U };

        /* Remap M3 -> A (disables M3 default sleep macro) and enable 10 Hz Semi-Auto Turbo on M3 */
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        uint8_t map_m3_a[10] = { 10U, 0x6CU, 0x10U, 0x00U, KR_KEY_M3, 1U, 0x00U, 1U, KR_KEY_A, 0xA7U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, map_m3_a, sizeof(map_m3_a));
        int m3_tidx = cfw_cfg_find_turbo_idx(KR_KEY_M3);
        assert(m3_tidx >= 0);
        cfg->turbo[m3_tidx].mode    = 0U;  /* Semi-Auto Hold-to-Turbo */
        cfg->turbo[m3_tidx].rate_hz = 10U; /* 100 ms period */
        cfw_cfg_mark_dirty(100U);
        assert(cfw_cfg_flush_until_clean() == 0);

        /* Hold M3 alone continuously for 7.0 seconds (0..7000 ms, past both 3s record & 6s clear-all!) */
        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad    = 8U;
        raw_st.buttons = GP_BTN_M3;
        uint32_t on_hits = 0U, off_hits = 0U;
        for (uint32_t t = 1000U; t <= 8000U; t += 20U) {
            cfw_input_engine_tick(&raw_st, &out_st, t);
            cfw_input_status_t ist;
            cfw_input_get_status(&ist);
            assert(ist.macro_recording == (uint8_t)CFW_MACRO_REC_IDLE);
            if (out_st.buttons == GP_BTN_A) on_hits++;
            else if (out_st.buttons == 0U)  off_hits++;
        }
        assert(on_hits > 100U && off_hits > 100U);

        /* GL & GR macros MUST remain 100% intact even after flush + simulated reboot! */
        assert(cfw_cfg_get()->macro[0].enabled == 1U && cfw_cfg_get()->macro[0].step_count == 1U);
        assert(cfw_cfg_get()->macro[1].enabled == 1U && cfw_cfg_get()->macro[1].step_count == 1U);
        assert(cfw_cfg_flush_until_clean() == 0);
        assert(cfw_cfg_store_init() == 0);
        assert(cfw_cfg_get()->macro[0].enabled == 1U && cfw_cfg_get()->macro[0].steps[0].key_mask == GP_BTN_X);
        assert(cfw_cfg_get()->macro[1].enabled == 1U && cfw_cfg_get()->macro[1].steps[0].key_mask == GP_BTN_Y);
    }

    /* 39. Remapped normal key (`A -> B`) with Turbo on `A` triggers from physical `A` and pulses `B`, never from `GR -> A` */
    {
        cfw_cfg_reset_defaults(1); /* Default GR (M2) -> A */
        cfw_input_engine_init();
        assert(cfw_cfg_set_single_remap(KR_KEY_A, KR_KEY_B) == 0);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* Enable Semi-Auto Turbo on physical A via CFG+A */
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        raw_st.buttons = GP_BTN_CFG | GP_BTN_A;
        cfw_input_engine_tick(&raw_st, &out_st, 110U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 120U);

        /* Hold physical A for 500 ms -> MUST pulse B (both ON and OFF samples), never steady B */
        raw_st.buttons = GP_BTN_A;
        uint32_t b_on = 0U, b_off = 0U;
        for (uint32_t t = 200U; t < 700U; t += 4U) {
            cfw_input_engine_tick(&raw_st, &out_st, t);
            assert((out_st.buttons & GP_BTN_A) == 0U);
            if (out_st.buttons == GP_BTN_B) b_on++;
            else if (out_st.buttons == 0U)  b_off++;
        }
        assert(b_on > 30U && b_off > 30U);

        /* Release A, then hold GR (default mapped to A) for 500 ms -> steady A, ZERO turbo! */
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 720U);
        raw_st.buttons = GP_BTN_M2;
        for (uint32_t t = 800U; t < 1300U; t += 4U) {
            cfw_input_engine_tick(&raw_st, &out_st, t);
            cfw_input_status_t ist;
            cfw_input_get_status(&ist);
            assert(out_st.buttons == GP_BTN_A && ist.turbo_firing == 0U);
        }
    }

    /* 40. `0x86/02` advertises gamepad-only mapper capability (0x01) & `0x6C/10` rejects mouse/kbd groups */
    {
        cfw_cfg_reset_defaults(1); /* Default M1 (GL) -> B */
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* 40a. QueryMapperSupportReq (0x86/02) -> byte 0 of payload (pkt[5]) MUST be 0x01 (gamepad only) */
        g_cap_cnt = 0U;
        uint8_t q86_02[4] = { 0x04U, 0x86U, 0x02U, 0xC1U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, q86_02, sizeof(q86_02));
        assert(g_cap_cnt >= 1U && g_cap_pkts[0].data[1] == 0x86U
               && g_cap_pkts[0].data[2] == 0x02U && g_cap_pkts[0].data[5] == 0x01U);

        /* 40b. Mouse group (type=1) and Keyboard group (type=2) MUST be rejected with status 0x02
         * and MUST leave existing M1 -> B mapping untouched! */
        uint8_t set_mouse[10] = { 10U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 1U, 0x01U, 1U, 0x01U, 0xC2U };
        uint8_t set_kbd[10]   = { 10U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 1U, 0x02U, 1U, 0x04U, 0xC3U };
        uint8_t set_mix[13]   = { 13U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 2U, 0x00U, 1U, KR_KEY_A, 0x02U, 1U, 0x04U, 0xC4U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_mouse, sizeof(set_mouse));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_kbd, sizeof(set_kbd));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_mix, sizeof(set_mix));
        assert(g_cap_cnt == 3U
               && g_cap_pkts[0].data[4] == 0x02U
               && g_cap_pkts[1].data[4] == 0x02U
               && g_cap_pkts[2].data[4] == 0x02U);
        assert(cfw_cfg_get_single_remap(KR_KEY_M1) == KR_KEY_B);

        /* 40c. Gamepad group (type=0) succeeds (0x00) and outputs cleanly */
        g_cap_cnt = 0U;
        uint8_t set_gp[10] = { 10U, 0x6CU, 0x10U, 0x00U, KR_KEY_M1, 1U, 0x00U, 1U, KR_KEY_A, 0xC5U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_gp, sizeof(set_gp));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 0x00U);
        assert(cfw_cfg_get_single_remap(KR_KEY_M1) == KR_KEY_A);
    }

    /* 41. Motion 3-point curve (`0x6A/0x1E`) & outer deadzone (`0x6A/0x24`) shape gyro-to-stick output */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->motion.map_sw     = 1U;
        cfg->motion.method     = 0U; /* Always active */
        cfg->motion.map_model  = 2U; /* Right stick */
        cfg->motion.horiz_axis = 0U; /* Yaw (gz) */
        cfg->motion.sens       = 45U;
        cfg->motion.deadzone   = 0U;
        cfg->motion.x_prop     = 50U;
        cfg->motion.y_prop     = 50U;

        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* Linear baseline across 4 angular-velocity tiers (outer_dz=100, linear curve 20/50/80) */
        static const int16_t gz_tiers[4] = { -200, -400, -1200, -2400 };
        int16_t lin_out[4];
        for (uint32_t k = 0U; k < 4U; k++) {
            raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, gz_tiers[k] };
            cfw_input_engine_tick(&raw_st, &out_st, 100U + k * 5U);
            lin_out[k] = out_st.rx;
        }
        assert(lin_out[0] == 2812 && lin_out[1] == 5625 && lin_out[2] == 16875 && lin_out[3] == 32767);

        /* 41a. Lower 3-point curve via BLE `0x6A/0x1C` to (20->5, 50->15, 80->40) -> attenuates tiers 0..2 */
        uint8_t set_curve[11] = { 11U, 0x6AU, 0x1CU, 0x00U, 20U, 5U, 50U, 15U, 80U, 40U, 0xD1U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_curve, sizeof(set_curve));
        for (uint32_t k = 0U; k < 3U; k++) {
            raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, gz_tiers[k] };
            cfw_input_engine_tick(&raw_st, &out_st, 200U + k * 5U);
            assert(out_st.rx > 0 && out_st.rx < (lin_out[k] / 2));
        }

        /* 41b. Restore linear curve & set outer_dz = 50% via BLE `0x6A/0x24` -> caps high tiers at 16383 */
        uint8_t lin_curve[11] = { 11U, 0x6AU, 0x1CU, 0x00U, 20U, 20U, 50U, 50U, 80U, 80U, 0xD2U };
        uint8_t set_odz50[6]  = { 6U,  0x6AU, 0x24U, 0x00U, 50U, 0xD3U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, lin_curve, sizeof(lin_curve));
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_odz50, sizeof(set_odz50));
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -400 };
        cfw_input_engine_tick(&raw_st, &out_st, 300U);
        assert(out_st.rx == 5625);
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -2400 };
        cfw_input_engine_tick(&raw_st, &out_st, 305U);
        assert(out_st.rx == 16383);
    }

    /* 42. High-speed diagonal gyro aiming preserves exact 1:2 vector direction under 50% & 100% outer_dz */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->motion.map_sw     = 1U;
        cfg->motion.method     = 0U;
        cfg->motion.map_model  = 2U;
        cfg->motion.horiz_axis = 0U;
        cfg->motion.sens       = 45U;
        cfg->motion.deadzone   = 0U;
        cfg->motion.x_prop     = 50U;
        cfg->motion.y_prop     = 50U;
        cfg->motion.outer_dz   = 50U;

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;

        /* 1:2 diagonal ratio across 1x, 2x, 4x high angular speeds -> MUST keep ~7326 / ~14653 (NEVER 45 deg!) */
        static const int16_t diag_pairs[3][2] = {
            { -800,  1600 },
            { -1600, 3200 },
            { -3200, 6400 },
        };
        for (uint32_t k = 0U; k < 3U; k++) {
            raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, diag_pairs[k][1], 0, diag_pairs[k][0] };
            cfw_input_engine_tick(&raw_st, &out_st, 100U + k * 5U);
            assert(out_st.rx >= 7320 && out_st.rx <= 7332);
            assert(out_st.ry >= 14646 && out_st.ry <= 14660);
        }

        /* Same exact 1:2 direction preserved at 100% outer_dz (~14653 / ~29307) */
        cfg->motion.outer_dz = 100U;
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 6400, 0, -3200 };
        cfw_input_engine_tick(&raw_st, &out_st, 120U);
        assert(out_st.rx >= 14646 && out_st.rx <= 14660);
        assert(out_st.ry >= 29298 && out_st.ry <= 29315);
    }

    /* 43. Motion axis proportion (`0x6A/0x22` & `0x6A/0x23`) honors explicit 0% & 100% single-axis mute */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->motion.map_sw     = 1U;
        cfg->motion.method     = 0U;
        cfg->motion.map_model  = 2U;
        cfg->motion.horiz_axis = 0U;
        cfg->motion.sens       = 45U;
        cfg->motion.deadzone   = 0U;

        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 400, 0, -400 };

        /* 43a. Set ratio = 0% (x_prop=0, y_prop=100) -> 0x6A/0x23 MUST read back 0, X output MUST be 0 */
        uint8_t set_r0[6]  = { 6U, 0x6AU, 0x22U, 0x00U, 0U,   0xE1U };
        uint8_t qry_r[5]   = { 5U, 0x6AU, 0x23U, 0x00U, 0xE2U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_r0, sizeof(set_r0));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 0x00U);
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_r, sizeof(qry_r));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x6AU &&
               g_cap_pkts[0].data[2] == 0x23U && g_cap_pkts[0].data[4] == 0U);
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert(out_st.rx == 0 && out_st.ry == 11250);

        /* 43b. Set ratio = 100% (x_prop=100, y_prop=0) -> 0x6A/0x23 MUST read back 100, Y output MUST be 0 */
        uint8_t set_r100[6] = { 6U, 0x6AU, 0x22U, 0x00U, 100U, 0xE3U };
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_r100, sizeof(set_r100));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 0x00U);
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_r, sizeof(qry_r));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 100U);
        cfw_input_engine_tick(&raw_st, &out_st, 105U);
        assert(out_st.rx == 11250 && out_st.ry == 0);

        /* 43c. Uninitialized legacy (0, 0) pair safely falls back to 50/50 in both query & mapping */
        cfg->motion.x_prop = 0U;
        cfg->motion.y_prop = 0U;
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_r, sizeof(qry_r));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[4] == 50U);
        cfw_input_engine_tick(&raw_st, &out_st, 110U);
        assert(out_st.rx == 5625 && out_st.ry == 5625);
    }

    /* 44. Factory reset (`0x05/01`) re-enumerates wired Xbox USB (X360 & GIP) when poll rate reverts */
    {
        cfw_cfg_reset_defaults(1);
        bt_ble_kr_sync_from_cfg();
        usb_xbox360_set_poll_rate_hz(1000U);
        usb_xbox_gip_set_poll_rate_hz(1000U);

        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);
        uint16_t drain_hz = 0U;
        (void)bt_ble_kr_consume_poll_rate(&drain_hz);
        (void)bt_ble_kr_consume_cfg_reset();

        uint8_t set_125[7]   = { 7U, 0x84U, 0x08U, 0x03U, 0x00U, 0x7DU, 0xF1U };
        uint8_t qry_poll[5]  = { 5U, 0x84U, 0x09U, 0x03U, 0xF2U };
        uint8_t reset_cmd[5] = { 5U, 0x05U, 0x01U, 0x03U, 0xF3U };

        /* 44a. Both X360 (is_gip=0) and GIP (is_gip=1) wired modes: 125Hz -> 0x05/01 reset -> exactly 1 reattach */
        for (uint8_t is_gip = 0U; is_gip < 2U; is_gip++) {
            uint8_t host_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                                     : usb_xbox360_get_poll_interval_ms();
            assert(host_iv == 1U);

            /* Lower poll rate to 125 Hz via BLE 0x84/08 */
            bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_125, sizeof(set_125));
            uint16_t hz = 0U;
            assert(bt_ble_kr_consume_poll_rate(&hz) == 1 && hz == 125U);
            uint8_t prev_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                                     : usb_xbox360_get_poll_interval_ms();
            usb_xbox_gip_set_poll_rate_hz(hz);
            usb_xbox360_set_poll_rate_hz(hz);
            uint8_t new_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                                    : usb_xbox360_get_poll_interval_ms();
            assert(cfw_arb_xbox_poll_needs_reenum(1U, 1U, prev_iv, new_iv) == 1U);
            host_iv = new_iv;
            assert(host_iv == 8U);
            assert(usb_xbox360_profile()->cfg_desc[41] == 8U);
            assert(usb_xbox_gip_profile()->cfg_desc[31] == 8U);
            assert(usb_xbox_gip_profile()->cfg_desc[54] == 8U);

            /* Factory reset via BLE 0x05/01 -> restores 1000 Hz, MUST trigger exactly 1 USB re-enum */
            bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, reset_cmd, sizeof(reset_cmd));
            g_cap_cnt = 0U;
            bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_poll, sizeof(qry_poll));
            assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x84U &&
                   g_cap_pkts[0].data[2] == 0x09U &&
                   (((uint16_t)g_cap_pkts[0].data[4] << 8) | g_cap_pkts[0].data[5]) == 1000U);

            uint32_t reattaches = 0U;
            /* Run exact main.c order: consume_poll_rate then consume_cfg_reset */
            if (bt_ble_kr_consume_poll_rate(&hz)) {
                assert(hz == 1000U);
                prev_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                                 : usb_xbox360_get_poll_interval_ms();
                usb_xbox_gip_set_poll_rate_hz(hz);
                usb_xbox360_set_poll_rate_hz(hz);
                new_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                                : usb_xbox360_get_poll_interval_ms();
                if (cfw_arb_xbox_poll_needs_reenum(1U, 1U, prev_iv, new_iv)) {
                    reattaches++;
                    host_iv = new_iv;
                }
            }
            assert(bt_ble_kr_consume_cfg_reset() == 1);
            prev_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                             : usb_xbox360_get_poll_interval_ms();
            usb_xbox_gip_set_poll_rate_hz(cfw_cfg_get()->poll_rate_hz);
            usb_xbox360_set_poll_rate_hz(cfw_cfg_get()->poll_rate_hz);
            new_iv = is_gip ? usb_xbox_gip_get_poll_interval_ms()
                            : usb_xbox360_get_poll_interval_ms();
            if (cfw_arb_xbox_poll_needs_reenum(1U, 1U, prev_iv, new_iv)) {
                reattaches++;
                host_iv = new_iv;
            }
            assert(reattaches == 1U && host_iv == 1U);
            assert(usb_xbox360_profile()->cfg_desc[41] == 1U);
            assert(usb_xbox_gip_profile()->cfg_desc[31] == 1U);
            assert(usb_xbox_gip_profile()->cfg_desc[54] == 1U);
        }

        /* 44b. Reset when already at 1000 Hz triggers 0 reattachments; non-Xbox/unplugged triggers 0 */
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, reset_cmd, sizeof(reset_cmd));
        assert(bt_ble_kr_consume_poll_rate(&drain_hz) == 0);
        assert(bt_ble_kr_consume_cfg_reset() == 1);
        assert(cfw_arb_xbox_poll_needs_reenum(1U, 1U, 1U, 1U) == 0U);
        assert(cfw_arb_xbox_poll_needs_reenum(0U, 1U, 8U, 1U) == 0U);
        assert(cfw_arb_xbox_poll_needs_reenum(1U, 0U, 8U, 1U) == 0U);
    }

    /* 45. Short-travel stick calibration saturates cleanly without 32-bit overflow sign flip */
    {
        hw_axis_cal_t short_cal = { 1548U, 2048U, 2548U };
        /* Positive over-travel across 2548..4095 (incl. 3030 -> 3100 repro) MUST stay +32767 */
        assert(hw_input_normalize_axis(2548U, &short_cal, 0, 0U, 5U, 95U) == 32767);
        assert(hw_input_normalize_axis(3030U, &short_cal, 0, 0U, 5U, 95U) == 32767);
        assert(hw_input_normalize_axis(3100U, &short_cal, 0, 0U, 5U, 95U) == 32767);
        assert(hw_input_normalize_axis(4095U, &short_cal, 0, 0U, 5U, 95U) == 32767);
        /* Negative over-travel across 1548..0 MUST stay -32768 */
        assert(hw_input_normalize_axis(1548U, &short_cal, 0, 0U, 5U, 95U) == -32768);
        assert(hw_input_normalize_axis(1000U, &short_cal, 0, 0U, 5U, 95U) == -32768);
        assert(hw_input_normalize_axis(0U,    &short_cal, 0, 0U, 5U, 95U) == -32768);
        /* Inverted over-travel MUST saturate cleanly to opposite full-scale endpoint */
        assert(hw_input_normalize_axis(3100U, &short_cal, 1, 0U, 5U, 95U) == -32768);
        assert(hw_input_normalize_axis(1000U, &short_cal, 1, 0U, 5U, 95U) == 32767);
        assert(hw_input_normalize_axis(2048U, &short_cal, 0, 0U, 5U, 95U) == 0);
    }

    /* 46. Disabling native 6-axis (`sw_6axis == 2`) masks IMU across CFG, stick cal & on-ctrl macro rec */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_mut()->motion.sw_6axis = 2U;

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        for (uint32_t s = 0U; s < 3U; s++) {
            raw_st.imu_ring[s] = (gp_imu_sample_t){ 100, -200, 4096, 500, -600, 1200 };
        }

        /* 46a. Normal gameplay path */
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        assert(out_st.imu_ring[2].gx == 0 && out_st.imu_ring[2].gy == 0 && out_st.imu_ring[2].gz == 0);

        /* 46b. Holding CFG modifier */
        raw_st.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw_st, &out_st, 105U);
        assert(out_st.imu_ring[2].gx == 0 && out_st.imu_ring[2].gy == 0 && out_st.imu_ring[2].gz == 0);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 110U);

        /* 46c. Active Hall stick calibration */
        hw_input_stick_cal_start();
        cfw_input_engine_tick(&raw_st, &out_st, 115U);
        assert(out_st.imu_ring[2].gx == 0 && out_st.imu_ring[2].gy == 0 && out_st.imu_ring[2].gz == 0);
        hw_input_stick_cal_cancel();

        /* 46d. Active on-controller macro recording (hold M3 for 3000 ms) */
        raw_st.buttons = GP_BTN_M3;
        cfw_input_engine_tick(&raw_st, &out_st, 200U);
        cfw_input_engine_tick(&raw_st, &out_st, 3300U);
        raw_st.buttons = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 3350U);
        cfw_input_status_t st_rec;
        cfw_input_get_status(&st_rec);
        assert(st_rec.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL);
        assert(out_st.imu_ring[2].gx == 0 && out_st.imu_ring[2].gy == 0 && out_st.imu_ring[2].gz == 0);
        cfw_input_engine_reset_state();
    }

    /* 47. Wired Xbox default config (`sw_6axis=1, map_sw=0`) skips 5ms IMU polling unless aim-assist/cal active */
    {
        cfw_cfg_reset_defaults(1);
        assert(cfw_cfg_get()->motion.sw_6axis == 1U && cfw_cfg_get()->motion.map_sw == 0U);
        assert(cfw_input_needs_imu_sample(1, 0) == 0);
        assert(cfw_input_needs_imu_sample(1, 1) == 1);
        assert(cfw_input_needs_imu_sample(0, 0) == 1);
        cfw_cfg_mut()->motion.map_sw = 1U;
        assert(cfw_input_needs_imu_sample(1, 0) == 1);
    }

    /* 48. Motion sensitivity 0/1/20 & stick dead_comp(99->100) / dead_back_comp(49->50->100) are monotonic */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        cfw_cfg_t *cfg = cfw_cfg_mut();
        assert(cfg->motion.sens == 20U);
        cfg->motion.map_sw     = 1U;
        cfg->motion.method     = 0U;
        cfg->motion.map_model  = 2U;
        cfg->motion.horiz_axis = 0U;
        cfg->motion.deadzone   = 0U;
        cfg->motion.x_prop     = 50U;
        cfg->motion.y_prop     = 50U;

        gp_state_t raw_st, out_st;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        raw_st.imu_ring[2] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, -500 };

        cfg->motion.sens = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 100U);
        int16_t rx_s0 = out_st.rx;
        cfg->motion.sens = 1U;
        cfw_input_engine_tick(&raw_st, &out_st, 105U);
        int16_t rx_s1 = out_st.rx;
        cfg->motion.sens = 20U;
        cfw_input_engine_tick(&raw_st, &out_st, 110U);
        int16_t rx_s20 = out_st.rx;
        assert(rx_s0 == 0 && rx_s1 == 156 && rx_s20 == 3125);

        /* Stick dead_comp 99 -> 100 and dead_back_comp 49 -> 50 -> 100 MUST never drop */
        cfg->motion.map_sw = 0U;
        memset(&raw_st, 0, sizeof(raw_st));
        raw_st.dpad = 8U;
        raw_st.lx   = 8192; /* quarter deflection */

        cfg->stick[0].dead_comp      = 99U;
        cfg->stick[0].dead_back_comp = 0U;
        cfw_input_engine_tick(&raw_st, &out_st, 200U);
        int16_t lx_dc99 = out_st.lx;
        cfg->stick[0].dead_comp = 100U;
        cfw_input_engine_tick(&raw_st, &out_st, 205U);
        int16_t lx_dc100 = out_st.lx;
        assert(lx_dc99 >= 32400 && lx_dc100 == 32767 && lx_dc100 >= lx_dc99);

        cfg->stick[0].dead_comp      = 0U;
        cfg->stick[0].dead_back_comp = 49U;
        cfw_input_engine_tick(&raw_st, &out_st, 210U);
        int16_t lx_bc49 = out_st.lx;
        cfg->stick[0].dead_back_comp = 50U;
        cfw_input_engine_tick(&raw_st, &out_st, 215U);
        int16_t lx_bc50 = out_st.lx;
        cfg->stick[0].dead_back_comp = 100U;
        cfw_input_engine_tick(&raw_st, &out_st, 220U);
        int16_t lx_bc100 = out_st.lx;
        assert(lx_bc49 > 15000 && lx_bc50 >= lx_bc49 && lx_bc100 == 32767);
    }

    /* 49. Stale IMU DRDY zeroes gyro after 100 ms & calibration ALWAYS times out at 15 s */
    {
        uint8_t stale_cnt = 0U;
        gp_imu_sample_t smp = { 0, 0, 4096, 0, 0, -500 };
        /* Brief 1-tick miss holds sample smoothly without micro-stutter */
        hw_imu_apply_stale_guard(&stale_cnt, 0, &smp);
        assert(stale_cnt == 1U && smp.gz == -500);
        /* Fresh sample resets counter */
        hw_imu_apply_stale_guard(&stale_cnt, 1, &smp);
        assert(stale_cnt == 0U && smp.gz == -500);
        /* 20 consecutive misses (100 ms) neutralizes stuck angular velocity */
        for (uint32_t k = 0U; k < HW_IMU_STALE_LIMIT; k++) {
            hw_imu_apply_stale_guard(&stale_cnt, 0, &smp);
        }
        assert(stale_cnt == HW_IMU_STALE_LIMIT && smp.gx == 0 && smp.gy == 0 && smp.gz == 0 && smp.az == 4096);

        /* IMU calibration timeout MUST fire at 15000 ms even when no fresh samples arrive */
        g_mock_ms = 50000U;
        hw_imu_cal_start(g_mock_ms);
        assert(hw_imu_cal_is_active() == 1U);
        int16_t off_out[6];
        int cal_ok = -1;
        g_mock_ms = 64999U;
        assert(hw_imu_cal_consume_result(off_out, &cal_ok) == 0);
        assert(hw_imu_cal_is_active() == 1U);
        g_mock_ms = 65000U;
        assert(hw_imu_cal_consume_result(off_out, &cal_ok) == 1 && cal_ok == 0);
        assert(hw_imu_cal_is_active() == 0U);
    }

    /* 50. Wireless Switch gyro-only motion keeps idle sleep timer awake while desk noise still sleeps */
    {
        hw_power_sleep_fsm_t fsm;
        uint8_t st_out = 0U;
        uint32_t idle_out = 0U, to_out = 0U;
        hw_power_sleep_fsm_init(&fsm, 1000U, 0U);

        /* Desk resting noise (<=250 LSB) is NOT activity */
        assert(hw_power_input_is_active(0U, 8U, 0, 0, 0, 0, 1U, 120, -180, 240) == 0U);
        /* Real gyro aiming motion (>400 LSB) IS activity when gyro is enabled, NOT when disabled */
        assert(hw_power_input_is_active(0U, 8U, 0, 0, 0, 0, 1U, 0, 0, 600) == 1U);
        assert(hw_power_input_is_active(0U, 8U, 0, 0, 0, 0, 0U, 0, 0, 600) == 0U);

        /* Simulate 90s continuous gyro-only aiming with sleep_min = 1 -> stays awake! */
        for (uint32_t t = 5000U; t <= 90000U; t += 5000U) {
            if (hw_power_input_is_active(0U, 8U, 0, 0, 0, 0, 1U, 0, 0, 700)) {
                hw_power_sleep_fsm_note_activity(&fsm, t);
            }
            assert(hw_power_sleep_fsm_eval(&fsm, t, 0U, 0U, 1U, 0U, 1U, &st_out, &idle_out, &to_out) == HW_SLEEP_NONE);
        }
        /* Stop moving (desk noise only) -> sleeps after 60 s */
        assert(hw_power_sleep_fsm_eval(&fsm, 150000U, 0U, 0U, 1U, 0U, 1U, &st_out, &idle_out, &to_out) == HW_SLEEP_IDLE_TIMEOUT);
    }

    /* 51. Switch USB honors `0x03 [0x3F]` simple HID report mode (not hardcoded `0x30`) */
    {
        const usb_profile_t *swp = usb_switch1_profile();
        g_mock_usb_profile    = swp;
        g_mock_usb_configured = 1U;
        g_mock_usb_tx_busy    = 0U;
        g_mock_usb_tx_cnt     = 0U;
        swp->on_reset();
        swp->on_configured(1U);

        /* Start USB HID stream via 0x80 0x04 */
        uint8_t cmd_start[2] = { 0x80U, 0x04U };
        swp->on_ep_rx(1U, cmd_start, sizeof(cmd_start));

        /* Request simple mode 0x3F via subcmd 0x03 */
        uint8_t set_3f[12] = { 0x01U, 0x01U, 0,0,0,0,0,0,0,0, 0x03U, 0x3FU };
        swp->on_ep_rx(1U, set_3f, sizeof(set_3f));

        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad    = 8U;
        st.buttons = GP_BTN_A;
        /* Drain 0x21 ACK first, then verify next 5 game frames are all 0x3F */
        for (uint32_t k = 0U; k < 6U; k++) {
            g_mock_usb_tx_busy = 0U;
            usb_switch1_tick(&st);
        }
        assert(g_mock_usb_tx_cnt >= 6U);
        assert(g_mock_usb_tx_ids[0] == 0x21U);
        for (uint32_t k = 1U; k < 6U; k++) {
            assert(g_mock_usb_tx_ids[k] == 0x3FU);
        }

        /* Restore 0x30 mode -> game frames return to 0x30 */
        uint8_t set_30[12] = { 0x01U, 0x02U, 0,0,0,0,0,0,0,0, 0x03U, 0x30U };
        g_mock_usb_tx_cnt  = 0U;
        swp->on_ep_rx(1U, set_30, sizeof(set_30));
        g_mock_usb_tx_busy = 0U;
        usb_switch1_tick(&st); /* 0x21 ACK */
        g_mock_usb_tx_busy = 0U;
        usb_switch1_tick(&st); /* 0x30 report */
        assert(g_mock_usb_tx_cnt == 2U && g_mock_usb_tx_ids[0] == 0x21U && g_mock_usb_tx_ids[1] == 0x30U);
    }

    /* 52. Switch `0x10` rumble packet obeys `0x48` enable/disable gate */
    {
        switch1_proto_t sw;
        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad = 8U;
        switch1_proto_init(&sw, 1U);

        uint8_t rmb_pkt[10] = { 0x10U, 0x01U, 0x80U, 0x88U, 0x60U, 0x64U, 0x80U, 0x88U, 0x60U, 0x64U };
        uint8_t reply[64];
        uint8_t rraw[8];

        /* Rumble starts disabled -> 0x10 MUST NOT latch rumble */
        assert(switch1_proto_handle_output(&sw, &st, rmb_pkt, sizeof(rmb_pkt), reply, sizeof(reply)) == 0);
        assert(switch1_proto_consume_rumble(&sw, rraw) == 0);

        /* Enable rumble via 0x48 [0x01] -> 0x10 latches rumble */
        uint8_t en_rmb[12] = { 0x01U, 0x01U, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40, 0x48U, 0x01U };
        assert(switch1_proto_handle_output(&sw, &st, en_rmb, sizeof(en_rmb), reply, sizeof(reply)) > 0);
        (void)switch1_proto_consume_rumble(&sw, rraw);
        assert(switch1_proto_handle_output(&sw, &st, rmb_pkt, sizeof(rmb_pkt), reply, sizeof(reply)) == 0);
        assert(switch1_proto_consume_rumble(&sw, rraw) == 1 && rraw[0] == 0x80U);

        /* Disable rumble via 0x48 [0x00] -> emits neutral stop once, then ignores subsequent 0x10 */
        uint8_t dis_rmb[12] = { 0x01U, 0x02U, 0x80, 0x88, 0x60, 0x64, 0x80, 0x88, 0x60, 0x64, 0x48U, 0x00U };
        assert(switch1_proto_handle_output(&sw, &st, dis_rmb, sizeof(dis_rmb), reply, sizeof(reply)) > 0);
        assert(switch1_proto_consume_rumble(&sw, rraw) == 1 && rraw[0] == 0x00U && rraw[2] == 0x40U);
        assert(switch1_proto_handle_output(&sw, &st, rmb_pkt, sizeof(rmb_pkt), reply, sizeof(reply)) == 0);
        assert(switch1_proto_consume_rumble(&sw, rraw) == 0);
    }

    /* 53. Xbox BLE HOGP Report 2 (AC Home) updates GATT read & sends Notify on press/release */
    {
        bt_ble_hogp_on_connect(0x0060U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_hogp_att_write_cb(0x0060U, 0x003BU, 0U, 0U, ccc_on, 2U); /* RPT1 CCC */
        bt_ble_hogp_att_write_cb(0x0060U, 0x003FU, 0U, 0U, ccc_on, 2U); /* RPT2 CCC */
        g_cap_cnt = 0U;

        gp_state_t st;
        memset(&st, 0, sizeof(st));
        st.dpad    = 8U;
        st.buttons = GP_BTN_HOME;
        bt_ble_hogp_tick(&st, 100U);
        bt_ble_hogp_run_in_btstack();

        uint8_t r2_read = 0xFFU;
        assert(bt_ble_hogp_att_read_cb(0x0060U, 0x003EU, 0U, &r2_read, 1U) == 1U && r2_read == 0x01U);
        int saw_r2_press = 0;
        for (uint32_t i = 0U; i < g_cap_cnt; i++) {
            if (g_cap_pkts[i].handle == 0x003EU && g_cap_pkts[i].len == 1U && g_cap_pkts[i].data[0] == 0x01U) {
                saw_r2_press = 1;
            }
        }
        assert(saw_r2_press == 1);

        /* Release HOME -> read becomes 0x00 AND Notify sends 0x00 */
        g_cap_cnt  = 0U;
        st.buttons = 0U;
        bt_ble_hogp_tick(&st, 110U);
        bt_ble_hogp_run_in_btstack();
        assert(bt_ble_hogp_att_read_cb(0x0060U, 0x003EU, 0U, &r2_read, 1U) == 1U && r2_read == 0x00U);
        int saw_r2_rel = 0;
        for (uint32_t i = 0U; i < g_cap_cnt; i++) {
            if (g_cap_pkts[i].handle == 0x003EU && g_cap_pkts[i].len == 1U && g_cap_pkts[i].data[0] == 0x00U) {
                saw_r2_rel = 1;
            }
        }
        assert(saw_r2_rel == 1);
        bt_ble_hogp_on_disconnect();
    }

    /* 54. Factory reset (`0x05/01`) clears macro-recording transport ownership so BLE is never wedged busy */
    {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_init();
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        /* USB starts macro recording (0x46) -> owns session; BLE 0x46 gets busy (0x01) */
        uint8_t start_rec[3] = { 3U, 0x46U, 0x11U };
        bt_ble_kr_process_usb_packet(start_rec, sizeof(start_rec));
        uint8_t ursp[20], ulen = 0U;
        assert(bt_ble_kr_peek_usb_reply(ursp, &ulen) && ursp[1] == 0x46U && ursp[2] == 0x00U);
        bt_ble_kr_consume_usb_reply();

        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, start_rec, sizeof(start_rec));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x46U && g_cap_pkts[0].data[2] == 0x01U);

        /* Factory reset via USB (0x05/01) + main-loop engine reset -> clears owner cleanly */
        uint8_t rst[5] = { 5U, 0x05U, 0x01U, 0x03U, 0x12U };
        bt_ble_kr_process_usb_packet(rst, sizeof(rst));
        assert(bt_ble_kr_peek_usb_reply(ursp, &ulen) && ursp[1] == 0x05U);
        bt_ble_kr_consume_usb_reply();
        assert(bt_ble_kr_consume_cfg_reset() == 1);
        cfw_input_engine_reset_state();
        bt_ble_kr_reset_macro_rec_owner();

        /* BLE 0x46 now succeeds with 0x00 (NOT busy 0x01!) */
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, start_rec, sizeof(start_rec));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x46U && g_cap_pkts[0].data[2] == 0x00U);
        cfw_input_engine_reset_state();
        bt_ble_kr_reset_macro_rec_owner();
    }

    /* 55. Player indicator brightness 0 (`0x70/0A`) turns off connected P1-P4 LEDs while reading back 0 */
    {
        cfw_cfg_reset_defaults(1);
        hw_led_init(160U);
        bt_ble_kr_on_connect(0x0040U);
        uint8_t ccc_on[2] = { 0x01U, 0x00U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0035U, 0U, 0U, ccc_on, 2U);

        hw_led_input_t lin;
        memset(&lin, 0, sizeof(lin));
        lin.mode          = (uint8_t)HW_LED_MODE_SWITCH1;
        lin.connected     = 1U;
        lin.host_led_mask = 0x01U;
        hw_led_tick(100U, &lin);
        hw_led_status_t linfo;
        hw_led_get_status(&linfo);
        assert(linfo.cur_p4_mask == 0x01U);

        /* Write brightness 0 via BLE 0x70/0A -> 0x70/0B returns 0 AND P1-P4 turns OFF */
        uint8_t set_b0[6] = { 6U, 0x70U, 0x0AU, 0x03U, 0U, 0x31U };
        uint8_t qry_b[5]  = { 5U, 0x70U, 0x0BU, 0x03U, 0x32U };
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, set_b0, sizeof(set_b0));
        g_cap_cnt = 0U;
        bt_ble_kr_att_write_cb(0x0040U, 0x0032U, 0U, 0U, qry_b, sizeof(qry_b));
        assert(g_cap_cnt == 1U && g_cap_pkts[0].data[1] == 0x70U &&
               g_cap_pkts[0].data[2] == 0x0BU && g_cap_pkts[0].data[4] == 0U);
        hw_led_tick(150U, &lin);
        hw_led_get_status(&linfo);
        assert(linfo.cur_p4_mask == 0x00U);
    }

    /* 56. USB CDC TX ring holds full >=1200B `bt` diagnostic output without tail truncation */
    {
        g_mock_cdc_tx_len = 0U;
        usb_cdc_init();
        /* Construct 1200B burst ending with "BondFlash: ok\r\n" while EP3 IN is slow to drain */
        char big_diag[1216];
        memset(big_diag, 'X', 1185U);
        memcpy(&big_diag[1185], "BondFlash: ok\r\n", 16U); /* includes NUL */
        usb_cdc_puts(big_diag);
        /* Drain all queued 64B Bulk IN packets via on_ep_tx_done */
        const usb_profile_t *cp = usb_core_active_profile();
        assert(cp != NULL && cp->on_ep_tx_done != NULL);
        for (uint32_t k = 0U; k < 64U && g_mock_usb_tx_busy; k++) {
            g_mock_usb_tx_busy = 0U;
            cp->on_ep_tx_done(3U);
        }
        assert(g_mock_cdc_tx_len == 1200U);
        assert(memcmp(&g_mock_cdc_tx_buf[1185], "BondFlash: ok\r\n", 15U) == 0);
        usb_cdc_deinit();
    }

    /* 57. QMI8658 (AX_L@0x35 LE) & multi-chip 6-axis raw decoding preserve exact endianness & sign */
    {
        /* QMI8658 (id=14): little-endian (0x35=AX_L, 0x36=AX_H)! +4096 = 0x00 0x10, +127 = 0x7F 0x00, +128 = 0x80 0x00, -128 = 0x80 0xFF */
        assert(hw_imu_chip_is_le(14U) == 1U);
        const uint8_t qmi_buf[12] = {
            0x00U, 0x00U, /* ax = 0 */
            0x80U, 0xFFU, /* ay = -128 */
            0x00U, 0x10U, /* az = +4096 (1g flat) */
            0x7FU, 0x00U, /* gx = +127 */
            0x80U, 0x00U, /* gy = +128 (MUST NOT wrap to -32768!) */
            0x00U, 0xF0U, /* gz = -4096 */
        };
        int16_t raw[6];
        hw_imu_decode_raw(14U, qmi_buf, raw);
        assert(raw[0] == 0 && raw[1] == -128 && raw[2] == 4096);
        assert(raw[3] == 127 && raw[4] == 128 && raw[5] == -4096);
        int16_t gx_s = hw_imu_scale_gyro(14U, raw[3]);
        int16_t gy_s = hw_imu_scale_gyro(14U, raw[4]);
        assert(gx_s > 100 && gy_s >= gx_s && gy_s < 130);

        /* Verify representative LE (LSM6DS3=16, BMI160=13) & BE (ICM20600=2, SC7I22=22) chips */
        assert(hw_imu_chip_is_le(16U) == 1U && hw_imu_chip_is_le(13U) == 1U);
        assert(hw_imu_chip_is_le(2U) == 0U && hw_imu_chip_is_le(22U) == 0U);
        const uint8_t sc_buf[12] = {
            0x00U, 0x00U, 0xFFU, 0x80U, 0x10U, 0x00U,
            0x00U, 0x7FU, 0x00U, 0x80U, 0xF0U, 0x00U,
        };
        hw_imu_decode_raw(22U, sc_buf, raw);
        assert(raw[0] == 0 && raw[1] == -128 && raw[2] == 4096);
        assert(raw[3] == 127 && raw[4] == 128 && raw[5] == -4096);
    }

    /* 58. Switch USB HID Report Descriptor declares 64B Report 0x3F (and all IN/OUT IDs) with matching 16-bit wDescriptorLength */
    {
        const usb_profile_t *swp = usb_switch1_profile();
        uint16_t hid_wlen = (uint16_t)swp->cfg_desc[25] | ((uint16_t)swp->cfg_desc[26] << 8);
        assert(hid_wlen == SWITCH1_HID_DESC_LEN);
        assert(swp->hid_report_desc_len == SWITCH1_HID_DESC_LEN);

        /* Parse HID short items and accumulate exact bit lengths per Input & Output Report ID */
        uint32_t in_bits[256]  = { 0 };
        uint32_t out_bits[256] = { 0 };
        uint8_t  cur_rid = 0U;
        uint32_t rsize = 0U, rcnt = 0U;
        uint32_t pos = 0U;
        int      depth = 0;
        const uint8_t *d = swp->hid_report_desc;
        while (pos < swp->hid_report_desc_len) {
            uint8_t b = d[pos++];
            assert(b != 0xFEU); /* No long items */
            uint8_t sz_code = b & 0x03U;
            uint8_t dlen = (sz_code == 3U) ? 4U : sz_code;
            assert(pos + dlen <= swp->hid_report_desc_len);
            uint32_t val = 0U;
            for (uint8_t k = 0U; k < dlen; k++) {
                val |= ((uint32_t)d[pos + k] << (8U * k));
            }
            pos += dlen;
            uint8_t tag_type = b & 0xFCU;
            if (tag_type == 0x84U)      cur_rid = (uint8_t)val;  /* Report ID */
            else if (tag_type == 0x74U) rsize   = val;           /* Report Size */
            else if (tag_type == 0x94U) rcnt    = val;           /* Report Count */
            else if (tag_type == 0x80U) in_bits[cur_rid]  += rsize * rcnt; /* Input */
            else if (tag_type == 0x90U) out_bits[cur_rid] += rsize * rcnt; /* Output */
            else if (tag_type == 0xA0U) depth++;                 /* Collection */
            else if (tag_type == 0xC0U) depth--;                 /* End Collection */
        }
        assert(depth == 0);
        /* Every USB IN report (0x30, 0x3F, 0x21, 0x81, 0x04) & OUT report (0x01, 0x10, 0x11, 0x05, 0x80, 0x82) = 63B payload (64B w/ ID) */
        assert(in_bits[0x30]  == 63U * 8U);
        assert(in_bits[0x3F]  == 63U * 8U);
        assert(in_bits[0x21]  == 63U * 8U);
        assert(in_bits[0x81]  == 63U * 8U);
        assert(in_bits[0x04]  == 63U * 8U);
        assert(out_bits[0x01] == 63U * 8U);
        assert(out_bits[0x10] == 63U * 8U);
        assert(out_bits[0x11] == 63U * 8U);
        assert(out_bits[0x05] == 63U * 8U);
        assert(out_bits[0x80] == 63U * 8U);
        assert(out_bits[0x82] == 63U * 8U);
    }

    /* 59. Runtime IMU recovery is strictly non-blocking (0 ms br23_delay_ms across 2s) with exponential backoff */
    {
        assert(hw_imu_reprobe_backoff_ms(0U) == 250U);
        assert(hw_imu_reprobe_backoff_ms(1U) == 500U);
        assert(hw_imu_reprobe_backoff_ms(2U) == 1000U);
        assert(hw_imu_reprobe_backoff_ms(3U) == 2000U);
        assert(hw_imu_reprobe_backoff_ms(9U) == 2000U);
        assert(hw_imu_init_pair_settle_ms(0U) == 20U);
        assert(hw_imu_init_pair_settle_ms(1U) == 5U);

        /* Run 400 x 5ms hw_imu_read() ticks (2.0 s) while bus has no ACK -> g_mock_ms MUST NEVER jump via br23_delay_ms! */
        g_mock_ms = 100000U;
        gp_imu_sample_t smp = { 0, 0, 4096, 0, 0, 0 };
        for (uint32_t k = 0U; k < 400U; k++) {
            uint32_t before = g_mock_ms;
            (void)hw_imu_read(&smp);
            assert(g_mock_ms == before); /* Strictly 0 ms blocking delay inside hw_imu_read()! */
            g_mock_ms += 5U;
        }
    }

    /* 60. IMU dead/frozen output health watchdog & dock-wake non-blocking reinit dedupe */
    {
        hw_imu_health_t h;
        hw_imu_health_reset(&h);

        /* 39x all-0x00 -> DEAD_SAMPLE (suppressed), 40th (200 ms) -> REINIT */
        uint8_t zero12[12] = { 0 };
        for (uint32_t k = 0U; k + 1U < HW_IMU_DEAD_LIMIT; k++) {
            assert(hw_imu_health_feed(&h, zero12) == HW_IMU_HEALTH_DEAD_SAMPLE);
        }
        assert(hw_imu_health_feed(&h, zero12) == HW_IMU_HEALTH_REINIT);

        /* 39x all-0xFF -> DEAD_SAMPLE, 40th -> REINIT */
        uint8_t ff12[12];
        memset(ff12, 0xFF, sizeof(ff12));
        for (uint32_t k = 0U; k + 1U < HW_IMU_DEAD_LIMIT; k++) {
            assert(hw_imu_health_feed(&h, ff12) == HW_IMU_HEALTH_DEAD_SAMPLE);
        }
        assert(hw_imu_health_feed(&h, ff12) == HW_IMU_HEALTH_REINIT);

        /* 199x bit-identical non-zero samples -> OK, 200th (1000 ms) -> REINIT */
        uint8_t frozen12[12] = {
            0xFFU, 0xD9U, 0xFDU, 0x30U, 0x0EU, 0xC8U,
            0x00U, 0x01U, 0x00U, 0x00U, 0xFFU, 0xFFU
        };
        for (uint32_t k = 0U; k + 1U < HW_IMU_FROZEN_LIMIT; k++) {
            assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_OK);
        }
        assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_REINIT);

        /* 1000x stationary flat samples with +/-1 LSB thermal noise -> ALWAYS OK */
        for (uint32_t k = 0U; k < 1000U; k++) {
            uint8_t live12[12] = {
                0xFFU, (uint8_t)(0xD8U + (k & 1U)), 0xFDU, 0x30U, 0x0EU, 0xC8U,
                0x00U, (uint8_t)((k >> 1) & 1U), 0x00U, 0x00U, 0xFFU, 0xFFU
            };
            assert(hw_imu_health_feed(&h, live12) == HW_IMU_HEALTH_OK);
        }

        /* Dock-wake / VBUS-drop hw_imu_request_reinit() dedupes within 500 ms, skips active cal,
         * and keeps hw_imu_read() strictly non-blocking (0 ms br23_delay_ms). */
        hw_imu_info_t ii0, ii1, ii2, ii3, ii4;
        g_mock_ms = 200000U;
        hw_imu_get_info(&ii0);
        hw_imu_request_reinit();
        hw_imu_get_info(&ii1);
        assert(ii1.reinit_cnt == ii0.reinit_cnt + 1U);

        g_mock_ms += 100U; /* < 500 ms -> deduped (e.g. VBUS drop + HW_DOCK_EV_LEAVE_WAKE) */
        hw_imu_request_reinit();
        hw_imu_get_info(&ii2);
        assert(ii2.reinit_cnt == ii1.reinit_cnt);

        g_mock_ms += 500U; /* >= 500 ms -> allowed */
        hw_imu_request_reinit();
        hw_imu_get_info(&ii3);
        assert(ii3.reinit_cnt == ii2.reinit_cnt + 1U);

        gp_imu_sample_t smp = { 0, 0, 4096, 0, 0, 0 };
        for (uint32_t k = 0U; k < 200U; k++) {
            uint32_t before = g_mock_ms;
            (void)hw_imu_read(&smp);
            assert(g_mock_ms == before);
            g_mock_ms += 5U;
        }

        /* Active IMU calibration must not be preempted by hw_imu_request_reinit() */
        g_mock_ms += 1000U;
        hw_imu_cal_start(g_mock_ms);
        hw_imu_request_reinit();
        hw_imu_get_info(&ii4);
        assert(ii4.reinit_cnt == ii3.reinit_cnt);
        hw_imu_cal_cancel();
    }

    /* 61. CFG parameter tuning inhibits solo-CFG pairing until release; CFG + D-Pad Down sets Turbo without leaking Down */
    {
        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();

        /* 61a. Solo CFG hold (sticks centered, no D-Pad) allows pairing; stick push inhibits until CFG release */
        gp_state_t raw = { 0 }, out = { 0 };
        raw.dpad = 8U;
        cfw_input_engine_tick(&raw, &out, 100U);

        raw.buttons = GP_BTN_CFG;
        cfw_input_engine_tick(&raw, &out, 104U);
        assert(cfw_input_cfg_pair_inhibited() == 0U);

        /* Push Right Stick Up while holding CFG -> steps Turbo 8->12 Hz & latches pairing inhibit */
        raw.ry = 28000;
        cfw_input_engine_tick(&raw, &out, 108U);
        assert(cfw_cfg_get()->turbo_preset == 2U);
        assert(cfw_input_cfg_pair_inhibited() == 1U);

        /* Release stick while still holding CFG -> pairing MUST stay inhibited until CFG is released */
        raw.ry = 0;
        cfw_input_engine_tick(&raw, &out, 2108U);
        assert(cfw_input_cfg_pair_inhibited() == 1U);

        /* Release CFG -> inhibit clears for a clean future pairing press */
        raw.buttons = 0U;
        cfw_input_engine_tick(&raw, &out, 2112U);
        assert(cfw_input_cfg_pair_inhibited() == 0U);

        /* 61b. Debounce layer preserves DPAD_DOWN crosstalk guard from idle, yet allows held CFG + D-Pad Down */
        hw_input_debounce_t db;
        memset(&db, 0, sizeof(db));
        hw_input_debounce_step(&db, 0U, 0U);
        /* Simulated PA12 crosstalk while CFG was NOT held: DPAD_DOWN blocks initial CFG latch */
        for (uint32_t k = 0U; k < 5U; k++) {
            hw_input_debounce_step(&db, GP_BTN_CFG, 0x02U);
            assert((db.btn_stable & GP_BTN_CFG) == 0U);
        }
        /* Clean release -> hold CFG for 3 scans -> latches CFG */
        for (uint32_t k = 0U; k < 3U; k++) {
            hw_input_debounce_step(&db, 0U, 0U);
        }
        for (uint32_t k = 0U; k < 3U; k++) {
            hw_input_debounce_step(&db, GP_BTN_CFG, 0U);
        }
        assert((db.btn_stable & GP_BTN_CFG) != 0U);
        raw.buttons = db.btn_stable;
        raw.dpad    = hw_input_udlr_to_dpad(db.udlr_stable);
        cfw_input_engine_tick(&raw, &out, 2200U);

        /* Now press D-Pad Down while holding CFG -> CFG stays latched, KR_KEY_DOWN Turbo enables, Down does NOT leak */
        for (uint32_t k = 0U; k < 3U; k++) {
            hw_input_debounce_step(&db, GP_BTN_CFG, 0x02U);
            assert((db.btn_stable & GP_BTN_CFG) != 0U);
            raw.buttons = db.btn_stable;
            raw.dpad    = hw_input_udlr_to_dpad(db.udlr_stable);
            cfw_input_engine_tick(&raw, &out, 2204U + k * 4U);
            assert(out.dpad == 8U); /* Down must NEVER leak into gameplay output */
        }
        assert(cfw_cfg_find_turbo_idx(KR_KEY_DOWN) >= 0);
        assert(cfw_input_cfg_pair_inhibited() == 1U);

        cfw_cfg_reset_defaults(0);
        cfw_input_engine_reset_state();
    }

    /* 62. Frozen IMU stays latched across reinit until live change; Switch SPI 0x6050 colors & 0x8010/0x8026 user cal persist */
    {
        /* 62a. Frozen IMU latches across re-init so identical stale frames stay suppressed until data changes */
        hw_imu_health_t h;
        hw_imu_health_reset(&h);
        const uint8_t frozen12[12] = {
            0x00U, 0x01U, 0x00U, 0x02U, 0x10U, 0x00U,
            0x01U, 0xF4U, 0x00U, 0x00U, 0x00U, 0x00U
        };
        for (uint32_t k = 0U; k + 1U < HW_IMU_FROZEN_LIMIT; k++) {
            assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_OK);
        }
        assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_REINIT);
        assert(h.frozen_latched == 1U);

        /* Re-init preserves frozen_latched -> subsequent identical frames are suppressed as DEAD_SAMPLE */
        hw_imu_health_on_reinit(&h);
        assert(h.frozen_latched == 1U);
        for (uint32_t k = 0U; k + 1U < HW_IMU_FROZEN_LIMIT; k++) {
            assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_DEAD_SAMPLE);
        }
        assert(hw_imu_health_feed(&h, frozen12) == HW_IMU_HEALTH_REINIT);

        /* Once a genuinely changed non-dead frame arrives, frozen_latched clears immediately */
        const uint8_t live12[12] = {
            0x00U, 0x01U, 0x00U, 0x02U, 0x10U, 0x01U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
        };
        assert(hw_imu_health_feed(&h, live12) == HW_IMU_HEALTH_OK);
        assert(h.frozen_latched == 0U);

        /* 62b. Switch SPI 0x6050 custom color readback (never shadowed by 0x603D) & 0x8010/0x8026 persistence */
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        assert(cfw_cfg_store_init() == 0);
        switch1_proto_t sw_usb, sw_bt;
        memset(&sw_usb, 0, sizeof(sw_usb));
        memset(&sw_bt,  0, sizeof(sw_bt));
        switch1_proto_init(&sw_usb, 1U);
        switch1_proto_set_colors(&sw_usb, cfw_cfg_get()->spi_colors);
        switch1_proto_set_user_cal(&sw_usb, cfw_cfg_get()->spi_stick_user, cfw_cfg_get()->spi_imu_user);

        gp_state_t gp = { 0 };
        gp.dpad = 8U;
        uint8_t cmd[64], rep[49];

        /* Write body color #123456 to 0x6050 via Subcmd 0x11 */
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x11U;
        cmd[11] = 0x50U; cmd[12] = 0x60U; cmd[15] = 3U;
        cmd[16] = 0x12U; cmd[17] = 0x34U; cmd[18] = 0x56U;
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 24U, rep, sizeof(rep)) == 1);
        assert(rep[13] == 0x80U && rep[14] == 0x11U && rep[15] == 0x00U);

        /* Read 0x6050 (13B) -> MUST return #123456 (NOT old #323232!) */
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x10U;
        cmd[11] = 0x50U; cmd[12] = 0x60U; cmd[15] = 13U;
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(rep[20] == 0x12U && rep[21] == 0x34U && rep[22] == 0x56U);

        /* Spanning read 0x603D (25B) -> bytes 19..21 MUST also reflect live #123456 */
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x10U;
        cmd[11] = 0x3DU; cmd[12] = 0x60U; cmd[15] = 25U;
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(rep[20 + 19] == 0x12U && rep[20 + 20] == 0x34U && rep[20 + 21] == 0x56U);

        /* Write Left (0x8010) & Right (0x801B) User Stick Cal + User IMU Cal (0x8026) */
        const uint8_t l_cal[11] = { 0xB2U, 0xA1U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U, 0x99U };
        const uint8_t r_cal[11] = { 0xB2U, 0xA1U, 0xAAU, 0xBBU, 0xCCU, 0xDDU, 0xEEU, 0x12U, 0x34U, 0x56U, 0x78U };
        const uint8_t i_cal[26] = {
            0xB2U, 0xA1U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U, 0x07U, 0x08U,
            0x09U, 0x0AU, 0x0BU, 0x0CU, 0x0DU, 0x0EU, 0x0FU, 0x10U, 0x11U, 0x12U,
            0x13U, 0x14U, 0x15U, 0x16U, 0x17U, 0x18U
        };
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x11U; cmd[11] = 0x10U; cmd[12] = 0x80U; cmd[15] = 11U;
        memcpy(&cmd[16], l_cal, 11U);
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 30U, rep, sizeof(rep)) == 1);

        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x11U; cmd[11] = 0x1BU; cmd[12] = 0x80U; cmd[15] = 11U;
        memcpy(&cmd[16], r_cal, 11U);
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 30U, rep, sizeof(rep)) == 1);

        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x11U; cmd[11] = 0x26U; cmd[12] = 0x80U; cmd[15] = 26U;
        memcpy(&cmd[16], i_cal, 26U);
        assert(switch1_proto_handle_output(&sw_usb, &gp, cmd, 48U, rep, sizeof(rep)) == 1);

        /* Consume from USB, save to Flash, cold-reload cfw_cfg_store, push to BT context */
        uint8_t col13[13], stk22[22], imu26[26];
        assert(switch1_proto_consume_colors(&sw_usb, col13) == 1);
        assert(switch1_proto_consume_user_cal(&sw_usb, stk22, imu26) == 1);
        memcpy(cfw_cfg_mut()->spi_colors, col13, 13U);
        memcpy(cfw_cfg_mut()->spi_stick_user, stk22, 22U);
        memcpy(cfw_cfg_mut()->spi_imu_user, imu26, 26U);
        assert(cfw_cfg_flush_now() == 0);
        assert(cfw_cfg_store_init() == 0);

        switch1_proto_init(&sw_bt, 0U);
        switch1_proto_set_colors(&sw_bt, cfw_cfg_get()->spi_colors);
        switch1_proto_set_user_cal(&sw_bt, cfw_cfg_get()->spi_stick_user, cfw_cfg_get()->spi_imu_user);

        /* Verify BT readback after cold reload matches every written byte */
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x10U; cmd[11] = 0x10U; cmd[12] = 0x80U; cmd[15] = 22U;
        assert(switch1_proto_handle_output(&sw_bt, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(memcmp(&rep[20], l_cal, 11U) == 0);
        assert(memcmp(&rep[31], r_cal, 11U) == 0);

        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x10U; cmd[11] = 0x26U; cmd[12] = 0x80U; cmd[15] = 26U;
        assert(switch1_proto_handle_output(&sw_bt, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(memcmp(&rep[20], i_cal, 26U) == 0);

        /* Subcmd 0x12 sector erase at 0x8000 resets 0x8010 & 0x8026 cleanly back to 0xFF */
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x12U; cmd[11] = 0x00U; cmd[12] = 0x80U;
        assert(switch1_proto_handle_output(&sw_bt, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(rep[13] == 0x80U && rep[14] == 0x12U && rep[15] == 0x00U);
        memset(cmd, 0, sizeof(cmd));
        cmd[0] = 0x01U; cmd[10] = 0x10U; cmd[11] = 0x10U; cmd[12] = 0x80U; cmd[15] = 22U;
        assert(switch1_proto_handle_output(&sw_bt, &gp, cmd, 20U, rep, sizeof(rep)) == 1);
        assert(rep[20] == 0xFFU && rep[31] == 0xFFU);
    }

    /* 63. Legacy 2647B Flash config migration preserves user data; Xbox 360 continuous rumble survives >5s until host stops */
    {
        /* 63a. Build two valid legacy 2647B v1 records (Slot 0 gen=7, Slot 1 gen=8) and verify seamless migration */
        memset(g_mock_flash, 0xFF, sizeof(g_mock_flash));
        cfw_cfg_reset_defaults(0);
        cfw_cfg_t leg0 = *cfw_cfg_get();
        leg0.sleep_min          = 25U;
        leg0.imu_cal_valid      = 1U;
        leg0.imu_off[2]         = -222;
        leg0.macro[2].step_count = 7U;

        cfw_cfg_t leg1 = leg0;
        leg1.sleep_min          = 42U;
        leg1.imu_off[2]         = -333;
        leg1.macro[2].step_count = 12U;

        const uint32_t leg_len = 2647U;
        uint8_t raw_rec[16U + 2647U + 4U];
        for (uint32_t slot = 0U; slot < 2U; slot++) {
            uint32_t gen = (slot == 0U) ? 7U : 8U;
            const cfw_cfg_t *src = (slot == 0U) ? &leg0 : &leg1;
            memset(raw_rec, 0, sizeof(raw_rec));
            raw_rec[0] = 'C'; raw_rec[1] = 'F'; raw_rec[2] = 'W'; raw_rec[3] = 'C';
            raw_rec[4] = 1U;  raw_rec[5] = 0U;
            raw_rec[6] = (uint8_t)(leg_len & 0xFFU);
            raw_rec[7] = (uint8_t)(leg_len >> 8);
            raw_rec[8] = (uint8_t)gen;
            memcpy(&raw_rec[16], src, leg_len);
            uint16_t crc = chip_crc16(raw_rec, 16U + leg_len);
            uint16_t inv = (uint16_t)(~crc);
            raw_rec[16U + leg_len + 0U] = (uint8_t)(crc & 0xFFU);
            raw_rec[16U + leg_len + 1U] = (uint8_t)(crc >> 8);
            raw_rec[16U + leg_len + 2U] = (uint8_t)(inv & 0xFFU);
            raw_rec[16U + leg_len + 3U] = (uint8_t)(inv >> 8);
            uint32_t addr = (slot == 0U) ? CFW_CFG_SLOT0_ADDR : CFW_CFG_SLOT1_ADDR;
            memcpy(&g_mock_flash[addr], raw_rec, sizeof(raw_rec));
        }

        assert(cfw_cfg_store_init() == 0);
        cfw_cfg_stats_t cs;
        cfw_cfg_get_stats(&cs);
        assert(cs.loaded_from_flash == 1U && cs.active_slot == 1U && cs.generation == 8U);
        assert(cfw_cfg_get()->sleep_min == 42U);
        assert(cfw_cfg_get()->imu_cal_valid == 1U && cfw_cfg_get()->imu_off[2] == -333);
        assert(cfw_cfg_get()->macro[2].step_count == 12U);
        for (uint32_t i = 0U; i < 22U; i++) assert(cfw_cfg_get()->spi_stick_user[i] == 0xFFU);
        for (uint32_t i = 0U; i < 26U; i++) assert(cfw_cfg_get()->spi_imu_user[i] == 0xFFU);

        /* Saving after migration promotes cleanly to gen=9 new-format record and reloads intact */
        assert(cfw_cfg_flush_now() == 0);
        assert(cfw_cfg_store_init() == 0);
        cfw_cfg_get_stats(&cs);
        assert(cs.loaded_from_flash == 1U && cs.active_slot == 0U && cs.generation == 9U);
        assert(cfw_cfg_get()->sleep_min == 42U && cfw_cfg_get()->macro[2].step_count == 12U);

        /* 63b. Wired Xbox 360 continuous XInput rumble holds past 5s (to 8s) until host sends (0,0) */
        hw_haptics_init(0, 0);
        hw_haptics_set_master_level(100U);
        hw_haptics_set_xbox(200U, 180U, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 1000U);
        hw_haptics_tick(1004U);
        hw_haptics_tick(6500U); /* > 5000 ms: MUST still be active! */
        hw_haptics_tick(9000U); /* 8000 ms elapsed: MUST still be active! */
        hw_haptics_info_t hi;
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo > 0U && hi.amp_r_lo > 0U);
        hw_haptics_set_xbox(0U, 0U, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 9004U);
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo == 0U && hi.amp_r_lo == 0U);

        /* Finite/fallback duration_ms=0 (GIP/BLE) STILL auto-stops after 5000 ms watchdog */
        hw_haptics_set_xbox(200U, 180U, 0U, 0U, 0U, 10000U);
        hw_haptics_tick(15100U);
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo == 0U && hi.amp_r_lo == 0U);
    }

    /* Gate 64: USB Suspend & SET_CONFIGURATION(0) deconfigure clear wired rumble immediately */
    {
        const usb_profile_t *x360 = usb_xbox360_profile();
        const usb_profile_t *gip  = usb_xbox_gip_profile();
        const usb_profile_t *sw1  = usb_switch1_profile();
        assert(x360->on_suspend != NULL && gip->on_suspend != NULL && sw1->on_suspend != NULL);

        /* 64a. Wired Xbox 360 continuous rumble stopped on USB Suspend */
        uint8_t r_pkt[8] = { 0x00U, 0x08U, 0x00U, 0xC8U, 0xB4U, 0x00U, 0x00U, 0x00U };
        uint8_t rl = 0U, rr = 0U;
        x360->on_reset();
        (void)usb_xbox360_consume_rumble(&rl, &rr);
        x360->on_ep_rx(1U, r_pkt, sizeof(r_pkt));
        assert(usb_xbox360_consume_rumble(&rl, &rr) == 1 && rl == 0xC8U && rr == 0xB4U);
        hw_haptics_set_xbox(rl, rr, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 20000U);
        hw_haptics_tick(20004U);
        hw_haptics_info_t hi;
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo > 0U && hi.amp_r_lo > 0U);

        x360->on_suspend();
        assert(usb_xbox360_consume_rumble(&rl, &rr) == 1 && rl == 0U && rr == 0U);
        hw_haptics_set_xbox(rl, rr, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 20010U);
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo == 0U && hi.amp_r_lo == 0U);

        /* 64b. Wired Xbox 360 continuous rumble stopped on SET_CONFIGURATION(0) -> on_reset */
        x360->on_ep_rx(1U, r_pkt, sizeof(r_pkt));
        assert(usb_xbox360_consume_rumble(&rl, &rr) == 1 && rl == 0xC8U && rr == 0xB4U);
        hw_haptics_set_xbox(rl, rr, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 21000U);
        x360->on_reset();
        assert(usb_xbox360_consume_rumble(&rl, &rr) == 1 && rl == 0U && rr == 0U);
        hw_haptics_set_xbox(rl, rr, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, 21010U);
        hw_haptics_get_info(&hi);
        assert(hi.amp_l_lo == 0U && hi.amp_r_lo == 0U);

        /* 64c. GIP & Switch1 on_suspend emit zero / neutral rumble */
        uint8_t lt = 0U, rt = 0U;
        uint32_t dur = 0U;
        gip->on_suspend();
        assert(usb_xbox_gip_consume_rumble(&rl, &rr, &lt, &rt, &dur) == 1);
        assert(rl == 0U && rr == 0U && lt == 0U && rt == 0U);

        uint8_t sw_r8[8] = {0};
        sw1->on_suspend();
        assert(usb_switch1_consume_rumble(sw_r8) == 1);
        assert(sw_r8[0] == 0x00U && sw_r8[1] == 0x01U && sw_r8[2] == 0x40U && sw_r8[3] == 0x40U);
        assert(sw_r8[4] == 0x00U && sw_r8[5] == 0x01U && sw_r8[6] == 0x40U && sw_r8[7] == 0x40U);
    }

    /* Gate 65: External 12-bit stick 13B frame validation & consecutive error resync policy */
    {
        /* Live hardware frame: RX=0x796 (1942), RY=0x8B5 (2229), LX=0x7A7 (1959), LY=0x790 (1936), sum=0x9F */
        const uint8_t ok_frame[13] = {
            0x96U, 0x07U, 0xB5U, 0x08U, 0xA7U, 0x07U, 0x90U, 0x07U,
            0x00U, 0x00U, 0x00U, 0x00U, 0x9FU
        };
        uint16_t ch[4] = {0};
        assert(hw_input_parse_stick_frame(ok_frame, ch) == 1);
        assert(ch[0] == 0x796U && ch[1] == 0x8B5U && ch[2] == 0x7A7U && ch[3] == 0x790U);

        /* All-zero frame (disconnected/unpowered co-processor) MUST be rejected despite sum==0 */
        const uint8_t zero_frame[13] = {0};
        assert(hw_input_parse_stick_frame(zero_frame, ch) == 0);

        /* Single-bit checksum corruption (e.g. interrupted SPI frame) MUST be rejected */
        uint8_t bad_frame[13];
        memcpy(bad_frame, ok_frame, sizeof(bad_frame));
        bad_frame[12] ^= 0x01U;
        assert(hw_input_parse_stick_frame(bad_frame, ch) == 0);

        /* Floating-line noise edge (all-zero axes with non-zero tail matching 8-bit sum) MUST be rejected */
        const uint8_t float_glitch[13] = {
            0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
            0x00U, 0x00U, 0x00U, 0xFFU, 0xFFU
        };
        assert(hw_input_parse_stick_frame(float_glitch, ch) == 0);

        /* Non-zero reserved tail [8..11] or high nibble > 0x0F MUST be rejected even with matching sum */
        memcpy(bad_frame, ok_frame, sizeof(bad_frame));
        bad_frame[8] = 0x01U;
        bad_frame[12] = (uint8_t)(bad_frame[12] + 0x01U);
        assert(hw_input_parse_stick_frame(bad_frame, ch) == 0);

        memcpy(bad_frame, ok_frame, sizeof(bad_frame));
        bad_frame[1] |= 0x10U;
        bad_frame[12] = (uint8_t)(bad_frame[12] + 0x10U);
        assert(hw_input_parse_stick_frame(bad_frame, ch) == 0);

        /* Resync window triggers on 8th, 24th, 40th consecutive errors and never on transient 1..7 */
        for (uint32_t e = 0U; e < 8U; e++) {
            assert(hw_input_stick_err_should_resync(e) == 0);
        }
        assert(hw_input_stick_err_should_resync(8U) == 1);
        assert(hw_input_stick_err_should_resync(9U) == 0);
        assert(hw_input_stick_err_should_resync(23U) == 0);
        assert(hw_input_stick_err_should_resync(24U) == 1);
        assert(hw_input_stick_err_should_resync(40U) == 1);

        /* Sustained fault auto-center triggers only at >=32 consecutive errors */
        assert(hw_input_stick_err_should_center(0U) == 0);
        assert(hw_input_stick_err_should_center(31U) == 0);
        assert(hw_input_stick_err_should_center(32U) == 1);
        assert(hw_input_stick_err_should_center(1000U) == 1);

        /* Cold-wake settle triggers on first read or any >=10 ms polling gap (incl. u32 wrap) */
        assert(hw_input_stick_needs_cold_wake(0U, 0U, 0U) == 1);
        assert(hw_input_stick_needs_cold_wake(1U, 100U, 103U) == 0);
        assert(hw_input_stick_needs_cold_wake(1U, 100U, 109U) == 0);
        assert(hw_input_stick_needs_cold_wake(1U, 100U, 110U) == 1);
        assert(hw_input_stick_needs_cold_wake(1U, 0xFFFFFFFAU, 0x00000003U) == 0); /* 9 ms wrap */
        assert(hw_input_stick_needs_cold_wake(1U, 0xFFFFFFFAU, 0x00000004U) == 1); /* 10 ms wrap */

        /* Non-blocking 30 ms resync window stays active until deadline (incl. u32 wrap) */
        assert(hw_input_stick_resync_active(0U, 130U, 100U) == 0);
        assert(hw_input_stick_resync_active(1U, 130U, 100U) == 1);
        assert(hw_input_stick_resync_active(1U, 130U, 129U) == 1);
        assert(hw_input_stick_resync_active(1U, 130U, 130U) == 0);
        assert(hw_input_stick_resync_active(1U, 10U, 0xFFFFFFF0U) == 1);
        assert(hw_input_stick_resync_active(1U, 10U, 10U) == 0);
    }

    printf("[PASS] Review Regression Gates (65/65: Fair Arb, M3 Guards, BLE/USB Preempt & Owner, Stack Bounds, Dirty-Seq & Freeze Flush, 122/255-Page Independent Snapshots, 32B Defer, 31-Slot ACK, 0x53/13 Caps, Atomic 0x2E, 0x3D/0x6C Budget & Shrink, Zero-Leak Macro Rec, Wired Xbox Aim-Assist IMU, Centered Stick Curve Toggle, Independent L/R Haptics Gain, Macro Loop Stop Rules, Switch 0x3F Stick Change, Fast-Scan A/Home Edge Latch, NFC RF Off on 0x31 Exit, Motion Axial Exchange, Disconnect Sleep Grace, Xbox BLE Release Retry, Back-Paddle Combo Turbo, Muted Haptics Active Gate, Additive Paddle Turbo, CFG Combo Turbo Latch, M3 Turbo vs Macro Clear, Physical Key Turbo Remap, Gamepad-Only Mapper Caps, Motion 3-Pt Curve & Outer DZ, Diagonal Gyro Angle, Zero Motion Axis Ratio, Xbox USB Reset Re-Enum, Short-Travel Stick Saturation, Uniform 6-Axis Mask, Wired Xbox IMU Gate, Monotonic Motion Sens & Stick Comp, Stale IMU Guard & Cal Timeout, Gyro-Only Sleep Wake, Switch USB 0x3F, Switch 0x10 Rumble Gate, Xbox BLE AC Home, Macro Reset Owner, Player LED Bright 0, CDC 2KB Burst, QMI8658 LE Decode, Switch USB 0x3F Descriptor, Non-Blocking IMU Reprobe, IMU Health Watchdog & Dock-Wake Reinit, CFG Pair Inhibit & CFG+Down Turbo, Frozen IMU Latch & Switch SPI 0x6050/0x8010/0x8026, Legacy 2647B Cfg Migration & X360 Continuous Rumble, USB Suspend/Deconfig Rumble Stop, Atomic Stick SPI Frame & Resync Guard)\n");
}

int main(int argc, char **argv)
{
    const char *enc_path   = (argc > 1) ? argv[1] : "build/pro2hd/chitu_pro2_pro2hd.enc.bin";
    const char *banka_path = (argc > 2) ? argv[2] : "build/pro2hd/chitu_pro2_pro2hd_bankA.bin";

    test_m25_cfg_and_calibration();
    test_m31_input_and_kr_protocol();
    test_m32_led_cascade_and_strip();
    test_m33_nfc_and_switch_0x31();
    test_m34_safe_ota_and_bank_b_protection(enc_path, banka_path);
    test_dual_edr_bond_and_xbox_02e0();
    test_stock022_parity_extensions();
    test_charging_dock_022_parity();
    test_usb_bt_arbitration();
    test_switch_wake_helpers();
    test_kr_app_parity_matrix();
    test_review_regression_gates();

    printf("=== ALL HOST SUITE TESTS PASSED (M2.5 + M3.1..M3.4 + Dual-Edition + Parity + Dock + Arb + SW Wake + kr App Matrix + Review Gates) ===\n");
    return 0;
}
