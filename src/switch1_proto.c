/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Shared Nintendo Switch 1 Pro Controller (057E:2009) Protocol + NFC/MCU Engine (M3.3).
 */
#include <stdint.h>
#include <stddef.h>
#include "br23_irq.h"
#include "switch1_proto.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);

/*
 * 330-byte (0x014A) Switch Pro USB HID Report Descriptor:
 *   - All USB Input Reports are strictly 64B (0x30, 0x3F, 0x21, 0x81, 0x04 kr) so Full-Speed
 *     usbhid URBs match wMaxPacketSize=64 with zero -EOVERFLOW (-75) babble errors.
 *     (362B 0x31 NFC/MCU is declared in the Classic BT SDP descriptor; Switch USB reads 64B chunks.)
 *   - Output Reports: 0x01, 0x10, 0x11 (MCU/NFC), 0x80, 0x82, 0x05 (vendor kr tunnel)
 */
const uint8_t g_switch1_hid_report_desc[SWITCH1_HID_DESC_LEN] = {
    0x05, 0x01, 0x15, 0x00, 0x09, 0x04, 0xA1, 0x01, 0x85, 0x30, 0x05, 0x01, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x0A, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0A, 0x55, 0x00, 0x65, 0x00, 0x81, 0x02,
    0x05, 0x09, 0x19, 0x0B, 0x29, 0x0E, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x81, 0x02,
    0x75, 0x01, 0x95, 0x02, 0x81, 0x03, 0x0B, 0x01, 0x00, 0x01, 0x00, 0xA1, 0x00, 0x0B, 0x30, 0x00,
    0x01, 0x00, 0x0B, 0x31, 0x00, 0x01, 0x00, 0x0B, 0x32, 0x00, 0x01, 0x00, 0x0B, 0x35, 0x00, 0x01,
    0x00, 0x15, 0x00, 0x27, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x10, 0x95, 0x04, 0x81, 0x02, 0xC0, 0x0B,
    0x39, 0x00, 0x01, 0x00, 0x15, 0x00, 0x25, 0x07, 0x35, 0x00, 0x46, 0x3B, 0x01, 0x65, 0x14, 0x75,
    0x04, 0x95, 0x01, 0x81, 0x02, 0x05, 0x09, 0x19, 0x0F, 0x29, 0x12, 0x15, 0x00, 0x25, 0x01, 0x75,
    0x01, 0x95, 0x04, 0x81, 0x02, 0x75, 0x08, 0x95, 0x34, 0x81, 0x03, 0x06, 0x00, 0xFF, 0x85, 0x21,
    0x09, 0x01, 0x75, 0x08, 0x95, 0x3F, 0x81, 0x03, 0x85, 0x81, 0x09, 0x02, 0x75, 0x08, 0x95, 0x3F,
    0x81, 0x03,
    /* Vendor USB `kr` Input Report 0x04 (64B) */
    0x85, 0x04, 0x09, 0x07, 0x75, 0x08, 0x95, 0x3F, 0x81, 0x03,
    /* Simple HID Input Report 0x3F (64B = 1B ID + 16 buttons + 4b hat/4b pad + 4x16b sticks + 52B pad) */
    0x85, 0x3F,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x10, 0x15, 0x00, 0x25, 0x01,
    0x35, 0x00, 0x45, 0x01, 0x65, 0x00, 0x75, 0x01, 0x95, 0x10, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x39, 0x15, 0x00, 0x25, 0x07,
    0x35, 0x00, 0x46, 0x3B, 0x01, 0x65, 0x14, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42,
    0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x33, 0x09, 0x34,
    0x15, 0x00, 0x27, 0xFF, 0xFF, 0x00, 0x00,
    0x35, 0x00, 0x47, 0xFF, 0xFF, 0x00, 0x00, 0x65, 0x00,
    0x75, 0x10, 0x95, 0x04, 0x81, 0x02,
    0x75, 0x08, 0x95, 0x34, 0x81, 0x03,
    0x06, 0x00, 0xFF, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x85, 0x01, 0x09, 0x03, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    0x85, 0x10, 0x09, 0x04, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    /* Output Report 0x11: 63 payload bytes + 1B ID = 64B MCU/NFC command */
    0x85, 0x11, 0x09, 0x11, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    /* Vendor USB `kr` Output Report 0x05 (64B) */
    0x85, 0x05, 0x09, 0x08, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    0x85, 0x80, 0x09, 0x05, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    0x85, 0x82, 0x09, 0x06, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83, 0xC0
};

/* Shared 540B + 32B NTAG215 read cache (accessed strictly on app_core) */
static uint8_t  g_ntag_sig[HW_NFC_SIG_LEN];
static uint8_t  g_ntag_pages[HW_NFC_NTAG215_BYTES];
static uint8_t  g_ntag_tx_buf[HW_NFC_NTAG215_BYTES];
static uint16_t g_ntag_tx_len;
static uint8_t  g_ntag_tx_spec[9];

/* Virtual SPI Flash templates */
static const uint8_t g_spi_6020[24] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x40, 0x00, 0x40, 0x00, 0x40,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x3B, 0x34, 0x3B, 0x34, 0x3B, 0x34
};

/* Factory stick calibration 0x603D..0x604E (18B) + pad 0x604F (1B); 0x6050..0x605C comes live from ctx->spi_colors */
static const uint8_t g_spi_603d[19] = {
    0xFF, 0xF7, 0x7F,  0x00, 0x08, 0x80,  0xFF, 0xF7, 0x7F,
    0x00, 0x08, 0x80,  0xFF, 0xF7, 0x7F,  0xFF, 0xF7, 0x7F,
    0xFF
};

static const uint8_t g_spi_6050[13] = {
    0x32, 0x32, 0x32, 0xFF, 0xFF, 0xFF, 0x32, 0x32, 0x32, 0x32, 0x32, 0x32, 0xFF
};

static const uint8_t g_spi_6080[24] = {
    0x50, 0xFD, 0x00, 0x00, 0xC6, 0x0F, 0x0F, 0x30,
    0x61, 0x96, 0x30, 0xF3, 0xD4, 0x14, 0x54, 0x41,
    0x15, 0x54, 0xC7, 0x79, 0x9C, 0x33, 0x36, 0x63
};

static const uint8_t g_spi_6098[18] = {
    0x0F, 0x30, 0x61, 0x96, 0x30, 0xF3, 0xD4, 0x14, 0x54,
    0x41, 0x15, 0x54, 0xC7, 0x79, 0x9C, 0x33, 0x36, 0x63
};

uint8_t switch1_crc8_smbus(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    if (data == NULL) {
        return 0x00U;
    }
    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static uint16_t s16_to_u12(int16_t v)
{
    int32_t u = 2048 + ((int32_t)v >> 4);
    if (u < 0)    u = 0;
    if (u > 4095) u = 4095;
    return (uint16_t)u;
}

static void put_s16_le(uint8_t *dst, int16_t v)
{
    uint16_t u = (uint16_t)v;
    dst[0] = (uint8_t)(u & 0xFFU);
    dst[1] = (uint8_t)(u >> 8);
}

static int16_t sw_neg_s16(int16_t v)
{
    return (v == -32768) ? 32767 : (int16_t)(-v);
}

static uint8_t encode_bat_conn(const switch1_proto_t *ctx, const gp_state_t *st)
{
    (void)ctx;
    uint8_t pct = (st != NULL) ? st->battery_pct : 100U;
    uint8_t chg = (st != NULL && st->charging) ? 0x10U : 0x00U;
    uint8_t lvl;
    if (pct >= 75U)      lvl = 0x80U;
    else if (pct >= 50U) lvl = 0x60U;
    else if (pct >= 25U) lvl = 0x40U;
    else if (pct >= 10U) lvl = 0x20U;
    else                 lvl = 0x00U;
    return (uint8_t)(lvl | chg | 0x01U);
}

static void fill_header_inputs(switch1_proto_t *ctx, uint8_t *pkt,
                               uint8_t report_id, const gp_state_t *st)
{
    pkt[0] = report_id;
    if (st != NULL && (st->imu_seq != 0U || ctx->has_imu_seq)) {
        ctx->has_imu_seq = 1U;
        ctx->timer_cnt   = st->imu_seq;
    } else {
        ctx->timer_cnt = (uint8_t)(ctx->timer_cnt + (ctx->is_usb ? 2U : 3U));
    }
    pkt[1] = ctx->timer_cnt;
    pkt[2] = encode_bat_conn(ctx, st);

    uint8_t b3 = 0U, b4 = 0U, b5 = 0U;
    if (st != NULL) {
        if (st->buttons & GP_BTN_Y)       b3 |= (1U << 0);
        if (st->buttons & GP_BTN_X)       b3 |= (1U << 1);
        if (st->buttons & GP_BTN_B)       b3 |= (1U << 2);
        if (st->buttons & GP_BTN_A)       b3 |= (1U << 3);
        if (st->buttons & GP_BTN_R)       b3 |= (1U << 6);
        if (st->buttons & GP_BTN_ZR)      b3 |= (1U << 7);

        if (st->buttons & GP_BTN_MINUS)   b4 |= (1U << 0);
        if (st->buttons & GP_BTN_PLUS)    b4 |= (1U << 1);
        if (st->buttons & GP_BTN_RS)      b4 |= (1U << 2);
        if (st->buttons & GP_BTN_LS)      b4 |= (1U << 3);
        if (st->buttons & GP_BTN_HOME)    b4 |= (1U << 4);
        if (st->buttons & GP_BTN_CAPTURE) b4 |= (1U << 5);

        uint8_t d = st->dpad;
        if (d == 3U || d == 4U || d == 5U) b5 |= (1U << 0); /* DOWN */
        if (d == 0U || d == 1U || d == 7U) b5 |= (1U << 1); /* UP */
        if (d == 1U || d == 2U || d == 3U) b5 |= (1U << 2); /* RIGHT */
        if (d == 5U || d == 6U || d == 7U) b5 |= (1U << 3); /* LEFT */
        if (st->buttons & GP_BTN_L)        b5 |= (1U << 6);
        if (st->buttons & GP_BTN_ZL)       b5 |= (1U << 7);
    }

    pkt[3] = b3;
    pkt[4] = (uint8_t)(b4 | 0x80U);
    pkt[5] = b5;

    uint16_t lx = s16_to_u12((st != NULL) ? st->lx : 0);
    uint16_t ly = s16_to_u12((st != NULL) ? st->ly : 0);
    uint16_t rx = s16_to_u12((st != NULL) ? st->rx : 0);
    uint16_t ry = s16_to_u12((st != NULL) ? st->ry : 0);

    pkt[6]  = (uint8_t)(lx & 0xFFU);
    pkt[7]  = (uint8_t)(((lx >> 8) & 0x0FU) | ((ly & 0x0FU) << 4));
    pkt[8]  = (uint8_t)((ly >> 4) & 0xFFU);
    pkt[9]  = (uint8_t)(rx & 0xFFU);
    pkt[10] = (uint8_t)(((rx >> 8) & 0x0FU) | ((ry & 0x0FU) << 4));
    pkt[11] = (uint8_t)((ry >> 4) & 0xFFU);
    pkt[12] = ctx->rumble_enabled ? 0x09U : 0x00U;
}

/*
 * Pack 3 chronological 200 Hz (5 ms) IMU samples in Nintendo Switch Pro Controller
 * body coordinates (+X=Forward, +Y=Left, +Z=Up).
 *
 * Pro2-HD canonical PCB frame (hw_imu_normalize_axes) has +X=Right, +Y=Forward, +Z=Up.
 * Rotating 90 deg CCW around +Z into Switch Pro body frame:
 *   sw_ax = +moba_ay,  sw_ay = -moba_ax,  sw_az = +moba_az
 *   sw_gx = +moba_gy,  sw_gy = -moba_gx,  sw_gz = +moba_gz
 * where sw_gy is Switch Pitch (up/down aiming) and sw_gz is Switch Yaw (left/right).
 */
static void fill_imu_block(const switch1_proto_t *ctx, const gp_state_t *st, uint8_t *out)
{
    if (ctx->imu_enabled && st != NULL) {
        for (uint32_t s = 0U; s < 3U; s++) {
            uint8_t *p = &out[13U + s * 12U];
            put_s16_le(&p[0],  st->imu_ring[s].ay);
            put_s16_le(&p[2],  sw_neg_s16(st->imu_ring[s].ax));
            put_s16_le(&p[4],  st->imu_ring[s].az);
            put_s16_le(&p[6],  st->imu_ring[s].gy);
            put_s16_le(&p[8],  sw_neg_s16(st->imu_ring[s].gx));
            put_s16_le(&p[10], st->imu_ring[s].gz);
        }
    }
}

static uint8_t spi_read_byte(const switch1_proto_t *ctx, uint32_t a)
{
    if (a >= 0x6020U && a < 0x6020U + sizeof(g_spi_6020)) {
        return g_spi_6020[a - 0x6020U];
    }
    if (a >= 0x603DU && a < 0x603DU + sizeof(g_spi_603d)) {
        return g_spi_603d[a - 0x603DU];
    }
    if (a >= 0x6050U && a < 0x6050U + sizeof(g_spi_6050)) {
        return (ctx != NULL) ? ctx->spi_colors[a - 0x6050U] : g_spi_6050[a - 0x6050U];
    }
    if (a >= 0x6080U && a < 0x6080U + sizeof(g_spi_6080)) {
        return g_spi_6080[a - 0x6080U];
    }
    if (a >= 0x6098U && a < 0x6098U + sizeof(g_spi_6098)) {
        return g_spi_6098[a - 0x6098U];
    }
    if (a >= 0x8010U && a < 0x8010U + 22U) {
        return (ctx != NULL && ctx->spi_user_cal_inited) ? ctx->spi_stick_user[a - 0x8010U] : 0xFFU;
    }
    if (a >= 0x8026U && a < 0x8026U + 26U) {
        return (ctx != NULL && ctx->spi_user_cal_inited) ? ctx->spi_imu_user[a - 0x8026U] : 0xFFU;
    }
    return 0xFFU;
}

static void handle_spi_read(const switch1_proto_t *ctx, uint8_t *rep, uint32_t addr, uint8_t req_len)
{
    uint8_t len = (req_len > 29U) ? 29U : req_len;
    rep[13] = 0x90U;
    rep[14] = 0x10U;
    rep[15] = (uint8_t)(addr & 0xFFU);
    rep[16] = (uint8_t)((addr >> 8) & 0xFFU);
    rep[17] = (uint8_t)((addr >> 16) & 0xFFU);
    rep[18] = (uint8_t)((addr >> 24) & 0xFFU);
    rep[19] = len;

    for (uint8_t i = 0U; i < len; i++) {
        rep[20U + i] = spi_read_byte(ctx, addr + i);
    }
}

void switch1_proto_init(switch1_proto_t *ctx, uint8_t is_usb)
{
    if (ctx == NULL) {
        return;
    }
    ctx->is_usb           = is_usb;
    ctx->hci_state_req    = 0xFFU;
    ctx->hci_state_dirty  = 0U;
    ctx->dock_host_valid  = 0U;
    ctx->imu_enabled      = 0U;
    ctx->rumble_enabled   = 0U;
    ctx->report_mode      = is_usb ? 0x30U : 0x3FU;
    ctx->led_mask         = 0x01U;
    ctx->home_led_on      = 0U;
    ctx->timer_cnt        = 0U;
    ctx->has_imu_seq      = 0U;
    ctx->colors_dirty     = 0U;
    ctx->mcu_enabled      = 0U;
    ctx->mcu_state        = 0x01U; /* Standby */
    ctx->nfc_state        = 0x00U;
    ctx->mcu_req_op          = (uint8_t)SW1_MCU_REQ_NONE;
    ctx->mcu_seq             = 0U;
    ctx->nfc_read_spec_valid = 0U;
    memset(ctx->nfc_read_spec, 0, sizeof(ctx->nfc_read_spec));
    ctx->nfc_read_frag       = 0U;
    ctx->nfc_frag_rep        = 0U;
    ctx->nfc_miss_cnt        = 0U;
    ctx->last_nfc_poll_ms    = 0U;
    memset(ctx->nfc_uid, 0, sizeof(ctx->nfc_uid));

    if (!ctx->spi_user_cal_inited) {
        memset(ctx->spi_stick_user, 0xFF, sizeof(ctx->spi_stick_user));
        memset(ctx->spi_imu_user,   0xFF, sizeof(ctx->spi_imu_user));
        ctx->spi_user_cal_inited = 1U;
    }

    if (ctx->spi_colors[0] == 0U && ctx->spi_colors[3] == 0U && ctx->spi_colors[12] == 0U) {
        for (uint32_t i = 0U; i < sizeof(g_spi_6050); i++) {
            ctx->spi_colors[i] = g_spi_6050[i];
        }
    }
    ctx->rumble_raw[0]  = 0x00U; ctx->rumble_raw[1] = 0x01U;
    ctx->rumble_raw[2]  = 0x40U; ctx->rumble_raw[3] = 0x40U;
    ctx->rumble_raw[4]  = 0x00U; ctx->rumble_raw[5] = 0x01U;
    ctx->rumble_raw[6]  = 0x40U; ctx->rumble_raw[7] = 0x40U;
    ctx->rumble_dirty   = 0U;
}

void switch1_proto_set_mac(switch1_proto_t *ctx, const uint8_t mac_le[6])
{
    if (ctx == NULL || mac_le == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < 6U; i++) {
        ctx->mac_le[i] = mac_le[i];
    }
    ctx->mac_le[3] = 0x58U;
}

void switch1_proto_poll_nfc_shutdown(switch1_proto_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    local_irq_disable();
    uint8_t req = ctx->mcu_req_op;
    int need_down = (req == (uint8_t)SW1_MCU_REQ_SUSPEND
                     || req == (uint8_t)SW1_MCU_REQ_NFC_STOP) ? 1 : 0;
    if (need_down) {
        ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NONE;
    }
    local_irq_enable();

    if (need_down || ((ctx->report_mode != 0x31U || !ctx->mcu_enabled) && ctx->nfc_state != 0x00U)) {
        hw_nfc_power_down();
        ctx->nfc_state     = 0x00U;
        ctx->nfc_read_frag = 0U;
        ctx->nfc_frag_rep  = 0U;
        ctx->nfc_miss_cnt  = 0U;

        hw_nfc_info_t ni;
        hw_nfc_get_info(&ni);
        if (ni.rf_active) {
            /* Shared PB7/PB9 bus was transiently busy: retry power-down on next tick */
            local_irq_disable();
            if (ctx->mcu_req_op == (uint8_t)SW1_MCU_REQ_NONE) {
                ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_SUSPEND;
            }
            local_irq_enable();
        }
    }
}

void switch1_proto_build_report30(switch1_proto_t *ctx, const gp_state_t *st,
                                  uint8_t *out, uint16_t out_len)
{
    if (ctx == NULL || out == NULL || out_len < SWITCH1_REPORT30_LEN) {
        return;
    }
    switch1_proto_poll_nfc_shutdown(ctx);
    memset(out, 0, out_len);
    fill_header_inputs(ctx, out, 0x30U, st);
    fill_imu_block(ctx, st, out);
}

void switch1_proto_build_report31(switch1_proto_t *ctx, const gp_state_t *st,
                                  uint8_t out362[SWITCH1_REPORT31_LEN], uint32_t now_ms)
{
    if (ctx == NULL || out362 == NULL) {
        return;
    }
    memset(out362, 0, SWITCH1_REPORT31_LEN);
    fill_header_inputs(ctx, out362, 0x31U, st);
    fill_imu_block(ctx, st, out362);

    /* 313-byte MCU section: mcu[0..311] + mcu[312]=CRC8-SMBUS */
    uint8_t *mcu = &out362[49];

    local_irq_disable();
    uint8_t req = ctx->mcu_req_op;
    ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NONE;
    local_irq_enable();

    if (req == (uint8_t)SW1_MCU_REQ_SUSPEND) {
        hw_nfc_power_down();
        ctx->nfc_state     = 0x00U;
        ctx->nfc_read_frag = 0U;
        ctx->nfc_frag_rep  = 0U;
        ctx->nfc_miss_cnt  = 0U;
    } else if (req == (uint8_t)SW1_MCU_REQ_NFC_STOP) {
        hw_nfc_power_down();
        ctx->nfc_state     = 0x00U;
        ctx->nfc_read_frag = 0U;
        ctx->nfc_frag_rep  = 0U;
        ctx->nfc_miss_cnt  = 0U;
    } else if (req == (uint8_t)SW1_MCU_REQ_NFC_START) {
        ctx->mcu_state        = 0x04U;
        ctx->nfc_state        = 0x01U; /* Polling */
        ctx->nfc_read_frag    = 0U;
        ctx->nfc_frag_rep     = 0U;
        ctx->nfc_miss_cnt     = 0U;
        ctx->last_nfc_poll_ms = 0U;
    } else if (req == (uint8_t)SW1_MCU_REQ_NFC_READ) {
        ctx->nfc_state = 0x02U; /* Reading */
        uint8_t uid[HW_NFC_UID_LEN];
        uint8_t spec[9];
        uint8_t spec_valid;
        local_irq_disable();
        spec_valid = ctx->nfc_read_spec_valid;
        memcpy(spec, ctx->nfc_read_spec, sizeof(spec));
        local_irq_enable();

        if (hw_nfc_read_ntag215(uid, g_ntag_sig, g_ntag_pages)) {
            memcpy(ctx->nfc_uid, uid, HW_NFC_UID_LEN);
            /* Assemble exact requested page ranges (1..3 blocks) per Switch 0x11 (02 06) spec */
            if (!spec_valid || spec[0] == 0U || spec[0] > 3U) {
                memset(spec, 0, sizeof(spec));
                spec[0] = 0x02U;
                spec[1] = 0x00U; spec[2] = 0x3BU; /* Block 0: pages 0..59  (240B) */
                spec[3] = 0x3CU; spec[4] = 0x86U; /* Block 1: pages 60..134 (300B) */
            }
            memcpy(g_ntag_tx_spec, spec, sizeof(g_ntag_tx_spec));
            uint16_t tx_off = 0U;
            for (uint8_t b = 0U; b < spec[0] && b < 3U; b++) {
                uint8_t p0 = spec[1U + (uint32_t)b * 2U];
                uint8_t p1 = spec[2U + (uint32_t)b * 2U];
                if (p0 >= HW_NFC_NTAG215_PAGES || p1 < p0) {
                    continue;
                }
                if (p1 >= HW_NFC_NTAG215_PAGES) {
                    p1 = (uint8_t)(HW_NFC_NTAG215_PAGES - 1U);
                }
                for (uint16_t p = p0; p <= p1 && (uint32_t)tx_off + 4U <= sizeof(g_ntag_tx_buf); p++) {
                    memcpy(&g_ntag_tx_buf[tx_off], &g_ntag_pages[(uint32_t)p * 4U], 4U);
                    tx_off = (uint16_t)(tx_off + 4U);
                }
            }
            if (tx_off == 0U) {
                memcpy(g_ntag_tx_buf, g_ntag_pages, HW_NFC_NTAG215_BYTES);
                tx_off = HW_NFC_NTAG215_BYTES;
            }
            g_ntag_tx_len         = tx_off;
            ctx->nfc_read_frag    = 1U;
            ctx->nfc_frag_rep     = 0U;
            ctx->nfc_miss_cnt     = 0U;
            ctx->last_nfc_poll_ms = now_ms;
        } else {
            ctx->nfc_state     = 0x07U; /* Tag lost / read error */
            ctx->nfc_read_frag = 0U;
            ctx->nfc_frag_rep  = 0U;
        }
    } else if (req == (uint8_t)SW1_MCU_REQ_NFC_WRITE) {
        uint8_t wr_buf[4];
        memcpy(wr_buf, ctx->nfc_wr_data, 4U);
        if (hw_nfc_write_ntag215_page(ctx->nfc_uid, ctx->nfc_wr_page, wr_buf)) {
            ctx->nfc_state = 0x05U; /* Write complete */
        } else {
            ctx->nfc_state = 0x07U;
        }
    }

    /* Emit Switch Pro `0x3A` 1- or 2-fragment NTAG215 payload */
    if (ctx->nfc_read_frag == 1U) {
        uint16_t copy_len = (g_ntag_tx_len <= 245U) ? g_ntag_tx_len : 245U;
        uint16_t plen     = (uint16_t)(60U + copy_len);
        uint8_t  is_last  = (g_ntag_tx_len <= 245U) ? 1U : 0U;

        mcu[0]  = 0x3AU;
        mcu[1]  = 0x00U;
        mcu[2]  = 0x07U;
        mcu[3]  = 0x01U; /* Packet 1 */
        mcu[4]  = 0x00U;
        mcu[5]  = (uint8_t)((is_last ? 0x08U : 0x00U) | ((plen >> 8) & 0x07U));
        mcu[6]  = (uint8_t)(plen & 0xFFU);
        mcu[7]  = 0x02U;
        mcu[11] = 0x01U; /* 1 tag */
        mcu[12] = 0x02U; /* Type 2 / NTAG215 */
        mcu[13] = 0x00U;
        mcu[14] = HW_NFC_UID_LEN; /* 7B UID */
        memcpy(&mcu[15], ctx->nfc_uid, HW_NFC_UID_LEN);
        /* mcu[22..25] = 4 zero bytes; mcu[26..57] = 32B ECC signature; mcu[58..66] = 9B read spec */
        memcpy(&mcu[26], g_ntag_sig, HW_NFC_SIG_LEN);
        memcpy(&mcu[58], g_ntag_tx_spec, 9U);
        memcpy(&mcu[67], &g_ntag_tx_buf[0], copy_len);

        ctx->nfc_frag_rep++;
        if (ctx->nfc_frag_rep >= 3U) {
            ctx->nfc_frag_rep = 0U;
            if (is_last) {
                ctx->nfc_read_frag = 0U;
                ctx->nfc_state     = 0x04U; /* Finished reading / holding tag */
            } else {
                ctx->nfc_read_frag = 2U;
            }
        }
        mcu[312] = switch1_crc8_smbus(mcu, 312U);
        return;
    }
    if (ctx->nfc_read_frag == 2U) {
        uint16_t rem = (g_ntag_tx_len > 245U) ? (uint16_t)(g_ntag_tx_len - 245U) : 0U;
        if (rem > 305U) {
            rem = 305U;
        }
        mcu[0] = 0x3AU;
        mcu[1] = 0x00U;
        mcu[2] = 0x07U;
        mcu[3] = 0x02U; /* Packet 2 (NOT 0x82; final flag is bit 3 of mcu[5] -> 0x09 0x27 for 295B) */
        mcu[4] = 0x00U;
        mcu[5] = (uint8_t)(0x08U | ((rem >> 8) & 0x07U));
        mcu[6] = (uint8_t)(rem & 0xFFU);
        if (rem > 0U) {
            memcpy(&mcu[7], &g_ntag_tx_buf[245], rem);
        }

        ctx->nfc_frag_rep++;
        if (ctx->nfc_frag_rep >= 3U) {
            ctx->nfc_frag_rep  = 0U;
            ctx->nfc_read_frag = 0U;
            ctx->nfc_state     = 0x04U; /* Finished reading / holding tag */
        }
        mcu[312] = switch1_crc8_smbus(mcu, 312U);
        return;
    }

    if (!ctx->mcu_enabled) {
        mcu[0]   = 0xFFU;
        mcu[312] = switch1_crc8_smbus(mcu, 312U);
        return;
    }

    if (req == (uint8_t)SW1_MCU_REQ_STATUS_01 || ctx->mcu_state != 0x04U) {
        /* MCU Status Packet `0x01` (FW 0x0003.0x0005 matching Subcmd 0x21 & Stock 0.22) */
        mcu[0]   = 0x01U;
        mcu[1]   = 0x00U;
        mcu[2]   = 0x00U;
        mcu[3]   = 0x00U;
        mcu[4]   = 0x03U;
        mcu[5]   = 0x00U;
        mcu[6]   = 0x05U;
        mcu[7]   = ctx->mcu_state;
        mcu[312] = switch1_crc8_smbus(mcu, 312U);
        return;
    }

    /* Periodic ~65 ms MFRC522 RF tag polling while in NFC mode (3-miss removal debounce) */
    if ((ctx->nfc_state == 0x01U || ctx->nfc_state == 0x09U || ctx->nfc_state == 0x04U)
        && (uint32_t)(now_ms - ctx->last_nfc_poll_ms) >= 65U) {
        ctx->last_nfc_poll_ms = now_ms;
        uint8_t uid[HW_NFC_UID_LEN];
        if (hw_nfc_poll_uid(uid)) {
            memcpy(ctx->nfc_uid, uid, HW_NFC_UID_LEN);
            ctx->nfc_miss_cnt = 0U;
            if (ctx->nfc_state == 0x01U) {
                ctx->nfc_state = 0x09U; /* Tag detected! */
            }
        } else if (ctx->nfc_state == 0x09U || ctx->nfc_state == 0x04U) {
            ctx->nfc_miss_cnt++;
            if (ctx->nfc_miss_cnt >= 3U) {
                ctx->nfc_miss_cnt = 0U;
                ctx->nfc_state    = 0x01U; /* Tag removed -> resume polling */
            }
        }
    }

    /* Switch Pro NFC Status Packet `0x2A`:
     *   mcu[0..7]   = 2A 00 05 00 <seq> 09 31 <nfc_state>
     *   mcu[8..10]  = 00 00 00 (3 reserved zero bytes)
     *   mcu[11..15] = 01 01 02 00 07 (1 tag, Type 2 NTAG215, 7B UID)
     *   mcu[16..22] = 7-byte UID */
    mcu[0] = 0x2AU;
    mcu[1] = 0x00U;
    mcu[2] = 0x05U;
    mcu[3] = 0x00U;
    mcu[4] = 0x00U;
    mcu[5] = 0x09U;
    mcu[6] = 0x31U;
    mcu[7] = ctx->nfc_state;
    if (ctx->nfc_state == 0x09U || ctx->nfc_state == 0x02U
        || ctx->nfc_state == 0x03U || ctx->nfc_state == 0x04U
        || ctx->nfc_state == 0x05U) {
        mcu[11] = 0x01U;
        mcu[12] = 0x01U;
        mcu[13] = 0x02U;
        mcu[14] = 0x00U;
        mcu[15] = HW_NFC_UID_LEN;
        memcpy(&mcu[16], ctx->nfc_uid, HW_NFC_UID_LEN);
        if (ctx->nfc_state == 0x03U || ctx->nfc_state == 0x05U) {
            ctx->nfc_state = 0x04U;
        }
    }
    mcu[312] = switch1_crc8_smbus(mcu, 312U);
}

void switch1_proto_build_report3f(const gp_state_t *st, uint8_t out12[12])
{
    if (out12 == NULL) {
        return;
    }
    memset(out12, 0, 12U);
    out12[0] = 0x3FU;
    if (st == NULL) {
        out12[3] = 0x08U;
        out12[5] = 0x80U; out12[7] = 0x80U; out12[9] = 0x80U; out12[11] = 0x80U;
        return;
    }
    uint8_t b1 = 0U, b2 = 0U;
    if (st->buttons & GP_BTN_B)       b1 |= (1U << 0);
    if (st->buttons & GP_BTN_A)       b1 |= (1U << 1);
    if (st->buttons & GP_BTN_Y)       b1 |= (1U << 2);
    if (st->buttons & GP_BTN_X)       b1 |= (1U << 3);
    if (st->buttons & GP_BTN_L)       b1 |= (1U << 4);
    if (st->buttons & GP_BTN_R)       b1 |= (1U << 5);
    if (st->buttons & GP_BTN_ZL)      b1 |= (1U << 6);
    if (st->buttons & GP_BTN_ZR)      b1 |= (1U << 7);

    if (st->buttons & GP_BTN_MINUS)   b2 |= (1U << 0);
    if (st->buttons & GP_BTN_PLUS)    b2 |= (1U << 1);
    if (st->buttons & GP_BTN_LS)      b2 |= (1U << 2);
    if (st->buttons & GP_BTN_RS)      b2 |= (1U << 3);
    if (st->buttons & GP_BTN_HOME)    b2 |= (1U << 4);
    if (st->buttons & GP_BTN_CAPTURE) b2 |= (1U << 5);

    out12[1] = b1;
    out12[2] = b2;
    out12[3] = (st->dpad <= 8U) ? st->dpad : 8U;

    uint16_t lx = (uint16_t)((int32_t)st->lx + 32768);
    uint16_t ly = (uint16_t)(32767 - (int32_t)st->ly);
    uint16_t rx = (uint16_t)((int32_t)st->rx + 32768);
    uint16_t ry = (uint16_t)(32767 - (int32_t)st->ry);
    out12[4]  = (uint8_t)(lx & 0xFFU); out12[5]  = (uint8_t)(lx >> 8);
    out12[6]  = (uint8_t)(ly & 0xFFU); out12[7]  = (uint8_t)(ly >> 8);
    out12[8]  = (uint8_t)(rx & 0xFFU); out12[9]  = (uint8_t)(rx >> 8);
    out12[10] = (uint8_t)(ry & 0xFFU); out12[11] = (uint8_t)(ry >> 8);
}

int switch1_proto_handle_output(switch1_proto_t *ctx, const gp_state_t *st,
                                const uint8_t *data, uint16_t len,
                                uint8_t *reply_out, uint16_t reply_len)
{
    if (ctx == NULL || data == NULL || len < 2U) {
        return 0;
    }

    if (data[0] == 0x10U) {
        if (ctx->rumble_enabled && len >= 10U) {
            local_irq_disable();
            for (uint32_t i = 0U; i < 8U; i++) {
                ctx->rumble_raw[i] = data[2U + i];
            }
            ctx->rumble_dirty = 1U;
            local_irq_enable();
        }
        return 0;
    }

    /* Output Report `0x11`: MCU / NFC Command + HD Rumble */
    if (data[0] == 0x11U) {
        if (ctx->rumble_enabled && len >= 10U) {
            local_irq_disable();
            for (uint32_t i = 0U; i < 8U; i++) {
                ctx->rumble_raw[i] = data[2U + i];
            }
            ctx->rumble_dirty = 1U;
            local_irq_enable();
        }
        if (len >= 12U) {
            uint8_t mcu_cmd = data[10];
            uint8_t mcu_sub = data[11];
            ctx->mcu_seq    = (len >= 13U) ? data[12] : 0U;
            if (mcu_cmd == 0x01U) {
                if (ctx->mcu_req_op == (uint8_t)SW1_MCU_REQ_NONE) {
                    ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_STATUS_01;
                }
            } else if (mcu_cmd == 0x02U) {
                if (mcu_sub == 0x01U) {
                    ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NFC_START;
                } else if (mcu_sub == 0x02U) {
                    ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NFC_STOP;
                } else if (mcu_sub == 0x04U) {
                    /* Never overwrite a queued START/STOP/READ/WRITE command with a status poll */
                    if (ctx->mcu_req_op == (uint8_t)SW1_MCU_REQ_NONE) {
                        ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NFC_STATUS;
                    }
                } else if (mcu_sub == 0x06U) {
                    local_irq_disable();
                    if (len >= 35U) {
                        memcpy(ctx->nfc_read_spec, &data[26], 9U);
                        ctx->nfc_read_spec_valid = 1U;
                    } else {
                        ctx->nfc_read_spec_valid = 0U;
                    }
                    ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_NFC_READ;
                    local_irq_enable();
                } else if (mcu_sub == 0x08U && len >= 21U) {
                    ctx->nfc_wr_page = data[15];
                    memcpy(ctx->nfc_wr_data, &data[16], 4U);
                    ctx->mcu_req_op  = (uint8_t)SW1_MCU_REQ_NFC_WRITE;
                }
            }
        }
        return 0;
    }

    if (data[0] != 0x01U || len < 11U) {
        return 0;
    }

    if (ctx->rumble_enabled && len >= 10U) {
        local_irq_disable();
        for (uint32_t i = 0U; i < 8U; i++) {
            ctx->rumble_raw[i] = data[2U + i];
        }
        ctx->rumble_dirty = 1U;
        local_irq_enable();
    }

    if (reply_out == NULL || reply_len < SWITCH1_REPORT30_LEN) {
        return 0;
    }

    memset(reply_out, 0, reply_len);
    fill_header_inputs(ctx, reply_out, 0x21U, st);

    uint8_t sub = data[10];
    switch (sub) {
    case 0x01U: {
        uint8_t step = (len >= 12U) ? data[11] : 0x01U;
        reply_out[13] = 0x81U;
        reply_out[14] = 0x01U;
        reply_out[15] = step;
        if (step == 0x01U) {
            if (len >= 18U) {
                local_irq_disable();
                for (uint32_t i = 0U; i < 6U; i++) {
                    ctx->dock_host_mac[i] = data[12U + i];
                }
                local_irq_enable();
            }
            for (uint32_t i = 0U; i < 6U; i++) {
                reply_out[16U + i] = ctx->mac_le[i];
            }
            for (uint32_t i = 0U; i < 16U; i++) {
                reply_out[22U + i] = (uint8_t)(ctx->mac_le[i % 6U] ^ 0xAAU);
            }
        } else if (step == 0x02U) {
            for (uint32_t i = 0U; i < 16U; i++) {
                reply_out[16U + i] = (len > 12U + i) ? data[12U + i] : (uint8_t)(0x55U ^ i);
            }
        } else if (step == 0x03U) {
            ctx->dock_host_valid = 1U;
        }
        break;
    }

    case 0x02U:
        /* Switch Pro Device Info reply (Subcmd 0x02):
         *   82 02  03 48  03 02  <MAC_BE[6]>  03 02 */
        reply_out[13] = 0x82U;
        reply_out[14] = 0x02U;
        reply_out[15] = 0x03U; reply_out[16] = 0x48U;
        reply_out[17] = 0x03U;
        reply_out[18] = 0x02U;
        for (uint32_t i = 0U; i < 6U; i++) {
            reply_out[19U + i] = ctx->mac_le[5U - i];
        }
        reply_out[25] = 0x03U;
        reply_out[26] = 0x02U;
        break;

    case 0x03U:
        if (len >= 12U) {
            uint8_t prev = ctx->report_mode;
            ctx->report_mode = data[11];
            if (prev == 0x31U && data[11] != 0x31U) {
                ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_SUSPEND;
            }
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x03U;
        break;

    case 0x04U:
        reply_out[13] = 0x83U;
        reply_out[14] = 0x04U;
        break;

    case 0x06U:
        if (len >= 12U) {
            local_irq_disable();
            ctx->hci_state_req   = data[11];
            ctx->hci_state_dirty = 1U;
            local_irq_enable();
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x06U;
        break;

    case 0x10U:
        if (len >= 16U) {
            uint32_t addr = (uint32_t)data[11]
                          | ((uint32_t)data[12] << 8)
                          | ((uint32_t)data[13] << 16)
                          | ((uint32_t)data[14] << 24);
            handle_spi_read(ctx, reply_out, addr, data[15]);
        } else {
            reply_out[13] = 0x80U;
            reply_out[14] = 0x10U;
        }
        break;

    case 0x11U:
        if (len >= 16U) {
            uint32_t addr = (uint32_t)data[11]
                          | ((uint32_t)data[12] << 8)
                          | ((uint32_t)data[13] << 16)
                          | ((uint32_t)data[14] << 24);
            uint8_t wlen = data[15];
            local_irq_disable();
            if (!ctx->spi_user_cal_inited) {
                memset(ctx->spi_stick_user, 0xFF, sizeof(ctx->spi_stick_user));
                memset(ctx->spi_imu_user,   0xFF, sizeof(ctx->spi_imu_user));
                ctx->spi_user_cal_inited = 1U;
            }
            for (uint8_t i = 0U; i < wlen && (uint16_t)(16U + i) < len; i++) {
                uint32_t a = addr + i;
                uint8_t  v = data[16U + i];
                if (a >= 0x6050U && a < 0x6050U + sizeof(ctx->spi_colors)) {
                    ctx->spi_colors[a - 0x6050U] = v;
                    ctx->colors_dirty = 1U;
                } else if (a >= 0x8010U && a < 0x8010U + sizeof(ctx->spi_stick_user)) {
                    ctx->spi_stick_user[a - 0x8010U] = v;
                    ctx->user_cal_dirty = 1U;
                } else if (a >= 0x8026U && a < 0x8026U + sizeof(ctx->spi_imu_user)) {
                    ctx->spi_imu_user[a - 0x8026U] = v;
                    ctx->user_cal_dirty = 1U;
                }
            }
            local_irq_enable();
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x11U;
        reply_out[15] = 0x00U;
        break;

    case 0x12U: /* SPI Sector Erase (4 KB user calibration sector @ 0x8000) */
        if (len >= 15U) {
            uint32_t addr = (uint32_t)data[11]
                          | ((uint32_t)data[12] << 8)
                          | ((uint32_t)data[13] << 16)
                          | ((uint32_t)data[14] << 24);
            if ((addr & 0xFFFFF000U) == 0x8000U) {
                local_irq_disable();
                memset(ctx->spi_stick_user, 0xFF, sizeof(ctx->spi_stick_user));
                memset(ctx->spi_imu_user,   0xFF, sizeof(ctx->spi_imu_user));
                ctx->spi_user_cal_inited = 1U;
                ctx->user_cal_dirty      = 1U;
                local_irq_enable();
            }
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x12U;
        reply_out[15] = 0x00U;
        break;

    case 0x21U: { /* Set MCU Configuration (`0xA0 0x21` + 33B MCU status + CRC8-SMBUS) */
        if (len >= 14U && data[11] == 0x21U) {
            uint8_t mode = data[13];
            if (mode == 0x04U) {
                ctx->mcu_state = 0x04U; /* NFC mode */
            } else if (mode == 0x00U || mode == 0x01U) {
                ctx->mcu_state = 0x01U; /* Standby */
            } else {
                ctx->mcu_state = mode;
            }
        }
        reply_out[13] = 0xA0U;
        reply_out[14] = 0x21U;
        reply_out[15] = 0x01U;
        reply_out[16] = 0x00U;
        reply_out[17] = 0xFFU;
        reply_out[18] = 0x00U;
        reply_out[19] = 0x03U;
        reply_out[20] = 0x00U;
        reply_out[21] = 0x05U;
        reply_out[22] = (len >= 14U && data[13] == 0x00U) ? 0x06U : ctx->mcu_state;
        reply_out[48] = switch1_crc8_smbus(&reply_out[15], 33U);
        break;
    }

    case 0x22U: /* Set MCU State (0=Suspend, 1=Resume) */
        if (len >= 12U) {
            ctx->mcu_enabled = (data[11] != 0U) ? 1U : 0U;
            if (!ctx->mcu_enabled) {
                ctx->mcu_state  = 0x01U;
                ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_SUSPEND;
            } else {
                ctx->mcu_req_op = (uint8_t)SW1_MCU_REQ_STATUS_01;
            }
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x22U;
        break;

    case 0x30U:
        if (len >= 12U) {
            uint8_t p = data[11];
            ctx->led_mask = (uint8_t)((p & 0x0FU) | ((p >> 4) & 0x0FU));
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x30U;
        break;

    case 0x38U: /* Set HOME Light (any non-zero intensity -> ON) */
        if (len >= 14U) {
            ctx->home_led_on = ((data[12] | data[13]) != 0U) ? 1U : 0U;
        } else if (len >= 13U) {
            ctx->home_led_on = (data[12] != 0U) ? 1U : 0U;
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x38U;
        break;

    case 0x40U:
        if (len >= 12U) {
            ctx->imu_enabled = (data[11] != 0U) ? 1U : 0U;
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x40U;
        break;

    case 0x48U:
        if (len >= 12U) {
            uint8_t en = (data[11] != 0U) ? 1U : 0U;
            if (!en && ctx->rumble_enabled) {
                static const uint8_t neutral[8] = {
                    0x00U, 0x01U, 0x40U, 0x40U, 0x00U, 0x01U, 0x40U, 0x40U
                };
                local_irq_disable();
                for (uint32_t i = 0U; i < 8U; i++) {
                    ctx->rumble_raw[i] = neutral[i];
                }
                ctx->rumble_dirty = 1U;
                local_irq_enable();
            }
            ctx->rumble_enabled = en;
        }
        reply_out[13] = 0x80U;
        reply_out[14] = 0x48U;
        break;

    case 0x50U: {
        uint32_t reg_v = 0x068CU;
        if (st != NULL && st->vbat_mv >= 3000U) {
            reg_v = ((uint32_t)st->vbat_mv * 400U) / 1000U;
            if (reg_v < 1300U) reg_v = 1300U;
            if (reg_v > 1760U) reg_v = 1760U;
        }
        reply_out[13] = 0xD0U;
        reply_out[14] = 0x50U;
        reply_out[15] = (uint8_t)(reg_v & 0xFFU);
        reply_out[16] = (uint8_t)((reg_v >> 8) & 0xFFU);
        break;
    }

    default:
        reply_out[13] = 0x80U;
        reply_out[14] = sub;
        break;
    }

    return 1;
}

int switch1_proto_consume_rumble(switch1_proto_t *ctx, uint8_t out8[8])
{
    if (ctx == NULL || !ctx->rumble_dirty || out8 == NULL) {
        return 0;
    }
    local_irq_disable();
    for (uint32_t i = 0U; i < 8U; i++) {
        out8[i] = ctx->rumble_raw[i];
    }
    ctx->rumble_dirty = 0U;
    local_irq_enable();
    return 1;
}

int switch1_proto_consume_hci_state(switch1_proto_t *ctx, uint8_t *state_out)
{
    if (ctx == NULL || !ctx->hci_state_dirty) {
        return 0;
    }
    local_irq_disable();
    uint8_t v = ctx->hci_state_req;
    ctx->hci_state_dirty = 0U;
    ctx->hci_state_req   = 0xFFU;
    local_irq_enable();
    if (state_out != NULL) {
        *state_out = v;
    }
    return 1;
}

int switch1_proto_consume_dock_mac(switch1_proto_t *ctx, uint8_t mac_out[6])
{
    if (ctx == NULL || !ctx->dock_host_valid) {
        return 0;
    }
    local_irq_disable();
    if (mac_out != NULL) {
        for (uint32_t i = 0U; i < 6U; i++) {
            mac_out[i] = ctx->dock_host_mac[i];
        }
    }
    ctx->dock_host_valid = 0U;
    local_irq_enable();
    return 1;
}

void switch1_proto_set_colors(switch1_proto_t *ctx, const uint8_t colors13[13])
{
    if (ctx == NULL || colors13 == NULL) {
        return;
    }
    local_irq_disable();
    for (uint32_t i = 0U; i < 13U; i++) {
        ctx->spi_colors[i] = colors13[i];
    }
    ctx->colors_dirty = 0U;
    local_irq_enable();
}

int switch1_proto_consume_colors(switch1_proto_t *ctx, uint8_t out13[13])
{
    if (ctx == NULL || !ctx->colors_dirty) {
        return 0;
    }
    local_irq_disable();
    if (out13 != NULL) {
        for (uint32_t i = 0U; i < 13U; i++) {
            out13[i] = ctx->spi_colors[i];
        }
    }
    ctx->colors_dirty = 0U;
    local_irq_enable();
    return 1;
}

void switch1_proto_set_user_cal(switch1_proto_t *ctx, const uint8_t stick22[22], const uint8_t imu26[26])
{
    if (ctx == NULL) {
        return;
    }
    local_irq_disable();
    if (stick22 != NULL) {
        memcpy(ctx->spi_stick_user, stick22, sizeof(ctx->spi_stick_user));
    } else {
        memset(ctx->spi_stick_user, 0xFF, sizeof(ctx->spi_stick_user));
    }
    if (imu26 != NULL) {
        memcpy(ctx->spi_imu_user, imu26, sizeof(ctx->spi_imu_user));
    } else {
        memset(ctx->spi_imu_user, 0xFF, sizeof(ctx->spi_imu_user));
    }
    ctx->spi_user_cal_inited = 1U;
    ctx->user_cal_dirty      = 0U;
    local_irq_enable();
}

int switch1_proto_consume_user_cal(switch1_proto_t *ctx, uint8_t stick22_out[22], uint8_t imu26_out[26])
{
    if (ctx == NULL || !ctx->user_cal_dirty) {
        return 0;
    }
    local_irq_disable();
    if (stick22_out != NULL) {
        memcpy(stick22_out, ctx->spi_stick_user, sizeof(ctx->spi_stick_user));
    }
    if (imu26_out != NULL) {
        memcpy(imu26_out, ctx->spi_imu_user, sizeof(ctx->spi_imu_user));
    }
    ctx->user_cal_dirty = 0U;
    local_irq_enable();
    return 1;
}
