/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) 6-Axis IMU Driver & True Z-Axis Static Calibration Engine
 * over bit-bang I2C (PB7=SCL, PB9=SDA).
 *
 * Shared PB7/PB9 bus discipline:
 *   - Before any I2C transaction: keep PB6 (NFC_CS) HIGH so MFRC522 ignores PB7/PB9.
 *   - After any I2C transaction: release PB7 back to INPUT + PU so '+' button works.
 */
#include <stdint.h>
#include "asm/br23.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "hw_nfc.h"
#include "hw_imu.h"

#define IMU_CAL_STILL_WINDOW   256   /* +/-256 LSB stillness detection threshold */
#define IMU_CAL_TARGET_SAMPLES 400U  /* 400 x 5 ms = 2.00 s continuous stillness */
#define IMU_CAL_TIMEOUT_MS     15000U

static hw_imu_info_t g_imu;
#if defined(BOARD_PRO2HD)
static uint32_t        g_imu_last_reprobe_ms;
static uint8_t         g_imu_consec_err;
static uint8_t         g_imu_drdy_miss;
static uint8_t         g_imu_reinit_active;
static uint8_t         g_imu_reinit_idx;
static uint8_t         g_imu_reinit_who;
static uint8_t         g_imu_reinit_pair;
static uint8_t         g_imu_backoff_shift;
static uint8_t         g_imu_reprobe_now;
static uint8_t         g_imu_req_reinit_valid;
static uint32_t        g_imu_req_reinit_ms;
static uint32_t        g_imu_reinit_next_ms;
static hw_imu_health_t g_imu_health;
#endif

static uint8_t  g_cal_done;
static int      g_cal_ok;
static uint32_t g_cal_start_ms;
static int16_t  g_cal_base[6];
static int32_t  g_cal_sum[6];
static int16_t  g_cal_result[6];

static int16_t clamp_s16(int32_t v)
{
    if (v > 32767)  return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

static int16_t neg_s16(int16_t v)
{
    return (v == -32768) ? 32767 : (int16_t)(-v);
}

/* Per-chip PCB orientation axis normalization */
void hw_imu_normalize_axes(uint8_t chip_id, int16_t raw[6])
{
    if (raw == 0) {
        return;
    }
    if (chip_id == 1U || chip_id == 13U) {
        /* LSM330TR (1) & BMI160 (13): 90 deg CCW in XY -> ax'=-ay, ay'=ax, gx'=-gy, gy'=gx */
        int16_t ax = raw[0], ay = raw[1];
        int16_t gx = raw[3], gy = raw[4];
        raw[0] = neg_s16(ay);
        raw[1] = ax;
        raw[3] = neg_s16(gy);
        raw[4] = gx;
    } else if (chip_id == 19U) {
        /* LSM6DS0 (19): 90 deg CW in XY -> ax'=ay, ay'=-ax, gx'=gy, gy'=-gx */
        int16_t ax = raw[0], ay = raw[1];
        int16_t gx = raw[3], gy = raw[4];
        raw[0] = ay;
        raw[1] = neg_s16(ax);
        raw[3] = gy;
        raw[4] = neg_s16(gx);
    } else if (chip_id == 21U) {
        /* LSM6DSV16 (21): swap accel X <-> Z */
        int16_t ax = raw[0];
        raw[0] = raw[2];
        raw[2] = ax;
    }
}

/* Single source of truth for per-chip 16-bit register byte order:
 *   1 = little-endian (LSM330TR, BMI160, QMI8658 CTRL1=0x40 BE=0, LSM6DS* family)
 *   0 = big-endian    (ICM/MPU, ICM426xx, SC7I22) */
uint8_t hw_imu_chip_is_le(uint8_t chip_id)
{
    if (chip_id == 1U || chip_id == 13U || (chip_id >= 14U && chip_id <= 21U)) {
        return 1U;
    }
    return 0U;
}

static int16_t decode_s16(const uint8_t *p, uint8_t is_le)
{
    if (is_le) {
        return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
    }
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

void hw_imu_decode_raw(uint8_t chip_id, const uint8_t buf12[12], int16_t raw_out[6])
{
    if (buf12 == 0 || raw_out == 0) {
        return;
    }
    uint8_t is_le = hw_imu_chip_is_le(chip_id);
    for (uint32_t i = 0U; i < 6U; i++) {
        raw_out[i] = decode_s16(&buf12[i * 2U], is_le);
    }
    hw_imu_normalize_axes(chip_id, raw_out);
}

/*
 * Per-chip MEMS gyro sensitivity
 * normalization (`(val * mul) / 255`), normalizing every supported MEMS gyro die
 * (16.384 LSB/dps ICM/MPU/BMI160/SC7I22, 16.0 LSB/dps QMI8658, 14.2857 LSB/dps LSM6DS*)
 * to Nintendo Switch Pro Controller's canonical 0x343B (13371 / 936 dps = 14.2857 LSB/dps).
 */
int16_t hw_imu_scale_gyro(uint8_t chip_id, int16_t val)
{
    static const uint16_t k_gyro_mul_255[23] = {
        255U, /*  0: default 1:1 */
        248U, /*  1: LSM330TR   (0xF8) */
        226U, /*  2: ICM20600   (0xE2) */
        225U, /*  3: MPU-AF     (0xE1) */
        222U, /*  4: MPU-AE     (0xDE) */
        225U, /*  5: MPU-90     (0xE1) */
        226U, /*  6: MPU-B7     (0xE2) */
        222U, /*  7: MPU-CF     (0xDE) */
        225U, /*  8: MPU-3F     (0xE1) */
        226U, /*  9: ICM426-BC  (0xE2) */
        229U, /* 10: ICM426-BD  (0xE5) */
        234U, /* 11: ICM426-32  (0xEA) */
        225U, /* 12: ICM426-20  (0xE1) */
        224U, /* 13: BMI160     (0xE0) */
        230U, /* 14: QMI8658    (0xE6) */
        257U, /* 15: LSM6DS-69B (0x101) */
        254U, /* 16: LSM6DS3    (0xFE) */
        256U, /* 17: LSM6DS3TRC (0x100) */
        256U, /* 18: LSM6DSR    (0x100) */
        263U, /* 19: LSM6DS0    (0x107) */
        258U, /* 20: LSM6DSV    (0x102) */
        259U, /* 21: LSM6DSV16  (0x103) */
        226U, /* 22: SC7I22     (0xE2) */
    };
    uint32_t mul = (chip_id <= 22U) ? k_gyro_mul_255[chip_id] : 255U;
    return clamp_s16(((int32_t)val * (int32_t)mul) / 255);
}

void hw_imu_set_offsets(const int16_t off6[6])
{
    if (off6 != 0) {
        for (uint32_t i = 0U; i < 6U; i++) {
            g_imu.off[i] = off6[i];
        }
        g_imu.cal_source = 2U;
    }
}

void hw_imu_set_vm37_offsets(const int16_t vm37_off[6])
{
    if (vm37_off == 0) {
        return;
    }
    g_imu.off[0] = vm37_off[0];
    g_imu.off[1] = vm37_off[1];
    /* Stock VM37 stores raw flat Z acceleration (~+3692 LSB) in off[2] and skips Z subtraction,
     * causing ~0.12g bias with 0x6020 origin=(234,-200,495). Convert raw Z rest reading into true
     * zero-bias relative to +/-1.000g (4096 LSB) so clean 0x6020 origin=(0,0,0) yields 1.000g! */
    if (vm37_off[2] > 2048) {
        g_imu.off[2] = (int16_t)(vm37_off[2] - 4096);
    } else if (vm37_off[2] < -2048) {
        g_imu.off[2] = (int16_t)(vm37_off[2] + 4096);
    } else {
        g_imu.off[2] = vm37_off[2];
    }
    g_imu.off[3] = vm37_off[3];
    g_imu.off[4] = vm37_off[4];
    g_imu.off[5] = vm37_off[5];
    g_imu.cal_source = 1U;
}

void hw_imu_cal_start(uint32_t now_ms)
{
    g_imu.calibrating   = 1U;
    g_imu.cal_still_cnt = 0U;
    g_cal_done          = 0U;
    g_cal_ok            = 0;
    g_cal_start_ms      = now_ms;
    for (uint32_t i = 0U; i < 6U; i++) {
        g_cal_base[i] = 0;
        g_cal_sum[i]  = 0;
    }
}

void hw_imu_cal_cancel(void)
{
    g_imu.calibrating   = 0U;
    g_imu.cal_still_cnt = 0U;
    g_cal_done          = 0U;
}

uint8_t hw_imu_cal_is_active(void)
{
    return g_imu.calibrating;
}

static void imu_check_cal_timeout(uint32_t now)
{
    if (g_imu.calibrating && (uint32_t)(now - g_cal_start_ms) >= IMU_CAL_TIMEOUT_MS) {
        g_imu.calibrating   = 0U;
        g_imu.cal_still_cnt = 0U;
        g_cal_ok            = 0;
        g_cal_done          = 1U;
    }
}

int hw_imu_cal_consume_result(int16_t out_off6[6], int *ok_out)
{
    imu_check_cal_timeout(br23_millis());
    if (!g_cal_done) {
        return 0;
    }
    g_cal_done = 0U;
    if (ok_out != 0) {
        *ok_out = g_cal_ok;
    }
    if (g_cal_ok && out_off6 != 0) {
        for (uint32_t i = 0U; i < 6U; i++) {
            out_off6[i] = g_cal_result[i];
        }
    }
    return 1;
}

static void imu_cal_feed_sample(const int16_t raw[6])
{
    uint32_t now = br23_millis();
    if ((uint32_t)(now - g_cal_start_ms) >= IMU_CAL_TIMEOUT_MS) {
        g_imu.calibrating   = 0U;
        g_imu.cal_still_cnt = 0U;
        g_cal_ok            = 0;
        g_cal_done          = 1U;
        return;
    }

    if (g_imu.cal_still_cnt == 0U) {
        for (uint32_t i = 0U; i < 6U; i++) {
            g_cal_base[i] = raw[i];
            g_cal_sum[i]  = raw[i];
        }
        g_imu.cal_still_cnt = 1U;
        return;
    }

    /* Check all 6 axes stay within +/-256 LSB of baseline (stock 0x1a6c6(256)) */
    for (uint32_t i = 0U; i < 6U; i++) {
        if (iabs32((int32_t)raw[i] - (int32_t)g_cal_base[i]) > IMU_CAL_STILL_WINDOW) {
            for (uint32_t k = 0U; k < 6U; k++) {
                g_cal_base[k] = raw[k];
                g_cal_sum[k]  = raw[k];
            }
            g_imu.cal_still_cnt = 1U;
            return;
        }
    }

    for (uint32_t i = 0U; i < 6U; i++) {
        g_cal_sum[i] += raw[i];
    }
    g_imu.cal_still_cnt++;

    if (g_imu.cal_still_cnt >= IMU_CAL_TARGET_SAMPLES) {
        int32_t n = (int32_t)g_imu.cal_still_cnt;
        int32_t avg_ax = g_cal_sum[0] / n;
        int32_t avg_ay = g_cal_sum[1] / n;
        int32_t avg_az = g_cal_sum[2] / n;
        int32_t avg_gx = g_cal_sum[3] / n;
        int32_t avg_gy = g_cal_sum[4] / n;
        int32_t avg_gz = g_cal_sum[5] / n;

        /* Require flat placement (|Z| >= 0.5g = 2048 LSB, |X| & |Y| <= 0.4g = 1638 LSB) */
        if (iabs32(avg_az) < 2048 || iabs32(avg_ax) > 1638 || iabs32(avg_ay) > 1638) {
            for (uint32_t k = 0U; k < 6U; k++) {
                g_cal_base[k] = raw[k];
                g_cal_sum[k]  = raw[k];
            }
            g_imu.cal_still_cnt = 1U;
            return;
        }

        int32_t target_z = (avg_az >= 0) ? 4096 : -4096;
        g_cal_result[0]  = clamp_s16(avg_ax);
        g_cal_result[1]  = clamp_s16(avg_ay);
        g_cal_result[2]  = clamp_s16(avg_az - target_z);
        g_cal_result[3]  = clamp_s16(avg_gx);
        g_cal_result[4]  = clamp_s16(avg_gy);
        g_cal_result[5]  = clamp_s16(avg_gz);

        hw_imu_set_offsets(g_cal_result);
        g_imu.calibrating   = 0U;
        g_imu.cal_still_cnt = 0U;
        g_cal_ok            = 1;
        g_cal_done          = 1U;
    }
}

#if defined(BOARD_PRO2HD)

#define SCL_MASK (1U << PIN_IMU_NFC_A_BIT) /* PB7 */
#define SDA_MASK (1U << PIN_IMU_NFC_B_BIT) /* PB9 */
#define NCS_MASK (1U << PIN_NFC_CS_BIT)    /* PB6 */

static __attribute__((noinline)) void i2c_delay(volatile uint32_t loops)
{
    while (loops--) {
        __asm__ volatile("nop");
    }
}

/* ~2.5 us quarter-bit at 48 MHz -> ~100 kHz I2C */
#define I2C_DLY_Q() i2c_delay(24U)
#define I2C_DLY_H() i2c_delay(48U)

static inline void scl_high(void)
{
    JL_PORTB->OUT |= SCL_MASK;
    JL_PORTB->DIR &= ~SCL_MASK;
}

static inline void scl_low(void)
{
    JL_PORTB->OUT &= ~SCL_MASK;
    JL_PORTB->DIR &= ~SCL_MASK;
}

static inline void sda_high(void)
{
    JL_PORTB->OUT |= SDA_MASK;
    JL_PORTB->DIR &= ~SDA_MASK;
}

static inline void sda_low(void)
{
    JL_PORTB->OUT &= ~SDA_MASK;
    JL_PORTB->DIR &= ~SDA_MASK;
}

static inline void sda_in(void)
{
    JL_PORTB->DIR |= SDA_MASK;
}

static inline int sda_read(void)
{
    return (int)((JL_PORTB->IN >> PIN_IMU_NFC_B_BIT) & 1U);
}

static int i2c_bus_acquire(void)
{
    if (!hw_shared_bus_acquire(HW_BUS_IMU)) {
        return 0;
    }
    /* Deselect NFC_CS (PB6=HIGH) and configure PB7/PB9 for SW I2C */
    JL_PORTB->DIE |= NCS_MASK | SCL_MASK | SDA_MASK;
    JL_PORTB->PD  &= ~(NCS_MASK | SCL_MASK | SDA_MASK);
    JL_PORTB->PU  |= SCL_MASK | SDA_MASK;
    JL_PORTB->OUT |= NCS_MASK | SCL_MASK | SDA_MASK;
    JL_PORTB->DIR &= ~(NCS_MASK | SCL_MASK | SDA_MASK);
    return 1;
}

static void i2c_bus_release(void)
{
    /* Keep PB6 (NFC_CS) HIGH and release PB7 to INPUT+PU for '+' button scan */
    JL_PORTB->OUT |= NCS_MASK;
    JL_PORTB->DIR &= ~NCS_MASK;
    JL_PORTB->DIR |= SCL_MASK;
    JL_PORTB->PD  &= ~SCL_MASK;
    JL_PORTB->PU  |= SCL_MASK;
    JL_PORTB->OUT &= ~SDA_MASK;
    JL_PORTB->DIR &= ~SDA_MASK;
    hw_shared_bus_release(HW_BUS_IMU);
}

static void i2c_start(void)
{
    sda_high();
    I2C_DLY_Q();
    scl_high();
    I2C_DLY_H();
    sda_low();
    I2C_DLY_Q();
    scl_low();
    I2C_DLY_Q();
}

static void i2c_stop(void)
{
    scl_low();
    sda_low();
    I2C_DLY_Q();
    scl_high();
    I2C_DLY_H();
    sda_high();
    I2C_DLY_Q();
}

/* Send 1 byte; returns 1 if ACK received, 0 on NACK */
static int i2c_write_byte(uint8_t data)
{
    scl_low();
    for (int i = 7; i >= 0; i--) {
        if ((data >> i) & 1U) {
            sda_high();
        } else {
            sda_low();
        }
        I2C_DLY_Q();
        scl_high();
        I2C_DLY_H();
        scl_low();
        I2C_DLY_Q();
    }

    sda_in();
    I2C_DLY_Q();
    scl_high();
    I2C_DLY_Q();
    int ack = (sda_read() == 0) ? 1 : 0;
    I2C_DLY_Q();
    scl_low();
    I2C_DLY_Q();
    sda_low();
    return ack;
}

static uint8_t i2c_read_byte(int send_ack)
{
    uint8_t val = 0U;
    sda_in();
    for (int i = 0; i < 8; i++) {
        scl_low();
        I2C_DLY_Q();
        scl_high();
        I2C_DLY_Q();
        val = (uint8_t)((val << 1) | (uint8_t)sda_read());
        I2C_DLY_Q();
    }
    scl_low();
    if (send_ack) {
        sda_low();
    } else {
        sda_high();
    }
    I2C_DLY_Q();
    scl_high();
    I2C_DLY_H();
    scl_low();
    I2C_DLY_Q();
    return val;
}

/* Repeated-START register read (used for WHO_AM_I / STATUS0) */
static int i2c_read_regs_locked(uint8_t addr8_w, uint8_t reg, uint8_t *buf, uint32_t len)
{
    i2c_start();
    if (!i2c_write_byte(addr8_w)) {
        i2c_stop();
        return 0;
    }
    if (!i2c_write_byte(reg)) {
        i2c_stop();
        return 0;
    }
    i2c_start();
    if (!i2c_write_byte((uint8_t)(addr8_w | 1U))) {
        i2c_stop();
        return 0;
    }
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((i + 1U < len) ? 1 : 0);
    }
    i2c_stop();
    return 1;
}

/* STOP+START 6-byte burst read for 3-axis accelerometer/gyro data */
static int i2c_read_burst_locked(uint8_t addr8_w, uint8_t reg, uint8_t *buf, uint32_t len)
{
    i2c_start();
    if (!i2c_write_byte(addr8_w)) {
        i2c_stop();
        return 0;
    }
    if (!i2c_write_byte(reg)) {
        i2c_stop();
        return 0;
    }
    i2c_stop();
    i2c_start();
    if (!i2c_write_byte((uint8_t)(addr8_w | 1U))) {
        i2c_stop();
        return 0;
    }
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((i + 1U < len) ? 1 : 0);
    }
    i2c_stop();
    return 1;
}

static int i2c_write_reg_locked(uint8_t addr8_w, uint8_t reg, uint8_t val)
{
    i2c_start();
    if (!i2c_write_byte(addr8_w)) {
        i2c_stop();
        return 0;
    }
    if (!i2c_write_byte(reg)) {
        i2c_stop();
        return 0;
    }
    int ok = i2c_write_byte(val);
    i2c_stop();
    return ok;
}

/* ---- 22-chip I2C IMU auto-probe descriptor table ---- */
typedef struct {
    uint8_t  chip_id;
    uint8_t  addr8_w;
    uint8_t  addr8_gyro_w; /* non-zero only for dual-die LSM330TR (0xD6) */
    uint8_t  who_reg;
    uint8_t  who_val;
    uint8_t  who2_addr8_w; /* optional secondary WHO_AM_I check (LSM330TR gyro / id=15 disambig) */
    uint8_t  who2_reg;
    uint8_t  who2_val;
    uint8_t  acc_reg;
    uint8_t  gyr_reg;
    uint8_t  init_pairs;
    const uint8_t *init_seq; /* pairs of {val, reg} */
    const char *name;
} imu_chip_desc_t;

static const uint8_t init_lsm330tr[] = {
    0x6F, 0x20, 0x98, 0x24, 0x10, 0x25, /* accel I2C 0x3A */
    0x4F, 0x20, 0xB0, 0x23              /* gyro  I2C 0xD6 */
};
static const uint8_t init_mpu_a[] = {
    0x80, 0x6B, 0x00, 0x6B, 0x00, 0x6C, 0x01, 0x6B,
    0x03, 0x6B, 0x01, 0x19, 0x06, 0x1A, 0x18, 0x1B,
    0x10, 0x1C, 0x05, 0x1D, 0x00, 0x6A, 0x03, 0x6B, 0x00, 0x6C
};
static const uint8_t init_mpu_b[] = {
    0x80, 0x6B, 0x00, 0x6B, 0x00, 0x6C, 0x01, 0x6B,
    0x03, 0x6B, 0x01, 0x19, 0x06, 0x1A, 0x0C, 0x1B,
    0x10, 0x1C, 0x05, 0x1D, 0x00, 0x6A, 0x03, 0x6B, 0x00, 0x6C
};
static const uint8_t init_icm426[] = {
    0x01, 0x11, 0x00, 0x11, 0x0F, 0x4E, 0x06, 0x4F,
    0x26, 0x50, 0x1A, 0x51, 0x11, 0x52, 0x15, 0x53
};
/* BMI160: ACC_CONF=0x29 (normal BWP, 200 Hz), GYR_CONF=0x29 (normal BWP, 200 Hz) */
static const uint8_t init_bmi160[] = {
    0x11, 0x7E, 0x15, 0x7E, 0x29, 0x40, 0x08, 0x41, 0x29, 0x42, 0x00, 0x43
};
/* QMI8658: CTRL1=0x40 (ADDR_AI=1, BE=0 LE), CTRL2=0x24 (+/-8g, 500Hz, aST=0), CTRL3=0x74 (+/-2048dps, 500Hz, gST=0) */
static const uint8_t init_qmi8658[] = {
    0x40, 0x02, 0x24, 0x03, 0x74, 0x04, 0x00, 0x06,
    0x01, 0x0B, 0x12, 0x0A, 0x00, 0x0A, 0xC3, 0x08
};
static const uint8_t init_lsm_69_alt[] = {
    0x67, 0x10, 0x57, 0x11, 0x14, 0x12, 0x2C, 0x13, 0x09, 0x1F
};
static const uint8_t init_lsm6ds3[] = {
    0x01, 0x12, 0x7C, 0x11, 0x7C, 0x10
};
static const uint8_t init_lsm6ds0[] = {
    0x99, 0x10, 0x38, 0x1E, 0xF8, 0x1F, 0x98, 0x20, 0x00, 0x21, 0x00, 0x24
};
static const uint8_t init_lsm6dsv[] = {
    0x44, 0x12, 0x07, 0x10, 0x07, 0x11, 0x04, 0x15,
    0x01, 0x16, 0x02, 0x17, 0x04, 0x18
};
static const uint8_t init_sc7i22[] = {
    0x50, 0x04, 0xA9, 0x40, 0x02, 0x41, 0xA9, 0x42, 0x00, 0x43, 0x06, 0x7D
};

static const imu_chip_desc_t g_imu_table[] = {
    /* id, addr, gyro, who, val, who2_a, w2_r, w2_v, acc, gyr, n, init, name */
    {  1, 0x3A, 0xD6, 0x0F, 0x40, 0xD6, 0x0F, 0xD4, 0x28, 0xA8,  5, init_lsm330tr,   "LSM330TR"   },
    { 14, 0xD6, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x35, 0x3B,  8, init_qmi8658,    "QMI8658"    },
    { 15, 0xD4, 0x00, 0x0F, 0x69, 0xD4, 0x90, 0x40, 0x28, 0x21,  5, init_lsm_69_alt, "LSM6DS-69B" },
    { 16, 0xD4, 0x00, 0x0F, 0x69, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DS3"    },
    { 17, 0xD4, 0x00, 0x0F, 0x6A, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DS3TRC" },
    { 18, 0xD4, 0x00, 0x0F, 0x6B, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DSR"    },
    { 16, 0xD6, 0x00, 0x0F, 0x69, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DS3@6B" },
    { 17, 0xD6, 0x00, 0x0F, 0x6A, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DS3C@6B"},
    { 18, 0xD6, 0x00, 0x0F, 0x6B, 0x00, 0x00, 0x00, 0x28, 0x22,  3, init_lsm6ds3,    "LSM6DSR@6B" },
    { 19, 0xD4, 0x00, 0x0F, 0x68, 0x00, 0x00, 0x00, 0x28, 0x18,  6, init_lsm6ds0,    "LSM6DS0"    },
    { 20, 0xD4, 0x00, 0x0F, 0x70, 0x00, 0x00, 0x00, 0x28, 0x22,  7, init_lsm6dsv,    "LSM6DSV"    },
    { 21, 0xD4, 0x00, 0x0F, 0x71, 0x00, 0x00, 0x00, 0x28, 0x22,  7, init_lsm6dsv,    "LSM6DSV16"  },
    {  2, 0xD0, 0x00, 0x75, 0x11, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_a,      "ICM20600"   },
    {  3, 0xD0, 0x00, 0x75, 0xAF, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_a,      "MPU-AF"     },
    {  4, 0xD0, 0x00, 0x75, 0xAE, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_a,      "MPU-AE"     },
    {  5, 0xD0, 0x00, 0x75, 0x90, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_a,      "MPU-90"     },
    {  6, 0xD0, 0x00, 0x75, 0xB7, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_a,      "MPU-B7"     },
    {  7, 0xD0, 0x00, 0x75, 0xCF, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_b,      "MPU-CF"     },
    {  8, 0xD0, 0x00, 0x75, 0x3F, 0x00, 0x00, 0x00, 0x3B, 0x43, 13, init_mpu_b,      "MPU-3F"     },
    {  9, 0xD0, 0x00, 0x75, 0xBC, 0x00, 0x00, 0x00, 0x1F, 0x25,  8, init_icm426,     "ICM426-BC"  },
    { 10, 0xD0, 0x00, 0x75, 0xBD, 0x00, 0x00, 0x00, 0x1F, 0x25,  8, init_icm426,     "ICM426-BD"  },
    { 11, 0xD0, 0x00, 0x75, 0x32, 0x00, 0x00, 0x00, 0x1F, 0x25,  8, init_icm426,     "ICM426-32"  },
    { 12, 0xD0, 0x00, 0x75, 0x20, 0x00, 0x00, 0x00, 0x1F, 0x25,  8, init_icm426,     "ICM426-20"  },
    { 13, 0xD0, 0x00, 0x00, 0xD3, 0x00, 0x00, 0x00, 0x12, 0x0C,  6, init_bmi160,     "BMI160"     },
    { 22, 0x30, 0x00, 0x01, 0x6A, 0x00, 0x00, 0x00, 0x0C, 0x12,  6, init_sc7i22,     "SC7I22"     },
};

#define IMU_TABLE_LEN (sizeof(g_imu_table) / sizeof(g_imu_table[0]))

static void i2c_bus_recover_locked(void)
{
    /* Clock up to 9 SCL pulses + STOP to release any slave holding SDA LOW after cold boot/SPI */
    sda_in();
    I2C_DLY_Q();
    for (uint32_t k = 0U; k < 9U; k++) {
        if (sda_read() != 0) {
            break;
        }
        scl_low();
        I2C_DLY_H();
        scl_high();
        I2C_DLY_H();
    }
    scl_low();
    sda_low();
    I2C_DLY_Q();
    scl_high();
    I2C_DLY_H();
    sda_high();
    I2C_DLY_H();
}

static void imu_neutralize_fault(gp_imu_sample_t *out_sample)
{
    g_imu.raw_gx = 0;
    g_imu.raw_gy = 0;
    g_imu.raw_gz = 0;
    if (g_imu.calibrating) {
        g_imu.cal_still_cnt = 0U;
    }
    if (out_sample != 0) {
        *out_sample = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, 0 };
    }
}

static void imu_schedule_reprobe(uint32_t now, int immediate)
{
    g_imu.detected        = 0U;
    g_imu_consec_err      = 0U;
    g_imu_drdy_miss       = 0U;
    g_imu_reinit_active   = 0U;
    hw_imu_health_on_reinit(&g_imu_health);
    g_imu_last_reprobe_ms = now;
    if (immediate) {
        g_imu_reprobe_now = 1U;
        g_imu.reinit_cnt++;
    } else {
        g_imu_reprobe_now = 0U;
        if (g_imu_backoff_shift < 3U) {
            g_imu_backoff_shift++;
        }
    }
}

static void imu_trigger_fault_reinit(uint32_t now)
{
    if (g_imu_backoff_shift == 0U) {
        imu_schedule_reprobe(now, 1);
        g_imu_backoff_shift = 1U;
    } else {
        g_imu.reinit_cnt++;
        imu_schedule_reprobe(now, 0);
    }
}

void hw_imu_request_reinit(void)
{
    if (g_imu.calibrating || g_imu_reinit_active) {
        return;
    }
    uint32_t now = br23_millis();
    if (g_imu_req_reinit_valid && (uint32_t)(now - g_imu_req_reinit_ms) < 500U) {
        return;
    }
    g_imu_req_reinit_valid = 1U;
    g_imu_req_reinit_ms    = now;
    g_imu_backoff_shift    = 0U;
    imu_schedule_reprobe(now, 1);
}

/* Non-blocking runtime IMU probe + register-pair stepper (0 ms blocking delay in main loop) */
static int imu_reprobe_step_nb(uint32_t now)
{
    if (!g_imu_reinit_active) {
        if (!g_imu_reprobe_now
            && (uint32_t)(now - g_imu_last_reprobe_ms) < hw_imu_reprobe_backoff_ms(g_imu_backoff_shift)) {
            return 0;
        }
        g_imu_reprobe_now     = 0U;
        g_imu_last_reprobe_ms = now;
        if (!i2c_bus_acquire()) {
            return 0;
        }
        i2c_bus_recover_locked();

        int found = -1;
        uint8_t found_who = 0U;
        for (uint32_t i = 0U; i < IMU_TABLE_LEN; i++) {
            const imu_chip_desc_t *d = &g_imu_table[i];
            uint8_t who = 0U;
            if (!i2c_read_regs_locked(d->addr8_w, d->who_reg, &who, 1U) || who != d->who_val) {
                continue;
            }
            if (d->who2_addr8_w != 0U) {
                uint8_t who2 = 0U;
                if (!i2c_read_regs_locked(d->who2_addr8_w, d->who2_reg, &who2, 1U)
                    || who2 != d->who2_val) {
                    continue;
                }
            }
            found     = (int)i;
            found_who = who;
            break;
        }
        i2c_bus_release();

        if (found < 0) {
            if (g_imu_backoff_shift < 3U) {
                g_imu_backoff_shift++;
            }
            return 0;
        }
        g_imu_reinit_active  = 1U;
        g_imu_reinit_idx     = (uint8_t)found;
        g_imu_reinit_who     = found_who;
        g_imu_reinit_pair    = 0U;
        g_imu_reinit_next_ms = now;
    }

    if ((int32_t)(now - g_imu_reinit_next_ms) < 0) {
        return 0;
    }

    const imu_chip_desc_t *d = &g_imu_table[g_imu_reinit_idx];
    if (g_imu_reinit_pair < d->init_pairs) {
        if (!i2c_bus_acquire()) {
            return 0;
        }
        uint8_t p           = g_imu_reinit_pair;
        uint8_t val         = d->init_seq[p * 2U];
        uint8_t reg         = d->init_seq[p * 2U + 1U];
        uint8_t target_addr = (d->addr8_gyro_w != 0U && p >= 3U) ? d->addr8_gyro_w : d->addr8_w;
        int wok             = i2c_write_reg_locked(target_addr, reg, val);
        if (!wok) {
            i2c_bus_recover_locked();
            wok = i2c_write_reg_locked(target_addr, reg, val);
        }
        i2c_bus_release();
        if (!wok) {
            g_imu.err_cnt++;
            imu_schedule_reprobe(now, 0);
            return 0;
        }
        g_imu_reinit_pair++;
        g_imu_reinit_next_ms = now + hw_imu_init_pair_settle_ms(p);
        return 0;
    }

    g_imu.detected        = 1U;
    g_imu.table_idx       = g_imu_reinit_idx;
    g_imu.chip_id         = d->chip_id;
    g_imu.i2c_addr_7bit   = (uint8_t)(d->addr8_w >> 1);
    g_imu.who_reg         = d->who_reg;
    g_imu.who_val         = g_imu_reinit_who;
    g_imu.name            = d->name;
    g_imu_consec_err      = 0U;
    g_imu_drdy_miss       = 0U;
    g_imu_reinit_active   = 0U;
    g_imu_reprobe_now     = 0U;
    g_imu_last_reprobe_ms = now;
    hw_imu_health_on_reinit(&g_imu_health);
    return 1;
}

int hw_imu_init(void)
{
    g_imu.detected         = 0U;
    g_imu.name             = "NONE";
    g_imu_consec_err       = 0U;
    g_imu_drdy_miss        = 0U;
    g_imu_reinit_active    = 0U;
    g_imu_backoff_shift    = 0U;
    g_imu_reprobe_now      = 0U;
    g_imu_req_reinit_valid = 0U;
    g_imu_last_reprobe_ms  = br23_millis();
    hw_imu_health_reset(&g_imu_health);

    if (!i2c_bus_acquire()) {
        return 0;
    }
    i2c_bus_recover_locked();

    for (uint32_t i = 0; i < IMU_TABLE_LEN; i++) {
        const imu_chip_desc_t *d = &g_imu_table[i];
        uint8_t who = 0U;
        if (!i2c_read_regs_locked(d->addr8_w, d->who_reg, &who, 1U)) {
            continue;
        }
        if (who != d->who_val) {
            continue;
        }
        if (d->who2_addr8_w != 0U) {
            uint8_t who2 = 0U;
            if (!i2c_read_regs_locked(d->who2_addr8_w, d->who2_reg, &who2, 1U)
                || who2 != d->who2_val) {
                continue;
            }
        }

        /* Found matching IMU chip: apply register init pairs {val, reg} with per-register
         * ACK verification and 1x bus-recovery retry so partial init never masks standby. */
        int init_ok  = 1;
        int bus_held = 1;
        for (uint32_t p = 0U; p < d->init_pairs; p++) {
            uint8_t val = d->init_seq[p * 2U];
            uint8_t reg = d->init_seq[p * 2U + 1U];
            uint8_t target_addr = d->addr8_w;
            if (d->addr8_gyro_w != 0U && p >= 3U) {
                target_addr = d->addr8_gyro_w;
            }
            if (!i2c_write_reg_locked(target_addr, reg, val)) {
                i2c_bus_recover_locked();
                if (!i2c_write_reg_locked(target_addr, reg, val)) {
                    init_ok = 0;
                    break;
                }
            }
            i2c_bus_release();
            bus_held = 0;
            br23_delay_ms(hw_imu_init_pair_settle_ms((uint8_t)p));
            if (p + 1U < d->init_pairs) {
                if (!i2c_bus_acquire()) {
                    init_ok = 0;
                    break;
                }
                bus_held = 1;
            }
        }
        if (bus_held) {
            i2c_bus_release();
        }
        if (!init_ok) {
            g_imu.err_cnt++;
            return 0;
        }

        g_imu.detected      = 1U;
        g_imu.table_idx     = (uint8_t)i;
        g_imu.chip_id       = d->chip_id;
        g_imu.i2c_addr_7bit = (uint8_t)(d->addr8_w >> 1);
        g_imu.who_reg       = d->who_reg;
        g_imu.who_val       = who;
        g_imu.name          = d->name;
        g_imu_consec_err    = 0U;
        g_imu_drdy_miss     = 0U;
        hw_imu_health_reset(&g_imu_health);
        return 1;
    }
    i2c_bus_release();
    return 0;
}

int hw_imu_read(gp_imu_sample_t *out_sample)
{
    uint32_t now = br23_millis();
    imu_check_cal_timeout(now);

    if (!g_imu.detected || g_imu.table_idx >= IMU_TABLE_LEN) {
        /* Strictly non-blocking re-probe/re-init (zero br23_delay_ms so button scan never stalls) */
        if (!imu_reprobe_step_nb(now)) {
            if (g_imu_health.frozen_latched) {
                imu_neutralize_fault(out_sample);
            }
            return 0;
        }
        if (!g_imu.detected || g_imu.table_idx >= IMU_TABLE_LEN) {
            if (g_imu_health.frozen_latched) {
                imu_neutralize_fault(out_sample);
            }
            return 0;
        }
    }

    const imu_chip_desc_t *d = &g_imu_table[g_imu.table_idx];
    uint8_t buf[12];
    uint8_t gyr_addr = (d->addr8_gyro_w != 0U) ? d->addr8_gyro_w : d->addr8_w;

    if (!i2c_bus_acquire()) {
        return 0;
    }
    /* QMI8658 (id=14): poll DRDY bit on STATUS0 (0x2D) before reading axes */
    if (d->chip_id == 14U) {
        uint8_t drdy = 0U;
        if (!i2c_read_regs_locked(d->addr8_w, 0x2DU, &drdy, 1U)) {
            i2c_bus_release();
            g_imu.err_cnt++;
            if (++g_imu_consec_err >= 20U) {
                imu_trigger_fault_reinit(now);
            }
            return 0;
        }
        if ((drdy & 0x01U) == 0U) {
            i2c_bus_release();
            if (++g_imu_drdy_miss >= HW_IMU_STALE_LIMIT) {
                imu_neutralize_fault(out_sample);
                imu_trigger_fault_reinit(now);
            }
            return 0;
        }
        g_imu_drdy_miss = 0U;
    }
    int ok1 = i2c_read_burst_locked(d->addr8_w, d->acc_reg, &buf[0], 6U);
    int ok2 = i2c_read_burst_locked(gyr_addr,   d->gyr_reg, &buf[6], 6U);
    i2c_bus_release();

    if (!ok1 || !ok2) {
        g_imu.err_cnt++;
        if (++g_imu_consec_err >= 20U) {
            /* Sustained I2C NACK -> trigger non-blocking bus recovery & re-init */
            imu_trigger_fault_reinit(now);
        }
        return 0;
    }
    g_imu_consec_err = 0U;

    /* Detect sensors that still ACK I2C reads after brownout/standby reset while outputting
     * all-0x00/all-0xFF or frozen registers, neutralize output/cal, and recover non-blockingly. */
    hw_imu_health_ev_t hev = hw_imu_health_feed(&g_imu_health, buf);
    if (hev == HW_IMU_HEALTH_DEAD_SAMPLE) {
        if (g_imu_health.frozen_latched) {
            imu_neutralize_fault(out_sample);
        } else if (g_imu.calibrating) {
            g_imu.cal_still_cnt = 0U;
        }
        return 0;
    }
    if (hev == HW_IMU_HEALTH_REINIT) {
        imu_neutralize_fault(out_sample);
        imu_trigger_fault_reinit(now);
        return 0;
    }
    if (g_imu_health.frozen_cnt == 1U) {
        g_imu_backoff_shift = 0U;
    }

    int16_t raw[6];
    hw_imu_decode_raw(d->chip_id, buf, raw);

    g_imu.raw_ax = raw[0];
    g_imu.raw_ay = raw[1];
    g_imu.raw_az = raw[2];
    g_imu.raw_gx = raw[3];
    g_imu.raw_gy = raw[4];
    g_imu.raw_gz = raw[5];
    g_imu.ok_cnt++;

    if (g_imu.calibrating) {
        imu_cal_feed_sample(raw);
    }

    if (out_sample != 0) {
        /* Apply full 6-axis zero-bias (including Z-axis bias vs +4096 = +1.000g!)
         * followed by Stock 0.22 per-chip gyro sensitivity normalization to 14.2857 LSB/dps. */
        out_sample->ax = clamp_s16((int32_t)raw[0] - (int32_t)g_imu.off[0]);
        out_sample->ay = clamp_s16((int32_t)raw[1] - (int32_t)g_imu.off[1]);
        out_sample->az = clamp_s16((int32_t)raw[2] - (int32_t)g_imu.off[2]);
        out_sample->gx = hw_imu_scale_gyro(d->chip_id, clamp_s16((int32_t)raw[3] - (int32_t)g_imu.off[3]));
        out_sample->gy = hw_imu_scale_gyro(d->chip_id, clamp_s16((int32_t)raw[4] - (int32_t)g_imu.off[4]));
        out_sample->gz = hw_imu_scale_gyro(d->chip_id, clamp_s16((int32_t)raw[5] - (int32_t)g_imu.off[5]));
    }
    return 1;
}

void hw_imu_get_info(hw_imu_info_t *out)
{
    if (out != 0) {
        *out = g_imu;
    }
}

uint32_t hw_imu_i2c_scan(uint8_t *found_addrs, uint32_t max_found)
{
    uint32_t count = 0U;
    if (!i2c_bus_acquire()) {
        return 0U;
    }
    for (uint8_t a = 0x08U; a <= 0x77U; a++) {
        i2c_start();
        int ack = i2c_write_byte((uint8_t)(a << 1));
        i2c_stop();
        if (ack) {
            if (found_addrs != 0 && count < max_found) {
                found_addrs[count] = a;
            }
            count++;
        }
    }
    i2c_bus_release();
    return count;
}

int hw_imu_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val_out)
{
    uint8_t v = 0U;
    if (!i2c_bus_acquire()) {
        return 0;
    }
    int ok = i2c_read_regs_locked((uint8_t)(addr7 << 1), reg, &v, 1U);
    i2c_bus_release();
    if (ok && val_out != 0) {
        *val_out = v;
    }
    return ok;
}

#else /* BOARD_DEVBOARD stub */

int hw_imu_init(void)
{
    (void)imu_cal_feed_sample;
    g_imu.detected = 0U;
    g_imu.name = "NONE";
    return 0;
}

void hw_imu_request_reinit(void)
{
}

int hw_imu_read(gp_imu_sample_t *out_sample)
{
    (void)out_sample;
    if (g_imu.calibrating) {
        /* On devboard without I2C IMU, complete immediately with clean zero bias */
        for (uint32_t i = 0U; i < 6U; i++) {
            g_cal_result[i] = 0;
        }
        hw_imu_set_offsets(g_cal_result);
        g_imu.calibrating = 0U;
        g_cal_ok          = 1;
        g_cal_done        = 1U;
    }
    return 0;
}

void hw_imu_get_info(hw_imu_info_t *out)
{
    if (out != 0) {
        *out = g_imu;
    }
}

uint32_t hw_imu_i2c_scan(uint8_t *found_addrs, uint32_t max_found)
{
    (void)found_addrs;
    (void)max_found;
    return 0U;
}

int hw_imu_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val_out)
{
    (void)addr7;
    (void)reg;
    (void)val_out;
    return 0;
}

#endif
