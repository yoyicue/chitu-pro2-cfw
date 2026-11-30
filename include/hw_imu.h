/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) 6-Axis IMU Driver & True Z-Axis Static Calibration Engine
 * over bit-bang I2C (PB7=SCL, PB9=SDA).
 *
 * Supports auto-probing all 22+ I2C IMU variants from Pro2-HD hardware batches
 * (LSM330TR, QMI8658, LSM6DS*, ICM-20600/426xx, BMI160, SC7I22) while keeping
 * PB6 (NFC_CS) HIGH and releasing PB7 back to input pull-up for the '+' button.
 */
#ifndef __HW_IMU_H__
#define __HW_IMU_H__

#include <stdint.h>
#include "gp_state.h"

typedef struct {
    uint8_t  detected;
    uint8_t  table_idx;
    uint8_t  chip_id;       /* 1..22 matching Pro2-HD probe table */
    uint8_t  i2c_addr_7bit;
    uint8_t  who_reg;
    uint8_t  who_val;
    uint8_t  calibrating;   /* 1 = static 6-axis calibration in progress */
    uint8_t  cal_source;    /* 0 = none, 1 = Stock VM37, 2 = CFW user calibration */
    const char *name;
    int16_t  raw_ax, raw_ay, raw_az;
    int16_t  raw_gx, raw_gy, raw_gz;
    int16_t  off[6];        /* ax, ay, az(bias vs +/-4096), gx, gy, gz */
    uint16_t cal_still_cnt; /* Consecutive samples inside +/-256 LSB window */
    uint32_t ok_cnt;
    uint32_t err_cnt;
} hw_imu_info_t;

/* Auto-probe IMU on PB7/PB9 and initialize ODR/full-scale registers. Returns 1 if found. */
int  hw_imu_init(void);

/* Set 6-axis zero-bias offsets directly (where off[2] = avg_az - (+/-4096)) */
void hw_imu_set_offsets(const int16_t off6[6]);

/* Set offsets from Stock VM ID 37 (auto-converts raw Z rest gravity ~+3692 into Z bias vs +4096) */
void hw_imu_set_vm37_offsets(const int16_t vm37_off[6]);

/* Apply per-chip PCB orientation axis normalization (chip_id 1/13/19/21) in-place */
void hw_imu_normalize_axes(uint8_t chip_id, int16_t raw[6]);

/* Query per-chip 16-bit register byte order (1 = little-endian, 0 = big-endian) */
uint8_t hw_imu_chip_is_le(uint8_t chip_id);

/* Decode 12-byte raw accel+gyro burst and apply per-chip axis normalization */
void hw_imu_decode_raw(uint8_t chip_id, const uint8_t buf12[12], int16_t raw_out[6]);

/* Scale zero-biased gyro LSB to Switch Pro standard 14.2857 LSB/dps */
int16_t hw_imu_scale_gyro(uint8_t chip_id, int16_t val);

/* Poll one 6-axis sample into out_sample (and updates internal hw_imu_info_t). Returns 1 on OK. */
int  hw_imu_read(gp_imu_sample_t *out_sample);

/* Consecutive failed/non-DRDY 5 ms polls (~100 ms) before zeroing stale gyro velocity */
#define HW_IMU_STALE_LIMIT 20U

static inline void hw_imu_apply_stale_guard(uint8_t *stale_cnt, int read_ok, gp_imu_sample_t *smp)
{
    if (read_ok) {
        *stale_cnt = 0U;
        return;
    }
    if (*stale_cnt < HW_IMU_STALE_LIMIT) {
        (*stale_cnt)++;
    }
    if (*stale_cnt >= HW_IMU_STALE_LIMIT && smp != 0) {
        *smp = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, 0 };
    }
}

/* Non-blocking runtime IMU re-probe backoff (250/500/1000/2000 ms) & per-register settle (20/5 ms) */
static inline uint32_t hw_imu_reprobe_backoff_ms(uint8_t backoff_shift)
{
    uint8_t sh = (backoff_shift > 3U) ? 3U : backoff_shift;
    return 250U << sh;
}

static inline uint32_t hw_imu_init_pair_settle_ms(uint8_t pair_idx)
{
    return (pair_idx == 0U) ? 20U : 5U;
}

/* Non-blocking 6-axis static self-calibration (+/-256 LSB stillness window for ~2.0 s):
 *   - hw_imu_cal_start() begins sampling;
 *   - hw_imu_cal_consume_result() returns 1 when finished (*ok_out=1 on success, 0 on timeout). */
void    hw_imu_cal_start(uint32_t now_ms);
void    hw_imu_cal_cancel(void);
uint8_t hw_imu_cal_is_active(void);
int     hw_imu_cal_consume_result(int16_t out_off6[6], int *ok_out);

/* Copy current IMU metadata and latest raw sample */
void hw_imu_get_info(hw_imu_info_t *out);

/* Scan 7-bit I2C addresses 0x08..0x77 into found_addrs[max_found]. Returns count found. */
uint32_t hw_imu_i2c_scan(uint8_t *found_addrs, uint32_t max_found);

/* Low-level single register read for debug shell (returns 1 on ACK) */
int  hw_imu_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val_out);

#endif /* __HW_IMU_H__ */
