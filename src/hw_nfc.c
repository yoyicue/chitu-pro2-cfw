/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) MFRC522 NFC (ISO14443A / NTAG215 Amiibo) Driver
 * & Shared PB7/PB9 IMU-I2C / NFC-SPI Bus Arbitrator (M3.3).
 */
#include <stdint.h>
#include <stddef.h>
#include "asm/br23.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "hw_nfc.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

/* MFRC522 Register Map */
#define PCD_REG_COMMAND       0x01U
#define PCD_REG_COM_IEN       0x02U
#define PCD_REG_COM_IRQ       0x04U
#define PCD_REG_DIV_IRQ       0x05U
#define PCD_REG_ERROR         0x06U
#define PCD_REG_STATUS2       0x08U
#define PCD_REG_FIFO_DATA     0x09U
#define PCD_REG_FIFO_LEVEL    0x0AU
#define PCD_REG_CONTROL       0x0CU
#define PCD_REG_BIT_FRAMING   0x0DU
#define PCD_REG_COLL          0x0EU
#define PCD_REG_MODE          0x11U
#define PCD_REG_TX_MODE       0x12U
#define PCD_REG_RX_MODE       0x13U
#define PCD_REG_TX_CONTROL    0x14U
#define PCD_REG_TX_ASK        0x15U
#define PCD_REG_CRC_RES_H     0x21U
#define PCD_REG_CRC_RES_L     0x22U
#define PCD_REG_MOD_WIDTH     0x24U
#define PCD_REG_RF_CFG        0x26U
#define PCD_REG_T_MODE        0x2AU
#define PCD_REG_T_PRESCALER   0x2BU
#define PCD_REG_T_RELOAD_H    0x2CU
#define PCD_REG_T_RELOAD_L    0x2DU
#define PCD_REG_VERSION       0x37U

/* MFRC522 Commands */
#define PCD_CMD_IDLE          0x00U
#define PCD_CMD_CALC_CRC      0x03U
#define PCD_CMD_TRANSMIT      0x04U
#define PCD_CMD_TRANSCEIVE    0x0CU
#define PCD_CMD_SOFT_RESET    0x0FU

#if defined(BOARD_PRO2HD)
/* 31-pair MFRC522/SI522A RF, analog impedance, RxThreshold & Timer table
 * tuned for the Pro2-HD onboard 13.56 MHz antenna coil. */
static const uint8_t g_rc522_init_pairs[][2] = {
    { 0x01U, 0x00U }, /* CommandReg: IDLE (wake oscillator) */
    { 0x02U, 0x00U }, /* ComIEnReg */
    { 0x03U, 0x00U }, /* DivIEnReg */
    { 0x04U, 0x00U }, /* ComIrqReg */
    { 0x05U, 0x00U }, /* DivIrqReg */
    { 0x08U, 0x00U }, /* Status2Reg: clear MFCrypto1On */
    { 0x0AU, 0x80U }, /* FIFOLevelReg: flush FIFO */
    { 0x0BU, 0x00U }, /* WaterLevelReg */
    { 0x0CU, 0x10U }, /* ControlReg */
    { 0x0DU, 0x00U }, /* BitFramingReg */
    { 0x0EU, 0x00U }, /* CollReg: clear ValuesAfterColl */
    { 0x11U, 0x01U }, /* ModeReg: ISO14443A CRC preset 0x6363 */
    { 0x12U, 0x00U }, /* TxModeReg: 106 kbps */
    { 0x13U, 0x00U }, /* RxModeReg: 106 kbps */
    { 0x14U, 0x83U }, /* TxControlReg: TX1RFEn | TX2RFEn ON */
    { 0x15U, 0x40U }, /* TxASKReg: 100% ASK modulation */
    { 0x16U, 0x10U }, /* TxSelReg */
    { 0x17U, 0x83U }, /* RxSelReg: RxWait=3 */
    { 0x18U, 0xAAU }, /* RxThresholdReg: Pro2-HD coil demod threshold */
    { 0x19U, 0x4DU }, /* DemodReg */
    { 0x1EU, 0x00U }, /* MfRxReg */
    { 0x1FU, 0xEBU }, /* SI522A analog RF tuning */
    { 0x24U, 0x26U }, /* ModWidthReg */
    { 0x26U, 0x5FU }, /* RFCfgReg: 38 dB RxGain */
    { 0x27U, 0xFFU }, /* GsNReg: max TX driver conductance */
    { 0x28U, 0x0FU }, /* CWGsPReg: Pro2-HD CW driver match */
    { 0x29U, 0x0FU }, /* ModGsPReg: Pro2-HD ASK modulation match */
    { 0x2AU, 0x9DU }, /* TModeReg: TAuto=1, TPrescaler_Hi=0x0D */
    { 0x2BU, 0x3EU }, /* TPrescalerReg: f_timer = 2000 Hz (0.5 ms/tick) */
    { 0x2CU, 0x00U }, /* TReloadRegH */
    { 0x2DU, 0x1EU }, /* TReloadRegL: 30 ticks = 15 ms timeout */
};
#endif

static volatile uint8_t g_bus_owner = (uint8_t)HW_BUS_IDLE;
static hw_nfc_info_t    g_nfc;
#if defined(BOARD_PRO2HD)
static uint8_t          g_probe_phase;
static uint32_t         g_last_probe_ms;
#endif

/* Virtual NTAG215 Amiibo tag buffer for bench/unit verification */
static uint8_t          g_sim_uid[HW_NFC_UID_LEN];
static uint8_t          g_sim_sig[HW_NFC_SIG_LEN];
static uint8_t          g_sim_pages[HW_NFC_NTAG215_BYTES];

int hw_shared_bus_acquire(hw_bus_owner_t requester)
{
    int ok = 0;
    local_irq_disable();
    if (g_bus_owner == (uint8_t)HW_BUS_IDLE || g_bus_owner == (uint8_t)requester) {
        g_bus_owner = (uint8_t)requester;
        ok = 1;
    }
    local_irq_enable();
    return ok;
}

void hw_shared_bus_release(hw_bus_owner_t requester)
{
    local_irq_disable();
    if (g_bus_owner == (uint8_t)requester) {
        g_bus_owner = (uint8_t)HW_BUS_IDLE;
    }
    local_irq_enable();
}

hw_bus_owner_t hw_shared_bus_owner(void)
{
    return (hw_bus_owner_t)g_bus_owner;
}

static void derive_amiibo_pwd(const uint8_t uid[HW_NFC_UID_LEN], uint8_t pwd[4])
{
    pwd[0] = (uint8_t)(0xAAU ^ uid[1] ^ uid[3]);
    pwd[1] = (uint8_t)(0x55U ^ uid[2] ^ uid[4]);
    pwd[2] = (uint8_t)(0xAAU ^ uid[3] ^ uid[5]);
    pwd[3] = (uint8_t)(0x55U ^ uid[4] ^ uid[6]);
}

void hw_nfc_set_virtual_tag(int enable, const uint8_t *uid7_opt, const uint8_t *data540_opt)
{
    if (!enable) {
        g_nfc.sim_enabled = 0U;
        g_nfc.tag_present = 0U;
        return;
    }

    static const uint8_t def_uid[7] = { 0x04U, 0x4BU, 0x62U, 0x9AU, 0x31U, 0x58U, 0x80U };
    const uint8_t *u = (uid7_opt != NULL) ? uid7_opt : def_uid;
    memcpy(g_sim_uid, u, HW_NFC_UID_LEN);
    memset(g_sim_sig, 0xA5, HW_NFC_SIG_LEN);

    if (data540_opt != NULL) {
        memcpy(g_sim_pages, data540_opt, HW_NFC_NTAG215_BYTES);
    } else {
        memset(g_sim_pages, 0, HW_NFC_NTAG215_BYTES);
        /* Valid NTAG215 UID/BCC header + Capability Container (E1 10 3E 00) */
        uint8_t bcc0 = (uint8_t)(0x88U ^ u[0] ^ u[1] ^ u[2]);
        uint8_t bcc1 = (uint8_t)(u[3] ^ u[4] ^ u[5] ^ u[6]);
        g_sim_pages[0]  = u[0];  g_sim_pages[1]  = u[1];
        g_sim_pages[2]  = u[2];  g_sim_pages[3]  = bcc0;
        g_sim_pages[4]  = u[3];  g_sim_pages[5]  = u[4];
        g_sim_pages[6]  = u[5];  g_sim_pages[7]  = u[6];
        g_sim_pages[8]  = bcc1;  g_sim_pages[9]  = 0x48U;
        g_sim_pages[10] = 0x00U; g_sim_pages[11] = 0x00U;
        g_sim_pages[12] = 0xE1U; g_sim_pages[13] = 0x10U;
        g_sim_pages[14] = 0x3EU; g_sim_pages[15] = 0x00U;
        /* Amiibo model marker at page 21..22 (bytes 84..91) + derived PWD at page 133 */
        g_sim_pages[84] = 0x01U; g_sim_pages[85] = 0x00U;
        g_sim_pages[86] = 0x00U; g_sim_pages[87] = 0x00U;
        g_sim_pages[88] = 0x00U; g_sim_pages[89] = 0x02U;
        g_sim_pages[90] = 0x00U; g_sim_pages[91] = 0x02U;
        derive_amiibo_pwd(u, &g_sim_pages[532]);
    }

    memcpy(g_nfc.last_uid, g_sim_uid, HW_NFC_UID_LEN);
    g_nfc.sim_enabled = 1U;
    g_nfc.tag_present = 1U;
}

#if defined(BOARD_PRO2HD)

#define SCK_MASK  (1U << PIN_NFC_SCK_BIT)    /* PA2 */
#define NCS_MASK  (1U << PIN_NFC_CS_BIT)     /* PB6 */
#define MOSI_MASK (1U << PIN_IMU_NFC_B_BIT)  /* PB9 */
#define MISO_MASK (1U << PIN_IMU_NFC_A_BIT)  /* PB7 */

static __attribute__((noinline)) void spi_short_delay(volatile uint32_t loops)
{
    while (loops--) {
        __asm__ volatile("nop");
    }
}

#define SPI_DLY() spi_short_delay(8U)

static int nfc_bus_begin(void)
{
    if (!hw_shared_bus_acquire(HW_BUS_NFC)) {
        return 0;
    }
    /* Configure PA2(SCK)=OUT LOW, PB6(CS)=OUT HIGH, PB9(MOSI)=OUT LOW, PB7(MISO)=IN+PU */
    JL_PORTA->DIE |=  SCK_MASK;
    JL_PORTA->PD  &= ~SCK_MASK;
    JL_PORTA->PU  &= ~SCK_MASK;
    JL_PORTA->OUT &= ~SCK_MASK;
    JL_PORTA->DIR &= ~SCK_MASK;

    JL_PORTB->DIE |=  (NCS_MASK | MOSI_MASK | MISO_MASK);
    JL_PORTB->PD  &= ~(NCS_MASK | MOSI_MASK | MISO_MASK);
    JL_PORTB->PU  &= ~(NCS_MASK | MOSI_MASK);
    JL_PORTB->PU  |=  MISO_MASK;
    JL_PORTB->OUT |=  NCS_MASK;
    JL_PORTB->OUT &= ~MOSI_MASK;
    JL_PORTB->DIR &= ~(NCS_MASK | MOSI_MASK);
    JL_PORTB->DIR |=  MISO_MASK;
    SPI_DLY();
    return 1;
}

static void nfc_bus_end(void)
{
    /* Deselect NFC_CS (PB6=HIGH) and restore PA2(Capture) & PB7(Plus/SCL) to INPUT+PU */
    JL_PORTB->OUT |=  NCS_MASK;
    JL_PORTB->DIR &= ~NCS_MASK;

    JL_PORTA->DIR |=  SCK_MASK;
    JL_PORTA->PD  &= ~SCK_MASK;
    JL_PORTA->PU  |=  SCK_MASK;

    JL_PORTB->DIR |=  MISO_MASK;
    JL_PORTB->PD  &= ~MISO_MASK;
    JL_PORTB->PU  |=  MISO_MASK;

    JL_PORTB->OUT &= ~MOSI_MASK;
    JL_PORTB->DIR &= ~MOSI_MASK;

    hw_shared_bus_release(HW_BUS_NFC);
}

static uint8_t spi_xfer_byte(uint8_t tx)
{
    uint8_t rx = 0U;
    for (int i = 7; i >= 0; i--) {
        if ((tx >> i) & 1U) {
            JL_PORTB->OUT |= MOSI_MASK;
        } else {
            JL_PORTB->OUT &= ~MOSI_MASK;
        }
        SPI_DLY();
        JL_PORTA->OUT |= SCK_MASK;
        SPI_DLY();
        rx = (uint8_t)((rx << 1) | ((JL_PORTB->IN >> PIN_IMU_NFC_A_BIT) & 1U));
        JL_PORTA->OUT &= ~SCK_MASK;
    }
    return rx;
}

static void pcd_wr(uint8_t reg, uint8_t val)
{
    JL_PORTB->OUT &= ~NCS_MASK;
    SPI_DLY();
    (void)spi_xfer_byte((uint8_t)((reg << 1) & 0x7EU));
    (void)spi_xfer_byte(val);
    SPI_DLY();
    JL_PORTB->OUT |= NCS_MASK;
    SPI_DLY();
}

static uint8_t pcd_rd(uint8_t reg)
{
    JL_PORTB->OUT &= ~NCS_MASK;
    SPI_DLY();
    (void)spi_xfer_byte((uint8_t)(((reg << 1) & 0x7EU) | 0x80U));
    uint8_t v = spi_xfer_byte(0x00U);
    SPI_DLY();
    JL_PORTB->OUT |= NCS_MASK;
    SPI_DLY();
    return v;
}

static void pcd_set_mask(uint8_t reg, uint8_t mask)
{
    pcd_wr(reg, (uint8_t)(pcd_rd(reg) | mask));
}

static void pcd_clr_mask(uint8_t reg, uint8_t mask)
{
    pcd_wr(reg, (uint8_t)(pcd_rd(reg) & (uint8_t)(~mask)));
}

static int pcd_transceive_locked(const uint8_t *tx, uint8_t tx_len, uint8_t tx_last_bits,
                                 uint8_t tx_crc, uint8_t rx_crc,
                                 uint8_t *rx, uint8_t rx_cap, uint8_t *rx_len_out,
                                 uint8_t expect_rx_bytes)
{
    pcd_wr(PCD_REG_TX_MODE, tx_crc ? 0x80U : 0x00U);
    pcd_wr(PCD_REG_RX_MODE, rx_crc ? 0x80U : 0x00U);
    pcd_wr(PCD_REG_COMMAND, PCD_CMD_IDLE);
    pcd_wr(PCD_REG_COM_IEN, 0xFFU);
    pcd_wr(PCD_REG_COM_IRQ, 0x7FU);
    pcd_set_mask(PCD_REG_FIFO_LEVEL, 0x80U);
    pcd_wr(PCD_REG_BIT_FRAMING, (uint8_t)(tx_last_bits & 0x07U));

    for (uint8_t i = 0U; i < tx_len; i++) {
        pcd_wr(PCD_REG_FIFO_DATA, tx[i]);
    }

    pcd_wr(PCD_REG_COMMAND, PCD_CMD_TRANSCEIVE);
    pcd_set_mask(PCD_REG_BIT_FRAMING, 0x80U);

    /* Keep SPI pins completely silent for the entire expected 106 kbps TX+RX airtime
     * (~85 us/byte + ~1.1 ms TX/turnaround) so digital SPI toggling never couples into
     * the 13.56 MHz analog LNA during load-modulated tag reception. */
    uint32_t quiet_us = 1100U + (uint32_t)tx_len * 90U + (uint32_t)expect_rx_bytes * 95U;
    if (quiet_us > 8000U) {
        quiet_us = 8000U;
    }
    br23_delay_us(quiet_us);

    uint8_t irq = 0U;
    uint32_t t0 = br23_millis();
    for (;;) {
        irq = pcd_rd(PCD_REG_COM_IRQ);
        if (irq & 0x31U) { /* RxIRq (0x20) | IdleIRq (0x10) | TimerIRq (0x01) */
            break;
        }
        if ((uint32_t)(br23_millis() - t0) >= 30U) {
            break;
        }
        br23_delay_us(1000U);
    }
    pcd_clr_mask(PCD_REG_BIT_FRAMING, 0x80U);

    uint8_t err = pcd_rd(PCD_REG_ERROR);
    uint8_t n   = pcd_rd(PCD_REG_FIFO_LEVEL);
    g_nfc.last_irq  = irq;
    g_nfc.last_err  = err;
    g_nfc.last_fifo = n;

    int ok = 1;
    if ((irq & 0x01U) || (irq & 0x30U) == 0U) {
        ok = 0;
    } else if (err & 0x1BU) {
        /* Reject BufferOvfl | CollErr | ParityErr | ProtocolErr */
        ok = 0;
    } else {
        if (rx_len_out != NULL) {
            *rx_len_out = n;
        }
        for (uint8_t i = 0U; i < n; i++) {
            uint8_t b = pcd_rd(PCD_REG_FIFO_DATA);
            if (rx != NULL && i < rx_cap) {
                rx[i] = b;
            }
        }
    }

    /* Post-transceive teardown:
     * disable ComIEn, clear ComIrq, assert TStopNow (0x0C|=0x80), clear StartSend. */
    pcd_wr(PCD_REG_COM_IEN, 0x00U);
    pcd_wr(PCD_REG_COM_IRQ, 0x00U);
    pcd_set_mask(PCD_REG_CONTROL, 0x80U);
    pcd_clr_mask(PCD_REG_BIT_FRAMING, 0x80U);
    return ok;
}

static void pcd_write_init_table_locked(void)
{
    for (uint32_t i = 0U; i < (sizeof(g_rc522_init_pairs) / sizeof(g_rc522_init_pairs[0])); i++) {
        pcd_wr(g_rc522_init_pairs[i][0], g_rc522_init_pairs[i][1]);
    }
}

/* Drop 13.56 MHz carrier briefly to force a clean tag POR, then re-apply RF tuning table */
static void pcd_rf_cycle_locked(uint32_t off_ms, uint32_t charge_ms)
{
    pcd_clr_mask(PCD_REG_TX_CONTROL, 0x03U);
    br23_delay_ms(off_ms);
    pcd_set_mask(PCD_REG_TX_CONTROL, 0x03U);
    br23_delay_ms(8U);
    pcd_write_init_table_locked();
    g_nfc.last_cmd_rb = pcd_rd(PCD_REG_COMMAND);
    g_nfc.last_txc_rb = pcd_rd(PCD_REG_TX_CONTROL);
    if (charge_ms > 0U) {
        br23_delay_ms(charge_ms);
    }
}

static int pcd_ensure_rf_on_locked(int *just_woke_out)
{
    if (just_woke_out != NULL) {
        *just_woke_out = 0;
    }
    if (!g_nfc.detected) {
        return 0;
    }
    if (!g_nfc.rf_active) {
        /* Wake-from-PowerDown sequence:
         * clear CommandReg.PowerDown (bit 4) FIRST (never SOFT_RESET while sleeping),
         * wait for 27.12 MHz crystal oscillator & internal regulator to stabilize,
         * then apply 31 RF pairs -> TX OFF -> TX ON -> 31 RF pairs -> carrier charge. */
        pcd_clr_mask(PCD_REG_COMMAND, 0x10U);
        for (uint32_t w = 0U; w < 40U; w++) {
            uint8_t cmd = pcd_rd(PCD_REG_COMMAND);
            g_nfc.last_cmd_rb = cmd;
            if ((cmd & 0x10U) == 0U) {
                break;
            }
            br23_delay_ms(1U);
        }
        br23_delay_ms(25U);
        pcd_write_init_table_locked();
        pcd_rf_cycle_locked(8U, 45U);
        g_nfc.rf_active = 1U;
        if (just_woke_out != NULL) {
            *just_woke_out = 1;
        }
    }
    return 1;
}

/* Single attempt to select 7-byte Cascade Level 2 ISO14443A tag (WUPA -> CL1 -> CL2) */
static int pcd_select_tag7_once_locked(uint8_t uid7[HW_NFC_UID_LEN])
{
    pcd_clr_mask(PCD_REG_STATUS2, 0x08U);
    pcd_clr_mask(PCD_REG_COLL, 0x80U); /* Clear ValuesAfterColl */

    g_nfc.last_stage   = 1U;
    g_nfc.last_atqa[0] = 0U;
    g_nfc.last_atqa[1] = 0U;

    uint8_t wupa = 0x52U;
    uint8_t atqa[4];
    uint8_t rlen = 0U;
    if (!pcd_transceive_locked(&wupa, 1U, 7U, 0U, 0U, atqa, sizeof(atqa), &rlen, 2U) || rlen < 2U) {
        return 0;
    }
    g_nfc.last_atqa[0] = atqa[0];
    g_nfc.last_atqa[1] = atqa[1];

    /* Cascade Level 1 Anticollision (93 20) + Select (93 70 + 5B + HW CRC_A) */
    g_nfc.last_stage = 2U;
    uint8_t cl1_anti[2] = { 0x93U, 0x20U };
    uint8_t cl1_rsp[8];
    if (!pcd_transceive_locked(cl1_anti, 2U, 0U, 0U, 0U, cl1_rsp, sizeof(cl1_rsp), &rlen, 5U) || rlen < 5U) {
        return 0;
    }
    if ((cl1_rsp[0] ^ cl1_rsp[1] ^ cl1_rsp[2] ^ cl1_rsp[3]) != cl1_rsp[4]) {
        return 0;
    }

    g_nfc.last_stage = 3U;
    uint8_t cl1_sel[7];
    cl1_sel[0] = 0x93U;
    cl1_sel[1] = 0x70U;
    memcpy(&cl1_sel[2], cl1_rsp, 5U);
    uint8_t sak1[4];
    if (!pcd_transceive_locked(cl1_sel, 7U, 0U, 1U, 1U, sak1, sizeof(sak1), &rlen, 3U) || rlen < 1U) {
        return 0;
    }

    if (cl1_rsp[0] != 0x88U) {
        /* 4-byte single-size UID fallback (zero-pad to 7B) */
        memset(uid7, 0, HW_NFC_UID_LEN);
        memcpy(uid7, cl1_rsp, 4U);
        g_nfc.last_stage = 6U;
        return 1;
    }

    /* Cascade Level 2 Anticollision (95 20) + Select (95 70 + 5B + HW CRC_A) */
    g_nfc.last_stage = 4U;
    uint8_t cl2_anti[2] = { 0x95U, 0x20U };
    uint8_t cl2_rsp[8];
    if (!pcd_transceive_locked(cl2_anti, 2U, 0U, 0U, 0U, cl2_rsp, sizeof(cl2_rsp), &rlen, 5U) || rlen < 5U) {
        return 0;
    }
    if ((cl2_rsp[0] ^ cl2_rsp[1] ^ cl2_rsp[2] ^ cl2_rsp[3]) != cl2_rsp[4]) {
        return 0;
    }

    g_nfc.last_stage = 5U;
    uint8_t cl2_sel[7];
    cl2_sel[0] = 0x95U;
    cl2_sel[1] = 0x70U;
    memcpy(&cl2_sel[2], cl2_rsp, 5U);
    uint8_t sak2[4];
    if (!pcd_transceive_locked(cl2_sel, 7U, 0U, 1U, 1U, sak2, sizeof(sak2), &rlen, 3U) || rlen < 1U) {
        return 0;
    }

    uid7[0] = cl1_rsp[1];
    uid7[1] = cl1_rsp[2];
    uid7[2] = cl1_rsp[3];
    uid7[3] = cl2_rsp[0];
    uid7[4] = cl2_rsp[1];
    uid7[5] = cl2_rsp[2];
    uid7[6] = cl2_rsp[3];
    g_nfc.last_stage = 6U;
    return 1;
}

/* Fast 1 ms ISO14443A HLTA (0x50 0x00 + HW CRC_A): TRANSMIT-only since PICCs never reply to HLTA */
static void pcd_hlta_locked(void)
{
    pcd_wr(PCD_REG_TX_MODE, 0x80U);
    pcd_wr(PCD_REG_RX_MODE, 0x00U);
    pcd_wr(PCD_REG_COMMAND, PCD_CMD_IDLE);
    pcd_wr(PCD_REG_COM_IRQ, 0x7FU);
    pcd_set_mask(PCD_REG_FIFO_LEVEL, 0x80U);
    pcd_wr(PCD_REG_BIT_FRAMING, 0x00U);
    pcd_wr(PCD_REG_FIFO_DATA, 0x50U);
    pcd_wr(PCD_REG_FIFO_DATA, 0x00U);
    pcd_wr(PCD_REG_COMMAND, PCD_CMD_TRANSMIT);
    br23_delay_us(1200U);
    pcd_wr(PCD_REG_COMMAND, PCD_CMD_IDLE);
    pcd_wr(PCD_REG_COM_IRQ, 0x00U);
    pcd_set_mask(PCD_REG_CONTROL, 0x80U);
}

/* Select 7-byte ISO14443A tag with fast HLTA retry + RF power-cycle POR fallback.
 * allow_rf_cycle=0 keeps Switch 0x31 periodic no-tag polling fast (~16 ms) without stalling BT Sniff. */
static int pcd_select_tag7_locked(uint8_t uid7[HW_NFC_UID_LEN], int allow_rf_cycle)
{
    if (pcd_select_tag7_once_locked(uid7)) {
        return 1;
    }
    if (!allow_rf_cycle && g_nfc.last_stage <= 1U) {
        return 0;
    }
    /* Retry 1: fast 1 ms HLTA to cleanly reset an already-ACTIVE tag */
    pcd_hlta_locked();
    br23_delay_ms(5U);
    if (pcd_select_tag7_once_locked(uid7)) {
        return 1;
    }
    if (!allow_rf_cycle) {
        return 0;
    }
    /* Retry 2..3: full RF carrier drop -> recharge -> WUPA (hard NTAG215 POR reset) */
    for (uint32_t attempt = 0U; attempt < 2U; attempt++) {
        pcd_rf_cycle_locked(20U, 45U);
        if (pcd_select_tag7_once_locked(uid7)) {
            return 1;
        }
    }
    return 0;
}

static void pcd_try_amiibo_auth_locked(uint8_t uid7[HW_NFC_UID_LEN])
{
    uint8_t cmd[5];
    cmd[0] = 0x1BU; /* NTAG215 PWD_AUTH (TxCRC=1, RxCRC=0) */
    derive_amiibo_pwd(uid7, &cmd[1]);
    uint8_t pack[6];
    uint8_t rlen = 0U;
    if (pcd_transceive_locked(cmd, 5U, 0U, 1U, 0U, pack, sizeof(pack), &rlen, 4U) && rlen >= 2U) {
        g_nfc.last_auth_ok = 1U;
    } else {
        /* Blank/custom NTAG215 without Amiibo PWD: NACK halts PICC, so re-select cleanly */
        g_nfc.last_auth_ok = 0U;
        (void)pcd_select_tag7_locked(uid7, 0);
    }
}

static int pcd_check_version_and_sleep_locked(uint32_t now_ms)
{
    uint8_t ver  = pcd_rd(PCD_REG_VERSION);
    pcd_wr(PCD_REG_T_MODE, 0x9DU);
    uint8_t tmod = pcd_rd(PCD_REG_T_MODE);

    g_nfc.last_tmod = tmod;
    g_nfc.probe_cnt++;

    if ((ver != 0x00U && ver != 0xFFU) || tmod == 0x9DU) {
        g_nfc.detected    = 1U;
        g_nfc.version_reg = ver;
        g_nfc.detect_ms   = now_ms;
        /* Keep RF antenna powered down at boot until Switch enters 0x31 NFC mode or CDC scans */
        pcd_clr_mask(PCD_REG_TX_CONTROL, 0x03U);
        pcd_set_mask(PCD_REG_COMMAND, 0x10U);
        g_nfc.rf_active = 0U;
        return 1;
    }
    return 0;
}

int hw_nfc_init(void)
{
    uint8_t keep_sim = g_nfc.sim_enabled;
    uint8_t keep_tag = g_nfc.tag_present;
    uint8_t keep_uid[HW_NFC_UID_LEN];
    memcpy(keep_uid, g_nfc.last_uid, sizeof(keep_uid));

    memset(&g_nfc, 0, sizeof(g_nfc));
    g_nfc.sim_enabled = keep_sim;
    g_nfc.tag_present = keep_tag;
    memcpy(g_nfc.last_uid, keep_uid, sizeof(keep_uid));

    g_probe_phase   = 0U;
    g_last_probe_ms = br23_millis();

    if (!nfc_bus_begin()) {
        return 0;
    }
    pcd_wr(PCD_REG_COMMAND, PCD_CMD_SOFT_RESET);
    nfc_bus_end();

    br23_delay_ms(10U);

    if (!nfc_bus_begin()) {
        return 0;
    }
    (void)pcd_check_version_and_sleep_locked(br23_millis());
    nfc_bus_end();
    g_last_probe_ms = br23_millis();

    return g_nfc.detected ? 1 : 0;
}

void hw_nfc_tick(uint32_t now_ms)
{
    /* Non-blocking 2-phase cold-boot auto-probe (matches stock 0.22's ~450ms NFC startup
     * window and hw_imu's background reprobe without blocking USB/BT bringup). */
    if (g_nfc.detected || g_nfc.probe_cnt >= 50U) {
        return;
    }

    if (g_probe_phase == 0U) {
        uint32_t interval = (g_nfc.probe_cnt < 40U) ? 50U : 500U;
        if ((uint32_t)(now_ms - g_last_probe_ms) < interval) {
            return;
        }
        if (!nfc_bus_begin()) {
            return;
        }
        /* Fast path: if chip already woke out of POR, detect immediately without extra reset */
        uint8_t ver0 = pcd_rd(PCD_REG_VERSION);
        if (ver0 != 0x00U && ver0 != 0xFFU) {
            if (pcd_check_version_and_sleep_locked(now_ms)) {
                nfc_bus_end();
                return;
            }
        }
        pcd_wr(PCD_REG_COMMAND, PCD_CMD_SOFT_RESET);
        nfc_bus_end();
        g_probe_phase   = 1U;
        g_last_probe_ms = now_ms;
    } else {
        if ((uint32_t)(now_ms - g_last_probe_ms) < 12U) {
            return;
        }
        if (!nfc_bus_begin()) {
            return;
        }
        (void)pcd_check_version_and_sleep_locked(now_ms);
        nfc_bus_end();
        g_probe_phase   = 0U;
        g_last_probe_ms = now_ms;
    }
}

void hw_nfc_power_down(void)
{
    g_nfc.tag_present = g_nfc.sim_enabled ? 1U : 0U;
    if (!g_nfc.rf_active) {
        return;
    }
    if (!g_nfc.detected) {
        g_nfc.rf_active = 0U;
        return;
    }
    if (!nfc_bus_begin()) {
        return;
    }
    pcd_clr_mask(PCD_REG_TX_CONTROL, 0x03U);
    pcd_set_mask(PCD_REG_COMMAND, 0x10U);
    g_nfc.rf_active = 0U;
    nfc_bus_end();
}

int hw_nfc_poll_uid(uint8_t uid_out[HW_NFC_UID_LEN])
{
    g_nfc.poll_cnt++;
    if (g_nfc.sim_enabled) {
        g_nfc.rf_active = 1U;
        if (uid_out != NULL) {
            memcpy(uid_out, g_sim_uid, HW_NFC_UID_LEN);
        }
        g_nfc.tag_present = 1U;
        g_nfc.tag_hit_cnt++;
        return 1;
    }
    if (!g_nfc.detected) {
        (void)hw_nfc_init();
    }
    if (!g_nfc.detected || !nfc_bus_begin()) {
        return 0;
    }
    int ok = 0;
    int just_woke = 0;
    uint8_t uid[HW_NFC_UID_LEN];
    if (pcd_ensure_rf_on_locked(&just_woke) && pcd_select_tag7_locked(uid, just_woke)) {
        memcpy(g_nfc.last_uid, uid, HW_NFC_UID_LEN);
        if (uid_out != NULL) {
            memcpy(uid_out, uid, HW_NFC_UID_LEN);
        }
        g_nfc.tag_present = 1U;
        g_nfc.tag_hit_cnt++;
        ok = 1;
    } else {
        g_nfc.tag_present = 0U;
    }
    nfc_bus_end();
    return ok;
}

int hw_nfc_read_ntag215(uint8_t uid_out[HW_NFC_UID_LEN],
                        uint8_t sig_out[HW_NFC_SIG_LEN],
                        uint8_t data_out[HW_NFC_NTAG215_BYTES])
{
    if (g_nfc.sim_enabled) {
        if (uid_out  != NULL) memcpy(uid_out,  g_sim_uid,   HW_NFC_UID_LEN);
        if (sig_out  != NULL) memcpy(sig_out,  g_sim_sig,   HW_NFC_SIG_LEN);
        if (data_out != NULL) memcpy(data_out, g_sim_pages, HW_NFC_NTAG215_BYTES);
        g_nfc.read540_ok_cnt++;
        return 1;
    }

    if (!g_nfc.detected) {
        (void)hw_nfc_init();
    }
    if (!g_nfc.detected || !nfc_bus_begin()) {
        return 0;
    }
    if (!pcd_ensure_rf_on_locked(NULL)) {
        nfc_bus_end();
        return 0;
    }

    uint8_t uid[HW_NFC_UID_LEN];
    if (!pcd_select_tag7_locked(uid, 1)) {
        g_nfc.spi_err_cnt++;
        nfc_bus_end();
        return 0;
    }
    pcd_try_amiibo_auth_locked(uid);

    /* Read 32B ECC originality signature (`READ_SIG`: 0x3C 0x00 + HW CRC_A), 2x retry */
    g_nfc.last_stage   = 7U;
    g_nfc.last_sig_len = 0U;
    uint8_t sig_buf[36];
    memset(sig_buf, 0, sizeof(sig_buf));
    uint8_t sig_cmd[2] = { 0x3CU, 0x00U };
    uint8_t rlen = 0U;
    int sig_ok = 0;
    for (uint32_t sr = 0U; sr < 2U; sr++) {
        if (pcd_transceive_locked(sig_cmd, 2U, 0U, 1U, 1U, sig_buf, sizeof(sig_buf), &rlen, 34U)
            && rlen >= 32U) {
            g_nfc.last_sig_len = rlen;
            sig_ok = 1;
            break;
        }
        g_nfc.last_sig_len = rlen;
        if (pcd_select_tag7_locked(uid, 0)) {
            pcd_try_amiibo_auth_locked(uid);
        }
    }
    if (!sig_ok) {
        /* Clones without READ_SIG NACK and halt -> zero-fill signature (tag already re-selected) */
        memset(sig_buf, 0, sizeof(sig_buf));
    }

    /* Read all 135 pages (540 bytes) in 12-page (48B) `FAST_READ` bursts with quiet-SPI RX windows */
    int all_ok = 1;
    for (uint8_t p_start = 0U; p_start < HW_NFC_NTAG215_PAGES; p_start = (uint8_t)(p_start + 12U)) {
        uint8_t pages = (uint8_t)(HW_NFC_NTAG215_PAGES - p_start);
        if (pages > 12U) {
            pages = 12U;
        }
        uint8_t p_end = (uint8_t)(p_start + pages - 1U);
        uint8_t expect_bytes = (uint8_t)(pages * 4U);
        uint8_t fr_cmd[3] = { 0x3AU, p_start, p_end };
        uint8_t fr_rsp[64];
        int ok = 0;
        for (uint32_t retry = 0U; retry < 3U; retry++) {
            g_nfc.last_stage = (uint8_t)(10U + p_start);
            if (pcd_transceive_locked(fr_cmd, 3U, 0U, 1U, 1U, fr_rsp, sizeof(fr_rsp), &rlen,
                                      (uint8_t)(expect_bytes + 2U))
                && rlen >= expect_bytes) {
                ok = 1;
                break;
            }
            if (retry < 2U) {
                uint8_t saved_irq  = g_nfc.last_irq;
                uint8_t saved_err  = g_nfc.last_err;
                uint8_t saved_fifo = g_nfc.last_fifo;
                if (pcd_select_tag7_locked(uid, (retry == 1U) ? 1 : 0)) {
                    pcd_try_amiibo_auth_locked(uid);
                }
                g_nfc.last_irq  = saved_irq;
                g_nfc.last_err  = saved_err;
                g_nfc.last_fifo = saved_fifo;
            }
        }
        if (!ok) {
            all_ok = 0;
            break;
        }
        if (data_out != NULL) {
            memcpy(&data_out[(uint32_t)p_start * 4U], fr_rsp, expect_bytes);
        }
    }

    nfc_bus_end();

    if (!all_ok) {
        g_nfc.spi_err_cnt++;
        return 0;
    }

    memcpy(g_nfc.last_uid, uid, HW_NFC_UID_LEN);
    if (uid_out != NULL) memcpy(uid_out, uid, HW_NFC_UID_LEN);
    if (sig_out != NULL) memcpy(sig_out, sig_buf, HW_NFC_SIG_LEN);
    g_nfc.read540_ok_cnt++;
    return 1;
}

int hw_nfc_write_ntag215_page(const uint8_t uid[HW_NFC_UID_LEN],
                              uint8_t page, const uint8_t data4[4])
{
    /* Guard: ONLY allow user data pages 4..129 (never overwrite UID, lock bits, or CFG/PWD!) */
    if (data4 == NULL || page < 4U || page > 129U) {
        return 0;
    }
    if (g_nfc.sim_enabled) {
        memcpy(&g_sim_pages[(uint32_t)page * 4U], data4, 4U);
        g_nfc.write_ok_cnt++;
        return 1;
    }
    if (!g_nfc.detected) {
        (void)hw_nfc_init();
    }
    if (!g_nfc.detected || !nfc_bus_begin()) {
        return 0;
    }
    int ok = 0;
    uint8_t cur_uid[HW_NFC_UID_LEN];
    if (pcd_ensure_rf_on_locked(NULL) && pcd_select_tag7_locked(cur_uid, 1)) {
        if (uid == NULL || memcmp(uid, cur_uid, HW_NFC_UID_LEN) == 0) {
            pcd_try_amiibo_auth_locked(cur_uid);
            uint8_t wr_cmd[6];
            wr_cmd[0] = 0xA2U; /* NTAG WRITE (HW TX CRC_A; RX is 4-bit ACK without CRC) */
            wr_cmd[1] = page;
            memcpy(&wr_cmd[2], data4, 4U);
            uint8_t ack[4];
            uint8_t rlen = 0U;
            if (pcd_transceive_locked(wr_cmd, 6U, 0U, 1U, 0U, ack, sizeof(ack), &rlen, 1U)
                && rlen >= 1U && (ack[0] & 0x0FU) == 0x0AU) {
                ok = 1;
                g_nfc.write_ok_cnt++;
            }
        }
    }
    nfc_bus_end();
    return ok;
}

uint8_t hw_nfc_read_reg(uint8_t reg)
{
    if (!g_nfc.detected || !nfc_bus_begin()) {
        return 0U;
    }
    uint8_t v = pcd_rd(reg);
    nfc_bus_end();
    return v;
}

int hw_nfc_poll_uid_keep_rf(uint8_t uid_out[HW_NFC_UID_LEN])
{
    return hw_nfc_poll_uid(uid_out);
}

void hw_nfc_get_info(hw_nfc_info_t *out)
{
    if (out != NULL) {
        *out = g_nfc;
    }
}

#else /* BOARD_DEVBOARD: supports full Virtual NTAG215 tag testing */

int hw_nfc_init(void)
{
    memset(&g_nfc, 0, sizeof(g_nfc));
    return 0;
}

void hw_nfc_tick(uint32_t now_ms)
{
    (void)now_ms;
}

void hw_nfc_power_down(void)
{
    g_nfc.rf_active = 0U;
}

int hw_nfc_poll_uid(uint8_t uid_out[HW_NFC_UID_LEN])
{
    g_nfc.poll_cnt++;
    if (!g_nfc.sim_enabled) {
        return 0;
    }
    g_nfc.rf_active = 1U;
    if (uid_out != NULL) {
        memcpy(uid_out, g_sim_uid, HW_NFC_UID_LEN);
    }
    g_nfc.tag_present = 1U;
    g_nfc.tag_hit_cnt++;
    return 1;
}

int hw_nfc_read_ntag215(uint8_t uid_out[HW_NFC_UID_LEN],
                        uint8_t sig_out[HW_NFC_SIG_LEN],
                        uint8_t data_out[HW_NFC_NTAG215_BYTES])
{
    if (!g_nfc.sim_enabled) {
        return 0;
    }
    if (uid_out  != NULL) memcpy(uid_out,  g_sim_uid,   HW_NFC_UID_LEN);
    if (sig_out  != NULL) memcpy(sig_out,  g_sim_sig,   HW_NFC_SIG_LEN);
    if (data_out != NULL) memcpy(data_out, g_sim_pages, HW_NFC_NTAG215_BYTES);
    g_nfc.read540_ok_cnt++;
    return 1;
}

int hw_nfc_write_ntag215_page(const uint8_t uid[HW_NFC_UID_LEN],
                              uint8_t page, const uint8_t data4[4])
{
    (void)uid;
    if (!g_nfc.sim_enabled || data4 == NULL || page < 4U || page > 129U) {
        return 0;
    }
    memcpy(&g_sim_pages[(uint32_t)page * 4U], data4, 4U);
    g_nfc.write_ok_cnt++;
    return 1;
}

uint8_t hw_nfc_read_reg(uint8_t reg)
{
    (void)reg;
    return 0U;
}

int hw_nfc_poll_uid_keep_rf(uint8_t uid_out[HW_NFC_UID_LEN])
{
    return hw_nfc_poll_uid(uid_out);
}

void hw_nfc_get_info(hw_nfc_info_t *out)
{
    if (out != NULL) {
        *out = g_nfc;
    }
}

#endif
