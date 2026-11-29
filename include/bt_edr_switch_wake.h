/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Nintendo Switch 1 Classic Bluetooth Baseband Remote Wake-Up Engine.
 *
 * Wakes a sleeping Nintendo Switch 1 console from deep standby by transmitting
 * the inverted-BCH Wake-on-BT baseband handshake on channels 0 and 78 and
 * replying with the controller's bonded local BD_ADDR before normal HID
 * reconnection begins.
 */
#ifndef __BT_EDR_SWITCH_WAKE_H__
#define __BT_EDR_SWITCH_WAKE_H__

#include <stdint.h>

#define BT_SW_WAKE_DEFAULT_MS   3200U
#define BT_SW_WAKE_SLOT_US      625
#define BT_SW_WAKE_BITOFF_ADJ   83

typedef struct {
    uint32_t start_cnt;
    uint32_t resume_cnt;
    uint32_t tmo_irq_cnt;
    uint32_t rx1_cnt;
    uint32_t rx_ack_cnt;
    uint32_t rx_mismatch_cnt;
    uint32_t handoff_cnt;
    uint32_t done_timeout_cnt;
    uint32_t done_ack_cnt;
    uint16_t last_rxhdr;
    uint16_t security_handle;
    uint8_t  active;
    uint8_t  last_acked;
    uint8_t  security_stage;
} bt_edr_switch_wake_stats_t;

/* Pure helpers (host-testable and used directly by the baseband ISR) */
static inline uint8_t bt_sw_wake_chan_to_rf(uint8_t bt_ch)
{
    return (uint8_t)((bt_ch & 1U) ? ((bt_ch >> 1) + 40U) : (bt_ch >> 1));
}

static inline void bt_sw_wake_invert_bch(uint8_t bch[5])
{
    bch[0] = (uint8_t)(~bch[0]);
    bch[1] = (uint8_t)(~bch[1]);
    bch[2] = (uint8_t)(~bch[2]);
    bch[3] = (uint8_t)(~bch[3]);
}

static inline uint8_t bt_sw_wake_mac_sum8(const uint8_t mac_le[6])
{
    return (uint8_t)(mac_le[0] + mac_le[1] + mac_le[2]
                   + mac_le[3] + mac_le[4] + mac_le[5]);
}

static inline void bt_sw_wake_rx1_align(uint16_t raw_reg, uint16_t rx_clkn_lo,
                                        uint16_t *out_bitoff, uint8_t *out_mode)
{
    uint16_t bo       = (uint16_t)(raw_reg & 0x03FFU);
    int32_t  adj      = (int32_t)bo - BT_SW_WAKE_BITOFF_ADJ;
    uint8_t  slot_lsb = (uint8_t)(rx_clkn_lo & 1U);
    if (adj < 0) {
        /* Wrapped backward into previous 625 us slot -> slot parity flips back to rx_clkn_lo */
        if (out_bitoff != (uint16_t *)0) {
            *out_bitoff = (uint16_t)(adj + BT_SW_WAKE_SLOT_US);
        }
        if (out_mode != (uint8_t *)0) {
            *out_mode = slot_lsb ? 1U : 0U;
        }
    } else {
        /* Stayed in same 625 us slot -> invert even/odd TX slot parity relative to RX slot */
        if (out_bitoff != (uint16_t *)0) {
            *out_bitoff = (uint16_t)adj;
        }
        if (out_mode != (uint8_t *)0) {
            *out_mode = slot_lsb ? 0U : 1U;
        }
    }
}

static inline uint16_t bt_sw_wake_adjust_bitoff(uint16_t raw_reg)
{
    uint16_t bo = 0U;
    bt_sw_wake_rx1_align(raw_reg, 0U, &bo, (uint8_t *)0);
    return bo;
}

/* Start a non-blocking Switch 1 sleep wake burst (call inside btstack task).
 * Both peer_mac_le and local_mac_le are 6-byte little-endian BD_ADDRs. */
int  bt_edr_switch_wake_start(const uint8_t peer_mac_le[6],
                              const uint8_t local_mac_le[6],
                              uint16_t timeout_ms);

/* Complete deferred teardown after IRQ completion (call from btstack/app poll). */
void bt_edr_switch_wake_poll(void);

/* Immediately abort any active wake burst and restore baseband registers. */
void bt_edr_switch_wake_stop(void);

/* Non-zero while wake burst or deferred teardown is active. */
int  bt_edr_switch_wake_is_active(void);

/* Returns 1 once when a wake burst finishes; sets *acked_out to 1 if the console
 * acknowledged our bonded BD_ADDR before timeout. */
int  bt_edr_switch_wake_consume_done(uint8_t *acked_out);

void bt_edr_switch_wake_get_stats(bt_edr_switch_wake_stats_t *out);

void bt_edr_switch_wake_on_hci_event(uint8_t event, uint8_t status, const uint8_t args[8]);
void bt_edr_switch_wake_security_run(void);
void bt_edr_switch_wake_note_hid_connected(void);
int  bt_edr_switch_wake_acl_is_pending(void);

#endif /* __BT_EDR_SWITCH_WAKE_H__ */
