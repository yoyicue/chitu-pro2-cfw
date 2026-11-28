/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Xbox Wireless Controller Classic Bluetooth BR/EDR HID Profile (045E:02E0).
 *
 * Uses the clean, standard 306-byte Microsoft 045E:02E0 HID Report Descriptor
 * and consistent 045E:02E0 SDP PnP record (fixing stock 0.22's 02FD/02E0 SDP
 * mismatch and Android right-stick axis swap while freeing BLE 100% for
 * concurrent Mobapad App `kr` connectivity).
 */
#ifndef __BT_EDR_XBOX_H__
#define __BT_EDR_XBOX_H__

#include <stdint.h>
#include "gp_state.h"

#define BT_EDR_XBOX_SDP_HID_LEN  548U
#define BT_EDR_XBOX_SDP_PNP_LEN  72U
#define BT_EDR_XBOX_RPT1_PKT_LEN 17U  /* [0xA1, 0x01, 15B payload] */
#define BT_EDR_XBOX_RPT2_PKT_LEN 3U   /* [0xA1, 0x02, guide_bit] */
#define BT_EDR_XBOX_RPT4_PKT_LEN 3U   /* [0xA1, 0x04, battery_val] */

const uint8_t *bt_edr_xbox_get_sdp_hid_record(uint16_t *len_out);
const uint8_t *bt_edr_xbox_get_sdp_pnp_record(uint16_t *len_out);

/* Build 17B HIDP DATA Input Report 1 (`0xA1, 0x01` + 15B payload) */
void bt_edr_xbox_build_rpt1(const gp_state_t *st, uint8_t pkt_out[BT_EDR_XBOX_RPT1_PKT_LEN]);

/* Build 3B HIDP DATA Input Report 2 (`0xA1, 0x02` + Xbox Guide button bit) */
void bt_edr_xbox_build_rpt2_guide(const gp_state_t *st, uint8_t pkt_out[BT_EDR_XBOX_RPT2_PKT_LEN]);

/* Build 3B HIDP DATA Input Report 4 (`0xA1, 0x04` + battery byte) */
void bt_edr_xbox_build_rpt4_battery(uint8_t battery_pct, uint8_t charging,
                                    uint8_t pkt_out[BT_EDR_XBOX_RPT4_PKT_LEN]);

/* Parse incoming HIDP Output packet (`0xA2, 0x03, ...` 8B PID Actuator Rumble).
 * Returns 1 if valid rumble packet decoded, 0 otherwise. */
int  bt_edr_xbox_parse_output(const uint8_t *packet, uint16_t size,
                              uint8_t *l_out, uint8_t *r_out,
                              uint8_t *lt_out, uint8_t *rt_out,
                              uint32_t *dur_ms_out);

#endif /* __BT_EDR_XBOX_H__ */
