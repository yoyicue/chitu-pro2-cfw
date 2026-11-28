/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Atomic Ping-Pong Flash Bond Store for Dual-Mode Bluetooth (EDR + BLE).
 *
 * Strictly confined to 2 x 4 KB unused Flash sectors (0x0F0000..0x0F1FFF):
 *   - Slot 0 : 0x0F0000..0x0F0FFF (4 KB)
 *   - Slot 1 : 0x0F1000..0x0F1FFF (4 KB)
 *
 * Safety guarantees:
 *   - Hard runtime address guard rejects any erase/write outside 0x0F0000 / 0x0F1000.
 *   - ZERO touches to uboot (0x000000), Bank A (0x003000), Bank B stock 0.22 (0x07C000),
 *     Stock VM (0x0F5000..0x0FDFFF), BTIF (0x0FE000), or factory key_mac (0x0FF000).
 *   - Power-fail atomic: alternates slots with monotonic generation + CRC-16 + readback verify.
 */
#ifndef __BT_BOND_STORE_H__
#define __BT_BOND_STORE_H__

#include <stdint.h>

#define BT_BOND_SLOT0_ADDR   0x0F0000U
#define BT_BOND_SLOT1_ADDR   0x0F1000U
#define BT_BOND_SECTOR_SIZE  4096U

#define BT_BOND_MAX_SLOTS    48U
#define BT_BOND_MAX_DATA     64U

typedef struct __attribute__((packed)) {
    uint16_t id;
    uint16_t len;
    uint8_t  data[BT_BOND_MAX_DATA];
} bt_bond_slot_t;

typedef struct {
    uint8_t  ready;
    uint8_t  loaded_from_flash;
    uint8_t  active_slot;       /* 0 or 1 (0xFF if none committed yet) */
    uint8_t  dirty;
    uint8_t  last_edr_valid;
    uint8_t  last_edr_mac[6];   /* Switch 1 Pro last bonded BD_ADDR */
    uint8_t  last_xbox_edr_valid;
    uint8_t  last_xbox_edr_mac[6]; /* Xbox Classic BT last bonded BD_ADDR */
    uint16_t used_slots;
    uint32_t flash_capacity;
    uint32_t generation;
    uint32_t save_ok_cnt;
    uint32_t save_err_cnt;
} bt_bond_store_stats_t;

/* Initialize BR23 raw SPI NOR driver (no Flash VM!) and load newest valid bond sector.
 * Must be called from app_core BEFORE bt_core_init() / bt_core_start_async(). */
int  bt_bond_store_init(bt_bond_slot_t *ram_slots, uint32_t max_slots);

/* Commit RAM syscfg slots + last bonded EDR peer to alternate 4 KB ping-pong sector.
 * Returns 0 on success (with readback verification), <0 on error. */
int  bt_bond_store_save(const bt_bond_slot_t *ram_slots, uint32_t max_slots);

/* Erase both ping-pong sectors (0x0F0000 and 0x0F1000) and clear last EDR peer. */
int  bt_bond_store_erase_all(void);

/* Track / query the last bonded Classic EDR host BD_ADDR per profile (0=Switch, 1=Xbox).
 * bt_bond_store_set_last_edr*() returns 1 if the stored MAC changed, 0 if unchanged. */
int  bt_bond_store_set_last_edr_ex(uint8_t is_xbox, const uint8_t mac[6]);
void bt_bond_store_clear_last_edr_ex(uint8_t is_xbox);
int  bt_bond_store_get_last_edr_ex(uint8_t is_xbox, uint8_t mac_out[6]);

int  bt_bond_store_set_last_edr(const uint8_t mac[6]);
void bt_bond_store_clear_last_edr(void);
int  bt_bond_store_get_last_edr(uint8_t mac_out[6]);

/* Snapshot Flash bond store telemetry for CDC `bt bond` diagnostics. */
void bt_bond_store_get_stats(bt_bond_store_stats_t *out);

#endif /* __BT_BOND_STORE_H__ */
