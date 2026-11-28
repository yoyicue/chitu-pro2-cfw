/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Atomic Ping-Pong Flash Bond Store for Dual-Mode Bluetooth (EDR + BLE).
 *
 * Uses JieLi BR23 low-level SPI NOR routines in cpu.a:vm.c.o (which execute from
 * .volatile_ram_code in SRAM) WITHOUT ever calling vm_init() or touching Stock VM.
 */
#include <stdint.h>
#include <stddef.h>
#include "bt_bond_store.h"

/* BR23 MaskROM CRC-16 */
extern uint16_t chip_crc16(const void *ptr, uint32_t len);

/* JieLi cpu.a:vm.c.o raw SPI NOR API (plaintext SPI read/erase/write, NO Flash VM) */
extern int norflash_init(const void *dev_node, void *arg);
extern int norflash_ioctl(void *device, uint32_t cmd, uintptr_t arg);
extern int norflash_origin_read(uint8_t *buf, uint32_t offset, uint32_t len);
extern int norflash_write(void *device, void *buf, uint32_t len, uint32_t offset);

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

#define JL_IOCTL_GET_CAPACITY  103U
#define JL_IOCTL_ERASE_SECTOR  200U

#define BT_BOND_MAGIC          0x42574643U /* "CFWB" */
#define BT_BOND_VERSION        1U

typedef struct __attribute__((packed)) {
    uint32_t       magic;
    uint16_t       version;
    uint16_t       slot_count;
    uint32_t       generation;
    uint8_t        last_edr_valid;
    uint8_t        last_edr_mac[6];
    uint8_t        last_xbox_edr_valid;
    uint8_t        last_xbox_edr_mac[6];
    uint8_t        reserved[6];
    bt_bond_slot_t slots[BT_BOND_MAX_SLOTS];
    uint16_t       crc16;
    uint16_t       crc16_inv;
} bt_bond_record_t;

_Static_assert(sizeof(bt_bond_record_t) <= BT_BOND_SECTOR_SIZE,
               "bt_bond_record_t must fit inside a single 4 KB Flash sector");

static bt_bond_store_stats_t g_store;
/* Two static scratch records (placed in BSS, never on FreeRTOS task stack) */
static bt_bond_record_t      g_rec_work;
static bt_bond_record_t      g_rec_verify;

static uint32_t slot_to_addr(uint8_t slot)
{
    return (slot == 0U) ? BT_BOND_SLOT0_ADDR : BT_BOND_SLOT1_ADDR;
}

static int addr_is_permitted(uint32_t addr, uint32_t len)
{
    if (addr != BT_BOND_SLOT0_ADDR && addr != BT_BOND_SLOT1_ADDR) {
        return 0;
    }
    if (len == 0U || len > BT_BOND_SECTOR_SIZE) {
        return 0;
    }
    return 1;
}

static int record_is_valid(const bt_bond_record_t *rec)
{
    if (rec->magic != BT_BOND_MAGIC || rec->version != BT_BOND_VERSION) {
        return 0;
    }
    if (rec->slot_count > BT_BOND_MAX_SLOTS) {
        return 0;
    }
    if ((uint16_t)(~rec->crc16) != rec->crc16_inv) {
        return 0;
    }
    uint16_t calc = chip_crc16(rec, (uint32_t)offsetof(bt_bond_record_t, crc16));
    return (calc == rec->crc16) ? 1 : 0;
}

static int mac_is_nonzero(const uint8_t mac[6])
{
    uint8_t or_all = 0U;
    uint8_t and_all = 0xFFU;
    for (uint32_t i = 0U; i < 6U; i++) {
        or_all  |= mac[i];
        and_all &= mac[i];
    }
    return (or_all != 0U && and_all != 0xFFU) ? 1 : 0;
}

int bt_bond_store_init(bt_bond_slot_t *ram_slots, uint32_t max_slots)
{
    memset(&g_store, 0, sizeof(g_store));
    g_store.active_slot = 0xFFU;

    if (norflash_init(NULL, NULL) != 0) {
        return -1;
    }

    uint32_t cap = 0U;
    (void)norflash_ioctl(NULL, JL_IOCTL_GET_CAPACITY, (uintptr_t)&cap);
    g_store.flash_capacity = cap;
    if (cap < 0x00100000U) {
        /* Refuse to operate if Flash is smaller than 1 MiB */
        return -2;
    }
    g_store.ready = 1U;

    /* Probe both ping-pong sectors via direct plaintext SPI read */
    memset(&g_rec_work, 0xFF, sizeof(g_rec_work));
    memset(&g_rec_verify, 0xFF, sizeof(g_rec_verify));
    (void)norflash_origin_read((uint8_t *)&g_rec_work,   BT_BOND_SLOT0_ADDR, (uint32_t)sizeof(bt_bond_record_t));
    (void)norflash_origin_read((uint8_t *)&g_rec_verify, BT_BOND_SLOT1_ADDR, (uint32_t)sizeof(bt_bond_record_t));

    int v0 = record_is_valid(&g_rec_work);
    int v1 = record_is_valid(&g_rec_verify);

    const bt_bond_record_t *best = NULL;
    uint8_t best_slot = 0xFFU;

    if (v0 && v1) {
        if ((int32_t)(g_rec_verify.generation - g_rec_work.generation) > 0) {
            best = &g_rec_verify;
            best_slot = 1U;
        } else {
            best = &g_rec_work;
            best_slot = 0U;
        }
    } else if (v0) {
        best = &g_rec_work;
        best_slot = 0U;
    } else if (v1) {
        best = &g_rec_verify;
        best_slot = 1U;
    }

    if (best != NULL) {
        g_store.loaded_from_flash = 1U;
        g_store.active_slot       = best_slot;
        g_store.generation        = best->generation;
        if (best->last_edr_valid && mac_is_nonzero(best->last_edr_mac)) {
            g_store.last_edr_valid = 1U;
            memcpy(g_store.last_edr_mac, best->last_edr_mac, 6U);
        }
        if (best->last_xbox_edr_valid && mac_is_nonzero(best->last_xbox_edr_mac)) {
            g_store.last_xbox_edr_valid = 1U;
            memcpy(g_store.last_xbox_edr_mac, best->last_xbox_edr_mac, 6U);
        }
        if (ram_slots != NULL && max_slots > 0U) {
            uint32_t lim = (max_slots < BT_BOND_MAX_SLOTS) ? max_slots : BT_BOND_MAX_SLOTS;
            memset(ram_slots, 0, lim * sizeof(bt_bond_slot_t));
            uint16_t used = 0U;
            for (uint32_t i = 0U; i < lim && i < best->slot_count; i++) {
                if (best->slots[i].id != 0U && best->slots[i].len > 0U
                    && best->slots[i].len <= BT_BOND_MAX_DATA) {
                    ram_slots[used] = best->slots[i];
                    used++;
                }
            }
            g_store.used_slots = used;
        }
    }

    return 0;
}

int bt_bond_store_save(const bt_bond_slot_t *ram_slots, uint32_t max_slots)
{
    if (!g_store.ready || ram_slots == NULL) {
        g_store.save_err_cnt++;
        return -1;
    }

    uint8_t next_slot = (g_store.active_slot == 0U) ? 1U : 0U;
    uint32_t addr = slot_to_addr(next_slot);
    uint32_t rec_len = (uint32_t)sizeof(bt_bond_record_t);
    if (!addr_is_permitted(addr, rec_len)) {
        g_store.save_err_cnt++;
        return -2;
    }

    memset(&g_rec_work, 0, sizeof(g_rec_work));
    g_rec_work.magic          = BT_BOND_MAGIC;
    g_rec_work.version        = BT_BOND_VERSION;
    g_rec_work.generation     = g_store.generation + 1U;
    g_rec_work.last_edr_valid = g_store.last_edr_valid;
    if (g_store.last_edr_valid) {
        memcpy(g_rec_work.last_edr_mac, g_store.last_edr_mac, 6U);
    }
    g_rec_work.last_xbox_edr_valid = g_store.last_xbox_edr_valid;
    if (g_store.last_xbox_edr_valid) {
        memcpy(g_rec_work.last_xbox_edr_mac, g_store.last_xbox_edr_mac, 6U);
    }

    uint32_t lim = (max_slots < BT_BOND_MAX_SLOTS) ? max_slots : BT_BOND_MAX_SLOTS;
    uint16_t used = 0U;
    for (uint32_t i = 0U; i < lim; i++) {
        if (ram_slots[i].id != 0U && ram_slots[i].len > 0U
            && ram_slots[i].len <= BT_BOND_MAX_DATA) {
            g_rec_work.slots[used] = ram_slots[i];
            used++;
        }
    }
    g_rec_work.slot_count = used;
    g_rec_work.crc16      = chip_crc16(&g_rec_work, (uint32_t)offsetof(bt_bond_record_t, crc16));
    g_rec_work.crc16_inv  = (uint16_t)(~g_rec_work.crc16);

    /* 1. Erase inactive 4 KB sector */
    if (norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, addr) != 0) {
        g_store.save_err_cnt++;
        return -3;
    }

    /* 2. Program record in plaintext (256B page splits handled internally) */
    int wr = norflash_write(NULL, &g_rec_work, rec_len, addr);
    if (wr != (int)rec_len) {
        g_store.save_err_cnt++;
        return -4;
    }

    /* 3. Bit-exact readback verification */
    memset(&g_rec_verify, 0xAA, sizeof(g_rec_verify));
    (void)norflash_origin_read((uint8_t *)&g_rec_verify, addr, rec_len);
    if (memcmp(&g_rec_work, &g_rec_verify, rec_len) != 0) {
        g_store.save_err_cnt++;
        return -5;
    }

    g_store.active_slot = next_slot;
    g_store.generation  = g_rec_work.generation;
    g_store.used_slots  = used;
    g_store.dirty       = 0U;
    g_store.save_ok_cnt++;
    return 0;
}

int bt_bond_store_erase_all(void)
{
    if (!g_store.ready) {
        return -1;
    }
    int r0 = norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, BT_BOND_SLOT0_ADDR);
    int r1 = norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, BT_BOND_SLOT1_ADDR);
    g_store.active_slot       = 0xFFU;
    g_store.loaded_from_flash = 0U;
    g_store.generation        = 0U;
    g_store.used_slots        = 0U;
    g_store.last_edr_valid      = 0U;
    memset(g_store.last_edr_mac, 0, sizeof(g_store.last_edr_mac));
    g_store.last_xbox_edr_valid = 0U;
    memset(g_store.last_xbox_edr_mac, 0, sizeof(g_store.last_xbox_edr_mac));
    g_store.dirty               = 0U;
    return (r0 == 0 && r1 == 0) ? 0 : -2;
}

int bt_bond_store_set_last_edr_ex(uint8_t is_xbox, const uint8_t mac[6])
{
    if (mac == NULL || !mac_is_nonzero(mac)) {
        return 0;
    }
    uint8_t *v_ptr = is_xbox ? &g_store.last_xbox_edr_valid : &g_store.last_edr_valid;
    uint8_t *m_ptr = is_xbox ? g_store.last_xbox_edr_mac    : g_store.last_edr_mac;
    if (!(*v_ptr) || memcmp(m_ptr, mac, 6U) != 0) {
        memcpy(m_ptr, mac, 6U);
        *v_ptr        = 1U;
        g_store.dirty = 1U;
        return 1;
    }
    return 0;
}

void bt_bond_store_clear_last_edr_ex(uint8_t is_xbox)
{
    uint8_t *v_ptr = is_xbox ? &g_store.last_xbox_edr_valid : &g_store.last_edr_valid;
    uint8_t *m_ptr = is_xbox ? g_store.last_xbox_edr_mac    : g_store.last_edr_mac;
    if (*v_ptr) {
        *v_ptr = 0U;
        memset(m_ptr, 0, 6U);
        g_store.dirty = 1U;
    }
}

int bt_bond_store_get_last_edr_ex(uint8_t is_xbox, uint8_t mac_out[6])
{
    uint8_t        v     = is_xbox ? g_store.last_xbox_edr_valid : g_store.last_edr_valid;
    const uint8_t *m_ptr = is_xbox ? g_store.last_xbox_edr_mac    : g_store.last_edr_mac;
    if (!v || !mac_is_nonzero(m_ptr)) {
        return 0;
    }
    if (mac_out != NULL) {
        memcpy(mac_out, m_ptr, 6U);
    }
    return 1;
}

int bt_bond_store_set_last_edr(const uint8_t mac[6])
{
    return bt_bond_store_set_last_edr_ex(0U, mac);
}

void bt_bond_store_clear_last_edr(void)
{
    bt_bond_store_clear_last_edr_ex(0U);
}

int bt_bond_store_get_last_edr(uint8_t mac_out[6])
{
    return bt_bond_store_get_last_edr_ex(0U, mac_out);
}

void bt_bond_store_get_stats(bt_bond_store_stats_t *out)
{
    if (out != NULL) {
        *out = g_store;
    }
}
