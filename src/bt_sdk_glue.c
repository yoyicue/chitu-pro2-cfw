/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Clean GPL-3.0 runtime glue bridging JieLi BR23 SDK RTOS + BT archives
 * (system.a, cpu.a, btctrler.a, btstack.a) to chitu-pro2-cfw.
 *
 * Safety guarantees:
 *   - syscfg_read / syscfg_write are 100% RAM-backed (ZERO Flash VM writes!),
 *     guaranteeing Bank B stock 0.22 VM records (VM37/38/44/92/93) are untouched.
 *   - SDK printf / log_print output is captured via putbyte() into a 1 KB ring
 *     buffer inspectable over USB CDC (`bt log`).
 *   - btencry priority (2) > app_core priority (1) so BLE/EDR crypto & stack
 *     tasks preempt app_core cleanly while app_core preserves 1ms USB/IMU/DAC loops.
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "asm/br23.h"
#include "asm/csfr.h"
#include "asm/hwi.h"
#include "asm/clock.h"
#include "asm/power_interface.h"
#include "asm/power/p33.h"
#include "asm/adc_api.h"
#include "asm/efuse.h"
#include "system/task.h"
#include "system/init.h"
#include "system/syscfg_id.h"
#include "btcontroller_modules.h"
#include "btcontroller_mode.h"
#include "ble/ll_config.h"
#include "btstack/bt_profile_config.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "bt_bond_store.h"
#include "bt_core.h"
#include "bt_edr_switch1.h"

/* ---- External SDK Runtime Entry Points ---- */
extern void memory_init(void);
extern void wdt_close(void);
extern void tick_timer_init(void);
extern void sys_timer_init(void);
extern const initcall_t __initcall_sys_event_init;
extern int  __crc16_mutex_init(void);
extern void __real_request_irq(u8 index, u8 priority, void (*handler)(void), u8 cpu_id);
extern BaseType_t __real_xTaskCreate(TaskFunction_t pxTaskCode,
                                     const char *const pcName,
                                     const uint16_t usStackDepth,
                                     void *const pvParameters,
                                     UBaseType_t uxPriority,
                                     TaskHandle_t *const pxCreatedTask);
extern volatile unsigned long jiffies;
extern void *memset(void *s, int c, size_t n);
extern void *memcpy(void *dst, const void *src, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);
extern void cfw_main(void);

/*
 * Wrap SDK request_irq() and xTaskCreate() to strip bit 25 (0x0200xxxx -> 0x0000xxxx)
 * for any SRAM-resident ISR or FreeRTOS task (vPortMMUSWHandler, prvIdleTask)
 * so hardware vectors at 0x2BF00 and task reti frames always hold physical addresses.
 */
void __wrap_request_irq(u8 index, u8 priority, void (*handler)(void), u8 cpu_id)
{
    uintptr_t addr = (uintptr_t)handler;
    if ((addr & 0xFF000000U) == 0x02000000U) {
        addr &= 0x01FFFFFFU;
    }
    __real_request_irq(index, priority, (void (*)(void))addr, cpu_id);
}

BaseType_t __wrap_xTaskCreate(TaskFunction_t pxTaskCode,
                              const char *const pcName,
                              const uint16_t usStackDepth,
                              void *const pvParameters,
                              UBaseType_t uxPriority,
                              TaskHandle_t *const pxCreatedTask)
{
    uintptr_t addr = (uintptr_t)pxTaskCode;
    if ((addr & 0xFF000000U) == 0x02000000U) {
        addr &= 0x01FFFFFFU;
    }
    return __real_xTaskCreate((TaskFunction_t)addr, pcName, usStackDepth,
                              pvParameters, uxPriority, pxCreatedTask);
}

/* Prevent FreeRTOS prvIdleTask from entering tickless deep sleep while USB/CFW is active */
static u8 cfw_lp_is_idle(void)
{
    return 0U;
}

REGISTER_LP_TARGET(cfw_lp_target) = {
    .name = "cfw",
    .is_idle = cfw_lp_is_idle,
};

uint32_t bt_sdk_jiffies(void)
{
    return (uint32_t)jiffies;
}

uint32_t bt_sdk_icfg(void)
{
    uint32_t v;
    __asm__ volatile("%0 = icfg" : "=r"(v));
    return v;
}

uint32_t bt_sdk_irq_vec(uint8_t idx)
{
    if (idx >= 64U) {
        return 0U;
    }
    return ((volatile const uint32_t *)0x0002BF00U)[idx];
}

void bt_sdk_delay_ticks(int ticks)
{
    os_time_dly(ticks);
}

/* ---- Stack Guard Words (required by cpu.a / system.a) ---- */
uint32_t stack_magic[4]  __attribute__((section(".stack_magic"), used));
uint32_t stack_magic0[4] __attribute__((section(".stack_magic0"), used));

/* ---- SDK Printf / Log Ring Buffer (inspectable via CDC `bt log`) ---- */
#define BT_LOG_RING_SIZE 1024U
static char              g_log_ring[BT_LOG_RING_SIZE];
static volatile uint32_t g_log_head;
static volatile uint32_t g_log_count;

void putbyte(char a)
{
    local_irq_disable();
    g_log_ring[g_log_head] = a;
    g_log_head = (g_log_head + 1U) & (BT_LOG_RING_SIZE - 1U);
    if (g_log_count < BT_LOG_RING_SIZE) {
        g_log_count++;
    }
    local_irq_enable();
}

int __wrap_log_output_lock(void)
{
    return 0;
}

void __wrap_log_output_unlock(void)
{
}

void delay(volatile unsigned int cnt)
{
    while (cnt--) {
        __asm__ volatile("nop");
    }
}

uint32_t bt_sdk_log_read(char *out, uint32_t max_len)
{
    if (out == NULL || max_len == 0U) {
        return 0U;
    }
    local_irq_disable();
    uint32_t cnt = g_log_count;
    if (cnt > max_len) {
        cnt = max_len;
    }
    uint32_t start = (g_log_head + BT_LOG_RING_SIZE - cnt) & (BT_LOG_RING_SIZE - 1U);
    for (uint32_t i = 0U; i < cnt; i++) {
        out[i] = g_log_ring[(start + i) & (BT_LOG_RING_SIZE - 1U)];
    }
    local_irq_enable();
    return cnt;
}

void bt_sdk_log_clear(void)
{
    local_irq_disable();
    g_log_head = 0U;
    g_log_count = 0U;
    local_irq_enable();
}

/* ---- FreeRTOS Task Priority Table ---- */
const struct task_info task_info_table[] = {
    { .name = "app_core",  .prio = 2, .stack_size = 1024, .qsize = 512 },
    { .name = "bt_init",   .prio = 2, .stack_size =  512, .qsize =   0 },
    { .name = "sys_event", .prio = 7, .stack_size =  256, .qsize =   0 },
    { .name = "btctrler",  .prio = 6, .stack_size =  512, .qsize = 512 },
    { .name = "btstack",   .prio = 5, .stack_size =  768, .qsize = 256 },
    { .name = "systimer",  .prio = 4, .stack_size =  256, .qsize =   0 },
    { .name = "btencry",   .prio = 3, .stack_size =  512, .qsize = 128 },
    { .name = "update",    .prio = 1, .stack_size =  256, .qsize =   0 },
    { .name = NULL,        .prio = 0, .stack_size =    0, .qsize =   0 },
};

/* ---- BR23 Hardware IRQ Priority Table (all BT/BLE RF ISRs equal at prio 3 > USB/Timer0) ---- */
static const uint8_t g_irq_prio_table[MAX_IRQ_ENTRY_NUM] = {
    [IRQ_EMUEXCPT_IDX]  = 0,
    [IRQ_EXCEPTION_IDX] = 7,
    [IRQ_SYSCALL_IDX]   = 0,
    [IRQ_TICK_TMR_IDX]  = 1,
    [IRQ_TIME0_IDX]     = 1, /* CFW 1ms Timer0: never preempts BT/BLE RF ISRs (prio 3) */
    [IRQ_TIME1_IDX]     = 1,
    [IRQ_TIME2_IDX]     = 1,
    [IRQ_TIME3_IDX]     = 1,
    [IRQ_USB_SOF_IDX]   = 1,
    [IRQ_USB_CTRL_IDX]  = 2,
    [IRQ_RTC_WDT_IDX]   = 0,
    [IRQ_AUDIO_IDX]     = 1,
    [IRQ_LRCT_IDX]      = 2,
    [IRQ_BREDR_IDX]     = 3,
    [IRQ_BT_CLKN_IDX]   = 3,
    [IRQ_WL_LOFC_IDX]   = 3,
    [IRQ_LP_TIMER0_IDX] = 2,
    [IRQ_LP_TIMER1_IDX] = 2,
    [IRQ_BLE_RX_IDX]    = 3,
    [IRQ_BLE_EVENT_IDX] = 3,
    [IRQ_AES_IDX]       = 1,
};

uint8_t irq_priority_get(uint8_t index)
{
    if (index >= MAX_IRQ_ENTRY_NUM) {
        return 0xFFU;
    }
    return g_irq_prio_table[index];
}

/* ---- RAM-Cached + Ping-Pong Flash-Persisted syscfg Bridge (0x0F0000..0x0F1FFF) ---- */
#define RAM_SYSCFG_SLOTS     BT_BOND_MAX_SLOTS
#define RAM_SYSCFG_MAX_LEN   BT_BOND_MAX_DATA
#define BOND_FLUSH_DELAY_MS  3500U
#define SYSCFG_ID_SM_ROOT      109U /* sm.c.o 34B ER/IR root keys: must stay synced with live SM */
#define SYSCFG_EDR_XBOX_OFFSET 200U /* Isolates Xbox Classic BT link keys (261..281) from NS (61..81) */

static u16 syscfg_map_edr_id(u16 item_id)
{
#if !CF_XBOX_BT_BLE
    if (item_id >= CFG_REMOTE_DB_INFO && item_id <= CFG_REMOTE_DB_19
        && bt_edr_get_profile() == 1U) {
        return (u16)(item_id + SYSCFG_EDR_XBOX_OFFSET);
    }
#endif
    return item_id;
}

static bt_bond_slot_t        g_ram_syscfg[RAM_SYSCFG_SLOTS];
static bt_bond_slot_t        g_syscfg_snap[RAM_SYSCFG_SLOTS];
static volatile uint8_t      g_bond_inited;
static volatile uint8_t      g_bond_dirty;
static volatile uint32_t     g_bond_dirty_ms;
static volatile bt_sdk_trace_t g_bt_trace;

int bt_sdk_bond_init(void)
{
    if (g_bond_inited) {
        return 0;
    }
    local_irq_disable();
    memset(g_ram_syscfg, 0, sizeof(g_ram_syscfg));
    g_bond_dirty = 0U;
    g_bond_dirty_ms = 0U;
    local_irq_enable();
    int rc = bt_bond_store_init(g_ram_syscfg, RAM_SYSCFG_SLOTS);
    if (rc == 0) {
        g_bond_inited = 1U;
    }
    return rc;
}

void bt_sdk_bond_mark_dirty(uint32_t now_ms)
{
    local_irq_disable();
    g_bond_dirty = 1U;
    g_bond_dirty_ms = now_ms;
    local_irq_enable();
}

int bt_sdk_bond_flush_now(void)
{
    local_irq_disable();
    memcpy(g_syscfg_snap, g_ram_syscfg, sizeof(g_ram_syscfg));
    g_bond_dirty = 0U;
    local_irq_enable();

    int rc = bt_bond_store_save(g_syscfg_snap, RAM_SYSCFG_SLOTS);
    if (rc != 0) {
        local_irq_disable();
        g_bond_dirty = 1U;
        g_bond_dirty_ms = br23_millis();
        local_irq_enable();
    }
    return rc;
}

void bt_sdk_bond_poll(uint32_t now_ms)
{
    if (!g_bond_dirty) {
        return;
    }
    if ((uint32_t)(now_ms - g_bond_dirty_ms) < BOND_FLUSH_DELAY_MS) {
        return;
    }
    (void)bt_sdk_bond_flush_now();
}

void bt_sdk_bond_clear_ble(void)
{
    int changed = 0;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        if (g_ram_syscfg[i].id >= 117U && g_ram_syscfg[i].id <= 130U) {
            memset(&g_ram_syscfg[i], 0, sizeof(g_ram_syscfg[i]));
            changed = 1;
        }
    }
    if (changed) {
        g_bond_dirty = 1U;
        g_bond_dirty_ms = br23_millis();
    }
    local_irq_enable();
}

void bt_sdk_bond_clear_edr(void)
{
    int changed = 0;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        uint16_t id = g_ram_syscfg[i].id;
        if ((id >= CFG_REMOTE_DB_INFO && id <= CFG_REMOTE_DB_19)
            || (id >= (CFG_REMOTE_DB_INFO + SYSCFG_EDR_XBOX_OFFSET)
                && id <= (CFG_REMOTE_DB_19 + SYSCFG_EDR_XBOX_OFFSET))) {
            memset(&g_ram_syscfg[i], 0, sizeof(g_ram_syscfg[i]));
            changed = 1;
        }
    }
    if (changed) {
        g_bond_dirty = 1U;
        g_bond_dirty_ms = br23_millis();
    }
    local_irq_enable();
    bt_bond_store_clear_last_edr_ex(0U);
    bt_bond_store_clear_last_edr_ex(1U);
    bt_sdk_bond_mark_dirty(br23_millis());
}

int bt_sdk_bond_has_ble(void)
{
    int found = 0;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        if (g_ram_syscfg[i].id >= VM_BLE_REMOTE_DB_INFO
            && g_ram_syscfg[i].id <= VM_BLE_REMOTE_DB_09
            && g_ram_syscfg[i].len > 0U) {
            found = 1;
            break;
        }
    }
    local_irq_enable();
    return found;
}

int bt_sdk_bond_clear_all(void)
{
    bt_bond_slot_t sm_root_copy;
    int keep_sm_root = 0;

    bt_core_status_t bts;
    bt_core_get_status(&bts);

    local_irq_disable();
    if (bts.started) {
        /* If BLE SM is already live in RAM, preserve ID 109 (ER/IR) so future pairings
         * stay mathematically consistent across the next reboot. */
        for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
            if (g_ram_syscfg[i].id == SYSCFG_ID_SM_ROOT && g_ram_syscfg[i].len > 0U) {
                sm_root_copy = g_ram_syscfg[i];
                keep_sm_root = 1;
                break;
            }
        }
    }
    memset(g_ram_syscfg, 0, sizeof(g_ram_syscfg));
    if (keep_sm_root) {
        g_ram_syscfg[0] = sm_root_copy;
    }
    g_bond_dirty = 0U;
    local_irq_enable();

    int rc = bt_bond_store_erase_all();
    if (rc == 0 && keep_sm_root) {
        rc = bt_sdk_bond_flush_now();
    }
    return rc;
}

void bt_sdk_bond_get_stats(bt_bond_store_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    bt_bond_store_get_stats(out);
    if (g_bond_dirty) {
        out->dirty = 1U;
    }
    uint16_t live_used = 0U;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        if (g_ram_syscfg[i].id != 0U && g_ram_syscfg[i].len > 0U) {
            live_used++;
        }
    }
    local_irq_enable();
    out->used_slots = live_used;
}

void bt_sdk_record_stage(uint32_t stage)
{
    g_bt_trace.stage = stage;
}

void bt_sdk_record_ble_prof(void)
{
    g_bt_trace.ble_prof_cnt++;
}

void bt_sdk_get_trace(bt_sdk_trace_t *out)
{
    if (out != NULL) {
        out->stage          = g_bt_trace.stage;
        out->adc_cnt        = g_bt_trace.adc_cnt;
        out->adc_last_ch    = g_bt_trace.adc_last_ch;
        out->syscfg_last_rd = g_bt_trace.syscfg_last_rd;
        out->syscfg_last_wr = g_bt_trace.syscfg_last_wr;
        out->ble_prof_cnt   = g_bt_trace.ble_prof_cnt;
        out->last_reti      = br23_last_reti();
    }
}

int syscfg_read(u16 item_id, void *buf, u16 len)
{
    g_bt_trace.syscfg_last_rd = item_id;
    bt_core_count_syscfg(0);
    if (buf == NULL || len == 0U) {
        return -1;
    }
#ifndef CFG_BLE_MAC_ADDR
#define CFG_BLE_MAC_ADDR 104U
#endif

    if (item_id == CFG_BT_MAC_ADDR && len >= 6U) {
        memcpy(buf, bt_core_get_edr_mac_ptr(), 6U);
        return 6;
    }
    if (item_id == CFG_BLE_MAC_ADDR && len >= 6U) {
        memcpy(buf, bt_core_get_ble_mac_ptr(), 6U);
        return 6;
    }
    item_id = syscfg_map_edr_id(item_id);
    int ret = -1;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        if (g_ram_syscfg[i].id == item_id && g_ram_syscfg[i].len > 0U) {
            uint16_t copy_len = (len < g_ram_syscfg[i].len) ? len : g_ram_syscfg[i].len;
            memcpy(buf, g_ram_syscfg[i].data, copy_len);
            ret = (int)copy_len;
            break;
        }
    }
    local_irq_enable();
    return ret;
}

int syscfg_write(u16 item_id, void *buf, u16 len)
{
    g_bt_trace.syscfg_last_wr = item_id;
    bt_core_count_syscfg(1);
    if (buf == NULL || len == 0U || len > RAM_SYSCFG_MAX_LEN) {
        return -1;
    }
    /* Local MAC identities are derived from factory key_mac @0x0FFF40; no need to persist. */
    if (item_id == CFG_BT_MAC_ADDR || item_id == CFG_BLE_MAC_ADDR) {
        return (int)len;
    }
    item_id = syscfg_map_edr_id(item_id);
    int free_idx = -1;
    int changed = 0;
    int ret = -1;
    local_irq_disable();
    for (uint32_t i = 0U; i < RAM_SYSCFG_SLOTS; i++) {
        if (g_ram_syscfg[i].id == item_id) {
            if (g_ram_syscfg[i].len != len || memcmp(g_ram_syscfg[i].data, buf, len) != 0) {
                memcpy(g_ram_syscfg[i].data, buf, len);
                g_ram_syscfg[i].len = len;
                changed = 1;
            }
            ret = (int)len;
            break;
        }
        if (free_idx < 0 && g_ram_syscfg[i].id == 0U) {
            free_idx = (int)i;
        }
    }
    if (ret < 0 && free_idx >= 0) {
        g_ram_syscfg[free_idx].id = item_id;
        g_ram_syscfg[free_idx].len = len;
        memcpy(g_ram_syscfg[free_idx].data, buf, len);
        changed = 1;
        ret = (int)len;
    }
    if (changed) {
        g_bond_dirty = 1U;
        g_bond_dirty_ms = br23_millis();
    }
    local_irq_enable();
    return ret;
}

int syscfg_dma_write(u16 item_id, void *buf, u16 len)
{
    return syscfg_write(item_id, buf, len);
}

int syscfg_read_string(u16 item_id, void *buf, u16 len, u8 ver)
{
    (void)ver;
    return syscfg_read(item_id, buf, len);
}

u8 *syscfg_ptr_read(u16 item_id, u16 *len)
{
    (void)item_id;
    if (len != NULL) {
        *len = 0U;
    }
    return NULL;
}

/*
 * RAM-backed bt_vm_interface() override for btstack database_file.c.
 * Prevents cpu.a:vm.c.o (Flash VM / vm_mutex) from ever being linked or invoked,
 * guaranteeing stock Flash VM (0x0F5000..0x0FDFFF) can never be touched.
 */
typedef struct {
    int  (*open)(uint16_t id, uint16_t len);
    int  (*read)(void *buf, int len);
    int  (*write)(const void *buf, int len);
    int  (*seek)(int origin, int offset);
    void (*close)(void);
} cfw_bt_vm_ops_t;

static uint16_t g_ram_vm_id;
static uint16_t g_ram_vm_pos;
static uint16_t g_ram_vm_len;

static int ram_vm_open(uint16_t id, uint16_t len)
{
    if (len == 0U || len > RAM_SYSCFG_MAX_LEN) {
        g_ram_vm_id = 0U;
        return 0;
    }
    g_ram_vm_id  = id;
    g_ram_vm_pos = 0U;
    g_ram_vm_len = len;
    return 1;
}

static int ram_vm_read(void *buf, int len)
{
    if (g_ram_vm_id == 0U || buf == NULL || len <= 0) {
        return 0;
    }
    if ((uint32_t)g_ram_vm_pos + (uint32_t)len > (uint32_t)g_ram_vm_len) {
        return 0;
    }
    uint8_t tmp[RAM_SYSCFG_MAX_LEN];
    memset(tmp, 0xFF, sizeof(tmp));
    (void)syscfg_read(g_ram_vm_id, tmp, g_ram_vm_len);
    memcpy(buf, &tmp[g_ram_vm_pos], (size_t)len);
    g_ram_vm_pos = (uint16_t)(g_ram_vm_pos + (uint16_t)len);
    return len;
}

static int ram_vm_write(const void *buf, int len)
{
    if (g_ram_vm_id == 0U || buf == NULL || len <= 0) {
        return 0;
    }
    if ((uint32_t)g_ram_vm_pos + (uint32_t)len > (uint32_t)g_ram_vm_len) {
        return 0;
    }
    uint8_t tmp[RAM_SYSCFG_MAX_LEN];
    memset(tmp, 0xFF, sizeof(tmp));
    (void)syscfg_read(g_ram_vm_id, tmp, g_ram_vm_len);
    memcpy(&tmp[g_ram_vm_pos], buf, (size_t)len);
    (void)syscfg_write(g_ram_vm_id, tmp, g_ram_vm_len);
    g_ram_vm_pos = (uint16_t)(g_ram_vm_pos + (uint16_t)len);
    return len;
}

static int ram_vm_seek(int origin, int offset)
{
    int next = (origin == 0) ? offset : ((int)g_ram_vm_pos + offset);
    if (next < 0) {
        next = 0;
    }
    if (next > (int)g_ram_vm_len) {
        next = (int)g_ram_vm_len;
    }
    g_ram_vm_pos = (uint16_t)next;
    return 0;
}

static void ram_vm_close(void)
{
    g_ram_vm_id  = 0U;
    g_ram_vm_pos = 0U;
    g_ram_vm_len = 0U;
}

static const cfw_bt_vm_ops_t g_ram_bt_vm_ops = {
    .open  = ram_vm_open,
    .read  = ram_vm_read,
    .write = ram_vm_write,
    .seek  = ram_vm_seek,
    .close = ram_vm_close,
};

const void *__wrap_bt_vm_interface(void)
{
    g_ram_vm_id  = 0U;
    g_ram_vm_pos = 0U;
    g_ram_vm_len = 0U;
    return &g_ram_bt_vm_ops;
}

/* Hard-block JieLi Stock VM Flash initialization/writes even though vm.c.o is pulled
 * in from cpu.a for SRAM norflash_init/ioctl/read/write: Stock VM @0x0F5000 stays 100% RO. */
int __wrap_syscfg_vm_init(uint32_t addr, uint32_t size)
{
    (void)addr;
    (void)size;
    return -1;
}

int __wrap_vm_write(int hdl, const void *buf, uint16_t len)
{
    (void)hdl;
    (void)buf;
    (void)len;
    return -1;
}

const struct btif_item btif_table[] = {
    { CFG_BT_MAC_ADDR,   6 },
    { CFG_BT_FRE_OFFSET, 6 },
    { 0,                 0 },
};

const int vm_max_size_config = 32 * 1024;

/* ---- Core System / Driver / Update LTO Config Constants ---- */
const int config_printf_time              = 0;
const int config_asser                    = 0;
const int config_system_info              = 0;
const int SDFILE_VFS_REDUCE_ENABLE        = 0;
const int VIRFAT_FLASH_ENABLE             = 0;
const int device_bulk_read_async_enable   = 0;
const int sd0_sd1_use_the_same_hw         = 0;
const int keep_card_at_active_status      = 0;
const int sdx_can_operate_mmc_card        = 0;
const int clock_sys_src_use_lrc_hw        = 0;
const int support_vm_data_keep            = 0;
const int config_update_mode              = 0;

/* ---- BT Controller LTO Config Constants (Dual-Mode: Classic EDR + BLE) ---- */
const int      config_btctler_modules                     = (BT_MODULE_CLASSIC | BT_MODULE_LE);
const int      config_btctler_mode                        = BT_NORMAL;
const int      config_btctler_hci_standard                = 0;
const int      config_btctler_le_tws                      = 0;
const int      CONFIG_BTCTLER_TWS_ENABLE                  = 0;
const int      CONFIG_TWS_AFH_ENABLE                      = 0;
const int      CONFIG_TWS_POWER_BALANCE_ENABLE            = 0;
const int      CONFIG_LOW_LATENCY_ENABLE                  = 0;
const int      ble_disable_wait_enable                    = 1;
const int      CONFIG_TWS_SUPER_TIMEOUT                   = 4000;
const int      config_force_bt_pwr_tab_using_normal_level = 0;
const uint8_t  rx_fre_offset_adjust_enable                = 1;
const int      config_bredr_fcc_fix_fre                   = 0;
const int      config_btctler_eir_version_info_len        = 0;
const int      config_delete_link_key                     = 1;
const int      CONFIG_TEST_DUT_CODE                       = 0;
const int      CONFIG_TEST_FCC_CODE                       = 0;
const int      CONFIG_TEST_DUT_ONLY_BOX_CODE              = 0;
const int      CONFIG_BREDR_INQUIRY                       = 0;
const int      CONFIG_ESCO_MUX_RX_BULK_ENABLE             = 0;
const int      CONFIG_INQUIRY_PAGE_OFFSET_ADJUST          = 0;
const int      CONFIG_LMP_NAME_REQ_ENABLE                 = 1;
const int      CONFIG_LMP_PASSKEY_ENABLE                  = 1;
const int      CONFIG_LMP_MASTER_ESCO_ENABLE              = 0;
const int      config_bt_function                         = BT_ENCTRY_TASK;
const int      config_btctler_bredr_master                = 0;
const int      config_btctler_dual_a2dp                   = 0;
const int      config_bredr_afh_user                      = 0;
const int      config_btctler_le_roles                    = (LE_ADV | LE_SLAVE);
const uint64_t config_btctler_le_features                 = (LE_ENCRYPTION | CONNECTION_PARAMETER_REQUEST);
const int      config_btctler_le_hw_nums                  = 1;
const int      config_btctler_le_afh_en                   = 0;
const int      config_btctler_le_rx_nums                  = 6;
const int      config_btctler_le_acl_packet_length        = 128;
const int      config_btctler_le_acl_total_nums           = 6;
const int      config_btctler_le_master_multilink         = 0;
const int      config_bt_security_vulnerability           = 0;
const int      CONFIG_A2DP_DELAY_TIME                     = 200;
const int      config_btctler_le_slave_conn_update_winden = 2500;
const int      config_btctler_single_carrier_en           = 0;

/* ---- BT Stack & Profile Config Constants ---- */
const int     config_stack_modules          = (BT_BTSTACK_CLASSIC | BT_BTSTACK_LE);
const int     CONFIG_BTSTACK_BIG_FLASH_ENABLE = 1;
const int     CONFIG_BTSTACK_SUPPORT_AAC    = 0;
const int     config_btstask_auto_exit_sniff = 0;
const int     config_rcsp_stack_enable      = 0;
const int     config_le_hci_connection_num  = 1;
const int     config_le_sm_support_enable   = 1;
const int     config_le_gatt_server_num     = 1;
const int     config_le_gatt_client_num     = 0;

uint8_t       a2dp_profile_support          = 0;
uint8_t       acp_profile_support           = 0;
uint8_t       hfp_profile_support           = 0;
uint8_t       spp_profile_support           = 0;
uint8_t       spp_up_profile_support        = 0;
uint8_t       hid_profile_support           = 1;
const uint8_t hid_conn_depend_on_dev_company = 0;
const uint8_t sdp_get_remote_pnp_info       = 0;
const uint8_t adt_profile_support           = 0;
const uint8_t a2dp_mutual_support           = 0;
const uint8_t more_addr_reconnect_support   = 0;
const uint8_t more_hfp_cmd_support          = 0;
const uint8_t more_avctp_cmd_support        = 0;
const uint8_t hci_inquiry_support           = 0;
const uint8_t btstack_emitter_support       = 0;

/* ---- Log Tag Constants (minimal: keep warnings/errors to CDC ring) ---- */
#define DEF_LOG_TAGS(tag, i_en, w_en, e_en) \
    const char log_tag_const_v_##tag __attribute__((section(".LOG_TAG_CONST"))) = 0; \
    const char log_tag_const_i_##tag __attribute__((section(".LOG_TAG_CONST"))) = (i_en); \
    const char log_tag_const_d_##tag __attribute__((section(".LOG_TAG_CONST"))) = 0; \
    const char log_tag_const_w_##tag __attribute__((section(".LOG_TAG_CONST"))) = (w_en); \
    const char log_tag_const_e_##tag __attribute__((section(".LOG_TAG_CONST"))) = (e_en)

DEF_LOG_TAGS(Analog, 0, 1, 1);
DEF_LOG_TAGS(RF, 0, 1, 1);
DEF_LOG_TAGS(HCI_LMP, 0, 1, 1);
DEF_LOG_TAGS(LMP, 0, 1, 1);
DEF_LOG_TAGS(LE_BB, 0, 1, 1);
DEF_LOG_TAGS(LE5_BB, 0, 1, 1);
DEF_LOG_TAGS(HCI_LL, 0, 1, 1);
DEF_LOG_TAGS(LL, 0, 1, 1);
DEF_LOG_TAGS(LL_E, 0, 1, 1);
DEF_LOG_TAGS(LL_M, 0, 1, 1);
DEF_LOG_TAGS(LL_ADV, 0, 1, 1);
DEF_LOG_TAGS(LL_SCAN, 0, 1, 1);
DEF_LOG_TAGS(LL_INIT, 0, 1, 1);
DEF_LOG_TAGS(LL_EXT_ADV, 0, 1, 1);
DEF_LOG_TAGS(LL_EXT_SCAN, 0, 1, 1);
DEF_LOG_TAGS(LL_EXT_INIT, 0, 1, 1);
DEF_LOG_TAGS(LL_TWS_ADV, 0, 0, 0);
DEF_LOG_TAGS(LL_TWS_SCAN, 0, 0, 0);
DEF_LOG_TAGS(LL_S, 0, 1, 1);
DEF_LOG_TAGS(LL_RL, 0, 1, 1);
DEF_LOG_TAGS(LL_WL, 0, 1, 1);
DEF_LOG_TAGS(AES, 0, 1, 1);
DEF_LOG_TAGS(LL_PADV, 0, 1, 1);
DEF_LOG_TAGS(LL_DX, 0, 1, 1);
DEF_LOG_TAGS(LL_PHY, 0, 1, 1);
DEF_LOG_TAGS(LL_AFH, 0, 1, 1);
DEF_LOG_TAGS(Thread, 0, 1, 1);
DEF_LOG_TAGS(HCI_STD, 0, 1, 1);
DEF_LOG_TAGS(HCI_LL5, 0, 1, 1);
DEF_LOG_TAGS(BL, 0, 1, 1);
const char log_tag_const_c_BL __attribute__((section(".LOG_TAG_CONST"))) = 0;
DEF_LOG_TAGS(TWS_LE, 0, 0, 0);
const char log_tag_const_c_TWS_LE __attribute__((section(".LOG_TAG_CONST"))) = 0;
DEF_LOG_TAGS(TWS_LMP, 0, 0, 0);

DEF_LOG_TAGS(SYS_TMR, 0, 1, 1);
DEF_LOG_TAGS(JLFS, 0, 0, 0);
DEF_LOG_TAGS(PORT, 0, 1, 1);
DEF_LOG_TAGS(KTASK, 0, 1, 1);
DEF_LOG_TAGS(uECC, 0, 1, 1);
DEF_LOG_TAGS(HEAP_MEM, 0, 1, 1);
DEF_LOG_TAGS(V_MEM, 0, 1, 1);
DEF_LOG_TAGS(P_MEM, 0, 1, 1);

DEF_LOG_TAGS(CLOCK, 0, 1, 1);
DEF_LOG_TAGS(LP_TIMER, 0, 1, 1);
DEF_LOG_TAGS(LRC, 0, 1, 1);
DEF_LOG_TAGS(P33_MISC, 0, 1, 1);
DEF_LOG_TAGS(P33, 0, 1, 1);
DEF_LOG_TAGS(PMU, 0, 1, 1);
const char log_tag_const_c_PMU __attribute__((section(".LOG_TAG_CONST"))) = 0;
DEF_LOG_TAGS(WKUP, 0, 1, 1);
DEF_LOG_TAGS(SDFILE, 0, 0, 0);
DEF_LOG_TAGS(CHARGE, 0, 0, 0);
DEF_LOG_TAGS(DEBUG, 0, 1, 1);
DEF_LOG_TAGS(PWM_LED, 0, 0, 0);
DEF_LOG_TAGS(KEY, 0, 0, 0);
DEF_LOG_TAGS(TMR, 0, 1, 1);
DEF_LOG_TAGS(VM, 0, 1, 1);
DEF_LOG_TAGS(TRIM_VDD, 0, 1, 1);
DEF_LOG_TAGS(CORE, 0, 1, 1);
DEF_LOG_TAGS(CACHE, 0, 1, 1);
DEF_LOG_TAGS(LP_KEY, 0, 0, 0);
DEF_LOG_TAGS(USB, 0, 0, 0);
DEF_LOG_TAGS(SD, 0, 0, 0);

/* ---- SDK Identity / Callback Hooks ---- */
const uint8_t *bt_get_mac_addr(void)
{
    return bt_core_get_edr_mac_ptr();
}

const char *bt_get_local_name(void)
{
    return bt_core_get_edr_name_ptr();
}

const char *bt_get_pin_code(void)
{
    return "0000";
}

uint16_t bt_get_tws_device_indicate(uint8_t *tws_device_indicate)
{
    (void)tws_device_indicate;
    return 0x6688U;
}

void bt_get_tws_local_addr(uint8_t *addr)
{
    if (addr != NULL) {
        memcpy(addr, bt_core_get_edr_mac_ptr(), 6U);
    }
}

const char *sdk_version_info_get(void)
{
    return "CHITU-PRO2-CFW-M2.5";
}

void sdp_callback_remote_type(uint8_t remote_type)
{
    (void)remote_type;
}

int eSystemConfirmStopStatus(void)
{
    return 0; /* 100ms wakeup, never endless sleep */
}

int app_version_check(void)
{
    return 0;
}

void board_early_init(void) {}
void board_init(void) {}
void app_main(void) {}

int *__errno(void)
{
    static int err;
    return &err;
}

void cpu_assert_debug(void)
{
    local_irq_disable();
    board_leds_init();
    for (;;) {
        board_leds_show(0x09U);
        for (volatile uint32_t d = 0U; d < 200000U; d++) {
            __asm__ volatile("nop");
        }
        if (board_home_pressed()) {
            br23_reboot_to_uboot();
        }
        board_leds_show(0x06U);
        for (volatile uint32_t d = 0U; d < 200000U; d++) {
            __asm__ volatile("nop");
        }
        if (board_home_pressed()) {
            br23_reboot_to_uboot();
        }
    }
}

/* ---- Unused Audio / Charger / SDK-USB Stubs (Dead-stripped by LTO where possible) ---- */
int a2dp_media_packet_user_handler(uint8_t *data, uint16_t size) { (void)data; (void)size; return -1; }
void a2dp_rx_notice_to_decode(void) {}
void esco_rx_notice_to_decode(void) {}
int a2dp_sbc_encoder_init(void *p) { (void)p; return 0; }
int a2dp_sbc_encoder_get_data(uint8_t *p, uint16_t len) { (void)p; (void)len; return 0; }
uint8_t get_esco_packet_dump(void) { return 0U; }
uint8_t is_call_now(void) { return 0U; }
void phonebook_packet_handler(uint8_t type, const uint8_t *name, const uint8_t *number, const uint8_t *date)
{
    (void)type; (void)name; (void)number; (void)date;
}
uint8_t update_check_sniff_en(void) { return 0U; }
uint8_t is_pwm_led_on(void) { return 0U; }
void poweroff_entry_cbfun(void) {}
uint8_t charge_check_wakeup_is_set_ok(void) { return 1U; }
uint8_t chg_reg_get(u8 addr) { (void)addr; return 0U; }
void chg_reg_set(u8 addr, u8 start, u8 len, u8 data) { (void)addr; (void)start; (void)len; (void)data; }
/* ---- Real BR23 Hardware SARADC Polling Bridge (required by BT RF LDO trim & VBAT) ---- */
static void saradc_select_mux(uint32_t mux_ch)
{
    /* Clear all internal analog test mux sources first */
    P33_CON_SET(P3_ANA_CON4, 0, 1, 0);
    SFR(JL_ANA->ADA_CON3, 24, 7, 0x73U);
    JL_CLOCK->PLL_CON1 &= ~(1U << 18);
    JL_ANA->WLA_CON25  &= ~(1U << 19);
    JL_ANA->WLA_CON4   &= ~(1U << 6);

    uint32_t group = mux_ch & 0xFFFFFU;
    uint32_t sub   = mux_ch >> 20;

    if (group == AD_OF_PMU) {
        P33_CON_SET(P3_ANA_CON4, 0, 1, 1);
        P33_CON_SET(P3_ANA_CON4, 4, 4, (u8)(sub & 0x0FU));
    } else if (group == AD_OF_AUDIO) {
        uint8_t tmp = 0x73U;
        if (sub == 2U || sub == 3U) {
            tmp |= (uint8_t)(1U << sub);
        } else if (sub < 7U) {
            tmp &= (uint8_t)~(1U << sub);
        }
        SFR(JL_ANA->ADA_CON3, 24, 7, tmp);
    } else if (group == AD_OF_PLL) {
        JL_CLOCK->PLL_CON1 |= (1U << 18);
        SFR(JL_CLOCK->PLL_CON1, 16, 2, sub & 0x03U);
    } else if (group == AD_OF_FM) {
        JL_ANA->WLA_CON25 |= (1U << 19);
        SFR(JL_ANA->WLA_CON25, 21, 3, sub & 0x07U);
    } else if (group == AD_OF_BT) {
        JL_ANA->WLA_CON4 |= (1U << 6);
    }
}

uint32_t adc_sample(uint32_t ch)
{
    g_bt_trace.adc_cnt++;
    g_bt_trace.adc_last_ch = ch;

    uint32_t prev = JL_ADC->RES;
    uint32_t con = 0U;

    /* div /96, startup delay 15*8 ADC clks, channel[3:0], core EN, IE=1 (IRQ unrequested), clr pnd */
    con |= 6U;
    con |= (0x0FU << 12);
    con |= ((ch & 0x0FU) << 8);
    con |= (1U << 3);
    con |= (1U << 5);
    con |= (1U << 6);

    if ((ch & 0xFFFFU) == AD_CH_MUX) {
        saradc_select_mux(ch);
    }

    JL_ADC->CON = con;
    JL_ADC->CON |= (1U << 4); /* Analog enable */
    JL_ADC->CON |= (1U << 6); /* Kick conversion */
    return prev;
}

static uint32_t adc_poll_once(uint32_t ch, uint32_t *con_out, uint32_t *loops_out)
{
    (void)adc_sample(ch);
    uint32_t i = 0U;
    for (; i < 200000U; i++) {
        if ((JL_ADC->CON & (1U << 7)) != 0U) {
            break;
        }
    }
    uint32_t c = JL_ADC->CON;
    uint32_t r = JL_ADC->RES;
    JL_ADC->CON |= (1U << 6);
    if (con_out != NULL)   *con_out   = c;
    if (loops_out != NULL) *loops_out = i;
    return r;
}

void bt_sdk_sample_battery_raw(uint16_t *pb4_mv_out, uint16_t *sys_vbat_mv_out,
                               uint16_t *vbg_raw_out, uint16_t *pb4_raw_out)
{
#if defined(BOARD_PRO2HD)
    /* Keep PB4 (Pin 1) strictly in pure analog input mode (DIE=0, DIR=1, PU=0, PD=0) */
    uint32_t pb4_m = 1U << PIN_VBAT_ADC_BIT;
    JL_PORTB->DIR |=  pb4_m;
    JL_PORTB->DIE &= ~pb4_m;
    JL_PORTB->PU  &= ~pb4_m;
    JL_PORTB->PD  &= ~pb4_m;
#endif
    uint32_t vbg  = adc_poll_once(AD_CH_LDOREF, NULL, NULL);
    uint32_t vbat = adc_poll_once(AD_CH_VBAT,   NULL, NULL);
    uint32_t pb4  = adc_poll_once(AD_CH_PB4,    NULL, NULL);
    uint32_t sys_mv = adc_value_to_voltage(vbg, vbat) * 4U;
    uint32_t p4_mv  = adc_value_to_voltage(vbg, pb4);

    if (pb4_mv_out != NULL)      *pb4_mv_out      = (p4_mv > 65535U) ? 65535U : (uint16_t)p4_mv;
    if (sys_vbat_mv_out != NULL) *sys_vbat_mv_out = (sys_mv > 65535U) ? 65535U : (uint16_t)sys_mv;
    if (vbg_raw_out != NULL)     *vbg_raw_out     = (uint16_t)vbg;
    if (pb4_raw_out != NULL)     *pb4_raw_out     = (uint16_t)pb4;
}

void bt_sdk_adc_diag(bt_sdk_adc_diag_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
#if defined(BOARD_PRO2HD)
    uint32_t pb4_m = 1U << PIN_VBAT_ADC_BIT;
    JL_PORTB->DIR |=  pb4_m;
    JL_PORTB->DIE &= ~pb4_m;
    JL_PORTB->PU  &= ~pb4_m;
    JL_PORTB->PD  &= ~pb4_m;
#endif
    out->vbg_trim = (uint32_t)get_vbg_trim();
    out->vbg_res  = adc_poll_once(AD_CH_LDOREF, &out->vbg_con,  &out->vbg_loops);
    out->vbat_res = adc_poll_once(AD_CH_VBAT,   &out->vbat_con, &out->vbat_loops);
    out->bt_res   = adc_poll_once(AD_CH_BT_SEL, &out->bt_con,   &out->bt_loops);
    out->pb4_res  = adc_poll_once(AD_CH_PB4,    NULL,           NULL);
    out->vbat_mv  = adc_value_to_voltage(out->vbg_res, out->vbat_res) * 4U;
    out->bt_mv    = adc_value_to_voltage(out->vbg_res, out->bt_res);
    out->pb4_mv   = adc_value_to_voltage(out->vbg_res, out->pb4_res);
}

uint8_t bt_sdk_read_battery_pct(uint16_t *vbat_mv_out)
{
    uint16_t pb4_mv = 0U, sys_mv = 0U;
    bt_sdk_sample_battery_raw(&pb4_mv, &sys_mv, NULL, NULL);
    uint32_t mv = sys_mv;
#if defined(BOARD_PRO2HD)
    if (pb4_mv >= 600U && pb4_mv <= 2500U) {
        mv = (uint32_t)pb4_mv * 2U;
    }
#endif
    if (vbat_mv_out != NULL) {
        *vbat_mv_out = (mv > 65535U) ? 65535U : (uint16_t)mv;
    }
    if (mv <= 3390U) {
        return 0U;
    }
    if (mv >= 4100U) {
        return 100U;
    }
    return (uint8_t)(((mv - 3390U) * 100U) / 710U);
}

uint32_t adc_value_to_voltage(uint32_t adc_vbg, uint32_t adc_ch_val)
{
    if (adc_vbg == 0U) {
        return 0U;
    }
    uint32_t trim = (uint32_t)get_vbg_trim();
    uint32_t delta10 = (trim & 0x1FU) * 32U; /* 3.2 mV/step in 0.1 mV units */
    uint32_t vbg_mv10 = (trim & 0x20U) ? (11680U - delta10) : (11680U + delta10);
    return (adc_ch_val * vbg_mv10) / (adc_vbg * 10U);
}

static const struct low_power_param g_cfw_power_param = {
    .osc_type      = OSC_TYPE_BT_OSC,
    .btosc_hz      = 24000000U,
    .delay_us      = 96U,
    .config        = 0U, /* Disable powerdown/deep-sleep */
    .btosc_disable = 0U,
    .vddiom_lev    = VDDIOM_VOL_32V,
    .vddiow_lev    = VDDIOW_VOL_28V,
};
void usb_otg_sof_check_init(uint32_t id) { (void)id; }
const uint8_t *get_device_descriptor(void) { return NULL; }
const uint8_t *get_language_str(void) { return NULL; }
const uint8_t *get_manufacture_str(void) { return NULL; }
const uint8_t *get_product_str(void) { return NULL; }
const uint8_t *get_iserialnumber_str(void) { return NULL; }
const uint8_t *uac_get_string(uint32_t id) { (void)id; return NULL; }
const uint8_t *usb_get_config_desc(void) { return NULL; }

__attribute__((section(".volatile_ram_code")))
void __lvd_irq_handler(void)
{
    VLVD_PND_CLR(1);
}

/* Safe exception trap (IRQ 0 / IRQ 1) + startup.S.o override stubs */
BR23_ISR void exception_irq_handler(void)
{
    board_leds_init();
    for (;;) {
        board_leds_show(0x05U);
        for (volatile uint32_t d = 0U; d < 200000U; d++) {
            __asm__ volatile("nop");
        }
        if (board_home_pressed()) {
            br23_reboot_to_uboot();
        }
        board_leds_show(0x0AU);
        for (volatile uint32_t d = 0U; d < 200000U; d++) {
            __asm__ volatile("nop");
        }
        if (board_home_pressed()) {
            br23_reboot_to_uboot();
        }
    }
}

void __BT_UPDATA_JUMP(void) { br23_reboot(); }
void __DEV_UPDATA_JUMP(void) { br23_reboot(); }
void __JUMP_TO_MASKROM(void) { br23_reboot(); }

/* Compatibility constants/stubs for official public GitHub Jieli-Tech/fw-AC63_BT_SDK (GC'd on ac695n_sdk_3.1.0) */
__attribute__((weak)) const int CONFIG_WIFI_DETECT_ENABLE          = 0;
__attribute__((weak)) const int ESCO_FORWARD_ENABLE                = 0;
__attribute__((weak)) const int CONFIG_BTCTLER_FAST_CONNECT_ENABLE = 0;
__attribute__((weak)) const int sniff_support_reset_anchor_point   = 0;
__attribute__((weak)) const int sniff_long_interval                = 0;
__attribute__((weak)) const u32 config_vendor_le_bb                = 0U;
__attribute__((weak)) void channel_packet_clear(void) {}

/* ---- SDK Architecture & RTOS Boot Sequence ---- */
void setup_arch(void)
{
    memory_init();

    memset(stack_magic, 0x5AU, sizeof(stack_magic));
    memset(stack_magic0, 0x5AU, sizeof(stack_magic0));

    wdt_close();

    /* Configure 24 MHz BT crystal oscillator & PLL -> 96 MHz CPU / 48 MHz LSB */
    clk_init_osc_ldos(3U);
    clk_init_osc_cap(0x0AU, 0x0AU);
    clk_voltage_init(CLOCK_MODE_ADAPTIVE, SYSVDD_VOL_SEL_126V, PWR_LDO15, VDC13_VOL_SEL_140V);
    clk_early_init(SYS_CLOCK_INPUT_PLL_BT_OSC, 24000000U, 96000000U);

    power_init(&g_cfw_power_param);

    JL_ADC->CON = 0U;
    JL_ADC->CON = 0U;

    tick_timer_init();

    request_irq(IRQ_EMUEXCPT_IDX, 7U, exception_irq_handler, 0U);
    request_irq(IRQ_EXCEPTION_IDX, 7U, exception_irq_handler, 0U);

    sys_timer_init();
    (void)__crc16_mutex_init();
}

static void cfw_app_core_task(void *p)
{
    (void)p;
    br23_irq_enable_global();
    if (__initcall_sys_event_init != NULL) {
        (void)__initcall_sys_event_init();
    }
    cfw_main();
    for (;;) {
        os_time_dly(100);
    }
}

int main(void)
{
    wdt_close();
    os_init();
    setup_arch();
    board_early_init();
    task_create(cfw_app_core_task, NULL, "app_core");
    os_start();
    local_irq_enable();

    for (;;) {
        __asm__ volatile("idle");
    }
    return 0;
}
