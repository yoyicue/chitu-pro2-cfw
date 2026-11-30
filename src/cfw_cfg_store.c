/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Atomic Ping-Pong Flash Configuration Store (0x0F2000..0x0F3FFF).
 *
 * Uses JieLi BR23 low-level SPI NOR routines in cpu.a:vm.c.o (which execute from
 * .volatile_ram_code in SRAM) WITHOUT ever calling vm_init() or touching Stock VM.
 */
#include <stdint.h>
#include <stddef.h>
#include "br23_irq.h"
#include "cfw_cfg_store.h"

extern uint16_t chip_crc16(const void *ptr, uint32_t len);

extern int norflash_init(const void *dev_node, void *arg);
extern int norflash_ioctl(void *device, uint32_t cmd, uintptr_t arg);
extern int norflash_origin_read(uint8_t *buf, uint32_t offset, uint32_t len);
extern int norflash_write(void *device, void *buf, uint32_t len, uint32_t offset);

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

#define JL_IOCTL_GET_CAPACITY  103U
#define JL_IOCTL_ERASE_SECTOR  200U

#define CFW_CFG_MAGIC          0x43574643U /* "CFWC" */
#define CFW_CFG_VERSION        1U
#define CFW_CFG_V1_LEGACY_LEN  2647U
#define CFW_CFG_FLUSH_DELAY_MS 3000U

typedef struct __attribute__((packed)) {
    uint32_t  magic;
    uint16_t  version;
    uint16_t  payload_len;
    uint32_t  generation;
    uint32_t  flags;
    cfw_cfg_t cfg;
    uint16_t  crc16;
    uint16_t  crc16_inv;
} cfw_cfg_record_t;

_Static_assert(sizeof(cfw_cfg_record_t) <= CFW_CFG_SECTOR_SIZE,
               "cfw_cfg_record_t must fit inside a single 4 KB Flash sector");
_Static_assert(offsetof(cfw_cfg_t, spi_stick_user) == CFW_CFG_V1_LEGACY_LEN,
               "legacy v1 cfw_cfg_t prefix layout must remain invariant for migration");

/* Exact 20-key order required by Mobapad `kr` 0x77/08 (verified against live Pro2-HD capture) */
const uint8_t g_cfw_turbo_key_order[CFW_TURBO_SLOTS] = {
    KR_KEY_A, KR_KEY_B, KR_KEY_X, KR_KEY_Y,
    KR_KEY_L, KR_KEY_ZL, KR_KEY_L3, KR_KEY_R,
    KR_KEY_LEFT, KR_KEY_RIGHT, KR_KEY_UP, KR_KEY_DOWN,
    KR_KEY_ZR, KR_KEY_R3, KR_KEY_MINUS, KR_KEY_PLUS,
    KR_KEY_CAPTURE, KR_KEY_M1, KR_KEY_M2, KR_KEY_M3
};

/* Exact 20 remappable source keys (matches Stock 0.22 & CHITU2HDDefConfig.resetMultiKeyMapping) */
const uint8_t g_cfw_remap_key_order[CFW_REMAP_SLOTS] = {
    KR_KEY_A, KR_KEY_B, KR_KEY_X, KR_KEY_Y,
    KR_KEY_L, KR_KEY_ZL, KR_KEY_L3, KR_KEY_R,
    KR_KEY_ZR, KR_KEY_R3, KR_KEY_MINUS, KR_KEY_PLUS,
    KR_KEY_CAPTURE, KR_KEY_LEFT, KR_KEY_RIGHT, KR_KEY_UP,
    KR_KEY_DOWN, KR_KEY_M1, KR_KEY_M2, KR_KEY_M3
};

static const uint8_t g_def_spi_6050[13] = {
    0x32U, 0x32U, 0x32U, 0xFFU, 0xFFU, 0xFFU,
    0x32U, 0x32U, 0x32U, 0x32U, 0x32U, 0x32U, 0xFFU
};

static cfw_cfg_t        g_cfg;
static cfw_cfg_stats_t  g_stats;
static cfw_cfg_record_t g_io_rec;
static volatile uint8_t  g_dirty;
static volatile uint32_t g_cfg_seq;
static uint32_t          g_dirty_ms;

static uint32_t slot_to_addr(uint8_t slot)
{
    return (slot == 0U) ? CFW_CFG_SLOT0_ADDR : CFW_CFG_SLOT1_ADDR;
}

static int addr_is_permitted(uint32_t addr, uint32_t len)
{
    if (addr != CFW_CFG_SLOT0_ADDR && addr != CFW_CFG_SLOT1_ADDR) {
        return 0;
    }
    if (len == 0U || len > CFW_CFG_SECTOR_SIZE) {
        return 0;
    }
    return 1;
}

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static int record_load_valid(const cfw_cfg_record_t *rec, cfw_cfg_t *out_cfg, uint32_t *gen_out)
{
    if (rec->magic != CFW_CFG_MAGIC || rec->version != CFW_CFG_VERSION) {
        return 0;
    }
    uint16_t plen = rec->payload_len;
    if (plen != (uint16_t)sizeof(cfw_cfg_t) && plen != CFW_CFG_V1_LEGACY_LEN) {
        return 0;
    }
    const uint8_t *raw     = (const uint8_t *)rec;
    uint32_t       crc_off = (uint32_t)offsetof(cfw_cfg_record_t, cfg) + (uint32_t)plen;
    uint16_t       crc     = read_u16_le(&raw[crc_off]);
    uint16_t       crc_inv = read_u16_le(&raw[crc_off + 2U]);
    if ((uint16_t)(~crc) != crc_inv) {
        return 0;
    }
    if (chip_crc16(raw, crc_off) != crc) {
        return 0;
    }
    if (out_cfg != NULL) {
        if (plen == (uint16_t)sizeof(cfw_cfg_t)) {
            *out_cfg = rec->cfg;
        } else {
            /* Migrate legacy 2647B v1 record in place: preserve all existing settings
             * and initialize appended Switch SPI user calibration blocks to 0xFF. */
            memcpy(out_cfg, &rec->cfg, CFW_CFG_V1_LEGACY_LEN);
            memset(out_cfg->spi_stick_user, 0xFF, sizeof(out_cfg->spi_stick_user));
            memset(out_cfg->spi_imu_user,   0xFF, sizeof(out_cfg->spi_imu_user));
        }
    }
    if (gen_out != NULL) {
        *gen_out = rec->generation;
    }
    return 1;
}

static void populate_defaults(cfw_cfg_t *c, int keep_cal)
{
    uint8_t        saved_imu_valid   = c->imu_cal_valid;
    uint8_t        saved_stick_valid = c->stick_cal_valid;
    int16_t        saved_imu_off[6];
    hw_stick_cal_t saved_stick_cal   = c->stick_cal;
    uint8_t        saved_spi_stick[22];
    uint8_t        saved_spi_imu[26];
    memcpy(saved_imu_off, c->imu_off, sizeof(saved_imu_off));
    memcpy(saved_spi_stick, c->spi_stick_user, sizeof(saved_spi_stick));
    memcpy(saved_spi_imu, c->spi_imu_user, sizeof(saved_spi_imu));

    memset(c, 0, sizeof(*c));

    if (keep_cal) {
        c->imu_cal_valid   = saved_imu_valid;
        c->stick_cal_valid = saved_stick_valid;
        memcpy(c->imu_off, saved_imu_off, sizeof(saved_imu_off));
        c->stick_cal       = saved_stick_cal;
        memcpy(c->spi_stick_user, saved_spi_stick, sizeof(saved_spi_stick));
        memcpy(c->spi_imu_user, saved_spi_imu, sizeof(saved_spi_imu));
    } else {
        c->stick_cal.lx = (hw_axis_cal_t){ 750U, 2048U, 3250U };
        c->stick_cal.ly = (hw_axis_cal_t){ 750U, 2048U, 3250U };
        c->stick_cal.rx = (hw_axis_cal_t){ 750U, 2048U, 3250U };
        c->stick_cal.ry = (hw_axis_cal_t){ 750U, 2048U, 3250U };
        memset(c->spi_stick_user, 0xFF, sizeof(c->spi_stick_user));
        memset(c->spi_imu_user, 0xFF, sizeof(c->spi_imu_user));
    }

    /* System, Power & Rumble defaults (aligned with stock 0.22 / CHITU2HDDefConfig) */
    c->sleep_min        = 10U;
    c->dock_wake        = 1U;
    c->poll_rate_hz     = 1000U;
    c->vib_left_pct     = 66U;
    c->vib_right_pct    = 66U;
    c->pc_use_x360      = 0U;
    c->turbo_preset     = 1U; /* 8 Hz */
    c->stick_group_map[0]    = KR_KEY_DPAD;
    c->stick_group_map[1]    = KR_KEY_LSTICK;
    c->stick_group_map[2]    = KR_KEY_RSTICK;
    c->aisle_light_bright    = 100U;
    c->motion_axial_exchange = 0U;

    /* Stick & Trigger defaults (exact match to 0x77/08 live capture) */
    for (uint32_t s = 0U; s < 2U; s++) {
        c->stick[s].inner_dz  = 5U;
        c->stick[s].outer_max = 95U;
        c->stick[s].pt_cnt    = 3U;
        c->stick[s].pt_x[0]   = 20U; c->stick[s].pt_y[0] = 20U;
        c->stick[s].pt_x[1]   = 50U; c->stick[s].pt_y[1] = 50U;
        c->stick[s].pt_x[2]   = 80U; c->stick[s].pt_y[2] = 80U;

        c->trig[s].start      = 0U;
        c->trig[s].end        = 100U;
        c->trig[s].pt_cnt     = 2U;
        c->trig[s].pt_x[0]    = 30U; c->trig[s].pt_y[0]  = 30U;
        c->trig[s].pt_x[1]    = 60U; c->trig[s].pt_y[1]  = 60U;
        c->trig[s].quick_sw   = 2U;  /* 2 = OFF, 1 = Rapid ON */
    }

    /* Motion defaults */
    c->motion.sw_6axis   = 1U;
    c->motion.map_sw     = 0U;
    c->motion.sens       = 20U;
    c->motion.map_model  = 2U;
    c->motion.horiz_axis = 0U;
    c->motion.x_prop     = 50U;
    c->motion.y_prop     = 50U;
    c->motion.x_rev      = 1U;
    c->motion.y_rev      = 1U;
    c->motion.map_type   = 1U;
    c->motion.outer_dz   = 100U;
    c->motion.pt_x[0]    = 20U; c->motion.pt_y[0] = 20U;
    c->motion.pt_x[1]    = 50U; c->motion.pt_y[1] = 50U;
    c->motion.pt_x[2]    = 80U; c->motion.pt_y[2] = 80U;

    /* Lighting defaults */
    c->logo.sw            = 1U;
    c->logo.bright        = 80U;
    c->logo.speed         = 50U;
    c->logo.eff_type      = 0U;
    c->logo.custom_active = 0U; /* Use mode color until customized */
    for (uint32_t i = 0U; i < CFW_LOGO_COLOR_SLOTS; i++) {
        c->logo.rgb[i][0] = 0xFFU;
        c->logo.rgb[i][1] = 0xFFU;
        c->logo.rgb[i][2] = 0xFFU;
    }

    c->strip.sw       = 1U;
    c->strip.bright   = 20U;
    c->strip.speed    = 20U;
    c->strip.eff_type = 2U; /* Spectrum cycle */
    for (uint32_t i = 0U; i < CFW_STRIP_LED_SLOTS; i++) {
        c->strip.rgb[i][0] = 0xFFU;
        c->strip.rgb[i][1] = 0x00U;
        c->strip.rgb[i][2] = 0x00U;
    }
    memcpy(c->spi_colors, g_def_spi_6050, sizeof(g_def_spi_6050));

    /* Remap defaults (CHITU2HDDefConfig: GL->B, GR->A, M->unmapped, standard keys->identity) */
    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        uint8_t src = g_cfw_remap_key_order[i];
        c->remap[i].src_kr = src;
        if (src == KR_KEY_M1) {
            c->remap[i].grp_cnt         = 1U;
            c->remap[i].grp[0].type     = 0U;
            c->remap[i].grp[0].cnt      = 1U;
            c->remap[i].grp[0].codes[0] = KR_KEY_B;
        } else if (src == KR_KEY_M2) {
            c->remap[i].grp_cnt         = 1U;
            c->remap[i].grp[0].type     = 0U;
            c->remap[i].grp[0].cnt      = 1U;
            c->remap[i].grp[0].codes[0] = KR_KEY_A;
        } else if (src == KR_KEY_M3) {
            c->remap[i].grp_cnt         = 0U;
        } else {
            c->remap[i].grp_cnt         = 1U;
            c->remap[i].grp[0].type     = 0U;
            c->remap[i].grp[0].cnt      = 1U;
            c->remap[i].grp[0].codes[0] = src;
        }
    }

    /* Turbo defaults (all 20 keys OFF = 0x02, default rate 8 Hz) */
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        c->turbo[i].kr_key  = g_cfw_turbo_key_order[i];
        c->turbo[i].mode    = 2U; /* Off */
        c->turbo[i].rate_hz = 8U;
    }

    /* Macro slots (M1=0x01, M2=0x02, M3=0x03; default 800 ms loop interval) */
    c->macro[0].macro_kr       = KR_KEY_M1;
    c->macro[0].trigger_method = 1U;
    c->macro[0].cycle_ms       = 800U;
    c->macro[1].macro_kr       = KR_KEY_M2;
    c->macro[1].trigger_method = 1U;
    c->macro[1].cycle_ms       = 800U;
    c->macro[2].macro_kr       = KR_KEY_M3;
    c->macro[2].trigger_method = 1U; /* Press to trigger once (Play-to-End) */
    c->macro[2].cycle_ms       = 800U;
    /* Factory default M (M3) 5-step Switch one-key sleep macro:
     * HOME(200/600) -> DOWN(200/100) -> DOWN(200/100) -> RIGHT(200/100) -> A(200/100) */
    c->macro[2].enabled        = 1U;
    c->macro[2].step_count     = 5U;
    c->macro[2].steps[0] = (cfw_macro_step_t){ GP_BTN_HOME,                      200U, 600U };
    c->macro[2].steps[1] = (cfw_macro_step_t){ 0x02U << CFW_MMASK_DP_SHIFT,      200U, 100U };
    c->macro[2].steps[2] = (cfw_macro_step_t){ 0x02U << CFW_MMASK_DP_SHIFT,      200U, 100U };
    c->macro[2].steps[3] = (cfw_macro_step_t){ 0x08U << CFW_MMASK_DP_SHIFT,      200U, 100U };
    c->macro[2].steps[4] = (cfw_macro_step_t){ GP_BTN_A,                         200U, 100U };
}

int cfw_cfg_store_init(void)
{
    memset(&g_stats, 0, sizeof(g_stats));
    g_stats.active_slot  = 0xFFU;
    g_stats.record_bytes = (uint32_t)sizeof(cfw_cfg_record_t);
    g_dirty              = 0U;
    g_cfg_seq            = 0U;
    populate_defaults(&g_cfg, 0);

    if (norflash_init(NULL, NULL) != 0) {
        return -1;
    }

    uint32_t cap = 0U;
    (void)norflash_ioctl(NULL, JL_IOCTL_GET_CAPACITY, (uintptr_t)&cap);
    if (cap < 0x00100000U) {
        return -2;
    }
    g_stats.ready = 1U;

    uint32_t gen0 = 0U, gen1 = 0U;
    int v0 = 0, v1 = 0;

    memset(&g_io_rec, 0xFF, sizeof(g_io_rec));
    (void)norflash_origin_read((uint8_t *)&g_io_rec, CFW_CFG_SLOT0_ADDR,
                               (uint32_t)sizeof(cfw_cfg_record_t));
    v0 = record_load_valid(&g_io_rec, &g_cfg, &gen0);

    memset(&g_io_rec, 0xFF, sizeof(g_io_rec));
    (void)norflash_origin_read((uint8_t *)&g_io_rec, CFW_CFG_SLOT1_ADDR,
                               (uint32_t)sizeof(cfw_cfg_record_t));
    v1 = record_load_valid(&g_io_rec, v0 ? NULL : &g_cfg, &gen1);

    if (v0 && v1) {
        if ((int32_t)(gen1 - gen0) > 0) {
            (void)record_load_valid(&g_io_rec, &g_cfg, NULL);
            g_stats.active_slot       = 1U;
            g_stats.generation        = gen1;
        } else {
            g_stats.active_slot       = 0U;
            g_stats.generation        = gen0;
        }
        g_stats.loaded_from_flash = 1U;
    } else if (v0) {
        g_stats.active_slot       = 0U;
        g_stats.generation        = gen0;
        g_stats.loaded_from_flash = 1U;
    } else if (v1) {
        g_stats.active_slot       = 1U;
        g_stats.generation        = gen1;
        g_stats.loaded_from_flash = 1U;
    }

    return 0;
}

const cfw_cfg_t *cfw_cfg_get(void)
{
    return &g_cfg;
}

cfw_cfg_t *cfw_cfg_mut(void)
{
    return &g_cfg;
}

void cfw_cfg_mark_dirty(uint32_t now_ms)
{
    local_irq_disable();
    g_cfg_seq++;
    g_dirty    = 1U;
    g_dirty_ms = now_ms;
    local_irq_enable();
}

int cfw_cfg_flush_now(void)
{
    if (!g_stats.ready) {
        g_stats.save_err_cnt++;
        return -1;
    }

    uint8_t  next_slot = (g_stats.active_slot == 0U) ? 1U : 0U;
    uint32_t addr      = slot_to_addr(next_slot);
    uint32_t rec_len   = (uint32_t)sizeof(cfw_cfg_record_t);
    if (!addr_is_permitted(addr, rec_len)) {
        g_stats.save_err_cnt++;
        return -2;
    }

    memset(&g_io_rec, 0, sizeof(g_io_rec));
    g_io_rec.magic       = CFW_CFG_MAGIC;
    g_io_rec.version     = CFW_CFG_VERSION;
    g_io_rec.payload_len = (uint16_t)sizeof(cfw_cfg_t);
    g_io_rec.generation  = g_stats.generation + 1U;
    g_io_rec.flags       = 0U;
    local_irq_disable();
    uint32_t snap_seq    = g_cfg_seq;
    g_io_rec.cfg         = g_cfg;
    local_irq_enable();
    g_io_rec.crc16       = chip_crc16(&g_io_rec, (uint32_t)offsetof(cfw_cfg_record_t, crc16));
    g_io_rec.crc16_inv   = (uint16_t)(~g_io_rec.crc16);

    if (norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, (uintptr_t)addr) != 0) {
        g_stats.save_err_cnt++;
        return -3;
    }

    int wr = norflash_write(NULL, &g_io_rec, rec_len, addr);
    if (wr != (int)rec_len) {
        g_stats.save_err_cnt++;
        return -4;
    }

    /* Bit-exact 128B chunked readback verification (zero extra BSS scratch needed) */
    uint8_t        chk[128];
    const uint8_t *exp = (const uint8_t *)&g_io_rec;
    uint32_t       off = 0U;
    while (off < rec_len) {
        uint32_t n = (rec_len - off > sizeof(chk)) ? (uint32_t)sizeof(chk) : (rec_len - off);
        memset(chk, 0xAA, n);
        (void)norflash_origin_read(chk, addr + off, n);
        if (memcmp(&exp[off], chk, n) != 0) {
            g_stats.save_err_cnt++;
            return -5;
        }
        off += n;
    }

    local_irq_disable();
    g_stats.active_slot = next_slot;
    g_stats.generation  = g_io_rec.generation;
    if (g_cfg_seq == snap_seq) {
        g_dirty = 0U;
    }
    g_stats.save_ok_cnt++;
    local_irq_enable();
    return 0;
}

int cfw_cfg_flush_until_clean(void)
{
    for (uint32_t attempt = 0U; attempt < 4U; attempt++) {
        int rc = cfw_cfg_flush_now();
        if (rc != 0) {
            return rc;
        }
        if (!g_dirty) {
            return 0;
        }
    }
    return -5;
}

void cfw_cfg_poll(uint32_t now_ms)
{
    if (!g_dirty) {
        return;
    }
    if ((uint32_t)(now_ms - g_dirty_ms) < CFW_CFG_FLUSH_DELAY_MS) {
        return;
    }
    (void)cfw_cfg_flush_now();
}

void cfw_cfg_reset_defaults(int keep_calibration)
{
    populate_defaults(&g_cfg, keep_calibration);
    cfw_cfg_mark_dirty(br23_millis());
}

int cfw_cfg_erase_all(void)
{
    if (!g_stats.ready) {
        return -1;
    }
    int r0 = norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, (uintptr_t)CFW_CFG_SLOT0_ADDR);
    int r1 = norflash_ioctl(NULL, JL_IOCTL_ERASE_SECTOR, (uintptr_t)CFW_CFG_SLOT1_ADDR);
    populate_defaults(&g_cfg, 0);
    local_irq_disable();
    g_stats.active_slot       = 0xFFU;
    g_stats.loaded_from_flash = 0U;
    g_stats.generation        = 0U;
    g_dirty                   = 0U;
    g_cfg_seq                 = 0U;
    local_irq_enable();
    return (r0 == 0 && r1 == 0) ? 0 : -2;
}

void cfw_cfg_get_stats(cfw_cfg_stats_t *out)
{
    if (out != NULL) {
        *out       = g_stats;
        out->dirty = g_dirty;
    }
}

int cfw_cfg_find_remap_idx(uint8_t src_kr)
{
    for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
        if (g_cfg.remap[i].src_kr == src_kr) {
            return (int)i;
        }
    }
    return -1;
}

int cfw_cfg_find_turbo_idx(uint8_t kr_key)
{
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        if (g_cfg.turbo[i].kr_key == kr_key) {
            return (int)i;
        }
    }
    return -1;
}

int cfw_cfg_set_single_remap(uint8_t src_kr, uint8_t dst_kr)
{
    if (src_kr == KR_KEY_DPAD || src_kr == KR_KEY_LSTICK || src_kr == KR_KEY_RSTICK) {
        if (dst_kr == KR_KEY_DPAD || dst_kr == KR_KEY_LSTICK || dst_kr == KR_KEY_RSTICK) {
            uint32_t idx = (src_kr == KR_KEY_DPAD) ? 0U : ((src_kr == KR_KEY_LSTICK) ? 1U : 2U);
            g_cfg.stick_group_map[idx] = dst_kr;
            return 0;
        }
        return -1;
    }
    int idx = cfw_cfg_find_remap_idx(src_kr);
    if (idx < 0) {
        return -1;
    }
    memset(&g_cfg.remap[idx].grp, 0, sizeof(g_cfg.remap[idx].grp));
    if (dst_kr == KR_KEY_NONE) {
        g_cfg.remap[idx].grp_cnt = 0U;
    } else {
        g_cfg.remap[idx].grp_cnt         = 1U;
        g_cfg.remap[idx].grp[0].type     = 0U;
        g_cfg.remap[idx].grp[0].cnt      = 1U;
        g_cfg.remap[idx].grp[0].codes[0] = dst_kr;
    }
    return 0;
}

uint8_t cfw_cfg_get_single_remap(uint8_t src_kr)
{
    int idx = cfw_cfg_find_remap_idx(src_kr);
    if (idx < 0 || g_cfg.remap[idx].grp_cnt == 0U || g_cfg.remap[idx].grp[0].cnt == 0U) {
        return KR_KEY_NONE;
    }
    if (g_cfg.remap[idx].grp[0].type != 0U) {
        return KR_KEY_NONE;
    }
    return g_cfg.remap[idx].grp[0].codes[0];
}

uint32_t cfw_kr_to_gp_btn(uint8_t kr_code, uint8_t *dpad_mask_out)
{
    if (dpad_mask_out != NULL) {
        *dpad_mask_out = 0U;
    }
    /* D-pad mask bits: bit0=UP, bit1=DOWN, bit2=LEFT, bit3=RIGHT */
    switch (kr_code) {
    case KR_KEY_A:       return GP_BTN_A;
    case KR_KEY_B:       return GP_BTN_B;
    case KR_KEY_X:       return GP_BTN_X;
    case KR_KEY_Y:       return GP_BTN_Y;
    case KR_KEY_L:       return GP_BTN_L;
    case KR_KEY_R:       return GP_BTN_R;
    case KR_KEY_ZL:      return GP_BTN_ZL;
    case KR_KEY_ZR:      return GP_BTN_ZR;
    case KR_KEY_L3:      return GP_BTN_LS;
    case KR_KEY_R3:      return GP_BTN_RS;
    case KR_KEY_MINUS:   return GP_BTN_MINUS;
    case KR_KEY_PLUS:    return GP_BTN_PLUS;
    case KR_KEY_CAPTURE: return GP_BTN_CAPTURE;
    case KR_KEY_HOME:    return GP_BTN_HOME;
    case KR_KEY_M1:      return GP_BTN_M1;
    case KR_KEY_M2:      return GP_BTN_M2;
    case KR_KEY_M3:      return GP_BTN_M3;
    case KR_KEY_UP:      if (dpad_mask_out) *dpad_mask_out |= 0x01U; return 0U;
    case KR_KEY_DOWN:    if (dpad_mask_out) *dpad_mask_out |= 0x02U; return 0U;
    case KR_KEY_LEFT:    if (dpad_mask_out) *dpad_mask_out |= 0x04U; return 0U;
    case KR_KEY_RIGHT:   if (dpad_mask_out) *dpad_mask_out |= 0x08U; return 0U;
    case KR_KEY_DP_LU:   if (dpad_mask_out) *dpad_mask_out |= 0x05U; return 0U;
    case KR_KEY_DP_RU:   if (dpad_mask_out) *dpad_mask_out |= 0x09U; return 0U;
    case KR_KEY_DP_LD:   if (dpad_mask_out) *dpad_mask_out |= 0x06U; return 0U;
    case KR_KEY_DP_RD:   if (dpad_mask_out) *dpad_mask_out |= 0x0AU; return 0U;
    default:             return 0U;
    }
}
