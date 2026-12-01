/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * chitu-pro2-cfw: Open-Source Pro2-HD Firmware
 *
 * Physical Mode Selection (Pro2-HD Rear 3-Position Switch, 100% stock-aligned UX):
 *   - NS   (PA3) : Switch 1 Pro USB (057E:2009) / Classic EDR (0x58) + Concurrent Mobapad App BLE (0x59)
 *   - XBOX (PC3) : Xbox Series GIP USB (045E:0B12) +
 *                  [Standard Edition]  Classic BT Xbox (045E:02E0, 0x55) + Concurrent Mobapad App BLE (0x59)
 *                  [Xbox-BLE Edition]  Xbox Series BLE HOGP (045E:0B13, 0x54) (App BLE active on USB/NS)
 *   - OFF  (mid) : Unplugged -> P33 µA deep soft poweroff;
 *                  Plugged in -> Pure silent Off-Charge (USB detached, BT OFF, Red=charging / Off=full);
 *                  Hold Home 3.0s while plugged in at OFF -> Unlocks USB CDC Debug Console (1209:5242)
 *
 * Recovery & Safe Upgrade (Bank B Stock 0.22 untouchable):
 *   - Hold X + Y + Home (~2.0s) while plugged into USB -> cleanly enters BR23UBOOT1.00 (4c4a:2342)
 *   - Hands-free `uboot` (CDC) or `0x53 0x10 0x01 0x01` (BLE FF01 / USB HID 0x05) -> BR23UBOOT1.00
 */
#include <stdint.h>
#include <stddef.h>
#include "board_cfg.h"
#include "br23_irq.h"
#include "bt_ble_hogp.h"
#include "bt_ble_kr.h"
#include "bt_bond_store.h"
#include "bt_core.h"
#include "bt_edr_switch1.h"
#include "bt_edr_switch_wake.h"
#include "cfw_arb.h"
#include "cfw_cfg_store.h"
#include "cfw_input_engine.h"
#include "cfw_ota.h"
#include "cfw_version.h"
#include "gp_state.h"
#include "hw_dock.h"
#include "hw_haptics.h"
#include "hw_imu.h"
#include "hw_input.h"
#include "hw_led.h"
#include "hw_nfc.h"
#include "hw_nvram.h"
#include "hw_power.h"
#include "usb_core.h"
#include "usb_cdc.h"
#include "usb_xbox360.h"
#include "usb_xbox_gip.h"
#include "usb_switch1.h"

extern uint16_t chip_crc16(const void *ptr, uint32_t len);
extern void    *memcpy(void *dst, const void *src, size_t n);
extern void     os_time_dly(int time_tick);

extern void    wdt_close(void);
extern void    wdt_clear(void);
extern uint8_t p33_rx_1byte(uint16_t addr);
extern void    decode_data_by_user_key(uint16_t key, uint8_t *buff, uint16_t size,
                                       uint32_t dec_addr, uint8_t dec_len);

extern volatile uint32_t g_uboot_arg;

typedef enum {
    CFW_USB_OFF_CHARGE = 0,
    CFW_USB_CDC,
    CFW_USB_XBOX_GIP,
    CFW_USB_XBOX360,
    CFW_USB_SWITCH1,
} cfw_usb_mode_t;

static const uint8_t g_crc_vector[9] = {
    '1', '2', '3', '4', '5', '6', '7', '8', '9'
};
static const uint8_t g_lto_expected[16] = {
    0x43, 0x48, 0x49, 0x54, 0x55, 0x2D, 0x50, 0x52,
    0x4F, 0x32, 0x2D, 0x43, 0x46, 0x57, 0x00, 0x00
};

static char    g_fw_banner[] = "CHITU-PRO2-CFW:" BOARD_NAME ":v" CFW_VERSION_SEMVER;
static uint8_t g_lto_buf[16];

static volatile uint32_t g_cpu_mhz;
static volatile uint32_t g_lsb_hz;
static volatile uint16_t g_crc_result;
static volatile uint16_t g_banner_crc;

static gp_state_t      g_raw_state;
static gp_state_t      g_state;
static hw_input_raw_t  g_raw;
static hw_nvram_info_t g_nvram;
static hw_dock_t       g_dock;
static cfw_arb_t       g_arb;

static cfw_usb_mode_t  g_usb_mode         = CFW_USB_CDC;
static uint8_t         g_pc_use_x360      = 0U;
static uint8_t         g_cdc_ble_override = 0U;

static inline void set_leds(uint8_t mask4)
{
    hw_led_set_p4(mask4);
}

static inline void board_logo_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    hw_led_set_logo_rgb(r, g, b);
}

static void apply_mode_logo(cfw_usb_mode_t m)
{
    if (m == CFW_USB_OFF_CHARGE) {
        hw_led_set_logo_rgb(0x00U, 0x00U, 0x00U);
        return;
    }
    const cfw_cfg_t *cfg = cfw_cfg_get();
    if (m != CFW_USB_CDC && cfg->logo.custom_active) {
        uint8_t cidx = (cfg->logo.color_idx < CFW_LOGO_COLOR_SLOTS) ? cfg->logo.color_idx : 0U;
        uint8_t open = (cfg->logo.sw && cfg->logo.eff_type != 4U) ? 1U : 0U;
        uint8_t mode = (cfg->logo.eff_type == 1U) ? 1U : 0U;
        hw_led_apply_kr_effect(open, cfg->logo.bright, cfg->logo.speed, mode,
                               cfg->logo.rgb[cidx][0], cfg->logo.rgb[cidx][1], cfg->logo.rgb[cidx][2]);
        return;
    }
    switch (m) {
    case CFW_USB_XBOX360:  hw_led_set_logo_rgb(0x00U, 0xB0U, 0x00U); break;
    case CFW_USB_XBOX_GIP: hw_led_set_logo_rgb(0x40U, 0xB0U, 0x00U); break;
    case CFW_USB_SWITCH1:  hw_led_set_logo_rgb(0x00U, 0x30U, 0xF0U); break;
    default:               hw_led_set_logo_rgb(0xFFU, 0x48U, 0x00U); break;
    }
}

static void apply_runtime_cfg(void)
{
    const cfw_cfg_t *cfg = cfw_cfg_get();

    if (cfg->stick_cal_valid) {
        hw_stick_cal_t sc;
        memcpy(&sc, &cfg->stick_cal, sizeof(sc));
        hw_input_set_stick_cal(&sc);
    } else if (g_nvram.vm38_valid) {
        hw_input_set_stick_cal(&g_nvram.stick_cal);
    }

    if (cfg->imu_cal_valid) {
        int16_t ioff[6];
        memcpy(ioff, cfg->imu_off, sizeof(ioff));
        hw_imu_set_offsets(ioff);
    } else if (g_nvram.vm37_valid) {
        hw_imu_set_vm37_offsets(g_nvram.imu_off);
    }

    cfw_input_sync_hw_params();

    hw_haptics_set_lr_level(cfg->vib_left_pct, cfg->vib_right_pct);
    hw_power_set_sleep_min(cfg->sleep_min);
    usb_xbox_gip_set_poll_rate_hz(cfg->poll_rate_hz);
    usb_xbox360_set_poll_rate_hz(cfg->poll_rate_hz);
    bt_ble_kr_sync_from_cfg();

    usb_switch1_set_colors(cfg->spi_colors);
    bt_edr_switch1_set_colors(cfg->spi_colors);
    usb_switch1_set_user_cal(cfg->spi_stick_user, cfg->spi_imu_user);
    bt_edr_switch1_set_user_cal(cfg->spi_stick_user, cfg->spi_imu_user);

    if (cfg->logo.custom_active) {
        uint8_t cidx = (cfg->logo.color_idx < CFW_LOGO_COLOR_SLOTS) ? cfg->logo.color_idx : 0U;
        uint8_t open = (cfg->logo.sw && cfg->logo.eff_type != 4U) ? 1U : 0U;
        uint8_t mode = (cfg->logo.eff_type == 1U) ? 1U : 0U;
        hw_led_apply_kr_effect(open, cfg->logo.bright, cfg->logo.speed, mode,
                               cfg->logo.rgb[cidx][0], cfg->logo.rgb[cidx][1], cfg->logo.rgb[cidx][2]);
    } else {
        hw_led_clear_kr_override();
    }
}

static void flush_all_nv_stores(void)
{
    /* Stop accepting new BLE/USB kr/OTA writes BEFORE the final Flash flush so no setting
     * can be ACKed during any post-flush 20ms..250ms reset/CDC delay window and then lost. */
    bt_ble_kr_set_shutdown_freeze(1U);

    bt_bond_store_stats_t bs;
    bt_sdk_bond_get_stats(&bs);
    if (bs.dirty) {
        (void)bt_sdk_bond_flush_now();
    }
    cfw_cfg_stats_t cs;
    cfw_cfg_get_stats(&cs);
    if (cs.dirty) {
        (void)cfw_cfg_flush_until_clean();
    }
}

static void switch_usb_mode(cfw_usb_mode_t mode, int attach_usb)
{
#if !defined(BOARD_PRO2HD)
    attach_usb = 1;
#endif
    hw_haptics_stop();
    if (mode != CFW_USB_SWITCH1) {
        hw_nfc_power_down();
    }
    g_usb_mode = mode;
    apply_mode_logo(mode);
    cfw_arb_note_usb_attach(&g_arb, br23_millis(), attach_usb ? 1U : 0U,
                            (mode != CFW_USB_OFF_CHARGE && mode != CFW_USB_CDC) ? 1U : 0U);

    if (!attach_usb || mode == CFW_USB_OFF_CHARGE) {
        set_leds((mode == CFW_USB_OFF_CHARGE || mode == CFW_USB_CDC) ? 0x00U : 0x01U);
        usb_core_stop();
        return;
    }

    switch (mode) {
    case CFW_USB_XBOX_GIP:
        set_leds(0x01U);
        usb_core_start(usb_xbox_gip_profile());
        break;
    case CFW_USB_XBOX360:
        set_leds(0x01U);
        usb_core_start(usb_xbox360_profile());
        break;
    case CFW_USB_SWITCH1:
        set_leds(0x01U);
        usb_core_start(usb_switch1_profile());
        break;
    case CFW_USB_CDC:
        set_leds(0x00U);
        usb_cdc_init();
        break;
    default:
        set_leds(0x00U);
        usb_core_stop();
        break;
    }
}

static uint8_t current_xbox_poll_iv(void)
{
    return (g_usb_mode == CFW_USB_XBOX_GIP)
         ? usb_xbox_gip_get_poll_interval_ms()
         : usb_xbox360_get_poll_interval_ms();
}

static void maybe_reenum_xbox_usb(uint8_t vbus_stable, uint8_t prev_iv)
{
    uint8_t is_xbox = (g_usb_mode == CFW_USB_XBOX_GIP || g_usb_mode == CFW_USB_XBOX360) ? 1U : 0U;
    uint8_t new_iv  = current_xbox_poll_iv();
    if (cfw_arb_xbox_poll_needs_reenum(vbus_stable, is_xbox, prev_iv, new_iv)) {
        switch_usb_mode(g_usb_mode, 1);
    }
}

static cfw_usb_mode_t mode_from_switch(uint8_t sw, uint8_t cdc_unlocked)
{
#if defined(BOARD_PRO2HD)
    if (sw == MODE_SW_SWITCH) {
        return CFW_USB_SWITCH1;
    }
    if (sw == MODE_SW_PC_BT) {
        /* Default to Xbox 360 XInput (045E:028E, 1000 Hz): plug-and-play on Windows 10/11
         * (xusb22.sys requires no Microsoft Security Method 3 auth chip), Linux, macOS, Android.
         * Optional `mode gip` switches to 045E:0B12 for Linux/macOS Share button. */
        return g_pc_use_x360 ? CFW_USB_XBOX_GIP : CFW_USB_XBOX360;
    }
    return cdc_unlocked ? CFW_USB_CDC : CFW_USB_OFF_CHARGE;
#else
    (void)sw;
    (void)cdc_unlocked;
    return CFW_USB_CDC;
#endif
}

/* ---- Tiny Bare-Metal Formatting Helpers for USB CDC Console ---- */
static void cdc_put_hex(uint32_t val, uint8_t digits)
{
    static const char hex[] = "0123456789ABCDEF";
    char buf[10];
    if (digits > 8U) {
        digits = 8U;
    }
    for (uint8_t i = 0; i < digits; i++) {
        uint8_t shift = (uint8_t)((digits - 1U - i) * 4U);
        buf[i] = hex[(val >> shift) & 0x0FU];
    }
    buf[digits] = '\0';
    usb_cdc_puts(buf);
}

static void cdc_put_u32(uint32_t val)
{
    char buf[12];
    uint8_t n = 0U;
    if (val == 0U) {
        usb_cdc_putc('0');
        return;
    }
    while (val > 0U && n < 10U) {
        buf[n++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (n > 0U) {
        usb_cdc_putc(buf[--n]);
    }
}

static void cdc_put_i32(int32_t val)
{
    if (val < 0) {
        usb_cdc_putc('-');
        cdc_put_u32((uint32_t)(-(int64_t)val));
    } else {
        cdc_put_u32((uint32_t)val);
    }
}

static int str_eq(const char *a, const char *b)
{
    while (*a && *b) {
        if (*a != *b) {
            return 0;
        }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static int str_starts(const char *s, const char *prefix)
{
    while (*prefix) {
        if (*s++ != *prefix++) {
            return 0;
        }
    }
    return 1;
}

static uint32_t parse_hex_u32(const char *s, const char **end_out)
{
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
    }
    uint32_t v = 0U;
    while (*s) {
        char c = *s;
        uint32_t d;
        if (c >= '0' && c <= '9') {
            d = (uint32_t)(c - '0');
        } else if (c >= 'a' && c <= 'f') {
            d = (uint32_t)(c - 'a' + 10);
        } else if (c >= 'A' && c <= 'F') {
            d = (uint32_t)(c - 'A' + 10);
        } else {
            break;
        }
        v = (v << 4) | d;
        s++;
    }
    if (end_out) {
        *end_out = s;
    }
    return v;
}

static uint32_t parse_dec_u32_next(const char *s, const char **end_out)
{
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    uint32_t v = 0U;
    while (*s >= '0' && *s <= '9') {
        v = v * 10U + (uint32_t)(*s - '0');
        s++;
    }
    if (end_out != 0) {
        *end_out = s;
    }
    return v;
}

static uint32_t parse_dec_u32(const char *s)
{
    return parse_dec_u32_next(s, 0);
}

static const char *mode_switch_name(uint8_t m)
{
    if (m == MODE_SW_SWITCH) return "NS";
    if (m == MODE_SW_PC_BT)  return "PC/BT";
    return "OFF";
}

static const char *dpad_name(uint8_t d)
{
    static const char *const names[9] = {
        "N", "NE", "E", "SE", "S", "SW", "W", "NW", "-"
    };
    return (d <= 8U) ? names[d] : "?";
}

static void cdc_print_buttons(uint32_t btn)
{
    static const struct { uint32_t bit; const char *name; } map[] = {
        { GP_BTN_A, "A" },       { GP_BTN_B, "B" },       { GP_BTN_X, "X" },
        { GP_BTN_Y, "Y" },       { GP_BTN_L, "L" },       { GP_BTN_R, "R" },
        { GP_BTN_ZL, "ZL" },     { GP_BTN_ZR, "ZR" },     { GP_BTN_MINUS, "-" },
        { GP_BTN_PLUS, "+" },    { GP_BTN_LS, "LS" },     { GP_BTN_RS, "RS" },
        { GP_BTN_HOME, "HOME" }, { GP_BTN_CAPTURE, "CAP" },
        { GP_BTN_CFG, "CFG" },   { GP_BTN_M1, "GL" },     { GP_BTN_M2, "GR" },
        { GP_BTN_M3, "M" },
    };
    int any = 0;
    for (uint32_t i = 0; i < (sizeof(map) / sizeof(map[0])); i++) {
        if (btn & map[i].bit) {
            if (any) {
                usb_cdc_putc(' ');
            }
            usb_cdc_puts(map[i].name);
            any = 1;
        }
    }
    if (!any) {
        usb_cdc_puts("none");
    }
}

static void cdc_print_banner(void)
{
    usb_cdc_puts("\r\n=== CHITU-PRO2-CFW M3.4 (" BOARD_NAME ") ===\r\n");
    usb_cdc_puts("Commands: help | info | cfg [save|reset|erase] | cal [imu|stick <start|save|cancel>|reset]\r\n");
    usb_cdc_puts("          pwr [sleep <min>|sleepnow] | nvram | input | imu | i2cscan | nfc [scan|read|sim <on|off>|off]\r\n");
    usb_cdc_puts("          bt [start|adv <xbox|kr|off>|ble <disc|clear>|edr <pair|conn|reconn|off|disc>]\r\n");
    usb_cdc_puts("          bt [bond [save|clear]|adc|test|log [clear]] | ota\r\n");
    usb_cdc_puts("          dac | rumble <l|r|lr|sweep|stop|lvl> [hz] [pct] [ms]\r\n");
    usb_cdc_puts("          mode <gip|x360|ns|cdc|auto> | stream [ms] | stop | usblog [clear]\r\n");
    usb_cdc_puts("          gpio | led <0-f> | rgb <rr> <gg> <bb> | strip [auto|force|off] | dock [wake <on|off>]\r\n");
    usb_cdc_puts("          auto | uboot | reboot\r\n");
}

static void cdc_cmd_info(void)
{
    usb_cdc_stats_t st;
    hw_imu_info_t   imu;
    hw_power_info_t pw;
    cfw_cfg_stats_t cs;
    hw_nfc_info_t   nfc;
    usb_cdc_get_stats(&st);
    hw_imu_get_info(&imu);
    hw_nfc_get_info(&nfc);
    hw_power_get_info(&pw);
    cfw_cfg_get_stats(&cs);

#if CF_XBOX_BT_BLE
    usb_cdc_puts("Board     : " BOARD_NAME " (v" CFW_VERSION_STR " Xbox-Series-BLE Edition)\r\n");
#else
    usb_cdc_puts("Board     : " BOARD_NAME " (v" CFW_VERSION_STR " Standard Dual-BT Edition)\r\n");
#endif
    usb_cdc_puts("Uptime ms : "); cdc_put_u32(br23_millis());
    usb_cdc_puts(" (timer0_irq="); cdc_put_u32(br23_timer0_irq_count()); usb_cdc_puts(")\r\n");

    usb_cdc_puts("Power     : bat="); cdc_put_u32(pw.battery_pct);
    usb_cdc_puts("% ("); cdc_put_u32(pw.filt_vbat_mv);
    usb_cdc_puts("mV pb4="); cdc_put_u32(pw.pb4_mv);
    usb_cdc_puts("mV) vbus="); cdc_put_u32(pw.vbus_online);
    usb_cdc_puts(" chg="); cdc_put_u32(pw.charging);
    usb_cdc_puts(" full="); cdc_put_u32(pw.charge_full);
    usb_cdc_puts(" rst=0x"); cdc_put_hex(pw.reset_src, 2U);
    usb_cdc_puts(" wk=0x"); cdc_put_hex(pw.wkup_src, 2U); usb_cdc_puts("\r\n");

    usb_cdc_puts("Clock     : CPU="); cdc_put_u32(g_cpu_mhz);
    usb_cdc_puts("MHz LSB="); cdc_put_u32(g_lsb_hz / 1000000U); usb_cdc_puts("MHz\r\n");
    usb_cdc_puts("NVRAM     : MAC=");
    usb_cdc_puts(g_nvram.mac_valid ? g_nvram.mac_str : "INVALID");
    usb_cdc_puts(" VM37="); usb_cdc_puts(g_nvram.vm37_valid ? "OK" : "NO");
    usb_cdc_puts(" VM38="); usb_cdc_puts(g_nvram.vm38_valid ? "OK" : "NO");
    usb_cdc_puts(" VM92="); usb_cdc_puts(g_nvram.vm92_valid ? "OK" : "NO");
    usb_cdc_puts("\r\n");

    usb_cdc_puts("CfgFlash  : rdy="); cdc_put_u32(cs.ready);
    usb_cdc_puts(" load="); cdc_put_u32(cs.loaded_from_flash);
    usb_cdc_puts(" slot=");
    if (cs.active_slot <= 1U) cdc_put_u32(cs.active_slot);
    else usb_cdc_puts("-");
    usb_cdc_puts(" gen="); cdc_put_u32(cs.generation);
    usb_cdc_puts(" dirty="); cdc_put_u32(cs.dirty);
    usb_cdc_puts(" ok="); cdc_put_u32(cs.save_ok_cnt);
    usb_cdc_puts(" sz="); cdc_put_u32(cs.record_bytes); usb_cdc_puts("B\r\n");

    usb_cdc_puts("IMU       : "); usb_cdc_puts(imu.name);
    if (imu.detected) {
        usb_cdc_puts(" addr7=0x"); cdc_put_hex(imu.i2c_addr_7bit, 2U);
        usb_cdc_puts(" cal="); usb_cdc_puts(imu.cal_source == 2U ? "CFW" : (imu.cal_source == 1U ? "VM37_Z" : "NONE"));
        usb_cdc_puts(" ok="); cdc_put_u32(imu.ok_cnt);
        usb_cdc_puts(" err="); cdc_put_u32(imu.err_cnt);
    }
    usb_cdc_puts("\r\n");

    usb_cdc_puts("NFC RC522 : det="); cdc_put_u32(nfc.detected);
    usb_cdc_puts(" ver=0x"); cdc_put_hex(nfc.version_reg, 2U);
    usb_cdc_puts(" rf="); cdc_put_u32(nfc.rf_active);
    usb_cdc_puts(" sim="); cdc_put_u32(nfc.sim_enabled);
    usb_cdc_puts(" hits="); cdc_put_u32(nfc.tag_hit_cnt);
    usb_cdc_puts(" rd540="); cdc_put_u32(nfc.read540_ok_cnt); usb_cdc_puts("\r\n");

    usb_cdc_puts("Sticks    : valid="); cdc_put_u32(g_raw.stick_valid);
    usb_cdc_puts(" ok="); cdc_put_u32(g_raw.stick_ok_cnt);
    usb_cdc_puts(" err="); cdc_put_u32(g_raw.stick_err_cnt);
    usb_cdc_puts(" maxe="); cdc_put_u32(g_raw.stick_max_consec_err);
    usb_cdc_puts(" rsyn="); cdc_put_u32(g_raw.stick_resync_cnt);
    usb_cdc_puts(" sw="); usb_cdc_puts(mode_switch_name(g_raw.mode_switch));
    usb_cdc_puts(" pc_sub="); usb_cdc_puts(g_pc_use_x360 ? "gip" : "x360");
    usb_cdc_puts(" vbus="); cdc_put_u32(g_raw.vbus_present);
    usb_cdc_puts(" pa7="); cdc_put_u32(g_raw.scan_pa7_low_us);
    usb_cdc_puts("us irq="); cdc_put_u32(g_raw.scan_irq_off_us);
    usb_cdc_puts("us stk="); cdc_put_u32(g_raw.stick_irq_off_us); usb_cdc_puts("us\r\n");

    usb_cdc_puts("USB       : addr="); cdc_put_u32(st.dev_addr);
    usb_cdc_puts(" cfg="); cdc_put_u32(st.configured);
    usb_cdc_puts(" dtr="); cdc_put_u32(st.dtr);
    usb_cdc_puts(" irq="); cdc_put_u32(st.irq_count);
    usb_cdc_puts(" rst="); cdc_put_u32(st.reset_count);
    usb_cdc_puts(" setup="); cdc_put_u32(st.setup_count);
    usb_cdc_puts(" rx="); cdc_put_u32(st.rx_bytes);
    usb_cdc_puts(" tx="); cdc_put_u32(st.tx_bytes); usb_cdc_puts("\r\n");

    {
        hw_led_status_t ls;
        hw_led_get_status(&ls);
        const cfw_logo_cfg_t *lc = &cfw_cfg_get()->logo;
        usb_cdc_puts("LED       : tier="); cdc_put_u32(ls.active_tier);
        usb_cdc_puts(" rgb=("); cdc_put_hex(ls.cur_r, 2U);
        usb_cdc_putc(','); cdc_put_hex(ls.cur_g, 2U);
        usb_cdc_putc(','); cdc_put_hex(ls.cur_b, 2U);
        usb_cdc_puts(") p4=0x"); cdc_put_hex(ls.cur_p4_mask, 1U);
        usb_cdc_puts(" kr_ov="); cdc_put_u32(ls.kr_override);
        usb_cdc_puts(" cust="); cdc_put_u32(lc->custom_active);
        usb_cdc_puts(" man="); cdc_put_u32(ls.manual); usb_cdc_puts("\r\n");
    }
}

static void cdc_cmd_cfg(const char *arg)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (str_eq(arg, "save")) {
        int rc = cfw_cfg_flush_until_clean();
        cfw_cfg_stats_t cs;
        cfw_cfg_get_stats(&cs);
        usb_cdc_puts("Cfg save  : rc="); cdc_put_i32(rc);
        usb_cdc_puts(" slot="); cdc_put_u32(cs.active_slot);
        usb_cdc_puts(" gen="); cdc_put_u32(cs.generation); usb_cdc_puts("\r\n");
        return;
    }
    if (str_eq(arg, "reset-remap")) {
        cfw_cfg_t *mc = cfw_cfg_mut();
        for (uint32_t i = 0U; i < CFW_REMAP_SLOTS; i++) {
            uint8_t src = g_cfw_remap_key_order[i];
            mc->remap[i].src_kr = src;
            if (src == KR_KEY_M1) {
                mc->remap[i].grp_cnt = 1U;
                mc->remap[i].grp[0]  = (cfw_remap_grp_t){ 0U, 1U, { KR_KEY_B, 0U, 0U, 0U } };
            } else if (src == KR_KEY_M2) {
                mc->remap[i].grp_cnt = 1U;
                mc->remap[i].grp[0]  = (cfw_remap_grp_t){ 0U, 1U, { KR_KEY_A, 0U, 0U, 0U } };
            } else if (src == KR_KEY_M3) {
                mc->remap[i].grp_cnt = 0U;
            } else {
                mc->remap[i].grp_cnt = 1U;
                mc->remap[i].grp[0]  = (cfw_remap_grp_t){ 0U, 1U, { src, 0U, 0U, 0U } };
            }
        }
        int rc = cfw_cfg_flush_until_clean();
        usb_cdc_puts("Cfg remap : 20-key remap restored to defaults, flush rc=");
        cdc_put_i32(rc); usb_cdc_puts("\r\n");
        return;
    }
    if (str_eq(arg, "reset")) {
        cfw_cfg_reset_defaults(1);
        cfw_input_engine_reset_state();
        bt_ble_kr_reset_macro_rec_owner();
        g_pc_use_x360 = cfw_cfg_get()->pc_use_x360;
        apply_runtime_cfg();
        int rc = cfw_cfg_flush_until_clean();
        usb_cdc_puts("Cfg reset : defaults restored (cal preserved), flush rc=");
        cdc_put_i32(rc); usb_cdc_puts("\r\n");
        return;
    }
    if (str_eq(arg, "erase")) {
        int rc = cfw_cfg_erase_all();
        cfw_input_engine_reset_state();
        bt_ble_kr_reset_macro_rec_owner();
        g_pc_use_x360 = 0U;
        apply_runtime_cfg();
        usb_cdc_puts("Cfg erase : rc="); cdc_put_i32(rc);
        usb_cdc_puts(" (0x0F2000..0x0F3FFF erased, inherited Stock VM37/38)\r\n");
        return;
    }

    const cfw_cfg_t *cfg = cfw_cfg_get();
    cfw_cfg_stats_t  cs;
    cfw_cfg_get_stats(&cs);

    usb_cdc_puts("CfgStore  : rdy="); cdc_put_u32(cs.ready);
    usb_cdc_puts(" load="); cdc_put_u32(cs.loaded_from_flash);
    usb_cdc_puts(" slot=");
    if (cs.active_slot <= 1U) cdc_put_u32(cs.active_slot);
    else usb_cdc_puts("none");
    usb_cdc_puts(" gen="); cdc_put_u32(cs.generation);
    usb_cdc_puts(" dirty="); cdc_put_u32(cs.dirty);
    usb_cdc_puts(" ok="); cdc_put_u32(cs.save_ok_cnt);
    usb_cdc_puts(" err="); cdc_put_u32(cs.save_err_cnt);
    usb_cdc_puts(" ("); cdc_put_u32(cs.record_bytes); usb_cdc_puts("B @0x0F2000)\r\n");

    usb_cdc_puts("Calib     : imu="); usb_cdc_puts(cfg->imu_cal_valid ? "CFW" : "StockVM37");
    usb_cdc_puts(" stick="); usb_cdc_puts(cfg->stick_cal_valid ? "CFW" : "StockVM38");
    usb_cdc_puts("\r\n");

    usb_cdc_puts("Prefs     : sleep="); cdc_put_u32(cfg->sleep_min);
    usb_cdc_puts("m dock="); cdc_put_u32(cfg->dock_wake);
    usb_cdc_puts(" poll="); cdc_put_u32(cfg->poll_rate_hz);
    usb_cdc_puts("Hz vib=("); cdc_put_u32(cfg->vib_left_pct);
    usb_cdc_putc(','); cdc_put_u32(cfg->vib_right_pct);
    usb_cdc_puts("%) pc="); usb_cdc_puts(cfg->pc_use_x360 ? "gip" : "x360"); usb_cdc_puts("\r\n");

    usb_cdc_puts("Deadzone  : L=("); cdc_put_u32(cfg->stick[0].inner_dz);
    usb_cdc_puts(".."); cdc_put_u32(cfg->stick[0].outer_max);
    usb_cdc_puts("% z="); cdc_put_u32(cfg->stick[0].zero_dz);
    usb_cdc_puts(") R=("); cdc_put_u32(cfg->stick[1].inner_dz);
    usb_cdc_puts(".."); cdc_put_u32(cfg->stick[1].outer_max);
    usb_cdc_puts("% z="); cdc_put_u32(cfg->stick[1].zero_dz);
    usb_cdc_puts(") GL->0x"); cdc_put_hex(cfw_cfg_get_single_remap(KR_KEY_M1), 2U);
    usb_cdc_puts(" GR->0x"); cdc_put_hex(cfw_cfg_get_single_remap(KR_KEY_M2), 2U);
    usb_cdc_puts("\r\n");

    usb_cdc_puts("RemapStd  :");
    {
        uint32_t mod_cnt = 0U;
        for (uint32_t i = 0U; i < 17U; i++) {
            const cfw_remap_slot_t *rs = &cfg->remap[i];
            uint8_t exp = g_cfw_remap_key_order[i];
            int is_id = (rs->src_kr == exp && rs->grp_cnt == 1U
                         && rs->grp[0].type == 0U && rs->grp[0].cnt == 1U
                         && rs->grp[0].codes[0] == exp) ? 1 : 0;
            if (!is_id) {
                usb_cdc_puts(" 0x"); cdc_put_hex(exp, 2U); usb_cdc_puts("->0x");
                uint8_t dst = (rs->grp_cnt >= 1U && rs->grp[0].cnt >= 1U) ? rs->grp[0].codes[0] : 0U;
                cdc_put_hex(dst, 2U);
                mod_cnt++;
            }
        }
        if (mod_cnt == 0U) {
            usb_cdc_puts(" identity");
        }
        if (cfg->stick_group_map[0] != KR_KEY_DPAD
            || cfg->stick_group_map[1] != KR_KEY_LSTICK
            || cfg->stick_group_map[2] != KR_KEY_RSTICK) {
            usb_cdc_puts(" grp=(");
            cdc_put_hex(cfg->stick_group_map[0], 2U); usb_cdc_putc(',');
            cdc_put_hex(cfg->stick_group_map[1], 2U); usb_cdc_putc(',');
            cdc_put_hex(cfg->stick_group_map[2], 2U); usb_cdc_putc(')');
        }
        usb_cdc_puts("\r\n");
    }

    cfw_input_status_t is;
    cfw_input_get_status(&is);
    uint32_t tb_en = 0U;
    for (uint32_t i = 0U; i < CFW_TURBO_SLOTS; i++) {
        if (cfg->turbo[i].mode < 2U) tb_en++;
    }
    usb_cdc_puts("InputEng  : turbo_en="); cdc_put_u32(tb_en);
    usb_cdc_puts(" preset="); cdc_put_u32(cfg->turbo_preset);
    usb_cdc_puts(" macro_steps=(");
    cdc_put_u32(cfg->macro[0].enabled ? cfg->macro[0].step_count : 0U); usb_cdc_putc(',');
    cdc_put_u32(cfg->macro[1].enabled ? cfg->macro[1].step_count : 0U); usb_cdc_putc(',');
    cdc_put_u32(cfg->macro[2].enabled ? cfg->macro[2].step_count : 0U);
    usb_cdc_puts(") rec="); cdc_put_u32(is.macro_recording);
    usb_cdc_puts(" play=0x"); cdc_put_hex(is.macro_playing_mask, 1U);
    usb_cdc_puts(" gyro_map="); cdc_put_u32(is.motion_map_active);
    usb_cdc_puts("\r\n");

    uint8_t cidx = (cfg->logo.color_idx < CFW_LOGO_COLOR_SLOTS) ? cfg->logo.color_idx : 0U;
    usb_cdc_puts("LOGO Cfg  : custom="); cdc_put_u32(cfg->logo.custom_active);
    usb_cdc_puts(" sw="); cdc_put_u32(cfg->logo.sw);
    usb_cdc_puts(" br="); cdc_put_u32(cfg->logo.bright);
    usb_cdc_puts("% eff="); cdc_put_u32(cfg->logo.eff_type);
    usb_cdc_puts(" rgb=("); cdc_put_hex(cfg->logo.rgb[cidx][0], 2U);
    usb_cdc_putc(','); cdc_put_hex(cfg->logo.rgb[cidx][1], 2U);
    usb_cdc_putc(','); cdc_put_hex(cfg->logo.rgb[cidx][2], 2U); usb_cdc_puts(")\r\n");
}

static void cdc_cmd_cal(const char *arg, uint32_t now_ms)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (str_eq(arg, "imu")) {
        hw_imu_cal_start(now_ms);
        usb_cdc_puts("6-axis IMU self-calibration started (keep controller flat & still ~2.0s)...\r\n");
        return;
    }
    if (str_eq(arg, "stick start")) {
        hw_input_stick_cal_start();
        usb_cdc_puts("Stick calibration started: leave untouched ~0.2s, rotate both sticks full circle, then run 'cal stick save'.\r\n");
        return;
    }
    if (str_eq(arg, "stick save")) {
        hw_stick_cal_t new_cal;
        if (hw_input_stick_cal_finish(&new_cal)) {
            cfw_cfg_t *cfg = cfw_cfg_mut();
            cfg->stick_cal_valid = 1U;
            cfg->stick_cal       = new_cal;
            cfw_cfg_mark_dirty(now_ms);
            usb_cdc_puts("Stick calibration committed to CFW config!\r\n");
        } else {
            usb_cdc_puts("Stick calibration failed (not started or insufficient samples).\r\n");
        }
        return;
    }
    if (str_eq(arg, "stick cancel")) {
        hw_input_stick_cal_cancel();
        hw_imu_cal_cancel();
        usb_cdc_puts("Active calibration cancelled.\r\n");
        return;
    }
    if (str_eq(arg, "reset")) {
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->imu_cal_valid   = 0U;
        cfg->stick_cal_valid = 0U;
        cfw_cfg_mark_dirty(now_ms);
        apply_runtime_cfg();
        usb_cdc_puts("Cleared CFW user calibration; reverted cleanly to Stock VM37/VM38.\r\n");
        return;
    }

    hw_imu_info_t imu;
    hw_stick_cal_t sc;
    hw_imu_get_info(&imu);
    hw_input_get_stick_cal(&sc);
    usb_cdc_puts("Active IMU Bias : (");
    for (uint32_t i = 0U; i < 6U; i++) {
        if (i > 0U) usb_cdc_putc(',');
        cdc_put_i32(imu.off[i]);
    }
    usb_cdc_puts(") cal_active="); cdc_put_u32(imu.calibrating);
    usb_cdc_puts(" still="); cdc_put_u32(imu.cal_still_cnt); usb_cdc_puts("\r\n");

    usb_cdc_puts("Active Stick Cal: active="); cdc_put_u32(hw_input_stick_cal_is_active());
    usb_cdc_puts(" LX("); cdc_put_u32(sc.lx.min); usb_cdc_putc('/'); cdc_put_u32(sc.lx.center); usb_cdc_putc('/'); cdc_put_u32(sc.lx.max);
    usb_cdc_puts(") LY("); cdc_put_u32(sc.ly.min); usb_cdc_putc('/'); cdc_put_u32(sc.ly.center); usb_cdc_putc('/'); cdc_put_u32(sc.ly.max);
    usb_cdc_puts(") RX("); cdc_put_u32(sc.rx.min); usb_cdc_putc('/'); cdc_put_u32(sc.rx.center); usb_cdc_putc('/'); cdc_put_u32(sc.rx.max);
    usb_cdc_puts(") RY("); cdc_put_u32(sc.ry.min); usb_cdc_putc('/'); cdc_put_u32(sc.ry.center); usb_cdc_putc('/'); cdc_put_u32(sc.ry.max);
    usb_cdc_puts(")\r\n");
}

static void cdc_cmd_nvram(void)
{
    usb_cdc_puts("BootInfo  : sfc_base=0x"); cdc_put_hex(g_nvram.sfc_base_addr, 6U);
    usb_cdc_puts(" app_cpu=0x"); cdc_put_hex(g_nvram.app_cpu_addr, 8U);
    usb_cdc_puts(" flash="); cdc_put_u32(g_nvram.flash_size / 1024U); usb_cdc_puts("KB");
    usb_cdc_puts(" chip=0x"); cdc_put_hex(g_nvram.chip_id, 4U);
    usb_cdc_puts(" trim=0x"); cdc_put_hex(g_nvram.trim_value, 4U); usb_cdc_puts("\r\n");

    usb_cdc_puts("XIP Bank  : base=0x"); cdc_put_hex(g_nvram.bank_flash_base, 6U);
    usb_cdc_puts(" VM_active="); cdc_put_u32(g_nvram.vm_active); usb_cdc_puts("\r\n");

    usb_cdc_puts("key_mac   : ");
    if (g_nvram.mac_valid) {
        usb_cdc_puts(g_nvram.mac_str);
        usb_cdc_puts(" (crc=0x"); cdc_put_hex(g_nvram.mac_crc, 4U);
        usb_cdc_puts(" serial="); usb_cdc_puts(g_nvram.usb_serial); usb_cdc_puts(")\r\n");
    } else {
        usb_cdc_puts("NOT FOUND\r\n");
    }

    usb_cdc_puts("VM37 IMU  : ");
    if (g_nvram.vm37_valid) {
        usb_cdc_puts("@0x"); cdc_put_hex(g_nvram.vm37_flash_off, 6U);
        usb_cdc_puts(" off=(");
        for (uint32_t i = 0; i < 6U; i++) {
            if (i > 0U) usb_cdc_putc(',');
            cdc_put_i32(g_nvram.imu_off[i]);
        }
        usb_cdc_puts(")\r\n");
    } else {
        usb_cdc_puts("NOT FOUND\r\n");
    }

    usb_cdc_puts("VM38 Stick: ");
    if (g_nvram.vm38_valid) {
        usb_cdc_puts("@0x"); cdc_put_hex(g_nvram.vm38_flash_off, 6U); usb_cdc_puts("\r\n");
        const hw_axis_cal_t *ax[4] = {
            &g_nvram.stick_cal.lx, &g_nvram.stick_cal.ly,
            &g_nvram.stick_cal.rx, &g_nvram.stick_cal.ry
        };
        static const char *const aname[4] = { "  LX", "  LY", "  RX", "  RY" };
        for (uint32_t i = 0; i < 4U; i++) {
            usb_cdc_puts(aname[i]);
            usb_cdc_puts(" min="); cdc_put_u32(ax[i]->min);
            usb_cdc_puts(" cen="); cdc_put_u32(ax[i]->center);
            usb_cdc_puts(" max="); cdc_put_u32(ax[i]->max);
            usb_cdc_puts("\r\n");
        }
    } else {
        usb_cdc_puts("NOT FOUND\r\n");
    }

    usb_cdc_puts("VM92 DAC  : ");
    if (g_nvram.vm92_valid) {
        usb_cdc_puts("@0x"); cdc_put_hex(g_nvram.vm92_flash_off, 6U);
        usb_cdc_puts(" trimL="); cdc_put_i32(g_nvram.dac_trim_l);
        usb_cdc_puts(" trimR="); cdc_put_i32(g_nvram.dac_trim_r);
        usb_cdc_puts("\r\n");
    } else {
        usb_cdc_puts("NOT FOUND (default 0,0)\r\n");
    }
}

static void cdc_cmd_input(void)
{
    hw_input_scan_buttons(&g_raw_state, &g_raw);
    (void)hw_input_read_sticks(&g_raw_state, &g_raw);
    cfw_input_engine_tick(&g_raw_state, &g_state, br23_millis());

    usb_cdc_puts("RawBtns   : ["); cdc_print_buttons(g_raw_state.buttons);
    usb_cdc_puts("] -> Mapped: ["); cdc_print_buttons(g_state.buttons);
    usb_cdc_puts("] dpad="); usb_cdc_puts(dpad_name(g_state.dpad)); usb_cdc_puts("\r\n");

    usb_cdc_puts("RawScan   : low14=0x"); cdc_put_hex(g_raw.low14_mask, 4U);
    usb_cdc_puts(" high9=0x"); cdc_put_hex(g_raw.high9_mask, 3U);
    usb_cdc_puts(" sw="); usb_cdc_puts(mode_switch_name(g_raw.mode_switch));
    usb_cdc_puts(" vbus="); cdc_put_u32(g_raw.vbus_present);
    usb_cdc_puts(" pa0="); cdc_put_u32(g_raw.pa0_usb_vbus); usb_cdc_puts("\r\n");

    usb_cdc_puts("StickRaw  : valid="); cdc_put_u32(g_raw.stick_valid);
    usb_cdc_puts(" LX="); cdc_put_u32(g_raw.raw_lx);
    usb_cdc_puts(" LY="); cdc_put_u32(g_raw.raw_ly);
    usb_cdc_puts(" RX="); cdc_put_u32(g_raw.raw_rx);
    usb_cdc_puts(" RY="); cdc_put_u32(g_raw.raw_ry); usb_cdc_puts("\r\n");

    usb_cdc_puts("StickNorm : LX="); cdc_put_i32(g_state.lx);
    usb_cdc_puts(" LY="); cdc_put_i32(g_state.ly);
    usb_cdc_puts(" RX="); cdc_put_i32(g_state.rx);
    usb_cdc_puts(" RY="); cdc_put_i32(g_state.ry); usb_cdc_puts("\r\n");

    usb_cdc_puts("Frame13B  :");
    for (uint32_t i = 0; i < 13U; i++) {
        usb_cdc_putc(' ');
        cdc_put_hex(g_raw.stick_frame[i], 2U);
    }
    usb_cdc_puts("\r\n");
    if (g_raw.stick_err_cnt > 0U) {
        usb_cdc_puts("LastErr13B:");
        for (uint32_t i = 0; i < 13U; i++) {
            usb_cdc_putc(' ');
            cdc_put_hex(g_raw.stick_err_frame[i], 2U);
        }
        usb_cdc_puts("\r\n");
    }
}

static void cdc_cmd_imu(void)
{
    hw_imu_info_t imu;
    (void)hw_imu_read(&g_state.imu_ring[2]);
    hw_imu_get_info(&imu);

    usb_cdc_puts("IMU Chip  : "); usb_cdc_puts(imu.name);
    if (!imu.detected) {
        usb_cdc_puts(" (not detected; run 'i2cscan')\r\n");
        return;
    }
    usb_cdc_puts(" id="); cdc_put_u32(imu.chip_id);
    usb_cdc_puts(" addr7=0x"); cdc_put_hex(imu.i2c_addr_7bit, 2U);
    usb_cdc_puts(" who[0x"); cdc_put_hex(imu.who_reg, 2U);
    usb_cdc_puts("]=0x"); cdc_put_hex(imu.who_val, 2U);
    usb_cdc_puts(" cal="); usb_cdc_puts(imu.cal_source == 2U ? "CFW" : (imu.cal_source == 1U ? "VM37_Z" : "NONE"));
    usb_cdc_puts(" ok="); cdc_put_u32(imu.ok_cnt);
    usb_cdc_puts(" err="); cdc_put_u32(imu.err_cnt);
    usb_cdc_puts(" reinit="); cdc_put_u32(imu.reinit_cnt); usb_cdc_puts("\r\n");

    usb_cdc_puts("Raw Accel : ax="); cdc_put_i32(imu.raw_ax);
    usb_cdc_puts(" ay="); cdc_put_i32(imu.raw_ay);
    usb_cdc_puts(" az="); cdc_put_i32(imu.raw_az); usb_cdc_puts("\r\n");

    usb_cdc_puts("Raw Gyro  : gx="); cdc_put_i32(imu.raw_gx);
    usb_cdc_puts(" gy="); cdc_put_i32(imu.raw_gy);
    usb_cdc_puts(" gz="); cdc_put_i32(imu.raw_gz); usb_cdc_puts("\r\n");

    usb_cdc_puts("Bias Off  : (");
    for (uint32_t i = 0U; i < 6U; i++) {
        if (i > 0U) usb_cdc_putc(',');
        cdc_put_i32(imu.off[i]);
    }
    usb_cdc_puts(")\r\n");

    usb_cdc_puts("Cal Sample: A=("); cdc_put_i32(g_state.imu_ring[2].ax);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].ay);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].az);
    usb_cdc_puts(") G=("); cdc_put_i32(g_state.imu_ring[2].gx);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].gy);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].gz);
    usb_cdc_puts(")\r\n");
}

static void cdc_cmd_ota(void)
{
    cfw_ota_info_t oi;
    cfw_ota_get_info(&oi);
    usb_cdc_puts("OTA Guard : active_bank=0x"); cdc_put_hex(oi.active_bank_base, 6U);
    usb_cdc_puts(oi.active_bank_base == CFW_OTA_BANK_A_ENC_ADDR ? " (Bank A)" : " (Bank B/Dev)");
    usb_cdc_puts(" bankA_wr="); cdc_put_u32(oi.bank_a_writable);
    usb_cdc_puts(" bankB=LOCKED(0x07C000)\r\n");
    usb_cdc_puts("OTA State : st="); cdc_put_u32(oi.state);
    usb_cdc_puts(" err=0x"); cdc_put_hex(oi.last_err, 2U);
    usb_cdc_puts(" wr="); cdc_put_u32(oi.written_bytes);
    usb_cdc_putc('/'); cdc_put_u32(oi.total_bytes);
    usb_cdc_puts(" crc=0x"); cdc_put_hex(oi.expected_crc16, 4U);
    usb_cdc_puts(" seq="); cdc_put_u32(oi.committed_seq); usb_cdc_puts("\r\n");
}

static void cdc_cmd_nfc(const char *arg)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (str_eq(arg, "sim on")) {
        hw_nfc_set_virtual_tag(1, 0, 0);
        usb_cdc_puts("NFC virtual NTAG215 Amiibo tag -> ENABLED\r\n");
        return;
    }
    if (str_eq(arg, "sim off")) {
        hw_nfc_set_virtual_tag(0, 0, 0);
        usb_cdc_puts("NFC virtual NTAG215 Amiibo tag -> DISABLED\r\n");
        return;
    }
    if (str_eq(arg, "probe")) {
        (void)hw_nfc_init();
        /* fall through to print updated MFRC522 status */
    }
    if (str_eq(arg, "dump")) {
        uint8_t uid[HW_NFC_UID_LEN];
        (void)hw_nfc_poll_uid_keep_rf(uid); /* wake RF and leave active for register inspection */
        usb_cdc_puts("MFRC522 regs (RF ON):");
        static const uint8_t regs[] = {
            0x01U, 0x04U, 0x06U, 0x07U, 0x08U, 0x0AU, 0x0CU, 0x0DU, 0x0EU,
            0x11U, 0x12U, 0x13U, 0x14U, 0x15U, 0x16U, 0x17U, 0x18U, 0x19U,
            0x1FU, 0x24U, 0x26U, 0x27U, 0x28U, 0x29U, 0x2AU, 0x2BU, 0x2DU, 0x37U
        };
        for (uint32_t i = 0U; i < sizeof(regs); i++) {
            if ((i & 7U) == 0U) usb_cdc_puts("\r\n ");
            usb_cdc_puts(" "); cdc_put_hex(regs[i], 2U);
            usb_cdc_putc('='); cdc_put_hex(hw_nfc_read_reg(regs[i]), 2U);
        }
        usb_cdc_puts("\r\n");
        hw_nfc_power_down();
        return;
    }
    if (str_eq(arg, "watch")) {
        uint8_t uid[HW_NFC_UID_LEN];
        int found = 0;
        uint32_t t0 = br23_millis();
        for (uint32_t k = 0U; k < 60U; k++) {
            if (hw_nfc_poll_uid_keep_rf(uid)) {
                found = 1;
                break;
            }
            br23_delay_ms(50U);
        }
        if (found) {
            usb_cdc_puts("NFC WATCH HIT ("); cdc_put_u32(br23_millis() - t0);
            usb_cdc_puts("ms) UID:");
            for (uint32_t i = 0U; i < HW_NFC_UID_LEN; i++) {
                usb_cdc_putc(' ');
                cdc_put_hex(uid[i], 2U);
            }
            usb_cdc_puts("\r\n");
        } else {
            hw_nfc_info_t nf;
            hw_nfc_get_info(&nf);
            usb_cdc_puts("NFC watch timeout 3s (st="); cdc_put_u32(nf.last_stage);
            usb_cdc_puts(" cmd=0x"); cdc_put_hex(nf.last_cmd_rb, 2U);
            usb_cdc_puts(" txc=0x"); cdc_put_hex(nf.last_txc_rb, 2U);
            usb_cdc_puts(" irq=0x"); cdc_put_hex(nf.last_irq, 2U);
            usb_cdc_puts(" err=0x"); cdc_put_hex(nf.last_err, 2U);
            usb_cdc_puts(" fifo="); cdc_put_u32(nf.last_fifo);
            usb_cdc_puts(" atqa="); cdc_put_hex(nf.last_atqa[0], 2U);
            cdc_put_hex(nf.last_atqa[1], 2U);
            usb_cdc_puts(")\r\n");
        }
        hw_nfc_power_down();
        return;
    }
    if (str_eq(arg, "off")) {
        hw_nfc_power_down();
        usb_cdc_puts("MFRC522 RF antenna powered down.\r\n");
        return;
    }
    if (str_eq(arg, "scan")) {
        uint8_t uid[HW_NFC_UID_LEN];
        if (hw_nfc_poll_uid(uid)) {
            usb_cdc_puts("NFC Tag UID:");
            for (uint32_t i = 0U; i < HW_NFC_UID_LEN; i++) {
                usb_cdc_putc(' ');
                cdc_put_hex(uid[i], 2U);
            }
            usb_cdc_puts("\r\n");
        } else {
            hw_nfc_info_t nf;
            hw_nfc_get_info(&nf);
            usb_cdc_puts("NFC scan: no tag (st="); cdc_put_u32(nf.last_stage);
            usb_cdc_puts(" cmd=0x"); cdc_put_hex(nf.last_cmd_rb, 2U);
            usb_cdc_puts(" txc=0x"); cdc_put_hex(nf.last_txc_rb, 2U);
            usb_cdc_puts(" irq=0x"); cdc_put_hex(nf.last_irq, 2U);
            usb_cdc_puts(" err=0x"); cdc_put_hex(nf.last_err, 2U);
            usb_cdc_puts(" fifo="); cdc_put_u32(nf.last_fifo);
            usb_cdc_puts(" atqa="); cdc_put_hex(nf.last_atqa[0], 2U);
            cdc_put_hex(nf.last_atqa[1], 2U);
            usb_cdc_puts(")\r\n");
        }
        hw_nfc_power_down();
        return;
    }
    if (str_eq(arg, "read")) {
        static uint8_t uid[HW_NFC_UID_LEN];
        static uint8_t sig[HW_NFC_SIG_LEN];
        static uint8_t img[HW_NFC_NTAG215_BYTES];
        if (hw_nfc_read_ntag215(uid, sig, img)) {
            uint16_t crc = chip_crc16(img, HW_NFC_NTAG215_BYTES);
            usb_cdc_puts("NTAG215 540B OK! UID=");
            for (uint32_t i = 0U; i < HW_NFC_UID_LEN; i++) {
                cdc_put_hex(uid[i], 2U);
            }
            usb_cdc_puts(" crc16=0x"); cdc_put_hex(crc, 4U);
            usb_cdc_puts(" CC=");
            for (uint32_t i = 12U; i < 16U; i++) {
                cdc_put_hex(img[i], 2U);
            }
            usb_cdc_puts(" model=");
            for (uint32_t i = 84U; i < 92U; i++) {
                cdc_put_hex(img[i], 2U);
            }
            {
                hw_nfc_info_t nf;
                hw_nfc_get_info(&nf);
                usb_cdc_puts(" auth="); cdc_put_u32(nf.last_auth_ok);
                usb_cdc_puts(" sig("); cdc_put_u32(nf.last_sig_len); usb_cdc_puts(")=");
                for (uint32_t i = 0U; i < 4U; i++) {
                    cdc_put_hex(sig[i], 2U);
                }
            }
            usb_cdc_puts("\r\n");
        } else {
            hw_nfc_info_t nf;
            hw_nfc_get_info(&nf);
            usb_cdc_puts("NTAG215 read failed (st="); cdc_put_u32(nf.last_stage);
            usb_cdc_puts(" irq=0x"); cdc_put_hex(nf.last_irq, 2U);
            usb_cdc_puts(" err=0x"); cdc_put_hex(nf.last_err, 2U);
            usb_cdc_puts(" fifo="); cdc_put_u32(nf.last_fifo);
            usb_cdc_puts(")\r\n");
        }
        hw_nfc_power_down();
        return;
    }

    hw_nfc_info_t nf;
    hw_nfc_get_info(&nf);
    usb_cdc_puts("MFRC522   : detected="); cdc_put_u32(nf.detected);
    usb_cdc_puts(" ver=0x"); cdc_put_hex(nf.version_reg, 2U);
    usb_cdc_puts(" tmod=0x"); cdc_put_hex(nf.last_tmod, 2U);
    usb_cdc_puts(" det_ms="); cdc_put_u32(nf.detect_ms);
    usb_cdc_puts(" probes="); cdc_put_u32(nf.probe_cnt);
    usb_cdc_puts(" rf="); cdc_put_u32(nf.rf_active);
    usb_cdc_puts(" sim="); cdc_put_u32(nf.sim_enabled);
    usb_cdc_puts(" bus="); cdc_put_u32((uint32_t)hw_shared_bus_owner()); usb_cdc_puts("\r\n");
    usb_cdc_puts("Counters  : polls="); cdc_put_u32(nf.poll_cnt);
    usb_cdc_puts(" hits="); cdc_put_u32(nf.tag_hit_cnt);
    usb_cdc_puts(" rd540="); cdc_put_u32(nf.read540_ok_cnt);
    usb_cdc_puts(" wr="); cdc_put_u32(nf.write_ok_cnt);
    usb_cdc_puts(" err="); cdc_put_u32(nf.spi_err_cnt); usb_cdc_puts("\r\n");
}

static void cdc_cmd_i2cscan(void)
{
    uint8_t addrs[16];
    uint32_t n = hw_imu_i2c_scan(addrs, 16U);
    usb_cdc_puts("I2C(PB7/PB9) found "); cdc_put_u32(n); usb_cdc_puts(" dev(s):");
    for (uint32_t i = 0; i < n && i < 16U; i++) {
        uint8_t r00 = 0U, r0f = 0U, r75 = 0U;
        (void)hw_imu_i2c_read_reg(addrs[i], 0x00U, &r00);
        (void)hw_imu_i2c_read_reg(addrs[i], 0x0FU, &r0f);
        (void)hw_imu_i2c_read_reg(addrs[i], 0x75U, &r75);
        usb_cdc_puts("\r\n  0x"); cdc_put_hex(addrs[i], 2U);
        usb_cdc_puts(" (w=0x"); cdc_put_hex((uint32_t)addrs[i] << 1, 2U);
        usb_cdc_puts(") r00=0x"); cdc_put_hex(r00, 2U);
        usb_cdc_puts(" r0F=0x"); cdc_put_hex(r0f, 2U);
        usb_cdc_puts(" r75=0x"); cdc_put_hex(r75, 2U);
    }
    usb_cdc_puts("\r\n");
}

static void cdc_put_mac(const uint8_t mac[6])
{
    for (uint32_t i = 0U; i < 6U; i++) {
        if (i > 0U) usb_cdc_putc(':');
        cdc_put_hex(mac[i], 2U);
    }
}

static void cdc_cmd_bt(const char *arg)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (str_eq(arg, "adc")) {
        bt_sdk_adc_diag_t d;
        bt_sdk_adc_diag(&d);
        usb_cdc_puts("ADC VBG   : res="); cdc_put_u32(d.vbg_res);
        usb_cdc_puts(" con=0x"); cdc_put_hex(d.vbg_con, 4U);
        usb_cdc_puts(" loops="); cdc_put_u32(d.vbg_loops);
        usb_cdc_puts(" trim=0x"); cdc_put_hex(d.vbg_trim, 2U); usb_cdc_puts("\r\n");
        usb_cdc_puts("ADC VBAT  : res="); cdc_put_u32(d.vbat_res);
        usb_cdc_puts(" con=0x"); cdc_put_hex(d.vbat_con, 4U);
        usb_cdc_puts(" loops="); cdc_put_u32(d.vbat_loops);
        usb_cdc_puts(" mv="); cdc_put_u32(d.vbat_mv); usb_cdc_puts("\r\n");
        usb_cdc_puts("ADC BT    : res="); cdc_put_u32(d.bt_res);
        usb_cdc_puts(" con=0x"); cdc_put_hex(d.bt_con, 4U);
        usb_cdc_puts(" loops="); cdc_put_u32(d.bt_loops);
        usb_cdc_puts(" mv="); cdc_put_u32(d.bt_mv); usb_cdc_puts("\r\n");
        usb_cdc_puts("ADC PB4   : res="); cdc_put_u32(d.pb4_res);
        usb_cdc_puts(" mv="); cdc_put_u32(d.pb4_mv);
        usb_cdc_puts(" (x2="); cdc_put_u32(d.pb4_mv * 2U); usb_cdc_puts("mV)\r\n");
        return;
    }
    if (str_eq(arg, "start")) {
        bt_core_status_t cur;
        bt_core_get_status(&cur);
        if (cur.started) {
            usb_cdc_puts("BT stack already started.\r\n");
            return;
        }
        (void)bt_sdk_bond_init();
        usb_cdc_puts("Launching Dual-Mode BT stack (async)...\r\n");
        usb_cdc_flush(40U);
        bt_core_start_async(g_nvram.mac_valid ? g_nvram.mac_le : 0);
        return;
    }
    if (str_eq(arg, "test")) {
        uint32_t j0 = bt_sdk_jiffies();
        uint32_t t0 = br23_millis();
        bt_sdk_delay_ticks(5);
        uint32_t j1 = bt_sdk_jiffies();
        uint32_t t1 = br23_millis();
        usb_cdc_puts("RTOS test : dly(5) jiffies="); cdc_put_u32(j0);
        usb_cdc_puts("->"); cdc_put_u32(j1);
        usb_cdc_puts(" ms="); cdc_put_u32(t0);
        usb_cdc_puts("->"); cdc_put_u32(t1);
        usb_cdc_puts(" icfg=0x"); cdc_put_hex(bt_sdk_icfg(), 8U);
        usb_cdc_puts(" vec60=0x"); cdc_put_hex(bt_sdk_irq_vec(60U), 8U);
        usb_cdc_puts("\r\n");
        return;
    }
    if (str_eq(arg, "log")) {
        static char buf[1024];
        uint32_t n = bt_sdk_log_read(buf, sizeof(buf) - 1U);
        buf[n] = '\0';
        usb_cdc_puts("--- SDK BT Log ("); cdc_put_u32(n); usb_cdc_puts(" B) ---\r\n");
        for (uint32_t i = 0U; i < n; i++) {
            if (buf[i] == '\n') usb_cdc_putc('\r');
            usb_cdc_putc(buf[i]);
            if ((i & 31U) == 31U) {
                usb_cdc_flush(20U);
            }
        }
        usb_cdc_puts("\r\n--- end ---\r\n");
        return;
    }
    if (str_eq(arg, "log clear")) {
        bt_sdk_log_clear();
        bt_edr_trace_clear();
        usb_cdc_puts("BT SDK log & trace cleared.\r\n");
        return;
    }
    if (str_eq(arg, "trace clear")) {
        bt_edr_trace_clear();
        usb_cdc_puts("BT EDR trace cleared\r\n");
        return;
    }
    if (str_eq(arg, "trace")) {
        static bt_edr_trace_ev_t evs[24];
        uint32_t n = bt_edr_trace_read(evs, 24U);
        usb_cdc_puts("--- BT EDR Trace ("); cdc_put_u32(n); usb_cdc_puts(") ---\r\n");
        for (uint32_t i = 0U; i < n; i++) {
            static const char *const tn[8] = { "?", "CON", "HCI", "MSG", "RX ", "TXR", "TXF", "WAK" };
            cdc_put_u32(evs[i].ms); usb_cdc_puts("ms ");
            usb_cdc_puts((evs[i].tag < 8U) ? tn[evs[i].tag] : "?");
            usb_cdc_puts(" a=0x"); cdc_put_hex(evs[i].a, 2U);
            usb_cdc_puts(" b=0x"); cdc_put_hex(evs[i].b, 4U);
            usb_cdc_puts(" [");
            for (uint32_t j = 0U; j < evs[i].len; j++) {
                if (j > 0U) usb_cdc_putc(' ');
                cdc_put_hex(evs[i].data[j], 2U);
            }
            usb_cdc_puts("]\r\n");
            usb_cdc_flush(20U);
        }
        usb_cdc_puts("--- end ---\r\n");
        return;
    }
#if CF_XBOX_BT_BLE
    if (str_eq(arg, "adv xbox")) {
        g_cdc_ble_override = 1U;
        bt_core_set_ble_mode(BT_BLE_MODE_XBOX_HOGP);
        usb_cdc_puts("BLE adv -> Xbox Wireless Controller (0x54)\r\n");
        return;
    }
#endif
    if (str_eq(arg, "adv kr")) {
        g_cdc_ble_override = 1U;
        bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
        usb_cdc_puts("BLE adv -> Mobapad-Pro2-HD (0x59)\r\n");
        return;
    }
    if (str_eq(arg, "adv off")) {
        g_cdc_ble_override = 1U;
        bt_core_set_ble_mode(BT_BLE_MODE_OFF);
        usb_cdc_puts("BLE adv -> OFF\r\n");
        return;
    }
    if (str_eq(arg, "edr xbox")) {
        bt_core_set_edr_profile(BT_EDR_PROF_XBOX);
        usb_cdc_puts("Classic EDR -> Xbox Wireless Controller (0x55, 045E:02E0)\r\n");
        return;
    }
    if (str_eq(arg, "edr ns")) {
        bt_core_set_edr_profile(BT_EDR_PROF_SWITCH1);
        usb_cdc_puts("Classic EDR -> Switch 1 Pro (0x58, 057E:2009)\r\n");
        return;
    }
    if (str_eq(arg, "edr pair")) {
        bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
        usb_cdc_puts("Classic EDR -> PAIRING (discoverable+connectable)\r\n");
        return;
    }
    if (str_eq(arg, "edr conn")) {
        bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
        usb_cdc_puts("Classic EDR -> Switch 1 Pro CONNECTABLE\r\n");
        return;
    }
    if (str_eq(arg, "edr off")) {
        bt_core_set_edr_mode(BT_EDR_MODE_OFF);
        usb_cdc_puts("Classic EDR -> OFF\r\n");
        return;
    }
    if (str_eq(arg, "edr disc")) {
        extern uint16_t lmp_private_handler_for_remote_addr(uint8_t *addr, int link_type);
        extern int lmp_hci_disconnect(uint16_t handle, uint8_t reason);
        uint8_t peer[6];
        if (bt_bond_store_get_last_edr_ex(0U, peer)) {
            uint16_t h = lmp_private_handler_for_remote_addr(peer, 1);
            if (h != 0U && h != 0xFFFFU) {
                (void)lmp_hci_disconnect(h, 0x13U);
            }
        }
        bt_core_edr_disconnect();
        usb_cdc_puts("Classic EDR -> Disconnect requested\r\n");
        return;
    }
    if (str_eq(arg, "edr reconn")) {
        int rc = bt_core_edr_reconnect();
        if (rc == 0) {
            usb_cdc_puts("Classic EDR -> Active reconnect (paging bonded host)\r\n");
        } else {
            usb_cdc_puts("Classic EDR -> Reconnect unavailable (no bonded host or stack not ready)\r\n");
        }
        return;
    }
    if (str_eq(arg, "wake")) {
        bt_core_status_t wst;
        bt_core_get_status(&wst);
        if (wst.edr_mode == BT_EDR_MODE_OFF) {
            bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
        }
        int rc = bt_core_edr_wake_switch(BT_SW_WAKE_DEFAULT_MS);
        if (rc == 0) {
            usb_cdc_puts("Switch 1 -> Sleep remote wake burst started (3200 ms)\r\n");
        } else {
            usb_cdc_puts("Switch 1 -> Wake unavailable (rc="); cdc_put_i32(rc); usb_cdc_puts(")\r\n");
        }
        return;
    }
    if (str_eq(arg, "ble disc")) {
        bt_core_ble_disconnect();
        usb_cdc_puts("BLE -> Disconnect requested\r\n");
        return;
    }
    if (str_eq(arg, "ble clear")) {
        bt_core_ble_clear_bonds();
        usb_cdc_puts("BLE -> Bond list cleared\r\n");
        return;
    }
    if (str_eq(arg, "bond")) {
        (void)bt_sdk_bond_init();
        bt_bond_store_stats_t bs;
        bt_sdk_bond_get_stats(&bs);
        usb_cdc_puts("BondStore : ready="); cdc_put_u32(bs.ready);
        usb_cdc_puts(" loaded="); cdc_put_u32(bs.loaded_from_flash);
        usb_cdc_puts(" slot=");
        if (bs.active_slot <= 1U) cdc_put_u32(bs.active_slot);
        else usb_cdc_puts("none");
        usb_cdc_puts(" gen="); cdc_put_u32(bs.generation);
        usb_cdc_puts(" used="); cdc_put_u32(bs.used_slots);
        usb_cdc_puts(" dirty="); cdc_put_u32(bs.dirty);
        usb_cdc_puts(" ok="); cdc_put_u32(bs.save_ok_cnt);
        usb_cdc_puts(" err="); cdc_put_u32(bs.save_err_cnt);
        usb_cdc_puts(" cap="); cdc_put_u32(bs.flash_capacity / 1024U); usb_cdc_puts("KB\r\n");
        usb_cdc_puts("Last NS   : ");
        if (bs.last_edr_valid) {
            cdc_put_mac(bs.last_edr_mac);
            usb_cdc_puts("\r\n");
        } else {
            usb_cdc_puts("none\r\n");
        }
        usb_cdc_puts("Last Xbox : ");
        if (bs.last_xbox_edr_valid) {
            cdc_put_mac(bs.last_xbox_edr_mac);
            usb_cdc_puts("\r\n");
        } else {
            usb_cdc_puts("none\r\n");
        }
        return;
    }
    if (str_eq(arg, "bond save")) {
        (void)bt_sdk_bond_init();
        int rc = bt_sdk_bond_flush_now();
        bt_bond_store_stats_t bs;
        bt_sdk_bond_get_stats(&bs);
        usb_cdc_puts("Bond save : rc="); cdc_put_i32(rc);
        usb_cdc_puts(" slot="); cdc_put_u32(bs.active_slot);
        usb_cdc_puts(" gen="); cdc_put_u32(bs.generation);
        usb_cdc_puts(" used="); cdc_put_u32(bs.used_slots); usb_cdc_puts("\r\n");
        return;
    }
    if (str_eq(arg, "bond clear")) {
        (void)bt_sdk_bond_init();
        bt_core_ble_disconnect();
        bt_core_edr_disconnect();
        bt_core_ble_clear_bonds();
        int rc = bt_sdk_bond_clear_all();
        usb_cdc_puts("Bond clear: rc="); cdc_put_i32(rc); usb_cdc_puts(" (0x0F0000..0x0F1FFF erased)\r\n");
        return;
    }

    bt_core_status_t st;
    bt_core_get_status(&st);
    usb_cdc_puts("BT Stack  : started="); cdc_put_u32(st.started);
    usb_cdc_puts(" init_ok="); cdc_put_u32(st.init_ok);
    usb_cdc_puts(" (at "); cdc_put_u32(st.init_ok_ms); usb_cdc_puts("ms)");
    usb_cdc_puts(" ev="); cdc_put_u32(st.event_cnt);
    usb_cdc_puts(" ble_pkt="); cdc_put_u32(st.ble_pkt_cnt); usb_cdc_puts("\r\n");

    usb_cdc_puts("BLE State : mode=");
    if (st.ble_mode == BT_BLE_MODE_XBOX_HOGP) usb_cdc_puts("xbox");
    else if (st.ble_mode == BT_BLE_MODE_MOBAPAD_KR) usb_cdc_puts("kr");
    else usb_cdc_puts("off");
    usb_cdc_puts(" adv="); cdc_put_u32(st.ble_adv_on);
    usb_cdc_puts(" conn=0x"); cdc_put_hex(st.ble_conn_handle, 4U);
    usb_cdc_puts(" intv="); cdc_put_u32(st.ble_conn_interval);
    usb_cdc_puts(" enc="); cdc_put_u32(st.ble_encrypted);
    usb_cdc_puts(" edr_p="); usb_cdc_puts(st.edr_profile ? "xbox" : "ns");
    usb_cdc_puts(" edr_m="); cdc_put_u32(st.edr_mode);
    usb_cdc_puts(" edr="); cdc_put_u32(st.edr_connected); usb_cdc_puts("\r\n");
    {
        bt_edr_switch_wake_stats_t ws;
        bt_edr_switch_wake_get_stats(&ws);
        usb_cdc_puts("SW Wake   : act="); cdc_put_u32(ws.active);
        usb_cdc_puts(" st="); cdc_put_u32(ws.start_cnt);
        usb_cdc_puts(" res="); cdc_put_u32(ws.resume_cnt);
        usb_cdc_puts(" tmo="); cdc_put_u32(ws.tmo_irq_cnt);
        usb_cdc_puts(" rx1="); cdc_put_u32(ws.rx1_cnt);
        usb_cdc_puts(" ack="); cdc_put_u32(ws.rx_ack_cnt);
        usb_cdc_puts(" mis="); cdc_put_u32(ws.rx_mismatch_cnt);
        usb_cdc_puts(" ho="); cdc_put_u32(ws.handoff_cnt);
        usb_cdc_puts(" hdr=0x"); cdc_put_hex(ws.last_rxhdr, 4U);
        usb_cdc_puts(" d_ack="); cdc_put_u32(ws.done_ack_cnt);
        usb_cdc_puts(" d_tmo="); cdc_put_u32(ws.done_timeout_cnt);
        usb_cdc_puts(" sec="); cdc_put_u32(ws.security_stage);
        usb_cdc_puts(" hdl=0x"); cdc_put_hex(ws.security_handle, 4U);
        usb_cdc_puts("\r\n");
    }

    usb_cdc_puts("MAC BLE   : "); cdc_put_mac(st.mac_ble); usb_cdc_puts("\r\n");
    usb_cdc_puts("MAC EDR   : "); cdc_put_mac(st.mac_edr); usb_cdc_puts("\r\n");
    usb_cdc_puts("MAC KR    : "); cdc_put_mac(st.mac_kr); usb_cdc_puts("\r\n");
    bt_sdk_trace_t tr;
    bt_sdk_get_trace(&tr);
    usb_cdc_puts("SysCfgRAM : rd="); cdc_put_u32(st.syscfg_rd_cnt);
    usb_cdc_puts("(id="); cdc_put_u32(tr.syscfg_last_rd);
    usb_cdc_puts(") wr="); cdc_put_u32(st.syscfg_wr_cnt);
    usb_cdc_puts("(id="); cdc_put_u32(tr.syscfg_last_wr);
    usb_cdc_puts(") jiffies="); cdc_put_u32(bt_sdk_jiffies()); usb_cdc_puts("\r\n");
    usb_cdc_puts("BT Trace  : stg="); cdc_put_u32(tr.stage);
    usb_cdc_puts(" adc="); cdc_put_u32(tr.adc_cnt);
    usb_cdc_puts("(ch=0x"); cdc_put_hex(tr.adc_last_ch, 6U);
    usb_cdc_puts(") ble_p="); cdc_put_u32(tr.ble_prof_cnt);
    usb_cdc_puts(" reti=0x"); cdc_put_hex(tr.last_reti, 8U);
    usb_cdc_puts(" icfg=0x"); cdc_put_hex(bt_sdk_icfg(), 8U);
    usb_cdc_puts("\r\n");

#if CF_XBOX_BT_BLE
    bt_ble_hogp_stats_t hs;
    bt_ble_hogp_get_stats(&hs);
    usb_cdc_puts("HOGP      : mtu="); cdc_put_u32(hs.att_mtu);
    usb_cdc_puts(" ccc(r1="); cdc_put_u32(hs.ccc_rpt1);
    usb_cdc_puts(" r2="); cdc_put_u32(hs.ccc_rpt2);
    usb_cdc_puts(" r4="); cdc_put_u32(hs.ccc_rpt4);
    usb_cdc_puts(" bat="); cdc_put_u32(hs.ccc_bat);
    usb_cdc_puts(") tx="); cdc_put_u32(hs.tx_ok_cnt);
    usb_cdc_puts(" drop="); cdc_put_u32(hs.tx_drop_cnt);
    usb_cdc_puts(" rd="); cdc_put_u32(hs.read_cb_cnt);
    usb_cdc_puts(" wr="); cdc_put_u32(hs.write_cb_cnt);
    usb_cdc_puts("\r\n");
    usb_cdc_puts("HOGP Aux  : rumble_rx="); cdc_put_u32(hs.rumble_rx_cnt);
    usb_cdc_puts(" cp_req="); cdc_put_u32(hs.conn_param_req_cnt);
    usb_cdc_puts(" bat="); cdc_put_u32(hs.battery_pct);
    usb_cdc_puts("% ("); cdc_put_u32(hs.vbat_mv); usb_cdc_puts("mV)\r\n");
#endif

    bt_edr_switch1_stats_t es;
    bt_edr_switch1_get_stats(&es);
    usb_cdc_puts("EDR HID   : prof="); usb_cdc_puts(es.active_profile ? "xbox" : "ns");
    usb_cdc_puts(" conn="); cdc_put_u32(es.connected);
    usb_cdc_puts(" cid=0x"); cdc_put_hex(es.hid_cid, 4U);
    usb_cdc_puts(" imu="); cdc_put_u32(es.imu_enabled);
    usb_cdc_puts(" rmb="); cdc_put_u32(es.rumble_enabled);
    usb_cdc_puts(" led=0x"); cdc_put_hex(es.led_mask, 1U);
    usb_cdc_puts(" rx="); cdc_put_u32(es.rx_cnt);
    {
        extern uint8_t gbredr_local_dev[];
        usb_cdc_puts("\r\nEDR EIR   : fec="); cdc_put_u32(gbredr_local_dev[96]);
        usb_cdc_puts(" en="); cdc_put_u32(gbredr_local_dev[97]);
        usb_cdc_puts(" len="); cdc_put_u32(gbredr_local_dev[98]);
        usb_cdc_puts(" pkt="); cdc_put_u32(gbredr_local_dev[99]);
        usb_cdc_puts(" ptr=0x"); cdc_put_hex((uint32_t)(uintptr_t)(*(uint8_t **)(gbredr_local_dev + 100)), 8U);
        usb_cdc_puts(" scan=0x"); cdc_put_hex(gbredr_local_dev[94], 2U);
        usb_cdc_puts("/"); cdc_put_hex(gbredr_local_dev[95], 2U);
    }
    usb_cdc_puts(" sub="); cdc_put_u32(es.subcmd_cnt);
    usb_cdc_puts(" tx="); cdc_put_u32(es.tx_ok_cnt);
    usb_cdc_puts(" drop="); cdc_put_u32(es.tx_drop_cnt);
    usb_cdc_puts(" rec="); cdc_put_u32(es.reconn_try_cnt);
    usb_cdc_puts("\r\n");

    bt_ble_kr_stats_t ks;
    bt_ble_kr_get_stats(&ks);
    usb_cdc_puts("BLE KR    : conn=0x"); cdc_put_hex(ks.con_handle, 4U);
    usb_cdc_puts(" ccc="); cdc_put_u32(ks.ccc_ff02);
    usb_cdc_puts(" rx="); cdc_put_u32(ks.rx_cmd_cnt);
    usb_cdc_puts(" tx="); cdc_put_u32(ks.tx_rsp_cnt);
    usb_cdc_puts(" last=0x"); cdc_put_hex(ks.last_cmd, 2U);
    usb_cdc_puts("\r\n");

    bt_bond_store_stats_t bs;
    bt_sdk_bond_get_stats(&bs);
    usb_cdc_puts("BondFlash : rdy="); cdc_put_u32(bs.ready);
    usb_cdc_puts(" load="); cdc_put_u32(bs.loaded_from_flash);
    usb_cdc_puts(" slot=");
    if (bs.active_slot <= 1U) cdc_put_u32(bs.active_slot);
    else usb_cdc_puts("-");
    usb_cdc_puts(" gen="); cdc_put_u32(bs.generation);
    usb_cdc_puts(" used="); cdc_put_u32(bs.used_slots);
    usb_cdc_puts(" dirty="); cdc_put_u32(bs.dirty);
    usb_cdc_puts(" ns=");
    if (bs.last_edr_valid) cdc_put_mac(bs.last_edr_mac);
    else usb_cdc_puts("none");
    usb_cdc_puts(" xb=");
    if (bs.last_xbox_edr_valid) cdc_put_mac(bs.last_xbox_edr_mac);
    else usb_cdc_puts("none");
    usb_cdc_puts("\r\n");
}

static void cdc_cmd_dac(void)
{
    hw_haptics_info_t h;
    hw_haptics_get_info(&h);

    usb_cdc_puts("Audio DAC : init="); cdc_put_u32(h.initialized);
    usb_cdc_puts(" active="); cdc_put_u32(h.active);
    usb_cdc_puts(" src="); cdc_put_u32(h.source);
    usb_cdc_puts(" lvlL="); cdc_put_u32(h.level_l);
    usb_cdc_puts("% lvlR="); cdc_put_u32(h.level_r); usb_cdc_puts("%\r\n");

    usb_cdc_puts("Gain/Trim : gainL="); cdc_put_u32(h.gain_l);
    usb_cdc_puts(" gainR="); cdc_put_u32(h.gain_r);
    usb_cdc_puts(" (cap="); cdc_put_u32(HD_MOTOR_MAX_GAIN);
    usb_cdc_puts(") trimL="); cdc_put_i32(h.trim_l);
    usb_cdc_puts(" trimR="); cdc_put_i32(h.trim_r); usb_cdc_puts("\r\n");

    usb_cdc_puts("DMA Ring  : frames="); cdc_put_u32(h.frames_written);
    usb_cdc_puts(" underrun="); cdc_put_u32(h.underruns);
    usb_cdc_puts(" HRP="); cdc_put_u32(h.reg_dac_hrp);
    usb_cdc_puts(" SWP="); cdc_put_u32(h.reg_dac_swp);
    usb_cdc_puts(" SWN="); cdc_put_u32(h.reg_dac_swn); usb_cdc_puts("\r\n");

    usb_cdc_puts("Host RX   : switch_hd="); cdc_put_u32(h.sw_rx_cnt);
    usb_cdc_puts(" xbox="); cdc_put_u32(h.xb_rx_cnt);
    usb_cdc_puts(" L=("); cdc_put_u32(h.freq_l_lo); usb_cdc_putc('/'); cdc_put_u32(h.freq_l_hi);
    usb_cdc_puts("Hz) R=("); cdc_put_u32(h.freq_r_lo); usb_cdc_putc('/'); cdc_put_u32(h.freq_r_hi);
    usb_cdc_puts("Hz)\r\n");

    usb_cdc_puts("Regs      : PLL1=0x"); cdc_put_hex(h.reg_pll_con1, 8U);
    usb_cdc_puts(" DAC_CON=0x"); cdc_put_hex(h.reg_dac_con, 8U);
    usb_cdc_puts(" VL0=0x"); cdc_put_hex(h.reg_dac_vl0, 8U);
    usb_cdc_puts(" TM0=0x"); cdc_put_hex(h.reg_dac_tm0, 8U); usb_cdc_puts("\r\n");

    usb_cdc_puts("Analog    : DAA0=0x"); cdc_put_hex(h.reg_daa_con0, 8U);
    usb_cdc_puts(" DAA1=0x"); cdc_put_hex(h.reg_daa_con1, 8U); usb_cdc_puts("\r\n");
}

static void cdc_cmd_rumble(const char *arg, uint32_t now_ms)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (*arg == '\0') {
        hw_haptics_test_pulse(3U, 160U, 45U, 220U, now_ms);
        usb_cdc_puts("Rumble pulse: LR 160Hz 45% 220ms\r\n");
        return;
    }
    if (str_eq(arg, "stop")) {
        hw_haptics_stop();
        usb_cdc_puts("Rumble stopped.\r\n");
        return;
    }
    if (str_eq(arg, "sweep")) {
        hw_haptics_test_sweep(now_ms);
        usb_cdc_puts("Rumble sweep: L(60->320Hz) then R(60->320Hz), 1000ms\r\n");
        return;
    }
    if (str_starts(arg, "lvl ")) {
        const char *lp = arg + 4;
        uint32_t pct_l = parse_dec_u32_next(lp, &lp);
        while (*lp == ' ' || *lp == '\t') {
            lp++;
        }
        uint32_t pct_r = (*lp >= '0' && *lp <= '9') ? parse_dec_u32_next(lp, &lp) : pct_l;
        if (pct_l > 100U) pct_l = 100U;
        if (pct_r > 100U) pct_r = 100U;
        cfw_cfg_t *cfg = cfw_cfg_mut();
        cfg->vib_left_pct  = (uint8_t)pct_l;
        cfg->vib_right_pct = (uint8_t)pct_r;
        cfw_cfg_mark_dirty(now_ms);
        hw_haptics_set_lr_level((uint8_t)pct_l, (uint8_t)pct_r);
        usb_cdc_puts("Rumble level L="); cdc_put_u32(pct_l);
        usb_cdc_puts("% R="); cdc_put_u32(pct_r); usb_cdc_puts("% (saved)\r\n");
        return;
    }

    uint8_t mask = 0U;
    uint16_t def_hz = 160U;
    const char *p = arg;
    if (str_starts(arg, "lr") && (arg[2] == '\0' || arg[2] == ' ')) {
        mask = 3U; p = arg + 2;
    } else if (arg[0] == 'l' && (arg[1] == '\0' || arg[1] == ' ')) {
        mask = 1U; def_hz = 160U; p = arg + 1;
    } else if (arg[0] == 'r' && (arg[1] == '\0' || arg[1] == ' ')) {
        mask = 2U; def_hz = 240U; p = arg + 1;
    } else {
        usb_cdc_puts("Usage: rumble [l|r|lr|sweep|stop|lvl] [hz] [pct] [ms]\r\n");
        return;
    }

    uint32_t hz  = parse_dec_u32_next(p, &p);
    uint32_t pct = parse_dec_u32_next(p, &p);
    uint32_t ms  = parse_dec_u32_next(p, &p);
    if (hz == 0U)  hz  = def_hz;
    if (pct == 0U) pct = 50U;
    if (ms == 0U)  ms  = 250U;

    hw_haptics_test_pulse(mask, (uint16_t)hz, (uint8_t)pct, ms, now_ms);
    usb_cdc_puts("Rumble pulse: ch="); cdc_put_u32(mask);
    usb_cdc_puts(" "); cdc_put_u32(hz); usb_cdc_puts("Hz ");
    cdc_put_u32(pct); usb_cdc_puts("% ");
    cdc_put_u32(ms); usb_cdc_puts("ms\r\n");
}

static void cdc_cmd_usblog(void)
{
    usb_log_entry_t logs[USB_LOG_CAP];
    uint32_t n = usb_core_get_log(logs, USB_LOG_CAP);
    usb_cdc_puts("USB Gamepad Event Log ("); cdc_put_u32(n); usb_cdc_puts(" entries):\r\n");
    for (uint32_t i = 0; i < n; i++) {
        usb_cdc_puts("  [");
        usb_cdc_putc((char)logs[i].profile_id);
        usb_cdc_puts(logs[i].kind == 1U ? " EP0] len=" : " OUT] len=");
        cdc_put_u32(logs[i].len);
        usb_cdc_puts(" ep="); cdc_put_u32(logs[i].ep);
        usb_cdc_puts(" :");
        uint32_t show = (logs[i].len < 8U) ? logs[i].len : 8U;
        for (uint32_t b = 0; b < show; b++) {
            usb_cdc_putc(' ');
            cdc_put_hex(logs[i].data[b], 2U);
        }
        usb_cdc_puts("\r\n");
    }
}

static void cdc_print_stream_line(void)
{
    usb_cdc_puts("T="); cdc_put_u32(br23_millis());
    usb_cdc_puts(" SW="); usb_cdc_puts(mode_switch_name(g_raw.mode_switch));
    usb_cdc_puts(" B=["); cdc_print_buttons(g_state.buttons);
    usb_cdc_puts("] D="); usb_cdc_puts(dpad_name(g_state.dpad));
    usb_cdc_puts(" L=("); cdc_put_i32(g_state.lx);
    usb_cdc_putc(','); cdc_put_i32(g_state.ly);
    usb_cdc_puts(") R=("); cdc_put_i32(g_state.rx);
    usb_cdc_putc(','); cdc_put_i32(g_state.ry);
    usb_cdc_puts(") A=("); cdc_put_i32(g_state.imu_ring[2].ax);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].ay);
    usb_cdc_putc(','); cdc_put_i32(g_state.imu_ring[2].az);
    usb_cdc_puts(")\r\n");
}

static void cdc_dump_port(const char *name, JL_PORT_FLASH_TypeDef *p)
{
    usb_cdc_puts(name);
    usb_cdc_puts(" IN=0x");  cdc_put_hex(p->IN,  4U);
    usb_cdc_puts(" OUT=0x"); cdc_put_hex(p->OUT, 4U);
    usb_cdc_puts(" DIR=0x"); cdc_put_hex(p->DIR, 4U);
    usb_cdc_puts(" PU=0x");  cdc_put_hex(p->PU,  4U);
    usb_cdc_puts(" PD=0x");  cdc_put_hex(p->PD,  4U);
    usb_cdc_puts("\r\n");
}

static void cdc_cmd_gpio(void)
{
    cdc_dump_port("PORTA", JL_PORTA);
    cdc_dump_port("PORTB", JL_PORTB);
    cdc_dump_port("PORTC", JL_PORTC);
    cdc_dump_port("PORTD", JL_PORTD);
    usb_cdc_puts("Home(PB1) : ");
    usb_cdc_puts(board_home_pressed() ? "PRESSED\r\n" : "released\r\n");
}

static void cdc_cmd_pwr(const char *arg, uint32_t now_ms)
{
    while (*arg == ' ' || *arg == '\t') {
        arg++;
    }
    if (str_starts(arg, "sleep ")) {
        uint32_t mins = parse_dec_u32(arg + 6);
        if (mins > 60U) mins = 60U;
        cfw_cfg_mut()->sleep_min = (uint8_t)mins;
        cfw_cfg_mark_dirty(now_ms);
        hw_power_set_sleep_min((uint8_t)mins);
        bt_ble_kr_set_sleep_min((uint8_t)mins);
        usb_cdc_puts("Auto-sleep timeout set to "); cdc_put_u32(mins);
        usb_cdc_puts(mins == 0U ? " min (disabled, saved)\r\n" : " min (saved)\r\n");
        return;
    }
    if (str_eq(arg, "sleepnow")) {
        usb_cdc_puts("Entering BR23 P33 soft poweroff (wake via Home PB1 or VBUS PB5)...\r\n");
        usb_cdc_flush(80U);
        br23_delay_ms(40U);
        (void)hw_power_enter_soft_poweroff(HW_SLEEP_CDC_MANUAL, 1);
        return;
    }

    hw_power_info_t pw;
    hw_led_status_t ls;
    hw_power_get_info(&pw);
    hw_led_get_status(&ls);

    usb_cdc_puts("Pwr State : ");
    if (pw.state == (uint8_t)HW_PWR_OFF_CHARGE) usb_cdc_puts("OFF_CHARGE");
    else if (pw.state == (uint8_t)HW_PWR_CRIT_SHUTDOWN) usb_cdc_puts("CRIT_SHUTDOWN");
    else usb_cdc_puts("ACTIVE");
    usb_cdc_puts(" rst_src=0x"); cdc_put_hex(pw.reset_src, 2U);
    usb_cdc_puts(" wkup_src=0x"); cdc_put_hex(pw.wkup_src, 2U);
    usb_cdc_puts(" samples="); cdc_put_u32(pw.sample_cnt); usb_cdc_puts("\r\n");

    usb_cdc_puts("Battery   : "); cdc_put_u32(pw.battery_pct);
    usb_cdc_puts("% cell="); cdc_put_u32(pw.filt_vbat_mv);
    usb_cdc_puts("mV src="); usb_cdc_puts(pw.using_pb4 ? "PB4" : "INT_VBAT");
    usb_cdc_puts(" pb4="); cdc_put_u32(pw.pb4_mv);
    usb_cdc_puts("mV (avg="); cdc_put_u32(pw.pb4_avg_mv);
    usb_cdc_puts(" raw="); cdc_put_u32(pw.pb4_raw);
    usb_cdc_puts(" vbg="); cdc_put_u32(pw.vbg_raw);
    usb_cdc_puts(") sys="); cdc_put_u32(pw.sys_vbat_mv); usb_cdc_puts("mV\r\n");

    usb_cdc_puts("Flags     : vbus="); cdc_put_u32(pw.vbus_online);
    usb_cdc_puts(" chg="); cdc_put_u32(pw.charging);
    usb_cdc_puts(" full="); cdc_put_u32(pw.charge_full);
    usb_cdc_puts(" low="); cdc_put_u32(pw.low_batt);
    usb_cdc_puts(" crit="); cdc_put_u32(pw.crit_low_batt);
    usb_cdc_puts(" (f="); cdc_put_u32(pw.full_cnt);
    usb_cdc_puts(" c="); cdc_put_u32(pw.chg_cnt);
    usb_cdc_puts(" l="); cdc_put_u32(pw.low_cnt);
    usb_cdc_puts(" x="); cdc_put_u32(pw.crit_cnt); usb_cdc_puts(")\r\n");

    usb_cdc_puts("Sleep     : cfg="); cdc_put_u32(pw.sleep_min);
    usb_cdc_puts("min idle="); cdc_put_u32(pw.idle_ms / 1000U);
    usb_cdc_puts("s limit="); cdc_put_u32(pw.sleep_timeout_ms / 1000U); usb_cdc_puts("s\r\n");

    usb_cdc_puts("LED State : tier="); cdc_put_u32(ls.active_tier);
    usb_cdc_puts(" manual="); cdc_put_u32(ls.manual);
    usb_cdc_puts(" rgb=("); cdc_put_hex(ls.cur_r, 2U);
    usb_cdc_putc(','); cdc_put_hex(ls.cur_g, 2U);
    usb_cdc_putc(','); cdc_put_hex(ls.cur_b, 2U);
    usb_cdc_puts(") p4=0x"); cdc_put_hex(ls.cur_p4_mask, 1U);
    usb_cdc_puts(" strip="); cdc_put_u32(ls.strip_active);
    usb_cdc_puts("(tx="); cdc_put_u32(ls.strip_tx_cnt);
    usb_cdc_puts(") kr_fx="); cdc_put_u32(ls.kr_override);
    usb_cdc_puts("(m="); cdc_put_u32(ls.kr_mode);
    usb_cdc_puts(" br="); cdc_put_u32(ls.kr_bright); usb_cdc_puts("%)\r\n");

    usb_cdc_puts("Dock      : docked="); cdc_put_u32(g_dock.docked);
    usb_cdc_puts(" standby="); cdc_put_u32(g_dock.dock_standby);
    usb_cdc_puts(" wake_cfg="); cdc_put_u32(cfw_cfg_get()->dock_wake);
    usb_cdc_puts(" pa0="); cdc_put_u32(g_raw.pa0_usb_vbus);
    usb_cdc_puts(" ent="); cdc_put_u32(g_dock.enter_cnt);
    usb_cdc_puts(" wk="); cdc_put_u32(g_dock.wake_cnt); usb_cdc_puts("\r\n");
}

static int run_self_tests(void)
{
    g_crc_result = chip_crc16(g_crc_vector, sizeof(g_crc_vector));
    g_banner_crc = chip_crc16(g_fw_banner, sizeof(g_fw_banner));
    if (g_crc_result != 0x31C3U) {
        return 1;
    }

    for (uint32_t i = 0; i < sizeof(g_lto_buf); i++) {
        g_lto_buf[i] = g_lto_expected[i];
    }
    decode_data_by_user_key(0xA80F, g_lto_buf, sizeof(g_lto_buf), 0, 16);
    if (g_lto_buf[0] == g_lto_expected[0] && g_lto_buf[1] == g_lto_expected[1]) {
        return 2;
    }
    decode_data_by_user_key(0xA80F, g_lto_buf, sizeof(g_lto_buf), 0, 16);
    for (uint32_t i = 0; i < sizeof(g_lto_buf); i++) {
        if (g_lto_buf[i] != g_lto_expected[i]) {
            return 3;
        }
    }
    return 0;
}

void cfw_main(void)
{
    g_cpu_mhz = board_cpu_mhz();
    g_lsb_hz  = br23_lsb_hz(g_cpu_mhz);

    wdt_close();
    g_raw_state.dpad = 8U;
    g_state.dpad     = 8U;
    br23_irq_init();
    br23_timer0_init_1ms(g_lsb_hz);
    br23_irq_enable_global();

#if defined(BOARD_PRO2HD)
    /* Pre-load safe LOW states behind BR23 P33 IO latch so PA7/PA8/PB11 stay
     * glitch-free at the instant hw_power_early_init() releases P3_ANA_LAT. */
    gpio_init_output(PIN_RGB_LOGO_PORT, PIN_RGB_LOGO_BIT, 0);
    gpio_init_output(PIN_RGB_RING_PORT, PIN_RGB_RING_BIT, 0);
    gpio_init_output(PIN_PWR_EN_PORT,   PIN_PWR_EN_BIT,   0);
#endif
    /* Release BR23 P33 IO pad latch BEFORE enabling PB11 rail or scanning mode switch/sensors. */
    hw_power_early_init();

    board_usb_dp_pullup(0);
    board_leds_init();
    uint32_t pb11_on_ms = br23_millis();
    hw_led_init(g_cpu_mhz);
#if !defined(BOARD_PRO2HD)
    br23_delay_ms(10U);
    set_leds(0x0FU);
    br23_delay_ms(50U);
#endif

    if (run_self_tests() != 0) {
        board_logo_set_rgb(0xFFU, 0x00U, 0x00U);
        for (;;) {
            set_leds(0x05U);
            wdt_clear();
            br23_delay_ms(120U);
            set_leds(0x0AU);
            wdt_clear();
            br23_delay_ms(120U);
        }
    }

    /* Stage 3: Read-only Flash NVRAM (MAC/VM calib) + Independent CFW Flash Config Store */
    hw_nvram_init();
    hw_nvram_get_info(&g_nvram);
    cfw_ota_init(g_nvram.bank_flash_base);
    (void)cfw_cfg_store_init();
    g_pc_use_x360 = cfw_cfg_get()->pc_use_x360 ? 1U : 0U;

    if (g_nvram.mac_valid) {
        usb_core_set_serial(g_nvram.usb_serial);
        usb_xbox_gip_set_mac(g_nvram.mac_le);
        usb_switch1_set_mac(g_nvram.mac_le);
        bt_ble_kr_set_mac(g_nvram.mac_le);
    }

    hw_input_init();
    cfw_input_engine_init();

    /* Early passive switch/VBUS snapshot (P33 IO latch already released; PC3/PA3/PB5/PB4
     * are passive and do not wait on PB11 sensor rail POR). Sample PB4 battery BEFORE
     * launching BT RF calibration so SARADC never contends with btctrler init. */
    {
        uint8_t prev_sw = 0xFFU;
        for (uint32_t s = 0U; s < 4U; s++) {
            hw_input_scan_buttons(&g_raw_state, &g_raw);
            if (s >= 1U && g_raw.mode_switch == prev_sw) {
                break;
            }
            prev_sw = g_raw.mode_switch;
            br23_delay_ms(2U);
        }
    }

    hw_power_init(g_raw.vbus_present);
    hw_power_set_sleep_min(cfw_cfg_get()->sleep_min);
    bt_ble_kr_set_sleep_min(hw_power_get_sleep_min());

    cfw_usb_mode_t init_mode        = CFW_USB_CDC;
    uint8_t        cdc_unlocked     = 0U;
    uint8_t        bt_auto_pending  = (g_raw.mode_switch != MODE_SW_OFF) ? 1U : 0U;
    uint32_t       bt_boot_delay_ms = g_raw.vbus_present ? 1200U : 0U;
    uint8_t        bt_init_arb_done = 0U;

#if defined(BOARD_PRO2HD)
    if (g_raw.mode_switch == MODE_SW_OFF && !g_raw.vbus_present) {
        (void)hw_power_enter_soft_poweroff(HW_SLEEP_SWITCH_OFF, 0);
    }
    if (g_raw.mode_switch != MODE_SW_OFF) {
        bt_core_set_edr_profile((g_raw.mode_switch == MODE_SW_PC_BT)
                                ? BT_EDR_PROF_XBOX : BT_EDR_PROF_SWITCH1);
#if CF_XBOX_BT_BLE
        bt_core_set_ble_mode((g_raw.mode_switch == MODE_SW_PC_BT && !g_raw.vbus_present)
                             ? BT_BLE_MODE_XBOX_HOGP : BT_BLE_MODE_MOBAPAD_KR);
#else
        bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
#endif
        if (!g_raw.vbus_present) {
            /* Unplugged wireless cold wake: start BT stack + RF calibration right now so it
             * runs in parallel with the 55 ms PB11 sensor rail settle and IMU/NFC bring-up. */
            (void)bt_sdk_bond_init();
            bt_core_start_async(g_nvram.mac_valid ? g_nvram.mac_le : 0);
            bt_auto_pending = 0U;
        }
    } else {
        bt_core_set_ble_mode(BT_BLE_MODE_OFF);
        bt_core_set_edr_mode(BT_EDR_MODE_OFF);
    }
#endif

    /* Allow PB11 3.3V sensor rail >=55ms cold-boot POR settle while yielding CPU to bt_init */
    while ((uint32_t)(br23_millis() - pb11_on_ms) < 55U) {
        os_time_dly(1);
    }
    /* Shift a clean (0,0,0) WS2812 reset frame while PA7 stays LOW before any mode LED.
     * Initialize NFC before IMU so MFRC522 SPI probe and power-down finish on shared
     * PB7/PB9 before IMU I2C bus recovery and register configuration. */
    hw_led_blank_boot();
    hw_haptics_init(g_nvram.vm92_valid ? g_nvram.dac_trim_l : 0,
                    g_nvram.vm92_valid ? g_nvram.dac_trim_r : 0);
    (void)hw_nfc_init();
    (void)hw_imu_init();

    apply_runtime_cfg();
    if (!cfw_cfg_get()->stick_cal_valid) {
        hw_input_auto_center_boot();
    }

    /* Post-POR button/stick/IMU snapshot for boot calibration combos */
    hw_input_scan_buttons(&g_raw_state, &g_raw);
    br23_delay_ms(2U);
    hw_input_scan_buttons(&g_raw_state, &g_raw);
    (void)hw_input_read_sticks(&g_raw_state, &g_raw);
    (void)hw_imu_read(&g_raw_state.imu_ring[0]);
    g_raw_state.imu_ring[1] = g_raw_state.imu_ring[0];
    g_raw_state.imu_ring[2] = g_raw_state.imu_ring[0];
    cfw_input_engine_tick(&g_raw_state, &g_state, br23_millis());

#if defined(BOARD_PRO2HD)
    init_mode = mode_from_switch(g_raw.mode_switch, 0U);
    if (g_raw.mode_switch != MODE_SW_OFF) {
        /* Power-on calibration combos:
         *   - Minus + A + Home on wake -> Stick calibration (press A to save)
         *   - D-Pad Up + Home  on wake -> 6-axis IMU calibration (~2s flat) */
        if (g_raw_state.buttons == (GP_BTN_MINUS | GP_BTN_A | GP_BTN_HOME)) {
            hw_input_stick_cal_start();
        } else if (g_raw_state.buttons == GP_BTN_HOME && g_raw_state.dpad == 0U) {
            hw_imu_cal_start(br23_millis());
        }
        bt_core_set_edr_profile((g_raw.mode_switch == MODE_SW_PC_BT)
                                ? BT_EDR_PROF_XBOX : BT_EDR_PROF_SWITCH1);
    }
#else
    init_mode    = CFW_USB_CDC;
    cdc_unlocked = 1U;
#endif

    cfw_arb_init(&g_arb);
    switch_usb_mode(init_mode, g_raw.vbus_present);

    char     cmd_buf[48];
    uint32_t cmd_len          = 0U;
    uint32_t now0             = br23_millis();
    uint32_t last_stick_ms    = now0;
    uint32_t last_btn_ms      = now0;
    uint32_t last_hap_ms      = now0;
    uint32_t last_imu_ms      = now0;
    uint8_t  imu_stale_cnt    = 0U;
    uint32_t last_edr_ms      = now0;
    uint32_t last_ns_ms       = now0;
    uint32_t last_bat_ms      = now0;
    uint32_t last_led_ms      = now0;
    uint32_t last_combo_ms    = now0;
    uint32_t last_stream_ms   = now0;
    uint32_t stream_period    = 0U;
    uint8_t  uboot_combo_cnt  = 0U;
    uint8_t  cdc_hold_cnt     = 0U;
    uint8_t  sleep_hold_cnt   = 0U;
    uint8_t  pair_hold_cnt    = 0U;
    uint8_t  pair_forced      = 0U;
    uint8_t  prev_wired_act   = 0xFFU;
    uint8_t  prev_wl_game_conn = 0U;
    uint8_t  prev_wired_state  = 0U;
    uint8_t  edr_reconn_rem   = 0U;
    uint32_t edr_reconn_next  = 0U;
    uint8_t  sw_wake_pending  = 0U;
    uint8_t  sw_stable        = g_raw.mode_switch;
    uint8_t  sw_cand          = g_raw.mode_switch;
    uint32_t sw_cand_ms       = now0;
    uint8_t  vbus_stable      = g_raw.vbus_present;
    uint8_t  vbus_cand        = g_raw.vbus_present;
    uint32_t vbus_cand_ms     = now0;
    hw_dock_init(&g_dock, now0);
    hw_input_fast_edge_t fast_edges;
    hw_input_fast_edge_init(&fast_edges, g_raw_state.buttons);
    int      prev_dtr         = 0;
    int      prev_cr          = 0;

    {
        hw_power_info_t pw0;
        hw_power_get_info(&pw0);
        g_raw_state.battery_pct = pw0.battery_pct;
        g_raw_state.vbat_mv     = pw0.filt_vbat_mv;
        g_raw_state.charging    = pw0.charging;
        g_state.battery_pct     = pw0.battery_pct;
        g_state.vbat_mv         = pw0.filt_vbat_mv;
        g_state.charging        = pw0.charging;
#if CF_XBOX_BT_BLE
        bt_ble_hogp_set_battery(g_state.battery_pct, g_state.vbat_mv, g_state.charging);
#endif
        bt_ble_kr_set_battery(g_state.battery_pct, g_state.charging);
    }

    for (;;) {
        uint32_t now = br23_millis();
        if (bt_auto_pending && (uint32_t)(now - now0) >= bt_boot_delay_ms) {
            bt_auto_pending = 0U;
            (void)bt_sdk_bond_init();
            bt_core_start_async(g_nvram.mac_valid ? g_nvram.mac_le : 0);
        }
        bt_core_poll_events(now);
        if (bt_edr_switch1_consume_sleep_req() && !vbus_stable
            && sw_stable == MODE_SW_SWITCH && !pair_forced && !g_dock.dock_standby) {
            (void)hw_power_enter_soft_poweroff(HW_SLEEP_HOST_HCI_SLEEP, 0);
        }
        if (!bt_init_arb_done && sw_stable != MODE_SW_OFF) {
            bt_core_status_t bts_fast;
            bt_core_get_status(&bts_fast);
            if (bts_fast.init_ok) {
                bt_init_arb_done = 1U;
                /* Kick wireless wake/reconnect immediately instead of waiting up to 200 ms */
                last_combo_ms = now - 200U;
            }
        }
        cfw_cfg_poll(now);
        hw_nfc_tick(now);
        {
            int to_uboot = 0;
            if (cfw_ota_poll_pending_reset(now, &to_uboot)) {
                flush_all_nv_stores();
                br23_delay_ms(20U);
                if (to_uboot) {
                    br23_reboot_to_uboot();
                } else {
                    br23_reboot();
                }
            }
        }

        /* 0. 2 Hz (500 ms) PB4 + VBAT SARADC battery & charge FSM */
        if ((uint32_t)(now - last_bat_ms) >= 500U) {
            last_bat_ms = now;
            bt_core_status_t bts;
            bt_core_get_status(&bts);
            if (!bts.started || bts.init_ok) {
                hw_power_poll_battery(now, vbus_stable, hw_haptics_is_active());
                hw_power_info_t pw;
                hw_power_get_info(&pw);
                g_raw_state.battery_pct = pw.battery_pct;
                g_raw_state.vbat_mv     = pw.filt_vbat_mv;
                g_raw_state.charging    = pw.charging;
                g_state.battery_pct     = pw.battery_pct;
                g_state.vbat_mv         = pw.filt_vbat_mv;
                g_state.charging        = pw.charging;
#if CF_XBOX_BT_BLE
                bt_ble_hogp_set_battery(g_state.battery_pct, g_state.vbat_mv, g_state.charging);
#endif
                bt_ble_kr_set_battery(g_state.battery_pct, g_state.charging);
            }
        }

        /* Dynamic wired Xbox polling period (1000Hz=1ms, 500Hz=2ms, 250Hz=4ms, 125Hz=8ms) */
        int wired_xbox = (vbus_stable && usb_core_is_configured()
                          && (g_usb_mode == CFW_USB_XBOX_GIP || g_usb_mode == CFW_USB_XBOX360)) ? 1 : 0;
        uint32_t xb_period = (g_usb_mode == CFW_USB_XBOX_GIP)
                           ? (uint32_t)usb_xbox_gip_get_poll_interval_ms()
                           : (uint32_t)usb_xbox360_get_poll_interval_ms();
        uint32_t stick_period = (wired_xbox && xb_period < 3U) ? xb_period : 3U;
        uint32_t btn_period   = wired_xbox ? xb_period : 4U;

        /* 1. External 12-bit stick ADC SPI poll (up to 1000 Hz wired / ~333 Hz wireless) */
        if ((uint32_t)(now - last_stick_ms) >= stick_period) {
            last_stick_ms = now;
            (void)hw_input_read_sticks(&g_raw_state, &g_raw);
        }

        /* 2. Button/switch scan + advanced input engine + Xbox TX (up to 1000 Hz wired / 250 Hz wireless) */
        if ((uint32_t)(now - last_btn_ms) >= btn_period) {
            last_btn_ms = now;
            hw_input_scan_buttons(&g_raw_state, &g_raw);
            hw_input_fast_edge_sample(&fast_edges, g_raw_state.buttons,
                                      hw_input_stick_cal_is_active());
            cfw_input_engine_tick(&g_raw_state, &g_state, now);

            {
                uint16_t cue_hz = 0U, cue_ms = 0U;
                uint8_t  cue_pct = 0U;
                if (cfw_input_consume_rumble_cue(&cue_hz, &cue_pct, &cue_ms)) {
                    hw_haptics_test_pulse(3U, cue_hz, cue_pct, cue_ms, now);
                }
            }

            if (g_usb_mode == CFW_USB_XBOX360) {
                uint8_t rl = 0U, rr = 0U;
                if (usb_xbox360_consume_rumble(&rl, &rr)) {
                    hw_haptics_set_xbox(rl, rr, 0U, 0U, HW_HAPTICS_DUR_CONTINUOUS, now);
                }
                usb_xbox360_tick(&g_state);
            } else if (g_usb_mode == CFW_USB_XBOX_GIP) {
                uint8_t rl = 0U, rr = 0U, lt = 0U, rt = 0U;
                uint32_t dur = 0U;
                if (usb_xbox_gip_consume_rumble(&rl, &rr, &lt, &rt, &dur)) {
                    hw_haptics_set_xbox(rl, rr, lt, rt, dur, now);
                }
                usb_xbox_gip_tick(&g_state, now);
            } else if (g_usb_mode == CFW_USB_SWITCH1) {
                uint8_t r8[8];
                if (usb_switch1_consume_rumble(r8)) {
                    hw_haptics_set_switch_raw(r8, now);
                }
                uint8_t dock_mac[6];
                if (usb_switch1_consume_dock_mac(dock_mac)) {
                    if (bt_bond_store_set_last_edr(dock_mac)) {
                        bt_sdk_bond_mark_dirty(now);
                    }
                }
                uint8_t col13[13];
                if (usb_switch1_consume_colors(col13)) {
                    memcpy(cfw_cfg_mut()->spi_colors, col13, 13U);
                    bt_edr_switch1_set_colors(col13);
                    cfw_cfg_mark_dirty(now);
                }
                uint8_t u_stk22[22], u_imu26[26];
                if (usb_switch1_consume_user_cal(u_stk22, u_imu26)) {
                    cfw_cfg_t *c = cfw_cfg_mut();
                    memcpy(c->spi_stick_user, u_stk22, 22U);
                    memcpy(c->spi_imu_user,   u_imu26, 26U);
                    bt_edr_switch1_set_user_cal(u_stk22, u_imu26);
                    cfw_cfg_mark_dirty(now);
                }
            }

            /* Consume wireless rumble, Switch SPI color writes, & Mobapad kr config updates */
            {
                uint8_t bl = 0U, br = 0U, blt = 0U, brt = 0U;
                uint32_t bdur = 0U;
#if CF_XBOX_BT_BLE
                if (bt_ble_hogp_consume_rumble(&bl, &br, &blt, &brt, &bdur)) {
                    hw_haptics_set_xbox(bl, br, blt, brt, bdur, now);
                }
                bt_ble_hogp_tick(&g_state, now);
#else
                if (bt_edr_xbox_consume_rumble(&bl, &br, &blt, &brt, &bdur)) {
                    hw_haptics_set_xbox(bl, br, blt, brt, bdur, now);
                }
#endif
                uint8_t sw_r8[8];
                if (bt_edr_switch1_consume_rumble(sw_r8)) {
                    hw_haptics_set_switch_raw(sw_r8, now);
                }
                uint8_t edr_col13[13];
                if (bt_edr_switch1_consume_colors(edr_col13)) {
                    memcpy(cfw_cfg_mut()->spi_colors, edr_col13, 13U);
                    usb_switch1_set_colors(edr_col13);
                    cfw_cfg_mark_dirty(now);
                }
                uint8_t e_stk22[22], e_imu26[26];
                if (bt_edr_switch1_consume_user_cal(e_stk22, e_imu26)) {
                    cfw_cfg_t *c = cfw_cfg_mut();
                    memcpy(c->spi_stick_user, e_stk22, 22U);
                    memcpy(c->spi_imu_user,   e_imu26, 26U);
                    usb_switch1_set_user_cal(e_stk22, e_imu26);
                    cfw_cfg_mark_dirty(now);
                }
                uint8_t kr_lvl_l = 0U, kr_lvl_r = 0U;
                if (bt_ble_kr_consume_vib_levels(&kr_lvl_l, &kr_lvl_r)) {
                    hw_haptics_set_lr_level(kr_lvl_l, kr_lvl_r);
                }
                uint8_t kl = 0U, kr = 0U;
                uint32_t kdur = 0U;
                if (bt_ble_kr_consume_vib_test(&kl, &kr, &kdur)) {
                    hw_haptics_set_xbox(kl, kr, 0U, 0U, kdur, now);
                }
                uint8_t kr_sleep = 0U;
                if (bt_ble_kr_consume_sleep_min(&kr_sleep)) {
                    hw_power_set_sleep_min(kr_sleep);
                }
                uint16_t kr_hz = 0U;
                if (bt_ble_kr_consume_poll_rate(&kr_hz)) {
                    uint8_t prev_iv = current_xbox_poll_iv();
                    usb_xbox_gip_set_poll_rate_hz(kr_hz);
                    usb_xbox360_set_poll_rate_hz(kr_hz);
                    maybe_reenum_xbox_usb(vbus_stable, prev_iv);
                }
                uint8_t ko = 0U, kbr = 0U, ksp = 0U, kmd = 0U, kr_r = 0U, kr_g = 0U, kr_b = 0U;
                if (bt_ble_kr_consume_logo_effect(&ko, &kbr, &ksp, &kmd, &kr_r, &kr_g, &kr_b)) {
                    hw_led_apply_kr_effect(ko, kbr, ksp, kmd, kr_r, kr_g, kr_b);
                }
                if (bt_ble_kr_consume_stick_cfg_changed()) {
                    cfw_input_sync_hw_params();
                }
                if (bt_ble_kr_consume_cfg_reset()) {
                    uint8_t prev_iv = current_xbox_poll_iv();
                    cfw_input_engine_reset_state();
                    bt_ble_kr_reset_macro_rec_owner();
                    g_pc_use_x360 = cfw_cfg_get()->pc_use_x360;
                    apply_runtime_cfg();
                    maybe_reenum_xbox_usb(vbus_stable, prev_iv);
                    hw_haptics_test_pulse(3U, 160U, 50U, 120U, now);
                }
                kr_cal_cmd_t cal_cmd = KR_CAL_CMD_NONE;
                if (bt_ble_kr_consume_cal_cmd(&cal_cmd)) {
                    if (cal_cmd == KR_CAL_STICK_START) {
                        hw_input_stick_cal_start();
                    } else if (cal_cmd == KR_CAL_STICK_FINISH) {
                        hw_stick_cal_t new_sc;
                        int sc_ok = hw_input_stick_cal_finish(&new_sc);
                        if (sc_ok) {
                            cfw_cfg_t *cfg = cfw_cfg_mut();
                            cfg->stick_cal_valid = 1U;
                            cfg->stick_cal       = new_sc;
                            cfw_cfg_mark_dirty(now);
                            hw_haptics_test_pulse(3U, 180U, 50U, 140U, now);
                        }
                        bt_ble_kr_notify_stick_cal_done(sc_ok);
                    } else if (cal_cmd == KR_CAL_IMU_START) {
                        hw_imu_cal_start(now);
                    } else if (cal_cmd == KR_CAL_IMU_CANCEL) {
                        hw_imu_cal_cancel();
                    }
                }
                int16_t new_imu_off[6];
                int     imu_cal_ok = 0;
                if (hw_imu_cal_consume_result(new_imu_off, &imu_cal_ok)) {
                    if (imu_cal_ok) {
                        cfw_cfg_t *cfg = cfw_cfg_mut();
                        cfg->imu_cal_valid = 1U;
                        memcpy(cfg->imu_off, new_imu_off, sizeof(new_imu_off));
                        cfw_cfg_mark_dirty(now);
                        hw_haptics_test_pulse(3U, 200U, 50U, 150U, now);
                    }
                    bt_ble_kr_notify_imu_cal_done(imu_cal_ok);
                }
                if (bt_edr_switch1_consume_sleep_req() && !vbus_stable
                    && sw_stable == MODE_SW_SWITCH && !pair_forced && !g_dock.dock_standby) {
                    (void)hw_power_enter_soft_poweroff(HW_SLEEP_HOST_HCI_SLEEP, 0);
                }
                if (bt_ble_kr_consume_cdc_req() && vbus_stable && g_usb_mode != CFW_USB_CDC) {
                    cdc_unlocked = 1U;
                    cdc_hold_cnt = 0U;
                    switch_usb_mode(CFW_USB_CDC, 1);
                }
            }

            const cfw_cfg_t *act_cfg = cfw_cfg_get();
            uint8_t gyro_act_en = (act_cfg->motion.sw_6axis != 2U || act_cfg->motion.map_sw == 1U) ? 1U : 0U;
            if (hw_power_input_is_active(g_raw_state.buttons, g_raw_state.dpad,
                                         g_state.lx, g_state.ly, g_state.rx, g_state.ry,
                                         gyro_act_en,
                                         g_raw_state.imu_ring[2].gx,
                                         g_raw_state.imu_ring[2].gy,
                                         g_raw_state.imu_ring[2].gz)) {
                hw_power_note_activity(now);
            }
        }

        /* 2b. Fixed 250 Hz (4 ms) HD linear resonant haptics envelope tick */
        if ((uint32_t)(now - last_hap_ms) >= 4U) {
            last_hap_ms = now;
            hw_haptics_tick(now);
        }

        /* 3. Phase-locked 200.00 Hz (5.000 ms) 6-axis IMU sample into 3-slot ring buffer.
         *    Skip bit-bang I2C when in wired Xbox mode with Motion Aim-Assist & IMU cal OFF
         *    so 1000 Hz stick/button scanning never sees a 2 ms I2C stall. */
        if ((uint32_t)(now - last_imu_ms) >= 5U) {
            if ((uint32_t)(now - last_imu_ms) >= 15U) {
                last_imu_ms = now;
            } else {
                last_imu_ms += 5U;
            }
            int need_imu = cfw_input_needs_imu_sample(wired_xbox, hw_imu_cal_is_active());
            g_raw_state.imu_seq++;
            g_state.imu_seq = g_raw_state.imu_seq;
            if (need_imu) {
                gp_imu_sample_t smp = g_raw_state.imu_ring[2];
                int imu_ok = hw_imu_read(&smp);
                hw_imu_apply_stale_guard(&imu_stale_cnt, imu_ok, &smp);
                g_raw_state.imu_ring[0] = g_raw_state.imu_ring[1];
                g_raw_state.imu_ring[1] = g_raw_state.imu_ring[2];
                g_raw_state.imu_ring[2] = smp;
                if (cfw_cfg_get()->motion.sw_6axis != 2U) {
                    g_state.imu_ring[0] = g_raw_state.imu_ring[0];
                    g_state.imu_ring[1] = g_raw_state.imu_ring[1];
                    g_state.imu_ring[2] = g_raw_state.imu_ring[2];
                }
            } else {
                imu_stale_cnt = 0U;
                for (uint32_t s = 0U; s < 3U; s++) {
                    g_raw_state.imu_ring[s] = (gp_imu_sample_t){ 0, 0, 4096, 0, 0, 0 };
                }
            }
        }

        /* 3b. 1000 Hz (1 ms) Classic BT EDR TX tick (locks Switch 0x30 to every 3rd 5 ms
         *     IMU sample = exact 15.000 ms / 66.67 Hz with <1 ms subcmd/input jitter) */
        if (now != last_edr_ms) {
            last_edr_ms = now;
            bt_edr_switch1_tick(&g_state, now);
        }

        /* 4. 125 Hz (8 ms) Switch 1 Pro USB TX + Mobapad kr TX queue */
        if ((uint32_t)(now - last_ns_ms) >= 8U) {
            last_ns_ms = now;
            if (g_usb_mode == CFW_USB_SWITCH1) {
                usb_switch1_tick(&g_state);
            }
            bt_ble_kr_tick(&g_state, &g_raw_state, now);
        }

        /* 5. Rear 3-position switch (150 ms) & VBUS (250 ms) debounce */
        if (g_raw.vbus_present != vbus_cand) {
            vbus_cand = g_raw.vbus_present;
            vbus_cand_ms = now;
        } else if (vbus_cand != vbus_stable && (uint32_t)(now - vbus_cand_ms) >= 250U) {
            vbus_stable = vbus_cand;
            hw_power_note_activity(now);
            prev_wired_act = 0xFFU;
#if defined(BOARD_PRO2HD)
            if (!vbus_stable) {
                g_cdc_ble_override = 0U;
                if (cdc_unlocked) {
                    cdc_unlocked = 0U;
                    cdc_hold_cnt = 0U;
                }
                if (sw_stable == MODE_SW_OFF) {
                    switch_usb_mode(CFW_USB_OFF_CHARGE, 0);
                } else {
                    /* Power down USB PHY & reset configured/active flags immediately on unplug */
                    hw_haptics_stop();
                    usb_core_stop();
                    /* Re-initialize IMU non-blockingly after 5V-to-VBAT power-path switchover */
                    hw_imu_request_reinit();
                }
            } else if (g_usb_mode != CFW_USB_OFF_CHARGE) {
                /* Re-attach USB profile cleanly when VBUS arrives */
                switch_usb_mode(g_usb_mode, 1);
            }
#endif
        }

        if (g_raw.mode_switch != sw_cand) {
            sw_cand = g_raw.mode_switch;
            sw_cand_ms = now;
        } else if (sw_cand != sw_stable && (uint32_t)(now - sw_cand_ms) >= 150U) {
            sw_stable = sw_cand;
            g_cdc_ble_override = 0U;
#if defined(BOARD_PRO2HD)
            cdc_unlocked = 0U;
#endif
            cdc_hold_cnt   = 0U;
            sleep_hold_cnt = 0U;
            pair_hold_cnt  = 0U;
            stream_period  = 0U;
            hw_led_set_manual(0);
            if (!cfw_cfg_get()->logo.custom_active) {
                hw_led_clear_kr_override();
            }
            hw_power_note_activity(now);
            pair_forced     = 0U;
            edr_reconn_rem  = 0U;
            edr_reconn_next = 0U;
            prev_wired_act  = 0xFFU;

            /* Cleanly drop any active wireless link from previous switch position */
            {
                bt_core_status_t sw_bts;
                bt_core_get_status(&sw_bts);
                uint8_t sw_edr_busy = (bt_edr_switch1_is_connected() || sw_bts.edr_connected) ? 1U : 0U;
                cfw_arb_note_switch_change(&g_arb, now,
                                           (sw_stable == MODE_SW_OFF) ? 1U : 0U,
                                           sw_edr_busy);
            }
            bt_core_edr_disconnect();
#if CF_XBOX_BT_BLE
            if (sw_stable != MODE_SW_PC_BT) {
                bt_core_ble_disconnect();
            }
#endif
            cfw_usb_mode_t next_mode = mode_from_switch(sw_stable, cdc_unlocked);
            if (next_mode != g_usb_mode) {
                switch_usb_mode(next_mode, vbus_stable);
            }
            if (sw_stable != MODE_SW_OFF) {
                bt_core_set_edr_profile((sw_stable == MODE_SW_PC_BT)
                                        ? BT_EDR_PROF_XBOX : BT_EDR_PROF_SWITCH1);
                (void)bt_sdk_bond_init();
                bt_core_start_async(g_nvram.mac_valid ? g_nvram.mac_le : 0);
            } else {
                bt_auto_pending = 0U;
                bt_core_ble_disconnect();
                bt_core_set_ble_mode(BT_BLE_MODE_OFF);
                bt_core_set_edr_mode(BT_EDR_MODE_OFF);
            }
        }

        /* 6. CDC Console Processing (only when CDC profile is active) */
        if (g_usb_mode == CFW_USB_CDC) {
            if (stream_period > 0U && usb_cdc_dtr_active()
                && (uint32_t)(now - last_stream_ms) >= stream_period) {
                last_stream_ms = now;
                cdc_print_stream_line();
            }

            int dtr = usb_cdc_dtr_active();
            if (dtr && !prev_dtr) {
                stream_period = 0U;
                cdc_print_banner();
                usb_cdc_puts("chitu> ");
            } else if (!dtr) {
                stream_period = 0U;
            }
            prev_dtr = dtr;

            int ch;
            while ((ch = usb_cdc_rx_getc()) >= 0) {
                if (stream_period > 0U && (ch == 0x03 || ch == 'q' || ch == 'Q')) {
                    stream_period = 0U;
                    usb_cdc_puts("\r\nStream stopped.\r\nchitu> ");
                    cmd_len = 0U;
                    continue;
                }
                if (ch == '\n' && prev_cr) {
                    prev_cr = 0;
                    continue;
                }
                prev_cr = (ch == '\r');
                if (ch == '\r' || ch == '\n') {
                    cmd_buf[cmd_len] = '\0';
                    usb_cdc_puts("\r\n");
                    if (cmd_len > 0U) {
                        if (str_eq(cmd_buf, "help") || str_eq(cmd_buf, "?")) {
                            cdc_print_banner();
                        } else if (str_eq(cmd_buf, "info") || str_eq(cmd_buf, "i")) {
                            cdc_cmd_info();
                        } else if (str_eq(cmd_buf, "cfg")) {
                            cdc_cmd_cfg("");
                        } else if (str_starts(cmd_buf, "cfg ")) {
                            cdc_cmd_cfg(cmd_buf + 4);
                        } else if (str_eq(cmd_buf, "cal")) {
                            cdc_cmd_cal("", now);
                        } else if (str_starts(cmd_buf, "cal ")) {
                            cdc_cmd_cal(cmd_buf + 4, now);
                        } else if (str_eq(cmd_buf, "pwr") || str_eq(cmd_buf, "bat")) {
                            cdc_cmd_pwr("", now);
                        } else if (str_starts(cmd_buf, "pwr ")) {
                            cdc_cmd_pwr(cmd_buf + 4, now);
                        } else if (str_eq(cmd_buf, "nvram") || str_eq(cmd_buf, "nv")) {
                            cdc_cmd_nvram();
                        } else if (str_eq(cmd_buf, "input") || str_eq(cmd_buf, "in")) {
                            cdc_cmd_input();
                        } else if (str_eq(cmd_buf, "imu")) {
                            cdc_cmd_imu();
                        } else if (str_eq(cmd_buf, "i2cscan")) {
                            cdc_cmd_i2cscan();
                        } else if (str_eq(cmd_buf, "nfc")) {
                            cdc_cmd_nfc("");
                        } else if (str_starts(cmd_buf, "nfc ")) {
                            cdc_cmd_nfc(cmd_buf + 4);
                        } else if (str_eq(cmd_buf, "ota")) {
                            cdc_cmd_ota();
                        } else if (str_eq(cmd_buf, "bt")) {
                            cdc_cmd_bt("");
                        } else if (str_starts(cmd_buf, "bt ")) {
                            cdc_cmd_bt(cmd_buf + 3);
                        } else if (str_eq(cmd_buf, "dac")) {
                            cdc_cmd_dac();
                        } else if (str_eq(cmd_buf, "rumble")) {
                            cdc_cmd_rumble("", now);
                        } else if (str_starts(cmd_buf, "rumble ")) {
                            cdc_cmd_rumble(cmd_buf + 7, now);
                        } else if (str_eq(cmd_buf, "usblog")) {
                            cdc_cmd_usblog();
                        } else if (str_eq(cmd_buf, "usblog clear")) {
                            usb_core_clear_log();
                            usb_cdc_puts("USB log cleared.\r\n");
                        } else if (str_eq(cmd_buf, "mode gip")) {
                            usb_cdc_puts("Hot-switching USB -> Xbox Series GIP (045E:0B12)...\r\n");
                            usb_cdc_flush(80U);
                            g_pc_use_x360 = 1U;
                            switch_usb_mode(CFW_USB_XBOX_GIP, 1);
                            cmd_len = 0U;
                            break;
                        } else if (str_eq(cmd_buf, "mode x360")) {
                            usb_cdc_puts("Hot-switching USB -> Xbox 360 XInput (045E:028E)...\r\n");
                            usb_cdc_flush(80U);
                            g_pc_use_x360 = 0U;
                            switch_usb_mode(CFW_USB_XBOX360, 1);
                            cmd_len = 0U;
                            break;
                        } else if (str_eq(cmd_buf, "mode ns")) {
                            usb_cdc_puts("Hot-switching USB -> Switch 1 Pro (057E:2009)...\r\n");
                            usb_cdc_flush(80U);
                            switch_usb_mode(CFW_USB_SWITCH1, 1);
                            cmd_len = 0U;
                            break;
                        } else if (str_eq(cmd_buf, "mode auto")) {
                            cfw_usb_mode_t m = mode_from_switch(sw_stable, cdc_unlocked);
                            usb_cdc_puts("Auto mode from rear switch...\r\n");
                            usb_cdc_flush(80U);
                            if (m != g_usb_mode) {
                                switch_usb_mode(m, vbus_stable);
                                cmd_len = 0U;
                                break;
                            }
                        } else if (str_eq(cmd_buf, "mode cdc")) {
                            usb_cdc_puts("Staying in CDC mode.\r\n");
                        } else if (str_eq(cmd_buf, "stream")) {
                            stream_period = 100U;
                            last_stream_ms = now;
                            usb_cdc_puts("Streaming @100ms (send 'q' or 'stop' to halt)\r\n");
                        } else if (str_starts(cmd_buf, "stream ")) {
                            uint32_t ms = parse_dec_u32(cmd_buf + 7);
                            if (ms < 20U) ms = 20U;
                            if (ms > 5000U) ms = 5000U;
                            stream_period = ms;
                            last_stream_ms = now;
                            usb_cdc_puts("Streaming @"); cdc_put_u32(ms);
                            usb_cdc_puts("ms (send 'q' or 'stop' to halt)\r\n");
                        } else if (str_eq(cmd_buf, "stop")) {
                            stream_period = 0U;
                            usb_cdc_puts("Stream stopped.\r\n");
                        } else if (str_eq(cmd_buf, "gpio") || str_eq(cmd_buf, "g")) {
                            cdc_cmd_gpio();
                        } else if (str_eq(cmd_buf, "auto")) {
                            hw_led_set_manual(0);
                            cfw_cfg_mut()->logo.custom_active = 0U;
                            cfw_cfg_mark_dirty(now);
                            hw_led_clear_kr_override();
                            usb_cdc_puts("LED mode: auto (custom override cleared)\r\n");
                        } else if (str_starts(cmd_buf, "led ")) {
                            uint32_t m = parse_hex_u32(cmd_buf + 4, 0) & 0x0FU;
                            hw_led_set_manual(1);
                            set_leds((uint8_t)m);
                            usb_cdc_puts("LED mask=0x"); cdc_put_hex(m, 1U); usb_cdc_puts("\r\n");
                        } else if (str_starts(cmd_buf, "rgb ")) {
                            const char *p = cmd_buf + 4;
                            uint32_t r = parse_hex_u32(p, &p) & 0xFFU;
                            uint32_t g = parse_hex_u32(p, &p) & 0xFFU;
                            uint32_t b = parse_hex_u32(p, &p) & 0xFFU;
                            hw_led_set_manual(1);
                            board_logo_set_rgb((uint8_t)r, (uint8_t)g, (uint8_t)b);
                            usb_cdc_puts("LOGO RGB updated\r\n");
                        } else if (str_eq(cmd_buf, "strip") || str_starts(cmd_buf, "strip ")) {
                            const char *sa = cmd_buf + 5;
                            while (*sa == ' ') sa++;
                            if (str_eq(sa, "force")) {
                                hw_led_set_strip_gate(HW_STRIP_GATE_FORCE_ON);
                                usb_cdc_puts("PA8 Dock Strip -> FORCE ON\r\n");
                            } else if (str_eq(sa, "off")) {
                                hw_led_set_strip_gate(HW_STRIP_GATE_FORCE_OFF);
                                usb_cdc_puts("PA8 Dock Strip -> FORCE OFF\r\n");
                            } else if (str_eq(sa, "auto")) {
                                hw_led_set_strip_gate(HW_STRIP_GATE_AUTO);
                                usb_cdc_puts("PA8 Dock Strip -> AUTO (docked only)\r\n");
                            } else {
                                hw_led_status_t ls;
                                hw_led_get_status(&ls);
                                const cfw_strip_cfg_t *sc = &cfw_cfg_get()->strip;
                                usb_cdc_puts("PA8 Strip : gate="); cdc_put_u32(ls.strip_gate);
                                usb_cdc_puts(" act="); cdc_put_u32(ls.strip_active);
                                usb_cdc_puts(" docked="); cdc_put_u32(g_dock.docked);
                                usb_cdc_puts(" pa0="); cdc_put_u32(g_raw.pa0_usb_vbus);
                                usb_cdc_puts(" tx="); cdc_put_u32(ls.strip_tx_cnt);
                                usb_cdc_puts(" sw="); cdc_put_u32(sc->sw);
                                usb_cdc_puts(" eff="); cdc_put_u32(sc->eff_type);
                                usb_cdc_puts(" dir="); cdc_put_u32(sc->eff_dir);
                                usb_cdc_puts(" br="); cdc_put_u32(sc->bright);
                                usb_cdc_puts("% spd="); cdc_put_u32(sc->speed); usb_cdc_puts("\r\n");
                            }
                        } else if (str_eq(cmd_buf, "dock") || str_starts(cmd_buf, "dock ")) {
                            const char *da = cmd_buf + 4;
                            while (*da == ' ') da++;
                            if (str_eq(da, "wake on")) {
                                cfw_cfg_mut()->dock_wake = 1U;
                                cfw_cfg_mark_dirty(now);
                                bt_ble_kr_sync_from_cfg();
                                usb_cdc_puts("Charging dock auto-sleep/wake -> ON (saved)\r\n");
                            } else if (str_eq(da, "wake off")) {
                                cfw_cfg_mut()->dock_wake = 0U;
                                cfw_cfg_mark_dirty(now);
                                bt_ble_kr_sync_from_cfg();
                                usb_cdc_puts("Charging dock auto-sleep/wake -> OFF (saved)\r\n");
                            } else {
                                usb_cdc_puts("Dock      : docked="); cdc_put_u32(g_dock.docked);
                                usb_cdc_puts(" standby="); cdc_put_u32(g_dock.dock_standby);
                                usb_cdc_puts(" wake_cfg="); cdc_put_u32(cfw_cfg_get()->dock_wake);
                                usb_cdc_puts(" vbus="); cdc_put_u32(vbus_stable);
                                usb_cdc_puts(" pa0="); cdc_put_u32(g_raw.pa0_usb_vbus);
                                usb_cdc_puts(" ent="); cdc_put_u32(g_dock.enter_cnt);
                                usb_cdc_puts(" wk="); cdc_put_u32(g_dock.wake_cnt); usb_cdc_puts("\r\n");
                            }
                        } else if (str_eq(cmd_buf, "uboot")) {
                            flush_all_nv_stores();
                            usb_cdc_puts("Entering BR23UBOOT1.00 (4c4a:2342)...\r\n");
                            usb_cdc_flush(80U);
                            /* Give host USB CDC driver (esp. Windows usbser.sys) >= 250ms to close
                             * its COM handle cleanly before USB PHY disconnects (prevents WDF IRP hang). */
                            br23_delay_ms(250U);
                            br23_reboot_to_uboot();
                        } else if (str_eq(cmd_buf, "reboot")) {
                            flush_all_nv_stores();
                            usb_cdc_puts("Rebooting...\r\n");
                            usb_cdc_flush(80U);
                            br23_delay_ms(250U);
                            br23_reboot();
                        } else {
                            usb_cdc_puts("Unknown cmd. Type 'help'.\r\n");
                        }
                    }
                    cmd_len = 0U;
                    if (g_usb_mode == CFW_USB_CDC && stream_period == 0U) {
                        usb_cdc_puts("chitu> ");
                    }
                } else if ((ch == 0x08 || ch == 0x7F) && cmd_len > 0U) {
                    cmd_len--;
                    usb_cdc_puts("\b \b");
                } else if (ch >= 0x20 && ch < 0x7F && cmd_len + 1U < sizeof(cmd_buf)) {
                    cmd_buf[cmd_len++] = (char)ch;
                    if (stream_period == 0U) {
                        usb_cdc_putc((char)ch);
                    }
                }
            }
        } else {
            prev_dtr = 0;
        }

        /* 7. Stock-Aligned Button Combos, Wireless Arbitration & Auto-Sleep every 200 ms */
        if ((uint32_t)(now - last_combo_ms) >= 200U) {
            last_combo_ms = now;
            uint32_t rb         = g_raw_state.buttons;
            int      a_cal_rise = hw_input_fast_edge_consume_stick_cal_a(&fast_edges);
            int      home_rise  = hw_input_fast_edge_consume_home(&fast_edges);

            /* Finish active physical stick calibration on latched 'A' press */
            if (hw_input_stick_cal_is_active() && a_cal_rise) {
                hw_stick_cal_t new_sc;
                int sc_ok = hw_input_stick_cal_finish(&new_sc);
                bt_ble_kr_notify_stick_cal_done(sc_ok);
                if (sc_ok) {
                    cfw_cfg_t *cfg = cfw_cfg_mut();
                    cfg->stick_cal_valid = 1U;
                    cfg->stick_cal       = new_sc;
                    cfw_cfg_mark_dirty(now);
                    hw_haptics_test_pulse(3U, 180U, 50U, 140U, now);
                    if (g_raw.mode_switch != MODE_SW_OFF && !vbus_stable) {
                        /* Power off cleanly after standalone unplugged stick calibration */
                        (void)hw_power_enter_soft_poweroff(HW_SLEEP_HOST_HCI_SLEEP, 0);
                    }
                }
            }

            /* USB Firmware Update recovery combo:
             *   Hold X + Y + Home for 2.0s (10 ticks) while USB VBUS is connected -> BR23UBOOT1.00 */
            if (vbus_stable && rb == (GP_BTN_X | GP_BTN_Y | GP_BTN_HOME)) {
                uboot_combo_cnt++;
                if (uboot_combo_cnt >= 10U) {
                    flush_all_nv_stores();
                    set_leds(0x0FU);
                    br23_delay_ms(80U);
                    br23_reboot_to_uboot();
                }
            } else {
                uboot_combo_cnt = 0U;

                /* OFF + USB VBUS: Hold Home alone for 3.0s (15 ticks, well under BR23 8s PB1 LPRST) -> unlock USB CDC debug console */
#if defined(BOARD_PRO2HD)
                if (sw_stable == MODE_SW_OFF && vbus_stable && !cdc_unlocked && rb == GP_BTN_HOME) {
                    cdc_hold_cnt++;
                    if (cdc_hold_cnt >= 15U) {
                        cdc_hold_cnt = 0U;
                        cdc_unlocked = 1U;
                        hw_haptics_test_pulse(3U, 180U, 45U, 140U, now);
                        switch_usb_mode(CFW_USB_CDC, 1);
                    }
                } else {
                    cdc_hold_cnt = 0U;
                }
#else
                (void)cdc_hold_cnt;
#endif

                bt_core_status_t bts;
                bt_core_get_status(&bts);
                uint8_t is_game_usb = (g_usb_mode != CFW_USB_CDC
                                       && g_usb_mode != CFW_USB_OFF_CHARGE) ? 1U : 0U;
#if CF_XBOX_BT_BLE
                uint8_t wl_game_conn = (bt_edr_switch1_is_connected()
                                        || (bts.ble_conn_handle != 0U
                                            && bts.ble_mode == BT_BLE_MODE_XBOX_HOGP)) ? 1U : 0U;
                uint8_t game_bt_active = (bt_edr_switch1_is_connected() || bts.edr_connected
                                          || bts.edr_mode != BT_EDR_MODE_OFF
                                          || (sw_stable == MODE_SW_PC_BT && !g_cdc_ble_override
                                              && bts.ble_mode == BT_BLE_MODE_XBOX_HOGP)) ? 1U : 0U;
#else
                uint8_t wl_game_conn = bt_edr_switch1_is_connected() ? 1U : 0U;
                uint8_t game_bt_active = (bt_edr_switch1_is_connected() || bts.edr_connected
                                          || bts.edr_mode != BT_EDR_MODE_OFF) ? 1U : 0U;
#endif
                uint8_t edr_busy = (bt_edr_switch1_is_connected() || bts.edr_connected) ? 1U : 0U;
                cfw_arb_out_t arb_out;
                cfw_arb_eval(&g_arb, now, vbus_stable,
                             usb_core_is_configured() ? 1U : 0U,
                             is_game_usb, pair_forced, game_bt_active, edr_busy, &arb_out);
                uint8_t wired_act      = arb_out.wired_act;
                uint8_t wired_suppress = arb_out.wired_suppress;
                uint8_t any_bt_conn    = (wl_game_conn || bts.ble_conn_handle != 0U) ? 1U : 0U;

                /* Charging Dock Auto-Standby / Lift-Off Wake FSM:
                 *   - Seated on dock (PB5=1 && PA0=0 && !USB): drives PA8 strip; when dock_wake=1,
                 *     disconnects active game wireless links while keeping Mobapad App BLE alive.
                 *   - Lifted off dock: blanks PA8 strip and immediately triggers wireless auto-reconnect. */
                {
                    hw_dock_in_t din;
                    din.vbus_stable   = vbus_stable;
                    din.pa0_usb_vbus  = g_raw.pa0_usb_vbus;
                    din.usb_active    = (wired_act || g_usb_mode == CFW_USB_CDC || cdc_unlocked) ? 1U : 0U;
                    din.dock_wake_en  = cfw_cfg_get()->dock_wake ? 1U : 0U;
                    din.is_off_switch = (sw_stable == MODE_SW_OFF && !cdc_unlocked) ? 1U : 0U;
                    hw_dock_event_t dock_ev = hw_dock_tick(&g_dock, now, &din);
                    if (dock_ev == HW_DOCK_EV_ENTER_STANDBY) {
                        hw_haptics_stop();
                        hw_nfc_power_down();
                        pair_forced     = 0U;
                        edr_reconn_rem  = 0U;
                        edr_reconn_next = 0U;
                        prev_wired_act  = 0xFFU;
                        bt_core_edr_disconnect();
                        bt_core_set_edr_mode(BT_EDR_MODE_OFF);
#if CF_XBOX_BT_BLE
                        if (sw_stable != MODE_SW_OFF && !g_cdc_ble_override) {
                            if (bts.ble_mode == BT_BLE_MODE_XBOX_HOGP) {
                                bt_core_ble_disconnect();
                            }
                            bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                        }
#endif
                    } else if (dock_ev == HW_DOCK_EV_LEAVE_WAKE) {
                        hw_power_note_activity(now);
                        hw_imu_request_reinit();
                        pair_forced     = 0U;
                        edr_reconn_rem  = 0U;
                        edr_reconn_next = 0U;
                        prev_wired_act  = 0xFFU;
                    }
                }

                /* Wireless Manual Power-Off:
                 *   Hold Home alone for 5.0s (25 ticks) while wirelessly connected & unplugged */
                int home_alone = (rb == GP_BTN_HOME) ? 1 : 0;
                int cfg_home   = (rb == (GP_BTN_CFG | GP_BTN_HOME)) ? 1 : 0;
                if (sw_stable != MODE_SW_OFF && !vbus_stable && wl_game_conn && home_alone) {
                    sleep_hold_cnt++;
                    if (sleep_hold_cnt >= 25U) {
                        sleep_hold_cnt = 0U;
                        hw_haptics_test_pulse(3U, 130U, 40U, 100U, now);
                        br23_delay_ms(110U);
                        (void)hw_power_enter_soft_poweroff(HW_SLEEP_HOST_HCI_SLEEP, 0);
                    }
                } else {
                    sleep_hold_cnt = 0U;
                }

                /* Stock 0.22 Wireless Pairing:
                 *   Hold CFG alone 2.0s (Switch Sync button), CFG + Home 2.0s (10 ticks),
                 *   or Home alone 3.0s (15 ticks) while disconnected (suppressed during dock standby) */
                int cfg_alone = (rb == GP_BTN_CFG && g_raw_state.dpad == 8U
                                 && !cfw_input_cfg_pair_inhibited()) ? 1 : 0;
                if (sw_stable != MODE_SW_OFF && !g_dock.dock_standby
                    && ((home_alone && !wired_act && !wl_game_conn) || cfg_home || cfg_alone)) {
                    pair_hold_cnt++;
                    uint8_t thresh = (cfg_home || cfg_alone) ? 10U : 15U;
                    if (pair_hold_cnt == thresh) {
                        pair_forced     = 1U;
                        sw_wake_pending = 0U;
                        edr_reconn_rem  = 0U;
                        prev_wired_act  = 0xFFU;
#if CF_XBOX_BT_BLE
                        if (sw_stable == MODE_SW_PC_BT) {
                            bt_core_ble_disconnect();
                            bt_core_ble_clear_bonds();
                        } else
#endif
                        {
                            bt_core_edr_disconnect();
                        }
                        hw_haptics_test_pulse(3U, 180U, 45U, 120U, now);
                    }
                } else {
                    pair_hold_cnt = 0U;
                }

                /* Wired <-> Wireless <-> Dock Standby auto-arbitration in NS & XBOX modes */
                if (sw_stable != MODE_SW_OFF && bts.init_ok) {
                    if (bt_edr_switch1_is_connected()) {
                        sw_wake_pending = 0U;
                        edr_reconn_rem  = 0U;
                        edr_reconn_next = 0U;
                        if (bt_core_edr_wake_is_active()) {
                            bt_core_edr_wake_cancel();
                        }
                    }
                    {
                        uint8_t wake_acked = 0U;
                        if (bt_core_edr_wake_consume_done(&wake_acked)) {
                            if (sw_wake_pending && sw_stable == MODE_SW_SWITCH
                                && !wired_suppress && !g_dock.dock_standby && !pair_forced
                                && !bt_edr_switch1_is_connected()) {
                                sw_wake_pending = 0U;
                                edr_reconn_rem  = wake_acked ? 2U : 3U;
                                /* When wake_acked==1, bt_edr_switch_wake handles auth/encryption,
                                 * clean wake-ACL release, and the first reconnect page; when
                                 * wake_acked==0 (e.g. console already awake), page immediately! */
                                edr_reconn_next = wake_acked ? (now + 6500U) : now;
                            } else {
                                sw_wake_pending = 0U;
                            }
                        }
                    }
                    /* Clear pair_forced ONLY on rising edge of a new wireless connection or USB plug-in
                     * (so CFG+Home while already connected isn't canceled before async HCI disconnect finishes) */
                    if ((wl_game_conn && !prev_wl_game_conn)
                        || (wired_act && !prev_wired_state)) {
                        pair_forced = 0U;
                    }
                    if (arb_out.retrigger_arb) {
                        prev_wired_act = 0xFFU;
                    }
                    uint8_t key = (uint8_t)((sw_stable << 4) | (g_dock.dock_standby << 2)
                                            | (wired_suppress << 1) | pair_forced);
                    if (!arb_out.wait_edr_teardown && key != prev_wired_act) {
                        prev_wired_act = key;
                        if (g_dock.dock_standby) {
                            /* Seated on charging dock with dock_wake=1: keep game wireless links OFF
                             * while leaving Mobapad App BLE active for live RGB strip customization. */
                            sw_wake_pending = 0U;
                            edr_reconn_rem  = 0U;
                            edr_reconn_next = 0U;
                            bt_core_edr_disconnect();
                            bt_core_set_edr_mode(BT_EDR_MODE_OFF);
                            if (!g_cdc_ble_override) {
#if CF_XBOX_BT_BLE
                                if (bts.ble_mode == BT_BLE_MODE_XBOX_HOGP) {
                                    bt_core_ble_disconnect();
                                }
#endif
                                bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                            }
                        } else if (sw_stable == MODE_SW_SWITCH) {
                            bt_core_set_edr_profile(BT_EDR_PROF_SWITCH1);
                            if (!g_cdc_ble_override) {
                                bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                            }
                            if (pair_forced) {
                                sw_wake_pending = 0U;
                                edr_reconn_rem  = 0U;
                                bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
                            } else if (!wired_suppress) {
                                if (!bt_edr_switch1_is_connected()
                                    && bt_bond_store_get_last_edr_ex(0U, 0)) {
                                    bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
                                    if (bt_core_edr_wake_switch(BT_SW_WAKE_DEFAULT_MS) == 0) {
                                        sw_wake_pending = 1U;
                                        edr_reconn_rem  = 0U;
                                        edr_reconn_next = 0U;
                                    } else {
                                        sw_wake_pending = 0U;
                                        edr_reconn_rem  = 3U;
                                        edr_reconn_next = now + (arb_out.retrigger_arb ? 350U : 200U);
                                    }
                                } else if (!bt_edr_switch1_is_connected()) {
                                    /* No Switch host bonded yet -> auto-discoverable pairing (2 Hz blink) */
                                    sw_wake_pending = 0U;
                                    edr_reconn_rem  = 0U;
                                    pair_forced     = 1U;
                                    prev_wired_act  = (uint8_t)((sw_stable << 4) | (wired_suppress << 1) | pair_forced);
                                    bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
                                } else {
                                    bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
                                }
                            } else {
                                sw_wake_pending = 0U;
                                edr_reconn_rem  = 0U;
                                edr_reconn_next = 0U;
                                bt_core_edr_disconnect();
                                bt_core_set_edr_mode(BT_EDR_MODE_OFF);
                            }
                        } else if (sw_stable == MODE_SW_PC_BT) {
                            sw_wake_pending = 0U;
#if CF_XBOX_BT_BLE
                            /* Xbox Series BLE Edition: wireless = 045E:0B13 BLE (no App BLE); wired = App BLE */
                            edr_reconn_rem = 0U;
                            bt_core_set_edr_mode(BT_EDR_MODE_OFF);
                            if (!g_cdc_ble_override) {
                                if (pair_forced || !wired_suppress) {
                                    if (!pair_forced && !wl_game_conn && !bt_sdk_bond_has_ble()) {
                                        pair_forced    = 1U;
                                        prev_wired_act = (uint8_t)((sw_stable << 4) | (wired_suppress << 1) | pair_forced);
                                    }
                                    bt_core_set_ble_mode(BT_BLE_MODE_XBOX_HOGP);
                                } else {
                                    bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                                }
                            }
#else
                            /* Standard Dual-BT Edition: wireless = Classic BT Xbox 045E:02E0 + Concurrent App BLE */
                            bt_core_set_edr_profile(BT_EDR_PROF_XBOX);
                            if (!g_cdc_ble_override) {
                                bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                            }
                            if (pair_forced) {
                                edr_reconn_rem = 0U;
                                bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
                            } else if (!wired_suppress) {
                                if (!bt_edr_switch1_is_connected()
                                    && bt_bond_store_get_last_edr_ex(1U, 0)) {
                                    bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
                                    edr_reconn_rem  = 3U;
                                    edr_reconn_next = now + (arb_out.retrigger_arb ? 350U : 200U);
                                } else if (!bt_edr_switch1_is_connected()) {
                                    /* No Xbox host bonded yet -> auto-discoverable pairing (2 Hz blink) */
                                    edr_reconn_rem = 0U;
                                    pair_forced    = 1U;
                                    prev_wired_act = (uint8_t)((sw_stable << 4) | (wired_suppress << 1) | pair_forced);
                                    bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
                                } else {
                                    bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
                                }
                            } else {
                                edr_reconn_rem  = 0U;
                                edr_reconn_next = 0U;
                                bt_core_edr_disconnect();
                                bt_core_set_edr_mode(BT_EDR_MODE_OFF);
                            }
#endif
                        }
                    }

                    /* Continuous state-level invariant: while USB game mode (or its enum hold)
                     * is active and manual pairing is not forced, kick off any stray or
                     * late-arriving game BT link so USB + BT double-connection cannot persist. */
                    if (!g_dock.dock_standby && arb_out.kick_game_bt) {
                        sw_wake_pending = 0U;
                        edr_reconn_rem  = 0U;
                        edr_reconn_next = 0U;
                        bt_core_edr_disconnect();
                        bt_core_set_edr_mode(BT_EDR_MODE_OFF);
#if CF_XBOX_BT_BLE
                        if (sw_stable == MODE_SW_PC_BT && !g_cdc_ble_override
                            && bts.ble_mode == BT_BLE_MODE_XBOX_HOGP) {
                            bt_core_ble_disconnect();
                            bt_core_set_ble_mode(BT_BLE_MODE_MOBAPAD_KR);
                        }
#endif
                    }

                    /* Short tap on Home while wireless & disconnected -> active wake/reconnect
                     * (also exits auto-fallback pairing back into active wake/reconnect if bonded). */
                    uint8_t prof_idx = (sw_stable == MODE_SW_PC_BT) ? 1U : 0U;
                    int can_edr_page = (sw_stable == MODE_SW_SWITCH)
#if !CF_XBOX_BT_BLE
                                    || (sw_stable == MODE_SW_PC_BT)
#endif
                                    ;
                    if (can_edr_page && !wired_suppress && !g_dock.dock_standby
                        && !sw_wake_pending && !bt_core_edr_wake_is_active()
                        && !bt_edr_switch1_is_connected() && home_rise
                        && bt_bond_store_get_last_edr_ex(prof_idx, 0)) {
                        if (pair_forced) {
                            pair_forced    = 0U;
                            prev_wired_act = (uint8_t)((sw_stable << 4) | (g_dock.dock_standby << 2)
                                                       | (wired_suppress << 1) | pair_forced);
                            bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
                        }
                        if (sw_stable == MODE_SW_SWITCH
                            && bt_core_edr_wake_switch(BT_SW_WAKE_DEFAULT_MS) == 0) {
                            sw_wake_pending = 1U;
                            edr_reconn_rem  = 0U;
                            edr_reconn_next = 0U;
                        } else {
                            edr_reconn_rem  = 3U;
                            edr_reconn_next = now;
                        }
                    }

                    if (!g_dock.dock_standby && !wired_suppress && !sw_wake_pending
                        && edr_reconn_rem > 0U && !bt_edr_switch1_is_connected()
                        && (int32_t)(now - edr_reconn_next) >= 0) {
                        (void)bt_core_edr_reconnect();
                        edr_reconn_rem--;
                        if (edr_reconn_rem == 0U) {
                            /* After final reconnect page finishes (5.12s page timeout + margin),
                             * fall back to discoverable pairing automatically if still disconnected. */
                            edr_reconn_next = now + 6000U;
                        } else {
                            edr_reconn_next = now + 6500U;
                        }
                    } else if (!g_dock.dock_standby && !sw_wake_pending
                               && edr_reconn_rem == 0U && edr_reconn_next != 0U
                               && can_edr_page && !wired_suppress && !pair_forced
                               && !bt_edr_switch1_is_connected()
                               && (int32_t)(now - edr_reconn_next) >= 0) {
                        edr_reconn_next = 0U;
                        pair_forced     = 1U;
                        prev_wired_act  = 0xFFU;
                    }
                }
                prev_wl_game_conn = wl_game_conn;
                prev_wired_state  = wired_act;

                uint8_t is_conn = (wired_act || any_bt_conn) ? 1U : 0U;
                uint8_t is_off  = (sw_stable == MODE_SW_OFF && !cdc_unlocked) ? 1U : 0U;
                if (wired_act || (g_usb_mode == CFW_USB_CDC && usb_cdc_dtr_active())) {
                    hw_power_note_activity(now);
                }
                hw_sleep_reason_t sr = hw_power_eval_sleep(now, vbus_stable, is_off, is_conn);
                if (sr != HW_SLEEP_NONE) {
                    (void)hw_power_enter_soft_poweroff(sr, 0);
                }
            }
            wdt_clear();
        }

        /* 8. 20 Hz (50 ms) Unified 12-Tier LOGO + PA8 Strip + P1-P4 Player LED Engine */
        if ((uint32_t)(now - last_led_ms) >= 50U) {
            last_led_ms = now;
            hw_power_info_t    pw;
            bt_core_status_t   bts;
            cfw_input_status_t is;
            hw_power_get_info(&pw);
            bt_core_get_status(&bts);
            cfw_input_get_status(&is);

            uint8_t op_blinks = 0U;
            (void)cfw_input_consume_op_flash(&op_blinks);

            hw_led_input_t li;
            li.uboot_combo_cnt  = uboot_combo_cnt;
            li.stick_cal_active = hw_input_stick_cal_is_active();
            li.imu_cal_active   = hw_imu_cal_is_active();
            li.macro_rec_active = (is.macro_recording == (uint8_t)CFW_MACRO_REC_ON_CTRL) ? 1U : 0U;
            li.turbo_firing     = is.turbo_firing;
            li.turbo_rate_hz    = is.turbo_rate_hz;
            li.op_flash_blinks  = op_blinks;
            li.docked           = g_dock.docked;
            li.dock_standby     = g_dock.dock_standby;
            li.charging         = pw.charging;
            li.charge_full      = pw.charge_full;
            li.low_batt         = pw.low_batt;
            li.crit_low_batt    = pw.crit_low_batt;
            li.plug_flash_trig  = (uint8_t)hw_power_consume_plug_flash();
            li.home_pressed     = ((g_raw_state.buttons & GP_BTN_HOME) != 0U) ? 1U : 0U;
            li.pairing          = pair_forced;
            li.connected        = 0U;
            li.host_led_mask    = 0x01U;
            li.switch_home_led  = 0U;

            li.off_charge = (g_usb_mode == CFW_USB_OFF_CHARGE) ? 1U : 0U;
#if defined(BOARD_PRO2HD)
            int usb_ok = (vbus_stable && usb_core_is_configured()) ? 1 : 0;
#else
            int usb_ok = usb_core_is_configured() ? 1 : 0;
#endif

            if (g_usb_mode == CFW_USB_CDC) {
                li.mode = (uint8_t)HW_LED_MODE_CDC;
            } else if (g_usb_mode == CFW_USB_XBOX360 || g_usb_mode == CFW_USB_XBOX_GIP) {
                li.mode = (g_usb_mode == CFW_USB_XBOX360)
                        ? (uint8_t)HW_LED_MODE_XBOX360
                        : (uint8_t)HW_LED_MODE_XBOX_GIP;
                if (g_usb_mode == CFW_USB_XBOX360 && usb_ok) {
                    li.connected     = 1U;
                    li.host_led_mask = usb_xbox360_get_led_mask();
                } else if (g_usb_mode == CFW_USB_XBOX_GIP && usb_ok && usb_xbox_gip_is_active()) {
                    li.connected     = 1U;
                    li.host_led_mask = usb_xbox_gip_get_led_mask();
                }
#if CF_XBOX_BT_BLE
                else if (bts.ble_conn_handle != 0U && bts.ble_mode == BT_BLE_MODE_XBOX_HOGP) {
                    li.connected     = 1U;
                    li.host_led_mask = 0x01U;
                }
#else
                else if (bt_edr_switch1_is_connected() && bt_edr_get_profile() == 1U) {
                    li.connected     = 1U;
                    li.host_led_mask = 0x01U;
                }
#endif
            } else {
                li.mode = (uint8_t)HW_LED_MODE_SWITCH1;
                if (usb_ok && usb_switch1_is_hid_active()) {
                    li.connected       = 1U;
                    li.host_led_mask   = usb_switch1_get_led_mask();
                    li.switch_home_led = usb_switch1_get_home_led();
                } else if (bt_edr_switch1_is_connected() && bt_edr_get_profile() == 0U) {
                    li.connected       = 1U;
                    li.host_led_mask   = bt_edr_switch1_get_led_mask();
                    li.switch_home_led = bt_edr_switch1_get_home_led();
                }
            }

            hw_led_tick(now, &li);
        }

        /* 9. Safe CPU WFI (`idle`) between 1 ms Timer0 / USB / BT IRQs once BT init completes */
        {
            bt_core_status_t idle_bts;
            bt_core_get_status(&idle_bts);
            if ((!idle_bts.started || idle_bts.init_ok) && br23_millis() == now) {
                __asm__ volatile("idle");
            }
        }
    }
}
