/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Power Management, PB4 Battery/Charge FSM & P33 Deep Sleep.
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "asm/br23.h"
#include "asm/power_interface.h"
#include "board_cfg.h"
#include "br23_irq.h"
#include "bt_ble_kr.h"
#include "bt_core.h"
#include "cfw_cfg_store.h"
#include "hw_haptics.h"
#include "hw_led.h"
#include "hw_nfc.h"
#include "hw_power.h"

extern uint8_t p33_rx_1byte(uint16_t addr);
extern void    p33_tx_1byte(uint16_t addr, uint8_t data);
extern void    wdt_close(void);
extern void    usb_iomode(uint32_t enable);

/* BR23 GPIO indices (from asm/gpio.h) without pulling conflicting inline helpers */
#define CFW_IO_PORTA_10  10U  /* DevBoard wakeup key */
#define CFW_IO_PORTB_01  17U  /* Pro2-HD Home button (Pin 9, FALLING wakeup) */
#define CFW_IO_PORTB_05  21U  /* Pro2-HD VBUS 5V detect (Pin 48, RISING wakeup) */

/* P33 RTC-domain PR0/PR1 registers */
#define R3_PR_DIR_ADDR   0x809AU
#define R3_PR_DIE_ADDR   0x809BU
#define R3_PR_PU_ADDR    0x809CU
#define R3_PR_PD_ADDR    0x809DU

/* Disconnected wireless idle timeout (30 s) */
#define DISCONN_SLEEP_MS       30000U
/* Sustained OFF switch hold before P33 deep sleep so NS <-> PC slides never kill power mid-slide */
#define OFF_SW_SLEEP_DELAY_MS  700U

/* Stock 0.22 voltage thresholds on PB4 (1:2 battery divider + charger STAT pull-down) */
#define PB4_FULL_MV      1800U  /* >= 1.80 V on PB4 while VBUS=1 -> charger terminated (Full) */
#define PB4_LOW_SET_MV   1790U  /* <= 1.79 V (3.58 V cell) while VBUS=0 -> low battery alert */
#define PB4_LOW_CLR_MV   1825U  /* >= 1.825 V (3.65 V cell) hysteresis clear */
#define PB4_CRIT_MV      1694U  /* <= 1.694 V (3.39 V cell) sustained -> auto poweroff */

static const struct sub_wakeup g_wkup_sub = {
    .attribute = BLUETOOTH_RESUME,
};

static const struct charge_wakeup g_wkup_charge = {
    .attribute = BLUETOOTH_RESUME,
};

#if defined(BOARD_PRO2HD)
static const struct port_wakeup g_wkup_vbus = {
    .pullup_down_enable = 0U,
    .edge               = RISING_EDGE,
    .attribute          = BLUETOOTH_RESUME,
    .iomap              = CFW_IO_PORTB_05,
    .filter_enable      = 0U, /* Must stay 0: soft poweroff stops LRC clock used by P3_PORT_FLT */
};

static const struct port_wakeup g_wkup_home = {
    .pullup_down_enable = 1U,
    .edge               = FALLING_EDGE,
    .attribute          = BLUETOOTH_RESUME,
    .iomap              = CFW_IO_PORTB_01,
    .filter_enable      = 0U, /* Must stay 0: async edge wakeup works with LRC disabled */
};

static const struct wakeup_param g_wkup_param = {
    .filter  = PORT_FLT_NULL,
    .port    = {
        [0] = &g_wkup_vbus,
        [1] = &g_wkup_home,
    },
    .sub     = &g_wkup_sub,
    .charge  = &g_wkup_charge,
};
#else
static const struct port_wakeup g_wkup_devkey = {
    .pullup_down_enable = 1U,
    .edge               = FALLING_EDGE,
    .attribute          = BLUETOOTH_RESUME,
    .iomap              = CFW_IO_PORTA_10,
    .filter_enable      = 0U,
};

static const struct wakeup_param g_wkup_param = {
    .filter  = PORT_FLT_NULL,
    .port    = {
        [0] = &g_wkup_devkey,
    },
    .sub     = &g_wkup_sub,
    .charge  = &g_wkup_charge,
};
#endif

static hw_power_info_t g_pwr;
#if defined(BOARD_PRO2HD)
static uint16_t        g_pb4_ring[4];
static uint8_t         g_pb4_ring_idx;
static uint8_t         g_pb4_ring_cnt;
#endif
static uint32_t        g_last_act_ms;
static uint32_t        g_crit_start_ms;
static uint32_t        g_off_start_ms;
static uint8_t         g_off_timer_active;
static uint8_t         g_prev_vbus;
static uint8_t         g_plug_flash_pending;
static uint8_t         g_wkup_inited;

static uint8_t mv_to_pct(uint16_t mv)
{
    /* Piecewise-linear LiPo discharge curve */
    if (mv >= 4100U) return 100U;
    if (mv >= 3900U) return (uint8_t)(75U + (((uint32_t)(mv - 3900U) * 25U) / 200U));
    if (mv >= 3600U) return (uint8_t)(50U + (((uint32_t)(mv - 3600U) * 25U) / 300U));
    if (mv >= 3500U) return (uint8_t)(25U + (((uint32_t)(mv - 3500U) * 25U) / 100U));
    if (mv >= 3390U) return (uint8_t)(5U  + (((uint32_t)(mv - 3390U) * 20U) / 110U));
    if (mv <= 3300U) return 0U;
    return (uint8_t)(((uint32_t)(mv - 3300U) * 5U) / 90U);
}

static void pwr_softoff_sdk_callback(void)
{
    /* Enable registered hardware wakeup edge detectors (channels match port[0..1] 1:1) */
#if defined(BOARD_PRO2HD)
    power_wakeup_index_enable(0U);
    power_wakeup_index_enable(1U);
#else
    power_wakeup_index_enable(0U);
#endif
}

static void pin_in_pu(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->DIE |=  m;
    port->DIR |=  m;
    port->PD  &= ~m;
    port->PU  |=  m;
}

#if defined(BOARD_PRO2HD)
static void pin_in_pd(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->DIE |=  m;
    port->DIR |=  m;
    port->PU  &= ~m;
    port->PD  |=  m;
}

static void pin_out_low(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->PU  &= ~m;
    port->PD  &= ~m;
    port->HD  &= ~m;
    port->HD0 &= ~m;
    port->DIE |=  m;
    port->OUT &= ~m;
    port->DIR &= ~m;
}

static void pin_hiz(JL_PORT_FLASH_TypeDef *port, uint32_t bit)
{
    uint32_t m = 1U << bit;
    port->DIR |=  m;
    port->DIE &= ~m;
    port->PU  &= ~m;
    port->PD  &= ~m;
}
#endif

void hw_power_early_init(void)
{
    if (g_wkup_inited) {
        return;
    }

    g_pwr.reset_src = power_reset_source_dump();

    /* Register BR23 P33 wakeup table, release P33 IO pad latch (P3_ANA_LAT),
     * and capture wakeup source BEFORE disabling runtime edge IRQs. */
    power_wakeup_init(&g_wkup_param);
    g_pwr.wkup_src = get_wakeup_source();
#if defined(BOARD_PRO2HD)
    power_wakeup_index_disable(0U);
    power_wakeup_index_disable(1U);
#else
    power_wakeup_index_disable(0U);
#endif
    power_set_callback(0U, NULL, NULL, pwr_softoff_sdk_callback);
    g_wkup_inited = 1U;
}

void hw_power_init(uint8_t init_vbus)
{
    if (!g_wkup_inited) {
        hw_power_early_init();
    }

    g_pwr.state        = (uint8_t)HW_PWR_ACTIVE;
    g_pwr.sleep_min    = 10U; /* Stock 0.22 default: 10 minutes */
    g_pwr.vbus_online  = init_vbus ? 1U : 0U;
    g_pwr.battery_pct  = 100U;
    g_pwr.filt_vbat_mv = 4000U;
#if defined(BOARD_PRO2HD)
    g_pb4_ring_idx     = 0U;
    g_pb4_ring_cnt     = 0U;
#endif
    g_last_act_ms        = br23_millis();
    g_crit_start_ms      = 0U;
    g_off_start_ms       = 0U;
    g_off_timer_active   = 0U;
    g_prev_vbus          = g_pwr.vbus_online;
    g_plug_flash_pending = 0U;

    /* Take initial battery sample right at boot */
    hw_power_poll_battery(g_last_act_ms, init_vbus, 0U);
}

void hw_power_poll_battery(uint32_t now_ms, uint8_t vbus, uint8_t motor_busy)
{
    (void)now_ms;
    uint16_t pb4_mv = 0U, sys_mv = 0U, vbg_raw = 0U, pb4_raw = 0U;
    bt_sdk_sample_battery_raw(&pb4_mv, &sys_mv, &vbg_raw, &pb4_raw);

    g_pwr.sample_cnt++;
    g_pwr.vbg_raw     = vbg_raw;
    g_pwr.pb4_raw     = pb4_raw;
    g_pwr.pb4_mv      = pb4_mv;
    g_pwr.sys_vbat_mv = sys_mv;
    g_pwr.vbus_online = vbus ? 1U : 0U;

    /* Detect USB plug-in transition (0 -> 1) -> queue 2x charge notice flash */
    if (g_pwr.vbus_online && !g_prev_vbus) {
        g_plug_flash_pending = 1U;
    }
    g_prev_vbus = g_pwr.vbus_online;

#if defined(BOARD_PRO2HD)
    if (pb4_mv >= 500U && pb4_mv <= 2500U) {
        g_pwr.using_pb4 = 1U;
        g_pb4_ring[g_pb4_ring_idx] = pb4_mv;
        g_pb4_ring_idx = (uint8_t)((g_pb4_ring_idx + 1U) & 3U);
        if (g_pb4_ring_cnt < 4U) {
            g_pb4_ring_cnt++;
        }
        uint32_t sum = 0U;
        for (uint8_t i = 0U; i < g_pb4_ring_cnt; i++) {
            sum += g_pb4_ring[i];
        }
        uint16_t avg = (uint16_t)(sum / g_pb4_ring_cnt);
        g_pwr.pb4_avg_mv = avg;

        if (g_pwr.vbus_online) {
            /* Plugged in: clear battery-low alarms, evaluate PB4 charger full vs charging */
            g_pwr.low_batt      = 0U;
            g_pwr.crit_low_batt = 0U;
            g_pwr.low_cnt       = 0U;
            g_pwr.crit_cnt      = 0U;
            g_crit_start_ms     = 0U;

            if (avg >= PB4_FULL_MV) {
                g_pwr.chg_cnt = 0U;
                if (g_pwr.full_cnt < 10U) {
                    g_pwr.full_cnt++;
                }
                if (g_pwr.full_cnt >= 4U || g_pwr.sample_cnt <= 2U) {
                    g_pwr.charge_full = 1U;
                    g_pwr.charging    = 0U;
                }
                uint32_t est = (uint32_t)avg * 2U;
                if (g_pwr.charge_full) {
                    est = 4200U; /* 1S LiPo full ceiling (PB4 floats >2.1V under VBUS when STAT releases) */
                } else if (est > 4200U) {
                    est = 4200U;
                }
                g_pwr.filt_vbat_mv = (uint16_t)est;
                g_pwr.battery_pct  = g_pwr.charge_full ? 100U : mv_to_pct((uint16_t)est);
            } else {
                g_pwr.full_cnt = 0U;
                if (g_pwr.chg_cnt < 10U) {
                    g_pwr.chg_cnt++;
                }
                if (g_pwr.chg_cnt >= 3U || g_pwr.sample_cnt <= 2U) {
                    g_pwr.charge_full = 0U;
                    g_pwr.charging    = 1U;
                }
                /* While charger IC pulls down PB4, estimated cell voltage ~= pb4_mv * 3 */
                uint32_t est = (uint32_t)avg * 3U;
                if (est > 4100U) {
                    est = 4100U;
                }
                g_pwr.filt_vbat_mv = (uint16_t)est;
                g_pwr.battery_pct  = mv_to_pct((uint16_t)est);
                if (g_pwr.battery_pct >= 100U) {
                    g_pwr.battery_pct = 99U; /* Reserve 100% for charge_full */
                }
            }
        } else {
            /* Unplugged on LiPo battery: exact 1:2 divider (cell_mv = avg * 2) */
            g_pwr.charging    = 0U;
            g_pwr.charge_full = 0U;
            g_pwr.full_cnt    = 0U;
            g_pwr.chg_cnt     = 0U;
            g_pwr.filt_vbat_mv = (uint16_t)((uint32_t)avg * 2U);
            g_pwr.battery_pct  = mv_to_pct(g_pwr.filt_vbat_mv);

            /* Suppress low/critical triggers while linear motors cause transient IR drop */
            if (!motor_busy) {
                if (avg <= PB4_LOW_SET_MV) {
                    if (g_pwr.low_cnt < 20U) {
                        g_pwr.low_cnt++;
                    }
                    if (g_pwr.low_cnt >= 6U) {
                        g_pwr.low_batt = 1U;
                    }
                } else if (avg >= PB4_LOW_CLR_MV) {
                    g_pwr.low_cnt  = 0U;
                    g_pwr.low_batt = 0U;
                }

                if (avg <= PB4_CRIT_MV) {
                    if (g_pwr.crit_cnt < 25U) {
                        g_pwr.crit_cnt++;
                    }
                    if (g_pwr.crit_cnt >= 20U) {
                        g_pwr.crit_low_batt = 1U;
                    }
                } else if (g_pwr.crit_cnt > 0U) {
                    g_pwr.crit_cnt--;
                }
            }
        }
        return;
    }
#endif

    /* Fallback path (BOARD_DEVBOARD or unpopulated PB4 divider): internal 1/4 VBAT */
    (void)motor_busy;
    g_pwr.using_pb4     = 0U;
    g_pwr.pb4_avg_mv    = pb4_mv;
    g_pwr.filt_vbat_mv  = sys_mv;
    g_pwr.battery_pct   = mv_to_pct(sys_mv);
    g_pwr.charging      = g_pwr.vbus_online ? 1U : 0U;
    g_pwr.charge_full   = 0U;
    g_pwr.low_batt      = 0U;
    g_pwr.crit_low_batt = 0U;
}

void hw_power_note_activity(uint32_t now_ms)
{
    g_last_act_ms = now_ms;
    g_pwr.idle_ms = 0U;
}

void hw_power_set_sleep_min(uint8_t mins)
{
    if (mins > 60U) {
        mins = 60U;
    }
    g_pwr.sleep_min = mins;
}

uint8_t hw_power_get_sleep_min(void)
{
    return g_pwr.sleep_min;
}

int hw_power_consume_plug_flash(void)
{
    if (!g_plug_flash_pending) {
        return 0;
    }
    g_plug_flash_pending = 0U;
    return 1;
}

hw_sleep_reason_t hw_power_eval_sleep(uint32_t now_ms, uint8_t vbus,
                                      uint8_t is_off_switch, uint8_t is_connected)
{
    g_pwr.vbus_online = vbus ? 1U : 0U;
    g_pwr.idle_ms = (uint32_t)(now_ms - g_last_act_ms);

    /* 1. Plugged into USB (VBUS=1): NEVER enter P33 soft poweroff; use Off-Charge if switch=OFF */
    if (vbus) {
        g_pwr.sleep_timeout_ms = 0U;
        g_crit_start_ms        = 0U;
        g_off_timer_active     = 0U;
        g_pwr.state = is_off_switch ? (uint8_t)HW_PWR_OFF_CHARGE : (uint8_t)HW_PWR_ACTIVE;
        return HW_SLEEP_NONE;
    }

    /* 2. Unplugged + rear switch sustained in OFF (>= 700 ms) -> P33 soft poweroff.
     *    Prevents accidental shutdown when sliding across the middle OFF detent between
     *    NS and PC, while intentional OFF blanks LEDs immediately and sleeps in <1 s. */
    if (is_off_switch) {
        g_pwr.state = (uint8_t)HW_PWR_ACTIVE;
        if (!g_off_timer_active) {
            g_off_timer_active = 1U;
            g_off_start_ms     = now_ms;
        }
        if ((uint32_t)(now_ms - g_off_start_ms) >= OFF_SW_SLEEP_DELAY_MS) {
            return HW_SLEEP_SWITCH_OFF;
        }
        return HW_SLEEP_NONE;
    }
    g_off_timer_active = 0U;

    /* 3. Unplugged + sustained critical low battery (<= 3.39 V) -> 2s fast red flash -> poweroff */
    if (g_pwr.crit_low_batt) {
        g_pwr.state = (uint8_t)HW_PWR_CRIT_SHUTDOWN;
        if (g_crit_start_ms == 0U) {
            g_crit_start_ms = now_ms;
        }
        if ((uint32_t)(now_ms - g_crit_start_ms) >= 2000U) {
            return HW_SLEEP_CRIT_LOW_BATT;
        }
        return HW_SLEEP_NONE;
    }
    g_crit_start_ms = 0U;
    g_pwr.state = (uint8_t)HW_PWR_ACTIVE;

    /* 4. Unplugged idle auto-sleep timer */
    uint32_t limit_ms = (uint32_t)g_pwr.sleep_min * 60000U;
    if (!is_connected) {
        /* Disconnected wireless timeout: 30 s (or shorter user setting if non-zero) */
        if (limit_ms == 0U || limit_ms > DISCONN_SLEEP_MS) {
            limit_ms = DISCONN_SLEEP_MS;
        }
    }
    g_pwr.sleep_timeout_ms = limit_ms;

    if (limit_ms > 0U && g_pwr.idle_ms >= limit_ms) {
        return is_connected ? HW_SLEEP_IDLE_TIMEOUT : HW_SLEEP_DISCONN_TIMEOUT;
    }
    return HW_SLEEP_NONE;
}

int hw_power_enter_soft_poweroff(hw_sleep_reason_t reason, int force_with_vbus)
{
    (void)reason;

#if defined(BOARD_PRO2HD)
    /* Safety guard: while USB VBUS is HIGH, refuse unintended soft poweroff */
    int vbus_now = ((JL_PORTB->IN & (1U << PIN_VBUS_DET_BIT)) != 0U) ? 1 : 0;
    if (vbus_now && !force_with_vbus) {
        g_pwr.state = (uint8_t)HW_PWR_OFF_CHARGE;
        return -1;
    }
#else
    (void)force_with_vbus;
#endif

    /* Step 0: Freeze kr/OTA writes and drop BT/BLE radios first so no concurrent wireless
     * write can be ACKed or race the final Flash flush, then drain bonds & config until clean. */
    bt_ble_kr_set_shutdown_freeze(1U);
    bt_core_edr_disconnect();
    bt_core_ble_disconnect();
    bt_core_set_ble_mode(BT_BLE_MODE_OFF);
    bt_core_set_edr_mode(BT_EDR_MODE_OFF);
    br23_delay_ms(60U);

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

    /* Step 1: Turn off LOGO WS2812 & single-color P1-P4 LEDs (PA7 LOW) */
    hw_led_poweroff_blank();

    /* Step 2: Power down Audio DAC & SARADC analog domains */
    hw_haptics_shutdown();
    JL_ADC->CON = 0U;
    JL_ADC->CON = 0U;

    /* Step 3: Disconnect USB SIE and float DP/DM to zero-leakage Hi-Z */
    JL_USB->CON0    = 0U;
    JL_USB_IO->CON1 = 0U;
    usb_iomode(1U);
    JL_USB_IO->CON0 &= ~((1U << 6) | (1U << 7) | (1U << 8) | (1U << 9) | (1U << 10) | (1U << 11));
    JL_USB_IO->CON0 |=  (1U << 2) | (1U << 3);

#if defined(BOARD_PRO2HD)
    /* Step 4: Soft power-down MFRC522 RF, then cut external 3.3V enable (PB11 LOW) */
    hw_nfc_power_down();
    pin_out_low(PIN_RGB_RING_PORT, PIN_RGB_RING_BIT); /* PA8 LOW */
    pin_out_low(PIN_PWR_EN_PORT,   PIN_PWR_EN_BIT);   /* PB11 LOW */

    /* Step 5: NFC & IMU shared bus anti-leakage shutdown */
    pin_out_low(PIN_NFC_CS_PORT,  PIN_NFC_CS_BIT);    /* PB6 LOW */
    pin_out_low(PIN_NFC_SCK_PORT, PIN_NFC_SCK_BIT);   /* PA2 LOW */
    pin_hiz(PIN_IMU_NFC_A_PORT,   PIN_IMU_NFC_A_BIT); /* PB7 Hi-Z */
    pin_hiz(PIN_IMU_NFC_B_PORT,   PIN_IMU_NFC_B_BIT); /* PB9 Hi-Z */
    pin_hiz(PIN_VBAT_ADC_PORT,    PIN_VBAT_ADC_BIT);  /* PB4 analog Hi-Z */

    /* Step 6: External 12-bit stick SPI pins -> IN + PD (prevent back-feeding stick MCU) */
    pin_in_pd(PIN_STICK_DAT_PORT, PIN_STICK_DAT_BIT); /* PA5 IN+PD */
    pin_in_pd(PIN_STICK_CLK_PORT, PIN_STICK_CLK_BIT); /* PA6 IN+PD */
    pin_in_pd(PIN_STICK_CS_PORT,  PIN_STICK_CS_BIT);  /* PB8 IN+PD */

    /* Step 7: Matrix LEDs/buttons & triggers -> clean IN+PU (PA3 IN+PD matching 0x077c4) */
    pin_in_pu(JL_PORTC, 0U);
    pin_in_pu(JL_PORTC, 1U);
    pin_in_pu(JL_PORTC, 2U);
    pin_in_pu(JL_PORTC, 3U);
    pin_in_pu(JL_PORTC, 4U);
    pin_in_pu(JL_PORTC, 5U);
    pin_in_pu(JL_PORTA, 12U);
    pin_in_pu(PIN_BTN_ZL_PORT, PIN_BTN_ZL_BIT);       /* PA10 IN+PU */
    pin_in_pu(PIN_BTN_ZR_PORT, PIN_BTN_ZR_BIT);       /* PB3  IN+PU */
    pin_in_pd(PIN_MODE_SW1_PORT, PIN_MODE_SW1_BIT);   /* PA3  IN+PD */
    pin_hiz(JL_PORTA, 0U);                            /* PA0  Hi-Z (zero dock-sense leakage) */

    /* P33 RTC domain PR0/PR1 (R/L shoulders) -> IN + PU */
    {
        uint8_t v = p33_rx_1byte(R3_PR_DIR_ADDR);
        p33_tx_1byte(R3_PR_DIR_ADDR, (uint8_t)(v | 0x03U));
        v = p33_rx_1byte(R3_PR_PU_ADDR);
        p33_tx_1byte(R3_PR_PU_ADDR, (uint8_t)(v | 0x03U));
        v = p33_rx_1byte(R3_PR_PD_ADDR);
        p33_tx_1byte(R3_PR_PD_ADDR, (uint8_t)(v & (uint8_t)~0x03U));
    }

    /* Step 8: Arm hardware wakeup pins (PB5 VBUS RISING, PB1 Home FALLING) */
    pin_in_pd(PIN_VBUS_DET_PORT, PIN_VBUS_DET_BIT);   /* PB5 IN+PD */
    pin_in_pu(PIN_BTN_HOME_PORT, PIN_BTN_HOME_BIT);   /* PB1 IN+PU */

    /* Wait for Home button release (up to 1.5s) so FALLING edge triggers cleanly next press */
    for (uint32_t wait = 0U; wait < 150U; wait++) {
        if ((JL_PORTB->IN & (1U << PIN_BTN_HOME_BIT)) != 0U) {
            break;
        }
        br23_delay_ms(10U);
    }
#else
    pin_in_pu(JL_PORTA, 10U);
#endif

    /* Stop Timer0 & Watchdog before handing off to BR23 SDK P33 soft poweroff */
    JL_TIMER0->CON = (1U << 14);
    wdt_close();

    if (!g_wkup_inited) {
        power_wakeup_init(&g_wkup_param);
        power_set_callback(0U, NULL, NULL, pwr_softoff_sdk_callback);
    }
    pwr_softoff_sdk_callback();

    /* Enters BR23 P33 µA deep soft poweroff (wakes via cold reset on PB5↑ or PB1↓) */
    power_set_soft_poweroff();

    /* Should never return */
    for (;;) {
        __asm__ volatile("idle");
    }
}

void hw_power_get_info(hw_power_info_t *out)
{
    if (out != NULL) {
        *out = g_pwr;
    }
}

const char *hw_power_reason_str(hw_sleep_reason_t r)
{
    switch (r) {
    case HW_SLEEP_SWITCH_OFF:      return "switch_off";
    case HW_SLEEP_IDLE_TIMEOUT:    return "idle_timeout";
    case HW_SLEEP_DISCONN_TIMEOUT: return "disconn_timeout";
    case HW_SLEEP_CRIT_LOW_BATT:   return "crit_low_batt";
    case HW_SLEEP_HOST_HCI_SLEEP:  return "host_hci_sleep";
    case HW_SLEEP_CDC_MANUAL:      return "cdc_manual";
    default:                       return "none";
    }
}
