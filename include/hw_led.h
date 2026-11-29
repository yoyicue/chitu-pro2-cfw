/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Mobapad Pro2-HD (0113A0) Complete 12-Tier LOGO WS2812 + P1-P4 Player LED
 * State Machine & PA8 5-LED Dock Strip Engine (M3.2).
 *
 * 12-Tier Priority Cascade (aligned with stock 0.22 & official manual):
 *   1. Manual CDC override (`led` / `rgb` commands)
 *   2. UBOOT recovery hold warning (Purple + alternating P1-P4)
 *   3. Stick calibration active (Yellow 1.0 Hz blink + P1P2 <-> P3P4)
 *   4. 6-axis IMU calibration active (Cyan 0.83 Hz blink + P1P4 <-> P2P3)
 *   5. Critical low battery <= 3.39V pre-shutdown (Red 2 Hz fast blink)
 *   6. Off-Charge / Dock-Standby (Red charging / OFF full; PA8 dock strip stays active)
 *   7. CDC interactive console (Vivid Orange + P1-P4 chaser; White while Home held)
 *   8. Operation confirmation flash (1x / 2x / 3x White blink on combo tier step)
 *   9. Macro recording active (Solid Purple #FF00FF + outer P1/P4 steady)
 *  10. Plug-in 2x Red charge notice flash
 *  11. Low-battery periodic 2 Hz Red alert (10 s every 60 s when <= 3.58V unplugged)
 *  12. Active Gamepad modes (NS Blue / Xbox Green / X360 Lime / kr custom RGB+Breath/Spectrum)
 *      + Active Turbo firing P1-P4 rate blink + Switch 6-step ping-pong chase
 *
 * PA8 5-LED WS2812 Dock Strip (`pos = 0x06`, 15 GRB bytes):
 *   - 5 Lighting Modes: Solid(0), Breath(1), Phased Rainbow Flow(2,
 *     dir=0 L->R / dir=1 R->L), Sync Rainbow Spectrum(3), Off(4)
 *   - Strictly gated on Dock presence (`vbus_present == 1 && pa0_usb_vbus == 0`) or CDC force
 *   - Leaves PA8 driven OUTPUT LOW after >340 us reset for zero key-scan crosstalk
 */
#ifndef __HW_LED_H__
#define __HW_LED_H__

#include <stdint.h>

typedef enum {
    HW_LED_MODE_CDC = 0,
    HW_LED_MODE_XBOX_GIP,
    HW_LED_MODE_XBOX360,
    HW_LED_MODE_SWITCH1,
    HW_LED_MODE_KR_BLE,
} hw_led_mode_t;

typedef enum {
    HW_STRIP_GATE_AUTO = 0,  /* Active only when docked (PB5=1 && PA0=0) */
    HW_STRIP_GATE_FORCE_ON,  /* Forced active for bench / CDC diagnostics */
    HW_STRIP_GATE_FORCE_OFF, /* Forced off */
} hw_strip_gate_t;

typedef struct {
    uint8_t mode;             /* hw_led_mode_t */
    uint8_t connected;        /* 1 = USB or BT host actively connected */
    uint8_t pairing;          /* 1 = active BT pairing window */
    uint8_t host_led_mask;    /* Host-assigned P1-P4 mask (0x01..0x0F) */
    uint8_t switch_home_led;  /* Switch Subcmd 0x38 HOME light state (0=off, 1=on) */
    uint8_t uboot_combo_cnt;  /* >0 = X+Y+Home UBOOT recovery hold active */
    uint8_t stick_cal_active; /* 1 = 4-axis Hall stick calibration active (Tier 3) */
    uint8_t imu_cal_active;   /* 1 = 6-axis IMU stillness calibration active (Tier 4) */
    uint8_t macro_rec_active; /* >0 = Macro recording active (Tier 9 Solid Purple) */
    uint8_t turbo_firing;     /* 1 = Turbo burst/auto-fire currently pulsing (Tier 12) */
    uint8_t turbo_rate_hz;    /* Active Turbo rate (1..25 Hz) */
    uint8_t op_flash_blinks;  /* >0 = trigger N confirmation blinks (1/2/3x) */
    uint8_t docked;           /* 1 = Seated on charging dock (PB5=1 && PA0=0) -> PA8 strip */
    uint8_t dock_standby;     /* 1 = Dock auto-standby (game BT off, Red charging / OFF full) */
    uint8_t off_charge;       /* 1 = Off-Charge state (OFF switch + VBUS=1 + DTR=0) */
    uint8_t charging;         /* 1 = battery actively charging */
    uint8_t charge_full;      /* 1 = battery full while VBUS=1 */
    uint8_t low_batt;         /* 1 = battery <= 3.58V unplugged */
    uint8_t crit_low_batt;    /* 1 = critical <= 3.39V pre-shutdown */
    uint8_t plug_flash_trig;  /* 1 = start 2x plug-in charge notice flash */
    uint8_t home_pressed;     /* 1 = Home pressed (visual feedback in CDC mode) */
} hw_led_input_t;

typedef struct {
    uint8_t  manual;
    uint8_t  active_tier;     /* 1..12 currently rendered priority tier */
    uint8_t  cur_r;
    uint8_t  cur_g;
    uint8_t  cur_b;
    uint8_t  cur_p4_mask;
    uint8_t  kr_override;
    uint8_t  kr_open;
    uint8_t  kr_bright;
    uint8_t  kr_speed;
    uint8_t  kr_mode;         /* 0=solid, 1=breath, 2=spectrum, 3=rainbow_breath, 4=off */
    uint8_t  kr_r;
    uint8_t  kr_g;
    uint8_t  kr_b;
    uint8_t  strip_gate;      /* hw_strip_gate_t */
    uint8_t  strip_active;    /* 1 = PA8 dock strip currently driven */
    uint32_t strip_tx_cnt;    /* Total PA8 15-byte GRB frames shifted */
    uint8_t  strip_rgb[5][3]; /* Latest rendered 5-pixel RGB values */
} hw_led_status_t;

void hw_led_init(uint32_t cpu_mhz);

/* Direct low-level outputs (used at boot, CDC manual commands, & poweroff) */
void hw_led_set_p4(uint8_t mask4);
void hw_led_set_logo_rgb(uint8_t r, uint8_t g, uint8_t b);
void hw_led_set_manual(int enable);
void hw_led_set_strip_gate(hw_strip_gate_t gate);
void hw_led_apply_kr_effect(uint8_t open, uint8_t bright, uint8_t speed, uint8_t mode,
                            uint8_t r, uint8_t g, uint8_t b);
void hw_led_clear_kr_override(void);

/* Call every 50 ms from main loop to render 12-tier cascade & PA8 dock strip */
void hw_led_tick(uint32_t now_ms, const hw_led_input_t *in);

/* Turn off WS2812 LOGO + PA8 Strip + P1-P4 right before P33 soft poweroff */
void hw_led_poweroff_blank(void);

/* Shift a clean (0,0,0) POR reset frame on PA7 right after PB11 settles (keeps PA7 LOW) */
void hw_led_blank_boot(void);

void hw_led_get_status(hw_led_status_t *out);

#endif /* __HW_LED_H__ */
