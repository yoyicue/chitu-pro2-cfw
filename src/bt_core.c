/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Dual-Mode Bluetooth (BLE + Classic EDR) Core & Multi-Profile Dispatcher.
 *
 * Identities (derived cleanly from read-only factory key_mac @0x0FFF40):
 *   - Xbox Series BLE HOGP  : byte[2]=0x54, "Xbox Wireless Controller", 045E:0B13
 *   - Switch 1 Classic EDR  : byte[2]=0x58, "Pro Controller",           057E:2009
 *   - Mobapad kr BLE Config : byte[2]=0x59, "Mobapad-Pro2-HD",          0xFF00/FF01/FF02
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "asm/clock.h"
#include "system/task.h"
#include "system/event.h"
#include "btcontroller_modules.h"
#include "port/br23/btcontroller_config.h"
#include "btctrler/btctrler_task.h"
#include "btstack/btstack_task.h"
#include "btstack/bluetooth.h"
#include "btstack/avctp_user.h"
#include "btstack/btstack_event.h"
#include "btstack/le/att.h"
#include "btstack/le/ble_api.h"
#include "btstack/le/le_user.h"
#include "btstack/le/sm.h"
#include "bt_ble_hogp.h"
#include "bt_ble_kr.h"
#include "bt_bond_store.h"
#include "bt_edr_switch1.h"
#include "bt_edr_switch_wake.h"
#include "bt_core.h"

extern void    le_l2cap_register_packet_handler(btstack_packet_handler_t handler);
extern void    stack_run_loop_resume(void);
extern uint8_t ble_list_clear_all(void);
extern void    lmp_hci_write_local_address(const uint8_t *addr);
extern void    lmp_hci_write_local_name(const char *name);
extern void    lmp_set_sniff_establish_by_remote(uint8_t enable);
extern void    lp_winsize_init(struct lp_ws_t *lp);
extern uint32_t lmp_private_get_tx_remain_buffer(void);
extern uint8_t gbredr_local_dev[];

static struct lp_ws_t g_cfw_lp_winsize = {
    .lrc_ws_inc      = 480U,
    .lrc_ws_init     = 400U,
    .bt_osc_ws_inc   = 480U,
    .bt_osc_ws_init  = 140U,
    .osc_change_mode = 1U,
};

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern size_t strlen(const char *s);

/*
 * Exact Stock 0.22 Classic BT Extended Inquiry Response (EIR) payloads:
 * JieLi btctrler.a's default update_eir_data() embeds a trailing NUL inside
 * AD 0x09 Complete Local Name (`10 09 "Pro Controller\0"`) AND appends an
 * 18-byte `11 FF "br22xx..."` vendor block (35B DM3), which real Nintendo
 * Switch HOS `btdrv` strictly rejects during "Change Grip/Order" discovery.
 *
 * Wrapping update_eir_data() replaces the EIR with standard profile payloads:
 *   - Switch 1 (16B DM1): 0F 09 "Pro Controller"
 *   - Xbox EDR (42B DM3): UUIDs 0x1124/0x1200 + 19 09 "Xbox Wireless Controller" + Device ID 045E:02E0
 */
static const uint8_t g_eir_switch1[17] = {
    0x0FU, 0x09U,
    'P','r','o',' ','C','o','n','t','r','o','l','l','e','r',
    0x00U /* Explicit EIR end-of-data terminator (17B DM3, silicon-proven BR23 EIR path) */
};

#if !CF_XBOX_BT_BLE
static const uint8_t g_eir_xbox_edr[42] = {
    0x05U, 0x03U, 0x24U, 0x11U, 0x00U, 0x12U,
    0x19U, 0x09U,
    'X','b','o','x',' ','W','i','r','e','l','e','s','s',' ',
    'C','o','n','t','r','o','l','l','e','r',
    0x09U, 0x10U, 0x02U, 0x00U, 0x5EU, 0x04U, 0xE0U, 0x02U, 0x03U, 0x09U
};
#endif

void __wrap_update_eir_data(uint8_t *eir_buf)
{
    if (eir_buf == NULL || gbredr_local_dev[97] == 0U) {
        return;
    }

    const uint8_t *src = g_eir_switch1;
    uint8_t        len = (uint8_t)sizeof(g_eir_switch1);
#if !CF_XBOX_BT_BLE
    if (bt_edr_get_profile() == 1U) {
        src = g_eir_xbox_edr;
        len = (uint8_t)sizeof(g_eir_xbox_edr);
    }
#endif

    memset(eir_buf, 0, 240U);
    memcpy(eir_buf, src, len);

    /* Exact gbredr_local_dev EIR header fields (verified in btctrler.a:bredr_link.c.o) */
    gbredr_local_dev[96] = 1U;  /* eir_fec = 1 (FEC required) */
    gbredr_local_dev[97] = 1U;  /* eir_en  = 1 */
    gbredr_local_dev[98] = len; /* eir_len */
    gbredr_local_dev[99] = (len < 17U) ? 3U : ((len < 121U) ? 10U : 14U); /* DM1 / DM3 / DM5 */
    *(uint8_t **)(gbredr_local_dev + 100) = eir_buf;
}

/* ---- ATT TX Buffer (aligned to 4 bytes) ---- */
#define M22B_ATT_MTU         128U
#define M22B_ATT_RAM_SIZE    1024U
static uint8_t g_att_ram_buf[M22B_ATT_RAM_SIZE] __attribute__((aligned(4)));

/* ---- State & Derived Addresses ---- */
static bt_core_status_t g_bt;
static uint8_t g_mac_ble_le[6]; /* Little-endian BD_ADDR for le_controller_set_mac() */
static uint8_t g_mac_edr_le[6]; /* Little-endian BD_ADDR for Classic EDR controller */
static volatile uint8_t g_bt_pending_init_ok;
static volatile uint8_t g_bt_pending_edr_state; /* 0=none, 1=conn, 2=disc */
static volatile uint8_t g_bt_local_edr_disc;    /* 1=local host initiated EDR disconnect */
static volatile uint8_t g_bt_pending_edr_pair;  /* 1=PIN (USER_CTRL_PAIR), 2=SSP confirm (direct addr) */
static uint8_t          g_bt_pending_pair_addr[6];
static volatile uint8_t g_bt_pending_ble_clear; /* 1=run ble_list_clear_all() in btstack */
static volatile uint8_t g_bt_pending_edr_ident; /* 1=apply EDR MAC + Local Name in btstack */
static uint8_t          g_bt_ble_mode_explicit;
static uint8_t          g_bt_pending_edr_peer[6];
static volatile uint8_t g_bt_pending_edr_peer_valid;
static uint8_t g_active_ble_profile; /* Profile active for current connection */
#if CF_XBOX_BT_BLE
static uint8_t g_ble_conn_paired_fresh; /* 1 if SMP pairing occurred on this connection */
#endif
static uint8_t g_adv_data[31];
static uint8_t g_adv_len;
static uint8_t g_rsp_data[31];
static uint8_t g_rsp_len;
static char    g_edr_name[32] = "Pro Controller";
static char    g_ble_name[32] = "Xbox Wireless Controller";

static void mac_be_to_le(const uint8_t be[6], uint8_t le[6])
{
    for (uint32_t i = 0U; i < 6U; i++) {
        le[i] = be[5U - i];
    }
}

const uint8_t *bt_core_get_edr_mac_ptr(void) { return g_mac_edr_le; }
const uint8_t *bt_core_get_ble_mac_ptr(void) { return g_mac_ble_le; }
const char    *bt_core_get_edr_name_ptr(void) { return g_edr_name; }

void bt_core_count_syscfg(int is_write)
{
    if (is_write) {
        g_bt.syscfg_wr_cnt++;
    } else {
        g_bt.syscfg_rd_cnt++;
    }
}

/* ---- BLE ATT Dispatch (routes to Xbox HOGP or Mobapad kr GATT profile) ---- */
static uint16_t ble_att_read_dispatch(uint16_t con_handle, uint16_t att_handle,
                                      uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
#if CF_XBOX_BT_BLE
    if (g_active_ble_profile != BT_BLE_MODE_MOBAPAD_KR) {
        return bt_ble_hogp_att_read_cb(con_handle, att_handle, offset, buffer, buffer_size);
    }
#endif
    return bt_ble_kr_att_read_cb(con_handle, att_handle, offset, buffer, buffer_size);
}

static int ble_att_write_dispatch(uint16_t con_handle, uint16_t att_handle,
                                  uint16_t transaction_mode, uint16_t offset,
                                  uint8_t *buffer, uint16_t buffer_size)
{
#if CF_XBOX_BT_BLE
    if (g_active_ble_profile != BT_BLE_MODE_MOBAPAD_KR) {
        return bt_ble_hogp_att_write_cb(con_handle, att_handle, transaction_mode, offset, buffer, buffer_size);
    }
#endif
    return bt_ble_kr_att_write_cb(con_handle, att_handle, transaction_mode, offset, buffer, buffer_size);
}

/* ---- BLE SM / HCI / ATT / L2CAP Event Callbacks ---- */
static void ble_sm_packet_handler(uint8_t packet_type, uint16_t channel,
                                  uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (packet_type != HCI_EVENT_PACKET || packet == NULL) {
        return;
    }
    uint8_t evt = hci_event_packet_get_type(packet);
    if (evt == SM_EVENT_JUST_WORKS_REQUEST) {
#if CF_XBOX_BT_BLE
        g_ble_conn_paired_fresh = 1U;
#endif
        sm_just_works_confirm(sm_event_just_works_request_get_handle(packet));
    }
#if CF_XBOX_BT_BLE
    else if (evt == SM_EVENT_PASSKEY_DISPLAY_NUMBER) {
        g_ble_conn_paired_fresh = 1U;
    }
#endif
}

static void bt_ble_start_adv_internal(bt_ble_mode_t mode);

static void bt_edr_apply_mode_internal(bt_edr_mode_t mode)
{
    g_bt.edr_mode = (uint8_t)mode;
    if (!g_bt.init_ok) {
        return;
    }
    if (mode == BT_EDR_MODE_PAIRING) {
        /* Pause concurrent BLE advertising while Classic EDR Inquiry+Page Scan is active
         * so BLE 30ms ADV bursts never preempt Inquiry Scan windows on the shared 2.4GHz radio. */
        if (g_bt.ble_adv_on && g_bt.ble_conn_handle == 0U) {
            ble_op_adv_enable(0);
            g_bt.ble_adv_on = 0U;
        }
        user_send_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
        user_send_cmd_prepare(USER_CTRL_WRITE_SCAN_ENABLE, 0, NULL);
    } else if (mode == BT_EDR_MODE_CONNECTABLE) {
        user_send_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
        user_send_cmd_prepare(USER_CTRL_WRITE_CONN_ENABLE, 0, NULL);
        if (g_bt.ble_mode != BT_BLE_MODE_OFF && g_bt.ble_conn_handle == 0U && !g_bt.ble_adv_on) {
            bt_ble_start_adv_internal((bt_ble_mode_t)g_bt.ble_mode);
        }
    } else {
        user_send_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
        user_send_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
        if (g_bt.ble_mode != BT_BLE_MODE_OFF && g_bt.ble_conn_handle == 0U && !g_bt.ble_adv_on) {
            bt_ble_start_adv_internal((bt_ble_mode_t)g_bt.ble_mode);
        }
    }
}

static void bt_ble_start_adv_internal(bt_ble_mode_t mode)
{
    g_bt.ble_mode = (uint8_t)mode;
    if (!g_bt.init_ok) {
        return;
    }

    if (g_bt.ble_adv_on) {
        ble_op_adv_enable(0);
        g_bt.ble_adv_on = 0U;
    }

    if (mode == BT_BLE_MODE_OFF) {
        return;
    }

    /* Defer BLE advertising while Classic EDR is actively in PAIRING discovery mode */
    if (g_bt.edr_mode == BT_EDR_MODE_PAIRING && mode == BT_BLE_MODE_MOBAPAD_KR) {
        return;
    }

    g_active_ble_profile = (uint8_t)mode;

    if (mode == BT_BLE_MODE_MOBAPAD_KR) {
        memcpy(g_bt.mac_ble, g_bt.mac_kr, 6U);
        memcpy(g_ble_name, "Mobapad-Pro2-HD", 16U);

        sm_set_request_security(0);
        att_set_db(bt_ble_kr_get_gatt_db());

        /* ADV: Flags (0x06) + Complete 16-bit UUID 0xFF00 + Complete Local Name */
        uint8_t n = 0U;
        g_adv_data[n++] = 0x02U; g_adv_data[n++] = 0x01U; g_adv_data[n++] = 0x06U;
        g_adv_data[n++] = 0x03U; g_adv_data[n++] = 0x03U; g_adv_data[n++] = 0x00U; g_adv_data[n++] = 0xFFU;
        uint8_t nlen = (uint8_t)strlen(g_ble_name);
        g_adv_data[n++] = (uint8_t)(nlen + 1U);
        g_adv_data[n++] = 0x09U;
        memcpy(&g_adv_data[n], g_ble_name, nlen);
        n = (uint8_t)(n + nlen);
        g_adv_len = n;
        g_rsp_len = 0U;
    }
#if CF_XBOX_BT_BLE
    else {
        /* Xbox Series BLE HOGP identity (045E:0B13) */
        memcpy(g_bt.mac_ble, g_bt.mac_base, 6U);
        g_bt.mac_ble[2] = 0x54U;
        memcpy(g_ble_name, "Xbox Wireless Controller", 25U);

        sm_set_request_security(1);
        att_set_db(bt_ble_hogp_get_gatt_db());

        /* ADV (11B): Flags 0x06 + Appearance 0x03C4 (Gamepad) + Complete UUID 0x1812 (HID) */
        uint8_t n = 0U;
        g_adv_data[n++] = 0x02U; g_adv_data[n++] = 0x01U; g_adv_data[n++] = 0x06U;
        g_adv_data[n++] = 0x03U; g_adv_data[n++] = 0x19U; g_adv_data[n++] = 0xC4U; g_adv_data[n++] = 0x03U;
        g_adv_data[n++] = 0x03U; g_adv_data[n++] = 0x03U; g_adv_data[n++] = 0x12U; g_adv_data[n++] = 0x18U;
        g_adv_len = n;

        /* Scan Response (26B): Complete Local Name "Xbox Wireless Controller" */
        uint8_t r = 0U;
        uint8_t nlen = (uint8_t)strlen(g_ble_name);
        g_rsp_data[r++] = (uint8_t)(nlen + 1U);
        g_rsp_data[r++] = 0x09U;
        memcpy(&g_rsp_data[r], g_ble_name, nlen);
        r = (uint8_t)(r + nlen);
        g_rsp_len = r;
    }
#else
    else {
        return;
    }
#endif

    mac_be_to_le(g_bt.mac_ble, g_mac_ble_le);
    le_controller_set_mac((void *)g_mac_ble_le);
    ble_op_set_own_address_type(0); /* Public address */
    /* Coexistence-friendly ADV_IND interval on shared 2.4 GHz radio:
     *   - Xbox HOGP: 30 ms (48 slots) for instant wireless host reconnect
     *   - Mobapad App BLE (kr): 500 ms (800 slots) while Classic EDR is connected so
     *     3-channel BLE ADV bursts never collide with Switch T=8 (5ms) Sniff anchors,
     *     and 100 ms (160 slots) when EDR is idle. */
    uint16_t adv_intv = 48U;
    if (mode == BT_BLE_MODE_MOBAPAD_KR) {
        adv_intv = g_bt.edr_connected ? 800U : 160U;
    }
    ble_op_set_adv_param(adv_intv, 0, 0x07);
    ble_op_set_adv_data(g_adv_len, g_adv_data);
    ble_op_set_rsp_data(g_rsp_len, g_rsp_data);
    ble_op_adv_enable(1);
    g_bt.ble_adv_on = 1U;
}

static void on_le_connected(uint16_t con_handle, uint16_t interval)
{
    g_bt.ble_conn_handle = con_handle;
    g_bt.ble_conn_interval = interval;
    g_bt.ble_encrypted = 0U;
    g_bt.ble_adv_on = 0U;
#if CF_XBOX_BT_BLE
    g_ble_conn_paired_fresh = 0U;
#endif
    ble_op_att_send_init(con_handle, g_att_ram_buf, M22B_ATT_RAM_SIZE, M22B_ATT_MTU);
#if CF_XBOX_BT_BLE
    if (g_active_ble_profile != BT_BLE_MODE_MOBAPAD_KR) {
        bt_ble_hogp_on_connect(con_handle);
        bt_ble_hogp_on_conn_update(interval);
        return;
    }
#endif
    bt_ble_kr_on_connect(con_handle);
}

static void ble_hci_packet_handler(uint8_t packet_type, uint16_t channel,
                                   uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    g_bt.ble_pkt_cnt++;
    if (packet_type != HCI_EVENT_PACKET || packet == NULL) {
        return;
    }

    uint8_t evt = hci_event_packet_get_type(packet);
    if (evt == HCI_EVENT_LE_META) {
        uint8_t sub = hci_event_le_meta_get_subevent_code(packet);
        if (sub == HCI_SUBEVENT_LE_CONNECTION_COMPLETE) {
            if (packet[3] == 0U) {
                on_le_connected(
                    hci_subevent_le_connection_complete_get_connection_handle(packet),
                    hci_subevent_le_connection_complete_get_conn_interval(packet));
            }
        } else if (sub == HCI_SUBEVENT_LE_ENHANCED_CONNECTION_COMPLETE) {
            if (hci_subevent_le_enhanced_connection_complete_get_status(packet) == 0U) {
                on_le_connected(
                    hci_subevent_le_enhanced_connection_complete_get_connection_handle(packet),
                    hci_subevent_le_enhanced_connection_complete_get_conn_interval(packet));
            }
        } else if (sub == HCI_SUBEVENT_LE_CONNECTION_UPDATE_COMPLETE) {
            if (packet[3] == 0U) {
                uint16_t h = hci_subevent_le_connection_update_complete_get_connection_handle(packet);
                if (g_bt.ble_conn_handle == 0U || h == g_bt.ble_conn_handle) {
                    g_bt.ble_conn_interval = hci_subevent_le_connection_update_complete_get_conn_interval(packet);
#if CF_XBOX_BT_BLE
                    if (g_active_ble_profile == BT_BLE_MODE_XBOX_HOGP) {
                        bt_ble_hogp_on_conn_update(g_bt.ble_conn_interval);
                    }
#endif
                }
            }
        }
    } else if (evt == HCI_EVENT_DISCONNECTION_COMPLETE) {
        uint16_t h = (uint16_t)((uint16_t)packet[3] | ((uint16_t)packet[4] << 8));
        if (g_bt.ble_conn_handle != 0U && h == g_bt.ble_conn_handle) {
            g_bt.ble_conn_handle = 0U;
            g_bt.ble_encrypted = 0U;
#if CF_XBOX_BT_BLE
            if (g_active_ble_profile != BT_BLE_MODE_MOBAPAD_KR) {
                bt_ble_hogp_on_disconnect();
            } else
#endif
            {
                bt_ble_kr_on_disconnect();
            }
            ble_op_att_send_init(0, 0, 0, 0);
            if (g_bt.ble_mode != BT_BLE_MODE_OFF) {
                bt_ble_start_adv_internal((bt_ble_mode_t)g_bt.ble_mode);
            }
        }
    } else if (evt == ATT_EVENT_MTU_EXCHANGE_COMPLETE) {
        uint16_t mtu = att_event_mtu_exchange_complete_get_MTU(packet);
        uint16_t payload = (mtu > 3U) ? (uint16_t)(mtu - 3U) : 20U;
        if (payload > M22B_ATT_MTU) {
            payload = M22B_ATT_MTU;
        }
        ble_op_att_set_send_mtu(payload);
#if CF_XBOX_BT_BLE
        if (g_active_ble_profile == BT_BLE_MODE_XBOX_HOGP) {
            bt_ble_hogp_on_mtu_exchange(mtu);
        }
#endif
    } else if (evt == L2CAP_EVENT_CONNECTION_PARAMETER_UPDATE_RESPONSE) {
#if CF_XBOX_BT_BLE
        uint16_t res = (uint16_t)((uint16_t)packet[4] | ((uint16_t)packet[5] << 8));
        if (g_active_ble_profile == BT_BLE_MODE_XBOX_HOGP) {
            bt_ble_hogp_on_conn_param_rsp(res);
        }
#endif
    } else if (evt == HCI_EVENT_ENCRYPTION_CHANGE) {
        uint16_t h = (uint16_t)((uint16_t)packet[3] | ((uint16_t)packet[4] << 8));
        if (g_bt.ble_conn_handle != 0U && h == g_bt.ble_conn_handle) {
            uint8_t enc = (packet[2] == 0U && packet[5] != 0U) ? 1U : 0U;
            g_bt.ble_encrypted = enc;
#if CF_XBOX_BT_BLE
            if (g_active_ble_profile == BT_BLE_MODE_XBOX_HOGP) {
                bt_ble_hogp_on_encrypt(enc, g_ble_conn_paired_fresh ? 0U : 1U);
            }
#endif
        }
    }
}

void ble_profile_loop(void)
{
    /* Executes strictly inside btstack task whenever stack_run_loop_resume() is called */
    if (g_bt_pending_edr_ident != 0U) {
        g_bt_pending_edr_ident = 0U;
        lmp_hci_write_local_address(g_mac_edr_le);
        lmp_hci_write_local_name(g_edr_name);
        if (g_bt.init_ok && g_bt.edr_mode != BT_EDR_MODE_OFF) {
            bt_edr_apply_mode_internal((bt_edr_mode_t)g_bt.edr_mode);
        }
    }
    if (g_bt_pending_edr_pair == 2U) {
        g_bt_pending_edr_pair = 0U;
        lmp_hci_user_confirmation_request_reply(g_bt_pending_pair_addr);
    }
    bt_edr_switch_wake_security_run();
    bt_edr_switch1_run_in_btstack();
#if CF_XBOX_BT_BLE
    bt_ble_hogp_run_in_btstack();
#endif
    bt_ble_kr_run_in_btstack();
    if (g_bt_pending_ble_clear != 0U) {
        g_bt_pending_ble_clear = 0U;
        (void)ble_list_clear_all();
    }
}

void ble_profile_init(void)
{
    bt_sdk_record_ble_prof();
    bt_sdk_record_stage(4U);
    le_device_db_init();

    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(SM_AUTHREQ_BONDING);
    sm_set_encryption_key_size_range(7, 16);
    sm_set_request_security(0);
    sm_event_callback_set(ble_sm_packet_handler);

    (void)ble_vendor_set_default_att_mtu(M22B_ATT_MTU);
#if CF_XBOX_BT_BLE
    att_server_init(bt_ble_hogp_get_gatt_db(),
                    ble_att_read_dispatch,
                    ble_att_write_dispatch);
#else
    att_server_init(bt_ble_kr_get_gatt_db(),
                    ble_att_read_dispatch,
                    ble_att_write_dispatch);
#endif
    att_server_register_packet_handler(ble_hci_packet_handler);
    hci_event_callback_set(ble_hci_packet_handler);
    le_l2cap_register_packet_handler(ble_hci_packet_handler);
    bt_sdk_record_stage(5U);
}

void bt_ble_init(void)
{
    if (!g_bt_ble_mode_explicit && g_bt.ble_mode == BT_BLE_MODE_OFF) {
        g_bt.ble_mode = BT_BLE_MODE_MOBAPAD_KR;
    }
    bt_ble_start_adv_internal((bt_ble_mode_t)g_bt.ble_mode);
}

void bt_ble_exit(void)
{
    bt_ble_start_adv_internal(BT_BLE_MODE_OFF);
}

static void apply_edr_identity_fields(bt_edr_profile_t prof)
{
    g_bt.edr_profile = (uint8_t)prof;
    memcpy(g_bt.mac_edr, g_bt.mac_base, 6U);
    if (prof == BT_EDR_PROF_XBOX) {
        g_bt.mac_edr[2] = 0x55U;
        memcpy(g_edr_name, "Xbox Wireless Controller", 25U);
    } else {
        g_bt.mac_edr[2] = 0x58U;
        memcpy(g_edr_name, "Pro Controller", 15U);
    }
    mac_be_to_le(g_bt.mac_edr, g_mac_edr_le);
    bt_edr_set_profile((prof == BT_EDR_PROF_XBOX) ? 1U : 0U);
}

/* ---- Public API ---- */
void bt_core_init(const uint8_t *factory_mac_le)
{
    uint8_t saved_ble_mode = g_bt.ble_mode;
    uint8_t saved_edr_mode = g_bt.edr_mode;
    uint8_t saved_edr_prof = g_bt.edr_profile;
    memset(&g_bt, 0, sizeof(g_bt));

    if (factory_mac_le != NULL) {
        for (uint32_t i = 0U; i < 6U; i++) {
            g_bt.mac_base[i] = factory_mac_le[5U - i];
        }
    } else {
        g_bt.mac_base[0] = 0x02U;
        g_bt.mac_base[1] = 0xC4U;
        g_bt.mac_base[2] = 0x5FU;
        g_bt.mac_base[3] = 0x50U;
        g_bt.mac_base[4] = 0x32U;
        g_bt.mac_base[5] = 0x01U;
    }

    memcpy(g_bt.mac_kr, g_bt.mac_base, 6U);
    g_bt.mac_kr[2] = 0x59U;

    memcpy(g_bt.mac_ble, g_bt.mac_kr, 6U);
    mac_be_to_le(g_bt.mac_ble, g_mac_ble_le);

    apply_edr_identity_fields((bt_edr_profile_t)saved_edr_prof);

    bt_sdk_record_stage(1U);
    uint32_t sys_clk = (uint32_t)clk_get("sys");
    bt_pll_para(24000000U, sys_clk, 0U, 0U);
    bt_max_pwr_set(10U, 5U, 8U, 10U);
    /* Mandatory for Sniff window widening in lc_sniff_ctrl: without lp_winsize_init(),
     * bredr_link's lp_ws pointer stays NULL and dereferences SRAM 0x00000000 on Sniff entry! */
    lp_winsize_init(&g_cfw_lp_winsize);

    set_idle_period_slot(512U);          /* 320ms idle scan period */
    __set_user_ctrl_conn_num(1U);
    __set_support_msbc_flag(0U);
    __set_support_aac_flag(0U);
    __bt_set_update_battery_time(0U);
    __set_page_timeout_value(8192U);     /* 5.12s page timeout for Switch low-power Page Scan */
    __set_super_timeout_value(8000U);
    __set_simple_pair_param(3U, 0U, 4U); /* NoInputNoOutput SSP General Bonding */
    __change_hci_class_type(0x002508U);  /* Gamepad CoD for Switch 1 Pro & Xbox */
    /* Mandatory for Nintendo Switch btdrv: btctrler.a rejects remote LMP_SNIFF_REQ with
     * LMP_NOT_ACCEPTED(0x11) unless gbredr_local_dev[121] bit 7 is enabled here! */
    lmp_set_sniff_establish_by_remote(1U);
    /* Keep hid_independent_flag=0 so btstack SDP serves all custom .sdp_record_item entries
     * (HID 0x1124 + PnP 0x1200) instead of filtering exclusively to SDK's sdp_hid_service_data. */
    __bt_set_hid_independent_flag(0);

    /* Register Classic EDR HID callbacks before btstack_init() */
    bt_edr_switch1_init(factory_mac_le);

    le_controller_set_mac((void *)g_mac_ble_le);

    g_bt.ble_mode = g_bt_ble_mode_explicit ? saved_ble_mode : BT_BLE_MODE_MOBAPAD_KR;
    g_bt.edr_mode = saved_edr_mode;
    g_bt.started  = 1U;
    bt_sdk_record_stage(2U);
    (void)btstack_init();
    bt_sdk_record_stage(3U);
}

static uint8_t g_async_mac_valid;
static uint8_t g_async_mac_le[6];

static void bt_init_worker_task(void *p)
{
    (void)p;
    bt_core_init(g_async_mac_valid ? g_async_mac_le : NULL);
    for (;;) {
        os_time_dly(1000);
    }
}

void bt_core_start_async(const uint8_t *factory_mac_le)
{
    if (g_bt.started) {
        return;
    }
    if (factory_mac_le != NULL) {
        memcpy(g_async_mac_le, factory_mac_le, 6U);
        g_async_mac_valid = 1U;
    } else {
        g_async_mac_valid = 0U;
    }
    g_bt.started = 1U;
    bt_sdk_record_stage(10U);
    task_create(bt_init_worker_task, NULL, "bt_init");
}

static void bt_core_sys_event_handler(struct sys_event *ev)
{
    if (ev == NULL || ev->type != SYS_BT_EVENT) {
        return;
    }
    g_bt.event_cnt++;
    uint32_t arg = (uint32_t)(uintptr_t)ev->arg;
    if (arg == SYS_BT_EVENT_TYPE_CON_STATUS) {
        uint8_t btev = ev->u.bt.event;
        uint16_t tr_b = (btev == BT_STATUS_FIRST_DISCONNECT)
                      ? (uint16_t)lmp_private_get_tx_remain_buffer()
                      : (uint16_t)ev->u.bt.value;
        bt_edr_trace_push(1U, btev, tr_b, ev->u.bt.args, 8U);
        if (btev == BT_STATUS_INIT_OK) {
            g_bt_pending_init_ok = 1U;
        } else if (btev == BT_STATUS_FIRST_CONNECTED) {
            g_bt_local_edr_disc    = 0U;
            g_bt_pending_edr_state = 1U;
            if (g_bt.edr_profile != (uint8_t)BT_EDR_PROF_SWITCH1) {
                memcpy(g_bt_pending_edr_peer, ev->u.bt.args, 6U);
                g_bt_pending_edr_peer_valid = 1U;
            }
        } else if (btev == BT_STATUS_FIRST_DISCONNECT) {
            g_bt_pending_edr_state = 2U;
        }
    } else if (arg == SYS_BT_EVENT_TYPE_HCI_STATUS) {
        uint8_t hc = ev->u.bt.event;
        bt_edr_trace_push(2U, hc, (uint16_t)ev->u.bt.value, ev->u.bt.args, 8U);
        bt_edr_switch_wake_on_hci_event(hc, (uint8_t)ev->u.bt.value, ev->u.bt.args);
        if (hc == 0x33U) {
            /* HCI_EVENT_USER_CONFIRMATION_REQUEST (0x33): reply directly in btstack
             * using the exact peer BD_ADDR carried by the HCI event (never stale). */
            memcpy(g_bt_pending_pair_addr, ev->u.bt.args, 6U);
            g_bt_pending_edr_pair = 2U;
            stack_run_loop_resume();
        } else if (hc == 0x16U) {
            /* HCI_EVENT_PIN_CODE_REQUEST (0x16) */
            g_bt_pending_edr_pair = 1U;
        } else if (hc == 0x05U) {
            /* HCI_EVENT_DISCONNECTION_COMPLETE: notify Switch 1 sleep monitor and keep scan armed */
            uint8_t loc = g_bt_local_edr_disc;
            g_bt_local_edr_disc = 0U;
            bt_edr_switch1_on_hci_disconnect((uint8_t)ev->u.bt.value, loc);
            g_bt_pending_edr_state = 2U;
        } else if (hc == 0x03U && ev->u.bt.value == 0U) {
            g_bt_local_edr_disc = 0U;
        } else if (hc == 0x03U && ev->u.bt.value != 0U) {
            /* HCI_EVENT_CONNECTION_COMPLETE failed/canceled (e.g. PAGE_TIMEOUT / PAGE_CANCEL):
             * re-arm inquiry/page scan immediately so incoming host pairing never waits. */
            g_bt_pending_edr_state = 2U;
        }
    }
}

SYS_EVENT_HANDLER(SYS_BT_EVENT, bt_core_sys_event_handler, 0);

void bt_core_poll_events(uint32_t now_ms)
{
    if (g_bt_pending_init_ok != 0U) {
        g_bt_pending_init_ok = 0U;
        g_bt.init_ok = 1U;
        g_bt.init_ok_ms = now_ms;
        bt_sdk_record_stage(6U);
        if (g_bt_pending_edr_ident != 0U) {
            stack_run_loop_resume();
        }
        bt_edr_apply_mode_internal((bt_edr_mode_t)g_bt.edr_mode);
        if (!g_bt.ble_adv_on && g_bt.ble_conn_handle == 0U && g_bt.ble_mode != BT_BLE_MODE_OFF) {
            bt_ble_start_adv_internal((bt_ble_mode_t)g_bt.ble_mode);
        }
        bt_sdk_record_stage(7U);
    }

    if (g_bt_pending_edr_pair == 1U) {
        g_bt_pending_edr_pair = 0U;
        uint8_t en = 1U;
        user_send_cmd_prepare(USER_CTRL_PAIR, 1, &en);
    }

    uint8_t edr_ev = g_bt_pending_edr_state;
    if (edr_ev != 0U) {
        uint8_t prev_edr_conn = g_bt.edr_connected;
        g_bt_pending_edr_state = 0U;
        g_bt.edr_connected = (edr_ev == 1U) ? 1U : 0U;
        if (edr_ev == 2U && g_bt.edr_mode != BT_EDR_MODE_OFF) {
            /* Re-arm EDR connectable/pairing scan after disconnect */
            bt_edr_apply_mode_internal((bt_edr_mode_t)g_bt.edr_mode);
        }
        /* Shift concurrent App BLE adv between 500ms (EDR active) and 100ms (EDR idle) */
        if (prev_edr_conn != g_bt.edr_connected
            && g_bt.ble_mode == BT_BLE_MODE_MOBAPAD_KR
            && g_bt.ble_conn_handle == 0U
            && g_bt.edr_mode != BT_EDR_MODE_PAIRING) {
            bt_ble_start_adv_internal(BT_BLE_MODE_MOBAPAD_KR);
        }
    }

    if (g_bt_pending_edr_peer_valid != 0U) {
        g_bt_pending_edr_peer_valid = 0U;
        if (bt_bond_store_set_last_edr_ex(g_bt.edr_profile, g_bt_pending_edr_peer)) {
            bt_sdk_bond_mark_dirty(now_ms);
        }
    }

    /* Debounced atomic ping-pong Flash commit for EDR + BLE bonds */
    bt_sdk_bond_poll(now_ms);
    bt_edr_switch_wake_poll();

    int msg[16];
    while (os_taskq_accept(16, msg) == OS_TASKQ) {
        (void)msg;
    }
}

void bt_core_set_ble_mode(bt_ble_mode_t mode)
{
    g_bt_ble_mode_explicit = 1U;
    if (g_bt.ble_conn_handle != 0U && g_active_ble_profile != (uint8_t)mode) {
        g_bt.ble_mode = (uint8_t)mode;
        ble_op_disconnect(g_bt.ble_conn_handle);
        return;
    }
    if (g_bt.ble_conn_handle != 0U) {
        g_bt.ble_mode = (uint8_t)mode;
        return;
    }
    if (g_bt.init_ok && g_bt.ble_adv_on && g_active_ble_profile == (uint8_t)mode
        && mode != BT_BLE_MODE_OFF) {
        g_bt.ble_mode = (uint8_t)mode;
        return;
    }
    bt_ble_start_adv_internal(mode);
}

void bt_core_ble_disconnect(void)
{
    if (g_bt.init_ok && g_bt.ble_conn_handle != 0U) {
        ble_op_disconnect(g_bt.ble_conn_handle);
    }
}

void bt_core_ble_clear_bonds(void)
{
    bt_sdk_bond_clear_ble();
    if (g_bt.init_ok) {
        g_bt_pending_ble_clear = 1U;
        stack_run_loop_resume();
    }
}

void bt_core_set_edr_profile(bt_edr_profile_t prof)
{
#if CF_XBOX_BT_BLE
    prof = BT_EDR_PROF_SWITCH1;
#endif
    if (g_bt.edr_profile == (uint8_t)prof && g_bt.started) {
        return;
    }
    if (!g_bt.init_ok) {
        apply_edr_identity_fields(prof);
        if (g_bt.started) {
            g_bt_pending_edr_ident = 1U;
        }
        return;
    }
    bt_core_edr_wake_cancel();
    bt_edr_switch1_cancel_reconnect();
    user_send_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0, NULL);
    user_send_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
    user_send_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
    if (g_bt.edr_connected || bt_edr_switch1_is_connected()) {
        g_bt_local_edr_disc = 1U;
        user_send_cmd_prepare(USER_CTRL_DISCONNECTION_HCI, 0, NULL);
    }
    apply_edr_identity_fields(prof);
    g_bt_pending_edr_ident = 1U;
    stack_run_loop_resume();
}

void bt_core_set_edr_mode(bt_edr_mode_t mode)
{
    if (mode == BT_EDR_MODE_PAIRING || mode == BT_EDR_MODE_OFF) {
        bt_core_edr_wake_cancel();
        bt_edr_switch1_cancel_reconnect();
        if (g_bt.init_ok) {
            user_send_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0, NULL);
        }
    }
    bt_edr_apply_mode_internal(mode);
}

void bt_core_edr_disconnect(void)
{
    bt_core_edr_wake_cancel();
    bt_edr_switch1_cancel_reconnect();
    if (g_bt.init_ok) {
        user_send_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0, NULL);
        if (g_bt.edr_connected || bt_edr_switch1_is_connected()) {
            g_bt_local_edr_disc = 1U;
            user_send_cmd_prepare(USER_CTRL_DISCONNECTION_HCI, 0, NULL);
        }
    }
}

int bt_core_edr_reconnect(void)
{
    if (!g_bt.init_ok) {
        return -1;
    }
    if (bt_edr_switch_wake_is_active() || bt_edr_switch_wake_acl_is_pending()) {
        return -2;
    }
    if (g_bt.edr_mode == BT_EDR_MODE_OFF) {
        bt_edr_apply_mode_internal(BT_EDR_MODE_CONNECTABLE);
    }
    return bt_edr_switch1_request_reconnect(NULL);
}

int bt_core_edr_wake_switch(uint16_t timeout_ms)
{
    if (!g_bt.init_ok || g_bt.edr_profile != (uint8_t)BT_EDR_PROF_SWITCH1) {
        return -1;
    }
    if (g_bt.edr_connected || bt_edr_switch1_is_connected()) {
        return -2;
    }
    if (bt_edr_switch_wake_is_active() || bt_edr_switch_wake_acl_is_pending()) {
        return -3;
    }
    bt_edr_switch1_cancel_reconnect();
    user_send_cmd_prepare(USER_CTRL_PAGE_CANCEL, 0, NULL);
    user_send_cmd_prepare(USER_CTRL_WRITE_SCAN_DISABLE, 0, NULL);
    user_send_cmd_prepare(USER_CTRL_WRITE_CONN_DISABLE, 0, NULL);
    if (g_bt.ble_adv_on && g_bt.ble_conn_handle == 0U) {
        ble_op_adv_enable(0);
        g_bt.ble_adv_on = 0U;
    }
    int rc = bt_edr_switch1_request_wake(g_mac_edr_le, timeout_ms);
    if (rc != 0 && g_bt.edr_mode != BT_EDR_MODE_OFF) {
        bt_edr_apply_mode_internal((bt_edr_mode_t)g_bt.edr_mode);
    }
    return rc;
}

void bt_core_edr_wake_cancel(void)
{
    bt_edr_switch1_cancel_wake();
    bt_edr_switch_wake_stop();
}

int bt_core_edr_wake_is_active(void)
{
    return bt_edr_switch_wake_is_active();
}

int bt_core_edr_wake_consume_done(uint8_t *acked_out)
{
    uint8_t acked = 0U;
    if (!bt_edr_switch_wake_consume_done(&acked)) {
        return 0;
    }
    if (acked_out != NULL) {
        *acked_out = acked;
    }
    /* When acked==1, create_link_connection() already handed off a live Slave ACL link
     * to the waking console; only re-arm idle scan modes on timeout fallback. */
    if (!acked && g_bt.init_ok && g_bt.edr_mode != BT_EDR_MODE_OFF) {
        bt_edr_apply_mode_internal((bt_edr_mode_t)g_bt.edr_mode);
    }
    return 1;
}

void bt_core_edr_clear_bonds(void)
{
    bt_core_edr_disconnect();
    bt_sdk_bond_clear_edr();
}

void bt_core_get_status(bt_core_status_t *out)
{
    if (out != NULL) {
        *out = g_bt;
    }
}
