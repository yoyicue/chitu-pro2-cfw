/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Nintendo Switch 1 Pro Controller Classic Bluetooth EDR HID Profile (057E:2009).
 *
 * M3.3: Extended 224B SDP HID Descriptor + 364B L2CAP TX staging for Switch `0x31`
 * 362-byte NFC/Amiibo reports alongside 50B `0x30` & `0x21` reports.
 */
#include <stdint.h>
#include <stddef.h>
#include "generic/typedef.h"
#include "btstack/avctp_user.h"
#include "br23_irq.h"
#include "bt_bond_store.h"
#include "bt_core.h"
#include "hw_input.h"
#include "hw_nfc.h"
#include "switch1_proto.h"
#include "bt_edr_xbox.h"
#include "bt_edr_switch_wake.h"
#include "bt_edr_switch1.h"

/*
 * Verified btctrler.a / btstack.a field offsets for official public
 * Jieli-Tech/fw-AC63_BT_SDK (ac63_bt_sdk_release_v2.1.0).
 * Every constant below is cross-checked against the linked ELF at build time
 * by tools/elf_audit.py so any SDK ABI shift fails compilation immediately.
 */
#define BT_OFF_LCONN_IS_SLAVE     138U
#define BT_OFF_LCONN_SNIFF_STATE  171U
#define BT_OFF_LCONN_FLAGS        174U
#define BT_OFF_LCONN_LINK         220U
#define BT_OFF_LCONN_SCTRL        224U
#define BT_OFF_SCTRL_TSNIFF       14U
#define BT_OFF_SCTRL_NATTEMPT     16U
#define BT_OFF_LINK_SNIFF_FLAGS   65U
#define BT_OFF_LINK_ACLU_LIST     216U
#define BT_OFF_LINK_TX_BUF0       232U
#define BT_OFF_LINK_TX_BUF1       236U
#define BT_OFF_L2CAP_CON_HANDLE   4U
#define BT_OFF_L2CAP_REMOTE_CID   32U
#define BT_OFF_L2CAP_FCS_GATE     38U

extern uint32_t br23_millis(void);
extern int      memcmp(const void *s1, const void *s2, size_t n);

extern void     hid_diy_regiest_callback(void *msg_cb, void *interrupt_cb);
extern int      __real_lc_sniff_ctrl(void *link, int cmd, void *arg);
extern int      l2cap_send_prepared(uint8_t *acl_buf, uint16_t local_cid, uint16_t len, uint8_t flag);
extern void     __real_bredr_power_off(int slots);
extern int      __real_hid_send_cmd_ioctrl(const uint8_t *addr, int cmd);
extern int      __real_link_conn_tx_empty(void *link);
extern void     __real_lmp_tx_encryption_mode_req_dly(void *conn);
extern void     __real_lmp_tx_unsniff_req(void *conn);
extern uint8_t *hci_get_outgoing_acl_packet_buffer(uint16_t size);
extern void    *l2cap_get_channel_for_local_cid(uint16_t local_cid);
extern void    *lmp_conn_for_handle(uint16_t handle);
extern void    *lmp_conn_for_link(void *link);
extern int      lmp_hci_cmd_to_conn_for_handle(uint16_t handle, int argc, ...);
extern uint32_t lmp_private_get_tx_remain_buffer(void);
extern void     stack_run_loop_resume(void);
extern void    *memcpy(void *dst, const void *src, size_t n);
extern void    *memset(void *s, int c, size_t n);

typedef struct {
    void    *offset_item;
    uint32_t service_record_handle;
    uint8_t *service_record;
} cfw_sdp_record_item_t;

#define CFW_SDP_REGISTER(name) \
    const cfw_sdp_record_item_t name __attribute__((section(".sdp_record_item"), used))

/*
 * Standard Switch Pro SDP PnP (0x1200) Record (143B + 2B terminator):
 *   VID 0x057E (Nintendo), PID 0x2009 (Pro Controller), Ver 0x0001, USB-IF source 0x0002.
 */
static const uint8_t g_sdp_switch_pnp_record[] = {
    0x36U, 0x00U, 0x8CU,
    0x09U, 0x00U, 0x00U, 0x0AU, 0x00U, 0x01U, 0x00U, 0x01U,
    0x09U, 0x00U, 0x01U, 0x35U, 0x03U, 0x19U, 0x12U, 0x00U,
    0x09U, 0x00U, 0x04U, 0x35U, 0x0DU,
      0x35U, 0x06U, 0x19U, 0x01U, 0x00U, 0x09U, 0x00U, 0x01U,
      0x35U, 0x03U, 0x19U, 0x00U, 0x01U,
    0x09U, 0x00U, 0x06U, 0x35U, 0x09U,
      0x09U, 0x65U, 0x6EU, 0x09U, 0x00U, 0x6AU, 0x09U, 0x01U, 0x00U,
    0x09U, 0x00U, 0x09U, 0x35U, 0x08U,
      0x35U, 0x06U, 0x19U, 0x12U, 0x00U, 0x09U, 0x01U, 0x00U,
    0x09U, 0x01U, 0x00U, 0x25U, 0x1BU,
      'W','i','r','e','l','e','s','s',' ','G','a','m','e','p','a','d',' ',
      'P','n','P',' ','S','e','r','v','e','r',
    0x09U, 0x01U, 0x01U, 0x25U, 0x07U,
      'G','a','m','e','p','a','d',
    0x09U, 0x02U, 0x00U, 0x09U, 0x01U, 0x03U,
    0x09U, 0x02U, 0x01U, 0x09U, 0x05U, 0x7EU,
    0x09U, 0x02U, 0x02U, 0x09U, 0x20U, 0x09U,
    0x09U, 0x02U, 0x03U, 0x09U, 0x00U, 0x01U,
    0x09U, 0x02U, 0x04U, 0x28U, 0x01U,
    0x09U, 0x02U, 0x05U, 0x09U, 0x00U, 0x02U,
    0x00U, 0x00U,
};

/*
 * Standard Switch Pro Bluetooth HID (0x1124) SDP Record (384B + 2B terminator):
 *   Profile v0x0101, 170B (0xAA) official Switch Pro Bluetooth HID Report Descriptor
 *   (Input 0x21/0x30 49B, 0x31/0x32/0x33 362B NFC, 0x3F 12B; Output 0x01/0x10/0x11/0x12 49B),
 *   HIDNormallyConnectable = false (0x00).
 */
static const uint8_t g_sdp_switch_hid_record[] = {
    0x36U, 0x01U, 0x7DU,                                         /* DES, len = 381 */
    0x09U, 0x00U, 0x00U, 0x0AU, 0x00U, 0x01U, 0x00U, 0x00U,
    0x09U, 0x00U, 0x01U, 0x35U, 0x03U, 0x19U, 0x11U, 0x24U,
    0x09U, 0x00U, 0x04U, 0x35U, 0x0DU,
      0x35U, 0x06U, 0x19U, 0x01U, 0x00U, 0x09U, 0x00U, 0x11U,
      0x35U, 0x03U, 0x19U, 0x00U, 0x11U,
    0x09U, 0x00U, 0x05U, 0x35U, 0x03U, 0x19U, 0x10U, 0x02U,
    0x09U, 0x00U, 0x06U, 0x35U, 0x09U,
      0x09U, 0x65U, 0x6EU, 0x09U, 0x00U, 0x6AU, 0x09U, 0x01U, 0x00U,
    0x09U, 0x00U, 0x09U, 0x35U, 0x08U,
      0x35U, 0x06U, 0x19U, 0x11U, 0x24U, 0x09U, 0x01U, 0x01U,
    0x09U, 0x00U, 0x0DU, 0x35U, 0x0FU,
      0x35U, 0x0DU,
        0x35U, 0x06U, 0x19U, 0x01U, 0x00U, 0x09U, 0x00U, 0x13U,
        0x35U, 0x03U, 0x19U, 0x00U, 0x11U,
    0x09U, 0x01U, 0x00U, 0x25U, 0x10U,
      'W','i','r','e','l','e','s','s',' ','G','a','m','e','p','a','d',
    0x09U, 0x01U, 0x01U, 0x25U, 0x07U,
      'G','a','m','e','p','a','d',
    0x09U, 0x01U, 0x02U, 0x25U, 0x08U,
      'N','i','n','t','e','n','d','o',
    0x09U, 0x02U, 0x01U, 0x09U, 0x01U, 0x11U,
    0x09U, 0x02U, 0x02U, 0x08U, 0x08U,
    0x09U, 0x02U, 0x03U, 0x08U, 0x21U,
    0x09U, 0x02U, 0x04U, 0x28U, 0x01U,
    0x09U, 0x02U, 0x05U, 0x28U, 0x01U,
    /* 0x0206 HIDDescriptorList: DES(176) -> DES(174) -> U8(0x22), STR(170 = 0xAA) */
    0x09U, 0x02U, 0x06U, 0x35U, 0xB0U,
      0x35U, 0xAEU,
        0x08U, 0x22U,
        0x25U, 0xAAU,
          0x05U, 0x01U, 0x09U, 0x05U, 0xA1U, 0x01U, 0x06U, 0x01U, 0xFFU,
          0x85U, 0x21U, 0x09U, 0x21U, 0x75U, 0x08U, 0x95U, 0x30U, 0x81U, 0x02U,
          0x85U, 0x30U, 0x09U, 0x30U, 0x75U, 0x08U, 0x95U, 0x30U, 0x81U, 0x02U,
          0x85U, 0x31U, 0x09U, 0x31U, 0x75U, 0x08U, 0x96U, 0x69U, 0x01U, 0x81U, 0x02U,
          0x85U, 0x32U, 0x09U, 0x32U, 0x75U, 0x08U, 0x96U, 0x69U, 0x01U, 0x81U, 0x02U,
          0x85U, 0x33U, 0x09U, 0x33U, 0x75U, 0x08U, 0x96U, 0x69U, 0x01U, 0x81U, 0x02U,
          0x85U, 0x3FU, 0x05U, 0x09U, 0x19U, 0x01U, 0x29U, 0x10U, 0x15U, 0x00U, 0x25U, 0x01U,
          0x75U, 0x01U, 0x95U, 0x10U, 0x81U, 0x02U, 0x05U, 0x01U, 0x09U, 0x39U, 0x15U, 0x00U,
          0x25U, 0x07U, 0x75U, 0x04U, 0x95U, 0x01U, 0x81U, 0x42U, 0x05U, 0x09U, 0x75U, 0x04U,
          0x95U, 0x01U, 0x81U, 0x01U, 0x05U, 0x01U, 0x09U, 0x30U, 0x09U, 0x31U, 0x09U, 0x33U,
          0x09U, 0x34U, 0x16U, 0x00U, 0x00U, 0x27U, 0xFFU, 0xFFU, 0x00U, 0x00U, 0x75U, 0x10U,
          0x95U, 0x04U, 0x81U, 0x02U, 0x06U, 0x01U, 0xFFU,
          0x85U, 0x01U, 0x09U, 0x01U, 0x75U, 0x08U, 0x95U, 0x30U, 0x91U, 0x02U,
          0x85U, 0x10U, 0x09U, 0x10U, 0x75U, 0x08U, 0x95U, 0x30U, 0x91U, 0x02U,
          0x85U, 0x11U, 0x09U, 0x11U, 0x75U, 0x08U, 0x95U, 0x30U, 0x91U, 0x02U,
          0x85U, 0x12U, 0x09U, 0x12U, 0x75U, 0x08U, 0x95U, 0x30U, 0x91U, 0x02U,
          0xC0U,
    0x09U, 0x02U, 0x07U, 0x35U, 0x08U,
      0x35U, 0x06U, 0x09U, 0x04U, 0x09U, 0x09U, 0x01U, 0x00U,
    0x09U, 0x02U, 0x09U, 0x28U, 0x01U,
    0x09U, 0x02U, 0x0AU, 0x28U, 0x01U,
    0x09U, 0x02U, 0x0CU, 0x09U, 0x0CU, 0x80U,
    0x09U, 0x02U, 0x0DU, 0x28U, 0x00U,
    0x09U, 0x02U, 0x0EU, 0x28U, 0x00U,
    0x00U, 0x00U,
};

_Static_assert(sizeof(g_sdp_switch_pnp_record) == 145U,
               "Switch SDP PnP record length must match DES header 0x008C + 5");
_Static_assert(sizeof(g_sdp_switch_hid_record) == 386U,
               "Switch SDP HID record length must match DES header 0x017D + 5");

/* Mutable SRAM SDP buffers (dereferenced dynamically by btstack sdp_packet_handler) */
static uint8_t g_active_sdp_hid_buf[552];
static uint8_t g_active_sdp_pnp_buf[152];

CFW_SDP_REGISTER(cfw_switch_hid_sdp_item) = {
    .offset_item           = NULL,
    .service_record_handle = 0x00010000U,
    .service_record        = g_active_sdp_hid_buf,
};

CFW_SDP_REGISTER(cfw_switch_pnp_sdp_item) = {
    .offset_item           = NULL,
    .service_record_handle = 0x00010001U,
    .service_record        = g_active_sdp_pnp_buf,
};

#define EDR_MAX_PKT_LEN 364U /* 0xA1 HIDP header + up to 362B Switch 0x31 report */
#define EDR_TX_SLOTS    4U
#define EDR_REP_Q_SIZE  4U

static switch1_proto_t        g_sw_edr;
static bt_edr_switch1_stats_t g_edr_st;
static gp_state_t             g_last_gp;
static uint8_t                g_saved_spi_colors[13];
static uint8_t                g_saved_spi_colors_valid;
static uint8_t                g_saved_spi_stick_user[22];
static uint8_t                g_saved_spi_imu_user[26];
static uint8_t                g_saved_spi_user_cal_valid;

#if !CF_XBOX_BT_BLE
/* Xbox Classic BT (045E:02E0) runtime state */
static uint8_t                g_xb_last_rpt1[BT_EDR_XBOX_RPT1_PKT_LEN];
static uint8_t                g_xb_rpt1_valid;
static uint8_t                g_xb_prev_guide;
static uint8_t                g_xb_last_bat;
static uint32_t               g_xb_conn_ms;
static volatile uint8_t       g_xb_rmb_dirty;
static volatile uint8_t       g_xb_rmb_l;
static volatile uint8_t       g_xb_rmb_r;
static volatile uint8_t       g_xb_rmb_lt;
static volatile uint8_t       g_xb_rmb_rt;
static volatile uint32_t      g_xb_rmb_dur;
#endif

static uint8_t                g_edr_tx_slots[EDR_TX_SLOTS][EDR_MAX_PKT_LEN];
static uint16_t               g_edr_tx_q_cid[EDR_TX_SLOTS];
static uint16_t               g_edr_tx_q_len[EDR_TX_SLOTS];
static volatile uint8_t       g_edr_tx_q_head;
static volatile uint8_t       g_edr_tx_q_tail;

static uint8_t                g_rep_q[EDR_REP_Q_SIZE][50];
static volatile uint8_t       g_rep_head;
static volatile uint8_t       g_rep_tail;

static uint32_t               g_last_tx_ms;
static uint8_t                g_last_tx_imu_seq;
static uint8_t                g_tx_imu_seq_valid;
static uint8_t                g_tx_btn_valid;
static uint32_t               g_last_tx_buttons;
static uint8_t                g_last_tx_dpad;
static int16_t                g_last_tx_lx;
static int16_t                g_last_tx_ly;
static int16_t                g_last_tx_rx;
static int16_t                g_last_tx_ry;
static uint32_t               g_last_obs_buttons;
static uint8_t                g_last_obs_dpad;
static uint32_t               g_pending_press_btns;
static uint8_t                g_pending_press_udlr;
static uint8_t                g_first_rpt_logged;

static uint8_t                g_reconn_mac[6];
static volatile uint8_t       g_reconn_pending;
static uint8_t                g_wake_peer_mac[6];
static uint8_t                g_wake_local_mac[6];
static uint16_t               g_wake_timeout_ms;
static volatile uint8_t       g_wake_req_pending;
static uint8_t                g_captured_peer_mac[6];
static volatile uint8_t       g_captured_peer_dirty;
static uint8_t                g_hci_state_pending = 0xFFU;
static uint32_t               g_hci_state_due_ms;
static volatile uint8_t       g_sleep_req_pending;
static volatile uint8_t       g_sw_hid_session_ready;
static volatile uint8_t       g_sniff_short_active;
static uint8_t                g_edr_inited;

#define EDR_TRACE_CAP 24U
static bt_edr_trace_ev_t      g_trace_ring[EDR_TRACE_CAP];
static volatile uint32_t      g_trace_wr;

void bt_edr_trace_push(uint8_t tag, uint8_t a, uint16_t b, const uint8_t *data, uint8_t len)
{
    uint32_t idx = g_trace_wr % EDR_TRACE_CAP;
    bt_edr_trace_ev_t *e = &g_trace_ring[idx];
    e->ms  = br23_millis();
    e->tag = tag;
    e->a   = a;
    e->b   = b;
    if (len > 20U) len = 20U;
    e->len = len;
    if (data != NULL && len > 0U) {
        memcpy(e->data, data, len);
    }
    g_trace_wr++;
}

uint32_t bt_edr_trace_read(bt_edr_trace_ev_t *out, uint32_t max_n)
{
    if (out == NULL || max_n == 0U) return 0U;
    uint32_t tot = g_trace_wr;
    uint32_t cnt = (tot < EDR_TRACE_CAP) ? tot : EDR_TRACE_CAP;
    if (cnt > max_n) cnt = max_n;
    uint32_t start = tot - cnt;
    for (uint32_t i = 0U; i < cnt; i++) {
        out[i] = g_trace_ring[(start + i) % EDR_TRACE_CAP];
    }
    return cnt;
}

void bt_edr_trace_clear(void)
{
    g_trace_wr = 0U;
}

static int edr_enqueue_tx(uint16_t cid, const uint8_t *pkt, uint16_t len)
{
    if (cid == 0U || pkt == NULL || len == 0U || len > EDR_MAX_PKT_LEN) {
        return -1;
    }
    local_irq_disable();
    uint8_t head = g_edr_tx_q_head;
    uint8_t next = (uint8_t)((head + 1U) & (EDR_TX_SLOTS - 1U));
    if (next == g_edr_tx_q_tail) {
        local_irq_enable();
        g_edr_st.tx_drop_cnt++;
        return -1;
    }
    memcpy(g_edr_tx_slots[head], pkt, len);
    g_edr_tx_q_cid[head] = cid;
    g_edr_tx_q_len[head] = len;
    g_edr_tx_q_head      = next;
    local_irq_enable();

    stack_run_loop_resume();
    return 0;
}

int __wrap_hid_diy_data_try_send(uint16_t cid, const uint8_t *buf, uint16_t len)
{
    return (edr_enqueue_tx(cid, buf, len) == 0) ? 0 : 4;
}

int __wrap_hid_send_cmd_ioctrl(const uint8_t *addr, int cmd)
{
    return __real_hid_send_cmd_ioctrl(addr, cmd);
}

void __wrap_lmp_tx_encryption_mode_req_dly(void *conn)
{
    if (conn != NULL) {
        uint16_t flags = *(const uint16_t *)((const uint8_t *)conn + BT_OFF_LCONN_FLAGS);
        if ((flags & 0x04U) != 0U) {
            return;
        }
    }
    __real_lmp_tx_encryption_mode_req_dly(conn);
}

/*
 * JieLi btctrler.a (bredr_link.c:connection_rx_handler) is tuned for A2DP audio
 * and automatically calls lmp_tx_unsniff_req() whenever ANY ACL-U packet arrives
 * in Sniff mode. On real Nintendo Switch, exiting "Change Grip/Order" transitions
 * the Pro Controller into T=8 (5ms) gameplay Sniff mode followed by 0x10 rumble
 * packets; sending controller-initiated LMP_UNSNIFF_REQ causes Switch btdrv to
 * immediately tear down the link (0x13) ~280ms later. Stock 0.22 never exits
 * Sniff on ACL RX, letting the Switch master own all Sniff transitions.
 */
void __wrap_lmp_tx_unsniff_req(void *conn)
{
    if (g_edr_st.active_profile == 0U) {
        return;
    }
    __real_lmp_tx_unsniff_req(conn);
}

/*
 * Prevent lmp_sniff_anchor_point_set() from multiplying the wakeup interval when
 * TX is empty during Switch T=8 (5ms) gameplay Sniff. Calling __real_link_conn_tx_empty()
 * preserves connection_tx_handler() FIFO priming while returning 0 in Sniff
 * (link[BT_OFF_LINK_SNIFF_FLAGS] != 0) keeps every Sniff anchor active like Stock 0.22.
 */
int __wrap_link_conn_tx_empty(void *link)
{
    int empty = __real_link_conn_tx_empty(link);
    if (g_edr_st.active_profile == 0U && link != NULL
        && (((const uint8_t *)link)[BT_OFF_LINK_SNIFF_FLAGS] & 0x0BU) != 0U) {
        return 0;
    }
    return empty;
}

/*
 * Sniff correlator window & BREDR radio power-management guards for short T_sniff:
 *
 * 1. Skip Slave lc_sniff_ctrl(link, 2/3, arg) widening whenever (N_attempt < 4 || T_sniff < 48),
 *    holding early wakeup fixed at 2 slots instead of growing rx_win_us to 6.5 slots and
 *    shifting CLKOFFSET across T=8 (5ms) Switch gameplay Sniff anchors (while preserving
 *    negotiated N_attempt=1 so 2*1+4 = 6 slots < 8 cleanly cycles suspend/resume each anchor).
 *
 * 2. Suppress SDK idle_resume -> bredr_power_off while connected or in short Sniff (T < 65)
 *    so the BREDR transceiver is never powered down mid-gameplay until Supervision Timeout.
 */
int __wrap_lc_sniff_ctrl(void *link, int cmd, void *arg)
{
    if (cmd == 6) {
        g_sniff_short_active = 0U;
        return __real_lc_sniff_ctrl(link, cmd, arg);
    }

    uint8_t *lconn = (link != NULL) ? (uint8_t *)lmp_conn_for_link(link) : NULL;
    if (lconn != NULL) {
        uint8_t *sctrl = *(uint8_t *const *)(lconn + BT_OFF_LCONN_SCTRL);
        if (sctrl != NULL) {
            uint16_t t_sniff   = *(const uint16_t *)(sctrl + BT_OFF_SCTRL_TSNIFF);
            uint16_t n_attempt = *(const uint16_t *)(sctrl + BT_OFF_SCTRL_NATTEMPT);
            g_sniff_short_active = (t_sniff > 0U && t_sniff < 65U) ? 1U : 0U;
            if (lconn[BT_OFF_LCONN_IS_SLAVE] != 0U && (n_attempt < 4U || t_sniff < 48U)) {
                if (cmd == 2) {
                    return 0;
                }
                if (cmd == 3) {
                    return 2;
                }
            }
        }
    }
    return __real_lc_sniff_ctrl(link, cmd, arg);
}

void __wrap_bredr_power_off(int slots)
{
    if (g_sniff_short_active || g_edr_st.connected || bt_edr_switch_wake_is_active()) {
        return;
    }
    __real_bredr_power_off(slots);
}

/*
 * JieLi btstack.a (l2cap.c.o) initializes l2cap_channel->fcs_gate (byte offset +38)
 * to 0x04 and only clears it when the remote L2CAP Extended Features Mask (InfoType 0x0002)
 * has bit 4 (0x10, FCS Option) == 0. Real Nintendo Switch Broadcom btdrv advertises
 * bit 4 = 1 while opening HID Control/Interrupt (0x0011/0x0013) in Basic Mode, leaving
 * channel[38] == 4 forever; l2cap_send_internal() then silently returns 0 without
 * transmitting and leaks bredr_tx_bulk buffers.
 *
 * Clearing channel[38] on active L2CAP channels unblocks internal hid.c.o Control replies,
 * and sending HID reports directly via hci_get_outgoing_acl_packet_buffer() +
 * l2cap_send_prepared() transmits cleanly with zero gate or buffer leak.
 */
static void edr_clear_l2cap_fcs_gate(void)
{
    for (uint16_t c = 0x40U; c < 0x50U; c++) {
        uint8_t *ch = (uint8_t *)l2cap_get_channel_for_local_cid(c);
        if (ch != NULL) {
            ch[BT_OFF_L2CAP_FCS_GATE] = 0U;
        }
    }
}

static int edr_l2cap_send_direct(uint16_t cid, const uint8_t *data, uint16_t len,
                                 uint8_t *sniff_out, uint16_t *tsniff_out, uint16_t *rcid_out)
{
    uint8_t *ch = (uint8_t *)l2cap_get_channel_for_local_cid(cid);
    if (ch == NULL) {
        return -1;
    }
    ch[BT_OFF_L2CAP_FCS_GATE] = 0U;
    uint16_t con_handle = *(const uint16_t *)(ch + BT_OFF_L2CAP_CON_HANDLE);
    uint16_t remote_cid = *(const uint16_t *)(ch + BT_OFF_L2CAP_REMOTE_CID);
    if (rcid_out != NULL) {
        *rcid_out = remote_cid;
    }

    uint8_t  s_state = 0U;
    uint16_t t_sniff = 0U;
    uint8_t *lconn   = (uint8_t *)lmp_conn_for_handle(con_handle);
    if (lconn != NULL) {
        s_state = lconn[BT_OFF_LCONN_SNIFF_STATE];
        uint8_t *sctrl = *(uint8_t *const *)(lconn + BT_OFF_LCONN_SCTRL);
        if (sctrl != NULL) {
            t_sniff = *(const uint16_t *)(sctrl + BT_OFF_SCTRL_TSNIFF);
        }
    }
    if (sniff_out != NULL)  *sniff_out  = s_state;
    if (tsniff_out != NULL) *tsniff_out = t_sniff;

    uint8_t *acl_buf = hci_get_outgoing_acl_packet_buffer((uint16_t)(len + 8U));
    if (acl_buf == NULL) {
        return -2;
    }
    memcpy(acl_buf + 8U, data, len);
    return l2cap_send_prepared(acl_buf, cid, len, 0U);
}

static int edr_send_raw(const uint8_t *pkt, uint16_t len)
{
    return edr_enqueue_tx(g_edr_st.hid_cid, pkt, len);
}

/*
 * Inspect total in-flight ACL-U packets on bredr_link: active baseband ARQ slots
 * `tx_buf[0..1]` plus waiting `aclu_list` nodes.
 * Keeping `queued == 0 && inflight == 0` ensures stale button states never queue up.
 */
static uint32_t edr_link_aclu_inflight(uint16_t cid, uint32_t *queued_out)
{
    if (queued_out != NULL) {
        *queued_out = 0U;
    }
    uint8_t *ch = (uint8_t *)l2cap_get_channel_for_local_cid(cid);
    if (ch == NULL) {
        return 0U;
    }
    uint16_t con_handle = *(const uint16_t *)(ch + BT_OFF_L2CAP_CON_HANDLE);
    local_irq_disable();
    uint8_t *lconn = (uint8_t *)lmp_conn_for_handle(con_handle);
    uint8_t *link  = (lconn != NULL) ? *(uint8_t *const *)(lconn + BT_OFF_LCONN_LINK) : NULL;
    uint32_t q_cnt = 0U;
    uint32_t hw_cnt = 0U;
    if (link != NULL) {
        const uint8_t *s0 = *(const uint8_t *const *)(link + BT_OFF_LINK_TX_BUF0);
        const uint8_t *s1 = *(const uint8_t *const *)(link + BT_OFF_LINK_TX_BUF1);
        if (s0 != NULL && s0[6] != 3U) {
            hw_cnt++;
        }
        if (s1 != NULL && s1 != s0 && s1[6] != 3U) {
            hw_cnt++;
        }
        const void *head = (const void *)(link + BT_OFF_LINK_ACLU_LIST);
        const void *cur  = *(const void *const *)head;
        while (cur != NULL && cur != head && q_cnt < 4U) {
            q_cnt++;
            cur = *(const void *const *)cur;
        }
    }
    local_irq_enable();
    if (queued_out != NULL) {
        *queued_out = q_cnt;
    }
    return hw_cnt + q_cnt;
}

static void edr_hid_msg_cb(uint32_t msg, uint8_t *packet, uint32_t packet_size)
{
    bt_edr_trace_push(3U, (uint8_t)msg, (uint16_t)packet_size, packet,
                      (packet != NULL) ? (uint8_t)((packet_size > 20U) ? 20U : packet_size) : 0U);
    if (msg == 1U && packet != NULL) {
        uint16_t cid = (uint16_t)((uint16_t)packet[2] | ((uint16_t)packet[3] << 8));
        bt_edr_switch_wake_note_hid_connected();
        edr_clear_l2cap_fcs_gate();
        switch1_proto_init(&g_sw_edr, 0U);
        g_edr_st.hid_cid        = cid;
        g_edr_st.connected      = 1U;
        g_edr_st.imu_enabled    = 0U;
        g_edr_st.rumble_enabled = 0U;
        g_edr_st.led_mask       = 0x01U;
        g_rep_head              = 0U;
        g_rep_tail              = 0U;
        g_first_rpt_logged      = 0U;
        g_tx_imu_seq_valid      = 0U;
        g_tx_btn_valid          = 0U;
        g_last_tx_buttons       = 0U;
        g_last_tx_dpad          = 8U;
        g_last_tx_lx            = 0;
        g_last_tx_ly            = 0;
        g_last_tx_rx            = 0;
        g_last_tx_ry            = 0;
        g_last_obs_buttons      = 0U;
        g_last_obs_dpad         = 8U;
        g_pending_press_btns    = 0U;
        g_pending_press_udlr    = 0U;
        g_hci_state_pending     = 0xFFU;
        g_sw_hid_session_ready  = 0U;
        g_edr_st.tx_drop_cnt    = 0U;
        g_last_tx_ms            = br23_millis() - 250U; /* Emit initial 0x3F on next 1ms tick */
#if !CF_XBOX_BT_BLE
        g_xb_rpt1_valid         = 0U;
        g_xb_prev_guide         = 0U;
        g_xb_last_bat           = 0xFFU;
        g_xb_conn_ms            = br23_millis();
#endif
        local_irq_disable();
        g_edr_tx_q_head         = 0U;
        g_edr_tx_q_tail         = 0U;
        g_reconn_pending        = 0U;
        local_irq_enable();

        bd_addr_t peer;
        if (restore_remote_device_info_opt(&peer, 1U, 0U) > 0U) {
            local_irq_disable();
            memcpy(g_captured_peer_mac, peer, 6U);
            g_captured_peer_dirty = (g_edr_st.active_profile == 1U) ? 1U : 0U;
            local_irq_enable();
        }
    } else if (msg == 2U) {
        /* If Switch already sent Subcmd 0x06 (HCI state = 0x00 sleep) and tore down
         * HID L2CAP faster than our 80 ms grace timer, honor sleep immediately! */
        uint8_t pend_hci = g_hci_state_pending;
        if (pend_hci == 0xFFU && g_sw_edr.hci_state_dirty) {
            pend_hci = g_sw_edr.hci_state_req;
        }
        if (bt_edr_switch1_should_sleep_on_disc(g_edr_st.active_profile, 0U, 0U, 0U, pend_hci)) {
            g_sleep_req_pending      = 1U;
            g_sw_hid_session_ready   = 0U;
            g_sw_edr.hci_state_dirty = 0U;
            g_sw_edr.hci_state_req   = 0xFFU;
        }
        g_sniff_short_active    = 0U;
        g_edr_st.hid_cid        = 0U;
        g_edr_st.connected      = 0U;
        g_edr_st.imu_enabled    = 0U;
        g_edr_st.rumble_enabled = 0U;
        g_rep_head              = 0U;
        g_rep_tail              = 0U;
        g_first_rpt_logged      = 0U;
        g_tx_imu_seq_valid      = 0U;
        g_tx_btn_valid          = 0U;
        g_last_tx_lx            = 0;
        g_last_tx_ly            = 0;
        g_last_tx_rx            = 0;
        g_last_tx_ry            = 0;
        g_pending_press_btns    = 0U;
        g_pending_press_udlr    = 0U;
        g_hci_state_pending     = 0xFFU;
        g_edr_st.tx_drop_cnt    = 0U;
        g_last_tx_ms            = br23_millis() - 250U; /* Emit initial 0x3F on next 1ms tick */
#if !CF_XBOX_BT_BLE
        g_xb_rpt1_valid         = 0U;
#endif
        local_irq_disable();
        g_edr_tx_q_head         = 0U;
        g_edr_tx_q_tail         = 0U;
#if !CF_XBOX_BT_BLE
        if (g_edr_st.active_profile == 1U) {
            g_xb_rmb_l     = 0U;
            g_xb_rmb_r     = 0U;
            g_xb_rmb_lt    = 0U;
            g_xb_rmb_rt    = 0U;
            g_xb_rmb_dur   = 0U;
            g_xb_rmb_dirty = 1U;
        } else
#endif
        {
            g_sw_edr.mcu_req_op     = (uint8_t)SW1_MCU_REQ_SUSPEND;
            g_sw_edr.rumble_raw[0] = 0x00U; g_sw_edr.rumble_raw[1] = 0x01U;
            g_sw_edr.rumble_raw[2] = 0x40U; g_sw_edr.rumble_raw[3] = 0x40U;
            g_sw_edr.rumble_raw[4] = 0x00U; g_sw_edr.rumble_raw[5] = 0x01U;
            g_sw_edr.rumble_raw[6] = 0x40U; g_sw_edr.rumble_raw[7] = 0x40U;
            g_sw_edr.rumble_dirty  = 1U;
        }
        local_irq_enable();
    }
}

static void edr_hid_rx_cb(uint8_t *packet, uint16_t size)
{
    bt_edr_trace_push(4U, (packet != NULL && size > 0U) ? packet[0] : 0U, size, packet,
                      (packet != NULL) ? (uint8_t)((size > 20U) ? 20U : size) : 0U);
    if (packet == NULL || size < 3U || (packet[0] != 0xA2U && packet[0] != 0x52U)) {
        return;
    }
    g_edr_st.rx_cnt++;

#if !CF_XBOX_BT_BLE
    if (g_edr_st.active_profile == 1U) {
        uint8_t  l = 0U, r = 0U, lt = 0U, rt = 0U;
        uint32_t dur = 0U;
        if (bt_edr_xbox_parse_output(packet, size, &l, &r, &lt, &rt, &dur)) {
            g_edr_st.rumble_enabled = 1U;
            local_irq_disable();
            g_xb_rmb_l     = l;
            g_xb_rmb_r     = r;
            g_xb_rmb_lt    = lt;
            g_xb_rmb_rt    = rt;
            g_xb_rmb_dur   = dur;
            g_xb_rmb_dirty = 1U;
            local_irq_enable();
        }
        return;
    }
#endif

    const uint8_t *payload = &packet[1];
    uint16_t plen = (uint16_t)(size - 1U);

    uint8_t rep[50];
    rep[0] = 0xA1U;
    if (switch1_proto_handle_output(&g_sw_edr, &g_last_gp, payload, plen, &rep[1], 49U)) {
        g_edr_st.subcmd_cnt++;
        g_sw_hid_session_ready  = 1U;
        g_edr_st.imu_enabled    = g_sw_edr.imu_enabled;
        g_edr_st.rumble_enabled = g_sw_edr.rumble_enabled;
        g_edr_st.led_mask       = g_sw_edr.led_mask;
        if (g_edr_st.subcmd_cnt >= 2U && g_sw_edr.report_mode == 0x30U) {
            g_captured_peer_dirty = 1U;
        }

        /* Enqueue immediately for btstack ble_profile_loop() TX; fallback to g_rep_q if full */
        if (edr_send_raw(rep, 50U) != 0) {
            uint8_t next = (uint8_t)((g_rep_head + 1U) & (EDR_REP_Q_SIZE - 1U));
            if (next != g_rep_tail) {
                memcpy(g_rep_q[g_rep_head], rep, 50U);
                g_rep_head = next;
            }
        }
    }
}

void bt_edr_set_profile(uint8_t is_xbox)
{
#if CF_XBOX_BT_BLE
    (void)is_xbox;
    g_edr_st.active_profile = 0U;
    memcpy(g_active_sdp_hid_buf, g_sdp_switch_hid_record, sizeof(g_sdp_switch_hid_record));
    memcpy(g_active_sdp_pnp_buf, g_sdp_switch_pnp_record, sizeof(g_sdp_switch_pnp_record));
#else
    g_edr_st.active_profile = is_xbox ? 1U : 0U;
    if (is_xbox) {
        uint16_t hlen = 0U, plen = 0U;
        const uint8_t *hrec = bt_edr_xbox_get_sdp_hid_record(&hlen);
        const uint8_t *prec = bt_edr_xbox_get_sdp_pnp_record(&plen);
        memcpy(g_active_sdp_hid_buf, hrec, hlen);
        memcpy(g_active_sdp_pnp_buf, prec, plen);
    } else {
        memcpy(g_active_sdp_hid_buf, g_sdp_switch_hid_record, sizeof(g_sdp_switch_hid_record));
        memcpy(g_active_sdp_pnp_buf, g_sdp_switch_pnp_record, sizeof(g_sdp_switch_pnp_record));
    }
#endif
}

uint8_t bt_edr_get_profile(void)
{
    return g_edr_st.active_profile;
}

void bt_edr_switch1_init(const uint8_t *factory_mac_le)
{
    uint8_t saved_prof = g_edr_st.active_profile;
    memset(&g_edr_st, 0, sizeof(g_edr_st));
    g_edr_st.led_mask = 0x01U;
    bt_edr_set_profile(saved_prof);
    switch1_proto_init(&g_sw_edr, 0U);
    if (g_saved_spi_colors_valid) {
        switch1_proto_set_colors(&g_sw_edr, g_saved_spi_colors);
    }
    if (g_saved_spi_user_cal_valid) {
        switch1_proto_set_user_cal(&g_sw_edr, g_saved_spi_stick_user, g_saved_spi_imu_user);
    }
    if (factory_mac_le != NULL) {
        switch1_proto_set_mac(&g_sw_edr, factory_mac_le);
    }
    g_hci_state_pending    = 0xFFU;
    g_sleep_req_pending    = 0U;
    g_sw_hid_session_ready = 0U;
    g_edr_inited           = 1U;
    hid_diy_regiest_callback((void *)edr_hid_msg_cb, (void *)edr_hid_rx_cb);
}

void bt_edr_switch1_tick(const gp_state_t *st, uint32_t now_ms)
{
    if (st != NULL) {
        g_last_gp = *st;
    }
    if (!g_edr_inited) {
        return;
    }

    if (g_captured_peer_dirty) {
        uint8_t peer[6];
        local_irq_disable();
        memcpy(peer, g_captured_peer_mac, 6U);
        g_captured_peer_dirty = 0U;
        local_irq_enable();
        if (bt_bond_store_set_last_edr_ex(g_edr_st.active_profile, peer)) {
            bt_sdk_bond_mark_dirty(now_ms);
        }
    }

#if !CF_XBOX_BT_BLE
    if (g_edr_st.active_profile == 1U) {
        if (!g_edr_st.connected || g_edr_st.hid_cid == 0U || st == NULL) {
            return;
        }
        /* 1. Report 2: Xbox Guide (Home) edge-triggered immediate TX */
        uint8_t guide_now = ((st->buttons & GP_BTN_HOME) != 0U) ? 1U : 0U;
        if (guide_now != g_xb_prev_guide) {
            uint8_t rpt2[BT_EDR_XBOX_RPT2_PKT_LEN];
            bt_edr_xbox_build_rpt2_guide(st, rpt2);
            if (edr_send_raw(rpt2, BT_EDR_XBOX_RPT2_PKT_LEN) == 0) {
                g_xb_prev_guide = guide_now;
            }
        }

        /* 2. Report 1: 17B Gamepad Input on change (>=8ms = 125Hz) or 200ms keepalive */
        uint8_t rpt1[BT_EDR_XBOX_RPT1_PKT_LEN];
        bt_edr_xbox_build_rpt1(st, rpt1);
        int changed = (!g_xb_rpt1_valid || memcmp(rpt1, g_xb_last_rpt1, sizeof(rpt1)) != 0) ? 1 : 0;
        uint32_t dt = now_ms - g_last_tx_ms;
        if ((changed && dt >= 8U) || dt >= 200U) {
            if (edr_send_raw(rpt1, BT_EDR_XBOX_RPT1_PKT_LEN) == 0) {
                memcpy(g_xb_last_rpt1, rpt1, sizeof(rpt1));
                g_xb_rpt1_valid = 1U;
                g_last_tx_ms    = now_ms;
            }
        }

        /* 3. Report 4: Battery level after initial settle and on change */
        if ((uint32_t)(now_ms - g_xb_conn_ms) >= 400U) {
            uint8_t rpt4[BT_EDR_XBOX_RPT4_PKT_LEN];
            bt_edr_xbox_build_rpt4_battery(st->battery_pct, st->charging, rpt4);
            if (rpt4[2] != g_xb_last_bat) {
                if (edr_send_raw(rpt4, BT_EDR_XBOX_RPT4_PKT_LEN) == 0) {
                    g_xb_last_bat = rpt4[2];
                }
            }
        }
        return;
    }
#endif

    switch1_proto_poll_nfc_shutdown(&g_sw_edr);

    uint8_t hci_req = 0U;
    if (switch1_proto_consume_hci_state(&g_sw_edr, &hci_req)) {
        g_hci_state_pending = hci_req;
        g_hci_state_due_ms  = now_ms + 80U;
    }
    if (g_hci_state_pending != 0xFFU && (int32_t)(now_ms - g_hci_state_due_ms) >= 0) {
        uint8_t req = g_hci_state_pending;
        g_hci_state_pending = 0xFFU;
        hw_nfc_power_down();
        if (req == 0x00U) {
            g_sw_hid_session_ready = 0U;
            bt_core_edr_disconnect();
            bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
            g_sleep_req_pending = 1U;
        } else if (req == 0x01U || req == 0x04U) {
            bt_core_edr_disconnect();
            bt_core_set_edr_mode(BT_EDR_MODE_CONNECTABLE);
        } else if (req == 0x02U) {
            bt_core_edr_disconnect();
            bt_core_set_edr_mode(BT_EDR_MODE_PAIRING);
        }
    }

    if (!g_edr_st.connected || g_edr_st.hid_cid == 0U || st == NULL
        || g_hci_state_pending != 0xFFU) {
        return;
    }

    /* Latch rising button/D-Pad press edges at 1000 Hz so sub-frame quick taps are
     * guaranteed to be delivered even across transient RF retries, while releases
     * remain pending (`eff_btns != g_last_tx_buttons`) until transmitted! */
    uint8_t cur_udlr = hw_input_dpad_to_udlr(st->dpad);
    if (!g_tx_btn_valid) {
        g_last_obs_buttons = st->buttons;
        g_last_obs_dpad    = cur_udlr;
    } else {
        g_pending_press_btns |= (st->buttons & ~g_last_obs_buttons);
        g_pending_press_udlr |= (uint8_t)(cur_udlr & (uint8_t)(~g_last_obs_dpad));
        g_last_obs_buttons    = st->buttons;
        g_last_obs_dpad       = cur_udlr;
    }

    uint32_t eff_btns = st->buttons | g_pending_press_btns;
    uint8_t  eff_udlr = (uint8_t)(cur_udlr | g_pending_press_udlr);
    uint8_t  eff_dpad = hw_input_udlr_to_dpad(eff_udlr);
    int      btn_edge = (!g_tx_btn_valid || eff_btns != g_last_tx_buttons
                         || eff_dpad != g_last_tx_dpad) ? 1 : 0;

    if (g_rep_tail != g_rep_head) {
        uint8_t idx = g_rep_tail;
        if (edr_send_raw(g_rep_q[idx], 50U) == 0) {
            g_rep_tail = (uint8_t)((idx + 1U) & (EDR_REP_Q_SIZE - 1U));
        }
        return;
    }

    uint32_t dt_tx = now_ms - g_last_tx_ms;
    if (g_sw_edr.report_mode == 0x3FU) {
        int input_changed = bt_edr_switch1_3f_input_changed(
            g_tx_btn_valid, eff_btns, g_last_tx_buttons, eff_dpad, g_last_tx_dpad,
            st->lx, g_last_tx_lx, st->ly, g_last_tx_ly, st->rx, g_last_tx_rx, st->ry, g_last_tx_ry);
        if (!bt_edr_switch1_should_send_3f(input_changed, dt_tx)) {
            return;
        }
    } else if (g_sw_edr.report_mode == 0x31U) {
        if (dt_tx < (btn_edge ? 8U : 16U)) {
            return;
        }
    } else if (btn_edge) {
        /* Immediate button/trigger press or release edge: send on very next 5ms Sniff anchor,
         * waiting <1ms if 200Hz IMU is active so pkt[1] (imu_seq) never repeats (delta >= 1). */
        if (dt_tx < 5U) {
            return;
        }
        if (g_tx_imu_seq_valid && g_edr_st.imu_enabled
            && st->imu_seq == g_last_tx_imu_seq && dt_tx < 8U) {
            return;
        }
    } else if (g_tx_imu_seq_valid) {
        /* Steady state: lockstep 0x30 reports to every 3rd 200 Hz (5.000 ms) IMU sample
         * (= 15.000 ms, 66.67 Hz) so imu_ring[0..2] carries 3 contiguous fresh samples. */
        if ((uint8_t)(st->imu_seq - g_last_tx_imu_seq) < 3U && dt_tx < 20U) {
            return;
        }
    } else if (dt_tx < 15U) {
        return;
    }

    /* Zero-bufferbloat TX discipline: never queue a gameplay report
     * into `aclu_list` while a previous packet is still un-ACKed in baseband `tx_buf[0..1]`
     * (with a 30ms safety valve if `aclu_queued < 2`), and always nudge `btstack` if
     * `g_edr_tx_q` still holds a pending packet so it can never sleep with work queued! */
    if (g_edr_tx_q_head != g_edr_tx_q_tail) {
        stack_run_loop_resume();
        return;
    }
    if (lmp_private_get_tx_remain_buffer() < 1024U) {
        return;
    }
    uint32_t aclu_queued   = 0U;
    uint32_t aclu_inflight = edr_link_aclu_inflight(g_edr_st.hid_cid, &aclu_queued);
    if (aclu_queued >= 2U) {
        return;
    }
    if (aclu_inflight > 0U && dt_tx < 30U) {
        return;
    }

    gp_state_t tx_gp = *st;
    tx_gp.buttons    = eff_btns;
    tx_gp.dpad       = eff_dpad;
    if (eff_btns & GP_BTN_ZL) tx_gp.lt = 1023U;
    if (eff_btns & GP_BTN_ZR) tx_gp.rt = 1023U;

    int sent_rc = -1;
    if (g_sw_edr.report_mode == 0x31U) {
        static uint8_t pkt31[1U + SWITCH1_REPORT31_LEN];
        pkt31[0] = 0xA1U;
        switch1_proto_build_report31(&g_sw_edr, &tx_gp, &pkt31[1], now_ms);
        sent_rc = edr_send_raw(pkt31, (uint16_t)(1U + SWITCH1_REPORT31_LEN));
    } else if (g_sw_edr.report_mode == 0x3FU) {
        /* Switch waits for initial 0x3F report on HID Interrupt before sending subcmd 0x02 */
        uint8_t pkt[13];
        pkt[0] = 0xA1U;
        switch1_proto_build_report3f(&tx_gp, &pkt[1]);
        sent_rc = edr_send_raw(pkt, 13U);
    } else {
        uint8_t pkt[50];
        pkt[0] = 0xA1U;
        switch1_proto_build_report30(&g_sw_edr, &tx_gp, &pkt[1], 49U);
        sent_rc = edr_send_raw(pkt, 50U);
    }

    if (sent_rc == 0) {
        g_last_tx_ms         = now_ms;
        g_last_tx_imu_seq    = st->imu_seq;
        g_tx_imu_seq_valid   = 1U;
        g_last_tx_buttons    = eff_btns;
        g_last_tx_dpad       = eff_dpad;
        g_last_tx_lx         = tx_gp.lx;
        g_last_tx_ly         = tx_gp.ly;
        g_last_tx_rx         = tx_gp.rx;
        g_last_tx_ry         = tx_gp.ry;
        g_tx_btn_valid       = 1U;
        g_pending_press_btns = 0U;
        g_pending_press_udlr = 0U;
    }
}

int bt_edr_switch1_request_reconnect(const uint8_t *peer_mac_opt)
{
    if (g_edr_st.connected) {
        return 0;
    }
    bd_addr_t mac;
    if (peer_mac_opt != NULL) {
        memcpy(mac, peer_mac_opt, 6U);
    } else if (!bt_bond_store_get_last_edr_ex(g_edr_st.active_profile, mac)) {
        return -1;
    }

    local_irq_disable();
    memcpy(g_reconn_mac, mac, 6U);
    g_reconn_pending = 1U;
    local_irq_enable();

    g_edr_st.reconn_try_cnt++;
    stack_run_loop_resume();
    return 0;
}

void bt_edr_switch1_cancel_reconnect(void)
{
    local_irq_disable();
    g_reconn_pending = 0U;
    local_irq_enable();
}

int bt_edr_switch1_request_wake(const uint8_t local_mac_le[6], uint16_t timeout_ms)
{
    if (g_edr_st.connected || g_edr_st.active_profile != 0U || local_mac_le == NULL) {
        return -1;
    }
    bd_addr_t mac;
    if (!bt_bond_store_get_last_edr_ex(0U, mac)) {
        return -2;
    }
    local_irq_disable();
    memcpy(g_wake_peer_mac, mac, 6U);
    memcpy(g_wake_local_mac, local_mac_le, 6U);
    g_wake_timeout_ms  = (timeout_ms != 0U) ? timeout_ms : BT_SW_WAKE_DEFAULT_MS;
    g_wake_req_pending = 1U;
    g_reconn_pending   = 0U;
    local_irq_enable();
    stack_run_loop_resume();
    return 0;
}

void bt_edr_switch1_cancel_wake(void)
{
    local_irq_disable();
    g_wake_req_pending = 0U;
    local_irq_enable();
}

void bt_edr_switch1_run_in_btstack(void)
{
    bt_edr_switch_wake_poll();

    if (g_wake_req_pending) {
        uint8_t  peer[6];
        uint8_t  local[6];
        uint16_t tmo = BT_SW_WAKE_DEFAULT_MS;
        local_irq_disable();
        if (g_wake_req_pending) {
            memcpy(peer, g_wake_peer_mac, 6U);
            memcpy(local, g_wake_local_mac, 6U);
            tmo = g_wake_timeout_ms;
            g_wake_req_pending = 0U;
            local_irq_enable();
            if (!g_edr_st.connected && g_edr_st.active_profile == 0U) {
                (void)bt_edr_switch_wake_start(peer, local, tmo);
            }
        } else {
            local_irq_enable();
        }
    }
    static uint8_t local_tx_buf[EDR_MAX_PKT_LEN];
    while (g_edr_tx_q_tail != g_edr_tx_q_head) {
        local_irq_disable();
        if (g_edr_tx_q_tail == g_edr_tx_q_head) {
            local_irq_enable();
            break;
        }
        uint8_t  tail = g_edr_tx_q_tail;
        uint16_t cid  = g_edr_tx_q_cid[tail];
        uint16_t len  = g_edr_tx_q_len[tail];
        uint32_t need = (len > 64U) ? 512U : 256U;
        if (lmp_private_get_tx_remain_buffer() < need) {
            local_irq_enable();
            break;
        }
        memcpy(local_tx_buf, g_edr_tx_slots[tail], len);
        g_edr_tx_q_tail = (uint8_t)((tail + 1U) & (EDR_TX_SLOTS - 1U));
        local_irq_enable();

        if (cid != 0U && len != 0U) {
            edr_clear_l2cap_fcs_gate();
            uint8_t  s_st = 0U;
            uint16_t t_sn = 0U, rcid = 0U;
            int lrc = edr_l2cap_send_direct(cid, local_tx_buf, len, &s_st, &t_sn, &rcid);
            uint16_t rem = (uint16_t)lmp_private_get_tx_remain_buffer();
            if (lrc == 0) {
                g_edr_st.tx_ok_cnt++;
            } else {
                g_edr_st.tx_drop_cnt++;
            }
            if (len >= 2U && local_tx_buf[1] == 0x21U) {
                bt_edr_trace_push(5U, (uint8_t)((s_st << 4) | (lrc & 0x0F)), t_sn, local_tx_buf, 20U);
            } else if (!g_first_rpt_logged) {
                g_first_rpt_logged = 1U;
                uint8_t meta[8] = {
                    (uint8_t)(cid & 0xFFU), (uint8_t)(rcid & 0xFFU),
                    s_st, (uint8_t)(t_sn & 0xFFU), (uint8_t)(t_sn >> 8),
                    local_tx_buf[0], local_tx_buf[1], local_tx_buf[2]
                };
                bt_edr_trace_push(6U, (uint8_t)lrc, rem, meta, 8U);
            }
        }
    }

    if (!g_reconn_pending) {
        return;
    }
    uint8_t mac[6];
    local_irq_disable();
    if (!g_reconn_pending) {
        local_irq_enable();
        return;
    }
    memcpy(mac, g_reconn_mac, 6U);
    g_reconn_pending = 0U;
    local_irq_enable();

    if (!g_edr_st.connected) {
        (void)__real_hid_send_cmd_ioctrl(mac, 8);
    }
}

int bt_edr_switch1_consume_rumble(uint8_t out8[8])
{
    return switch1_proto_consume_rumble(&g_sw_edr, out8);
}

int bt_edr_xbox_consume_rumble(uint8_t *l, uint8_t *r, uint8_t *lt, uint8_t *rt, uint32_t *dur_ms)
{
#if CF_XBOX_BT_BLE
    (void)l; (void)r; (void)lt; (void)rt; (void)dur_ms;
    return 0;
#else
    if (!g_xb_rmb_dirty) {
        return 0;
    }
    local_irq_disable();
    if (l != NULL)      *l      = g_xb_rmb_l;
    if (r != NULL)      *r      = g_xb_rmb_r;
    if (lt != NULL)     *lt     = g_xb_rmb_lt;
    if (rt != NULL)     *rt     = g_xb_rmb_rt;
    if (dur_ms != NULL) *dur_ms = g_xb_rmb_dur;
    g_xb_rmb_dirty = 0U;
    local_irq_enable();
    return 1;
#endif
}

int bt_edr_switch1_consume_sleep_req(void)
{
    if (!g_sleep_req_pending) {
        return 0;
    }
    g_sleep_req_pending = 0U;
    return 1;
}

void bt_edr_switch1_on_hci_disconnect(uint8_t reason, uint8_t local_initiated)
{
    uint8_t was_ready = g_sw_hid_session_ready;
    g_sw_hid_session_ready = 0U;
    if (bt_edr_switch1_should_sleep_on_disc(g_edr_st.active_profile, was_ready,
                                            local_initiated, reason, 0xFFU)) {
        g_sleep_req_pending = 1U;
    }
}

uint8_t bt_edr_switch1_is_connected(void)
{
    return g_edr_st.connected;
}

uint8_t bt_edr_switch1_get_led_mask(void)
{
    return g_edr_st.led_mask;
}

uint8_t bt_edr_switch1_get_home_led(void)
{
    return (g_edr_st.connected && g_edr_st.active_profile == 0U) ? g_sw_edr.home_led_on : 0U;
}

void bt_edr_switch1_set_colors(const uint8_t colors13[13])
{
    if (colors13 != NULL) {
        memcpy(g_saved_spi_colors, colors13, sizeof(g_saved_spi_colors));
        g_saved_spi_colors_valid = 1U;
    }
    switch1_proto_set_colors(&g_sw_edr, colors13);
}

int bt_edr_switch1_consume_colors(uint8_t out13[13])
{
    return switch1_proto_consume_colors(&g_sw_edr, out13);
}

void bt_edr_switch1_set_user_cal(const uint8_t stick22[22], const uint8_t imu26[26])
{
    if (stick22 != NULL) {
        memcpy(g_saved_spi_stick_user, stick22, sizeof(g_saved_spi_stick_user));
    } else {
        memset(g_saved_spi_stick_user, 0xFF, sizeof(g_saved_spi_stick_user));
    }
    if (imu26 != NULL) {
        memcpy(g_saved_spi_imu_user, imu26, sizeof(g_saved_spi_imu_user));
    } else {
        memset(g_saved_spi_imu_user, 0xFF, sizeof(g_saved_spi_imu_user));
    }
    g_saved_spi_user_cal_valid = 1U;
    switch1_proto_set_user_cal(&g_sw_edr, g_saved_spi_stick_user, g_saved_spi_imu_user);
}

int bt_edr_switch1_consume_user_cal(uint8_t stick22_out[22], uint8_t imu26_out[26])
{
    return switch1_proto_consume_user_cal(&g_sw_edr, stick22_out, imu26_out);
}

void bt_edr_switch1_get_stats(bt_edr_switch1_stats_t *out)
{
    if (out != NULL) {
        *out = g_edr_st;
    }
}
