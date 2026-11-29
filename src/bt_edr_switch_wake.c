/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Nintendo Switch 1 Classic Bluetooth Baseband Remote Wake-Up Engine for BR23.
 *
 * Uses only public Jieli-Tech/fw-AC63_BT_SDK btctrler.a / btstack.a primitives
 * and BR23 BT baseband hardware registers to wake a sleeping Switch 1 console
 * and establish a normal Pro Controller HID session:
 *   1. Transmit 18-byte inverted-BCH wake beacons across channels 0 and 78.
 *   2. Upon console response, align slot bit-offset and reply with our bonded
 *      6-byte Pro Controller BD_ADDR so the console returns its wake FHS (0x8F).
 *   3. Parse the console's LT_ADDR, BD_ADDR, and native CLK from the FHS,
 *      switch the frame to normal Slave ACL mode with non-inverted BCH, and
 *      hand off to create_link_connection().
 *   4. Answer the wake vendor LMP challenge, authenticate and encrypt the
 *      temporary wake ACL with the stored Link Key, transmit HID-control
 *      L2CAP connection requests to trigger host wake, then cleanly release
 *      the temporary ACL and issue a standard reconnect page.
 */
#include <stdint.h>
#include <stddef.h>
#include "bt_edr_switch1.h"
#include "bt_edr_switch_wake.h"

extern void *memcpy(void *dst, const void *src, size_t n);
extern void *memset(void *s, int c, size_t n);
extern int   memcmp(const void *s1, const void *s2, size_t n);

extern void local_irq_disable(void);
extern void local_irq_enable(void);
extern void stack_run_loop_resume(void);

/*
 * Verified btctrler.a lmp_connection ABI offsets (gated by tools/elf_audit.py
 * against the compiled ELF image of lmp_stage_auth_with_link_key_by_remote).
 */
#define BT_OFF_LCONN_STAGE     136U
#define BT_OFF_LCONN_SUBSTAGE  137U
#define BT_OFF_LCONN_LINK_KEY  154U
#define BT_OFF_LCONN_FLAGS     174U

typedef struct {
    uint8_t  sr;             /* +0  */
    uint8_t  sp;             /* +1  */
    uint8_t  lt_addr;        /* +2  */
    uint8_t  pad3;           /* +3  */
    uint8_t  bd_addr[6];     /* +4..+9 */
    uint8_t  pad10[6];       /* +10..+15 */
    uint8_t  bch[5];         /* +16..+20 */
    uint8_t  pad21[3];       /* +21..+23 */
    uint32_t clk;            /* +24 */
    uint32_t clk_offset;     /* +28 */
    uint32_t class_of_dev;   /* +32 */
} sw_fhs_info_t;

/* Public fw-AC63_BT_SDK btctrler.a / btstack.a primitives */
extern void    *bt_malloc(uint32_t size);
extern void     bt_free(void *ptr);
extern void    *bredr_bd_get_frame(void);
extern void     bredr_bd_put_frame(void *frame);
extern void     bredr_bd_frame_enable(void *frame, uint8_t mode, uint8_t radio_en);
extern void     bredr_bd_frame_disable(void *frame);
extern void     bd_frame_odd_even(void *frame, uint8_t mode);
extern void     bredr_normal_pwr_set(void *frame, uint8_t pwr);
extern void     bredr_frame_agc_set(void *frame, uint8_t auto_adj, uint8_t gain);
extern void     __get_access_addr(uint8_t out_bch[5], const uint8_t bd_addr_le[6]);
extern void     __write_reg_lt_addr(void *frame, uint8_t lt_addr);
extern void     __write_reg_bdaddr(void *frame, const uint8_t bd_addr_le[6]);
extern void     __write_reg_bch(void *frame, const uint8_t bch[5]);
extern void     __write_reg_clkoffset(void *frame, int32_t clkoffset);
extern uint32_t __read_reg_clkn(void *frame);
extern void     __write_reg_txptr(void *frame, uint8_t idx, void *buf);
extern void     __write_reg_rxptr(void *frame, uint8_t idx, void *buf);
extern void     __write_reg_lmprxptr(void *frame, uint8_t idx, void *buf);
extern void     __write_reg_format(void *frame, uint8_t fmt, uint8_t mode);
extern void     __write_reg_linkcntl(void *frame, uint8_t idx, uint16_t val);
extern void     __write_reg_txphdr(void *frame, uint8_t idx, uint16_t val);
extern void     __clean_reg_txempty(void *frame, uint8_t idx);
extern void     __clean_reg_rxfull(void *frame, uint8_t idx);
extern uint32_t READ_SLOT_CLK(void);
extern uint32_t bredr_offset2clkn(uint32_t clkn, uint32_t offset);
extern int      bredr_clkn_after(uint32_t now, uint32_t target);
extern void     link_task_idle_disable(void);
extern void     link_task_add(void *task);
extern void     link_task_del(void *task);
extern void    *create_link_connection(void *frame, const sw_fhs_info_t *fhs,
                                       int clk_offset, uint8_t is_slave,
                                       int16_t rx_bitoff);
extern void     lmp_request(void *conn, const char *fmt, ...);
extern void     lmp_response(void *conn, const char *fmt, ...);
extern uint16_t lmp_private_handler_for_remote_addr(uint8_t *addr, int link_type);
extern void    *lmp_conn_for_handle(uint16_t handle);
extern void     lmp_hci_authentication_requested(uint16_t handle);
extern void     lmp_hci_write_link_policy_settings(uint16_t handle, uint16_t policy);
extern int      lmp_hci_disconnect(uint16_t handle, uint8_t reason);
extern int      l2cap_send_signaling_packet(uint16_t handle, int cmd, int identifier, ...);
extern int      get_remote_dev_info_index(void);
extern int      get_link_key(uint8_t *bd_addr, uint8_t *link_key, int id);
extern uint32_t br23_millis(void);

extern void     __real_bredr_link_rx_irq_handler(void *frame);
extern void     __real_bredr_link_timeout_irq_handler(void);
extern void     __real_lmp_acl_c_handler(void *conn, uint8_t *rx_bulk,
                                         uint8_t *op_out, uint8_t *ext_out,
                                         uint8_t *arg4_out);

/* BR23 Bluetooth Baseband Hardware Registers */
#define BB_CON0_REG        (*(volatile uint32_t *)0x001C0000U)
#define BB_TMR_EN_REG      (*(volatile uint32_t *)0x001C000CU)
#define BB_TMR_CLR_REG     (*(volatile uint32_t *)0x001C0018U)
#define BB_TMR_LATCH_REG   (*(volatile uint32_t *)0x001C001CU)
#define BB_TMR_CLK_REG     (*(volatile uint32_t *)0x001C0020U)
#define BB_RXWIN_CFG_REG   (*(volatile uint32_t *)0x001C0028U)
#define BB_CON_D0_REG      (*(volatile uint32_t *)0x001C00D0U)
#define BB_TMR_CMP_REG     (*(volatile uint32_t *)0x001C00E4U)

#define BB_CON0_FIX_CH     (1UL << 16)
#define BB_CON0_NO_WHITE   (1UL << 19)
#define BB_CON0_PHASE_TRIG (1UL << 26)
#define BB_CON0_ABORT_SLOT (1UL << 31)
#define BB_CON_D0_DUT_EN   (1UL << 0)
#define BB_CON_D0_WAKE_EN  (1UL << 2)
#define BB_TMR_IRQ_BIT     (1UL << 9)

#define SW_WAKE_LINKCNTL_BEACON  0x4004U
#define SW_WAKE_TXPHDR_BEACON    18U
#define SW_WAKE_LINKCNTL_ADDR    0x4003U
#define SW_WAKE_TXPHDR_ADDR      99U
#define SW_WAKE_LINKCNTL_SLAVE0  0x4010U
#define SW_WAKE_LINKCNTL_SLAVE1  0x4000U
#define SW_WAKE_TXPHDR_SLAVE     2U
#define SW_WAKE_ACK_HDR_HI       0x8FU

#define SW_SEC_IDLE          0U
#define SW_SEC_HDL_RESOLVE   1U
#define SW_SEC_WAIT_ENC      2U
#define SW_SEC_ENC_DELAY     3U
#define SW_SEC_WAIT_DISC     4U
#define SW_SEC_PAGE_DELAY    5U

#define SW_WAKE_L2CAP_TRIES        2U
#define SW_WAKE_L2CAP_FIRST_MS     40U
#define SW_WAKE_L2CAP_STEP_MS      560U
#define SW_WAKE_DISC_HOLD_MS       900U
#define SW_WAKE_PAGE_DELAY_MS      80U

typedef struct {
    int (*resume)(void *task);
    int (*suspend)(void *task);
} sw_link_task_ops_t;

typedef struct {
    uint8_t  active;     /* +0  */
    uint8_t  flags;      /* +1  */
    uint8_t  run_cnt;    /* +2  */
    uint8_t  run_max;    /* +3  */
    uint8_t  mode;       /* +4  */
    uint8_t  prio;       /* +5  */
    uint16_t window;     /* +6  */
    uint16_t interval;   /* +8  */
    uint8_t  rsv[6];     /* +10..+15 */
    void    *next;       /* +16 */
    void    *prev;       /* +20 */
    const sw_link_task_ops_t *ops; /* +24 */
} sw_link_task_t;

_Static_assert(sizeof(sw_link_task_t) == 28U, "sw_link_task_t ABI size");

typedef struct {
    uint8_t        rx_buf[32];    /* Exchange-memory RX target */
    uint8_t        tx_buf[24];    /* Exchange-memory TX payload (18B) */
    uint8_t        fhs_buf[18];   /* Snapshot of verified 0x8F FHS payload */
    uint8_t        remote_mac[6]; /* Target console BD_ADDR (LE) */
    uint8_t        local_mac[6];  /* Bonded local Pro Controller BD_ADDR (LE) */
    uint8_t        wake_bch[5];   /* Inverted-prefix BCH access code */
    volatile uint8_t state;       /* 0=idle, 1=armed, 2=running, 3=suspended, 4=finishing */
    volatile uint8_t step;        /* 0=TX burst, 2=gap/hop, 4=addr-reply, 5=fhs-handoff */
    volatile uint8_t rx_stage;    /* 0=wait beacon reply, 1=wait 0x8F FHS */
    volatile uint8_t ch_idx;      /* 0..2 cycling through k_wake_ch[] */
    volatile uint8_t acked;       /* 1 if console FHS handed off to create_link_connection */
    volatile uint8_t finish_req;  /* 1 when ISR requests task-context teardown */
    volatile uint8_t task_unlinked; /* 1 when link_task_del() already ran before handoff */
    uint8_t        agc_idx;       /* Cycles RX AGC gain across resumes */
    uint16_t       fhs_bo;        /* Snapshot of RX bit-offset at 0x8F FHS arrival */
    uint32_t       fhs_clkn;      /* Snapshot of RX CLKN at 0x8F FHS arrival */
    uint32_t       deadline_clkn;
    void          *frame;
    sw_link_task_t task;
} sw_wake_ctx_t;

/* Channel 0 (2402 MHz, unwhitened) yields 100% 32 ms Slave ACL handoff on
 * Switch 1 consoles; staying on channel 0 avoids 5.2 s handoff timeouts seen
 * on channel 78 while preserving the 3-slot AGC rotation cadence. */
static const uint8_t k_wake_ch[3]  = { 0U, 0U, 0U };
static const uint8_t k_wake_agc[6] = { 8U, 8U, 21U, 21U, 27U, 27U };

static sw_wake_ctx_t *volatile g_wake_ctx;
static volatile uint8_t        g_wake_mac_sum8;
static volatile uint8_t        g_wake_done_flag;
static volatile uint8_t        g_wake_done_acked;
static bt_edr_switch_wake_stats_t g_wake_stats;
static uint8_t                 g_wake_acl_peer[6];
static volatile uint8_t        g_wake_acl_pending;
static volatile uint8_t        g_wake_security_stage;
static uint32_t                g_wake_enc_due_ms;
static uint8_t                 g_wake_l2cap_tries;

static inline void bb_timer_arm(uint32_t slots)
{
    BB_TMR_CLR_REG |= BB_TMR_IRQ_BIT;
    BB_TMR_LATCH_REG = 1U;
    while (BB_TMR_LATCH_REG != 0U) {
        /* Wait for baseband clock snapshot latch */
    }
    uint32_t now = BB_TMR_CLK_REG;
    BB_TMR_CMP_REG = now + slots;
    BB_TMR_EN_REG |= BB_TMR_IRQ_BIT;
}

static inline void bb_timer_clear(void)
{
    BB_TMR_EN_REG  &= ~BB_TMR_IRQ_BIT;
    BB_TMR_CLR_REG |=  BB_TMR_IRQ_BIT;
}

static inline void bb_wake_hw_restore(void)
{
    BB_CON_D0_REG &= ~BB_CON_D0_WAKE_EN;
    BB_CON0_REG   &= ~(BB_CON0_NO_WHITE | BB_CON0_FIX_CH);
}

static void sw_wake_prepare_beacon_tx(sw_wake_ctx_t *ctx)
{
    memset(ctx->tx_buf, 0, 18U);
    ctx->tx_buf[0] = ctx->wake_bch[0];
    ctx->tx_buf[1] = ctx->wake_bch[1];
    ctx->tx_buf[2] = ctx->wake_bch[2];
    ctx->tx_buf[3] = ctx->wake_bch[3];
    __write_reg_linkcntl(ctx->frame, 0U, SW_WAKE_LINKCNTL_BEACON);
    __write_reg_linkcntl(ctx->frame, 1U, SW_WAKE_LINKCNTL_BEACON);
    __write_reg_txphdr(ctx->frame, 0U, SW_WAKE_TXPHDR_BEACON);
    __write_reg_txphdr(ctx->frame, 1U, SW_WAKE_TXPHDR_BEACON);
}

static void sw_wake_stop_hw_in_irq(sw_wake_ctx_t *ctx)
{
    if (ctx->frame != NULL) {
        bredr_bd_frame_disable(ctx->frame);
    }
    bb_wake_hw_restore();
    BB_CON0_REG |= BB_CON0_ABORT_SLOT;
    bb_timer_clear();
    ctx->state      = 4U;
    ctx->finish_req = 1U;
}

static void sw_wake_acl_reset(void)
{
    g_wake_acl_pending = 0U;
    g_wake_enc_due_ms  = 0U;
    g_wake_l2cap_tries = 0U;
    g_wake_security_stage = SW_SEC_IDLE;
    g_wake_stats.security_handle = 0U;
    g_wake_stats.security_stage = SW_SEC_IDLE;
}

/* Complete Step 5: promote verified wake FHS into a live Slave ACL link.
 * Returns 1 if handed off (ownership of ctx->frame moved to SDK), 0 on mismatch. */
static int sw_wake_handoff_slave_acl(sw_wake_ctx_t *ctx)
{
    uint8_t *f       = (uint8_t *)ctx->frame;
    uint8_t  lt_addr = (uint8_t)(ctx->fhs_buf[0] & 0x07U);
    uint8_t  peer_mac[6];
    memcpy(peer_mac, &ctx->fhs_buf[1], 6U);

    if (lt_addr == 0U || memcmp(peer_mac, ctx->remote_mac, 6U) != 0) {
        g_wake_stats.rx_mismatch_cnt++;
        return 0;
    }

    uint8_t tx_idx = (uint8_t)(f[15] & 1U);
    bredr_bd_frame_disable(f);
    bb_timer_clear();

    uint32_t sw_clk = (((uint32_t)(ctx->fhs_buf[16] & 0x1FU) << 24)
                     | ((uint32_t)ctx->fhs_buf[15] << 16)
                     | ((uint32_t)ctx->fhs_buf[14] << 8)
                     |  (uint32_t)ctx->fhs_buf[13]) >> 2;
    uint32_t cur_clkn = ctx->fhs_clkn;
    int32_t  clk_off  = (int32_t)(sw_clk - cur_clkn);

    *(volatile uint16_t *)(f + 16U) = (uint16_t)BB_RXWIN_CFG_REG;
    uint16_t raw_bo = ctx->fhs_bo;
    uint16_t bo_lo  = (uint16_t)(raw_bo & 0x03F8U);
    uint16_t adj    = (bo_lo >= 88U) ? 936U : 537U;
    uint16_t new_bo = (uint16_t)((raw_bo + adj) & 0x03FFU);
    *(volatile uint16_t *)(f + 56U) = new_bo;
    if (bo_lo <= 87U) {
        clk_off += 1;
    }

    uint8_t norm_bch[5];
    __get_access_addr(norm_bch, peer_mac);
    __write_reg_lt_addr(f, lt_addr);
    __write_reg_clkoffset(f, clk_off);
    __write_reg_bdaddr(f, peer_mac);
    __write_reg_bch(f, norm_bch);
    __write_reg_format(f, 0U, 3U);
    __write_reg_linkcntl(f, tx_idx, SW_WAKE_LINKCNTL_SLAVE0);
    __write_reg_linkcntl(f, (uint8_t)(tx_idx ^ 1U), SW_WAKE_LINKCNTL_SLAVE1);
    __write_reg_txphdr(f, tx_idx, SW_WAKE_TXPHDR_SLAVE);
    __write_reg_txphdr(f, (uint8_t)(tx_idx ^ 1U), SW_WAKE_TXPHDR_SLAVE);

    f[14] = 0U;
    uint16_t v88 = *(volatile uint16_t *)(f + 88U);
    v88 = (uint16_t)((v88 & 0xF0DFU) | 0x0003U);
    *(volatile uint16_t *)(f + 88U) = v88;
    f[90] |= 1U;
    f[91] |= 1U;

    /* Release frame ownership and unlink wake link_task BEFORE create_link_connection()
     * so the new Slave ACL connection owns the baseband scheduler with zero contention. */
    ctx->frame         = NULL;
    ctx->acked         = 1U;
    ctx->state         = 4U;
    ctx->finish_req    = 1U;
    ctx->task_unlinked = 1U;

    bb_wake_hw_restore();
    BB_CON0_REG |= BB_CON0_ABORT_SLOT;
    link_task_del(&ctx->task);

    sw_fhs_info_t fhs;
    memset(&fhs, 0, sizeof(fhs));
    fhs.lt_addr = lt_addr;
    memcpy(fhs.bd_addr, peer_mac, 6U);
    memcpy(fhs.bch, norm_bch, 5U);
    fhs.clk        = sw_clk;
    fhs.clk_offset = (uint32_t)clk_off;

    int16_t bo_arg = (int16_t)(*(volatile uint16_t *)(f + 56U));
    memcpy(g_wake_acl_peer, peer_mac, 6U);
    g_wake_acl_pending = 1U;
    g_wake_security_stage = SW_SEC_IDLE;
    g_wake_stats.security_handle = 0U;
    g_wake_stats.security_stage = SW_SEC_IDLE;
    (void)create_link_connection(f, &fhs, clk_off, 1U, bo_arg);
    bd_frame_odd_even(f, (uint8_t)(clk_off & 1));
    g_wake_stats.handoff_cnt++;
    return 1;
}

static int sw_wake_resume(void *task)
{
    (void)task;
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx == NULL || ctx->frame == NULL || ctx->finish_req) {
        return 0;
    }
    if (bredr_clkn_after(READ_SLOT_CLK(), ctx->deadline_clkn)) {
        sw_wake_stop_hw_in_irq(ctx);
        stack_run_loop_resume();
        return 0;
    }

    uint8_t *frame = (uint8_t *)ctx->frame;
    g_wake_stats.resume_cnt++;
    ctx->rx_stage = 0U;
    ctx->step     = 0U;

    __write_reg_clkoffset(frame, 0);
    __write_reg_bdaddr(frame, ctx->remote_mac);
    __write_reg_bch(frame, ctx->wake_bch);

    frame[12] = 0U;
    *(volatile uint16_t *)(frame + 16U) = 0x8010U;
    *(volatile uint16_t *)(frame + 56U) = 0x4000U;

    __write_reg_txptr(frame, 0U, ctx->tx_buf);
    __write_reg_txptr(frame, 1U, ctx->tx_buf);
    __write_reg_format(frame, 0U, 2U);
    sw_wake_prepare_beacon_tx(ctx);
    __clean_reg_txempty(frame, 0U);
    __clean_reg_txempty(frame, 1U);
    __clean_reg_rxfull(frame, 0U);
    __clean_reg_rxfull(frame, 1U);

    BB_CON_D0_REG = (BB_CON_D0_REG & ~BB_CON_D0_DUT_EN) | BB_CON_D0_WAKE_EN;
    BB_CON0_REG  |= (BB_CON0_NO_WHITE | BB_CON0_FIX_CH);

    uint8_t rf_idx = bt_sw_wake_chan_to_rf(k_wake_ch[ctx->ch_idx]);
    frame[21] = rf_idx;
    frame[23] = rf_idx;
    ctx->agc_idx = (ctx->agc_idx < 5U) ? (uint8_t)(ctx->agc_idx + 1U) : 0U;
    bredr_frame_agc_set(frame, 0U, k_wake_agc[ctx->agc_idx]);

    bredr_bd_frame_enable(frame, 2U, 1U);
    ctx->state = 2U;
    bb_timer_arm(64U);
    return 0;
}

static int sw_wake_suspend(void *task)
{
    (void)task;
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx == NULL || ctx->frame == NULL) {
        return 0;
    }
    ctx->state = 3U;
    bredr_bd_frame_disable(ctx->frame);
    bb_wake_hw_restore();
    BB_CON0_REG |= BB_CON0_ABORT_SLOT;
    bb_timer_clear();
    return 0;
}

static const sw_link_task_ops_t g_wake_task_ops = {
    .resume  = sw_wake_resume,
    .suspend = sw_wake_suspend,
};

void __wrap_bredr_link_rx_irq_handler(void *frame)
{
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx == NULL || ctx->frame != frame || ctx->finish_req) {
        __real_bredr_link_rx_irq_handler(frame);
        return;
    }

    uint8_t *f = (uint8_t *)frame;
    uint8_t  rx_idx = (uint8_t)((~f[14]) & 1U);
    uint16_t rxhdr  = *(volatile uint16_t *)(f + 40U + (uint32_t)(rx_idx << 1));
    g_wake_stats.last_rxhdr = rxhdr;

    /* Once a valid 0x8F wake FHS has armed the 8-slot handoff timer, ignore
     * extra RX bursts so rx_buf and bit-offset alignment remain intact. */
    if (ctx->step == 5U) {
        __clean_reg_rxfull(frame, 0U);
        __clean_reg_rxfull(frame, 1U);
        return;
    }

    if (bredr_clkn_after(READ_SLOT_CLK(), ctx->deadline_clkn)) {
        sw_wake_stop_hw_in_irq(ctx);
        __clean_reg_rxfull(frame, 0U);
        __clean_reg_rxfull(frame, 1U);
        stack_run_loop_resume();
        return;
    }

    if (ctx->rx_stage == 0U && ctx->step != 4U) {
        g_wake_stats.rx1_cnt++;
        ctx->rx_stage = 1U;

        (void)*(volatile uint16_t *)(f + 50U);
        (void)*(volatile uint16_t *)(f + 48U);
        uint16_t raw_bo     = *(volatile uint16_t *)(f + 58U);
        uint16_t rx_clkn_lo = *(volatile uint16_t *)(f + 52U);
        uint16_t adj_bo     = 0U;
        uint8_t  mode       = 0U;
        bt_sw_wake_rx1_align(raw_bo, rx_clkn_lo, &adj_bo, &mode);
        *(volatile uint16_t *)(f + 56U) = adj_bo;
        bredr_bd_frame_enable(frame, mode, 1U);

        if (k_wake_ch[ctx->ch_idx] == 78U) {
            __write_reg_clkoffset(frame, (int32_t)(0x0BU - READ_SLOT_CLK()));
        } else {
            __write_reg_clkoffset(frame, 0);
        }

        ctx->step = 4U;
        bb_timer_arm(2U);
        __write_reg_linkcntl(frame, 0U, SW_WAKE_LINKCNTL_ADDR);
        __write_reg_linkcntl(frame, 1U, SW_WAKE_LINKCNTL_ADDR);
        __write_reg_txphdr(frame, 0U, SW_WAKE_TXPHDR_ADDR);
        __write_reg_txphdr(frame, 1U, SW_WAKE_TXPHDR_ADDR);
        memset(ctx->tx_buf, 0, 18U);
        memcpy(ctx->tx_buf, ctx->local_mac, 6U);
        bb_timer_arm(16U);
    } else if (ctx->rx_stage == 1U) {
        if ((rxhdr >> 8) == SW_WAKE_ACK_HDR_HI) {
            g_wake_stats.rx_ack_cnt++;
            /* Snapshot FHS payload, RX CLKN, and RX bit-offset immediately before
             * any subsequent RX burst during the 8-slot delay can overwrite them. */
            ctx->fhs_clkn = __read_reg_clkn(f);
            ctx->fhs_bo   = *(volatile uint16_t *)(f + 58U);
            memcpy(ctx->fhs_buf, ctx->rx_buf, 18U);
            bt_edr_trace_push(7U, ctx->ch_idx, rxhdr, ctx->fhs_buf, 18U);
            ctx->step = 5U;
            bb_timer_arm(8U);
        }
        ctx->rx_stage = 0U;
    }

    __clean_reg_rxfull(frame, 0U);
    __clean_reg_rxfull(frame, 1U);
}

void __wrap_bredr_link_timeout_irq_handler(void)
{
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx == NULL || ctx->state != 2U || ctx->frame == NULL) {
        __real_bredr_link_timeout_irq_handler();
        return;
    }

    uint8_t *f = (uint8_t *)ctx->frame;
    g_wake_stats.tmo_irq_cnt++;

    if (ctx->step == 5U) {
        if (sw_wake_handoff_slave_acl(ctx)) {
            stack_run_loop_resume();
            return;
        }
        /* Spurious 0x8F from unrelated radio traffic -> keep pulsing until real Switch replies */
        ctx->step     = 2U;
        ctx->rx_stage = 0U;
        bb_timer_arm(16U);
    } else if (ctx->step == 0U) {
        ctx->step = 2U;
        *(volatile uint16_t *)(f + 56U) = 0x4000U;
        bredr_bd_frame_enable(f, 2U, 1U);
        if (k_wake_ch[ctx->ch_idx] == 78U) {
            BB_CON0_REG &= ~BB_CON0_NO_WHITE;
            __write_reg_clkoffset(f, (int32_t)(0x0DU - READ_SLOT_CLK()));
        } else {
            BB_CON0_REG |= BB_CON0_NO_WHITE;
            __write_reg_clkoffset(f, 0);
        }
        BB_CON_D0_REG &= ~BB_CON_D0_WAKE_EN;
        BB_CON0_REG   |= (BB_CON0_PHASE_TRIG | BB_CON0_ABORT_SLOT);
        bb_timer_arm(16U);
    } else if (ctx->step == 2U) {
        ctx->step     = 0U;
        ctx->rx_stage = 0U;
        bredr_bd_frame_enable(f, 0U, 1U);
        BB_CON0_REG   |= BB_CON0_NO_WHITE;
        BB_CON_D0_REG |= BB_CON_D0_WAKE_EN;
        sw_wake_prepare_beacon_tx(ctx);

        ctx->ch_idx = (ctx->ch_idx < 2U) ? (uint8_t)(ctx->ch_idx + 1U) : 0U;
        uint8_t rf_idx = bt_sw_wake_chan_to_rf(k_wake_ch[ctx->ch_idx]);
        f[21] = rf_idx;
        f[23] = rf_idx;
        BB_CON0_REG |= BB_CON0_ABORT_SLOT;
        bb_timer_arm(64U);
    } else if (ctx->step == 4U) {
        if (k_wake_ch[ctx->ch_idx] == 78U) {
            __write_reg_clkoffset(f, (int32_t)(0x0AU - READ_SLOT_CLK()));
        } else {
            __write_reg_clkoffset(f, 0);
        }
        ctx->step = 2U;
        bb_timer_arm(16U);
    }

    if (bredr_clkn_after(READ_SLOT_CLK(), ctx->deadline_clkn)) {
        sw_wake_stop_hw_in_irq(ctx);
        stack_run_loop_resume();
    }
}

void __wrap_lmp_acl_c_handler(void *conn, uint8_t *rx_bulk,
                              uint8_t *op_out, uint8_t *ext_out,
                              uint8_t *arg4_out)
{
    if (rx_bulk != NULL && (rx_bulk[28] & 0xFEU) == 0x00U
        && (ext_out == NULL || *ext_out == 0U)) {
        if (op_out != NULL) {
            *op_out = 0U;
        }
        if (conn != NULL) {
            ((uint8_t *)conn)[1] = (uint8_t)(rx_bulk[28] & 1U);
        }
        if (rx_bulk[29] == 0x04U && rx_bulk[30] == 0x00U
            && rx_bulk[31] == g_wake_mac_sum8) {
            bt_edr_trace_push(7U, 0xA1U, 0x0104U, &rx_bulk[28], 4U);
            lmp_request(conn, "1111", 0x01U, 0x04U, 0x00U, 0x00U);
        } else if (rx_bulk[29] == 0x00U && rx_bulk[30] == 0x32U
                   && rx_bulk[31] == 0x15U) {
            bt_edr_trace_push(7U, 0xA2U, 0x321DU, &rx_bulk[28], 4U);
            lmp_response(conn, "1111111111",
                         0x00U, 0x01U, 0x32U, 0x1DU,
                         0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U);
        }
        return;
    }
    __real_lmp_acl_c_handler(conn, rx_bulk, op_out, ext_out, arg4_out);
}

void bt_edr_switch_wake_on_hci_event(uint8_t event, uint8_t status, const uint8_t args[8])
{
    if (!g_wake_acl_pending) {
        return;
    }
    if (event == 0x03U) {
        if (status != 0U) {
            sw_wake_acl_reset();
            return;
        }
        if (args != NULL && memcmp(args, g_wake_acl_peer, 6U) != 0) {
            return;
        }
        g_wake_security_stage = SW_SEC_HDL_RESOLVE;
    } else if (event == 0x05U) {
        if (g_wake_security_stage == SW_SEC_ENC_DELAY
            || g_wake_security_stage == SW_SEC_WAIT_DISC) {
            g_wake_stats.security_handle = 0U;
            g_wake_security_stage = SW_SEC_PAGE_DELAY;
            g_wake_enc_due_ms = br23_millis() + SW_WAKE_PAGE_DELAY_MS;
        } else {
            sw_wake_acl_reset();
            return;
        }
    } else {
        return;
    }
    g_wake_stats.security_stage = g_wake_security_stage;
    stack_run_loop_resume();
}

void bt_edr_switch_wake_security_run(void)
{
    if (!g_wake_acl_pending) {
        return;
    }
    if (g_wake_security_stage == SW_SEC_HDL_RESOLVE) {
        uint16_t handle = lmp_private_handler_for_remote_addr(g_wake_acl_peer, 1);
        if (handle == 0U || handle == 0xFFFFU) {
            return;
        }
        g_wake_stats.security_handle = handle;
        lmp_hci_write_link_policy_settings(handle, 0x0005U);

        uint8_t  link_key[16];
        uint8_t *lconn = (uint8_t *)lmp_conn_for_handle(handle);
        if (lconn != NULL
            && get_link_key(g_wake_acl_peer, link_key, get_remote_dev_info_index()) != 0) {
            local_irq_disable();
            memcpy(lconn + BT_OFF_LCONN_LINK_KEY, link_key, 16U);
            uint16_t flags = *(uint16_t *)(lconn + BT_OFF_LCONN_FLAGS);
            *(uint16_t *)(lconn + BT_OFF_LCONN_FLAGS) =
                (uint16_t)((flags | 0x0001U) & (uint16_t)~0x2080U);
            lconn[BT_OFF_LCONN_STAGE]    = 1U;  /* lmp_stage_auth_with_link_key_by_local */
            lconn[BT_OFF_LCONN_SUBSTAGE] = 34U; /* initiate LMP_au_rand */
            local_irq_enable();
            g_wake_security_stage = SW_SEC_WAIT_ENC;
            lmp_hci_authentication_requested(handle);
            bt_edr_trace_push(7U, 0xB1U, handle, g_wake_acl_peer, 6U);
        } else {
            g_wake_security_stage = SW_SEC_ENC_DELAY;
            g_wake_l2cap_tries = 0U;
            g_wake_enc_due_ms = br23_millis() + SW_WAKE_L2CAP_FIRST_MS;
        }
    }
    if (g_wake_security_stage == SW_SEC_WAIT_ENC) {
        const uint8_t *lconn = (const uint8_t *)lmp_conn_for_handle(g_wake_stats.security_handle);
        if (lconn == NULL) {
            sw_wake_acl_reset();
            return;
        }
        uint16_t flags = *(const uint16_t *)(lconn + BT_OFF_LCONN_FLAGS);
        if ((flags & 0x0004U) != 0U) {
            g_wake_security_stage = SW_SEC_ENC_DELAY;
            g_wake_l2cap_tries = 0U;
            g_wake_enc_due_ms = br23_millis() + SW_WAKE_L2CAP_FIRST_MS;
            bt_edr_trace_push(7U, 0xB6U, g_wake_stats.security_handle, g_wake_acl_peer, 6U);
        }
    }
    if (g_wake_security_stage == SW_SEC_ENC_DELAY) {
        if (bt_edr_switch1_is_connected()) {
            sw_wake_acl_reset();
            return;
        }
        if ((int32_t)(br23_millis() - g_wake_enc_due_ms) >= 0) {
            uint16_t h = g_wake_stats.security_handle;
            if (h == 0U || lmp_conn_for_handle(h) == NULL) {
                g_wake_stats.security_handle = 0U;
                g_wake_security_stage = SW_SEC_PAGE_DELAY;
                g_wake_enc_due_ms = br23_millis() + SW_WAKE_PAGE_DELAY_MS;
            } else if (g_wake_l2cap_tries < SW_WAKE_L2CAP_TRIES) {
                uint8_t sig = (uint8_t)(g_wake_l2cap_tries + 1U);
                /* Send L2CAP_CONNECTION_REQUEST (code 0x02, HID Control PSM 0x0011)
                 * over the encrypted wake ACL so the console asserts host wake. */
                (void)l2cap_send_signaling_packet(h, 2, (int)sig, 0x0011, 0x0040);
                g_wake_l2cap_tries++;
                g_wake_enc_due_ms = br23_millis()
                    + ((g_wake_l2cap_tries < SW_WAKE_L2CAP_TRIES)
                       ? SW_WAKE_L2CAP_STEP_MS : SW_WAKE_DISC_HOLD_MS);
            } else {
                g_wake_security_stage = SW_SEC_WAIT_DISC;
                g_wake_enc_due_ms = br23_millis() + 1200U;
                (void)lmp_hci_disconnect(h, 0x13U);
                bt_edr_trace_push(7U, 0xB9U, h, g_wake_acl_peer, 6U);
            }
        }
    }
    if (g_wake_security_stage == SW_SEC_WAIT_DISC) {
        uint16_t h = g_wake_stats.security_handle;
        if (h == 0U || lmp_conn_for_handle(h) == NULL
            || (int32_t)(br23_millis() - g_wake_enc_due_ms) >= 0) {
            g_wake_stats.security_handle = 0U;
            g_wake_security_stage = SW_SEC_PAGE_DELAY;
            g_wake_enc_due_ms = br23_millis() + SW_WAKE_PAGE_DELAY_MS;
        }
    }
    if (g_wake_security_stage == SW_SEC_PAGE_DELAY) {
        if ((int32_t)(br23_millis() - g_wake_enc_due_ms) >= 0) {
            uint8_t peer[6];
            memcpy(peer, g_wake_acl_peer, 6U);
            sw_wake_acl_reset();
            bt_edr_trace_push(7U, 0xB3U, 0U, peer, 6U);
            (void)bt_edr_switch1_request_reconnect(peer);
            return;
        }
    }
    g_wake_stats.security_stage = g_wake_security_stage;
}

void bt_edr_switch_wake_note_hid_connected(void)
{
    sw_wake_acl_reset();
}

int bt_edr_switch_wake_acl_is_pending(void)
{
    return g_wake_acl_pending ? 1 : 0;
}

static void sw_wake_teardown(uint8_t record_done)
{
    local_irq_disable();
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx == NULL) {
        bb_wake_hw_restore();
        local_irq_enable();
        return;
    }
    uint8_t acked    = ctx->acked;
    uint8_t unlinked = ctx->task_unlinked;
    void   *frame    = ctx->frame;
    g_wake_ctx = NULL;

    /* Only touch baseband HW/timer if we still own the frame (not handed off to link_conn) */
    if (frame != NULL) {
        bredr_bd_frame_disable(frame);
        bb_wake_hw_restore();
        BB_CON0_REG |= BB_CON0_ABORT_SLOT;
        bb_timer_clear();
    }
    local_irq_enable();

    if (!unlinked) {
        link_task_del(&ctx->task);
    }
    if (frame != NULL) {
        bredr_bd_put_frame(frame);
    }
    bt_free(ctx);

    g_wake_stats.active     = 0U;
    g_wake_stats.last_acked = acked;
    if (record_done) {
        if (acked) {
            g_wake_stats.done_ack_cnt++;
        } else {
            g_wake_stats.done_timeout_cnt++;
        }
        g_wake_done_acked = acked;
        g_wake_done_flag  = 1U;
    }
}

int bt_edr_switch_wake_start(const uint8_t peer_mac_le[6],
                             const uint8_t local_mac_le[6],
                             uint16_t timeout_ms)
{
    sw_wake_acl_reset();
    if (peer_mac_le == NULL || local_mac_le == NULL) {
        return -1;
    }
    if (g_wake_ctx != NULL) {
        sw_wake_teardown(0U);
    }
    if (timeout_ms == 0U) {
        timeout_ms = BT_SW_WAKE_DEFAULT_MS;
    }

    void *frame = bredr_bd_get_frame();
    if (frame == NULL) {
        return -2;
    }
    sw_wake_ctx_t *ctx = (sw_wake_ctx_t *)bt_malloc((uint32_t)sizeof(sw_wake_ctx_t));
    if (ctx == NULL) {
        bredr_bd_put_frame(frame);
        return -3;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->frame = frame;
    memcpy(ctx->remote_mac, peer_mac_le, 6U);
    memcpy(ctx->local_mac,  local_mac_le, 6U);
    g_wake_mac_sum8 = bt_sw_wake_mac_sum8(local_mac_le);

    __get_access_addr(ctx->wake_bch, ctx->remote_mac);
    bt_sw_wake_invert_bch(ctx->wake_bch);

    bredr_normal_pwr_set(frame, 4U);
    __write_reg_lmprxptr(frame, 0U, ctx->rx_buf);
    __write_reg_lmprxptr(frame, 1U, ctx->rx_buf);
    __write_reg_rxptr(frame, 0U, ctx->rx_buf);
    __write_reg_rxptr(frame, 1U, ctx->rx_buf);

    sw_wake_prepare_beacon_tx(ctx);

    uint32_t slots = ((uint32_t)timeout_ms * 1000U) / 625U;
    ctx->deadline_clkn = bredr_offset2clkn(READ_SLOT_CLK(), slots);
    ctx->state         = 1U;
    ctx->task.active   = 1U;
    ctx->task.run_max  = 1U;
    ctx->task.mode     = 1U;
    ctx->task.window   = 512U;
    ctx->task.interval = 100U;
    ctx->task.ops      = &g_wake_task_ops;

    local_irq_disable();
    g_wake_done_flag    = 0U;
    g_wake_done_acked   = 0U;
    g_wake_ctx          = ctx;
    g_wake_stats.active = 1U;
    g_wake_stats.start_cnt++;
    local_irq_enable();

    link_task_idle_disable();
    link_task_add(&ctx->task);
    return 0;
}

void bt_edr_switch_wake_poll(void)
{
    sw_wake_ctx_t *ctx = g_wake_ctx;
    if (ctx != NULL && !ctx->finish_req && ctx->state == 2U
        && bredr_clkn_after(READ_SLOT_CLK(), ctx->deadline_clkn)) {
        local_irq_disable();
        if (g_wake_ctx == ctx && !ctx->finish_req) {
            sw_wake_stop_hw_in_irq(ctx);
        }
        local_irq_enable();
    }
    if (ctx != NULL && ctx->finish_req) {
        sw_wake_teardown(1U);
    }
    if (!g_wake_acl_pending) {
        return;
    }
    uint8_t st = g_wake_security_stage;
    if (st == SW_SEC_WAIT_ENC) {
        const uint8_t *lconn = (const uint8_t *)lmp_conn_for_handle(g_wake_stats.security_handle);
        if (lconn == NULL || ((*(const uint16_t *)(lconn + BT_OFF_LCONN_FLAGS)) & 0x0004U) != 0U) {
            stack_run_loop_resume();
        }
    } else if ((st == SW_SEC_ENC_DELAY || st == SW_SEC_WAIT_DISC || st == SW_SEC_PAGE_DELAY)
               && (int32_t)(br23_millis() - g_wake_enc_due_ms) >= 0) {
        stack_run_loop_resume();
    }
}

void bt_edr_switch_wake_stop(void)
{
    uint16_t h = g_wake_stats.security_handle;
    sw_wake_acl_reset();
    if (h != 0U && lmp_conn_for_handle(h) != NULL) {
        (void)lmp_hci_disconnect(h, 0x13U);
    }
    if (g_wake_ctx != NULL) {
        sw_wake_teardown(0U);
    } else {
        local_irq_disable();
        bb_wake_hw_restore();
        local_irq_enable();
    }
    g_wake_done_flag = 0U;
}

int bt_edr_switch_wake_is_active(void)
{
    return (g_wake_ctx != NULL) ? 1 : 0;
}

int bt_edr_switch_wake_consume_done(uint8_t *acked_out)
{
    if (!g_wake_done_flag) {
        return 0;
    }
    local_irq_disable();
    uint8_t acked = g_wake_done_acked;
    g_wake_done_flag = 0U;
    local_irq_enable();
    if (acked_out != NULL) {
        *acked_out = acked;
    }
    return 1;
}

void bt_edr_switch_wake_get_stats(bt_edr_switch_wake_stats_t *out)
{
    if (out != NULL) {
        *out = g_wake_stats;
    }
}
