/*
 * ap_fpvos.c — Standalone bare-metal Sparrow2 AP USB 3.0 SuperSpeed firmware for fpvOS
 * (DJI Goggles 3 zv902, fw 01.00.1600).
 *
 * Runs in place of the stock ap.img, next to our own L1C firmware (l1c_fpvos.c); no cp.img. Links directly at AP ITCM
 * 0x00000400 (up to 160 KiB), brings up Synopsys
 * DWC3 USB 3.0 SuperSpeed (1209:5332, EP1 OUT 0x01 / EP1 IN 0x81) via polled zero-copy
 * AXI DMA, and serves the full FPVS command protocol + unlimited continuous CMD_STREAM_DUPLEX
 * with atomic single-packet bulk-OUT framing (eliminating stock f_bulk.c length corruption
 * and the 65 s epoch restart).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>

#include "../../gen/tg_fpvos_contract.h"
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_dwc3.h"

#define FPVOS_COMB_FN static __attribute__((minsize, unused))   /* (once a burst; this memory is nearly full) */
#define FPVOS_RATE_BARE
#include "../../include/fpvos_again.h"
#include "../../include/fpvos_bend.h"
#include "../../include/fpvos_combine.h"
#include "../../include/ml_weigh.h"
#include "../../include/ml_joint.h"
#include "../../include/fpvos_l1c_lite.h"
#include "../../include/fpvos_peek.h"
#include "../../include/fpvos_reply_loop.h"
#include "../../include/fpvos_rx_gain.h"
#include "../../include/fpvos_search.h"
#include "../../include/fpvos_thermal.h"
#include "../../include/fpvos_track.h"
#include "../../include/fpvos_tx_sched.h"
#include "../../include/fpvos_wide.h"
#include "../../include/ml_heat.h"
#include "../../include/ml_offset.h"

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define AP_CYC_PER_MS       416000u /* Standalone Sparrow2 AP Cortex-M7 clock (~416 MHz) */

#define BB_TIMER_0          0x52000028u /* Live 122.88 MHz [31:20]=sf(0..1023), [19:0]=tick(0..122879) */
#define BB_TIMER_0_CYCLE    0x5200002cu

/* SHARERAM & read-only L1C ITCM/DTCM ranges */
#define SHM_MIN             0x73000000u
#define SHM_MAX             0x73400000u
#define L1C_ITCM_RO_MIN     0x71000000u
#define L1C_ITCM_RO_MAX     0x71050000u
#define L1C_DTCM_RO_MIN     0x71200000u
#define L1C_DTCM_RO_MAX     0x71290000u

/* DSP <-> AP persistent worker mailbox in upper SHARERAM */
#define MBOX_BASE           0x733f8000u
#define MBOX_HEARTBEAT      (MBOX_BASE + 0x30u)

/* PMU DSP PLL / clock control (from s2_dsp.h) */
#define PMU_BASE            ((uint32_t)TG_S2DSP_PMU_BASE)
#define PMU_UNLOCK_REG      (PMU_BASE + 0x008u)
#define PMU_UNLOCK_MAGIC    0x00736867u
#define PMU_DSP_PLL_CTRL    (PMU_BASE + 0x020u)
#define PMU_SARADC_CLK_EN   (PMU_BASE + 0x090u)
#define PMU_SARADC_RST_SET  (PMU_BASE + 0x0b4u)
#define PMU_SARADC_RST_CLR  (PMU_BASE + 0x0b8u)
#define PMU_SARADC_BIT      (1u << 1)
#define PMU_DSP_CLK_SEL     (PMU_BASE + 0x0fcu)
#define PMU_DSP_CLK_DIV     (PMU_BASE + 0x114u)

#define IPC_POOL_BASE       ((uint32_t)TG_S2DSP_IPC_POOL_BASE)
#define IPC_POOL_LIMIT      (IPC_POOL_BASE + 0x30000u)

/* RXDFE / IQ dump */
#define IQ_DUMP_REGS        0x50020000u
#define RXDFE_TICKS(i)      (0x520410b8u + 0x1000u * (i))

#define L1C_SEARCH_HOLD     0xe11ae11bu /* what the host is told: nothing pauses the receiver */

/* Quiet SHARERAM ring for RXDFE IQ_DUMP (outside 10/20 MHz stock RX pool 0x73200000..0x732effff) */
#define IQ_RING_BASE        0x732f0000u
#define IQ_RING_SUBFRAME    122880u
#define IQ_RING_LEN         (6u * IQ_RING_SUBFRAME) /* 737,280 B (0xb4000 -> 0x733a4000) */
#define IQ_CAPTURE_MAX      (6u * IQ_RING_SUBFRAME - 4096u) /* 733,184 B (~5.97 ms) */

/* Volatile TX waveform staging buffer & safety bounds */
#define RF_NVRAM_BASE       ((uint32_t)TG_S2DSP_RF_NVRAM_BASE)
#define RF_NVRAM_B4_TX_OFF  (0x354u + 4u * 46u * 4u)
#define RF_NVRAM_B4_MIN_IDX 44u
#define TX_BUF_BASE         ((uint32_t)TG_S2DSP_TX_BUF_BASE)
#define TX_MAX_SAMPLES      ((uint32_t)TG_S2DSP_TX_MAX_SAMPLES)
#define TX_BUF_MAX_BYTES    (TX_MAX_SAMPLES * 4u)
#define TXDFE_WIN_MIN       0x73100000u
#define TXDFE_WIN_END       0x731ffff8u
#define SCHED_MAX_BURST     245760u /* 2.000 ms @ 122.88 MHz */
#define L1C_TXDFE_DESC_SHM  0x733f8400u

#define FPVS_MAGIC          0x53565046u /* 'FPVS' */

#define CMD_READ_SHM        2u
#define CMD_TUNE_5G         4u
#define CMD_WRITE_SHM       8u
#define CMD_TX_INFO         11u
#define CMD_TX_STAGE        12u
#define CMD_L1C_STAT        15u
#define CMD_STREAM_FIQ      16u
#define CMD_RFC_SPLICE      17u
#define CMD_TX_STAGE_AT     18u
#define CMD_SCHED_CTL       19u
#define CMD_STREAM_DUPLEX   20u
#define CMD_DSP_CTL         21u

#define SCHED_OP_CONFIG     1u
#define SCHED_OP_START      2u
#define SCHED_OP_ANCHOR     3u
#define SCHED_OP_STOP       4u
#define SCHED_OP_STATUS     5u
#define SCHED_OP_READY      6u

#define DUPLEX_MAGIC        0x57505646u /* 'FVPW' */
#define DUPLEX_OP_WRITE     1u
#define DUPLEX_OP_READY     2u
#define DUPLEX_OP_HB        3u
#define DUPLEX_OP_ANCHOR    4u
#define DUPLEX_OP_END       5u
#define DUPLEX_OP_RXGAIN    6u
#define DUPLEX_OP_TURN      7u
#define DUPLEX_OP_BINS      8u
#define DUPLEX_OP_SAY       9u
#define DUPLEX_OP_ML        11u /* Moonlight: a0 = 1: on, | 2: with the DSP's measure jobs, | 4: and its decoding jobs (ml_burst4.bin); 0: off. a1 = row 0
                                 * after our beacon, ticks / 256 (0: as it was). a0 = 0x80: a1 = the VTX's carrier, 1/2^32 of a turn a sample at 22.4 MS/s */
#define DUPLEX_OP_WIDE      10u /* FPVOS_BURST_ORDER_SHIFT; bench: a0 = 1: 22.4 MS/s, 2: 44.8, in pieces of one ring; 0: back; | WIDE_QUAD, WIDE_PACKED */
#define DUPLEX_MAX_CHUNK    16384u
#define DUPLEX_CONTINUOUS   0xffffffffu
#define DUPLEX_RX_ARM       17408u /* 17 x 1024 B >= 16 B hdr + 16384 B payload */

#define FIQ_TLM_OFF         61504u
#define MAX_SHM_XFER        4096u

/* L1C continuous 1 kHz FIQ1 ring + 2x 64 KiB ping-pong zero-copy USB3 IN bounce slots */
#define L1C_CTRL_BASE       ((uint32_t)TG_S2DSP_L1C_CTRL_BASE)
#define L1C_RFC_CMD_BASE    ((uint32_t)TG_S2DSP_L1C_RFC_CMD_BASE)
#define RFC_ARM_MAGIC       0x31434652u /* 'RFC1' */
#define FIQ_MAGIC           0x31514946u /* 'FIQ1' */
#define FIQ_RING_BASE       ((uint32_t)TG_S2DSP_FIQ_RING_BASE)
#define FIQ_RING_SLOTS      ((uint32_t)TG_S2DSP_FIQ_RING_SLOTS)
#define FIQ_SLOT_BYTES      ((uint32_t)TG_S2DSP_FIQ_SLOT_BYTES)
#define FIQ_CHUNK_BYTES     0x8000u
#define FIQ_SEQ_TAIL_OFF    0xfffcu
#define AP_BOUNCE_BASE      0x732c0000u /* 2 x 64 KiB contiguous ping-pong slots (0x732c0000..0x732dffff) */

struct __attribute__((packed)) fpvs_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
};

struct __attribute__((packed)) fpvs_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

static struct s2_dwc3_dev g_usb;
static uint32_t g_cyc_per_ms;
static uint32_t g_ms_last_cyc, g_ms_rem_cyc, g_ms_now;
static uint8_t  g_scratch[MAX_SHM_XFER];

static uint32_t ap_now_ms(void);

/* ---- How hot the radio is ----
 * The chip's own converter reads two sensors at the amplifiers and five in the chip. The registers and the start are fpvOS's (ap_thermal_*, commit 69ee8f1 of bkleiner's tinkerglass-mod-fpvos,
 * AGPL-3.0-or-later). Other than there the L1 core is told nothing and goes on transmitting whatever is read: the host gets the temperatures in a word of every slot and warns the pilot.
 * Without this nobody knew: DJI's radio program, which reads them, is off during a session, and its last values stand still in the log. */
#define SARADC_BASE         ((uint32_t)TG_S2DSP_SARADC_BASE)
#define SARADC_PCLK_HZ      104000000u
#define SARADC_EXT          (1u << 24)  /* +0x50: the scan of the outer channels is through */
#define SARADC_TSEN         0x000f0000u /* and the chip's own sensors */
#define HEAT_MS             200u
#define HEAT_LOST           5u          /* looks without a new value: not known any more */
static struct { uint32_t ok, ms, looks, old_amp, old_chip, say; int32_t amp[2], chip; } g_heat;

static void heat_look(void) {
    const uint32_t st = REG32(SARADC_BASE + 0x50u);
    if ((st & SARADC_TSEN) == SARADC_TSEN) {
        uint16_t v[FPVOS_SARADC_TSEN_COUNT];
        for (uint32_t i = 0u; i < FPVOS_SARADC_TSEN_COUNT; i++) v[i] = (uint16_t)(S2_REG16(SARADC_BASE + 0x88u + 2u * i) & 0x3ffu);
        REG32(SARADC_BASE + 0x54u) = SARADC_TSEN;
        const int32_t d10 = fpvos_tsen_avg_d10(v);
        g_heat.chip = d10 == FPVOS_THERM_FAULT_DIE_D10 ? MLH_NONE : (d10 + (d10 < 0 ? -5 : 5)) / 10;
        g_heat.old_chip = 0u;
    } else if (++g_heat.old_chip >= HEAT_LOST) g_heat.chip = MLH_NONE;
    if (st & SARADC_EXT) {
        for (uint32_t i = 0u; i < 2u; i++) {
            const int32_t c = fpvos_ntc_raw_to_c((uint16_t)(S2_REG16(SARADC_BASE + 0x58u + 2u * (i ? FPVOS_SARADC_CH_PA1 : FPVOS_SARADC_CH_PA0)) & 0x3ffu));
            g_heat.amp[i] = c == FPVOS_THERM_FAULT_PA_C ? MLH_NONE : c;
        }
        REG32(SARADC_BASE + 0x54u) = SARADC_EXT;
        g_heat.old_amp = 0u;
    } else if (++g_heat.old_amp >= HEAT_LOST) g_heat.amp[0] = g_heat.amp[1] = MLH_NONE;
    g_heat.say = mlh_word(g_heat.amp[0], g_heat.amp[1], g_heat.chip, g_heat.looks++);
}
/* Before the USB comes up. It waits here, up to 0.1 s if the converter does not answer; the radio starts all the same then, and the host says that the heat is not known */
static void heat_begin(void) {
    const uint32_t cpm = g_cyc_per_ms ? g_cyc_per_ms : AP_CYC_PER_MS;
    g_heat.amp[0] = g_heat.amp[1] = g_heat.chip = MLH_NONE;
    REG32(PMU_UNLOCK_REG)     = PMU_UNLOCK_MAGIC;
    REG32(PMU_SARADC_RST_SET) = PMU_SARADC_BIT;
    REG32(PMU_SARADC_RST_CLR) = PMU_SARADC_BIT;
    REG32(PMU_SARADC_CLK_EN)  = PMU_SARADC_BIT;
    REG32(PMU_UNLOCK_REG)     = 0u;
    cm7_dsb();
    REG32(SARADC_BASE + 0xd0u) = 0x1000u | ((SARADC_PCLK_HZ / 3000000u) - 1u);      /* 3 MHz to calibrate, and its own reset */
    REG32(SARADC_BASE + 0xd4u) |= 0x10u;
    uint32_t t0 = cm7_cycles();
    while ((REG32(SARADC_BASE + 0xd4u) & 0x10u) != 0u) if ((uint32_t)(cm7_cycles() - t0) >= 50u * cpm) return;
    REG32(SARADC_BASE + 0xd4u) = 0u;
    REG32(SARADC_BASE + 0x9cu) = 0x008100f1u;                                       /* the channels' timing, the power of the analog part, the factory's trim */
    for (uint32_t i = 0u; i < 12u; i++) REG32(SARADC_BASE + 0x10u + i * 4u) = 0x00050001u;
    for (uint32_t i = 0u; i < FPVOS_SARADC_TSEN_COUNT; i++) REG32(SARADC_BASE + 0x70u + i * 4u) = 0x025401c6u;
    REG32(SARADC_BASE + 0x40u) = 0x00ffffaau;
    REG32(SARADC_BASE + 0x84u) = 0x02ff0000u;
    REG32(SARADC_BASE + 0xd8u) |= 0x05u;
    const uint32_t trim = S2_REG8((uint32_t)TG_S2DSP_OTP_ADC_TRIM_ADDR) & 0x0fu;
    if (trim) REG32(SARADC_BASE + 0xd8u) = (REG32(SARADC_BASE + 0xd8u) & ~0xf0000u) | trim << 16;
    cm7_delay_cycles(cpm / 5u);
    REG32(SARADC_BASE + 0x48u) |= SARADC_EXT;                                       /* one conversion calibrates it */
    REG32(SARADC_BASE + 0xd4u) |= 0x08u;
    REG32(SARADC_BASE + 0xdcu) |= 0x01u;
    t0 = cm7_cycles();
    while ((REG32(SARADC_BASE + 0x50u) & SARADC_EXT) == 0u) if ((uint32_t)(cm7_cycles() - t0) >= 20u * cpm) return;
    REG32(SARADC_BASE + 0x54u) = SARADC_EXT;
    REG32(SARADC_BASE + 0xdcu) |= 0x02u;
    REG32(SARADC_BASE + 0xd0u) = 0x41000u | ((SARADC_PCLK_HZ / 600000u) - 1u);      /* 600 kHz: the chip's sensors by themselves, the others when asked */
    REG32(SARADC_BASE + 0x44u) = 0x0fffu;
    REG32(SARADC_BASE + 0x84u) = 0x02ff001fu;
    REG32(SARADC_BASE + 0x48u) = SARADC_EXT | SARADC_TSEN;
    REG32(SARADC_BASE + 0x54u) = SARADC_EXT | SARADC_TSEN;
    REG32(SARADC_BASE + 0xdcu) |= 0x07u;
    g_heat.ms = ap_now_ms();
    g_heat.ok = 1u;
}
/* Never waits: takes what is ready and asks for the next */
static void heat_poll(void) {
    if (!g_heat.ok || (uint32_t)(ap_now_ms() - g_heat.ms) < HEAT_MS) return;
    g_heat.ms = ap_now_ms();
    heat_look();
    REG32(SARADC_BASE + 0xdcu) |= 0x05u;
}

/* It takes a command when no reply of ours is on its way, so up to 2.6 ms later: who cannot wait looks for rsp_seq afterwards */
/* Another channel while the stream runs (OP_ML 0x92): the order waits here until the beacon before the one named is out, then with the radio core until that burst
 * has ended. Another order in between would take its place in the mailbox, so that one waits for it (a burst and the change: 4 ms) */
static uint32_t g_hop, g_hop_after, g_hop_seq, g_hop_say, g_hops;
static uint32_t hop_over(void) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (!g_hop_seq) return 1u;
    if (mb->rsp_seq != g_hop_seq) return 0u;
    cm7_dmb();
    g_hops++;
    g_hop_say = (g_hops & 0xffu) << 24 | (mb->rsp_status & 0xffu) << 16 | (mb->hop_us > 0xffffu ? 0xffffu : mb->hop_us);
    g_hop_seq = 0u;
    return 1u;
}
static void hop_head(volatile uint32_t *h) {      /* a slot's words 10-13: the last change (count, how, us), the channel, what both chips' synthesizers read back */
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    h[10] = g_hop_say;
    h[11] = mb->cur_nf & 0xffffu;
    h[12] = mb->rf_reg_check[0];
    h[13] = mb->rf_reg_check[1];
}
static uint32_t l1c_lite_post(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    for (const uint32_t t0 = ap_now_ms(); !hop_over() && (uint32_t)(ap_now_ms() - t0) < 10u; ) (void)s2_dwc3_poll(&g_usb);
    uint32_t seq = mb->req_seq + 1u;
    if (seq == 0u) seq = 1u;
    mb->req_op      = op;
    mb->req_args[0] = a0;
    mb->req_args[1] = a1;
    mb->req_args[2] = a2;
    cm7_dsb();
    mb->req_seq = seq;
    cm7_dsb();
    return seq;
}
static uint32_t l1c_lite_wait(uint32_t seq) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t t0 = ap_now_ms();
    while (mb->rsp_seq != seq) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= 500u) return 0xe00000feu;
    }
    cm7_dmb();
    return mb->rsp_status;
}
static uint32_t l1c_lite_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2) { return l1c_lite_wait(l1c_lite_post(op, a0, a1, a2)); }

static uint32_t bb_now(void) {
    return fpvos_sched_lin(REG32(BB_TIMER_0));
}

static uint32_t bb_since(uint32_t t0) {
    return fpvos_sched_sub(bb_now(), t0);
}

static void ap_calibrate_clock(void) {
    g_cyc_per_ms = AP_CYC_PER_MS;
    uint32_t bb0 = bb_now();
    uint32_t c0  = cm7_cycles();
    while (bb_since(bb0) < 122880u && (uint32_t)(cm7_cycles() - c0) < 1000000u) {
        cm7_nop();
    }
    uint32_t dc = (uint32_t)(cm7_cycles() - c0);
    if (bb_since(bb0) >= 122880u && dc >= 100000u && dc <= 1000000u) {
        g_cyc_per_ms = dc;
    }
}

static uint32_t ap_now_ms(void) {
    uint32_t cur = cm7_cycles();
    uint32_t dc = cur - g_ms_last_cyc;
    uint32_t cpm = g_cyc_per_ms;
    g_ms_last_cyc = cur;
    if (dc >= cpm) {
        uint32_t ms = dc / cpm;
        g_ms_now += ms;
        dc -= ms * cpm;
    }
    g_ms_rem_cyc += dc;
    if (g_ms_rem_cyc >= cpm) {
        g_ms_rem_cyc -= cpm;
        g_ms_now++;
    }
    return g_ms_now;
}

static void ap_delay_ms(uint32_t ms) {
    uint32_t fallback = g_cyc_per_ms ? g_cyc_per_ms : AP_CYC_PER_MS;
    for (uint32_t i = 0u; i < ms; i++) {
        uint32_t bb0 = bb_now();
        uint32_t c0  = cm7_cycles();
        while (bb_since(bb0) < 122880u && (uint32_t)(cm7_cycles() - c0) < fallback) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
    (void)ap_now_ms();
}

static int usb_tx_wait(uint32_t timeout_ms) {
    uint32_t t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        if ((uint32_t)(ap_now_ms() - t0) >= timeout_ms) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    return g_usb.configured ? 0 : -1;
}

static int usb_send_axi(uint32_t axi_addr, uint32_t len, uint32_t timeout_ms) {
    if (len == 0u) return 0;
    if (usb_tx_wait(timeout_ms) != 0) return -1;
    if (s2_dwc3_bulk_tx_start(&g_usb, axi_addr, len) != 0) return -1;
    return usb_tx_wait(timeout_ms);
}

static int usb_send_buf(const void *src, uint32_t len) {
    const uint8_t *p = (const uint8_t *)src;
    uint32_t sent = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > S2_DWC3_BULK_TX_CAP) chunk = S2_DWC3_BULK_TX_CAP;
        if (usb_tx_wait(3000u) != 0) return -1;
        volatile uint8_t *dst = g_usb.dma->bulk_tx_buf;
        for (uint32_t i = 0u; i < chunk; i++) dst[i] = p[sent + i];
        cm7_dsb();
        if (s2_dwc3_bulk_tx_start(&g_usb, (uint32_t)(uintptr_t)dst, chunk) != 0) return -1;
        if (usb_tx_wait(3000u) != 0) return -1;
        sent += chunk;
    }
    return 0;
}

static void send_rsp(uint32_t cmd, uint32_t status, const void *payload, uint32_t len) {
    struct fpvs_rsp hdr = { FPVS_MAGIC, cmd, status, len };
    if (usb_send_buf(&hdr, (uint32_t)sizeof(hdr)) != 0) return;
    if (len > 0u && payload) {
        uint32_t addr = (uint32_t)(uintptr_t)payload;
        if (addr >= 0x61000000u) {
            (void)usb_send_axi(addr, len, 4000u);
        } else {
            (void)usb_send_buf(payload, len);
        }
    }
}

/* Receive exact `len` bytes over EP1 OUT into `dst` (works for DTCM or SHARERAM). */
static int usb_recv_all(uint8_t *dst, uint32_t len) {
    uint32_t got = 0u;
    while (got < len) {
        uint32_t chunk = len - got;
        if (chunk > 16384u) chunk = 16384u;
        if (!g_usb.ep1_out_done && !g_usb.ep1_out_busy) {
            if (s2_dwc3_bulk_rx_arm(&g_usb, chunk) != 0) return -1;
        }
        uint32_t t0 = ap_now_ms();
        while (!g_usb.ep1_out_done) {
            (void)s2_dwc3_poll(&g_usb);
            if (!g_usb.configured || (uint32_t)(ap_now_ms() - t0) >= 3000u) return -1;
        }
        g_usb.ep1_out_done = 0u;
        uint32_t n = g_usb.ep1_out_len;
        if (n == 0u) continue;
        if (n > len - got) n = len - got;
        if (((uintptr_t)(dst + got) & 3u) == 0u && (n & 3u) == 0u) {
            uint32_t *dw = (uint32_t *)(void *)(dst + got);
            const volatile uint32_t *sw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
            for (uint32_t i = 0u; i < (n >> 2); i++) dw[i] = sw[i];
        } else {
            const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
            for (uint32_t i = 0u; i < n; i++) dst[got + i] = src[i];
        }
        got += n;
    }
    return 0;
}

static int is_valid_nf(uint32_t nf) {
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130..5249 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5..5969.5 MHz */
    return 0;
}

static uint32_t tune_5g(uint32_t nf, uint32_t bw_arg, uint32_t *out_ms) {
    uint32_t bw = bw_arg & 0xffu;
    REG32(L1C_CTRL_BASE + 0x90u) = 0u;
    uint32_t t0 = ap_now_ms();
    uint32_t rate = (bw == 5u) ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_15M36;
    uint32_t mask = (bw_arg & 0x1000u) ? 0x0fu : 0x03u;
    /* Bits [23:16]: a fixed gain, dB + 100 (a scan: its looks must be comparable); 0: the L1C's own control, as ever */
    const uint32_t fixed = bw_arg >> 16 & 0xffu;
    uint32_t st = l1c_lite_rpc(FPVOS_L1C_CMD_TUNE, nf, mask | (rate << 8), fixed ? (uint32_t)((int32_t)fixed - 100) : (uint32_t)FPVOS_L1C_GAIN_DB_MAX);
    if (st == FPVOS_L1C_OK) {
        ap_calibrate_clock();
        (void)ap_now_ms();
    }
    if (out_ms) *out_ms = (uint32_t)(ap_now_ms() - t0);
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    return (st == FPVOS_L1C_OK) ? (mb->cur_nf & 0xffffu) : 0u;
}

static void fill_rx_stats(uint32_t out[11], uint32_t second_word) {
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    out[0]  = mb->cur_nf;
    out[1]  = second_word;
    for (uint32_t i = 0u; i < 4u; i++) {
        out[2u + i] = mb->rx_power[i];
    }
    out[6]  = REG32(RXDFE_TICKS(0u));
    out[7]  = REG32(RXDFE_TICKS(1u));
    out[8]  = REG32(RXDFE_TICKS(2u));
    out[9]  = REG32(RXDFE_TICKS(3u));
    out[10] = L1C_SEARCH_HOLD;
}

static uint32_t g_tx_staged_samples;
static uint32_t g_tx_last_hb_tick;
static uint32_t g_stream_tx_ok;
static uint32_t g_stream_tx_err;
static uint32_t g_duplex_writes;
static volatile uint32_t g_duplex_end;
static uint32_t g_duplex_rejects;

#define SCHED ((struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE)

static void sched_stop(void) {
    SCHED->enable = 0u;
    cm7_dsb();
}

static void sched_hb(void) {
    SCHED->heartbeat++;
}

static uint32_t g_ml_wide_req, g_ml_wide;   /* OP_ML 0x90, before the mode, ml_burst4w.bin staged, the host corrects: a1 bit 0: the VTX sends 40 MHz (50 Mbit/s), bit 2: 20 MHz; bit 1: the bench's still ring. 0: 20 MHz, corrected on the DSP (ml_burst4.bin); this stream's */
#define ML_40          (g_ml_wide & 1u)
static int sched_slot_write_chk(uint32_t addr, uint32_t len, uint32_t wait_ms) {
    struct fpvos_sched *sc = SCHED;
    if ((addr & 3u) != 0u || (len & 3u) != 0u || len == 0u) return 0;
    /* the wide links' program, whose constants the DSP reads when it goes over to it: the air unit's symbol 0 */
    if (addr >= (uint32_t)TG_S2DSP_DSP_BURST_BASE && addr < (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE &&
        len <= (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE - addr) return 1;
    if ((g_ml_wide & 2u) && addr >= IQ_RING_BASE && len <= 716800u && addr - IQ_RING_BASE <= 716800u - len) return 1; /* the bench's still ring */
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t b = sc->slot[k].addr;
        if (b < TXDFE_WIN_MIN || b + TX_BUF_MAX_BYTES > TXDFE_WIN_END) continue;
        if (addr < b || addr + len < addr || addr + len > b + TX_BUF_MAX_BYTES) continue;
        for (uint32_t w = 0u; w < wait_ms && sc->slot[k].state == FPVOS_SLOT_PLAYING; w++) ap_delay_ms(1u);
        if (sc->slot[k].state == FPVOS_SLOT_PLAYING) return 2;
        if (sc->slot[k].state == FPVOS_SLOT_READY) sc->slot[k].state = FPVOS_SLOT_FREE;
        return 1;
    }
    return 0;
}

static int sched_set_ready(uint32_t k, uint32_t seq) {
    struct fpvos_sched *sc = SCHED;
    if (k > 1u || sc->slot[k].state == FPVOS_SLOT_PLAYING) return -1;
    sc->slot[k].seq = seq;
    cm7_dsb();
    sc->slot[k].state = FPVOS_SLOT_READY;
    cm7_dsb();
    return 0;
}

static uint32_t sched_config(const uint32_t *p, uint32_t nwords) {
    struct fpvos_sched *sc = SCHED;
    if (nwords < 10u) return 0xe0000020u;
    uint32_t flags = p[0], period = p[1], lat = p[2], burst = p[3], scnt = p[4], dcnt = p[5];
    uint32_t live = flags & FPVOS_SCHED_F_LIVE;
    if (scnt < 2u || scnt > 64u || dcnt < 5u || dcnt > 32u) return 0xe0000021u;
    if (nwords != 10u + scnt + dcnt + (live ? 72u : 0u)) return 0xe0000022u;
    if (period < (4000u * 123u * 256u) || period > (8000u * 123u * 256u)) return 0xe0000023u;
    if (lat > 4u * FPVOS_SCHED_TICKS_SF || burst > SCHED_MAX_BURST) return 0xe0000024u;
    const uint32_t *spi = p + 10u, *desc = spi + scnt, *td = desc + dcnt;
    if ((flags & FPVOS_SCHED_F_WAIT) && dcnt < FPVOS_SCHED_WAIT_IDX + FPVOS_SCHED_WAIT_WORDS) return 0xe0000025u;
    for (uint32_t k = 0u; k < 2u; k++) {
        uint32_t a = p[6u + k], n = p[8u + k];
        if ((a & 7u) != 0u || a < TXDFE_WIN_MIN || a + TX_BUF_MAX_BYTES > TXDFE_WIN_END) return 0xe0000026u;
        if (n == 0u || n > TX_MAX_SAMPLES || (n & 1023u) != 0u) return 0xe0000027u;
        if (live) {
            if (!fpvos_sched_txdfe_ok(td + 36u * k, a, n)) return 0xe0000028u;
            if (n * 8u > burst) return 0xe0000029u;
        }
    }
    if (live && !fpvos_sched_spi_safe(spi, scnt)) return 0xe000002au;

    sched_stop();
    volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
    for (uint32_t w = 0u; w < 10u && rcmd[6] >= 2u; w++) ap_delay_ms(1u);
    rcmd[0] = 0u;
    if (rcmd[6] < 2u) rcmd[6] = 0u;
    rcmd[2] = scnt;
    rcmd[3] = dcnt;
    for (uint32_t i = 0u; i < scnt; i++) rcmd[8u + i] = spi[i];
    for (uint32_t i = 0u; i < dcnt; i++) rcmd[72u + i] = desc[i];
    volatile uint32_t *z = (volatile uint32_t *)(uintptr_t)FPVOS_SCHED_BASE;
    for (uint32_t i = 0u; i < FPVOS_SCHED_SIZE / 4u; i++) z[i] = 0u;
    sc->flags = flags;
    sc->period_q8 = period;
    sc->lat_total = lat;
    sc->burst_ticks = burst;
    for (uint32_t k = 0u; k < 2u; k++) {
        sc->slot[k].addr = p[6u + k];
        sc->slot[k].nsamp = p[8u + k];
        if (live) for (uint32_t i = 0u; i < 36u; i++) sc->txdfe[k][i] = td[36u * k + i];
    }
    cm7_dsb();
    return 0u;
}

static void sched_anchor(uint32_t tx, uint32_t frac) {
    struct fpvos_sched *sc = SCHED;
    sc->anchor_tx = tx % FPVOS_SCHED_WRAP;
    sc->anchor_frac = frac & 0xffu;
    sc->period_q8 = fpvos_sched_anchor_period(sc->period_q8, frac);
    cm7_dsb();
    sc->anchor_gen++;
}

static void sched_tlm(volatile uint32_t *out) {
    const volatile uint32_t *t = (const volatile uint32_t *)(uintptr_t)(FPVOS_SCHED_BASE + FPVOS_SCHED_TLM_OFF);
    for (uint32_t i = 0u; i < FPVOS_SCHED_TLM_WORDS; i++) out[i] = t[i];
    out[14] = SCHED->enable;
    out[15] = SCHED->slot[0].state | (SCHED->slot[1].state << 4) |
              ((SCHED->slot[0].seq & 0x3fffu) << 8) | ((SCHED->slot[1].seq & 0x3ffu) << 22);
}

/* ---- Duplex, tracking, search, combine, reply loop state ---- */
static uint32_t g_dx_addr, g_dx_left, g_dx_sink;
static uint32_t g_dx_hold, g_dx_hold_addr, g_dx_hold_len, g_dx_hold_inline;
static uint32_t g_dx_next_cmd;
static uint32_t g_dx_prof[8];
static fpvos_bins_sched g_bins;
static fpvos_bins_step  g_bins_step;
static uint32_t         g_bins_words;
static int32_t          g_bins_period;
static fpvos_track      g_track;
static uint32_t         g_tab_new, g_block_lin, g_ul_known, g_rr_fast, g_ring_again, g_ring_hurt; /* (captures set going again; bench, OP_ML 0x91: so many of them are stopped at once) */
static int32_t          g_ul_after;
static fpvos_seek       g_seek;
static uint32_t         g_seek_on, g_seek_new, g_muted;
static fpvos_comb       g_comb;
static uint32_t         g_comb_want, g_comb_on, g_comb_took_bb, g_comb_new, g_comb_tlm, g_comb_tlm2;
static fpvos_reply_loop g_loop;
static uint32_t         g_say, g_make, g_make_seq, g_make_sym;
static uint32_t         g_order_seek;
static uint32_t         g_lite_pwr[4];
static uint32_t         g_burst_tab[FPVOS_TAB_WORDS]; /* the 5 MHz program's table meanwhile */
static uint32_t         g_burst_mhz, g_burst_go, g_burst_shift[3]; /* the DSP's other program runs, for a link of so many MHz; the order for it;
                                                                    * ticks the replies follow later: 10, 20, 40 MHz */
/* A change of width that the air unit has told us (fpvos_wide_says()), or that was seen at once by the first burst's symbol 0: the
 * reply's time that burst would have had, by the old clock */
enum { CARRY_NOT, CARRY_LAST, CARRY_SEEN, CARRY_PLACE, CARRY_REPLY }; /* 5 MHz: this burst is the last one here; the air unit has left; back: the bursts' place is to be set, the replies are to start */
static uint32_t         g_aside, g_halves; /* tries next to the place, TRACK_PLACED: no more; half symbols it was too early */
static int32_t          g_aside_by; /* how far from the place they are by now */
static uint32_t         g_carry, g_carry_tx, g_carry_frac, g_says, g_rate_seq; /* told so often; the L1C has been told the ring's rate */
#define BURST_SHIFT(mhz) g_burst_shift[(mhz) == 40u ? 2u : (mhz) == 20u ? 1u : 0u]

static void duplex_reset(void) {
    g_make = 0u;
    fpvos_loop_reset(&g_loop);
    g_dx_addr = g_dx_left = g_dx_sink = 0u;
    g_dx_hold = g_dx_hold_addr = g_dx_hold_len = g_dx_hold_inline = 0u;
    g_dx_next_cmd = 0u;
    g_bins.on = g_bins.run = g_bins.renew = g_bins_words = g_tab_new = g_ul_known = 0u;
    g_seek_on = g_seek_new = g_muted = 0u;
    g_burst_go = g_carry = g_says = g_rate_seq = 0u;
    g_seek.good = 0;
    g_lite_pwr[0] = g_lite_pwr[1] = g_lite_pwr[2] = g_lite_pwr[3] = 0u;
    for (uint32_t i = 0u; i < 8u; i++) g_dx_prof[i] = 0u;
}

/* ---- RX gain, set by the L1C ---- */
#define RXGAIN_STEPS        FPVOS_GAIN_TABLE_STEPS
#define RXGAIN_AUTO         0xffffffffu
static uint32_t g_bench;                /* FPVOS_RXGAIN_BLIND, _MUTE, _SHIFT, _NO_AGAIN, _NO_SWAY, _NO_BEND */
static uint32_t g_rxg_on, g_rxg_fix, g_rxg_base[4], g_rxg_err, g_rxg_tlm[4], g_rxg_due;
static fpvos_rx_gain g_rxg[4];

/* The gains due; and once the L1C has set them (`bad`: not) */
static uint32_t rxgain_lite_steps(uint32_t n_ant) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    for (uint32_t a = 0u; a < n_ant; a++) {
        if (!g_rxg_on) {
            uint32_t idx = mb->gain_idx[a];
            if (idx >= RXGAIN_STEPS) idx = RXGAIN_STEPS - 1u;
            g_rxg_base[a] = (idx > 16u) ? (idx - 16u) : 0u;
            g_rxg[a].down = idx - g_rxg_base[a];
        } else if (g_rxg_fix == RXGAIN_AUTO) {
            uint32_t k = g_rxg_base[a] + g_rxg[a].down;
            if (g_rxg[a].down >= FPVOS_GAIN_MAX_DOWN && k < RXGAIN_STEPS - 1u) {
                uint32_t shift = (RXGAIN_STEPS - 1u) - k;
                if (shift > 8u) shift = 8u;
                g_rxg_base[a] += shift;
                g_rxg[a].down -= shift;
            } else if (g_rxg[a].down == 0u && g_rxg_base[a] > 0u) {
                uint32_t shift = g_rxg_base[a];
                if (shift > 8u) shift = 8u;
                g_rxg_base[a] -= shift;
                g_rxg[a].down += shift;
            }
        }
    }
    g_rxg_on = 1u;
    uint32_t packed = 0u;
    for (uint32_t a = 0u; a < n_ant; a++) {
        uint32_t base = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg_base[a] : 0u;
        uint32_t down = (g_rxg_fix == RXGAIN_AUTO) ? g_rxg[a].down : (g_rxg_fix & 63u);
        uint32_t k = fpvos_rx_gain_index(base, down, RXGAIN_STEPS);
        packed |= (k << (a << 3));
    }
    return packed;
}
static void rxgain_lite_done(uint32_t n_ant, uint32_t bad) {
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    for (uint32_t a = 0u; a < n_ant; a++) {
        uint32_t k = mb->gain_idx[a], byte = mb->gain_byte[a];
        g_rxg_tlm[a] = 0x80000000u | ((k & 0x7fu) << 24) | ((g_rxg_err & 0xffu) << 16) | (k << 8) | byte;
        if (!bad && g_rxg[a].wait) g_comb_new = 4u;
        if (!bad) fpvos_rx_gain_written(&g_rxg[a]);
    }
    g_rxg_err += bad;
}

static void rxgain_apply(void) {
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    const uint32_t steps = rxgain_lite_steps(n_ant);
    rxgain_lite_done(n_ant, l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, n_ant == 4u ? 0x0fu : 0x03u, steps, 0u) != FPVOS_L1C_OK);
}

static void rxgain_keep(void) {
    const uint32_t n_ant = g_comb_on == 2u ? 4u : 2u;
    for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < n_ant; a++) {
        if (fpvos_rx_gain_ms(&g_rxg[a], g_lite_pwr[a])) g_rxg_due = 1u;
    }
    if (!g_rxg_due || g_rxg_err >= 16u) return;
    const uint32_t now = bb_now();
    if (!fpvos_sched_spi0_free(now, SCHED->next_tx, SCHED->period_q8, SCHED->burst_ticks)) return;
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed && !fpvos_track_pause(&g_bins, g_block_lin, now)) return;
    g_rxg_due = 0u;
    rxgain_apply();
}

/* ---- Streaming from the IQ dump ring ---- */
#define STREAM_F_RING       0x100u
#define STREAM_F_DDC        0x800u
#define STREAM_F_BOTH       0x1000u
#define STREAM_F_QUAD       0x2000u
#define DDC_BYTES           22400u
#define RX_RATE2            REG32(L1C_CTRL_BASE + 0x90u)
#define RING_BLOCK          (g_rr_fast ? 89600u : IQ_RING_SUBFRAME)
#define RING_BLOCKS         (g_rr_fast ? 8u : 6u)
#define RING_BLOCKS_MAX     8u
#define RING_BEHIND_MAX     (RING_BLOCKS - 2u)
#define RING_INSIDE         12288u
#define RING_WRITTEN_TICKS  36864u
#define RING_STAMP_TICKS    5560u
/* A block over the other DMA is stamped with RING_STAMP_TICKS of the ms after it, 109 us after its last sample is written, and
 * the replies' delay was found with that. Measured live: without this the bursts seem 108..109 us early with Door 2. */
#define DOOR2_STAMP_TICKS   13394u
#define DOOR2_WR_CNT        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_WR_CNT)
#define DOOR2_LANE_STRIDE   ((uint32_t)TG_S2DSP_RXDFE_DOOR2_LANE_STRIDE)
#define DOOR2_RING_WORDS    ((uint32_t)TG_S2DSP_RXDFE_DOOR2_RING_WORDS)
#define DOOR2_BLOCKS        ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BLOCKS)
#define DOOR2_BLK_SAMPS     11200u
#define DOOR2_BLK_BYTES     44800u
#define DOOR2_INSIDE_SAMPS  1536u
static uint32_t g_rr_rd, g_rr_seq, g_rr_sf[RING_BLOCKS_MAX], g_rr_ptr, g_rr_bb, g_rr_behind, g_rr_unsure;
static uint32_t g_d2_on, g_d2_wr0, g_d2_rd_samps, g_d2_wr_samps, g_d2_end_lin, g_d2_have_lin;

static uint32_t ring_watch(uint32_t base) {
    if (g_d2_on) {
        uint32_t w1, w2, bb, tries = 0u;
        do {
            w1 = REG32(DOOR2_WR_CNT) - g_d2_wr0;
            bb = REG32(BB_TIMER_0);
            w2 = REG32(DOOR2_WR_CNT) - g_d2_wr0;
        } while (w2 - w1 > 16u && ++tries < 8u);
        g_d2_wr_samps = w1;
        g_rr_ptr = (w1 % DOOR2_RING_WORDS) * 4u;
        g_rr_bb = bb;
        return (w1 - g_d2_rd_samps) / DOOR2_BLK_SAMPS;
    }
    uint32_t c1, c2, bb, tries = 0u;
    do {
        c1 = REG32(base + 0x5cu);
        bb = REG32(BB_TIMER_0);
        c2 = REG32(base + 0x5cu);
    } while (c2 - c1 > 64u && ++tries < 8u);
    uint32_t off = c1 - IQ_RING_BASE;
    if (off >= RING_BLOCKS * RING_BLOCK) return RING_BLOCKS;
    g_rr_ptr = off;
    g_rr_bb = bb;
    uint32_t blk = off / RING_BLOCK, pos = off % RING_BLOCK;
    uint32_t sf1 = 1u + ((bb >> 20) & 0x3ffu), prev = (blk + RING_BLOCKS - 1u) % RING_BLOCKS;
    if (pos >= RING_INSIDE) g_rr_sf[blk] = sf1;
    else if ((bb & 0xfffffu) >= RING_WRITTEN_TICKS && g_rr_sf[prev] == 0u && blk != g_rr_rd) g_rr_sf[prev] = sf1;
    return blk;
}

static uint32_t ring_next(uint32_t base, uint32_t *end_bb28) {
    if (g_d2_on) {
        uint32_t avail = ring_watch(base);
        g_rr_unsure = 0u;
        if (avail == 0u) return 0u;
        uint32_t skip = 0u;
        if (avail > DOOR2_BLOCKS - 2u) {
            skip = avail - 1u;
            g_d2_rd_samps += skip * DOOR2_BLK_SAMPS;
            g_rr_seq += skip;
            g_rr_rd = (g_rr_rd + skip) % DOOR2_BLOCKS;
            avail = 1u;
        }
        uint32_t end_s = g_d2_rd_samps + DOOR2_BLK_SAMPS;
        uint32_t dt_samps = g_d2_wr_samps - end_s;
        uint32_t dt_ticks = (dt_samps * 384u) / 35u;
        uint32_t meas_lin = (fpvos_sched_sub(fpvos_sched_lin(g_rr_bb), dt_ticks) + DOOR2_STAMP_TICKS) % FPVOS_SCHED_WRAP;
        if (!g_d2_have_lin) {
            g_d2_end_lin = meas_lin;
            g_d2_have_lin = 1u;
        } else {
            /* RXDFE and BB_TIMER_0 share the 247 MHz AFE PLL: advance by exact 122,880 ticks/ms
             * and ignore transient BB_TIMER_0 latch stalls (e.g. 10 us AFE_TX2 pre-warm on L1C). */
            g_d2_end_lin = (g_d2_end_lin + (skip + 1u) * FPVOS_SCHED_TICKS_SF) % FPVOS_SCHED_WRAP;
            int32_t err = (int32_t)fpvos_sched_sub(meas_lin, g_d2_end_lin);
            if (err >= (int32_t)(FPVOS_SCHED_WRAP / 2u)) err -= (int32_t)FPVOS_SCHED_WRAP;
            if (err > 64 && err < 512) g_d2_end_lin = (g_d2_end_lin + 1u) % FPVOS_SCHED_WRAP;
            else if (err < -64 && err > -512) g_d2_end_lin = fpvos_sched_sub(g_d2_end_lin, 1u);
        }
        *end_bb28 = ((g_d2_end_lin / FPVOS_SCHED_TICKS_SF) << 20) | (g_d2_end_lin % FPVOS_SCHED_TICKS_SF);
        g_rr_behind = avail - 1u;
        uint32_t src = IQ_RING_BASE + g_rr_rd * DOOR2_BLK_BYTES;
        g_rr_rd = (g_rr_rd + 1u) % DOOR2_BLOCKS;
        g_d2_rd_samps = end_s;
        g_rr_seq++;
        if (g_rr_seq == 0u) g_rr_seq = 1u;
        return src;
    }
    uint32_t blk = ring_watch(base);
    g_rr_unsure = 0u;
    if (blk >= RING_BLOCKS || blk == g_rr_rd) return 0u;
    uint32_t avail = (blk + RING_BLOCKS - g_rr_rd) % RING_BLOCKS;
    if (avail > RING_BEHIND_MAX) {
        g_rr_seq += avail - 4u;
        for (; g_rr_rd != (blk + RING_BLOCKS - 4u) % RING_BLOCKS; g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS) g_rr_sf[g_rr_rd] = 0u;
        avail = 4u;
    }
    uint32_t sf = g_rr_sf[g_rr_rd];
    if (sf == 0u) {
        uint32_t back = avail, at = g_rr_sf[blk];
        if (at == 0u) {
            back--;
            at = g_rr_sf[(blk + RING_BLOCKS - 1u) % RING_BLOCKS];
        }
        if (at == 0u) {
            g_rr_unsure = 1u;
            return 0u;
        }
        sf = 1u + (at - 1u + 1024u - back) % 1024u;
    }
    *end_bb28 = ((sf % 1024u) << 20) | RING_STAMP_TICKS;
    g_rr_behind = avail - 1u;
    uint32_t src = IQ_RING_BASE + g_rr_rd * RING_BLOCK;
    g_rr_sf[g_rr_rd] = 0u;
    g_rr_rd = (g_rr_rd + 1u) % RING_BLOCKS;
    g_rr_seq++;
    if (g_rr_seq == 0u) g_rr_seq = 1u;
    return src;
}

/* ---- CEVA-XC DSP control & barrier-safe boot ---- */
#define DSP_CTL_ARM         0u
#define DSP_CTL_STATUS      1u
#define DSP_CTL(o)          REG32((uint32_t)TG_S2DSP_DSP_CTL_BASE + (o))
#define DSP_CRG(o)          REG32((uint32_t)TG_S2DSP_DSP_CRG_BASE + (o))
#define DSP_DMEM(o)         REG32((uint32_t)TG_S2DSP_DSP_DMEM_AXI + (o))
#define DSP_PLL_MULT_780    63u         /* stock 780 MHz DSP_PLL multiplier (0x8524203f) */
#define DSP_BOOT_TIMEOUT    614400u     /* 5 ms at 122.88 MHz */
#define DSP_MB              0x100u
#define DSP_MB_MAGIC        ((uint32_t)TG_S2DSP_DSP_MAGIC)
#define DSP_OP_RING_BLOCK   1u
#define DSP_OP_RESAMPLE     2u
#define DSP_OP_BINS         3u
#define DSP_OP_SEEK         4u
#define DSP_OP_GATHER       5u
#define DSP_OP_REPLY        6u
#define DSP_OP_GATHER4      7u
#define DSP_OP_GATHER4_P16  8u
#define DSP_OP_OTHER        9u          /* on to the image's other program, for 5 MHz or for wide links; the magic tells which runs */
#define DSP_STRIDE          0x130u
#define DSP_COMB            0x138u
#define DSP_MEAN_OF         0x13cu
#define DSP_MEAN_BY         0x140u
#define DSP_COV             0x3c0u
#define DSP_WEIGHTS         0x5c0u
#define RX_SETTLES          9216u
#define DSP_TAB             0x1e000u
#define BINS_BYTES          22528u
#define DSP_UNTOUCHED       0x80008000u
#define WIRE_WORDS          3072u
#define WIRE_WORDS_TLM      2752u
_Static_assert(64u + FPVOS_WORDS_END + 16u <= WIRE_WORDS_TLM && WIRE_WORDS_TLM + 132u <= WIRE_WORDS, "short slot");
#define TRACK_SURE          32u
#define TRACK_ANCHOR        128u
#define TRACK_OFF           (3 * FPVOS_BINS_ONE)  /* the prefix leaves 16 samples either way */
#define TRACK_ASIDE         (72 * FPVOS_BINS_ONE) /* 13 us */
#define TRACK_ASIDES        6u
#define TRACK_PLACED        (TRACK_ASIDES + 1u)
#define TRACK_REPLIES       0x80000000u
#define DSP_JOB_MAX_BB      135168u /* 1,100 us @ 122.88 MHz */
#define DSP_JOB_MAX_CYC     500000u /* ~1,200 us @ 416 MHz safety fallback */
enum { DSP_STOCK, DSP_ARMED, DSP_RUNS, DSP_FAILED };
static uint32_t g_dsp_state, g_dsp_boot, g_dsp_boot_ticks, g_dsp_jobs, g_dsp_late, g_dsp_bad, g_dsp_ticks, g_dsp_max,
                g_dsp_c44b, g_dsp_at_bb, g_dsp_t0_bb, g_dsp_t0_cyc, g_dsp_tries, g_dsp_other_cyc;

/* Convert 122.88 MHz BB ticks to 624 MHz equivalent for s2_dsp_image_report() compatibility (624 / 122.88 = 650 / 128). */
static inline uint32_t bb_to_624(uint32_t bb_ticks) {
    return (bb_ticks * 650u) >> 7;
}

static void dsp_wr(uint32_t addr, uint32_t val, uint32_t wait) {
    REG32(addr) = val;
    cm7_dsb();
    if (wait) {
        uint32_t t0 = bb_now(), c0 = cm7_cycles();
        while (bb_since(t0) < 500u && (uint32_t)(cm7_cycles() - c0) < 40000u) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
}

static void dsp_clk_init(void) {
    dsp_wr(PMU_UNLOCK_REG, PMU_UNLOCK_MAGIC, 0u);
    uint32_t pll = REG32(PMU_DSP_PLL_CTRL), want = pll | (1u << 24);
    if ((want & 0xfffu) < DSP_PLL_MULT_780) want = (want & ~0xfffu) | DSP_PLL_MULT_780;
    if (want != pll) dsp_wr(PMU_DSP_PLL_CTRL, want & ~0x80000000u, 1u);
    uint32_t t0 = bb_now(), c0 = cm7_cycles();
    while ((REG32(PMU_DSP_PLL_CTRL) & 0x80000000u) == 0u &&
           bb_since(t0) < 245760u && (uint32_t)(cm7_cycles() - c0) < 1200000u) {
        (void)s2_dwc3_poll(&g_usb);
    }
    dsp_wr(PMU_DSP_CLK_DIV, 0xf0001000u, 0u); /* stock full speed (/1) */
    dsp_wr(PMU_DSP_CLK_SEL, 0x00c00080u, 0u); /* select DSP_PLL */
    dsp_wr(PMU_UNLOCK_REG, 0u, 0u);           /* relock PMU */
}

static void dsp_boot(void) {
    const uint32_t ctl = (uint32_t)TG_S2DSP_DSP_CTL_BASE;
    const uint32_t crg = (uint32_t)TG_S2DSP_DSP_CRG_BASE;
    const uint32_t mb  = (uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_MB;
    g_dsp_at_bb = bb_now();
    dsp_wr(ctl + 8u, 1u, 1u);               /* stall */
    dsp_wr(crg + 0x18u, 0x40u, 1u);         /* assert reset 0 */
    dsp_wr(crg + 0x1cu, 0x40u, 1u);         /* assert reset 1 */
    dsp_clk_init();                         /* guarantee 780 MHz DSP_PLL locked while in reset */
    dsp_wr(ctl + 4u, g_dsp_boot, 0u);       /* boot vector */
    dsp_wr(ctl + 8u, 1u, 1u);               /* hold stall */
    dsp_wr(crg + 0x90u, 3u, 1u);            /* release reset 0 */
    dsp_wr(crg + 0x94u, 3u, 1u);            /* release reset 1 */
    REG32(mb) = 0u;                         /* clear mailbox only when DMEM is out of reset and core stalled */
    REG32(mb + 4u) = 0u;
    cm7_dsb();
    dsp_wr(ctl + 8u, 0u, 1u);               /* unstall */
    uint32_t tk = bb_now(), c0 = cm7_cycles();
    dsp_wr(ctl + 0xcu, 0x20u, 0u);          /* kick */
    cm7_isb();
    while (REG32(mb) != DSP_MB_MAGIC &&
           bb_since(tk) < DSP_BOOT_TIMEOUT &&
           (uint32_t)(cm7_cycles() - c0) < 2500000u) {
        (void)s2_dwc3_poll(&g_usb);
    }
    cm7_dsb();
    g_dsp_boot_ticks = bb_since(tk);
    g_dsp_state = REG32(mb) == DSP_MB_MAGIC ? DSP_RUNS : DSP_FAILED;
}

/* The image has two programs: the 5 MHz one, with which it starts, and the one for wide links (fpvos_burst.h). Each goes on to the
 * other as a job, without a reset. The DSP has to be done with the one before. The radio's timer stands still while its rate is changed: by cycles. */
static void dsp_other(uint32_t magic) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB) == magic) return;
    DSP_DMEM(DSP_MB) = 0u;
    cm7_dsb();
    const uint32_t c0 = cm7_cycles();
    DSP_DMEM(DSP_MB + 4u) = DSP_OP_OTHER;
    cm7_dsb();
    while (DSP_DMEM(DSP_MB) != magic && (uint32_t)(cm7_cycles() - c0) < 2500000u) (void)s2_dwc3_poll(&g_usb);
    const uint32_t took = (uint32_t)(cm7_cycles() - c0);
    if (took > g_dsp_other_cyc) g_dsp_other_cyc = took;
    if (DSP_DMEM(DSP_MB) != magic) g_dsp_state = DSP_FAILED;
}

static void dsp_swap(const volatile uint32_t *l1c) {
    g_dsp_c44b = l1c[6];
    REG32(L1C_CTRL_BASE + 0x88u) = FIQ_MAGIC;
    cm7_dsb();
    ap_delay_ms(2u);
    g_dsp_tries = 0u;
    do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 3u);
}

/* ---- Replies ---- */
/* Every 50 ms: the width and the rate the next replies ask for, and the width to change over to once the air unit has */
static uint32_t g_correct_bb, g_correct_passes, g_correct_jobs; /* of a wide link's correction jobs, counted on */
/* Bench, FPVOS_RXGAIN_HURT0: packets of half bursts that were made unreadable, and whether they come again */
static struct { uint32_t bursts, left[2], tried[2], came[2], took[2]; uint8_t seq[2]; } g_hurt;
static uint32_t burst_taken(void);
static void reply_policy(void) {
    static uint32_t last;
    const uint32_t now = ap_now_ms();
    if ((uint32_t)(now - last) < 50u) return;
    last = now;
    const uint32_t sure = g_burst_mhz ? burst_taken() >= FPVOS_WIDE_SURE : g_ul_known;
    fpvos_loop_policy(&g_loop, 1000u * (uint64_t)now, g_burst_mhz ? g_burst_mhz : 5u,
                      (sure ? FPVOS_LOOP_SURE : 0u) | (g_seek_on ? FPVOS_LOOP_SEEKS : 0u));
    if (!g_loop.go_new) return;
    g_loop.go_new = 0u;
    g_burst_go = g_loop.go;
}

static uint32_t reply_begin(void) {
    struct fpvos_sched *sc = SCHED;
    if (!g_loop.on || g_dsp_state != DSP_RUNS || sc->enable != FPVOS_SCHED_MAGIC) return 0u;
    for (uint32_t n = sc->consume_seq, i = 0u; i < 2u; i++, n++) {
        const uint32_t k = n & 1u, state = sc->slot[k].state;
        if (state == FPVOS_SLOT_PLAYING) return 0u;
        if (state == FPVOS_SLOT_READY && sc->slot[k].seq == n) continue;
        sc->slot[k].state = FPVOS_SLOT_FREE;
        fpvos_loop_next(&g_loop, (volatile uint32_t *)(uintptr_t)(sc->slot[k].addr + FPVOS_SLOT_MSG_AT));
        g_make_seq = n;
        g_make_sym = 0u;
        g_make = 1u;
        return 1u;
    }
    return 0u;
}

static uint32_t reply_step(void) {
    if (!g_make && !reply_begin()) return 0u;
    if (DSP_DMEM(DSP_MB + 4u) != 0u) return 1u;
    const uint32_t k = g_make_seq & 1u, s = g_make_sym++, slot = SCHED->slot[k].addr;
    if (s == FPVOS_SLOT_SYMBOLS) {
        g_make = 0u;
        if (sched_set_ready(k, g_make_seq) != 0) g_duplex_rejects++;
        return 1u;
    }
    DSP_DMEM(DSP_MB + 0x08u) = slot + FPVOS_SLOT_MSG_AT + 4u * FPVOS_SLOT_MSG_WORDS * s;
    DSP_DMEM(DSP_MB + 0x0cu) = slot + FPVOS_SLOT_SYM_AT + FPVOS_SLOT_SYM_BYTES * s;
    DSP_DMEM(DSP_MB + 0x10u) = slot + FPVOS_SLOT_TURNS_AT;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = DSP_OP_REPLY;
    cm7_dsb();
    return 1u;
}

static uint32_t block_has_reply(uint32_t from, uint32_t ticks) {
    return SCHED->enable == FPVOS_SCHED_MAGIC &&
           !fpvos_sched_clear((g_block_lin + from + ticks / 2u) % FPVOS_SCHED_WRAP, SCHED->next_tx, SCHED->period_q8,
                              SCHED->burst_ticks, ticks / 2u + RX_SETTLES);
}

static uint32_t comb_block(uint32_t src) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return 0u;
    const uint32_t n = g_comb_on == 2u ? 4u : 2u;
    const uint32_t stride = n == 4u ? FPVOS_COMB_RAW4_WORDS : FPVOS_COMB_RAW_WORDS;
    const uint32_t t0_bb = bb_now();
    const uint32_t t0_cyc = cm7_cycles();
    if (g_d2_on) DSP_DMEM(DSP_STRIDE) = DOOR2_LANE_STRIDE;
    DSP_DMEM(DSP_MB + 0x08u) = src;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = g_d2_on ? DSP_OP_GATHER4_P16 : (n == 4u ? DSP_OP_GATHER4 : DSP_OP_GATHER);
    cm7_dsb();
    while (DSP_DMEM(DSP_MB + 4u) != 0u) {
        (void)s2_dwc3_poll(&g_usb);
        if (bb_since(t0_bb) >= DSP_JOB_MAX_BB / 2u || (uint32_t)(cm7_cycles() - t0_cyc) >= DSP_JOB_MAX_CYC / 2u) return 0u;
    }
    fpvos_comb_cov r[FPVOS_COMB_PARTS];
    const volatile int32_t *raw = (const volatile int32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + DSP_COV);
    int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_MAX][2], less[FPVOS_COMB_PARTS][2], from = 1, to = 0;
    uint32_t deaf = 0u;
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        fpvos_comb_read_n(raw + k * stride, n, &r[k]);
        if (block_has_reply(k * 30720u, 30720u)) deaf |= 1u << k;
    }
    for (uint32_t a = 0u; a < n; a++) {
        uint32_t acc = 0u, cnt = 0u;
        for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
            if (deaf & (1u << k)) continue;
            acc += fpvos_l1c_comb_cov_power(r[k].p[a]);
            cnt++;
        }
        g_lite_pwr[a] = cnt ? (acc / cnt) : 0u;
    }
    if (g_bins_words && g_bins.on && g_track.taken && !g_track.missed) {
        const int32_t period = g_bins.period / FPVOS_BINS_ONE;
        from = fpvos_track_mod(g_bins.pos / FPVOS_BINS_ONE - 16, period);
        if (from >= FPVOS_BINS_BLOCK) from -= period;
        to = from + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL;
    }
    if (g_comb_new && --g_comb_new == 0u) fpvos_comb_forget(&g_comb);
    fpvos_comb_block(&g_comb, r, from, to, deaf, w);
    fpvos_comb_offset_n(raw, stride, n, deaf, (const int32_t (*)[FPVOS_COMB_MAX][2])w, less);
    for (uint32_t p = 0u; p < FPVOS_COMB_PARTS; p++) {
        const uint32_t off = DSP_WEIGHTS + 20u * p;
        DSP_DMEM(off) = ((uint32_t)less[p][0] & 0xffffu) | ((uint32_t)less[p][1] << 16);
        for (uint32_t i = 0u; i < n; i++) {
            DSP_DMEM(off + 4u + 4u * i) = ((uint32_t)w[p][i][0] & 0xffffu) | ((uint32_t)w[p][i][1] << 16);
        }
    }
    if (g_comb.in_burst) {
        uint32_t s[4] = { 0u, 0u, 0u, 0u };
        for (uint32_t i = 0u; i < n; i++) s[i] = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[i], 1u);
        g_comb_tlm  = s[0] | (s[1] << 16);
        g_comb_tlm2 = s[2] | (s[3] << 16);
    }
    g_comb_took_bb = bb_since(t0_bb);
    return 1u;
}

static uint32_t dsp_start(uint32_t src, uint32_t dst0, uint32_t dst1, uint32_t ddc, uint32_t len) {
    if (g_dsp_state != DSP_RUNS || !g_rr_fast) return 0u;
    if (DSP_DMEM(DSP_MB + 4u) != 0u) { g_dsp_late++; return 0u; }
    if (len) REG32(dst0) = REG32(dst0 + len - 4u) = DSP_UNTOUCHED;
    g_dsp_t0_bb = fpvos_sched_sub(bb_now(), g_comb_took_bb);
    g_dsp_t0_cyc = cm7_cycles();
    if (g_d2_on) DSP_DMEM(DSP_STRIDE) = DOOR2_LANE_STRIDE;
    DSP_DMEM(DSP_COMB) = g_comb_took_bb != 0u ? (g_d2_on ? 3u : g_comb_on) : 0u;
    uint32_t of = 0u, n = 0u;
    for (uint32_t k = 0u; k < 10u; k++) if (!block_has_reply(k * 12288u, 12288u)) of |= 1u << k, n++;
    if (n < 4u) of = 0x3ffu, n = 10u;
    DSP_DMEM(DSP_MEAN_OF) = of;
    DSP_DMEM(DSP_MEAN_BY) = (1u << 26) / 560u / n;
    DSP_DMEM(DSP_MB + 0x08u) = src;
    DSP_DMEM(DSP_MB + 0x0cu) = dst0;
    DSP_DMEM(DSP_MB + 0x10u) = dst1;
    if (ddc == DSP_OP_BINS) {
        DSP_DMEM(DSP_MB + 0x10u) = (uint32_t)g_bins_step.first;
        DSP_DMEM(DSP_MB + 0x14u) = g_bins_step.count;
        DSP_DMEM(DSP_MB + 0x18u) = g_bins_step.place;
        DSP_DMEM(DSP_MB + 0x24u) = g_bins_words ? 64u : 0u;
        DSP_DMEM(DSP_MB + 0x28u) = g_bins_step.k;
    }
    if (ddc == DSP_OP_SEEK) DSP_DMEM(DSP_MB + 0x14u) = 0u;
    cm7_dsb();
    DSP_DMEM(DSP_MB + 0x04u) = ddc ? ddc : DSP_OP_RING_BLOCK;
    cm7_dsb();
    return 1u;
}

static uint32_t dsp_done(uint32_t src, uint32_t dst0, uint32_t ddc, uint32_t len) {
    uint32_t dt_bb;
    do {
        (void)s2_dwc3_poll(&g_usb);
        dt_bb = bb_since(g_dsp_t0_bb);
    } while (DSP_DMEM(DSP_MB + 4u) != 0u && dt_bb < DSP_JOB_MAX_BB &&
             (uint32_t)(cm7_cycles() - g_dsp_t0_cyc) < DSP_JOB_MAX_CYC);
    if (DSP_DMEM(DSP_MB + 4u) != 0u || dt_bb >= DSP_JOB_MAX_BB) { g_dsp_late++; return 0u; }
    uint32_t dt624 = bb_to_624(dt_bb);
    g_dsp_jobs++;
    g_dsp_ticks += dt624 >> 3;
    if (dt624 > g_dsp_max) g_dsp_max = dt624;
    if (ddc) {
        uint32_t words = ddc == DSP_OP_BINS && g_bins_words;
        if (!len || ((words || REG32(dst0) != DSP_UNTOUCHED) && REG32(dst0 + len - 4u) != DSP_UNTOUCHED)) return 1u;
        g_dsp_bad++;
        return 0u;
    }
    for (uint32_t o = 0u; o < FIQ_CHUNK_BYTES - 64u; o += 8172u) {
        if (REG32(dst0 + o) != REG32(src + 2u * o)) { g_dsp_bad++; return 0u; }
    }
    return 1u;
}

__attribute__((noinline))
static void ring_copy(uint32_t dst, uint32_t src, uint32_t n) {
    uint32_t end = dst + n;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r4, r6, r9}\n\t"
        "cmp   %1, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src), "+r"(dst)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

static uint32_t g_copy_slow;                /* OP_ML 0x8E bit 2 (bench): beacons copied word by word, as before 0.5.3 */
__attribute__((noinline))
static void fast_copy32(uint32_t dst_addr, uint32_t src_addr, uint32_t nbytes_mult128) {
    uint32_t end = src_addr + nbytes_mult128;
    __asm__ volatile(
        "1:\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "ldmia %0!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1!, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "cmp   %0, %2\n\t"
        "blo   1b\n\t"
        : "+r"(src_addr), "+r"(dst_addr)
        : "r"(end)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "cc", "memory"
    );
}

static void dsp_table(void) {
    if (g_dsp_state != DSP_RUNS || DSP_DMEM(DSP_MB + 4u) != 0u) return;
    for (uint32_t i = 0u; i < FPVOS_TAB_MAPS; i++) DSP_DMEM(DSP_TAB + 4u * i) = fpvos_tab_word(g_track.step, i);
    cm7_dsb();
    g_track.table = g_track.step;
    g_tab_new = 0u;
}

/* The reply to the burst whose symbol 0 has just come */
static uint32_t track_reply_now(uint32_t *frac) {
    return fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, (bb_now() + 2u * FPVOS_SCHED_TICKS_SF) % FPVOS_SCHED_WRAP, frac);
}

/* The first burst after a change is `by` samples / 4096 behind the place we took it at: go over it again, the ring still has it. Two
 * blocks back, as a window may begin in the one before. */
static int track_again(int32_t by) {
    if (g_d2_on || g_rr_behind + 5u > RING_BLOCKS) return 0;
    g_rr_rd = (g_rr_rd + RING_BLOCKS - 2u) % RING_BLOCKS;
    g_bins.pos += 2 * FPVOS_BINS_BLOCK * FPVOS_BINS_ONE + by;
    g_bins.k = g_bins.run = g_bins.hist = 0u;
    g_track.b.got = 0u;
    return 1;
}

/* Symbol 0 tells of a change of width in time for the reply: without one the air unit sends the burst again */
static void track_head(void) {
    const int32_t *h = g_track.b.head;
    const volatile uint32_t *said = (const volatile uint32_t *)(uintptr_t)((uint32_t)TG_S2DSP_DSP_DMEM_AXI + FPVOS_AT_SAID + FPVOS_ROW); /* header symbol 1 */
    const int fits = FPVOS_SYM0_FITS(h[FPVOS_NUM_ALONG - FPVOS_NUM_HEAD], h[FPVOS_NUM_ALL - FPVOS_NUM_HEAD]);
    if (g_carry == CARRY_REPLY && g_aside < TRACK_PLACED) {
        const int half = fits && g_halves < 5u && fpvos_wide_half(said, 1u);
        const int32_t by = fits ? fpvos_track_late(h) - (g_bins.pos & (FPVOS_BINS_ONE - 1)) + (half ? FPVOS_BINS_WINDOW / 2 * FPVOS_BINS_ONE : 0)
                                : fpvos_wide_aside(g_aside) * TRACK_ASIDE;
        const uint32_t tries = g_aside;
        g_halves += half != 0;
        g_aside = !fits ? tries + 1u : half ? TRACK_ASIDES : TRACK_PLACED;
        if (fits) g_aside_by = 0;
        if ((fits ? half || by > TRACK_OFF || by < -TRACK_OFF : tries < TRACK_ASIDES) && track_again(by)) {
            if (!fits) g_aside_by += by;
            return;
        }
        g_bins.pos -= g_aside_by; /* found nowhere: the next one is due at the place again */
        g_aside_by = 0;
        g_aside = TRACK_PLACED;
    }
    if (g_carry == CARRY_REPLY && fits) {
        uint32_t frac, tx = track_reply_now(&frac);
        sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
        cm7_dsb();
        SCHED->enable = FPVOS_SCHED_MAGIC;
        g_muted = 0u;
        g_carry = CARRY_NOT;
    } else if (g_carry == CARRY_NOT && (g_burst_go & (FPVOS_BURST_ORDER | FPVOS_BURST_ORDER_LEAVE)) == FPVOS_BURST_ORDER &&
               g_seek_on && g_seek.state == FPVOS_SEEK_HAS && g_ul_known && !g_muted && g_track.taken >= TRACK_SURE && g_track.missed == 0u) {
        g_says = fits && fpvos_wide_says(5u, said) ? g_says + 1u : 0u;
        if (fits && g_says < 2u) return;
        sched_stop(); /* the last one gets no reply either: that would be on the air when the radio has to change over */
        g_carry_tx = track_reply_now(&g_carry_frac);
        if (fits) fpvos_sched_advance(&g_carry_tx, &g_carry_frac, (uint32_t)fpvos_track_ticks(g_bins.period));
        g_carry = fits ? CARRY_LAST : CARRY_SEEN;
        g_says = 0u;
    }
}

static void track_block(uint32_t num) {
    if (g_bins_step.count == 0u) return;
    fpvos_burst_add(&g_track.b, (const volatile uint32_t *)(uintptr_t)num, g_bins_step.k, g_bins_step.count, g_bins_step.place);
    if (g_bins_step.k <= 2u && g_bins_step.k + g_bins_step.count > 2u && (g_track.b.got & 7u) == 7u) track_head();
    fpvos_loop_heard(&g_loop, (const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT), g_bins_step.k, g_bins_step.count);
    if (g_bins_step.k + g_bins_step.count != FPVOS_BINS_SYMS) return;
    if (g_carry == CARRY_LAST) g_carry = CARRY_SEEN;
    fpvos_track_burst(&g_track, &g_bins);
    if (g_seek_on) {
        const int right = fpvos_words_right((const volatile uint32_t *)(uintptr_t)(num + FPVOS_WORDS_AT));
        if (fpvos_seek_burst(&g_seek, g_rr_seq, &g_bins, &g_track, right) && SCHED->enable == FPVOS_SCHED_MAGIC) {
            if (!g_ul_known) {
                const uint32_t cg = SCHED->cur_gen;
                const uint32_t tx = cg ? SCHED->next_tx : SCHED->anchor_tx;
                const uint32_t fr = cg ? SCHED->next_frac : SCHED->anchor_frac;
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, tx, fr & 0xffu);
                g_ul_known = 1u;
            }
            sched_stop();
            g_muted = 1u;
        }
        if (g_carry == CARRY_REPLY && g_seek.state != FPVOS_SEEK_HAS && (g_seek.state == FPVOS_SEEK_ING || g_seek.tried)) { /* it was not there */
            g_carry = CARRY_NOT;
            fpvos_seek_reset(&g_seek, &g_bins);
        }
        if (g_seek.state != FPVOS_SEEK_HAS) return;
        if (g_muted && g_track.missed == 0u && g_track.taken == TRACK_SURE) {
            uint32_t frac, soon = g_block_lin + 2u * (uint32_t)(fpvos_track_ticks(g_bins.period) >> 8);
            if (soon >= FPVOS_SCHED_WRAP) soon -= FPVOS_SCHED_WRAP;
            const uint32_t tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, soon, &frac);
            sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
            SCHED->enable = FPVOS_SCHED_MAGIC;
            g_muted = 0u;
        }
    }
    g_bins_period = g_bins.period;
    if (g_track.missed || !g_ul_known || g_muted || (g_track.taken % TRACK_ANCHOR != 0u && g_track.taken != TRACK_SURE)) return;
    uint32_t frac, tx = fpvos_track_reply(&g_bins, g_block_lin, g_ul_after, SCHED->next_tx, &frac);
    sched_anchor(tx, fpvos_sched_anchor_word(frac, (uint32_t)fpvos_track_ticks(g_bins.period)));
}

static void iq_ring_stop(uint32_t base);

static uint32_t ring_fill_slot(uint32_t b0, uint32_t b1, uint32_t src, uint32_t ant, uint32_t end_bb28, uint32_t ddc) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    uint32_t len = 0u;
    if (g_make) {
        const uint32_t t0 = bb_now();
        const uint32_t c0 = cm7_cycles();
        while (DSP_DMEM(DSP_MB + 4u) != 0u && bb_since(t0) < DSP_JOB_MAX_BB / 9u &&
               (uint32_t)(cm7_cycles() - c0) < DSP_JOB_MAX_CYC / 9u) {
            (void)s2_dwc3_poll(&g_usb);
        }
    }
    if (ddc) {
        if (g_seek_new) {
            fpvos_seek_reset(&g_seek, &g_bins);
            g_seek_new = 0u;
        }
        g_block_lin = fpvos_sched_sub(fpvos_sched_lin(end_bb28), FPVOS_SCHED_TICKS_SF + 24u * 8u);
        if (g_carry == CARRY_PLACE) {
            g_seek.at_seq = g_rr_seq;
            g_seek.at = fpvos_track_place(g_block_lin, g_ul_after, g_carry_tx, g_carry_frac, g_bins.period);
            g_seek.step = g_seek.good;
            fpvos_seek_try(&g_seek, g_rr_seq, &g_bins, &g_track);
            g_carry = CARRY_REPLY;
            g_aside = g_halves = 0u;
            g_aside_by = 0;
        }
        if (g_bins.k == 0u && (g_tab_new || fpvos_track_retune(&g_track))) dsp_table();
        ddc = g_seek_on && g_seek.state == FPVOS_SEEK_ING ? DSP_OP_SEEK :
              fpvos_bins_next(&g_bins, g_rr_seq, &g_bins_step) ? DSP_OP_BINS : DSP_OP_RESAMPLE;
        len = ddc == DSP_OP_SEEK ? 4u * FPVOS_SEEK_WORDS : ddc != DSP_OP_BINS ? DDC_BYTES : !g_bins_step.count ? 0u :
              g_bins_words ? FPVOS_NUM_BYTES : g_bins_step.count * 2048u;
    }
    g_comb_took_bb = 0u;
    uint32_t by_dsp = (!g_comb_on || comb_block(src)) && dsp_start(src, b0 + 64u, b1, ddc, len);
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[4] = 0u;
    h[5] = IQ_RING_BASE;
    h[6] = ant;
    h[7] = RING_BLOCK / 2u;
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    if (!g_comb_on) {
        if (block_has_reply(0u, 122880u)) {
            g_lite_pwr[0] = g_lite_pwr[1] = 0u;
        } else {
            uint64_t s0 = 0u, s1 = 0u;
            uint32_t st = (RING_BLOCK / 32u) & ~7u;
            for (uint32_t k = 0u; k < 32u; k++) {
                const volatile int16_t *p = (const volatile int16_t *)(uintptr_t)(src + k * st);
                s0 += fpvos_l1c_iq16_pwr_sample(p[0], p[1]);
                s1 += fpvos_l1c_iq16_pwr_sample(p[2], p[3]);
            }
            g_lite_pwr[0] = fpvos_l1c_mean_power_iq16(s0 << 2);
            g_lite_pwr[1] = fpvos_l1c_mean_power_iq16(s1 << 2);
        }
    }
    for (uint32_t i = 0u; i < 4u; i++) {
        h[12u + i] = (i < 2u || g_comb_on == 2u) ? g_lite_pwr[i] : mb->rx_power[i];
    }
    h[8] = g_rr_ptr;
    h[9] = g_rr_bb;
    h[10] = src - IQ_RING_BASE;
    h[11] = 1u;
    uint32_t n0 = FIQ_CHUNK_BYTES - 64u, wire = 2u * FIQ_CHUNK_BYTES;
    if (by_dsp && dsp_done(src, b0 + 64u, ddc, len)) {
        if (ddc) {
            h[7] = DDC_BYTES;
            wire = FIQ_CHUNK_BYTES;
            if (ddc == DSP_OP_SEEK) {
                h[7] = 4u * FPVOS_SEEK_WORDS;
                wire = WIRE_WORDS;
                if (fpvos_seek_block(&g_seek, g_rr_seq, (const volatile uint32_t *)(uintptr_t)(b0 + 64u))) {
                    fpvos_seek_try(&g_seek, g_rr_seq, &g_bins, &g_track);
                }
            }
            if (ddc == DSP_OP_BINS) {
                h[7] = g_bins_words ? FPVOS_WORDS_END : BINS_BYTES;
                volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)(b0 + 64u + h[7]);
                w[0] = (uint32_t)g_bins_step.pos;
                w[1] = g_bins_step.k | (g_bins_step.count << 8) | (g_bins_step.burst << 16);
                w[2] = (uint32_t)g_track.table;
                w[3] = g_track.taken | (g_ul_known ? TRACK_REPLIES : 0u);
                if (g_bins_words) {
                    wire = WIRE_WORDS;
                    track_block(b0 + 64u);
                }
            }
            b1 = b0 + wire - FIQ_CHUNK_BYTES;
        }
    } else {
        g_bins.hist = 0u;
        if (g_comb_on == 1u) src += 4u * ant;
        ring_copy(b0 + 64u, src, n0);
        ring_copy(b1, src + 2u * n0, RING_BLOCK / 2u - n0);
    }
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    cm7_dmb();
    return wire;
}

/* ---- Bench: a signal of 20 or 40 MHz ----
 * The ring holds 4 ms at 22.4 MS/s and 2 ms at 44.8: the same bytes. That is more than USB takes, so: fill it once, stop it,
 * send one antenna of it in WIDE_PARTS slots, again. */
#define WIDE_RING           716800u
#define WIDE_PARTS          6u          /* 61,440 bytes of one antenna each, the last 51,200 */
#define WIDE_MARK           0x57000000u /* in the header's word 6, with the part << 8 and the antenna */
_Static_assert(WIDE_RING <= IQ_RING_LEN && WIDE_RING / 2u == (WIDE_PARTS - 1u) * 61440u + 51200u, "wide ring");
/* All four antennas, for the bench as well: the same memory whole, in WIDE_PARTS4 slots. WIDE_QUAD: 16 bit, a ring an antenna (the
 * 0x52110000 capture; 2 ms at 22.4 MS/s, 1 ms at 44.8). WIDE_PACKED: 8 bit, {I0, Q0 .. I3, Q3} a sample, through the ring as it is. */
#define WIDE_QUAD           4u
#define WIDE_PACKED         8u
#define WIDE_PARTS4         12u         /* 61,440 bytes each, the last 40,960 */
#define WIDE_DOOR2          ((uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE)
_Static_assert(WIDE_RING == (WIDE_PARTS4 - 1u) * 61440u + 40960u && WIDE_RING == 4u * DOOR2_LANE_STRIDE, "wide ring, four antennas");
static uint32_t g_ml_want, g_ml_delay_q8; /* 0: ML_DELAY_Q8 */
static int32_t  g_ml_step;                 /* 0: ML_STEP */
static uint32_t g_ml_raw_left, g_ml_raw_i, g_ml_raw_long; /* raw windows still to send; the next one's number; mode 2 */
static uint32_t g_ml_cap_lost;              /* the captures are of cycles whose bank 0 could not be read (OP_ML 0x84, a1 bit 31) */
static uint32_t g_ml_cap_left, g_ml_cap_bank, g_ml_cap_ant, g_ml_cap_i, g_ml_cap_skip;
static uint32_t g_ml_part, g_ml_way;        /* OP_ML 0x8F bits 6-7: one scale for all pairs of a burst (ml_part.h): 0 no, 1 yes, 2 by turns, a burst each; this burst's */
static uint32_t g_ml_weigh;                 /* OP_ML 0x8F bits 2-4: MLW_*, how the antennas are weighed (ml_weigh.h) */
static uint32_t g_ml_slot_next;
static uint32_t g_ml_ant;
static uint32_t g_ml_four, g_ml_cov4;     /* OP_ML 0x8F bit 0: all four antennas, a ring of 2 ms each; job 1's numbers are at ML_COV4 now */
static ml_offset g_ml_off;                  /* the antennas' own offsets, the last quiet rows' */
static uint32_t g_ml_fine;                 /* OP_ML 0x8F bit 5: the rows' place is put right from 2 samples on, not 6 */
static uint32_t g_ml_noalign;              /* OP_ML 0x8F bit 1: the rows' place is not followed */
#define ML_COV4        0xAB00u     /* dsp/moonlight/ml_dsp_build.py */
#define ML_KEEP        216u        /* 0x480..0x7DF: with four antennas the turns go on behind the offsets */
static uint32_t g_ml_rb_left, g_ml_rb_row, g_ml_rb_skip, g_ml_rb_pair;
static uint32_t g_ml_dm_q[8], g_ml_dm_n;
static uint32_t g_ml_margin;                /* OP_ML 0x88 */
static uint32_t g_ml_gain_req, g_ml_gain_new; /* OP_ML 0x89; asked for */
static uint32_t g_ml_floor0;                /* OP_ML 0x94, tests: weak pairs are measured against the fixed limit, as until 0.8.7 (the DSP's cell for the quietest pair, ml_bank.c mb_believed(), is held at 0) */
#define ML_HELD 42u                        /* 0.3 s */
static uint32_t g_ml_nobody;                /* bit 1 (bench): no cycle counts as the VTX's; with bit 0: 128 do, 128 do not, over and over */
static uint32_t g_ml_force;                 /* OP_ML 0x8E bit 0 (bench): every cycle is worked through, a VTX or not: its load without one */
static uint32_t g_ml_bank_bb;               /* OP_ML 0x8E bits 8-19 (bench): a bank job takes at least so many us (noise is given up early, a real bank is not) */
static int32_t  g_ml_later, g_ml_latered;   /* OP_ML 0x93: our calls so many samples later; done, the windows still to follow */
static uint32_t g_ml_pkts;                  /* OP_ML 0x8E bits 4-7: orders taken a turn of the main loop while decoding (0: 1) */
static uint32_t g_ml_pairs_req;             /* OP_ML 0x8D: pairs of words a bank: 8 QPSK, 16 16-QAM, else 24 (64-QAM); from the next cycle on (ml_rate()) */
static uint32_t g_ml_pairs_n, g_ml_cells_at, g_ml_desc;   /* the rate decoded now, its cells, and the rate whose places the DSP has (0: its image's own) */
#define ML_PAIRS_NOW   (g_ml_pairs_n ? g_ml_pairs_n : 24u)      /* (no .data here: 0 is 64-QAM) */
static uint32_t g_ml_skip;
static uint32_t g_ml_nochain;               /* OP_ML 0x8B a1 bit 9: no chaining of row jobs */
static uint32_t g_ml_pool;                  /* OP_ML 0x8C: passes a bank job (0: ML_POOL) */
#define ML_POOL        96u         /* three rows of twelve drowned in something else's noise need ~60, five ~75 */
/* The DSP's per-cycle state (turn table, DC and scale at 0x480..0x6FF; the rows' stored shift at 0xAA80), kept after row 0's job and put
 * back after every bank job: the decoder job spoils the bank after it (live, 2026-12-26: bank 1 failed 46/48 words after bank 0's job, 16 without it) */
static uint32_t g_ml_keep[ML_KEEP], g_ml_keep_upc, g_ml_kept, g_ml_norestore;                  /* OP_ML 0x8B: banks (bit k) not decoded */
static int32_t  g_ml_shift;                 /* OP_ML 0x8A: the row windows moved by this many samples */
static uint32_t g_ml_anew, g_ml_edge[2];    /* at 40 MHz: the place and the carrier are to be found anew; how much alike the guard's two edges were in the last cycle */
#define ML_LAG_REF     106         /* the lag at which the windows sit right without a shift (sweeps 2026-12-26: good from lag+7 to lag+23 relative to 90, best ~+15) */     /* DSP memory dumps asked for (OP_ML 0x87) */   /* readbacks still to send; the even row; cycles counted */                   /* the antennas used (OP_ML 0x85): 0 both, 1 + n antenna n alone */            /* the slot the next ml_fill() writes: idle for the whole cycle */ /* whole-bank captures still to send, which bank, antenna (2: alternating), done */
#define ML_ROWS_N      (ML_40 ? 98u : 50u)     /* rows of a burst */
static uint32_t g_ml_tries, g_ml_why, g_ml_retry_bb; /* Moonlight mode: switches tried, why the last one failed (ml_on()), when */
static uint32_t g_ml_fails, g_ml_rearm, g_ml_still;  /* failed in a row; captures set going again at once; what stood still the last time (ml_still()) */
static uint32_t g_ml_sick;                           /* bench, OP_ML 0x91 bits 8, 9: the capture of four antennas, of two, counts as one that gives nothing */
static uint32_t g_wide, g_wide_want, g_wide_part, g_wide_bb, g_wide_lpf, g_wide_four, g_wide_four_want, g_wide_at[2];

static uint32_t wide_parts(void) { return g_wide_four ? WIDE_PARTS4 : WIDE_PARTS; }
/* Bench (DUPLEX_OP_WIDE | WIDE_LOUD, a1 = gain step | power / 16 << 8): a snapshot of four antennas is kept only once one of them hears something so loud, 0.6 ms of it after that and 0.4 before;
 * or after 120 ms, whatever there is. For somebody else's short packets: a Wi-Fi beacon comes every 102.4 ms for 0.3 ms */
#define WIDE_LOUD           16u
#define WIDE_SMALL          __attribute__((noinline, minsize))
static uint32_t g_wide_loud, g_wide_hit, g_wide_hit_at, g_wide_t0;
static WIDE_SMALL uint32_t wide_level(uint32_t w) {     /* the loudest antenna's power without its offset, 32 samples in 2.9 us */
    uint32_t most = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        int32_t si = 0, sq = 0; uint32_t p = 0u;
        for (uint32_t k = 0u; k < 32u; k++) {
            const uint32_t v = REG32(IQ_RING_BASE + a * DOOR2_LANE_STRIDE + (w - 16u - 4u * k) % DOOR2_RING_WORDS * 4u);
            const int32_t i = (int16_t)(v & 0xffffu), q = (int16_t)(v >> 16);
            si += i; sq += q; p += (uint32_t)(i * i + q * q) >> 5;
        }
        si /= 32; sq /= 32;
        const uint32_t o = (uint32_t)(si * si + sq * sq);
        if (p > o && p - o > most) most = p - o;
    }
    return most;
}
/* 1: go on waiting */
static WIDE_SMALL uint32_t wide_waits(uint32_t w) {
    if (!g_wide_loud) return 0u;
    if (g_wide_hit) return w - g_wide_hit_at < 26880u;
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t t = bb_now();
    do {                                         /* 2 ms without a gap, then the main loop's turn */
        w = REG32(DOOR2_WR_CNT) - mb->door2_wr0;
        if (wide_level(w) > g_wide_loud >> 8 << 4) { g_wide_hit = 1u; g_wide_hit_at = w; return 1u; }
    } while (bb_since(t) < 2u * 122880u);
    return ++g_wide_t0 < 60u;
}

static WIDE_SMALL uint32_t wide_next(uint32_t base, uint32_t *end_bb28) {
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t parts = wide_parts();
    if (g_wide_part == parts) {
        const uint32_t rate = g_wide == 2u ? FPVOS_L1C_RATE_44M8 : FPVOS_L1C_RATE_22M4;
        const uint32_t ants = !g_wide_four ? 0x03u : g_wide_four == WIDE_QUAD ? 0x0fu | FPVOS_L1C_FLAG_DOOR2 : 0x0fu;
        if (l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, rate, ants, 0u) != FPVOS_L1C_OK) return 0u;
        if (g_wide_lpf && l1c_lite_rpc(FPVOS_L1C_CMD_SET_LPF, g_wide_lpf, 0u, 0u) != FPVOS_L1C_OK) return 0u;
        if ((g_wide_four == WIDE_QUAD) != (mb->door2_en != 0u)) return 0u; /* not the capture that was asked for */
        if (g_wide_loud) (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, 0x0fu, (g_wide_loud & 0xffu) * 0x01010101u, 0u);
        g_wide_t0 = g_wide_hit = 0u;
        g_wide_part++;
    }
    if (g_wide_part > parts && g_wide_four == WIDE_QUAD) {
        /* twice round, so that nothing of the start is left in it */
        if (REG32(DOOR2_WR_CNT) - mb->door2_wr0 < 2u * DOOR2_RING_WORDS) return 0u;
        if (wide_waits(REG32(DOOR2_WR_CNT) - mb->door2_wr0)) return 0u;
        REG32(WIDE_DOOR2 + 0xd0u) = 0u; /* as the L1C stops it: +0xd0 alone leaves it running */
        REG32(WIDE_DOOR2 + 0x24u) = 0u;
        REG32(WIDE_DOOR2 + 0xd8u) = 1u;
        REG32(WIDE_DOOR2 + 0xdcu) = 1u;
        g_wide_at[0] = REG32(DOOR2_WR_CNT) - mb->door2_wr0;
        g_wide_bb = REG32(BB_TIMER_0);
        cm7_dsb();
        cm7_isb();
        g_wide_at[1] = REG32(DOOR2_WR_CNT) - mb->door2_wr0;
        g_wide_part = 0u;
    } else if (g_wide_part > parts) {
        const uint32_t c0 = cm7_cycles();
        if ((REG32(base + 0x5cu) - IQ_RING_BASE) / (WIDE_RING / 4u) != 3u) return 0u;
        /* it goes on at its start, over the oldest samples: stop it at once */
        while ((REG32(base + 0x5cu) - IQ_RING_BASE) / (WIDE_RING / 4u) == 3u) {
            if ((uint32_t)(cm7_cycles() - c0) > 2u * DSP_JOB_MAX_CYC) return 0u;
        }
        g_wide_bb = REG32(BB_TIMER_0);
        iq_ring_stop(base);
        g_wide_at[0] = REG32(base + 0x5cu) - IQ_RING_BASE;
        cm7_dsb();
        g_wide_at[1] = REG32(base + 0x5cu) - IQ_RING_BASE;
        g_wide_part = 0u;
    }
    *end_bb28 = (g_wide_bb & 0x3ff00000u) | RING_STAMP_TICKS;
    g_rr_behind = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    return IQ_RING_BASE + g_wide_part * (g_wide_four ? 61440u : 122880u);
}

static WIDE_SMALL uint32_t wide_fill(uint32_t b0, uint32_t b1, uint32_t src, uint32_t ant, uint32_t end_bb28) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    const uint32_t n0 = FIQ_CHUNK_BYTES - 64u, len = g_wide_part + 1u < wide_parts() ? 61440u : g_wide_four ? 40960u : 51200u;
    for (uint32_t i = 0u; i < 16u; i++) h[i] = 0u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[6] = WIDE_MARK | g_wide_part++ << 8 | (g_wide_four ? g_wide_four << 2 : ant);
    h[7] = len;
    h[8] = g_wide_bb;
    h[9] = SCHED->next_tx;
    h[10] = g_wide == 2u ? 44800u : 22400u;
    const volatile struct fpvos_l1c_mbox *mb =
        (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    h[11] = mb->lpf_check[0];
    h[12] = mb->lpf_check[1];
    h[13] = mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8 | (uint32_t)mb->gain_idx[2] << 16 | (uint32_t)mb->gain_idx[3] << 24;
    h[12] = g_wide_loud ? g_wide_hit ? 0x4c4f5544u : 0u : h[12];
    h[14] = g_wide_at[0];
    h[15] = g_wide_at[1];
    if (g_wide_four) { /* as it is; a copy ends up to 64 bytes late, which the next one or the slot's end writes over */
        fast_copy32(b0 + 64u, src, n0);
        fast_copy32(b1, src + n0, len - n0);
    } else {
        src += 4u * (ant & 1u);
        ring_copy(b0 + 64u, src, n0);
        ring_copy(b1, src + 2u * n0, len - n0);
    }
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    cm7_dmb();
    return 2u * FIQ_CHUNK_BYTES;
}

static void stream_tlm(uint32_t at) {
    volatile uint32_t *tw = (volatile uint32_t *)(uintptr_t)at;
    sched_tlm(tw);
    g_dx_prof[7]++;
    for (uint32_t i = 0u; i < 8u; i++) tw[16u + i] = g_dx_prof[i];
    tw[16] = FPVOS_RATE_REPORT(g_loop.rate.target, g_loop.rate.received, g_loop.rate.requests, g_loop.policy);
    tw[17] = !g_loop.width.steps ? 0u : FPVOS_WIDTH_REPORT(g_loop.width.at[g_loop.width.step], g_loop.width.at[g_loop.width.from],
                                                            g_loop.width.waits, g_loop.width.mcs, g_loop.moves & 0xffu);
    tw[21] = (g_hurt.tried[0] & 0xffu) | (g_hurt.came[0] & 0xffu) << 8 | (g_hurt.tried[1] & 0xffu) << 16 | (g_hurt.came[1] & 0xffu) << 24;
    tw[22] = (g_hurt.took[0] & 0xffffu) | (g_hurt.took[1] & 0xffffu) << 16;
    tw[19] = g_correct_bb;          /* how long a pass of the correction takes: the jobs' ticks, */
    tw[20] = (g_correct_passes & 0xfffffu) | g_correct_jobs << 20; /* their passes and how many they were */
    tw[18] = FPVOS_KEYS_REPORT(g_loop.keys, g_loop.lost.mended, g_loop.lost.gone, g_loop.lost.spared);
    tw[24] = g_ml_tries ? g_ml_still : g_rxg_tlm[0];
    tw[25] = g_ml_tries ? g_ml_rearm : g_rxg_tlm[1];
    tw[26] = g_comb_tlm;
    tw[27] = FPVOS_SAY_REPORT(g_loop.last, g_loop.packet, g_loop.falls);
    tw[28] = g_rxg_tlm[2];
    tw[29] = g_rxg_tlm[3];
    tw[30] = g_heat.say;            /* (fpvOS has antennas 2 and 3 of its combining here) */
    tw[31] = g_ml_tries ? 0x4d4c0000u | (g_ml_tries & 0xffu) << 8 | (g_ml_why & 0xffu) : g_comb.excl; /* (no combining in ml-link) */
}

static void apply_turn_words(const volatile uint32_t *v, uint32_t nwords, uint32_t *off_bytes, uint32_t done) {
    for (uint32_t i = 0u; i < nwords; i++, *off_bytes += 4u) {
        const uint32_t k = *off_bytes / 4u;
        const uint32_t w = v[i];
        if (k >= FPVOS_ORDER_TAB) {
            const uint32_t t = FPVOS_TAB_MAPS + k - FPVOS_ORDER_TAB;
            if (g_ml_want) continue; /* the burst program may be in */
            if (!g_burst_mhz) DSP_DMEM(DSP_TAB + 4u * t) = w;
            else if (t < FPVOS_TAB_WORDS) g_burst_tab[t] = w; /* the other program has something else there */
        }
        else if (k == FPVOS_ORDER_WORDS_ON) g_bins_words = w & 1u, g_order_seek = w & FPVOS_ORDER_SEEK;
        else if (k == FPVOS_ORDER_PERIOD) g_bins_period = (int32_t)w;
        else if (k == FPVOS_ORDER_STEP && !g_order_seek) fpvos_track_start(&g_track, (int32_t)w);
        else if (k == FPVOS_ORDER_STEP && !g_seek_on) g_seek.good = (int32_t)w;
    }
    if (done) {
        g_tab_new = 1u;
        g_seek_new = g_order_seek && !g_seek_on;
        g_seek_on = g_order_seek;
    }
    cm7_dsb();
}

static void copy_u32_vol(volatile uint32_t *dst, const volatile uint32_t *src, uint32_t nbytes) {
    uint32_t nwords = nbytes >> 2;
    /* A quarter of a beacon word by word took ~0.4 ms. (Not why beacons were missed live at 16-QAM, 2026-12-28: on the bench none is, either way) */
    if (nbytes && !(nbytes & 127u) && !g_copy_slow) {
        fast_copy32((uint32_t)(uintptr_t)dst, (uint32_t)(uintptr_t)src, nbytes);
        return;
    }
    for (uint32_t i = 0u; i < nwords; i++) dst[i] = src[i];
}

/* Non-blocking DWC3 EP1 OUT duplex poll.
 * Supports atomic single-URB [16 B hdr | payload] framing (immune to short-after-long
 * length corruption) as well as legacy 2-URB [16 B hdr] + [payload] transfers. */
/* The change itself takes ~3 ms, and the next burst is prepared some 100 us ahead: not later than 4.5 ms before it */
#define HOP_NEEDS_BB   552960u
static void hop_turn(void) {
    if (g_hop_seq) { (void)hop_over(); return; }
    if ((int16_t)((SCHED->consume_seq & 0xffffu) - g_hop_after) < 0) return;
    const uint32_t left = fpvos_sched_sub(SCHED->next_tx, bb_now());
    if (SCHED->enable == FPVOS_SCHED_MAGIC && left < HOP_NEEDS_BB) return;
    const uint32_t nf = g_hop;
    g_hop = 0u;
    g_hop_seq = l1c_lite_post(FPVOS_L1C_CMD_HOP, nf, 0u, 0u);
}

static uint32_t duplex_poll(uint32_t max_pkts) {
    uint32_t handled = 0u, moved = 0u;
    (void)s2_dwc3_poll(&g_usb);
    if (g_hop | g_hop_seq) hop_turn();
    const uint32_t making = g_burst_mhz ? 0u : reply_step(); /* else burst_poll() does */
    if (g_duplex_end || g_dx_next_cmd || !g_usb.configured) return making;

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);

        /* 1. Retry a WRITE held because its TX slot was still PLAYING */
        if (g_dx_hold) {
            int ok = (g_dx_hold_len <= DUPLEX_MAX_CHUNK) ? sched_slot_write_chk(g_dx_hold_addr, g_dx_hold_len, 0u) : 0;
            if (ok == 2) break;
            if (g_dx_hold_inline) {
                if (ok == 1) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_hold_addr,
                                 (const volatile uint32_t *)(uintptr_t)(g_usb.dma->bulk_rx_buf + 16u),
                                 g_dx_hold_len);
                    cm7_dsb();
                    g_duplex_writes++;
                    moved = 1u;
                } else {
                    g_duplex_rejects++;
                }
                g_dx_hold = g_dx_hold_inline = 0u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                continue;
            } else {
                g_dx_hold = 0u;
                g_dx_addr = g_dx_hold_addr;
                g_dx_left = g_dx_hold_len;
                g_dx_sink = (ok == 1) ? 0u : 1u;
                if (g_dx_sink) g_duplex_rejects++;
                uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
            }
        }

        /* 2. Continue receiving a legacy 2-URB split payload */
        if (g_dx_left) {
            if (!g_usb.ep1_out_done) {
                if (!g_usb.ep1_out_busy) {
                    uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
                }
                break;
            }
            g_usb.ep1_out_done = 0u;
            uint32_t n = g_usb.ep1_out_len;
            if (n > g_dx_left) n = g_dx_left;
            if (n > 0u) {
                if (g_dx_sink == 0u) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_addr,
                                 (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf, n);
                    cm7_dsb();
                    g_dx_addr += n;
                } else if (g_dx_sink == 3u) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_dx_addr,
                                 (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf, n);
                    g_dx_addr += n;
                    if (g_dx_left == n) (void)fpvos_loop_order(&g_loop, g_say);
                } else if (g_dx_sink == 2u) {
                    apply_turn_words((const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf,
                                     n >> 2, &g_dx_addr, g_dx_left == n);
                }
                g_dx_left -= n;
                moved = 1u;
                if (g_dx_left == 0u && g_dx_sink == 0u) g_duplex_writes++;
            }
            uint32_t next_arm = g_dx_left ? (g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left) : DUPLEX_RX_ARM;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, next_arm);
            continue;
        }

        if (handled >= max_pkts) break;

        /* 3. Process next arrived EP1 OUT packet (non-blocking) */
        if (!g_usb.ep1_out_done) {
            if (!g_usb.ep1_out_busy) (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            break;
        }

        uint32_t rxlen = g_usb.ep1_out_len;
        if (rxlen < sizeof(struct fpvs_req)) {
            g_usb.ep1_out_done = 0u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            continue;
        }

        struct fpvs_req h;
        const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
        h.magic = rw[0];
        h.cmd   = rw[1];
        h.a0    = rw[2];
        h.a1    = rw[3];

        /* Preserve an early non-stream FPVS command intact for the main command loop */
        if (h.magic == FPVS_MAGIC) {
            g_dx_next_cmd = 1u;
            break;
        }

        g_usb.ep1_out_done = 0u;
        if (h.magic != DUPLEX_MAGIC) {
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            continue;
        }

        handled++;
        sched_hb();
        uint32_t inline_len = rxlen - (uint32_t)sizeof(struct fpvs_req);
        const volatile uint32_t *inline_w = rw + 4u;

        if (h.cmd == DUPLEX_OP_WRITE) {
            if (h.a1 > 0u && h.a1 <= DUPLEX_MAX_CHUNK && inline_len >= h.a1) {
                int ok = sched_slot_write_chk(h.a0, h.a1, 0u);
                if (ok == 2) {
                    /* Hold packet in dma->bulk_rx_buf; DWC3 hardware flow-controls host cleanly */
                    g_dx_hold        = 1u;
                    g_dx_hold_inline = 1u;
                    g_dx_hold_addr   = h.a0;
                    g_dx_hold_len    = h.a1;
                    break;
                }
                if (ok == 1) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)h.a0, inline_w, h.a1);
                    cm7_dsb();
                    g_duplex_writes++;
                    moved = 1u;
                } else {
                    g_duplex_rejects++;
                }
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            } else {
                int ok = (h.a1 <= DUPLEX_MAX_CHUNK) ? sched_slot_write_chk(h.a0, h.a1, 0u) : 0;
                if (ok == 2) {
                    g_dx_hold        = 1u;
                    g_dx_hold_inline = 0u;
                    g_dx_hold_addr   = h.a0;
                    g_dx_hold_len    = h.a1;
                    break;
                }
                g_dx_addr = h.a0;
                g_dx_left = (h.a1 < (1u << 20)) ? h.a1 : (1u << 20);
                g_dx_sink = (ok == 1) ? 0u : 1u;
                if (g_dx_sink) g_duplex_rejects++;
                uint32_t arm = g_dx_left > DUPLEX_MAX_CHUNK ? DUPLEX_MAX_CHUNK : g_dx_left;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, arm);
            }
        } else if (h.cmd == DUPLEX_OP_READY) {
            if (sched_set_ready(h.a0, h.a1) != 0) g_duplex_rejects++;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_SAY) {
            g_say = h.a0;
            if (h.a1 == sizeof g_loop.in) {
                if (inline_len >= sizeof g_loop.in) {
                    copy_u32_vol((volatile uint32_t *)(uintptr_t)g_loop.in, inline_w, (uint32_t)sizeof g_loop.in);
                    (void)fpvos_loop_order(&g_loop, g_say);
                    moved = 1u;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                } else {
                    g_dx_addr = (uint32_t)(uintptr_t)g_loop.in;
                    g_dx_left = h.a1;
                    g_dx_sink = 3u;
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, h.a1);
                }
            } else {
                (void)fpvos_loop_order(&g_loop, g_say);
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            }
        } else if (h.cmd == DUPLEX_OP_ANCHOR) {
            sched_anchor(h.a0, h.a1);
            if (g_bins_words && g_bins.on && g_track.taken >= TRACK_SURE) {
                g_ul_after = fpvos_track_reply_after(&g_bins, g_block_lin, h.a0, h.a1 & 0xffu);
                g_ul_known = 1u;
            }
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_RXGAIN) {
            g_rxg_fix = h.a1;
            g_bench = h.a0;
            g_rxg_due = 1u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_TURN && h.a1 == 4u * FPVOS_ORDER_WORDS && g_dsp_state == DSP_RUNS) {
            if (inline_len >= h.a1) {
                uint32_t off = 0u;
                apply_turn_words(inline_w, FPVOS_ORDER_WORDS, &off, 1u);
                moved = 1u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            } else {
                g_dx_addr = 0u;
                g_dx_left = h.a1;
                g_dx_sink = 2u;
                (void)s2_dwc3_bulk_rx_arm(&g_usb, h.a1);
            }
        } else if (h.cmd == DUPLEX_OP_BINS && !g_seek_on) {
            fpvos_bins_order(&g_bins, h.a0, (int32_t)h.a1, g_bins_period);
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_ML) {
            if (h.a0 == 0x80u) {
                g_ml_step = (int32_t)h.a1;
            } else if (h.a0 == 0x8fu) {             /* before the mode */
                g_ml_four = h.a1 & 1u;
                g_ml_noalign = h.a1 >> 1 & 1u;
                g_ml_weigh = h.a1 >> 2 & 7u;
                g_ml_fine = h.a1 >> 5 & 1u;
                g_ml_part = h.a1 >> 6 & 3u;
            } else if (h.a0 == 0x8eu) {
                g_ml_force = h.a1 & 1u; g_ml_nobody = h.a1 >> 1 & 1u;
                g_copy_slow = h.a1 >> 2 & 1u;
                g_ml_bank_bb = (h.a1 >> 8 & 0xfffu) * 123u;
                g_ml_pkts = h.a1 >> 4 & 15u;
            } else if (h.a0 == 0x91u) {
                g_ring_hurt = h.a1 & 0xffu; g_ml_sick = h.a1 >> 8 & 3u;
            } else if (h.a0 == 0x90u) {
                g_ml_wide_req = h.a1 & 7u;
            } else if (h.a0 == 0x92u) {             /* another channel within the stream: a1 = nf | the first beacon that belongs there (its number's low half) << 16 */
                if (is_valid_nf(h.a1 & 0xffffu) && !g_hop_seq) { g_hop = h.a1 & 0xffffu; g_hop_after = h.a1 >> 16; }
            } else if (h.a0 == 0x94u) {
                g_ml_floor0 = h.a1 & 1u;
            } else if (h.a0 == 0x93u) {             /* our calls a1 samples (44.8 MS/s; 20 MHz: 22.4) later from the next one on (mlx_retime()) */
                if (!g_ml_later) g_ml_later = (int32_t)h.a1 > 400 ? 400 : (int32_t)h.a1 < -400 ? -400 : (int32_t)h.a1;
            } else if (h.a0 == 0x8du) {
                g_ml_pairs_req = h.a1 == 8u || h.a1 == 16u ? h.a1 : 24u;
            } else if (h.a0 == 0x8cu) {
                g_ml_pool = h.a1 > 255u ? 255u : h.a1;
            } else if (h.a0 == 0x8bu) {
                g_ml_skip = h.a1 & 0xfu;
                g_ml_norestore = h.a1 >> 8 & 1u;   /* (bit 8: no putting back, as before) */
                g_ml_nochain = h.a1 >> 9 & 1u;     /* (bit 9: no chaining of row jobs) */
            } else if (h.a0 == 0x8au) {
                g_ml_shift = (int32_t)h.a1 > 2000 ? 2000 : (int32_t)h.a1 < -2000 ? -2000 : (int32_t)h.a1;
                g_ml_anew = 1u;
            } else if (h.a0 == 0x89u) {             /* the receiver's gain steps, set at the next cycle's end: a1 = ant 0 | ant 1 << 8 (0..43, 2 dB a step from +45) */
                g_ml_gain_req = h.a1; g_ml_gain_new = 1u;     /* (bit 31: the radio core's own control goes on from there. Until 0.8.7 it was set always) */ /* (| ant 2 << 16 | ant 3 << 24; 0: as they are) */
            } else if (h.a0 == 0x88u) {             /* extra samples to wait before a row is taken (its window's end may not have reached the DSP yet) */
                g_ml_margin = h.a1 < 20000u ? h.a1 : 20000u;
            } else if (h.a0 == 0x87u) {             /* a DSP memory dump: a1 = address / 128 | length / 128 << 16 (<= 53,248 B) */
                if (g_ml_dm_n < 8u) g_ml_dm_q[g_ml_dm_n++] = h.a1;
            } else if (h.a0 == 0x86u) {
                g_ml_rb_left = h.a1 & 0xffffu;
                g_ml_rb_row = (h.a1 >> 16 & 0x3fu) & ~1u;
                g_ml_rb_pair = h.a1 >> 31;     /* 1: the pair stage (antenna 0's windows, the pair job's output) */
            } else if (h.a0 == 0x85u) {
                g_ml_ant = (h.a1 & 3u) < 2u ? (h.a1 & 3u) + 1u : 0u;   /* a1 0 / 1: that antenna alone; 2: both, weighted (fpvOS's comb) */
            } else if (h.a0 == 0x84u) {
                g_ml_cap_left = h.a1 & 0xffffu;
                g_ml_cap_lost = h.a1 >> 30;        /* 2: whole bursts that could not be read; 1: banks with words wrong (one cycle in 4 is looked at) */
                g_ml_cap_bank = (h.a1 >> 16 & 0xffu) % 4u;
                g_ml_cap_ant = h.a1 >> 24 & 7u;    /* 4: the four antennas by turns, a row each */
                g_ml_cap_i = 0u;
            } else if (h.a0 == 0x82u || h.a0 == 0x83u) {
                g_ml_raw_long = h.a0 == 0x83u;
                g_ml_raw_left = h.a1 * (g_ml_raw_long ? 8u : 60u); /* ML_RAW_LONG_N, ML_RAW_N */
                g_ml_raw_i = 0u;
            } else {
                g_ml_want = h.a0 & 7u;
                if (h.a1) g_ml_delay_q8 = h.a1;
            }
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_WIDE) {
            if (h.a0 & FPVOS_BURST_ORDER_SHIFT) {
                BURST_SHIFT(h.a0 & 0xffu) = h.a1;
            } else {
                g_wide_want = (h.a0 & 3u) <= 2u ? h.a0 & 3u : 0u;
                g_wide_four_want = h.a0 & WIDE_QUAD ? WIDE_QUAD : h.a0 & WIDE_PACKED ? WIDE_PACKED : 0u;
                g_wide_loud = h.a0 & WIDE_LOUD ? h.a1 : 0u;
                g_wide_lpf = h.a0 & 0x700u ? ((h.a0 >> 8 & 3u) == 1u ? FPVOS_L1C_LPF_MULT_40M : (h.a0 >> 8 & 3u) == 2u ? 0x12400u : FPVOS_L1C_LPF_MULT_33M) | (h.a0 & 0x400u ? FPVOS_L1C_LPF_ADC_OPEN : 0u) : g_wide_loud ? 0u : h.a1;   /* (bench: the filter 40, 36, 33 MHz wide; bit 10: the converter's own left out) */
            }
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        } else if (h.cmd == DUPLEX_OP_END) {
            g_duplex_end = 1u;
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            break;
        } else {
            /* DUPLEX_OP_HB or unknown: heartbeat already fed, re-arm */
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        }
    }
    return handled + moved + making;
}

static int usb_tx_wait_duplex(uint32_t timeout_ms, uint32_t duplex) {
    uint32_t t0 = ap_now_ms();
    while (g_usb.ep1_in_busy && g_usb.configured) {
        (void)s2_dwc3_poll(&g_usb);
        if (duplex) (void)duplex_poll(4u);
        if ((uint32_t)(ap_now_ms() - t0) >= timeout_ms) {
            s2_dwc3_bulk_tx_abort(&g_usb);
            return -1;
        }
    }
    return g_usb.configured ? 0 : -1;
}

/* ---- RXDFE IQ dump ring control ---- */
static void iq_ring_stop(uint32_t base) {
    REG32(base + 0x38u) = 1u;
    cm7_dsb();
    cm7_isb();
}

static void ring_begin(uint32_t ant) {
    for (uint32_t i = 0u; i < RING_BLOCKS_MAX; i++) g_rr_sf[i] = 0u;
    g_rr_rd = 0u;
    g_comb_on = (g_rr_fast && g_dsp_state == DSP_RUNS) ? g_comb_want : 0u;
    g_comb_tlm = g_comb_tlm2 = 0u;
    fpvos_comb_init_n(&g_comb, g_comb_on == 2u ? 4u : 2u, ant);
    uint32_t want_mask = g_comb_on == 2u ? 0x0fu : 0x03u;
    uint32_t want_rate = g_rr_fast ? FPVOS_L1C_RATE_11M2 : FPVOS_L1C_RATE_15M36;
    uint32_t want_flags = (want_mask == 0x0fu && want_rate == FPVOS_L1C_RATE_11M2)
                        ? FPVOS_L1C_FLAG_DOOR2 : 0u;
    if (g_rate_seq) (void)l1c_lite_wait(g_rate_seq); /* burst_off() has told it already */
    else (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, want_rate, want_mask | want_flags, 0u);
    g_rate_seq = 0u;
    volatile struct fpvos_l1c_mbox *mb = (volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    g_d2_on = mb->door2_en ? 1u : 0u;
    g_d2_have_lin = 0u;
    if (g_d2_on) {
        g_d2_wr0 = mb->door2_wr0;
        uint32_t el = REG32(DOOR2_WR_CNT) - g_d2_wr0;
        g_d2_rd_samps = (el / DOOR2_BLK_SAMPS) * DOOR2_BLK_SAMPS;
        g_rr_rd = (el / DOOR2_BLK_SAMPS) % DOOR2_BLOCKS;
    }
}

/* Bench: the capture just set going stops, as one that never started */
static void ring_hurt(uint32_t base) {
    if (g_ring_hurt == 0u) return;
    g_ring_hurt--;
    if (g_d2_on) {
        REG32(DOOR2_WR_CNT - 0xe4u + 0xd0u) = 0u;
        REG32(DOOR2_WR_CNT - 0xe4u + 0x24u) = 0u;
        cm7_dsb();
    } else iq_ring_stop(base);
}

/* ---- Links of 10, 20 and 40 MHz: the DSP's other program (fpvos_burst.h), burst by burst (fpvos_wide.h) ---- */
#define BURST_DSP(o)        DSP_DMEM(o)
#define BURST_SLOTS         8u
#define BURST_OUT(i)        ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE + (i) % BURST_SLOTS * FPVOS_BURST_SLOT)
#define BURST_JOB_MAX_BB    491520u     /* 4 ms: the DSP is gone */
#define BURST_TELL_BB       614400u     /* 5 ms: say something at least that often */
#define BURST_LOST_BB       61440000u   /* 500 ms without a burst: back to 5 MHz. The air unit is there after 1 s without replies */
#define BURST_GAP_BB        122880000u  /* 1 s if there has been a link at this width: burst_gap() */
#define BURST_GAP_N         4u          /* so many bursts stay away: a gap */
#define BURST_GAP_SEEK_BB   2211840u    /* 18 ms, three cycles: a search in it */
#define BURST_ONLY5         3u          /* so many bursts of 5 MHz: the air unit is there */
#define BURST_TRY_BB        14745600u   /* 120 ms: the air unit has not changed over, or not back */
#define BURST_FILLS_BB      36864u      /* 300 us: the ring runs */
#define BURST_LOOKS_BB      30720u      /* 250 us, one look after the other: what is between two is how far off the place can be */
#define BURST_OFF           (16 * 12)   /* 12 samples */
#define BURST_ASIDES        6u
#define BURST_HOP           4096u       /* samples */
#define BURST_AHEAD_BB      30720u      /* 250 us ahead of symbol 0: the noise is measured there */
#define BURST_PASS_US       20          /* a pass of the error correction with its check: 17.6 as the bridge sees a job of two pairs (20 s at
                                         * 40 MHz, MCS 6 and 8, 2026-12-25: 23.9 us + 17.6 a pass, the log's "correction jobs") */
#define BURST_PAIR_US       12          /* a pair without any: 12.0 there */
#define BURST_SWAY_HEAD     76695       /* 400 Hz at 20 MHz */
#define BURST_SWAY          7670        /* 40 Hz: less is not worth new turns */
#define BURST_HALF_US       500         /* the second half's symbols */
#define BURST_FOLLOW_US     110         /* so much more if the channel follows the pilots */
#define BURST_NEAR_US       55          /* and for each FPVOS_BEND_NEAR at MCS 6, 8 and 10: 12,100 packets a symbol with 4, 16,000 with 6 */
enum { BURST_FIND, BURST_TOP, BURST_EDGE, BURST_QUIET, BURST_HEAD, BURST_SYMBOLS, BURST_PAIRS };
enum { BURST_NOTHING, BURST_MEASURE, BURST_WINDOWS, BURST_CORRECT };
static struct {
    fpvos_wide_track t;
    uint32_t state, job, job_bb, k, count, half, pair, made, sent;
    uint32_t place, lag;                /* of sample 0 in the ring; how many samples a sample may be late there */
    uint32_t keep, kk;                  /* burst_keeps(). 1: the second half's samples are being kept, kk is the next symbol; 2: they are */
    uint32_t ants, ring;                /* 2: one ring of FPVOS_WIDE_RING samples of both; 4: a ring of DOOR2_RING_WORDS for each (16 bits all) */
    uint32_t after;                     /* reply after burst, ticks */
    uint32_t x, low, high;              /* samples: measured last; the edge is between these two */
    uint32_t quiet_p, high_p, burst_p;  /* power there, and in the last burst */
    int32_t  quiet_sum[2u * FPVOS_BURST_ANTS_MOST];
    uint32_t gain_seq;                  /* the L1C has new gains to set: the command's number */
    fpvos_comb_cov cov, quiet;
    uint32_t heard_bb, told_bb, silent; /* the last burst of the air unit's; the last slot; ms / 1024 since the first of these, counted on */
    uint32_t anchored; /* the replies: 1: by the old width's clock; 2: by the bursts */
    uint32_t says, gone;                /* so often the air unit has said that it goes; its last burst here is over */
    uint32_t carried, aside;            /* the first burst's place is the old clock's too (2: put right by its symbol 0); tries next to it */
    int32_t  aside_by;                  /* how far from the place they are by now */
    uint32_t halves;                    /* it was so many half symbols too early: fpvos_wide_half() */
    uint32_t finds, overruns, longest, seen_rate;
    fpvos_wide_track old;               /* a gap: the place it had */
    int32_t  good;                      /* the carrier while bursts came: a search begins with it */
    uint32_t tries;                     /* searches since */
    uint32_t gap, gap_bb, only5;        /* 0: none, else which part of it, since when; bursts of 5 MHz in it */
    uint32_t gap_down[FPVOS_BURST_ANTS_MOST]; /* the gain before it */
    fpvos_again again;                  /* a burst that is to come again */
    uint32_t unread;                    /* a half of this one was wrong */
    fpvos_sway sway;                    /* the carrier within the burst */
    int32_t  turned;                    /* what the DSP turns by now */
    fpvos_bend bend;                    /* the air unit's amplifier. Stays from width to width */
    uint32_t swayed, again_head, times; /* its header showed it; the header is read for the second time; the samples' shift */
    uint32_t was, was_bb;               /* the width before this one while no burst has shown that the air unit is here; since when */
} g_b;

static uint32_t burst_now(void) { return fpvos_wide_time(&g_b.t.s, bb_now()) / 16u; }
static uint32_t burst_taken(void) { return g_b.t.taken; }
/* a - b in samples, the shorter way round */
static int32_t burst_from(uint32_t a, uint32_t b) { return fpvos_wide_from(&g_b.t.s, a * 16u, b * 16u) / 16; }
static uint32_t burst_add(uint32_t a, int32_t b) { return fpvos_wide_add(&g_b.t.s, a * 16u, b * 16) / 16u; }
static int burst_there(uint32_t last) { return burst_from(burst_now(), last) >= (int32_t)g_b.lag; }

static void burst_job(uint32_t kind, uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3) {
    BURST_DSP(DSP_MB + 0x08u) = a0;
    BURST_DSP(DSP_MB + 0x0cu) = a1;
    BURST_DSP(DSP_MB + 0x10u) = a2;
    BURST_DSP(DSP_MB + 0x14u) = a3;
    cm7_dsb();
    BURST_DSP(DSP_MB + 0x04u) = op;
    cm7_dsb();
    g_b.job = kind;
    g_b.job_bb = bb_now();
}
/* With four antennas the addresses are antenna 0's: FPVOS_BURST_AT_QUAD */
static uint32_t burst_bytes(void) { return g_b.ring * (g_b.ants == 4u ? 4u : 8u); }
static uint32_t burst_ring(uint32_t x) { return IQ_RING_BASE + (x + g_b.place) % g_b.ring * (g_b.ants == 4u ? 4u : 8u); }
static uint32_t burst_mask(void) { return g_b.ants == 4u ? 0x0fu : 0x03u; }
/* The ring is shorter than a burst (four antennas: 2 ms against 2.6 at 20 MHz, 1 ms against 1.3 at 40 MHz). The first half's code words
 * had to be done before it went over symbol 15: at 40 MHz that left them a third of the passes (tried with two antennas and that
 * little: 1 word in 100 wrong at MCS 10 in place of 1 in 5,000), and at 20 MHz a weak signal's long jobs let it go over (14 bursts
 * lost in 2 minutes). So the DSP only keeps the second half's samples, turned and added up, as they come, corrects the first half
 * and goes on from what it kept. */
static uint32_t burst_keeps(void) { return g_b.ants == 4u && g_b.ring < FPVOS_WIDE_SYMS * g_b.t.s.symbol; }
static void burst_measure(uint32_t x) {
    g_b.x = x & ~7u;
    burst_job(BURST_MEASURE, 1u, burst_ring(g_b.x), 0u, IQ_RING_BASE + burst_bytes(), burst_bytes());
}

/* Where the ring is against the radio's clock. The DMA writes in pieces: the least late look counts. */
static int burst_clock(uint32_t base) {
    uint32_t first = 0u;
    int32_t least = 0, most = 0;
    for (const uint32_t t0 = bb_now(); bb_since(t0) < BURST_FILLS_BB;) (void)s2_dwc3_poll(&g_usb);
    const uint32_t looks = bb_now();
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t four = g_b.ants == 4u, ring = g_b.ring, wr0 = mb->door2_wr0;
    for (uint32_t n = 0u; n < 64u || bb_since(looks) < BURST_LOOKS_BB; n++) {
        /* (four: the capture counts its samples since it began, 16 at a time, and writes from its rings' starts on) */
        const uint32_t c0 = four ? REG32(DOOR2_WR_CNT) - wr0 : REG32(base + 0x5cu), now = burst_now(), off = four ? c0 % ring : (c0 - IQ_RING_BASE) / 8u;
        if (off >= ring) return -1;
        const uint32_t p = (off + ring - now % ring) % ring;
        if (n == 0u) first = p;
        int32_t d = (int32_t)((p + ring - first) % ring);
        if (d >= (int32_t)ring / 2) d -= (int32_t)ring;
        if (d > most) most = d;
        if (d < least) least = d;
        if (n % 32u == 31u) (void)s2_dwc3_poll(&g_usb);
    }
    g_b.place = (first + ring + (uint32_t)(most + 1)) % ring & ~7u;
    g_b.lag = (uint32_t)(most - least) + (four ? 128u : 64u);
    return g_b.lag < 4096u ? 0 : -1;
}

static void burst_find(void) {
    g_b.state = BURST_FIND;
    g_b.high_p = g_b.quiet_p = 0u;
    g_b.low = g_b.x = burst_add(burst_now(), -(int32_t)(g_b.lag + FPVOS_WIDE_TAKEN)) & ~7u;
    g_b.finds++;
    g_b.t.step = fpvos_wide_try(&g_b.t.s, g_b.good, g_b.tries++);
    g_b.anchored = g_b.carried = g_b.says = g_b.gone = 0u;
    sched_stop();
}

/* Bursts stay away that came before. That can be the signal, which comes back at the old place, or the air unit has moved, or has no link
 * any more; it drops that after 1 s without a reply. So by turns: a search, in which the replies are off, as they would be found; and
 * the old place with replies. (Until 2026-12-25: 60 bursts there, then only the search: 0.4 and 1.4 s without a picture) */
static void burst_anchor(void);
static void burst_track_copy(fpvos_wide_track *to, const fpvos_wide_track *from) { /* (there is no memcpy() here) */
    const volatile uint32_t *f = (const volatile uint32_t *)from;
    volatile uint32_t *t = (volatile uint32_t *)to;
    for (uint32_t i = 0u; i < sizeof *to / 4u; i++) t[i] = f[i];
}
static void burst_gap(void) {
    if (g_b.gap == 0u) {
        burst_track_copy(&g_b.old, &g_b.t);
        g_b.only5 = 0u;
        for (uint32_t a = 0u; a < g_b.ants; a++) g_b.gap_down[a] = g_rxg[a].down;
    }
    g_b.gap++;
    g_b.gap_bb = bb_now();
    if (g_b.gap & 1u) {
        burst_find();
        return;
    }
    for (uint32_t n = 0u; n < 200u && fpvos_wide_from(&g_b.t.s, g_b.old.at, 16u * burst_now()) < fpvos_wide_us(&g_b.t.s, 500); n++) fpvos_wide_next(&g_b.old, 0);
    burst_track_copy(&g_b.t, &g_b.old);
    g_b.t.missed = BURST_GAP_N - 3u + 1u; /* three more; not 1: burst_sure() */
    g_b.t.step = fpvos_wide_try(&g_b.t.s, g_b.good, g_b.t.missed); /* one with each carrier: burst_next() */
    g_b.state = BURST_QUIET;
    burst_anchor();
    g_b.anchored = 1u;
}

/* As burst_find(), but the place of the next burst that can still be had follows from the replies' clock */
static void burst_carry(uint32_t from, uint32_t tx, uint32_t frac) {
    tx = fpvos_wide_carry(from, g_burst_mhz, tx, &frac, bb_now(), g_b.after + BURST_AHEAD_BB);
    fpvos_wide_start(&g_b.t, fpvos_wide_time(&g_b.t.s, fpvos_sched_sub(tx, g_b.after)), g_b.t.step);
    SCHED->period_q8 = g_b.t.s.period_q8;
    g_b.high_p = g_b.quiet_p = g_b.burst_p = 0u;
    g_b.anchored = g_b.aside = g_b.halves = g_b.says = g_b.gone = 0u;
    g_b.aside_by = 0;
    g_b.carried = 1u;
    g_b.state = BURST_QUIET;
}

/* Is it known which was the first burst after a change? The one that is due, or the one that has just been missed. */
static uint32_t burst_sure(void) { return g_b.gone || (g_b.t.missed == 1u && g_b.t.taken >= FPVOS_WIDE_SURE); }
/* Its reply's time, by the old clock */
static uint32_t burst_reply_first(uint32_t *frac) {
    fpvos_wide_track t = g_b.t;
    if (!g_b.gone) t.at = fpvos_wide_add(&t.s, t.at, -(int32_t)t.period);
    return fpvos_wide_reply(&t, g_b.after, frac);
}

/* The next slot that is made, to the host. The USB has to be free. */
static int burst_send(void) {
    const uint32_t b = BURST_OUT(g_b.sent);
    stream_tlm(b + FPVOS_BURST_SLOT_TLM);
    cm7_dsb();
    if (s2_dwc3_bulk_tx_start_zlp(&g_usb, b, FPVOS_BURST_SLOT, 1) != 0) {
        g_stream_tx_err++;
        return -1;
    }
    g_b.sent++;
    g_stream_tx_ok++;
    return 0;
}

/* Back to 5 MHz: the first program, its table, and the search, which starts the replies again */
static void burst_off(uint32_t base, uint32_t ant) {
    const uint32_t from = g_burst_mhz, sure = burst_sure() && (g_burst_go & FPVOS_BURST_ORDER_LEAVE);
    uint32_t frac = 0u, tx = sure ? burst_reply_first(&frac) : 0u;
    const int32_t narrow = sure ? fpvos_wide_narrow(&g_b.t.s, g_b.t.step) : g_track.step;
    if (g_b.gain_seq) { /* the mailbox takes one at a time */
        (void)l1c_lite_wait(g_b.gain_seq);
        g_b.gain_seq = 0u;
        g_rxg_due = 1u;
    }
    sched_stop();
    g_make = 0u;
    /* It has to be done with its job to take the next. And if it must be reset after all: with its DMA under way it takes the bus with it,
     * and us (tried: 400 resets while it is idle do no harm) */
    while (BURST_DSP(DSP_MB + 4u) != 0u && bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) (void)s2_dwc3_poll(&g_usb);
    /* What is left of the last burst goes out by the way: nobody asks for it afterwards */
    for (const uint32_t t0 = bb_now(); g_usb.configured && g_b.sent != g_b.made && bb_since(t0) < FPVOS_SCHED_TICKS_SF;) {
        if (!g_usb.ep1_in_busy && burst_send() != 0) break;
        (void)s2_dwc3_poll(&g_usb);
    }
    iq_ring_stop(base);
    if (g_comb_want != 2u && g_rr_fast) g_rate_seq = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, FPVOS_L1C_RATE_11M2, 0x03u, 0u); /* at the same time as: */
    g_burst_mhz = g_burst_go = g_b.gone = 0u;
    if (BURST_DSP(DSP_MB + 4u) != 0u) g_dsp_state = DSP_FAILED;
    dsp_other(DSP_MB_MAGIC);
    if (g_dsp_state != DSP_RUNS) {
        g_dsp_tries = 1u;
        do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 4u);
    }
    if (g_dsp_state == DSP_RUNS) for (uint32_t i = 0u; i < FPVOS_TAB_WORDS; i++) DSP_DMEM(DSP_TAB + 4u * i) = g_burst_tab[i];
    cm7_dsb();
    SCHED->period_q8 = (uint32_t)fpvos_track_ticks(g_bins.period); /* sched_anchor() only takes one like it */
    g_muted = 1u;
    g_seek_new = g_tab_new = 1u;
    g_seek.good = narrow;
    g_carry = CARRY_NOT;
    ring_begin(ant);
    g_rr_seq += 16u;
    if (sure) {
        g_carry_tx = fpvos_wide_carry(from, 5u, tx, &frac, bb_now(), 0u);
        g_carry_frac = frac;
        g_carry = CARRY_PLACE;
    }
}

static uint32_t burst_wanted(void) {
    if (g_carry == CARRY_SEEN && !(g_burst_go & FPVOS_BURST_ORDER)) g_carry = CARRY_REPLY; /* it is not to go after all: the replies go on */
    if (g_burst_mhz || (g_burst_go & (FPVOS_BURST_ORDER | FPVOS_BURST_ORDER_LEAVE)) != FPVOS_BURST_ORDER || !g_seek_on || !g_ul_known || g_muted || g_make || g_dsp_state != DSP_RUNS ||
        DSP_DMEM(DSP_MB + 4u) != 0u) return 0u;
    return g_carry == CARRY_SEEN || ((g_burst_go & FPVOS_BURST_ORDER_NOW) && g_track.taken >= TRACK_SURE) || g_track.missed >= 2u;
}

static uint32_t burst_rate(uint32_t mhz) { return mhz == 40u ? FPVOS_L1C_RATE_44M8 : mhz == 20u ? FPVOS_L1C_RATE_22M4 : FPVOS_L1C_RATE_11M2; }
/* (its window begins 16 samples of 5.6 MS/s after the burst) */
static uint32_t burst_after(uint32_t mhz) { return (uint32_t)((g_ul_after >> 8) + 351 + (int32_t)BURST_SHIFT(mhz)); }

/* Two antennas in the ring as it is, or four in the capture that has a ring for each */
static void burst_ants(uint32_t ants) {
    g_b.ants = ants;
    g_b.ring = ants == 4u ? DOOR2_RING_WORDS : FPVOS_WIDE_RING;
}
static uint32_t burst_capture(void) { return g_b.ants == 4u ? 0x0fu | FPVOS_L1C_FLAG_DOOR2 : 0x03u; }
/* No antenna's samples lie further on than the others' on a link (tried live at 20 and 40 MHz: any offset takes the antenna's weight
 * away. The bench's recorder saw antenna 0 a sample late at 22.4 MS/s: its own doing.) */
static void burst_lanes(void) {
    for (uint32_t a = 0u; a < FPVOS_BURST_ANTS_MOST; a++) BURST_DSP(FPVOS_BURST_AT_LANES + 4u * a) = 0u;
}
static uint32_t burst_captures(void) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    return (g_b.ants == 4u) == (mb->door2_en != 0u);
}

static void burst_on(uint32_t base, uint32_t ant) {
    const uint32_t mhz = g_burst_go & 0xffu, seen = g_carry == CARRY_SEEN;
    g_carry = CARRY_NOT;
    if (fpvos_wide_shape_of(mhz, &g_b.t.s) != 0) {
        g_burst_go = 0u;
        return;
    }
    sched_stop();
    g_b.after = burst_after(mhz);
    for (uint32_t i = 0u; i < FPVOS_TAB_WORDS; i++) g_burst_tab[i] = DSP_DMEM(DSP_TAB + 4u * i);
    iq_ring_stop(base);
    g_burst_mhz = mhz;
    burst_ants(g_comb_want == 2u ? 4u : 2u);
    const uint32_t rate = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, burst_rate(mhz), burst_capture(), 0u); /* at the same time as: */
    dsp_other(DSP_MB_MAGIC ^ FPVOS_BURST_MAGIC);
    if (l1c_lite_wait(rate) != FPVOS_L1C_OK || g_dsp_state != DSP_RUNS || !burst_captures() || burst_clock(base) != 0) {
        burst_off(base, ant);
        return;
    }
    g_comb_on = g_b.ants == 4u ? 2u : 1u;
    fpvos_comb_init_n(&g_comb, g_b.ants, ant);
    BURST_DSP(FPVOS_BURST_AT_QUAD) = g_b.ants == 4u;
    burst_lanes();
    fpvos_bend_width(&g_b.bend, &g_b.t.s);
    BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_SIGNS) = 0u;
    g_b.good = g_b.t.step = fpvos_wide_step(&g_b.t.s, g_track.step);
    g_b.tries = 0u;
    g_b.job = BURST_NOTHING;
    g_b.gain_seq = g_b.gap = g_b.made = g_b.sent = g_b.finds = g_b.overruns = g_b.longest = g_b.silent = g_b.seen_rate = g_b.was = 0u;
    g_b.heard_bb = g_b.told_bb = bb_now();
    if (seen) burst_carry(5u, g_carry_tx, g_carry_frac);
    else burst_find();
}

/* Where to go from here, MHz, once the air unit has gone: its bursts stay away. 0: nowhere */
static uint32_t burst_to(void) {
    const uint32_t to = g_burst_go & 0xffu;
    if (g_burst_go & FPVOS_BURST_ORDER_LEAVE) return 5u;
    return to != g_burst_mhz && (to == 20u || to == 40u) && g_burst_mhz >= 20u ? to : 0u;
}
static uint32_t burst_leaves(void) {
    if (g_b.gone) return burst_to();
    if (g_b.was) { /* it goes when it wants to, and a burst can stay away for other reasons */
        if (g_b.t.taken >= FPVOS_WIDE_SURE) g_b.was = 0u;
        else if (!(g_burst_go & FPVOS_BURST_ORDER_LEAVE)) return bb_since(g_b.was_bb) > BURST_TRY_BB ? g_b.was : 0u;
    }
    /* It has announced no change. Back to 5 MHz one burst that stays away is not enough: that is wanted when the signal is weak, and from there
     * is no way back here without a new login. */
    if (g_b.t.missed < (g_b.t.taken >= FPVOS_WIDE_SURE && !(g_burst_go & FPVOS_BURST_ORDER_LEAVE) ? 1u : 3u) && g_b.state != BURST_FIND) return 0u;
    return burst_to();
}

/* From 20 to 40 MHz or back: the same program, samples at another rate */
static void burst_change(uint32_t base, uint32_t ant) {
    const uint32_t to = burst_leaves(), from = g_burst_mhz, sure = burst_sure();
    uint32_t frac = 0u, tx = sure ? burst_reply_first(&frac) : 0u;
    const int32_t narrow = fpvos_wide_narrow(&g_b.t.s, g_b.t.step);
    if (to < 20u || fpvos_wide_shape_of(to, &g_b.t.s) != 0) {
        burst_off(base, ant);
        return;
    }
    if (g_b.gain_seq) {
        (void)l1c_lite_wait(g_b.gain_seq);
        g_b.gain_seq = 0u;
        g_rxg_due = 1u;
    }
    sched_stop();
    iq_ring_stop(base);
    g_burst_mhz = to;
    g_b.after = burst_after(to);
    if (l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, burst_rate(to), burst_capture(), 0u) != FPVOS_L1C_OK || !burst_captures() || burst_clock(base) != 0) {
        g_b.t.taken = g_b.gone = 0u; /* (its place says nothing any more) */
        burst_off(base, ant);
        return;
    }
    burst_lanes();
    fpvos_bend_width(&g_b.bend, &g_b.t.s);
    g_b.good = g_b.t.step = fpvos_wide_step(&g_b.t.s, narrow);
    g_b.tries = 0u;
    g_b.t.taken = g_b.t.missed = g_b.gap = 0u;
    fpvos_again_none(&g_b.again);
    g_b.was = from;
    g_b.was_bb = bb_now();
    if (sure) burst_carry(from, tx, frac);
    else burst_find();
}

/* The replies go by the burst that is due */
static void burst_anchor(void) {
    uint32_t frac, tx = fpvos_wide_reply(&g_b.t, g_b.after, &frac);
    const uint32_t period = fpvos_wide_period_ticks(&g_b.t);
    if (!g_b.anchored) {
        SCHED->period_q8 = period;
    } else { /* the one nearest to what is due: none is left out or sent twice */
        int32_t d = (int32_t)fpvos_sched_sub(tx, SCHED->next_tx);
        if (d >= (int32_t)(FPVOS_SCHED_WRAP / 2u)) d -= (int32_t)FPVOS_SCHED_WRAP;
        for (; d > (int32_t)(period >> 9); d -= (int32_t)(period >> 8)) tx = fpvos_sched_sub(tx, period >> 8);
        for (; d < -(int32_t)(period >> 9); d += (int32_t)(period >> 8)) tx = (tx + (period >> 8)) % FPVOS_SCHED_WRAP;
    }
    sched_anchor(tx, fpvos_sched_anchor_word(frac, period));
    cm7_dsb();
    SCHED->enable = g_bench & FPVOS_RXGAIN_MUTE ? 0u : FPVOS_SCHED_MAGIC;
}

/* us from now to time `at` (in 1/16 samples), about */
static int32_t burst_us_to(uint32_t at) {
    return fpvos_wide_from(&g_b.t.s, at, 16u * burst_now()) / (int32_t)(g_b.t.s.per_ms / 200u) * 5 / 16;
}

/* The reply for a burst that could not be read: without its header it says nothing, and the burst comes again. The DSP makes these symbols
 * anew for every reply. */
static void burst_again(void) {
    const struct fpvos_sched *sc = SCHED;
    const uint32_t k = sc->last_slot & 1u;
    uint32_t due = 0u;
    /* The window is 20 MHz's. At 40 the reply goes out 1.3 ms sooner after the burst, and with it its header: until 2026-12-25 it was
     * spoilt when it had long gone, and of 81 half bursts none came again */
    const int32_t sooner = ((int32_t)BURST_SHIFT(20u) - (int32_t)BURST_SHIFT(g_burst_mhz)) * 100 / 12288;
    for (uint32_t i = 0u; i < 2u; i++)
        if (g_b.again.bad[i]) due |= (uint32_t)fpvos_again_due(&g_b.again, i, sooner - burst_us_to(g_b.again.at[i]), sc->slot[k].state == FPVOS_SLOT_PLAYING);
    if (!due) return;
    volatile uint32_t *head = (volatile uint32_t *)(uintptr_t)(sc->slot[k].addr + FPVOS_SLOT_SYM_AT);
    for (uint32_t i = 0u; i < 2u * FPVOS_SLOT_SYM_SAMPLES; i++) head[i] = 0u;
    cm7_dsb();
}
/* Half of the burst that is due or being read */
static void burst_unread(uint32_t half) {
    const fpvos_wide_track *t = &g_b.t;
    if (!(g_bench & FPVOS_RXGAIN_NO_AGAIN)) fpvos_again_bad(&g_b.again, half, t->at, fpvos_wide_add(&t->s, t->at, (int32_t)t->period));
}

/* The burst is done or given up: when the next one comes, when its reply is due */
static void burst_next(int looked) {
    fpvos_wide_track *t = &g_b.t;
    int sure = 0;
    if (g_bench & FPVOS_RXGAIN_SHIFT) {
        g_bench &= ~FPVOS_RXGAIN_SHIFT;
        t->at = fpvos_wide_add(&t->s, t->at, fpvos_wide_us(&t->s, 1000));
    }
    if (g_b.aside_by) t->at = fpvos_wide_add(&t->s, t->at, -g_b.aside_by); /* found nowhere: the next one is due at the place again */
    g_b.aside_by = 0;
    g_b.aside = 0u;
    for (uint32_t i = g_b.k >= 15u && g_b.keep != 1u; !looked && i < 2u; i++) { /* from symbol 15 on the first has been read */
        (void)fpvos_loop_block(&g_loop, 0, 0u, 0);
        burst_unread(i);
    }
    if (looked) {
        const fpvos_wide_found f = fpvos_wide_look(t, &BURST_DSP(FPVOS_BURST_AT_NUM), g_b.swayed ? &g_b.sway : 0);
        fpvos_wide_next(t, &f);
        t->step = fpvos_wide_near(&t->s, g_b.good, t->step);
        if (f.ours) g_b.heard_bb = bb_now(), g_b.silent = 0u;
        if (f.ours && g_burst_mhz >= 20u) fpvos_bend_heard(&g_b.bend, &BURST_DSP(FPVOS_BURST_AT_BEND));
        sure = f.sure;
    } else {
        fpvos_wide_next(t, 0);
    }
    g_b.state = BURST_QUIET;
    if (g_b.says >= 2u) {
        g_b.says = 0u;
        g_b.gone = burst_to() != 0u;
        if (g_b.gone) return;
        g_b.anchored = 0u; /* the order was taken back: the replies go on */
    }
    if (t->missed == 0u && t->taken >= 8u) { /* (until then the old place and carrier stay known) */
        g_b.gap = g_b.tries = 0u;
        if (sure) g_b.good = t->step; /* one that leapt has to be right for the next burst first */
    } else if (t->taken >= 8u) { /* the carrier can have jumped: the turn next to it is tried here too, not only in a search */
        t->step = looked ? g_b.good : fpvos_wide_try(&t->s, g_b.good, t->missed); /* (its symbol 0 was there: it can be read) */
    }
    if (t->taken >= 8u ? t->missed >= BURST_GAP_N + (g_b.gap != 0u) : g_b.gap && t->missed >= 2u && bb_since(g_b.gap_bb) > BURST_GAP_SEEK_BB) {
        burst_gap();
        return;
    }
    if (t->taken < 8u && t->missed >= (g_b.carried ? 4u : 2u)) {
        burst_find();
        return;
    }
    if (t->missed || t->taken < FPVOS_WIDE_SURE || (g_b.anchored == 2u && t->taken % TRACK_ANCHOR != 0u)) return;
    burst_anchor();
    g_b.anchored = 2u;
}

/* What it measured at x: power, the antennas' offsets and noise, or the weights */
static uint32_t burst_power(void) {
    uint64_t p = 0u;
    for (uint32_t a = 0u; a < g_b.ants; a++) p += (uint32_t)g_b.cov.p[a];
    return p > 0x3fffffffu ? 0x3fffffffu : (uint32_t)p;
}
/* What the DSP measured: fpvos_comb_read_n()'s words */
static uint32_t burst_raw(void) { return g_ml_cov4 ? g_ml_cov4 : g_b.ants == 4u ? FPVOS_BURST_AT_COV4 : FPVOS_BURST_AT_COV; }
static void burst_quiet(uint32_t p, uint32_t noise) {
    if (noise) {
        g_b.quiet_p = p + 1u;
        fpvos_comb_cov_copy(&g_b.quiet, &g_b.cov);
    }
    const uint32_t sums = burst_raw() + 4u * (1u + g_b.ants * g_b.ants);
    for (uint32_t i = 0u; i < 2u * g_b.ants; i++) g_b.quiet_sum[i] = (int32_t)BURST_DSP(sums + 4u * i);
}
/* The carrier for the symbols from now on */
static void burst_turns(int32_t step) {
    g_b.turned = step;
    fpvos_burst_turns_n(step, (const int32_t (*)[2])g_comb.w, g_b.ants, g_b.t.s.symbol, g_b.times, &BURST_DSP(FPVOS_BURST_AT_TURNS));
}
/* The header is through. 1: it was so far off that it has to be read once more */
static uint32_t burst_head_sways(void) {
    if (g_bench & FPVOS_RXGAIN_NO_SWAY) return 0u;
    g_b.sway.points = 0u;
    g_b.swayed = (uint32_t)fpvos_sway_head(&g_b.sway, &g_b.t.s, &BURST_DSP(FPVOS_BURST_AT_SAID));
    if (!g_b.swayed || g_b.again_head) return 0u;
    const int32_t step = fpvos_sway_due(&g_b.sway, 0u, 3u), off = step - g_b.turned;
    if (off < BURST_SWAY_HEAD && off > -BURST_SWAY_HEAD) return 0u;
    g_b.again_head = 1u;
    g_b.k = 0u;
    burst_turns(step);
    return 1u;
}
static void burst_begin(void) {
    g_b.burst_p = burst_power();
    uint32_t loud = 0u;
    for (uint32_t a = 0u; a < g_b.ants; a++) if ((uint32_t)g_b.cov.p[a] / 88u > loud) loud = (uint32_t)g_b.cov.p[a] / 88u;
    fpvos_comb_forget(&g_comb);
    g_comb.least[0] = g_b.quiet_p;
    fpvos_comb_cov_copy(&g_comb.quiet[0], &g_b.quiet);
    fpvos_comb_weigh(&g_comb, &g_b.cov, 3);
    uint32_t times = fpvos_burst_times(loud);
    for (uint32_t i = 0u; i < 2u * g_b.ants; i++) {
        const int32_t v = g_b.quiet_sum[i] < 0 ? -g_b.quiet_sum[i] : g_b.quiet_sum[i];
        while (times && (v / (int32_t)FPVOS_WIDE_TAKEN) << times > 8000) times--;
    }
    for (uint32_t a = 0u; a < g_b.ants; a++) {
        const int32_t re = g_b.quiet_sum[2u * a] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN, im = g_b.quiet_sum[2u * a + 1u] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN;
        BURST_DSP(FPVOS_BURST_AT_DC + 4u * a) = ((uint32_t)re & 0xffffu) | (uint32_t)im << 16;
        g_lite_pwr[a] = fpvos_l1c_comb_cov_power(g_b.cov.p[a]);
    }
    g_b.times = times;
    burst_turns(g_b.t.step);
    if (g_burst_mhz >= 20u) { /* (the 10 MHz program has no such thing) */
        const uint32_t power = g_bench & FPVOS_RXGAIN_NO_BEND ? 0u : fpvos_bend_power(&g_b.cov, (const int32_t (*)[2])g_comb.w, g_b.ants, times);
        fpvos_bend_due(&g_b.bend, power, &BURST_DSP(FPVOS_BURST_AT_BEND));
        BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_BEND) = fpvos_bend_tell(&g_b.bend);
    }
    fpvos_sway_begin(&g_b.sway, g_b.t.step);
    g_comb_tlm = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[0], 1u) | (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[1], 1u) << 16;
    g_comb_tlm2 = g_b.ants < 4u ? 0u : (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[2], 1u) | (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])&g_comb.w[3], 1u) << 16;
    g_b.k = g_b.unread = g_b.swayed = g_b.again_head = g_b.keep = 0u;
    g_b.state = BURST_SYMBOLS;
}
static void burst_measured(void) {
    fpvos_comb_read_n((const volatile int32_t *)(uintptr_t)&BURST_DSP(burst_raw()), g_b.ants, &g_b.cov);
    const uint32_t p = burst_power();
    switch (g_b.state) {
    case BURST_FIND:
        if (!g_b.quiet_p || p < g_b.quiet_p) burst_quiet(p, 1u);
        if (p / 4u <= g_b.quiet_p) {
            g_b.low = g_b.x;
        } else {
            g_b.high = g_b.x;
            g_b.state = BURST_TOP;
        }
        break;
    case BURST_TOP:
        g_b.high_p = p;
        g_b.state = BURST_EDGE;
        break;
    case BURST_EDGE:
        if (p > g_b.quiet_p / 2u + g_b.high_p / 2u) g_b.high = g_b.x;
        else g_b.low = g_b.x;
        break;
    case BURST_QUIET:
        /* The offsets are always new: they move when our replies begin, and an old one is a tone louder than the burst. The noise is
         * not if it comes near the burst: then a stranger is on the air. */
        burst_quiet(p, !g_b.quiet_p || p / 2u <= g_b.quiet_p || p < g_b.burst_p / 4u);
        g_b.state = BURST_HEAD;
        break;
    default:
        burst_begin();
        break;
    }
}

/* Some of the second half's samples along with it: fpvos_peek.h. The DSP is done with the burst, the next one is not here yet. */
static void burst_peek(uint32_t rate) {
    if (!g_b.half || g_b.keep != 2u || rate != FPVOS_PEEK_RATE || g_b.t.taken % FPVOS_PEEK_EVERY) return;
    if (burst_us_to(fpvos_wide_add(&g_b.t.s, g_b.t.at, (int32_t)g_b.t.period)) < 400) return;
    const uint32_t seq = g_rr_seq + 1u ? g_rr_seq + 1u : 1u; /* burst_tell()'s */
    fpvos_peek_put((volatile uint32_t *)(uintptr_t)(BURST_OUT(g_b.made) + 64u), seq, fpvos_peek_where(g_b.t.taken / FPVOS_PEEK_EVERY),
                   (const volatile uint32_t *)(uintptr_t)TG_S2DSP_DSP_BURST_STASH_BASE, &BURST_DSP(FPVOS_BURST_AT_BEND), (const int32_t (*)[2])g_comb.w, g_b.cov.p, g_b.times, g_b.turned);
}
/* A half burst, or that there is nothing: to the host */
static void burst_tell(uint32_t whole) {
    const uint32_t b0 = BURST_OUT(g_b.made);
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0;
    if (!whole) h[16u + FPVOS_BURST_HEAD + FPVOS_BURST_H_RATE] = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = REG32(BB_TIMER_0);
    h[4] = g_b.t.at;
    h[5] = g_b.t.taken;
    h[6] = FPVOS_BURST_MARK | g_burst_mhz;
    h[7] = FPVOS_BURST_BYTES;
    h[8] = (uint32_t)g_b.t.step;
    h[9] = g_b.t.missed | (g_b.finds & 0xffu) << 16 | g_b.again.times << 24;
    h[10] = (uint32_t)g_b.t.late;
    h[11] = g_b.place | g_b.lag << 20;
    h[12] = g_lite_pwr[0];
    h[13] = g_lite_pwr[1];
    h[14] = g_b.overruns | g_b.state << 24 | (g_b.gap ? 0x80000000u : 0u) | (g_b.gap ? g_b.only5 & 7u : 0u) << 28;
    h[15] = g_b.longest;
    REG32(b0 + FPVOS_BURST_SLOT - 4u) = g_rr_seq;
    cm7_dmb();
    g_b.made++;
    g_b.told_bb = bb_now();
}

static void burst_pairs(void) {
    const fpvos_wide_track *t = &g_b.t;
    const uint32_t rate = BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE), pairs = fpvos_burst_pairs(rate, t->s.m), vecs = FPVOS_BURST_VECS(rate), p = g_b.pair;
    const uint32_t most = (rate >= 5u ? FPVOS_BURST_MOST_BASE : FPVOS_BURST_MOST) * pairs, now = pairs - p < 2u ? 1u : 2u;
    const uint32_t to = BURST_OUT(g_b.made) + 64u;
    /* Until when: the first half before the ring goes over symbol 15, with time for the second; that before the next burst */
    const int32_t next = burst_us_to(fpvos_wide_add(&t->s, t->at, (int32_t)t->period)), ring = (int32_t)(g_b.ring * 25u / (t->s.per_ms / 40u));
    int32_t left = next - 150;
    if (g_b.half == 0u) {
        const int32_t over = g_b.keep ? left : burst_us_to(16u * fpvos_wide_window(t, 15u)) + ring - 350;
        const int32_t half = BURST_HALF_US + (fpvos_burst_follows(g_burst_mhz) ? BURST_FOLLOW_US : 0) + (fpvos_burst_high(rate) ? (int32_t)g_b.bend.near * BURST_NEAR_US : 0);
        left = fpvos_wide_first(left, half, pairs, BURST_PAIR_US, BURST_PASS_US);
        if (over < left) left = over;
    }
    left = fpvos_wide_passes(left, pairs - p, most, BURST_PAIR_US, BURST_PASS_US);
    BURST_DSP(DSP_MB + 0x18u) = p + now == pairs ? to : 0u;
    burst_job(BURST_CORRECT, 3u, (fpvos_burst_high(rate) ? (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE : (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE) + fpvos_burst_cells(rate, p), p | now << 8,
              to + FPVOS_BURST_BITS + 64u * vecs * p, (uint32_t)left);
}

/* Between two bursts, off our reply's own writes */
static void burst_gain(void) {
    for (uint32_t n = 0u; n < 4u && g_b.t.missed == 0u; n++) {
        for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < g_b.ants; a++) if (fpvos_rx_gain_ms(&g_rxg[a], g_lite_pwr[a])) g_rxg_due = 1u;
    }
}
/* Nothing was at the old place */
static void burst_gain_gone(void) {
    if (g_b.t.taken < 8u || g_b.t.missed == 0u) return;
    for (uint32_t a = 0u; g_rxg_fix == RXGAIN_AUTO && g_rxg_on && a < g_b.ants; a++) {
        const uint32_t from = g_b.gap ? g_b.gap_down[a] : g_rxg[a].down;
        if (fpvos_rx_gain_gone(&g_rxg[a], g_lite_pwr[a], from < FPVOS_GAIN_GONE_UP ? 0u : from - FPVOS_GAIN_GONE_UP)) g_rxg_due = 1u;
    }
}
/* Between bursts on the air, however far the DSP is with the last one: a signal too strong for the gain takes so many passes that it is
 * never done early, and the gain would stay as it is. The L1C sets it once our reply is out, 0.2 ms before the next burst. */
static void burst_gain_set(void) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const fpvos_wide_track *t = &g_b.t;
    if (g_b.gain_seq) {
        if (mb->rsp_seq != g_b.gain_seq) return;
        cm7_dmb();
        rxgain_lite_done(g_b.ants, mb->rsp_status != FPVOS_L1C_OK);
        g_b.gain_seq = 0u;
        g_b.quiet_p = 0u; /* another noise */
    }
    if (!g_rxg_due || g_rxg_err >= 16u || g_b.state < BURST_QUIET) return;
    uint32_t next = t->at;
    if (g_b.state != BURST_QUIET) {
        if (burst_us_to(fpvos_wide_add(&t->s, t->at, (int32_t)(16u * FPVOS_WIDE_SYMS * t->s.symbol))) > -10) return;
        next = fpvos_wide_add(&t->s, t->at, (int32_t)t->period);
    }
    if (burst_us_to(next) < 600) return;
    g_rxg_due = 0u;
    g_b.gain_seq = l1c_lite_post(FPVOS_L1C_CMD_SET_GAIN_STEPS, burst_mask(), rxgain_lite_steps(g_b.ants), 0u);
}

/* The next step, if there is one. Never waits. 1: the DSP is gone, or the air unit; 2: burst_change() is due */
static uint32_t burst_step(void) {
    fpvos_wide_track *t = &g_b.t;
    const uint32_t now = bb_now();
    if (g_b.silent < 0xffffu && bb_since(g_b.heard_bb) >= 122880u * 100u) { /* (the clock goes round every 1,024 ms) */
        g_b.silent++;
        g_b.heard_bb = now;
    }
    if (g_b.silent * 100u * 122880u >= (g_b.gap ? BURST_GAP_BB : BURST_LOST_BB)) return 1u;
    burst_gain_set();
    burst_again();
    if (BURST_DSP(DSP_MB + 4u) != 0u) return g_b.job && bb_since(g_b.job_bb) > BURST_JOB_MAX_BB;
    const uint32_t was = g_b.job;
    if (was) {
        const uint32_t took = bb_since(g_b.job_bb);
        if (took > g_b.longest) g_b.longest = took;
        if (was == BURST_CORRECT) g_correct_bb += took, g_correct_jobs++;
        g_b.job = BURST_NOTHING;
        g_dsp_jobs++;
    }
    if (was == BURST_MEASURE) {
        burst_measured();
    } else if (was == BURST_WINDOWS && g_b.keep == 1u) {
        g_b.kk += g_b.count;
        if (g_b.kk == FPVOS_WIDE_SYMS) {
            g_b.keep = 2u;
            g_b.half = g_b.pair = 0u;
            g_b.state = BURST_PAIRS;
        }
    } else if (was == BURST_WINDOWS) {
        if (g_b.swayed && g_b.k >= 3u) fpvos_sway_heard(&g_b.sway, &t->s, &BURST_DSP(FPVOS_BURST_AT_NUM), g_b.k, g_b.count);
        g_b.k += g_b.count;
        if (g_b.k == 3u && !(g_bench & FPVOS_RXGAIN_BLIND) && burst_head_sways()) return 0u;
        if (g_b.k == 3u) {
            const uint32_t blind = g_bench & FPVOS_RXGAIN_BLIND;
            if (blind && (g_bench & 0xffu) && (--g_bench & 0xffu) == 0u) g_bench &= ~FPVOS_RXGAIN_BLIND;
            const int32_t along = blind ? 0 : (int32_t)BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALONG), all = (int32_t)BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_ALL);
            g_b.seen_rate = BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE);
            if (!FPVOS_SYM0_FITS(along, all) && g_b.carried == 1u && !g_b.anchored && g_b.aside < BURST_ASIDES) {
                int32_t by = 0; /* it is near: it says how far itself. Else half symbols after the place, before it */
                for (uint32_t which = 0u; which < 2u && !by; which++) {
                    if (fpvos_wide_aligned(&BURST_DSP(FPVOS_BURST_PLANES), &BURST_DSP(FPVOS_BURST_AT_SYM0 + 4u * which * FPVOS_BURST_TONES * t->s.m), &t->s, &by)) by *= 16;
                }
                if (by < (int32_t)t->s.fft / 2 && by > -(int32_t)t->s.fft / 2) by = fpvos_wide_aside(g_b.aside) * (int32_t)(8u * t->s.fft);
                g_b.aside++;
                t->at = fpvos_wide_add(&t->s, t->at, by);
                g_b.aside_by += by;
                g_b.k = 0u;
                return 0u;
            }
            if (FPVOS_SYM0_FITS(along, all) && burst_to() && g_b.anchored) {
                g_b.says = fpvos_wide_says(g_burst_mhz, &BURST_DSP(FPVOS_BURST_AT_SAID + 4u * FPVOS_BURST_TONES * t->s.m)) ? g_b.says + 1u : 0u;
                if (g_b.says >= 2u) sched_stop(); /* the last one here gets no reply: that would be on the air when the radio has to change over */
            }
            if (!FPVOS_SYM0_FITS(along, all)) { /* not the air unit's, or not here */
                if (g_b.gap && g_b.burst_p / 4u > g_b.quiet_p && fpvos_wide_only5(&BURST_DSP(FPVOS_BURST_PLANES), &t->s)) g_b.only5++;
                if (g_b.only5 >= BURST_ONLY5 && g_b.gap) {
                    burst_tell(0u);
                    return 1u;
                }
                burst_gain_gone();
                burst_next(0);
                burst_tell(0u);
            } else if (g_b.carried && !g_b.anchored) { /* the first one at this width: it gets its reply already */
                g_b.aside_by = 0;
                const int half = g_b.halves < 5u && fpvos_wide_half(&BURST_DSP(FPVOS_BURST_AT_SAID + 4u * FPVOS_BURST_TONES * t->s.m), t->s.m);
                const int32_t late = fpvos_wide_late(t, &BURST_DSP(FPVOS_BURST_AT_NUM)) + (half ? (int32_t)(8u * t->s.fft) : 0);
                if (half || (g_b.carried == 1u && (late > BURST_OFF || late < -BURST_OFF))) { /* once more, where it is */
                    t->at = fpvos_wide_add(&t->s, t->at, late);
                    if (half) g_b.halves++;
                    else g_b.carried = 2u;
                    g_b.aside = BURST_ASIDES;
                    g_b.k = 0u;
                    return 0u;
                }
                burst_anchor();
                g_b.anchored = 1u;
                g_b.aside = 0u;
            }
        } else if (g_b.k == 15u && !g_b.keep && burst_keeps()) {
            g_b.keep = 1u;
            g_b.kk = 15u;
        } else if (g_b.k == 15u || g_b.k == FPVOS_WIDE_SYMS) {
            g_b.half = g_b.k == FPVOS_WIDE_SYMS;
            g_b.pair = 0u;
            g_b.state = BURST_PAIRS;
        }
    }
    if (was == BURST_CORRECT || (was == BURST_WINDOWS && g_b.state == BURST_PAIRS)) {
        const uint32_t pairs = fpvos_burst_pairs(BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE), t->s.m);
        if (was == BURST_CORRECT) {
            for (uint32_t p = g_b.pair; p < g_b.pair + 2u && p < pairs; p++) g_correct_passes += fpvos_burst_took(BURST_DSP(FPVOS_BURST_AT_HEAD + 4u * (FPVOS_BURST_H_FAILS + p)));
            g_b.pair += 2u;
        }
        if (g_b.pair >= pairs) {
            if (pairs) fpvos_loop_heard_wide(&g_loop, &BURST_DSP(FPVOS_BURST_AT_HEAD));
            uint32_t wrong = !pairs;
            for (uint32_t p = 0u; p < pairs; p++) wrong |= fpvos_burst_fails(BURST_DSP(FPVOS_BURST_AT_HEAD + 4u * (FPVOS_BURST_H_FAILS + p)));
            /* Its packet's number tells whether it is still wanted: one that has come whole is not asked for again */
            uint8_t seq = 0u;
            const uint32_t rate = BURST_DSP(FPVOS_BURST_AT_NUM + 4u * FPVOS_BURST_RATE);
            uint32_t kind = !pairs ? 0u : fpvos_lost_number((const volatile uint16_t *)(uintptr_t)(BURST_OUT(g_b.made) + 64u + FPVOS_BURST_BITS),
                                                            FPVOS_BURST_VECS(rate), &seq);
            if (!g_b.half) g_hurt.bursts++;
            for (uint32_t i = 0u; i < 2u; i++) { /* bench: has one that was made unreadable come again? */
                if (!g_hurt.left[i]) continue;
                g_hurt.left[i]--;
                if (wrong || kind != 1u || seq != g_hurt.seq[i]) continue;
                g_hurt.came[i]++;
                g_hurt.took[i] += FPVOS_RXGAIN_HURT_WAIT - g_hurt.left[i];
                g_hurt.left[i] = 0u;
            }
            if (!wrong && kind == 1u && (g_bench & (g_b.half ? FPVOS_RXGAIN_HURT1 : FPVOS_RXGAIN_HURT0)) && g_hurt.bursts % FPVOS_RXGAIN_HURT_EVERY == 0u) {
                volatile uint32_t *o = (volatile uint32_t *)(uintptr_t)(BURST_OUT(g_b.made) + 64u);
                o[FPVOS_BURST_HEAD + FPVOS_BURST_H_FAILS] = 1u;                    /* the host is not to use it */
                for (uint32_t i = 0u; i < 16u; i++) o[FPVOS_BURST_BITS / 4u + i] = 0u; /* nor know what it was */
                g_hurt.seq[g_b.half] = seq;
                g_hurt.left[g_b.half] = FPVOS_RXGAIN_HURT_WAIT;
                g_hurt.tried[g_b.half]++;
                wrong = 1u;
                kind = 0u;
            }
            if (wrong) g_b.unread = 1u;
            if ((wrong ? kind != 2u : kind == 1u) && fpvos_loop_block(&g_loop, kind == 1u, seq, !wrong)) burst_unread(g_b.half); /* (2: nothing in it) */
            if (g_b.half && !g_b.unread) fpvos_again_good(&g_b.again);
            if (g_b.made - g_b.sent < BURST_SLOTS - 2u) burst_peek(rate), burst_tell(pairs != 0u);
            else g_b.overruns += 1u << 12;
            g_b.state = BURST_SYMBOLS;
            if (g_b.half) {
                burst_next(1);
                burst_gain();
            }
        }
    }
    if (g_b.state <= BURST_QUIET && g_b.made == g_b.sent && bb_since(g_b.told_bb) > BURST_TELL_BB) burst_tell(0u);
    if (g_b.state <= BURST_QUIET && burst_leaves()) return 2u;
    if (g_b.gap && g_b.state <= BURST_EDGE && bb_since(g_b.gap_bb) > BURST_GAP_SEEK_BB) burst_gap(); /* nothing on the air */
    /* Samples first, they do not wait; then the replies, then the rest */
    switch (g_b.state) {
    case BURST_FIND: {
        const uint32_t x = burst_add(g_b.x, (int32_t)BURST_HOP);
        if (burst_from(burst_now(), x) > (int32_t)g_b.ring / 2) g_b.x = g_b.low = burst_add(burst_now(), -(int32_t)(g_b.lag + 2u * FPVOS_WIDE_TAKEN));
        else if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) burst_measure(x);
        return 0u;
    }
    case BURST_TOP:
        if (burst_there(burst_add(g_b.high, 2 * (int32_t)FPVOS_WIDE_TAKEN))) burst_measure(burst_add(g_b.high, (int32_t)FPVOS_WIDE_TAKEN));
        return 0u;
    case BURST_EDGE: {
        const int32_t between = burst_from(g_b.high, g_b.low);
        if (between > 64) {
            burst_measure(burst_add(g_b.low, between / 2));
        } else { /* half of what it measured was in the burst */
            fpvos_wide_start(t, 16u * burst_add(g_b.high, (int32_t)(FPVOS_WIDE_TAKEN / 2u + t->s.before) - between / 2), t->step);
            g_b.state = BURST_HEAD;
        }
        return 0u;
    }
    case BURST_SYMBOLS: {
        if (g_b.keep == 2u) { /* they are out of the ring */
            g_b.count = FPVOS_WIDE_SYMS - g_b.k < 4u ? FPVOS_WIDE_SYMS - g_b.k : 4u;
            burst_job(BURST_WINDOWS, 2u, 0u, fpvos_burst_windows(g_b.k, g_b.count) | FPVOS_BURST_KEPT, IQ_RING_BASE + burst_bytes(), burst_bytes());
            return 0u;
        }
        const uint32_t k = g_b.keep ? g_b.kk : g_b.k;
        const uint32_t first = fpvos_wide_window(t, k);
        const uint32_t most = k < 3u ? 3u - k : k < 15u ? 15u - k : FPVOS_WIDE_SYMS - k;
        if (burst_from(burst_now(), first) > (int32_t)(g_b.ring - 1024u - 4u * t->s.symbol)) { /* the ring has gone over them */
            g_b.overruns++;
            burst_next(0);
            break;
        }
        uint32_t n = 0u;
        while (n < most && n < 4u && burst_there(burst_add(first, (int32_t)(n * t->s.symbol + t->s.fft)))) n++;
        if (n) {
            g_b.count = n;
            if (g_b.swayed && k >= 3u) {
                const int32_t step = fpvos_sway_due(&g_b.sway, k, n), off = step - g_b.turned;
                if (off > BURST_SWAY || off < -BURST_SWAY) burst_turns(step);
            }
            for (uint32_t i = k; i < k + n; i++) g_b.sway.step[i] = g_b.turned;
            burst_job(BURST_WINDOWS, 2u, burst_ring(first), fpvos_burst_windows(k, n) | (g_b.keep ? FPVOS_BURST_KEEP : 0u), IQ_RING_BASE + burst_bytes(), burst_bytes());
            return 0u;
        }
        break;
    }
    case BURST_HEAD: {
        const uint32_t x = burst_add(t->at / 16u, 512);
        if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) {
            burst_measure(x);
            return 0u;
        }
        break;
    }
    case BURST_QUIET: {
        /* 256 samples ahead of the burst still had 6 % of its power in it, 512 have none */
        const uint32_t x = burst_add(t->at / 16u, -(int32_t)(FPVOS_WIDE_TAKEN + 768u + t->s.before));
        if (burst_there(burst_add(x, (int32_t)FPVOS_WIDE_TAKEN))) {
            burst_measure(x);
            return 0u;
        }
        break;
    }
    default:
        break;
    }
    if (g_b.anchored && reply_step()) return 0u;
    if (g_b.state == BURST_PAIRS && BURST_DSP(DSP_MB + 4u) == 0u) burst_pairs();
    return 0u;
}

/* ---- Moonlight (ml-view, docs/how-it-works.md): the goggles beacon on their own schedule and the VTX's downlink
 * follows each beacon at a fixed delay. So no burst search, no anchor and no period change: the 22.4 MS/s ring of both antennas runs on,
 * and the rows' windows come from the schedule's own cycle. One slot per cycle to the host. Stage A: each row is measured (the burst
 * program's job 1, or a few samples here); the decoding jobs take its place. */
#define ML_DELAY_Q8    45854333u   /* row 0 after our beacon: 1,457.67 us in this ring's clock (72 samples earlier failed outright, live 2026-12-26), ticks / 256 */
#define ML_ROWS        50u
#define ML_SYMBOL      2304u
#define ML_WIN_AT      192u        /* the window's start in a row: in the prefix (256), 64 samples ahead of the symbol */
#define ML_FFT         2048u
#define ML_MARK        0x4d000000u /* in the header's word 6, | 1 if the DSP measured */
#define ML_QUIET       2u          /* and windows after the burst, positions 51 and 52 (before our next beacon): the noise to tell the VTX by */
#define ML_FIRST       2u          /* the decode's first row: rows 0 and 1 lie on the end of our own transmission (step 6, 2026-12-26) */
#define ML_ALL         (ML_ROWS + ML_QUIET)
#define ML_MOST        100u        /* the same at 40 MHz: 98 rows and two */
#define ML_HEAD_WORDS  32u
#define ML_PAY_BYTES   (4u * (ML_HEAD_WORDS + 4u * ML_ROWS))
#define ML_SAFE        4096u       /* samples kept clear of the DMA's writing */
#define ML_RESNAP      64u         /* ticks: our cycle that far off the schedule's: take the schedule's */
#define ML_PEEK        64u         /* samples a row the bridge itself adds up, without the DSP */
/* The decoding (ml_burst4.bin, dsp/moonlight/ml_dsp_build.py): job 2 a row, and with an odd row its pair; job 3 a bank's
 * words, ML_CHUNK pairs at a time, between rows. A bank's bits and head go to the burst program's slots, and with the cycle to the host. */
#define ML_STEP        (-670118438) /* the VTX's carrier, -3,494,940 Hz (-3.52 MHz and its +25.06 kHz, raw dump 2026-12-26; it was +22.7 kHz in C2) */
#define ML_BANKS       4u
#define ML_PAIRS       24u          /* of words in a bank */
#define ML_CHUNK       24u         /* pairs a job: the whole bank at once. Row and measure jobs between a bank's jobs spoil it (live runs 5-7) */
#define ML_PASSES      6u           /* a pair's share of a job's passes at most */
#define ML_LAG_US      2500        /* the passes that fit before the next row is this far behind (the ring keeps ~3.8 ms) */
#define ML_PAIR_BYTES  320u
#define ML_CELLS       4608u        /* a pair's cell table, ml_cells.bin at the burst program's cells */
#define ML_BITS        (ML_PAIRS * ML_PAIR_BYTES)
#define ML_HEAD        (4u * (FPVOS_BURST_NUM_WORDS + FPVOS_BURST_HEAD_WORDS))
#define ML_OUT(k)      ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE + (k) * 0x2000u)
#define ML_OUT_HEAD(k) ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE + 0x8000u + (k) * 0x400u)
#define ML_DEC_AT      0x1000u      /* in the slot: 16 words of the decoding's, then the banks */
#define ML_DEC_MARK    0x4d4c4442u
#define ML_BANK_STEP   0x2100u
_Static_assert(ML_BITS <= 0x2000u && ML_HEAD <= 0x400u && 0x8000u + ML_BANKS * 0x400u <= BURST_SLOTS * FPVOS_BURST_SLOT, "the banks in the burst slots");
_Static_assert(ML_BITS + ML_HEAD <= ML_BANK_STEP && ML_DEC_AT + 64u + ML_BANKS * ML_BANK_STEP <= 2u * FIQ_CHUNK_BYTES - 64u, "the banks in a slot");
_Static_assert(ML_BITS % 128u == 0u && ML_HEAD % 128u == 0u, "fast_copy32()");
/* Raw ring windows (to see what the receiver gives): window i of a sweep starts ML_RAW_FROM + i ML_RAW_SAMPLES samples after row 0's window */
#define ML_RAW_N       60u
#define ML_RAW_SAMPLES 2560u
#define ML_RAW_FROM    (-32768)
#define ML_RAW_STASH   ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE + 0xa000u)
#define ML_RAW_HEAD_AT 0x9fc0u
#define ML_RAW_AT      0xa000u
#define ML_RAW_MARK    0x4d4c5257u
#define ML_RAW_LONG_N  8u          /* mode 2: windows from rows 0, 6, .. 42; antenna 0 only */
#define ML_RAW_LONG    14336u
#define ML_RAW_LONG_STASH ((uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE)
#define ML_RAW_LONG_HEAD  0x0f80u
#define ML_RAW_LONG_AT    0x1000u
_Static_assert(ML_RAW_LONG_AT + 4u * ML_RAW_LONG <= 0xf000u && 4u * ML_RAW_LONG <= BURST_SLOTS * FPVOS_BURST_SLOT && ML_RAW_LONG % 32u == 0u, "raw mode 2");
_Static_assert(ML_RAW_AT + 8u * ML_RAW_SAMPLES <= 0xf000u && ML_DEC_AT + 64u + ML_BANKS * ML_BANK_STEP <= ML_RAW_HEAD_AT, "the raw window in a slot");
_Static_assert(0xa000u + 8u * ML_RAW_SAMPLES <= BURST_SLOTS * FPVOS_BURST_SLOT, "the raw stash in the burst slots");
_Static_assert(ML_HEAD_WORDS * 4u + 4u * ML_ROWS * 4u + 64u <= FIQ_CHUNK_BYTES, "a cycle's numbers in the slot's first part");
static struct {
    uint32_t on, dsp, tx, frac, period_q8, t0, row, job_row, cycles, late, skipped, resnaps, worst, took, took_sum, jobs, hung, seq;
    int32_t  sched_d;
    uint32_t pw[4][ML_MOST], lag[ML_MOST], at[ML_MOST];
    /* the decoding: on; this cycle (the VTX's row 0 over the noise); row 0 is to be done; the even row done last + 1 */
    uint32_t dec, go, need0, need1, even, job_pair;
    uint32_t there, held;                    /* row 0 stands out this cycle; cycles that are read all the same, since it did */
    uint32_t bank, pair, banks, fails[ML_BANKS], pairs_in[ML_BANKS], pool_got[ML_BANKS];    /* the bank at work (ML_BANKS: none), its next pair; done this cycle */
    uint32_t quiet, p0, rows, rtook, btook, decoded, words_bad;
    uint32_t raw, raw_x, raw_d, raw_gain; int32_t raw_off;   /* raw: 0 none this cycle, 1 copied, 2 too late */
    int64_t  cfo_re, cfo_im;                 /* this cycle's prefix correlation */
    int32_t  cfo_est, cfo_last; uint32_t cfo_n; /* the carrier's correction (turn steps), smoothed; this cycle's; cycles measured */
    uint32_t cap_this;                       /* a whole bank went into the next slot this cycle */
    uint32_t cap_arm, cap_rows, cap_i0, cap_back; /* this cycle captures; its rows so far; the first sample's ring index; how many earlier */
    uint32_t rb_arm, rb_got, rb_off[2];        /* this cycle reads back; what it has (1 raw r0, 2 raw r0+1, 4 tones r0, 8 tones r0+1); windows' places in the raw */
    int32_t  tk[4]; uint32_t tk_n;           /* where the rows are: the prefix's two edges against their copies (ml_edges()), rows of it */
    int32_t  place, err; uint32_t errs;      /* the correction, samples; the edges' last say, smoothed, 1/16 samples; cycles in it */
    uint32_t ant;                            /* the strongest antenna of the last cycle: the carrier and the place by it */
    uint32_t agc_wait;                       /* cycles until the gain may change again */
} g_ml;

/* Row 0's window, in 1/16 samples */
static uint32_t ml_row0(void) {
    const fpvos_wide_shape *s = &g_b.t.s;
    const uint32_t delay = g_ml_delay_q8 ? g_ml_delay_q8 : ML_DELAY_Q8;
    uint32_t t = g_ml.tx + (delay >> 8);
    if (t >= FPVOS_SCHED_WRAP) t -= FPVOS_SCHED_WRAP;
    const uint32_t q8 = g_ml.frac + (delay & 0xffu); /* (< 512: under 4 of our units) */
    return fpvos_wide_add(s, fpvos_wide_time(s, t), (int32_t)(q8 * 35u / (s->div * 256u)));
}
/* Row r's window, in samples */
static uint32_t ml_x(uint32_t r) {
    if (r >= ML_ROWS_N) r = ML_40 ? r + 6u + (r - ML_ROWS_N) : r + 1u;   /* (at 40 MHz the burst's end is weak but there until row 103, and our next call comes at row 110) */
    /* + the ring's lag measured at the switch: the windows have to start 64 samples before the useful part to within ~+-15, and they land
     * (114 - lag) samples early otherwise (window-shift sweep 2026-12-26: lag 90 needed +24; lag 105 worked at 0). + OP_ML 0x8A's shift */
    return fpvos_wide_add(&g_b.t.s, g_ml.t0, (int32_t)(16u * (r * ML_SYMBOL + ML_WIN_AT)) + 16 * (g_ml_shift + g_ml.place + ML_LAG_REF + (g_b.ants == 4u ? 64 : 0) - (int32_t)g_b.lag)) / 16u;
}

/* The rate, between two bursts. The DSP's program is the same for all three; other are only the bank's cells (all three lie in the burst program's cells: 24, 16
 * and 8 pairs) and, in the DSP's memory, where the pair job puts its values (24 x 0x80 bytes: ml_desc.bin, after the cells) */
#define ML_DESC_AT     0x9e00u
#define ML_DESC_BYTES  3072u
#define ML_DESC_SHM    ((uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE + 48u * ML_CELLS)
_Static_assert(48u * ML_CELLS + 3u * ML_DESC_BYTES <= TG_S2DSP_DSP_BURST_OUT_BASE - TG_S2DSP_DSP_BURST_CELLS_BASE, "three rates' cells and places");
static void ml_rate(void) {
    if (g_ml_wide) return;
    const uint32_t to = g_ml_pairs_req ? g_ml_pairs_req : 24u, i = to == 24u ? 0u : to == 16u ? 1u : 2u;
    if (to == g_ml_desc || !g_ml.dec || g_b.job != BURST_NOTHING || BURST_DSP(DSP_MB + 4u) != 0u) return;
    for (uint32_t o = 0u; o < ML_DESC_BYTES; o += 4u) DSP_DMEM(ML_DESC_AT + o) = REG32(ML_DESC_SHM + i * ML_DESC_BYTES + o);
    cm7_dsb();
    g_ml_pairs_n = g_ml_desc = to;
    g_ml_cells_at = (i == 0u ? 0u : i == 1u ? 24u : 40u) * ML_CELLS;
}

static void ml_cycle(void) {
    ml_rate();
    g_ml.t0 = ml_row0();
    g_ml.row = g_ml.job_row = 0u;
    g_ml.there = g_ml.held = 0u;
    g_ml.go = g_ml.need0 = g_ml.need1 = g_ml.even = g_ml.banks = g_ml.rows = g_ml.rtook = g_ml.btook = 0u;
    g_ml_kept = 0u;
    g_ml.bank = ML_BANKS;
    g_ml.raw = 0u;
    g_ml.cap_this = 0u;
    g_ml.cap_arm = g_ml_cap_left && g_ml_cap_lost < 2u && (++g_ml_cap_skip & (g_ml_cap_lost ? 3u : 7u)) == 0u;   /* one cycle in 8 */
    g_ml.cap_rows = 0u;
    g_ml.tk[0] = g_ml.tk[1] = g_ml.tk[2] = g_ml.tk[3] = 0;
    g_ml.tk_n = 0u;
    g_ml.rb_arm = g_b.ants == 2u && g_ml_rb_left && !g_ml.cap_arm && (++g_ml_rb_skip & 7u) == 4u;   /* one cycle in 8 (not a capture's) */
    g_ml.rb_got = 0u;
    g_ml.cfo_re = g_ml.cfo_im = 0;
    for (uint32_t k = 0u; k < ML_BANKS; k++) g_ml.fails[k] = g_ml.pairs_in[k] = g_ml.pool_got[k] = 0u;
    for (uint32_t r = 0u; r < ML_ROWS_N + ML_QUIET; r++) g_ml.pw[0][r] = g_ml.pw[1][r] = g_ml.pw[2][r] = g_ml.pw[3][r] = g_ml.lag[r] = g_ml.at[r] = 0u;
    g_ml.took = g_ml.took_sum = g_ml.jobs = 0u;
}

/* The cycle the schedule has next, when ours is not on its grid */
static void ml_snap(void) {
    const uint32_t period = g_ml.period_q8 >> 8;
    uint32_t d = fpvos_sched_sub(SCHED->next_tx, g_ml.tx);
    d = d < FPVOS_SCHED_WRAP / 2u ? d % period : period - (FPVOS_SCHED_WRAP - d) % period;
    g_ml.sched_d = d > period / 2u ? (int32_t)d - (int32_t)period : (int32_t)d;
    if (g_ml.sched_d <= (int32_t)ML_RESNAP && g_ml.sched_d >= -(int32_t)ML_RESNAP && SCHED->period_q8 == g_ml.period_q8) return;
    g_ml.period_q8 = SCHED->period_q8;
    g_ml.tx = SCHED->next_tx;
    g_ml.frac = SCHED->next_frac & 0xffu;
    g_ml.resnaps++;
}

static void ml_off(uint32_t base) {
    while (g_b.job && BURST_DSP(DSP_MB + 4u) != 0u && bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) (void)s2_dwc3_poll(&g_usb);
    g_b.job = BURST_NOTHING;
    iq_ring_stop(base);
    if (g_ml_wide) (void)usb_tx_wait_duplex(200u, 0u);   /* (its slots lie where the narrow stream's go) */
    g_ml_wide = 0u;
    if (g_ml.dsp) {
        if (BURST_DSP(DSP_MB + 4u) != 0u) g_dsp_state = DSP_FAILED;
        else BURST_DSP(FPVOS_BURST_AT_QUAD) = 0u; /* (the 5 MHz program's MB_COMB) */
        dsp_other(DSP_MB_MAGIC);
    }
    g_ml.on = g_ml.dsp = g_ml.dec = 0u;
    g_ml_cov4 = 0u;
    burst_ants(2u);
}

/* ---- 40 MHz, 50 Mbit/s (ml_burst4w.bin): 98 rows of 51.4 us, too many to correct on the DSP as well. It does the rows, and each pair's soft values go to the host, five bits each, a
 * word a tone (13,824 bytes a pair). Four pairs fill a slot of the USB stream, in shared memory where the DSP writes them: three such buffers, one after the other. The host sorts
 * and corrects them (service/ml_wide_host.c). A last, 13th slot a cycle has its numbers. The rows have little time to spare (~45 us of 51.4), so whatever the bridge does itself it does
 * while the DSP is at work.
 * 20 MHz goes the same way since 0.9.4: 50 rows of twice the length, so three pairs a slot, two slots a bank, eight of them and the numbers' a cycle. (Until then the DSP corrected these itself, each
 * pair with a scale of its own and a bank in the middle with half the passes: somebody else's packet of 0.3 ms cost a third of a bank's words) */
#define MLX_ROWS       ML_ROWS_N
#define MLX_ROWS_MOST  98u
#define MLX_IN         (ML_40 ? 4u : 3u)     /* pairs in a slot */
#define MLX_AT(r)      (((r) / 2u - 1u) % MLX_IN)     /* where a row's pair lies in its slot */
#define MLX_PAIR_BYTES 13824u
#define MLX_PAIRS_AT   0x1000u
#define MLX_MARK       0x4d570000u  /* in the header's word 6, | the slot's number 0..11 (20 MHz: 7), 14: nothing but the header, 15: the numbers */
#define MLX_BUFS       3u
#define MLX_DMA_BB     1229u        /* 10 us: a pair's DMA is over (4.3 us after its job) */
#define MLX_CHAIN_BB   18432u       /* 150 us of rows before the main loop turns again */
_Static_assert(MLX_ROWS_MOST + ML_QUIET <= ML_MOST && MLX_PAIRS_AT + 4u * MLX_PAIR_BYTES <= FIQ_TLM_OFF && MLX_PAIR_BYTES % 128u == 0u, "four pairs in a slot");
static const uint32_t g_mlx_buf[MLX_BUFS] = { AP_BOUNCE_BASE, AP_BOUNCE_BASE + FIQ_SLOT_BYTES, (uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE };
static struct {
    uint32_t taken, made, sent, flying, fly_ms;     /* buffers given out, filled, sent (all counted on); one is on its way, since */
    uint32_t open, q, have;                         /* the slot being filled, its pairs that are there */
    uint32_t due, due_q, due_have;                  /* one is full: its header is still to be written */
    uint32_t look, end_bb, lost, pairs;             /* the row just given to the DSP; when its last job ended; slots without a buffer; this cycle's pairs */
} g_mlx;
static void mlx_reset(void) { for (uint32_t i = 0u; i < sizeof g_mlx / 4u; i++) ((volatile uint32_t *)&g_mlx)[i] = 0u; }

/* A capture has been set going and its samples do not come: how many do, in 2.5 ms */
static void ml_still(uint32_t base) {
    const uint32_t four = g_b.ants == 4u, c = REG32(four ? DOOR2_WR_CNT : base + 0x5cu);
    for (const uint32_t t0 = bb_now(); bb_since(t0) < 307200u;) (void)s2_dwc3_poll(&g_usb);
    g_ml_still = (REG32(four ? DOOR2_WR_CNT : base + 0x5cu) - c) << 1 | 1u;
}
#define ML_REARM       3u           /* so often, 3 ms each; four antennas' capture that does not come at all: two, whose capture is another one, rather than no picture */
/* 0, or why not: 1 no schedule, 2 the rate, 3 the capture, 4 the ring's clock; | 0x10 the DSP stayed in its first program, | 0x20 it was busy */
static int ml_on(uint32_t base) {
    g_ml_wide = (g_ml_want & 4u) && (g_ml_wide_req & 5u) ? g_ml_wide_req : 0u;
    if (g_ml_wide) {
        (void)usb_tx_wait_duplex(200u, 0u);
        mlx_reset();
    }
    if (fpvos_wide_shape_of(ML_40 ? 40u : 20u, &g_b.t.s) != 0 || SCHED->enable != FPVOS_SCHED_MAGIC || SCHED->period_q8 < (1000u << 8)) return 1;
    iq_ring_stop(base);
    burst_ants(g_ml_four && (g_ml_want & 4u) ? 4u : 2u);
    g_ml.place = g_ml.err = 0;
    g_ml.errs = g_ml.ant = 0u;
    for (const uint32_t t0 = bb_now(); DSP_DMEM(DSP_MB + 4u) != 0u && bb_since(t0) < BURST_JOB_MAX_BB;) (void)s2_dwc3_poll(&g_usb);
    const uint32_t want_dsp = (g_ml_want & 2u) && g_dsp_state == DSP_RUNS && DSP_DMEM(DSP_MB + 4u) == 0u;
    uint32_t rate = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, ML_40 ? FPVOS_L1C_RATE_44M8 : FPVOS_L1C_RATE_22M4, burst_capture(), 0u); /* at the same time as: */
    if (want_dsp) dsp_other(DSP_MB_MAGIC ^ FPVOS_BURST_MAGIC);
    g_ml.dsp = want_dsp && g_dsp_state == DSP_RUNS && DSP_DMEM(DSP_MB) == (DSP_MB_MAGIC ^ FPVOS_BURST_MAGIC);
    g_ml.dec = g_ml.dsp && (g_ml_want & 4u);
    g_ml.quiet = g_ml.decoded = g_ml.words_bad = 0u;
    g_ml.on = 1u; /* (ml_off() undoes what there is of it) */
    const uint32_t dsp_why = (g_ml_want & 2u) && !g_ml.dsp ? (want_dsp ? 0x10u : 0x20u) : 0u;
    /* A capture that gives nothing: anew at once (seen on the bench up to 2026-12-29, rxdfe_fire_start_seq()) */
    for (uint32_t k = 1u;; k++) {
        if (l1c_lite_wait(rate) != FPVOS_L1C_OK) return (int)(2u | dsp_why);
        if (!burst_captures()) return (int)(3u | dsp_why);
        if (burst_clock(base) == 0 && !(g_ml_sick & (g_b.ants == 4u ? 1u : 2u))) break;
        ml_still(base);
        if (k >= ML_REARM) {
            if (g_b.ants != 4u) return (int)(4u | dsp_why);
            burst_ants(2u);
            k = 0u;
        }
        g_ml_rearm++;
        rate = l1c_lite_post(FPVOS_L1C_CMD_SET_RATE, ML_40 ? FPVOS_L1C_RATE_44M8 : FPVOS_L1C_RATE_22M4, burst_capture(), 0u);
    }
    if (g_ml_wide && !g_ml.dec) return (int)(2u | dsp_why);      /* (nothing to be done without the DSP) */
    if (g_ml_wide & 2u) {                        /* the bench's still ring: nothing writes there any more (four antennas' capture ends when two are asked for) */
        if (g_b.ants == 4u) (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_RATE, ML_40 ? FPVOS_L1C_RATE_44M8 : FPVOS_L1C_RATE_22M4, 0x03u, 0u);
        iq_ring_stop(base);
    }
    g_ml_why = dsp_why;
    if (g_ml.dsp) {
        BURST_DSP(FPVOS_BURST_AT_QUAD) = g_b.ants == 4u;
        g_ml_cov4 = g_b.ants == 4u ? ML_COV4 : 0u;
        fpvos_comb_init_n(&g_comb, g_b.ants, 0u);
        burst_lanes();
    }
    g_comb_on = 0u;
    g_b.job = BURST_NOTHING;
    g_ml.cycles = g_ml.late = g_ml.skipped = g_ml.resnaps = g_ml.worst = g_ml.hung = 0u;
    g_ml.period_q8 = SCHED->period_q8;
    g_ml.tx = SCHED->next_tx;
    g_ml.frac = SCHED->next_frac & 0xffu;
    g_ml.sched_d = 0;
    g_ml_desc = 0u;                              /* (the DSP's memory was loaded anew) */
    g_ml_off.n = 0u;
    ml_cycle();
    return 0;
}

/* The bridge's own look at a row: ML_PEEK samples of each antenna over its window, I^2 + Q^2 / 64 added up */
static void ml_peek(uint32_t r, uint32_t x) {
    uint32_t p0 = 0u, p1 = 0u;
    if (g_b.ants == 4u) {                        /* half as many of each */
        for (uint32_t a = 0u; a < 4u; a++) {
            uint32_t p = 0u;
            for (uint32_t k = 0u; k < ML_PEEK / 2u; k++) {
                const uint32_t v = REG32(burst_ring(x + k * (2u * ML_FFT / ML_PEEK)) + a * DOOR2_LANE_STRIDE);
                const int32_t i = (int16_t)(v & 0xffffu), q = (int16_t)(v >> 16);
                p += (uint32_t)(i * i + q * q) >> 5;
            }
            g_ml.pw[a][r] = p;
        }
        return;
    }
    for (uint32_t k = 0u; k < ML_PEEK; k++) {
        const volatile int16_t *v = (const volatile int16_t *)(uintptr_t)burst_ring(x + k * (ML_FFT / ML_PEEK));
        p0 += (uint32_t)((int32_t)v[0] * v[0] + (int32_t)v[1] * v[1]) >> 6;
        p1 += (uint32_t)((int32_t)v[2] * v[2] + (int32_t)v[3] * v[3]) >> 6;
    }
    g_ml.pw[0][r] = p0;
    g_ml.pw[1][r] = p1;
}

/* ---- the carrier: atan2 as a 32-bit fraction of a turn (CORDIC, 24 steps) */
static int32_t ml_atan2_q32(int64_t y, int64_t x) {
    static const uint32_t at[24] = { 536870912u, 316933406u, 167458907u, 85004756u, 42667331u, 21354465u, 10679838u, 5340245u, 2670163u,
                                     1335087u, 667544u, 333772u, 166886u, 83443u, 41722u, 20861u, 10430u, 5215u, 2608u, 1304u, 652u, 326u, 163u, 81u };
    uint32_t a = 0u;
    while (x > (1ll << 40) || x < -(1ll << 40) || y > (1ll << 40) || y < -(1ll << 40)) { x >>= 1; y >>= 1; }
    if (x < 0) { x = -x; y = -y; a = 0x80000000u; }   /* turned by half a turn */
    for (uint32_t i = 0u; i < 24u; i++) {
        const int64_t nx = y > 0 ? x + (y >> i) : x - (y >> i), ny = y > 0 ? y - (x >> i) : y + (x >> i);
        a = y > 0 ? a + at[i] : a - at[i];
        x = nx; y = ny;
    }
    return (int32_t)a;
}
/* Row r's prefix against its copy, antenna 0: the prefix's middle 128 samples (its window x starts ML_WIN_AT into the symbol).
 * One 32-bit read a sample (I, Q int16), no division per sample: live run 9 lost ~5 rows a cycle to a slower one. */
#define ML_CFO_N       128u
/* A sample of the strongest antenna, by its place in the ring */
static uint32_t ml_one(uint32_t i) {
    return g_b.ants == 4u ? IQ_RING_BASE + g_ml.ant * DOOR2_LANE_STRIDE + 4u * i : IQ_RING_BASE + 8u * i + 4u * g_ml.ant;
}
/* Where the row really is. The prefix (256 samples) equals the 256 that end the row; around its beginning and its end 64 samples are
 * multiplied with those 2,048 later: with the window in its place both have 32 that are alike, with it late the first more, the second fewer.
 * (The ring's place comes out up to ~60 samples off, and with four antennas its counter goes another way: measured by the signal, not guessed) */
#define ML_EDGE_N      64u
static void ml_edges(uint32_t x) {
    const uint32_t ring = g_b.ring;
    for (uint32_t e = 0u; e < 2u; e++) {
        uint32_t ia = (x + ring - ML_WIN_AT + e * (ML_SYMBOL - ML_FFT) - ML_EDGE_N / 2u + g_b.place) % ring, ib = (ia + ML_FFT) % ring;
        int32_t re = 0, im = 0, s[4] = { 0, 0, 0, 0 };
        for (uint32_t k = 0u; k < ML_EDGE_N; k++) {
            const uint32_t wa = REG32(ml_one(ia)), wb = REG32(ml_one(ib));
            const int32_t ar = (int16_t)(wa & 0xffffu), ai = (int16_t)(wa >> 16), br = (int16_t)(wb & 0xffffu), bi = (int16_t)(wb >> 16);
            re += (ar * br + ai * bi) >> 6;
            im += (ai * br - ar * bi) >> 6;
            s[0] += ar; s[1] += ai; s[2] += br; s[3] += bi;
            if (++ia == ring) ia = 0u;
            if (++ib == ring) ib = 0u;
        }
        re -= (int32_t)(((int64_t)s[0] * s[2] + (int64_t)s[1] * s[3]) >> 12);   /* less the antenna's own offset: ml_cfo_add() */
        im -= (int32_t)(((int64_t)s[1] * s[2] - (int64_t)s[0] * s[3]) >> 12);
        g_ml.tk[2u * e] += re >> 4;
        g_ml.tk[2u * e + 1u] += im >> 4;
    }
    g_ml.tk_n++;
}
static uint32_t ml_size(int32_t x, int32_t y) { /* |x + i y|, within 4 % */
    const uint32_t a = (uint32_t)(x < 0 ? -x : x), b = (uint32_t)(y < 0 ? -y : y), m = a > b ? a : b, n = a > b ? b : a;
    const uint32_t l = m - m / 8u + n / 2u;
    return l > m ? l : m;
}
static void ml_edges_end(void) {
    uint64_t most = 0u;                          /* the strongest antenna, for the next cycle */
    for (uint32_t a = 0u; a < g_b.ants; a++) {
        uint64_t s = 0u;                         /* what it has over the quiet row: an antenna with a large offset of its own is not a strong one */
        const uint32_t q = g_ml.pw[a][ML_ROWS_N] != 0xffffffffu ? g_ml.pw[a][ML_ROWS_N] : 0u;
        for (uint32_t r = 10u; r < 40u; r++) if (g_ml.pw[a][r] != 0xffffffffu && g_ml.pw[a][r] > q) s += g_ml.pw[a][r] - q;
        if (s > most) { most = s; g_ml.ant = a; }
    }
    if (!g_ml.there || g_ml.tk_n < 2u || g_ml_noalign) return;
    const uint32_t a = ml_size(g_ml.tk[0], g_ml.tk[1]) >> 8, b = ml_size(g_ml.tk[2], g_ml.tk[3]) >> 8;
    g_ml_edge[0] = a;
    g_ml_edge[1] = b;
    if (a + b < 4u) return;
    const int32_t late = (int32_t)(ML_EDGE_N / 2u * 16u) * ((int32_t)a - (int32_t)b) / (int32_t)(a + b); /* 1/16 samples */
    g_ml.err += (late - g_ml.err) / 4;
    if (++g_ml.errs < 8u) return;
    g_ml.errs = 0u;
    /* More than ~30 samples off it says no more than which way (up to ~250 in our recordings). At 40 MHz the place is not known as well
     * beforehand: 48 at once then, and the carrier, measured at the wrong place until now, anew */
    if (ML_40 && (g_ml.err > 22 * 16 || g_ml.err < -22 * 16)) {
        g_ml.place += g_ml.err > 0 ? -48 : 48;
        g_ml.place = g_ml.place > 400 ? 400 : g_ml.place < -400 ? -400 : g_ml.place;
        g_ml.err = 0;
        g_ml.cfo_n = 0u;
        return;
    }
    const int32_t room = (g_ml_fine ? 2 : 6) * 16;
    if (g_ml.err > room || g_ml.err < -room) { /* back by what it is late; it stays if it is within 6 samples: there is room for that */
        const int32_t to = g_ml.place - g_ml.err / 16;
        g_ml.place = to > 400 ? 400 : to < -400 ? -400 : to;
        g_ml.err = 0;
    }
}
/* Each run's mean is taken off: a constant offset of the antenna's own (up to 96 % of the power in recorded bursts, 2026-12-28) is like itself 2,048
 * samples later too, reads as -5,060 Hz here, and pulled the carrier up to 3.7 kHz away: banks lost, 16-QAM first */
static void ml_cfo_add(uint32_t x) {
    const uint32_t ring = g_b.ring;
    uint32_t ia = (x - ML_WIN_AT + 64u + g_b.place) % ring, ib = ia + ML_FFT;
    if (ib >= ring) ib -= ring;
    int64_t re = 0, im = 0;
    int32_t s[4] = { 0, 0, 0, 0 };
    for (uint32_t k = 0u; k < ML_CFO_N; k++) {
        const uint32_t wa = REG32(ml_one(ia)), wb = REG32(ml_one(ib));
        const int32_t ar = (int16_t)(wa & 0xffffu), ai = (int16_t)(wa >> 16), br = (int16_t)(wb & 0xffffu), bi = (int16_t)(wb >> 16);
        re += ar * br + ai * bi;
        im += ai * br - ar * bi;
        s[0] += ar; s[1] += ai; s[2] += br; s[3] += bi;
        if (++ia == ring) ia = 0u;
        if (++ib == ring) ib = 0u;
    }
    _Static_assert(ML_CFO_N == 128u, "the mean's shift");
    g_ml.cfo_re += re - (((int64_t)s[0] * s[2] + (int64_t)s[1] * s[3]) >> 7);
    g_ml.cfo_im += im - (((int64_t)s[1] * s[2] - (int64_t)s[0] * s[3]) >> 7);
}
/* Where the VTX's carrier is, a sample's turn: at 44.8 MS/s half of it */
static int32_t ml_carrier(void) { return (g_ml_step ? g_ml_step : ML_STEP) / (ML_40 ? 2 : 1); }
/* At the cycle's end: the carrier, modulo 2^21 turn steps (fs / 2048), against the one used; smoothed */
static void ml_cfo_end(void) {
    if (!g_ml.there || (!g_ml.cfo_re && !g_ml.cfo_im)) return;   /* only from cycles with the VTX */
    const int32_t meas = -(ml_atan2_q32(g_ml.cfo_im, g_ml.cfo_re) / (int32_t)ML_FFT);   /* f / fs * 2^32, modulo 2^21 */
    const int32_t base = ml_carrier();
    int32_t d = (int32_t)(((uint32_t)(meas - base)) << 11) >> 11;                        /* into +-2^20 */
    g_ml.cfo_last = d;
    g_ml.cfo_est = g_ml.cfo_n ? g_ml.cfo_est + (d - g_ml.cfo_est) / 8 : d;
    g_ml.cfo_n++;
}

/* The receiver's gain in Moonlight mode, once a cycle at its end: link mode leaves it low when the VTX is close, so rows came at
 * ~53 dB over a converter floor ~36 dB (EVM ~-13 dB). Aim the rows (the peeks' mean I^2 + Q^2) at ~70 dB, a 2 dB step at a time. */
#define ML_AGC_LO      5000000u   /* 67 dB */
#define ML_AGC_HI      20000000u  /* 73 dB */
#define ML_AGC_MOST    4u         /* the most gain: step 4 = +37 dB */
static __attribute__((unused)) void ml_agc(void) {
    if (!g_ml.go || g_ml.agc_wait) { if (g_ml.agc_wait) g_ml.agc_wait--; return; }
    uint32_t sum = 0u, n = 0u;   /* (no 64-bit division here): 60 at most, each >> 6 */
    for (uint32_t r = 10u; r < 40u; r++) if (g_ml.pw[0][r] != 0xffffffffu && g_ml.pw[0][r]) { sum += (g_ml.pw[0][r] >> 6) + (g_ml.pw[1][r] >> 6); n += 2u; }
    if (!n) return;
    const uint32_t mean = sum / n << 6;
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    uint32_t st[4], packed = 0u; const int change = mean < ML_AGC_LO ? -1 : mean > ML_AGC_HI ? 1 : 0;
    if (!change) return;
    for (uint32_t a = 0u; a < 4u; a++) {
        int32_t v = (int32_t)mb->gain_idx[a] + (a < 2u ? change : 0);
        if (v < (int32_t)ML_AGC_MOST) v = (int32_t)ML_AGC_MOST;
        if (v > 43) v = 43;
        st[a] = (uint32_t)v; packed |= st[a] << (8u * a);
    }
    if (st[0] == mb->gain_idx[0] && st[1] == mb->gain_idx[1]) return;
    (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, 0x03u, packed, 0u);
    g_ml.agc_wait = 4u;
}

/* ---- the decoding */
/* The antennas' own offsets in this burst (ml_offset.h), from its first row, then again from its first two: into the DSP's table, and into what is put back there */
static int32_t  g_ml_off_sum[8], g_ml_off_used[8], g_ml_off_was[8];
static uint32_t g_ml_off_err, g_ml_off_errw;   /* seen by the quiet row behind the burst: off by, and the way before 0.5.4 (1/16 steps, all axes) */
static void ml_offsets(uint32_t rows) {
    const uint32_t sums = burst_raw() + 4u * (1u + g_b.ants * g_b.ants);
    for (uint32_t i = 0u; i < 2u * g_b.ants; i++) {
        g_ml_off_sum[i] = (rows == 1u ? 0 : g_ml_off_sum[i]) + (int32_t)BURST_DSP(sums + 4u * i);
        g_ml_off_used[i] = mlo_say(&g_ml_off, i, g_ml_off_sum[i], (uint32_t)g_b.cov.p[i / 2u] / 88u, rows, FPVOS_WIDE_TAKEN);
    }
}
static void ml_offsets_to(uint32_t times) {
    for (uint32_t a = 0u; a < g_b.ants; a++) {
        const int32_t re = g_ml_off_used[2u * a] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN, im = g_ml_off_used[2u * a + 1u] * (1 << times) / (int32_t)FPVOS_WIDE_TAKEN;
        BURST_DSP(FPVOS_BURST_AT_DC + 4u * a) = ((uint32_t)re & 0xffffu) | (uint32_t)im << 16;
    }
}
/* The noise the weights go by: the quietest of the last three quiet rows. Somebody else's packet in one of them (at 5.8 GHz every few seconds) is not there any
 * more in the burst 7 ms later, but turned the weights away from the antennas that heard it (five times the losses in such seconds, live 2026-12-29) */
static fpvos_comb_cov g_ml_q[3];
static uint32_t g_ml_qp[3], g_ml_qn, g_ml_qgain;
static void ml_quietest(void) {
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    const uint32_t gain = (uint32_t)mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8 | (uint32_t)mb->gain_idx[2] << 16 | (uint32_t)mb->gain_idx[3] << 24;
    if (gain != g_ml_qgain || !g_ml_off.n) { g_ml_qgain = gain; g_ml_qn = 0u; }      /* another gain, another noise */
    const uint32_t at = g_ml_qn % 3u;
    fpvos_comb_cov_copy(&g_ml_q[at], &g_b.quiet);
    g_ml_qp[at] = g_b.quiet_p;
    g_ml_qn++;
    uint32_t best = at;
    for (uint32_t k = 0u; k < 3u && k < g_ml_qn; k++) if (g_ml_qp[k] < g_ml_qp[best]) best = k;
    if (best != at) { fpvos_comb_cov_copy(&g_b.quiet, &g_ml_q[best]); g_b.quiet_p = g_ml_qp[best]; }
}
static fpvos_comb_cov g_ml_seen[2];            /* what this burst's weights are made from: its first row, the quiet one */
static uint32_t g_ml_how, g_ml_weigh_bb;    /* the way of this burst; how long it took */
/* Row 0 is the VTX's: the antennas' weights, the offsets and the carrier for the burst, as burst_begin() */
static void ml_begin(void) {
    uint32_t loud = 0u;
    for (uint32_t a = 0u; a < g_b.ants; a++) if ((uint32_t)g_b.cov.p[a] / 88u > loud) loud = (uint32_t)g_b.cov.p[a] / 88u;
    fpvos_comb_forget(&g_comb);
    g_comb.least[0] = g_b.quiet_p;
    fpvos_comb_cov_copy(&g_comb.quiet[0], &g_b.quiet);
    fpvos_comb_cov_copy(&g_ml_seen[0], &g_b.cov);
    fpvos_comb_cov_copy(&g_ml_seen[1], &g_b.quiet);
    /* MLW_JOINT: with what the antennas hear alike in the quiet row (ml_joint.h); MLW_AB: by turns with MLW_BURST, a burst each, so that both have the same air */
    g_ml_how = g_ml_weigh == MLW_TURNS ? g_ml.cycles & 3u : g_ml_weigh == MLW_AB ? g_ml.cycles & 1u ? MLW_JOINT : MLW_BURST : g_ml_weigh;
    g_ml_way = g_ml_part == 2u ? g_ml.cycles & 1u : g_ml_part;
    const uint32_t t0 = REG32(BB_TIMER_0);
    if (g_ml_how == MLW_JOINT && g_b.ants == 4u) {
        mlw_noise(MLW_FLOOR, &g_b.cov, &g_comb.quiet[0], g_b.ants);
        if (!mlj_weigh(&g_comb, &g_b.cov)) fpvos_comb_weigh(&g_comb, &g_b.cov, 3);
    } else {
        mlw_noise(g_ml_how, &g_b.cov, &g_comb.quiet[0], g_b.ants);
        fpvos_comb_weigh(&g_comb, &g_b.cov, 3);
    }
    g_ml_weigh_bb = bb_since(t0);
    ml_offsets(1u);
    uint32_t times = fpvos_burst_times(loud);
    for (uint32_t i = 0u; i < 2u * g_b.ants; i++) {
        const int32_t v = g_ml_off_used[i] < 0 ? -g_ml_off_used[i] : g_ml_off_used[i];
        while (times && (v / (int32_t)FPVOS_WIDE_TAKEN) << times > 7500) times--;
    }
    ml_offsets_to(times);
    g_b.times = times;
    if (g_ml_ant) {                              /* one antenna alone: no flat sum of two whose paths differ (notches across the band) */
        const uint32_t a = g_ml_ant - 1u;
        for (uint32_t o = 0u; o < g_b.ants; o++) if (o != a) g_comb.w[o][0] = g_comb.w[o][1] = 0;
        if (!g_comb.w[a][0] && !g_comb.w[a][1]) g_comb.w[a][0] = 8192;
    }
    g_b.turned = ml_carrier() + g_ml.cfo_est;
    fpvos_burst_turns_n(g_b.turned, (const int32_t (*)[2])g_comb.w, g_b.ants, ML_SYMBOL, times, &BURST_DSP(FPVOS_BURST_AT_TURNS));
}
static void ml_row_job(uint32_t r, uint32_t flags) {
    if ((r & 1u) && r >= 3u && g_ml.even == r && !(g_ml.rb_arm && !g_ml_rb_pair && r == g_ml_rb_row + 1u)) flags |= 4u;   /* (a readback keeps r0+1's row) */
    flags |= 2u;   /* the turns rebuilt for every row, as in the simulator that decodes: rows after other jobs drifted (readback, 2026-12-26) */
    g_ml.job_row = r;
    g_ml.job_pair = flags & 4u;
    burst_job(BURST_WINDOWS, 2u, burst_ring(g_ml.at[r]), r | flags << 8, IQ_RING_BASE + burst_bytes(), burst_bytes());
}
static void ml_chunk(void) {
    const uint32_t k = g_ml.bank, p = g_ml.pair;
    /* a3 is the job's pool of passes, spent word by word. fpvOS's sizing (20 us a pass, 12 a pair, the time left before 2.5 ms behind)
     * left live banks ~0-30 passes, and they need ~70-100 (replayed captures in the simulator, 2026-12-26: 0 passes = 48/48 failing,
     * 24 = ~60 % failing, 144 = all corrected; ~8 us a pass here). So a fixed pool, cut only near the ring's end (3.8 ms). */
    const int32_t behind = g_ml.row < ML_ALL ? burst_from(burst_now(), ml_x(g_ml.row)) : 0;
    /* the passes that fit before the next row is 3.0 ms behind (the ring keeps 3.8): ~215 us a bank job and ~11 us a pass here (live run,
     * 2026-12-26: 144 passes took up to 1.8 ms, four of those do not fit a 7.16 ms cycle with its rows, ~400 rows a second came late) */
    /* Every bank the same pool (OP_ML 0x8C, default ML_POOL), cut only when the rows near the ring's end (3.6 ms of its 4.0): with the cut at
     * 3.0 ms, bank 0 got its 96 and the banks after it, behind from the job before, ~0, so they failed 47/48 words (live, 2026-12-26) */
    const uint32_t pool = g_ml_pool ? g_ml_pool : ML_POOL;
    const int32_t left_us = (g_b.ants == 4u ? 1600 : 3600) - (behind > 0 ? behind * 10 / 224 : 0) - 215;
    const uint32_t passes = left_us <= 0 ? 0u : (uint32_t)left_us / 9u > pool ? pool : (uint32_t)left_us / 9u;   /* (8.1 us a pass, 213 a job without: the simulator) */
    g_ml.pool_got[k] = passes;
    BURST_DSP(DSP_MB + 0x18u) = p + ML_PAIRS_NOW >= ML_PAIRS_NOW ? ML_OUT_HEAD(k) : 0u;
    burst_job(BURST_CORRECT, 3u, (uint32_t)TG_S2DSP_DSP_BURST_CELLS_BASE + g_ml_cells_at + ML_CELLS * p, p | ML_PAIRS_NOW << 8, ML_OUT(k) + ML_PAIR_BYTES * p, passes);
}
/* A whole bank's rows into the next slot, the moment the bank is complete (they are fresh in the ring then; by the cycle's end only part
 * of bank 3 is left): one antenna, from 64 samples before its first row, 8-bit I/Q (>> 4) at slot + 0x1040, numbers at slot + 0xF80 */
#define ML_CAP_N       27712u
/* 4 ring samples (both antennas, 8 words) in one burst: word-by-word reads were too slow, the ring's writer overtook the copy (live) */
__attribute__((noinline))
static void ml_ld8(uint32_t src, uint32_t *v) {
    __asm__ volatile(
        "ldmia %0, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        "stmia %1, {r2, r3, r4, r5, r6, r8, r9, r12}\n\t"
        : : "r"(src), "r"(v)
        : "r2", "r3", "r4", "r5", "r6", "r8", "r9", "r12", "memory");
}
static uint32_t ml_pack2(uint32_t a, uint32_t b) {   /* two samples' I/Q int16 -> four int8 (>> 4) */
    int32_t v[4] = { (int16_t)(a & 0xffffu) >> 4, (int16_t)(a >> 16) >> 4, (int16_t)(b & 0xffffu) >> 4, (int16_t)(b >> 16) >> 4 };
    uint32_t o = 0u;
    for (uint32_t j = 0u; j < 4u; j++) { const int32_t c = v[j] > 127 ? 127 : v[j] < -127 ? -127 : v[j]; o |= ((uint32_t)c & 0xffu) << (8u * j); }
    return o;
}
/* Row by row, as each is taken (fresh in the ring: at the bank's end the bridge can be ~3.7 ms behind, and the ring's writer overtook a
 * copy of the whole bank). Row n of the bank: 2,304 samples ending at its window's end, so the rows join up; from 64 (+ up to 3) samples
 * before the bank's first row. One in 8 cycles is armed; a late or skipped row drops that capture. */
static void ml_cap_row(uint32_t r, uint32_t x) {
    const uint32_t k = g_ml_cap_bank, ring = g_b.ring;
    if (!g_ml.cap_arm || g_ml.cap_rows >= 12u || r != 2u + 12u * k + g_ml.cap_rows || !g_ml_slot_next) return;   /* 12 rows: it went on past the slot's end before (2026-12-26) */
    if (g_ml.cap_rows == 0u) {
        uint32_t i = (x - ML_WIN_AT - 64u + g_b.place) % ring;
        g_ml.cap_back = i % 4u;
        g_ml.cap_i0 = i - g_ml.cap_back;
    }
    const uint32_t ant = g_ml_cap_ant == 4u ? (g_ml.cap_rows & (g_b.ants - 1u)) : g_ml_cap_ant == 2u ? (g_ml_cap_i & (g_b.ants - 1u)) : g_ml_cap_ant;
    uint32_t i = g_ml.cap_i0 + g_ml.cap_rows * ML_SYMBOL;
    while (i >= ring) i -= ring;
    volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(g_ml_slot_next + 0x1040u + g_ml.cap_rows * 2u * ML_SYMBOL);
    uint32_t v[8];
    if (g_b.ants == 4u) {
        for (uint32_t n = 0u; n < ML_SYMBOL / 8u; n++) { /* (i and the ring are whole 4s) */
            uint32_t u[8];
            if (i + 8u <= ring) ml_ld8(IQ_RING_BASE + ant * DOOR2_LANE_STRIDE + 4u * i, u);
            else for (uint32_t j = 0u; j < 8u; j++) u[j] = REG32(IQ_RING_BASE + ant * DOOR2_LANE_STRIDE + 4u * ((i + j) % ring));
            for (uint32_t j = 0u; j < 4u; j++) dst[4u * n + j] = ml_pack2(u[2u * j], u[2u * j + 1u]);
            i += 8u;
            if (i >= ring) i -= ring;
        }
        g_ml.cap_rows++;
        return;
    }
    for (uint32_t n = 0u; n < ML_SYMBOL / 4u; n++) {
        ml_ld8(IQ_RING_BASE + 8u * i, v);
        dst[2u * n] = ml_pack2(v[ant], v[2u + ant]);
        dst[2u * n + 1u] = ml_pack2(v[4u + ant], v[6u + ant]);
        i += 4u;
        if (i >= ring) i -= ring;
    }
    g_ml.cap_rows++;
}
/* Readback: a row's raw samples (both antennas, 16-bit), 2,320 from up to 15 + 272 before its window to its window's end (written) */
#define ML_RB_RAW      18560u     /* 2,320 samples x 8 B, 145 x 128 */
#define ML_RB_TONES    7040u      /* the DSP's TONES (0x1E840, 6,912 B) from 0x1E800 */
static void ml_rb_raw(uint32_t r, uint32_t x) {
    if (!g_ml.rb_arm || !g_ml_slot_next || (r != g_ml_rb_row && r != g_ml_rb_row + 1u)) return;
    const uint32_t h = r - g_ml_rb_row, ring = g_b.ring;
    if (g_ml_rb_pair) {                          /* antenna 0's window exactly (it ends at the window's end: written) */
        uint32_t i = (x + g_b.place) % ring;
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(g_ml_slot_next + 0x1040u + h * 8192u);
        for (uint32_t n = 0u; n < ML_FFT; n++) {
            dst[n] = REG32(IQ_RING_BASE + 8u * i);
            if (++i == ring) i = 0u;
        }
        g_ml.rb_off[h] = 0u;
        g_ml.rb_got |= 1u << h;
        return;
    }
    const uint32_t ix = (x + g_b.place) % ring;
    uint32_t i = (ix + ring - 272u) % ring;
    i -= i % 16u;
    g_ml.rb_off[h] = (ix + ring - i) % ring;
    const uint32_t to = g_ml_slot_next + 0x1040u + h * ML_RB_RAW, n1 = ring - i < 2320u ? ring - i : 2320u;
    fast_copy32(to, IQ_RING_BASE + 8u * i, 8u * n1);
    if (n1 < 2320u) fast_copy32(to + 8u * n1, IQ_RING_BASE, 8u * (2320u - n1));
    g_ml.rb_got |= 1u << h;
}
static void ml_rb_tones(uint32_t r) {
    if (!g_ml.rb_arm || !g_ml_slot_next || (r != g_ml_rb_row && r != g_ml_rb_row + 1u) || !(g_ml.rb_got >> (r - g_ml_rb_row) & 1u)) return;
    if (g_ml_rb_pair) {
        if (r != g_ml_rb_row + 1u || !g_ml.job_pair || (g_ml.rb_got & 3u) != 3u) return;
        const uint32_t base = g_ml_slot_next + 0x1040u + 2u * 8192u;
        fast_copy32(base, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x14000u, 5u * 0x1b00u);
        fast_copy32(base + 5u * 0x1b00u, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x480u, 640u);
        fast_copy32(base + 5u * 0x1b00u + 640u, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0xaa80u, 128u);
        volatile uint32_t *c = (volatile uint32_t *)(uintptr_t)(g_ml_slot_next + 0x0f80u);
        c[0] = 0x4d4c5250u;                     /* 'MLRP' */
        c[1] = g_ml_rb_row;
        c[4] = g_ml.cycles;
        c[5] = (uint32_t)g_b.turned;
        c[6] = g_b.times;
        c[7] = ((uint32_t)g_comb.w[0][0] & 0xffffu) | (uint32_t)g_comb.w[0][1] << 16;
        c[8] = ((uint32_t)g_comb.w[1][0] & 0xffffu) | (uint32_t)g_comb.w[1][1] << 16;
        g_ml.cap_this = 1u;
        g_ml_rb_left--;
        return;
    }
    const uint32_t h = r - g_ml_rb_row, base = g_ml_slot_next + 0x1040u + 2u * ML_RB_RAW;
    fast_copy32(base + h * ML_RB_TONES, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x1e800u, ML_RB_TONES);
    g_ml.rb_got |= 4u << h;
    if ((g_ml.rb_got & 15u) == 15u) {             /* both: the tables as the DSP has them, the shift, the numbers */
        fast_copy32(base + 2u * ML_RB_TONES, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x480u, 640u);
        fast_copy32(base + 2u * ML_RB_TONES + 640u, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0xaa80u, 128u);
        volatile uint32_t *c = (volatile uint32_t *)(uintptr_t)(g_ml_slot_next + 0x0f80u);
        c[0] = 0x4d4c5242u;                     /* 'MLRB' */
        c[1] = g_ml_rb_row;
        c[2] = g_ml.rb_off[0];
        c[3] = g_ml.rb_off[1];
        c[4] = g_ml.cycles;
        c[5] = (uint32_t)g_b.turned;
        c[6] = g_b.times;
        c[7] = ((uint32_t)g_comb.w[0][0] & 0xffffu) | (uint32_t)g_comb.w[0][1] << 16;
        c[8] = ((uint32_t)g_comb.w[1][0] & 0xffffu) | (uint32_t)g_comb.w[1][1] << 16;
        c[9] = g_ml.at[g_ml_rb_row];
        c[10] = g_ml.at[g_ml_rb_row + 1u];
        c[11] = g_b.place;
        c[12] = g_b.ring;
        for (uint32_t k = 13u; k < 16u; k++) c[k] = 0u;
        g_ml.cap_this = 1u;                     /* (the slot's banks are left out, its mark kept) */
        g_ml_rb_left--;
    }
}

/* The bank is complete: its capture, if all its 12 rows went in */
static void ml_capture(uint32_t k) {
    if (!g_ml.cap_arm || k != g_ml_cap_bank || g_ml.cap_rows != 12u || !g_ml_slot_next) return;
    volatile uint32_t *c = (volatile uint32_t *)(uintptr_t)(g_ml_slot_next + 0x0f80u);
    c[0] = 0x4d4c424bu;                         /* 'MLBK' */
    c[1] = 1u;
    c[2] = k;
    c[3] = g_ml_cap_ant == 2u ? (g_ml_cap_i & (g_b.ants - 1u)) : g_ml_cap_ant;   /* (4: by turns, a row each) */
    c[4] = 12u * ML_SYMBOL | g_ml.cap_back << 16;
    c[8] = g_ml.cycles;
    c[9] = (uint32_t)burst_from(burst_now(), g_ml.at[2u + 12u * k]);
    c[15] = g_ml_cap_i;
    /* the DSP's inputs for this bank, after the samples (+ 55,424): its turn table / DC / scale block, the stored shift, the rows' windows */
    {
        const uint32_t t = g_ml_slot_next + 0x1040u + 55424u;
        fast_copy32(t, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x480u, 640u);
        volatile uint32_t *m = (volatile uint32_t *)(uintptr_t)(t + 640u);
        for (uint32_t a = 0u; a < 4u; a++) m[a] = ((uint32_t)g_comb.w[a][0] & 0xffffu) | (uint32_t)g_comb.w[a][1] << 16;
        for (uint32_t i = 0u; i < 8u; i++) m[4u + i] = (uint32_t)g_ml_seen[i >> 2].p[i & 3u];
        m[12] = g_ml_how;
        m[13] = (uint32_t)g_b.turned;
        for (uint32_t i = 14u; i < 32u; i++) m[i] = 0u;
        volatile uint32_t *w = (volatile uint32_t *)(uintptr_t)(t + 768u);
        for (uint32_t r = 0u; r < 12u; r++) w[r] = g_ml.at[2u + 12u * k + r];
        w[12] = g_ml.at[2u + 12u * k] - ML_WIN_AT - 64u - g_ml.cap_back;   /* the first sample's place */
        for (uint32_t r = 13u; r < 32u; r++) w[r] = 0u;
    }
    g_ml.cap_this = 1u;
    g_ml_cap_left--;
    g_ml_cap_i++;
}
static void ml_done(uint32_t kind, uint32_t took) {
    if (kind == BURST_MEASURE) {
        if (g_ml.job_row == ML_FIRST + 1u) {     /* the second row: the offsets once more, for all rows from this one on */
            ml_offsets(2u);
            ml_offsets_to(g_b.times);
            for (uint32_t a = 0u; g_ml_kept && a < g_b.ants; a++) g_ml_keep[(FPVOS_BURST_AT_DC - 0x480u) / 4u + a] = BURST_DSP(FPVOS_BURST_AT_DC + 4u * a);
            g_ml.need1 = 1u;
            return;
        }
        fpvos_comb_read_n((const volatile int32_t *)(uintptr_t)&BURST_DSP(burst_raw()), g_b.ants, &g_b.cov);
        const uint32_t p = burst_power();
        if (g_ml.job_row >= ML_ROWS_N) {
            burst_quiet(p, 1u);
            ml_quietest();
            g_ml_off_err = g_ml_off_errw = 0u;
            for (uint32_t i = 0u; i < 2u * g_b.ants; i++) {
                if (g_ml.go) {
                    g_ml_off_err += mlo_off(g_b.quiet_sum[i], g_ml_off_used[i]) * 16u / FPVOS_WIDE_TAKEN;
                    g_ml_off_errw += mlo_off(g_b.quiet_sum[i], g_ml_off_was[i]) * 16u / FPVOS_WIDE_TAKEN;
                }
                g_ml_off_was[i] = g_b.quiet_sum[i];
            }
            mlo_keep(&g_ml_off, g_b.quiet_sum, 2u * g_b.ants);
            g_ml.quiet = 1u;
            return;
        }
        g_ml.p0 = p;
        /* Somebody else's packets in the quiet rows hide a burst that can be read all the same: live 8 % of all bursts were left out that way (2026-12-29). So once the VTX is there
         * its place is read on for ML_HELD cycles after it last stood out; without it the host finds nothing right, and what follows it (place, carrier) stays as it is */
        g_ml.there = g_ml.quiet && !(g_ml_nobody && (!g_ml_force || (g_ml.cycles >> 7 & 1u))) && (g_ml_force || p / 4u > g_b.quiet_p);
        if (g_ml.there) g_ml.held = ML_HELD;
        else if (g_ml.held && p / 2u <= g_b.quiet_p) g_ml.held--;
        g_ml.go = g_ml.there || (g_ml.quiet && g_ml.held);
        if (g_ml.go) {
            ml_begin();
            g_ml.need0 = 1u;
        }
    } else if (kind == BURST_WINDOWS) {
        const uint32_t r = g_ml.job_row;
        if (r == ML_FIRST) {
            for (uint32_t i = 0u; i < ML_KEEP; i++) g_ml_keep[i] = DSP_DMEM(0x480u + 4u * i);
            g_ml_keep_upc = DSP_DMEM(0xaa80u);
            g_ml_kept = 1u;
        }
        ml_rb_tones(r);
        if (took > g_ml.rtook) g_ml.rtook = took;
        g_ml.rows++;
        if (!(r & 1u)) {
            g_ml.even = r + 1u;
            return;
        }
        if (!g_ml.job_pair) return;
        const uint32_t k = (r / 2u - 1u) / 6u;
        if (k < ML_BANKS && ++g_ml.pairs_in[k] == 6u && (r - 13u) % 12u == 0u && !(g_ml_skip >> k & 1u)) {
            g_ml.bank = k;
            g_ml.pair = 0u;
            ml_capture(k);
        }
    } else {
        if (took > g_ml.btook) g_ml.btook = took;
        g_ml.pair += ML_PAIRS_NOW;
        if (g_ml.pair < ML_PAIRS_NOW) return;
        const uint32_t k = g_ml.bank;
        uint32_t bad = 0u;
        for (uint32_t p = 0u; p < ML_PAIRS_NOW; p++) {
            const uint32_t f = REG32(ML_OUT_HEAD(k) + 4u * (FPVOS_BURST_NUM_WORDS + FPVOS_BURST_H_FAILS + p));
            bad += ((f & 0xfffu) != 0u) + ((f >> 16) != 0u);
        }
        g_ml.fails[k] = bad;
        if (g_ml_cap_lost == 1u && g_ml.cap_this && k == g_ml_cap_bank) {
            if (bad == 0u && (g_ml.cycles & 0xfcu)) { /* a good one: kept only now and then */
                REG32(g_ml_slot_next + 0x0f80u) = 0u;
                g_ml.cap_this = 0u;
                g_ml_cap_left++;
                g_ml_cap_i--;
            } else REG32(g_ml_slot_next + 0x0f80u + 24u) = bad;
        }
        if (g_ml_cap_lost == 2u && g_ml_cap_left && k == 0u && g_ml_cap_bank >= 2u && bad == 2u * ML_PAIRS_NOW && g_ml.row <= 2u + 12u * g_ml_cap_bank) {
            g_ml.cap_arm = 1u;                  /* a lost burst: a later bank of it, as it came */
            g_ml.cap_rows = 0u;
        }
        if (g_ml_kept && !g_ml_norestore) {
            for (uint32_t i = 0u; i < ML_KEEP; i++) DSP_DMEM(0x480u + 4u * i) = g_ml_keep[i];
            DSP_DMEM(0xaa80u) = g_ml_keep_upc;
        }
        g_ml.banks |= 1u << k;
        g_ml.decoded++;
        g_ml.words_bad += bad;
        g_ml.bank = ML_BANKS;
    }
}
static uint32_t ml_step_dec(void) {
    if (g_b.job) {
        const uint32_t kind = g_b.job;
        if (BURST_DSP(DSP_MB + 4u) != 0u) {
            if (bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) return 0u;
            g_ml.hung++; /* the DSP is gone: the bridge's own looks from here on */
            g_ml.dsp = g_ml.dec = 0u;
            g_b.job = BURST_NOTHING;
            return 0u;
        }
        const uint32_t took = bb_since(g_b.job_bb);
        if (kind == BURST_CORRECT && took < g_ml_bank_bb) return 0u;
        if (took > g_ml.took) g_ml.took = took;
        g_ml.took_sum += took;
        g_ml.jobs++;
        g_b.job = BURST_NOTHING;
        ml_done(kind, took);
    }
    if (g_ml.need0) {
        g_ml.need0 = 0u;
        ml_row_job(ML_FIRST, 3u);
        return 0u;
    }
    if (g_ml.need1) {
        g_ml.need1 = 0u;
        ml_row_job(ML_FIRST + 1u, 0u);
        return 0u;
    }
    const uint32_t now = burst_now();
    /* A bank's words at once, before any other job (they share the DSP's memory). The last bank's wait for the two quiet rows behind it, 0.2 ms: then nothing is
     * left to take from the ring until the next burst, and it may have all the passes it wants. Before them it got ~20 when the banks before had been hard ones,
     * and a clean bank needs 24 (live 2026-12-29: half of the lost banks) */
    if (g_ml.bank < ML_BANKS && (g_ml.bank != ML_BANKS - 1u || g_ml.row >= ML_ALL)) {
        ml_chunk();
        return 0u;
    }
    while (g_ml.row < ML_ALL) {
        const uint32_t r = g_ml.row, x = ml_x(r) & (g_b.ants == 4u ? ~3u : ~1u); /* (its DMA takes whole 16 bytes) */
        const int32_t d = burst_from(now, x);
        if (d < (int32_t)(ML_FFT + g_b.lag + g_ml_margin)) return 0u;   /* (+ the margin: OP_ML 0x88) */
        g_ml.lag[r] = (uint32_t)d;
        g_ml.at[r] = x;
        if ((uint32_t)d > g_ml.worst) g_ml.worst = (uint32_t)d;
        g_ml.row++;
        if (d > (int32_t)(g_b.ring - ML_SAFE)) { /* written over by now */
            g_ml.late++;
            g_ml.pw[0][r] = g_ml.pw[1][r] = g_ml.pw[2][r] = g_ml.pw[3][r] = 0xffffffffu;
            g_ml.even = 0u;
            continue;
        }
        ml_peek(r, x);
        ml_cap_row(r, x);
        ml_rb_raw(r, x);
        if (r >= 17u && r <= 37u && r % 10u == 7u && g_ml.at[r - 1u]) ml_cfo_add(g_ml.at[r - 1u]);   /* rows 16, 26, 36 */
        if (r >= 12u && r <= 42u && r % 10u == 2u && g_ml.at[r - 1u]) ml_edges(g_ml.at[r - 1u]);   /* rows 11, 21, 31, 41 */
        if (r == ML_FIRST || r == ML_ROWS || (r == ML_FIRST + 1u && g_ml.go)) { /* the first row: is the VTX there, and its weights; the first quiet one: the noise and the offsets */
            g_ml.job_row = r;
            burst_job(BURST_MEASURE, 1u, burst_ring(x & ~7u), 0u, IQ_RING_BASE + burst_bytes(), burst_bytes());
            return 0u;
        }
        if (r >= ML_ROWS || !g_ml.go) continue;
        ml_row_job(r, 0u);
        return 0u;
    }
    if (g_ml.bank < ML_BANKS) {
        ml_chunk();
        return 0u;
    }
    return 1u;
}

/* At a cycle's end, in both widths. (Until 0.8.7 only at 20 MHz: at 40 MHz the host's orders were taken and never carried out) */
static void ml_gain_due(void) {
    if (g_ml_gain_new) {                         /* a gain asked for (the antennas' steps; 2 and 3 as they are) */
        const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        const uint32_t a0 = g_ml_gain_req & 0xffu, a1 = g_ml_gain_req >> 8 & 0xffu, a2 = g_ml_gain_req >> 16 & 0xffu, a3 = g_ml_gain_req >> 24 & 0x7fu;
        const uint32_t packed = (a0 > 43u ? 43u : a0) | (a1 > 43u ? 43u : a1) << 8 | (a2 ? a2 > 43u ? 43u : a2 : (uint32_t)mb->gain_idx[2]) << 16 | (a3 ? a3 > 43u ? 43u : a3 : (uint32_t)mb->gain_idx[3]) << 24;
        (void)l1c_lite_rpc(FPVOS_L1C_CMD_SET_GAIN_STEPS, burst_mask(), packed, g_ml_gain_req >> 31);   /* bit 31: the radio core's own control goes on */
        g_ml_gain_new = 0u;
    }
}
/* 20 MHz: one report a cycle, at its end, told the host which of our calls had gone out. On its way for most of a cycle it came too late for the next one, and every third call was left out, a
 * whole flight long (2026-12-31; made again in a simulation of both sides), as at 40 MHz until 0.8.4. So a second one in the middle of the rows: a short slot of nothing but
 * its header, from the place that the cycle's end fills only later (the bench's captures fill it on the way: then none) */
#define ML_WORD_ROW    20u
static uint32_t g_ml_word;                   /* the cycle + 1 that has had its own */
static uint32_t ml_word_due(void) {
    return g_ml.dec && g_ml.row >= ML_WORD_ROW && g_ml.row <= ML_ROWS && g_ml_word != g_ml.cycles + 1u && !g_ml.cap_arm && !g_ml.rb_arm && !g_ml_raw_left;
}
static uint32_t ml_word(uint32_t b) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b;
    for (uint32_t i = 0u; i < 16u; i++) h[i] = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = REG32(BB_TIMER_0);
    h[6] = MLX_MARK | 14u;
    h[7] = FPVOS_WORDS_END;                      /* (the length by which the host knows a short slot) */
    h[8] = g_ml.cycles;
    hop_head(h);
    stream_tlm(b + WIRE_WORDS_TLM);
    REG32(b + WIRE_WORDS - 4u) = g_rr_seq;
    cm7_dsb();
    g_ml_word = g_ml.cycles + 1u;
    return b;
}
/* This cycle's raw window, once the ring has it (copied to the stash; ml_fill() sends it) */
static void ml_raw_step(void) {
    if (!g_ml_raw_left || g_ml.raw) return;
    if (g_b.ants == 4u) { g_ml_raw_left = 0u; return; }  /* (two antennas only) */
    if (g_ml_raw_long && g_ml.dec) { g_ml_raw_left = 0u; return; } /* its samples go where the decode's banks go */
    const uint32_t n = g_ml_raw_long ? ML_RAW_LONG : ML_RAW_SAMPLES;
    const int32_t off = g_ml_raw_long ? (int32_t)(g_ml_raw_i % ML_RAW_LONG_N * 6u * ML_SYMBOL) - 64
                                      : ML_RAW_FROM + (int32_t)(g_ml_raw_i % ML_RAW_N * ML_RAW_SAMPLES);
    const uint32_t x = fpvos_wide_add(&g_b.t.s, g_ml.t0, 16 * off) / 16u;
    const int32_t d = burst_from(burst_now(), x);
    if (d < (int32_t)(n + g_b.lag)) return;
    g_ml.raw_off = off;
    g_ml.raw_x = x;
    g_ml.raw_d = (uint32_t)d;
    const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
    g_ml.raw_gain = (uint32_t)mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8 | (uint32_t)mb->gain_idx[2] << 16 | (uint32_t)mb->gain_idx[3] << 24;
    if (d > (int32_t)(g_b.ring - ML_SAFE)) {
        g_ml.raw = 2u;
        return;
    }
    const uint32_t i0 = (x + g_b.place) % g_b.ring, n1 = g_b.ring - i0 < n ? g_b.ring - i0 : n;
    if (g_ml_raw_long) { /* antenna 0: the first word of each sample's two */
        const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)(IQ_RING_BASE + 8u * i0);
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)ML_RAW_LONG_STASH;
        for (uint32_t i = 0u; i < n1; i++) dst[i] = src[2u * i];
        src = (const volatile uint32_t *)(uintptr_t)IQ_RING_BASE;
        for (uint32_t i = n1; i < n; i++) dst[i] = src[2u * (i - n1)];
        g_ml.raw = 1u;
        return;
    }
    const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)(IQ_RING_BASE + 8u * i0);
    volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)ML_RAW_STASH;
    for (uint32_t i = 0u; i < 2u * n1; i++) dst[i] = src[i];
    src = (const volatile uint32_t *)(uintptr_t)IQ_RING_BASE;
    for (uint32_t i = 2u * n1; i < 2u * ML_RAW_SAMPLES; i++) dst[i] = src[i - 2u * n1];
    g_ml.raw = 1u;
}

/* Rows as they come in; 1: the cycle is done, its slot is due. Never waits. */
/* Short jobs chained: the main loop (USB, duplex, replies) took ~35 us a turn, so a ~40 us row job cost ~78 us and the rows fell ~3 ms
 * behind after each bank job (live, 2026-12-26). A row job just started is waited for and the next ready row started at once, for up to
 * ML_CHAIN_BB a call; bank jobs are not waited for. (OP_ML 0x8B a1 bit 9: off) */
#define ML_CHAIN_BB    73728u      /* 600 us: the main loop's turn is ~150 us when it streams (live 2026-12-26: with 100 us the rows still lost
                                    * ~25 us each and never caught up after a bank job) */
static uint32_t ml_step(void) {
    ml_raw_step();
    if (g_ml.dec) {
        const uint32_t t0 = bb_now();
        for (;;) {
            const uint32_t r = ml_step_dec();
            if (r) return r;
            if (!g_b.job || g_b.job == BURST_CORRECT || g_ml_nochain) return 0u;
            if (bb_since(t0) >= ML_CHAIN_BB) return 0u;   /* (a row job runs: the DSP works while the loop turns) */
            while (BURST_DSP(DSP_MB + 4u) != 0u && bb_since(t0) < ML_CHAIN_BB + 24576u) { }   /* a row job ends within 200 us */
        }
    }
    if (g_b.job) {
        if (BURST_DSP(DSP_MB + 4u) != 0u) {
            if (bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) return 0u;
            g_ml.hung++; /* the DSP is gone: on without it */
            g_ml.dsp = 0u;
        } else {
            const uint32_t took = bb_since(g_b.job_bb);
            if (took > g_ml.took) g_ml.took = took;
            g_ml.took_sum += took;
            g_ml.jobs++;
            fpvos_comb_read_n((const volatile int32_t *)(uintptr_t)&BURST_DSP(burst_raw()), 2u, &g_b.cov);
            g_ml.pw[0][g_ml.job_row] = (uint32_t)g_b.cov.p[0];
            g_ml.pw[1][g_ml.job_row] = (uint32_t)g_b.cov.p[1];
        }
        g_b.job = BURST_NOTHING;
    }
    const uint32_t now = burst_now();
    while (g_ml.row < ML_ALL) {
        const uint32_t r = g_ml.row, x = ml_x(r) & ~7u;
        const int32_t d = burst_from(now, x); /* samples since its window began */
        if (d < (int32_t)(ML_FFT + g_b.lag + g_ml_margin)) return 0u;   /* (+ the margin: OP_ML 0x88) */
        g_ml.lag[r] = (uint32_t)d;
        g_ml.at[r] = x;
        if ((uint32_t)d > g_ml.worst) g_ml.worst = (uint32_t)d;
        g_ml.row++;
        if (d > (int32_t)(g_b.ring - ML_SAFE)) { /* written over by now */
            g_ml.late++;
            g_ml.pw[0][r] = g_ml.pw[1][r] = 0xffffffffu;
            continue;
        }
        if (g_ml.dsp) {
            g_ml.job_row = r;
            burst_job(BURST_MEASURE, 1u, burst_ring(x), 0u, IQ_RING_BASE + burst_bytes(), burst_bytes());
            return 0u;
        }
        ml_peek(r, x);
    }
    return 1u;
}

/* The cycle's numbers to the slot; then the next cycle */
static uint32_t ml_fill(uint32_t b0, uint32_t b1, uint32_t end_bb28) {
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b0, *w = h + 16;
    for (uint32_t i = 0u; i < 16u; i++) h[i] = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = end_bb28;
    h[6] = ML_MARK | g_ml.dsp;
    hop_head(h);
    h[7] = ML_PAY_BYTES;
    w[0] = g_ml.tx;
    w[1] = g_ml.frac;
    w[2] = g_ml.period_q8;
    w[3] = g_ml.t0;
    w[4] = g_ml.cycles;
    w[5] = g_ml.late;
    w[6] = SCHED->next_tx;
    w[7] = g_b.place;
    w[8] = g_b.lag;
    w[9] = g_ml.worst;
    w[10] = g_ml.took;
    w[11] = g_ml.hung;
    w[12] = g_ml_delay_q8;
    w[13] = burst_now();
    w[14] = g_b.ring;
    w[15] = g_ml.skipped;
    w[16] = (uint32_t)g_ml.sched_d;
    w[17] = g_ml.resnaps;
    w[18] = SCHED->fires;
    w[19] = SCHED->misses;
    w[20] = SCHED->late;
    w[21] = SCHED->consume_seq;
    w[22] = g_dsp_state;
    w[23] = DSP_DMEM(DSP_MB);
    w[24] = g_ml.pw[0][ML_ROWS];
    w[25] = g_ml.pw[1][ML_ROWS];
    w[26] = g_ml.pw[0][ML_ROWS + 1u];
    w[27] = g_ml.pw[1][ML_ROWS + 1u];
    w[28] = g_ml.jobs ? g_ml.took_sum / g_ml.jobs : 0u;
    w[29] = g_ml.jobs;
    w[30] = g_ml.dec | g_ml.go << 1 | g_ml.banks << 4 | (g_ml_cap_left & 0xffu) << 8 | (g_ml_cap_i & 0xffu) << 16 | (g_ml.cycles & 7u) << 24;
    {
        const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        w[31] = (uint32_t)mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8 | (uint32_t)mb->gain_idx[2] << 16 | (uint32_t)mb->gain_idx[3] << 24;   /* the receiver's gain steps */
    }
    if (g_ml.raw) { /* the raw window: its numbers, then its samples (2 antennas, I Q int16 each) */
        volatile uint32_t *r = (volatile uint32_t *)(uintptr_t)(b0 + (g_ml_raw_long ? ML_RAW_LONG_HEAD : ML_RAW_HEAD_AT));
        r[0] = ML_RAW_MARK;
        r[1] = g_ml_raw_i;
        r[2] = (uint32_t)g_ml.raw_off;
        r[3] = g_ml.raw_x;
        r[4] = g_ml.raw_d;
        r[5] = g_ml.raw_gain;
        r[6] = g_ml.raw;
        r[7] = g_ml.t0;
        r[8] = g_b.place;
        r[9] = g_b.ring;
        r[10] = g_b.lag;
        r[11] = g_ml.cycles;
        for (uint32_t i = 13u; i < 16u; i++) r[i] = 0u;
        r[12] = g_ml_raw_long;
        if (g_ml.raw == 1u) {
            if (g_ml_raw_long) fast_copy32(b0 + ML_RAW_LONG_AT, ML_RAW_LONG_STASH, 4u * ML_RAW_LONG);
            else fast_copy32(b0 + ML_RAW_AT, ML_RAW_STASH, 8u * ML_RAW_SAMPLES);
        }
        g_ml_raw_i++;
        if (g_ml_raw_left) g_ml_raw_left--;
    } else {
        ((volatile uint32_t *)(uintptr_t)(b0 + ML_RAW_HEAD_AT))[0] = 0u;
        if (!g_ml.cap_this) ((volatile uint32_t *)(uintptr_t)(b0 + ML_RAW_LONG_HEAD))[0] = 0u;   /* (a bank capture's mark is there) */
    }
    if (g_ml.dec) { ml_cfo_end(); ml_edges_end(); }
    ml_gain_due();
    /* ml_agc() off: at +37 dB the rows clipped at ~65.5 dB (the converter's ~+-2,048), and link mode's gain leaves ~5 dB to that (live run 12) */
    if (g_ml.dec) { /* the decoding's numbers, then the banks done: their bits and head as the DSP left them */
        volatile uint32_t *v = (volatile uint32_t *)(uintptr_t)(b0 + ML_DEC_AT);
        v[0] = ML_DEC_MARK;
        v[1] = g_ml.banks | ML_PAIRS_NOW << 8;
        v[2] = g_ml.fails[0] | g_ml.fails[1] << 8 | g_ml.fails[2] << 16 | g_ml.fails[3] << 24;
        v[3] = g_ml.go | g_ml.there << 1;
        v[4] = g_ml.rows;
        v[5] = g_ml.rtook;
        v[6] = g_ml.btook;
        v[7] = g_ml.p0;
        v[8] = g_b.quiet_p;
        v[9] = (g_ml.pool_got[0] & 0xffu) | (g_ml.pool_got[1] & 0xffu) << 8 | (g_ml.pool_got[2] & 0xffu) << 16 | (g_ml.pool_got[3] & 0xffu) << 24;   /* passes given, by bank */
        v[10] = (uint32_t)g_b.turned;
        v[11] = g_ml.decoded;
        v[12] = g_ml.words_bad;
        v[13] = ((uint32_t)g_comb.w[0][0] & 0xffffu) | (uint32_t)g_comb.w[0][1] << 16;
        v[14] = ((uint32_t)g_comb.w[1][0] & 0xffffu) | (uint32_t)g_comb.w[1][1] << 16;
        v[15] = (uint32_t)g_ml.cfo_last;
        if (!g_ml.cap_this && g_ml.go) {           /* each row's lag behind the ring when taken (samples), for the host's timeline */
            volatile uint32_t *lg = (volatile uint32_t *)(uintptr_t)(b0 + 0x9800u);
            lg[0] = 0x4d4c4c47u;                   /* 'MLLG' */
            for (uint32_t r = 0u; r < 52u; r++) lg[1u + r] = g_ml.lag[r];
            volatile uint32_t *fo = lg + 64u;      /* the antennas and the rows' place */
            fo[0] = 0x4d4c3441u;                   /* 'ML4A' */
            fo[1] = g_b.ants;
            fo[2] = g_ml.ant;
            fo[3] = (uint32_t)g_ml.place;
            fo[4] = (uint32_t)g_ml.err;
            fo[17] = g_ml_off_err;
            fo[18] = g_ml_off_errw;
            fo[19] = g_ml_how | 0x100u;
            for (uint32_t s = 0u; s < 2u; s++) for (uint32_t i = 0u; i < 4u + 2u * FPVOS_COMB_PAIRS; i++) fo[20u + 16u * s + i] = (uint32_t)(i < 4u ? g_ml_seen[s].p[i] : g_ml_seen[s].x[(i - 4u) / 2u][i & 1u]);
            for (uint32_t a = 0u; a < 4u; a++) {
                uint32_t sum = 0u, n = 0u;
                for (uint32_t r = 0u; r < ML_ROWS; r++) if (g_ml.pw[a][r] != 0xffffffffu) { sum += g_ml.pw[a][r] >> 6; n++; }
                fo[5u + a] = n ? sum / n << 6 : 0u;
                fo[9u + a] = g_ml.pw[a][ML_ROWS];
                fo[13u + a] = a < g_b.ants ? ((uint32_t)g_comb.w[a][0] & 0xffffu) | (uint32_t)g_comb.w[a][1] << 16 : 0u;
            }
        } else ((volatile uint32_t *)(uintptr_t)(b0 + 0x9800u))[0] = 0u;
        for (uint32_t k = 0u; k < ML_BANKS && !g_ml.cap_this; k++) {
            if (!(g_ml.banks >> k & 1u)) continue;
            const uint32_t to = b0 + ML_DEC_AT + 64u + k * ML_BANK_STEP;
            fast_copy32(to, ML_OUT(k), ML_PAIRS_NOW * ML_PAIR_BYTES);
            fast_copy32(to + ML_BITS, ML_OUT_HEAD(k), ML_HEAD);
        }
    }
    /* A DSP memory dump (the DSP is idle when the cycle ends): one range a cycle, into this slot from + 0x1040 */
    if (g_ml_dm_n && !g_ml.cap_this) {
        const uint32_t q = g_ml_dm_q[0], addr = (q & 0xffffu) * 128u, len = (q >> 16) * 128u;
        for (uint32_t i = 1u; i < g_ml_dm_n; i++) g_ml_dm_q[i - 1u] = g_ml_dm_q[i];
        g_ml_dm_n--;
        if (len && len <= 0xd000u && addr + len <= 0x80000u) {
            fast_copy32(b0 + 0x1040u, (uint32_t)TG_S2DSP_DSP_DMEM_AXI + addr, len);
            volatile uint32_t *c = (volatile uint32_t *)(uintptr_t)(b0 + 0x0f80u);
            c[0] = 0x4d4c444du;                 /* 'MLDM' */
            c[1] = addr;
            c[2] = len;
            c[3] = g_ml.cycles;
            g_ml.cap_this = 1u;                 /* (the slot's banks are left out, its mark kept) */
        }
    }
    /* A whole bank captured into this slot when it was complete (ml_capture()): the DSP's verdict on it, now known */
    if (g_ml.cap_this && REG32(b0 + 0x0f80u) == 0x4d4c424bu) {
        volatile uint32_t *c = (volatile uint32_t *)(uintptr_t)(b0 + 0x0f80u);
        c[5] = g_ml.fails[g_ml_cap_bank];
        c[6] = (uint32_t)g_b.turned;
        c[7] = (uint32_t)g_ml.cfo_est;
        c[10] = ((uint32_t)g_comb.w[0][0] & 0xffffu) | (uint32_t)g_comb.w[0][1] << 16;
        c[11] = ((uint32_t)g_comb.w[1][0] & 0xffffu) | (uint32_t)g_comb.w[1][1] << 16;
        c[12] = g_b.times;
        c[13] = g_b.quiet_p;
        c[14] = g_ml.p0;
        ((volatile uint32_t *)(uintptr_t)(b0 + ML_DEC_AT))[1] = 0u;   /* the banks' copies are not in this slot */
    } else if (g_ml.cap_this) {
        ((volatile uint32_t *)(uintptr_t)(b0 + ML_DEC_AT))[1] = 0u;   /* a readback's slot: no banks either */
    } else if (!g_ml_raw_long || !g_ml.raw) {
        ((volatile uint32_t *)(uintptr_t)(b0 + 0x0f80u))[0] = 0u;
    }
    for (uint32_t r = 0u; r < ML_ROWS; r++) {
        w[ML_HEAD_WORDS + r] = g_ml.pw[0][r];
        w[ML_HEAD_WORDS + ML_ROWS + r] = g_ml.pw[1][r];
        w[ML_HEAD_WORDS + 2u * ML_ROWS + r] = g_ml.lag[r];
        w[ML_HEAD_WORDS + 3u * ML_ROWS + r] = g_ml.at[r];
    }
    REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = g_rr_seq;
    cm7_dmb();
    g_ml.cycles++;
    g_ml.worst = 0u;
    fpvos_sched_advance(&g_ml.tx, &g_ml.frac, g_ml.period_q8);
    ml_snap();
    ml_cycle();
    /* A cycle that went by while we were away is left out */
    for (uint32_t n = 0u; n < 4u && burst_from(burst_now(), ml_x(ML_ROWS_N - 1u)) > (int32_t)(g_b.ring / 2u); n++) {
        fpvos_sched_advance(&g_ml.tx, &g_ml.frac, g_ml.period_q8);
        ml_cycle();
        g_ml.skipped++;
    }
    return 2u * FIQ_CHUNK_BYTES;
}

/* ---- 40 MHz, and 20 by the same way: the rows */
/* The bench: a recorded bank (24 rows, at 20 MHz 12) lies still in the ring (row k of it at k x 2,304 samples), and every bank of the burst is this one; row 28 there is quiet */
static uint32_t mlx_still(uint32_t r) {
    const uint32_t four = g_b.ants == 4u;       /* (four rings of half the length: the bank's first 18 rows, then quiet) */
    uint32_t k = r >= ML_FIRST && r < MLX_ROWS ? (r - ML_FIRST) % (ML_40 ? 24u : 12u) : 28u;
    if (four && k > 18u) k = 18u;
    return (k * ML_SYMBOL + ML_WIN_AT + g_b.ring - g_b.place % g_b.ring) % g_b.ring;
}
static void mlx_open(uint32_t q) {
    g_mlx.q = q;
    g_mlx.have = 0u;
    g_mlx.open = g_mlx.taken - g_mlx.sent < MLX_BUFS;
    if (g_mlx.open) g_mlx.taken++;
    else g_mlx.lost++;
}
/* Row r is done with, one way or the other: with the eighth (sixth) its slot is full */
static void mlx_over(uint32_t r) {
    if (!(r & 1u) || r < ML_FIRST || r >= MLX_ROWS || MLX_AT(r) != MLX_IN - 1u || !g_mlx.open) return;
    g_mlx.open = 0u;
    g_mlx.due = 1u;
    g_mlx.due_q = g_mlx.q;
    g_mlx.due_have = g_mlx.have;
}
static void mlx_job(uint32_t r, uint32_t flags) {
    const uint32_t i = MLX_AT(r);
    if ((r & 1u) && g_ml.even == r && g_mlx.open) {
        flags |= i == MLX_IN - 1u ? 12u : 4u;             /* its pair too; with a slot's last one the DSP waits until all of it is written */
        BURST_DSP(DSP_MB + 0x18u) = g_mlx_buf[(g_mlx.taken - 1u) % MLX_BUFS] + MLX_PAIRS_AT + i * MLX_PAIR_BYTES;
    }
    g_ml.job_row = r;
    g_ml.job_pair = flags & 4u;
    if (g_ml_floor0) { BURST_DSP(0x888u) = 0u; BURST_DSP(0x88cu) = 0u; }
    burst_job(BURST_WINDOWS, 2u, burst_ring(g_ml.at[r]), r | (flags | 2u | g_ml_way << 4) << 8, IQ_RING_BASE + burst_bytes(), burst_bytes());
}
/* A slot of nothing but its header. With the VTX there 13 slots a cycle tell the host which of our calls went out and which place is free; without it only the one at the cycle's end did,
 * and the host handed over too late: every third call was left out, just when the VTX was to hear us (live 2026-12-29) */
static uint32_t mlx_head(uint32_t mark, uint32_t bytes);
static void mlx_word(void) {
    if (g_mlx.open || g_mlx.due || g_mlx.taken != g_mlx.made || g_mlx.taken - g_mlx.sent >= MLX_BUFS - 1u) return;
    g_mlx.taken++;
    (void)mlx_head(14u, 0u);
    cm7_dsb();
    g_mlx.made++;
}
/* The job that is done, and the next one. 1: the cycle's rows are through. Never waits */
static uint32_t mlx_row(void) {
    if (g_b.job) {
        const uint32_t kind = g_b.job, r = g_ml.job_row;
        if (BURST_DSP(DSP_MB + 4u) != 0u) {
            if (bb_since(g_b.job_bb) <= BURST_JOB_MAX_BB) return 0u;
            g_ml.hung++;
            g_ml.dsp = g_ml.dec = 0u;
            g_b.job = BURST_NOTHING;
            return 0u;
        }
        const uint32_t took = bb_since(g_b.job_bb);
        if (took > g_ml.took) g_ml.took = took;
        g_ml.took_sum += took;
        g_ml.jobs++;
        g_b.job = BURST_NOTHING;
        g_mlx.end_bb = bb_now();
        if (kind != BURST_WINDOWS) ml_done(kind, took);
        else {
            if (took > g_ml.rtook) g_ml.rtook = took;
            g_ml.rows++;
            if (!(r & 1u)) g_ml.even = r + 1u;
            else if (g_ml.job_pair) {
                g_mlx.have |= 1u << MLX_AT(r);
                g_mlx.pairs++;
            }
            mlx_over(r);
        }
    }
    if (g_ml.need0) {
        g_ml.need0 = 0u;
        mlx_open(0u);
        mlx_job(ML_FIRST, 1u);
        return 0u;
    }
    if (g_ml.need1) {
        g_ml.need1 = 0u;
        mlx_job(ML_FIRST + 1u, 0u);
        return 0u;
    }
    const uint32_t now = burst_now();
    while (g_ml.row < MLX_ROWS + ML_QUIET) {
        const uint32_t r = g_ml.row;
        uint32_t x = ml_x(r) & (g_b.ants == 4u ? ~3u : ~1u);
        const int32_t d = burst_from(now, x);
        if (d < (int32_t)(ML_FFT + g_b.lag + g_ml_margin)) return 0u;
        if (r > ML_FIRST && r < MLX_ROWS && g_ml.go && !(r & 1u) && !MLX_AT(r)) mlx_open((r / 2u - 1u) / MLX_IN);   /* (the slot before may still wait for its header) */
        if (g_ml_wide & 2u) x = mlx_still(r);
        g_ml.lag[r] = (uint32_t)d;
        g_ml.at[r] = x;
        if ((uint32_t)d > g_ml.worst) g_ml.worst = (uint32_t)d;
        g_ml.row++;
        if (d > (int32_t)(g_b.ring - ML_SAFE)) { /* written over by now */
            g_ml.late++;
            g_ml.pw[0][r] = g_ml.pw[1][r] = g_ml.pw[2][r] = g_ml.pw[3][r] = 0xffffffffu;
            g_ml.even = 0u;
            if (g_ml.go) mlx_over(r);
            continue;
        }
        if (r >= MLX_ROWS) ml_peek(r, x);
        if (r == ML_FIRST || r == MLX_ROWS || (r == ML_FIRST + 1u && g_ml.go)) {
            g_ml.job_row = r;
            burst_job(BURST_MEASURE, 1u, burst_ring(x & ~7u), 0u, IQ_RING_BASE + burst_bytes(), burst_bytes());
            return 0u;
        }
        if (r >= MLX_ROWS) continue;
        g_mlx.look = r;
        if (!g_ml.go) {                          /* nobody there: only what the numbers need */
            if ((r & 7u) == 5u) ml_peek(r, x);
            if (ML_40 ? r % 24u == 14u : r % 12u == 8u) mlx_word();
            continue;
        }
        mlx_job(r, 0u);
        return 0u;
    }
    return 1u;
}
static uint32_t mlx_head(uint32_t mark, uint32_t bytes) {
    const uint32_t b = g_mlx_buf[g_mlx.made % MLX_BUFS];
    volatile uint32_t *h = (volatile uint32_t *)(uintptr_t)b;
    for (uint32_t i = 0u; i < 16u; i++) h[i] = 0u;
    if (++g_rr_seq == 0u) g_rr_seq = 1u;
    h[0] = h[2] = g_rr_seq;
    h[1] = FIQ_MAGIC;
    h[3] = REG32(BB_TIMER_0);
    h[6] = MLX_MARK | mark;
    h[7] = bytes;
    h[8] = g_ml.cycles;
    hop_head(h);
    stream_tlm(b + FIQ_TLM_OFF);
    REG32(b + FIQ_SLOT_BYTES - 4u) = g_rr_seq;
    return b;
}
static void mlx_slot(void) {
    if (g_mlx.due_have != (1u << MLX_IN) - 1u) while (bb_since(g_mlx.end_bb) < MLX_DMA_BB) { }
    const uint32_t b = mlx_head(g_mlx.due_q, MLX_IN * MLX_PAIR_BYTES);
    REG32(b + 36u) = g_mlx.due_have | g_ml_way << 8;     /* bit 8: how the DSP scaled it (ml_part.h) */
    cm7_dsb();
    g_mlx.made++;
    g_mlx.due = 0u;
}
/* What the bridge itself sees of a row, while the DSP is at work: the level, the carrier, the place */
static void mlx_look(uint32_t r) {
    if (!ML_40) {                                /* (the rows that ml_step() takes) */
        if ((r & 7u) == 5u) ml_peek(r, g_ml.at[r]);
        if (r >= 17u && r <= 37u && r % 10u == 7u && g_ml.at[r - 1u]) ml_cfo_add(g_ml.at[r - 1u]);
        if (r >= 12u && r <= 42u && r % 10u == 2u && g_ml.at[r - 1u]) ml_edges(g_ml.at[r - 1u]);
        return;
    }
    const uint32_t before = r > 20u ? g_ml.at[r - 1u] : 0u;
    if ((r & 7u) == 5u) ml_peek(r, g_ml.at[r]);
    if (before && r % 20u == 11u) ml_cfo_add(before);
    if (before && r % 20u == 3u) ml_edges(before);
}
/* 1: the cycle is through, 2: the DSP does not answer any more */
static uint32_t mlx_step(void) {
    const uint32_t t0 = bb_now();
    for (;;) {
        const uint32_t end = mlx_row();
        if (g_mlx.due) mlx_slot();
        if (!g_ml.dec) return 2u;
        if (end) return 1u;
        if (!g_b.job) return 0u;
        if (g_mlx.look) {
            const uint32_t r = g_mlx.look;
            g_mlx.look = 0u;
            if (g_b.job == BURST_WINDOWS) mlx_look(r);
        }
        (void)s2_dwc3_poll(&g_usb);
        if (bb_since(t0) >= MLX_CHAIN_BB || (g_mlx.made != g_mlx.sent && !g_usb.ep1_in_busy)) return 0u;
        while (BURST_DSP(DSP_MB + 4u) != 0u && bb_since(t0) < MLX_CHAIN_BB + 24576u) { }
    }
}
/* Orders of the host wait while the rows are behind by a third of the ring: a quarter of a beacon is copied in ~0.1 ms */
static uint32_t mlx_behind(void) {
    return g_ml.go && g_ml.row > ML_FIRST && g_ml.row < MLX_ROWS && burst_from(burst_now(), ml_x(g_ml.row)) > (int32_t)(ML_FFT + g_b.ring / 3u);
}
/* OP_ML 0x93: our calls and with them the cycle later or earlier, while the VTX stays where it is: its rows are looked for as much earlier against the new cycle. The schedule is moved while the
 * next call is far off (the L1 core arms it 1 ms before at the most), the cycle's own clock at its end */
static uint32_t mlx_moved(uint32_t tick, int32_t samples) {
    const int32_t d = samples * (ML_40 ? 96 : 192) / 35;        /* 122.88 / 44.8, / 22.4 */
    return (tick + FPVOS_SCHED_WRAP + (uint32_t)d) % FPVOS_SCHED_WRAP;
}
static void mlx_retime(void) {
    if (!g_ml_later || g_ml_latered) return;
    const uint32_t next = SCHED->next_tx, left = fpvos_sched_sub(next, bb_now());
    if (left < 3u * 122880u || left > 6u * 122880u || SCHED->anchor_gen != SCHED->cur_gen) return;
    sched_anchor(mlx_moved(next, g_ml_later), fpvos_sched_anchor_word(SCHED->next_frac & 0xffu, SCHED->period_q8));
    g_ml_latered = g_ml_later;
    g_ml_later = 0;
}
/* The cycle's numbers in a slot of their own, then the next cycle */
static void mlx_end(void) {
    if (g_mlx.taken - g_mlx.sent < MLX_BUFS) {
        g_mlx.taken++;
        const uint32_t b = mlx_head(15u, 1024u);
        volatile uint32_t *v = (volatile uint32_t *)(uintptr_t)(b + 64u);
        const volatile struct fpvos_l1c_mbox *mb = (const volatile struct fpvos_l1c_mbox *)(uintptr_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        const uint32_t n[34] = {
            g_ml.cycles, g_ml.go | g_ml.there << 1, g_ml.rows, g_mlx.pairs, g_ml.late, g_mlx.lost, g_ml.worst, g_ml.rtook,
            g_ml.took_sum, g_ml.jobs, g_ml.p0, g_b.quiet_p, (uint32_t)g_b.turned, (uint32_t)g_ml.cfo_last, g_b.ants, g_ml.ant,
            (uint32_t)g_ml.place, (uint32_t)g_ml.err, g_b.lag, g_b.ring, (uint32_t)mb->gain_idx[0] | (uint32_t)mb->gain_idx[1] << 8 | (uint32_t)mb->gain_idx[2] << 16 | (uint32_t)mb->gain_idx[3] << 24,
            g_ml.skipped, g_ml.resnaps, (uint32_t)g_ml.sched_d, SCHED->fires, SCHED->misses, SCHED->late, g_b.times, g_ml_off_err, g_ml.tx, g_ml.frac, g_ml.period_q8, g_ml.t0, g_ml_wide };
        for (uint32_t i = 0u; i < 34u; i++) v[i] = n[i];
        v[34] = g_ml_edge[0];
        v[35] = g_ml_edge[1];
        for (uint32_t a = 0u; a < 4u; a++) {
            uint32_t sum = 0u, k = 0u;
            for (uint32_t r = 5u; r < MLX_ROWS; r += 8u) if (g_ml.pw[a][r] != 0xffffffffu) { sum += g_ml.pw[a][r] >> 4; k++; }
            v[36u + a] = k ? sum / k << 4 : 0u;
            v[40u + a] = g_ml.pw[a][MLX_ROWS];
            v[44u + a] = a < g_b.ants ? ((uint32_t)g_comb.w[a][0] & 0xffffu) | (uint32_t)g_comb.w[a][1] << 16 : 0u;
        }
        for (uint32_t r = 0u; r < MLX_ROWS + ML_QUIET; r++) v[48u + r] = g_ml.lag[r];
        /* what this burst's weights were made from: its first row and the quiet one, powers and products (--view-joint) */
        _Static_assert(48u + MLX_ROWS_MOST + ML_QUIET <= 160u && 162u + 2u * (4u + 2u * FPVOS_COMB_PAIRS) <= 240u, "the numbers' slot");
        v[160] = 0x4d4c4a4fu;                    /* 'MLJO' */
        v[161] = g_ml_how | g_ml_way << 4 | g_comb.excl << 8 | g_ml_weigh_bb << 12;
        for (uint32_t s = 0u; s < 2u; s++) for (uint32_t i = 0u; i < 4u + 2u * FPVOS_COMB_PAIRS; i++) v[162u + 16u * s + i] = (uint32_t)(i < 4u ? g_ml_seen[s].p[i] : g_ml_seen[s].x[(i - 4u) / 2u][i & 1u]);
        cm7_dsb();
        g_mlx.made++;
    } else g_mlx.lost++;
    ml_cfo_end();
    ml_edges_end();
    ml_gain_due();
    if (g_ml_anew) {
        g_ml_anew = 0u;
        g_ml.place = g_ml.err = 0;
        g_ml.errs = g_ml.cfo_n = 0u;
    }
    g_mlx.pairs = 0u;
    g_ml.cycles++;
    g_ml.worst = 0u;
    if (g_ml_latered) {
        g_ml.tx = mlx_moved(g_ml.tx, g_ml_latered);
        g_ml.place -= g_ml_latered;
        g_ml_latered = 0;
    }
    fpvos_sched_advance(&g_ml.tx, &g_ml.frac, g_ml.period_q8);
    ml_snap();
    ml_cycle();
    for (uint32_t n = 0u; n < 4u && burst_from(burst_now(), ml_x(MLX_ROWS - 1u)) > (int32_t)(g_b.ring / 2u); n++) {
        fpvos_sched_advance(&g_ml.tx, &g_ml.frac, g_ml.period_q8);
        ml_cycle();
        g_ml.skipped++;
    }
}
/* The main loop's turn. 0, or why the stream has to end */
static uint32_t mlx_turn(void) {
    mlx_retime();
    const uint32_t end = mlx_step();
    if (end == 2u) return 5u;
    if (end) mlx_end();
    if (g_mlx.flying && !g_usb.ep1_in_busy) {
        g_mlx.flying = 0u;
        g_mlx.sent++;
    }
    if (g_mlx.flying && (uint32_t)(ap_now_ms() - g_mlx.fly_ms) >= 200u) {
        s2_dwc3_bulk_tx_abort(&g_usb);
        return 5u;
    }
    if (!g_mlx.flying && g_mlx.made != g_mlx.sent) {
        if (s2_dwc3_bulk_tx_start_zlp(&g_usb, g_mlx_buf[g_mlx.sent % MLX_BUFS], FIQ_SLOT_BYTES, 0) != 0) return 6u;
        g_mlx.flying = 1u;
        g_mlx.fly_ms = ap_now_ms();
        g_stream_tx_ok++;
    }
    return 0u;
}

/* ---- Main FPVS command dispatcher ---- */
static void handle_fpvs_cmd(const struct fpvs_req *req) {
    switch (req->cmd) {
    case CMD_READ_SHM: {
        uint32_t addr = req->a0 & ~3u;
        uint32_t len  = req->a1 & ~3u;
        int dmem_ok = g_dsp_state == DSP_RUNS || g_dsp_state == DSP_FAILED;
        int in_shm  = (addr >= SHM_MIN && addr <= SHM_MAX - len);
        int in_itcm = (addr >= L1C_ITCM_RO_MIN && addr <= L1C_ITCM_RO_MAX - len);
        int in_l1c  = (addr >= L1C_DTCM_RO_MIN && addr <= L1C_DTCM_RO_MAX - len);
        int in_cp   = (addr >= 0x70200000u && addr <= 0x70270000u - len);
        int in_rf   = (addr >= 0x52000000u && addr <= 0x52090000u - len);
        int in_d2   = (addr >= (uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE &&
                       addr <= (uint32_t)TG_S2DSP_RXDFE_DOOR2_BASE + 0x200u - len);
        int in_afe  = (addr >= 0x48058000u && addr <= 0x4805a000u - len);
        int in_pmu  = (addr >= PMU_BASE && addr <= PMU_BASE + 0x200u - len);
        int in_asrt = (addr >= 0x61000000u && addr <= 0x61002000u - len);
        int in_pool = (addr >= IPC_POOL_BASE && addr <= IPC_POOL_LIMIT - len);
        int in_dmem = dmem_ok && (addr >= (uint32_t)TG_S2DSP_DSP_DMEM_AXI &&
                                  addr <= (uint32_t)TG_S2DSP_DSP_DMEM_AXI + 0x80000u - len);
        if (len == 0u || len > MAX_SHM_XFER ||
            (!in_shm && !in_itcm && !in_l1c && !in_cp && !in_rf && !in_d2 && !in_afe && !in_pmu && !in_asrt && !in_pool && !in_dmem)) {
            send_rsp(CMD_READ_SHM, 0xe0000001u, NULL, 0u);
            break;
        }
        const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)addr;
        uint32_t *dst = (uint32_t *)(void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        send_rsp(CMD_READ_SHM, 0u, g_scratch, len);
        break;
    }

    case CMD_TUNE_5G: {
        uint32_t nf = req->a0 & 0xffffu;
        uint32_t bw = req->a1;
        if (!is_valid_nf(nf)) {
            send_rsp(CMD_TUNE_5G, 0xe0000003u, NULL, 0u);
            break;
        }
        uint32_t settle_ms = 0u;
        uint32_t cur = tune_5g(nf, bw, &settle_ms);
        uint32_t stats[11];
        fill_rx_stats(stats, settle_ms);
        send_rsp(CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000004u, stats, (uint32_t)sizeof(stats));
        break;
    }

    case CMD_WRITE_SHM: {
        uint32_t addr = req->a0 & ~3u;
        uint32_t len  = req->a1 & ~3u;
        const uint32_t boot = (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE;
        int in_img = (addr >= FIQ_RING_BASE && addr <= FIQ_RING_BASE + FIQ_RING_SLOTS * FIQ_SLOT_BYTES - len) ||
                     (addr >= boot && addr <= boot + MAX_SHM_XFER - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_BURST_BASE && addr <= (uint32_t)TG_S2DSP_DSP_BURST_OUT_BASE - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE && addr <= (uint32_t)TG_S2DSP_DSP_BURST_THIN_BASE + 4u * FPVOS_BURST_THIN_ALL - len) ||
                     (addr >= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE &&
                      addr <= (uint32_t)TG_S2DSP_DSP_MAPS2_BASE + 0x10000u - len);
        if (len == 0u || len > MAX_SHM_XFER || !in_img) {
            send_rsp(CMD_WRITE_SHM, 0xe0000009u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, len) < 0) {
            send_rsp(CMD_WRITE_SHM, 0xe000000au, NULL, 0u);
            break;
        }
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)addr;
        const uint32_t *src = (const uint32_t *)(const void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        cm7_dsb();
        send_rsp(CMD_WRITE_SHM, 0u, NULL, 0u);
        break;
    }

    case CMD_TX_INFO: {
        g_tx_last_hb_tick = ap_now_ms();
        uint32_t out[11];
        out[0]  = TX_BUF_BASE;
        out[1]  = TX_BUF_MAX_BYTES;
        out[2]  = cm7_cycles();
        out[3]  = g_tx_last_hb_tick;
        out[4]  = REG32(BB_TIMER_0);
        out[5]  = REG32(BB_TIMER_0_CYCLE);
        out[6]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 0u) * 4u);
        out[7]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 1u) * 4u);
        out[8]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 2u) * 4u);
        out[9]  = REG32(RF_NVRAM_BASE + RF_NVRAM_B4_TX_OFF + (RF_NVRAM_B4_MIN_IDX - 3u) * 4u);
        out[10] = g_tx_staged_samples;
        send_rsp(CMD_TX_INFO, 0u, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_TX_STAGE: {
        uint32_t off = req->a0;
        uint32_t len = req->a1;
        if (len == 0u || len > MAX_SHM_XFER || (off & 3u) != 0u || (len & 3u) != 0u ||
            off > TX_BUF_MAX_BYTES || len > TX_BUF_MAX_BYTES - off) {
            send_rsp(CMD_TX_STAGE, 0xe0000010u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, len) < 0) {
            send_rsp(CMD_TX_STAGE, 0xe000000au, NULL, 0u);
            break;
        }
        volatile uint32_t *dst = (volatile uint32_t *)(uintptr_t)(TX_BUF_BASE + off);
        const uint32_t *src = (const uint32_t *)(const void *)g_scratch;
        for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
        cm7_dsb();
        uint32_t end_samples = (off + len) / 4u;
        if (off == 0u || end_samples > g_tx_staged_samples) g_tx_staged_samples = end_samples;
        g_tx_last_hb_tick = ap_now_ms();
        send_rsp(CMD_TX_STAGE, 0u, &g_tx_staged_samples, 4u);
        break;
    }

    case CMD_L1C_STAT: {
        const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t out[32];
        for (uint32_t i = 0u; i < 30u; i++) out[i] = l1c[4u + i];
        out[30] = g_stream_tx_ok;
        out[31] = (g_stream_tx_err & 0xf00fffffu) | (g_ring_again < 255u ? g_ring_again : 255u) << 20;
        send_rsp(CMD_L1C_STAT, 0u, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_RFC_SPLICE: {
        uint32_t sc = req->a0 & 0xffffu;
        uint32_t dc = (req->a0 >> 16) & 0x3fffu;
        uint32_t has_txdfe = (req->a0 >> 30) & 1u;
        uint32_t tgt_sf = req->a1;
        uint32_t pay_words = sc + dc + (has_txdfe ? 36u : 0u);
        uint32_t pay_len = pay_words * 4u;
        if (sc < 2u || sc > 64u || dc < 5u || dc > 32u || pay_len > sizeof(g_scratch)) {
            send_rsp(CMD_RFC_SPLICE, 0xe0000015u, NULL, 0u);
            break;
        }
        if (usb_recv_all(g_scratch, pay_len) < 0) {
            send_rsp(CMD_RFC_SPLICE, 0xe0000016u, NULL, 0u);
            break;
        }
        volatile uint32_t *rcmd = (volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE;
        const uint32_t *pw = (const uint32_t *)(const void *)g_scratch;
        rcmd[0] = 0u;
        cm7_dsb();
        rcmd[1] = tgt_sf;
        rcmd[2] = sc;
        rcmd[3] = dc;
        rcmd[4] = 0u;
        rcmd[5] = 0u;
        rcmd[6] = has_txdfe;
        rcmd[7] = 0u;
        rcmd[0x1a4u / 4u] = 0u;
        for (uint32_t i = 0u; i < sc; i++) rcmd[8u + i] = pw[i];
        for (uint32_t i = 0u; i < dc; i++) rcmd[72u + i] = pw[sc + i];
        if (has_txdfe) {
            volatile uint32_t *td = (volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_SHM;
            for (uint32_t i = 0u; i < 36u; i++) td[i] = pw[sc + dc + i];
        }
        cm7_dsb();
        rcmd[0] = RFC_ARM_MAGIC;
        cm7_dsb();
        if (tgt_sf & 0x40000000u) {
            uint32_t out[6] = { 2u, 0u, 0u, 0u, 0u, 0u };
            send_rsp(CMD_RFC_SPLICE, 0u, out, (uint32_t)sizeof(out));
            break;
        }
        uint32_t done = 0u;
        for (uint32_t w = 0u; w < 60u; w++) {
            if (rcmd[0] == 0u) { done = 1u; break; }
            ap_delay_ms(1u);
        }
        if (!done) {
            rcmd[0] = 0u;
            cm7_dsb();
        }
        const volatile uint32_t *l1c = (const volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t out[6];
        out[0] = done ? rcmd[4] : 0xe0000017u;
        out[1] = rcmd[5];
        out[2] = l1c[18u];
        out[3] = l1c[19u];
        out[4] = l1c[20u];
        out[5] = l1c[21u];
        send_rsp(CMD_RFC_SPLICE, (done && rcmd[4] == 1u) ? 0u : out[0], out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_TX_STAGE_AT: {
        uint32_t addr = req->a0, len = req->a1;
        if (len > DUPLEX_MAX_CHUNK || sched_slot_write_chk(addr, len, 5u) != 1) {
            send_rsp(CMD_TX_STAGE_AT, 0xe0000030u, NULL, 0u);
            break;
        }
        if (usb_recv_all((uint8_t *)(uintptr_t)addr, len) < 0) {
            send_rsp(CMD_TX_STAGE_AT, 0xe000000au, NULL, 0u);
            break;
        }
        cm7_dsb();
        sched_hb();
        send_rsp(CMD_TX_STAGE_AT, 0u, NULL, 0u);
        break;
    }

    case CMD_DSP_CTL: {
        if (req->a0 == DSP_CTL_ARM) {
            g_dsp_boot = req->a1;
            g_dsp_state = DSP_ARMED;
        }
        int dmem_ok = g_dsp_state == DSP_RUNS || g_dsp_state == DSP_FAILED;
        uint32_t w[16] = {
            g_dsp_state | (g_dsp_tries << 8) | (g_dsp_other_cyc / (g_cyc_per_ms / 1000u)) << 16, g_dsp_boot_ticks, /* (us) */
             g_dsp_jobs, g_dsp_late, g_dsp_bad,
            g_dsp_ticks, g_dsp_max, g_dsp_c44b, g_dsp_at_bb,
            dmem_ok ? DSP_DMEM(DSP_MB) : 0u,
            dmem_ok ? DSP_DMEM(DSP_MB + 4u) : 0u,
            dmem_ok ? DSP_DMEM(DSP_MB + 0x1cu) : 0u,
            DSP_CTL(4u),
            DSP_CTL(8u),
            REG32((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL + 8u),
            REG32(BB_TIMER_0)
        };
        send_rsp(CMD_DSP_CTL, 0u, w, (uint32_t)sizeof(w));
        break;
    }

    case CMD_SCHED_CTL: {
        uint32_t op = req->a0, plen = req->a1;
        if ((plen & 3u) != 0u || plen > MAX_SHM_XFER ||
            (plen > 0u && usb_recv_all(g_scratch, plen) < 0)) {
            send_rsp(CMD_SCHED_CTL, 0xe0000031u, NULL, 0u);
            break;
        }
        const uint32_t *pw = (const uint32_t *)(const void *)g_scratch;
        uint32_t st = 0u;
        if (op == SCHED_OP_CONFIG) {
            st = sched_config(pw, plen / 4u);
        } else if (op == SCHED_OP_START || op == SCHED_OP_ANCHOR) {
            if (plen < 8u || (op == SCHED_OP_START && plen < 12u)) {
                st = 0xe0000032u;
            } else {
                if (op == SCHED_OP_START) {
                    SCHED->consume_seq = pw[2];
                    sched_hb();
                }
                sched_anchor(pw[0], pw[1]);
                if (op == SCHED_OP_START) SCHED->enable = FPVOS_SCHED_MAGIC;
            }
        } else if (op == SCHED_OP_STOP) {
            sched_stop();
        } else if (op == SCHED_OP_READY) {
            st = (plen >= 8u && sched_set_ready(pw[0], pw[1]) == 0) ? 0u : 0xe0000033u;
        } else if (op != SCHED_OP_STATUS) {
            st = 0xe0000034u;
        }
        if (op != SCHED_OP_STOP) sched_hb();
        uint32_t out[20];
        sched_tlm(out);
        out[16] = g_duplex_writes;
        out[17] = g_duplex_rejects;
        out[18] = ((volatile uint32_t *)(uintptr_t)L1C_RFC_CMD_BASE)[6];
        out[19] = SCHED->heartbeat;
        send_rsp(CMD_SCHED_CTL, st, out, (uint32_t)sizeof(out));
        break;
    }

    case CMD_STREAM_FIQ:
    case CMD_STREAM_DUPLEX: {
        uint32_t duplex     = (req->cmd == CMD_STREAM_DUPLEX);
        uint32_t ant_sel    = req->a0 & 0xffu;
        uint32_t n_frames   = req->a1;
        uint32_t continuous = duplex && (n_frames == DUPLEX_CONTINUOUS);
        if (!continuous && (n_frames == 0u || n_frames > (duplex ? 65535u : 4096u))) {
            send_rsp(req->cmd, 0xe0000014u, NULL, 0u);
            break;
        }

        volatile uint32_t *l1c = (volatile uint32_t *)(uintptr_t)L1C_CTRL_BASE;
        uint32_t ring = req->a0 & STREAM_F_RING;
        uint32_t ddc  = req->a0 & STREAM_F_DDC;
        g_comb_want = !ddc ? 0u : (req->a0 & STREAM_F_QUAD) ? 2u : (ant_sel < 2u && (req->a0 & STREAM_F_BOTH)) ? 1u : 0u;
        for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) {
            REG32(FIQ_RING_BASE + s * FIQ_SLOT_BYTES) = 0u;
        }
        uint32_t last_seq = l1c[8u];
        l1c[1u] = ant_sel;
        cm7_dsb();
        uint32_t dump = IQ_DUMP_REGS;
        if (ring) {
            if (ant_sel > 3u) ant_sel = 1u;
            g_rr_fast = RX_RATE2 == FIQ_MAGIC;
            if (g_rr_fast && g_dsp_state == DSP_ARMED) { /* another program for the DSP since the last stream (ml-link going to 40 MHz and back): it starts anew */
                g_dsp_tries = 0u;
                do dsp_boot(); while (g_dsp_state != DSP_RUNS && ++g_dsp_tries < 3u);
            }
            g_wide = g_wide_want = 0u;
            ring_begin(ant_sel);
        } else {
            l1c[0u] = FIQ_MAGIC;
        }
        cm7_dsb();

        /* Commit stream header: 0xffffffff signals unlimited continuous streaming */
        struct fpvs_rsp hdr = {
            FPVS_MAGIC, req->cmd, 0u,
            continuous ? DUPLEX_CONTINUOUS : (n_frames * FIQ_SLOT_BYTES)
        };
        if (usb_send_buf(&hdr, (uint32_t)sizeof(hdr)) != 0) {
            l1c[0u] = 0u;
            cm7_dsb();
            if (ring) iq_ring_stop(dump);
            break;
        }

        uint32_t sent = 0u, idle_ms = 0u, exit_why = 0u, ping = 0u, again = 0u;
        uint32_t t_start = ap_now_ms(), idle_t0 = t_start;
        uint32_t max_ms = continuous ? 0u : (n_frames * 4u + 500u);
        g_duplex_end = 0u;
        duplex_reset();

        /* Pre-arm EP1 OUT immediately for zero-latency full-duplex control */
        if (duplex && !g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
            (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
        }

        while ((continuous || sent < n_frames) && !g_duplex_end && !g_dx_next_cmd &&
               g_usb.configured && idle_ms < 500u &&
               (continuous || (uint32_t)(ap_now_ms() - t_start) < max_ms)) {
            (void)s2_dwc3_poll(&g_usb);
            heat_poll();
            /* While decoding one order a turn: a quarter of a beacon is copied in ~0.4 ms, and eight at once held the rows up by 1.3-1.9 ms
             * in every burst that was lost (live, 2026-12-28) */
            if (duplex && !(g_ml.on && g_ml_wide && mlx_behind())) (void)duplex_poll(g_ml.on && g_ml.dec ? (g_ml_pkts ? g_ml_pkts : 1u) : 8u);
            if (g_duplex_end || g_dx_next_cmd || !g_usb.configured) break;
            if (duplex) reply_policy();

            uint32_t best_seq = 0u, best_base = 0u;
            cm7_dmb();
            uint32_t end_bb28 = 0u;
            if (ring && g_rr_fast && !g_wide && !g_burst_mhz && g_ml.on != (g_ml_want != 0u) &&
                (g_ml.on || !g_ml_fails || bb_since(g_ml_retry_bb) > 6144000u)) { /* (a failed switch again after 50 ms, three times in a row) */
                int why = 0;
                if (g_ml_want) {
                    g_ml_tries++;
                    g_ml_retry_bb = bb_now();
                    why = ml_on(dump);
                    g_ml_fails = why ? g_ml_fails + 1u : 0u;
                }
                if (!g_ml_want || why != 0) {
                    ml_off(dump);
                    if (why) g_ml_why = (uint32_t)why;
                    if (!why || g_ml_fails >= 3u) g_ml_want = g_ml_fails = 0u;
                    ring_begin(ant_sel);
                    ring_hurt(dump);
                }
                g_rr_seq += 16u;
                continue;
            }
            if (ring && g_rr_fast && !g_wide && !g_ml.on && burst_wanted()) {
                burst_on(dump, ant_sel);
                continue;
            }
            if (g_burst_mhz) {
                const uint32_t end = burst_step();
                if (end == 1u || g_burst_go == 0u) {
                    burst_off(dump, ant_sel);
                    continue;
                }
                if (end == 2u) {
                    burst_change(dump, ant_sel);
                    continue;
                }
                idle_ms = 0u;
                idle_t0 = ap_now_ms();
                if (g_b.sent == g_b.made || g_usb.ep1_in_busy) continue;
                if (burst_send() != 0) {
                    exit_why = 6u;
                    break;
                }
                sent++;
                continue;
            }
            if (ring && g_rr_fast && !g_ml.on && g_wide != g_wide_want) {
                iq_ring_stop(dump);
                g_wide = g_wide_want;
                g_wide_four = g_wide ? g_wide_four_want : 0u;
                g_wide_part = wide_parts();
                if (!g_wide) ring_begin(ant_sel);
                g_rr_seq += 16u;
                continue;
            }
            if (ring && g_ml.on && g_ml_wide) {
                exit_why = mlx_turn();
                if (exit_why) {
                    g_stream_tx_err++;
                    break;
                }
                idle_ms = 0u;
                idle_t0 = ap_now_ms();
                continue;
            }
            if (ring && g_ml.on) {
                g_ml_slot_next = AP_BOUNCE_BASE + ping * FIQ_SLOT_BYTES;   /* what the next fill writes (ml_capture()) */
                best_base = ml_step() ? IQ_RING_BASE : 0u;
                if (duplex && !best_base && ml_word_due() && !g_usb.ep1_in_busy && usb_tx_wait_duplex(200u, duplex) == 0 &&
                    s2_dwc3_bulk_tx_start_zlp(&g_usb, ml_word(g_ml_slot_next), WIRE_WORDS, 1) != 0) {
                    g_stream_tx_err++;
                    exit_why = 6u;
                    break;
                }
                end_bb28 = REG32(BB_TIMER_0);
                best_seq = g_rr_seq;
            } else if (ring) {
                best_base = g_wide ? wide_next(dump, &end_bb28) : ring_next(dump, &end_bb28);
                best_seq = g_rr_seq;
            }
            for (uint32_t s = 0u; !ring && s < FIQ_RING_SLOTS; s++) {
                uint32_t base = FIQ_RING_BASE + s * FIQ_SLOT_BYTES;
                const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)base;
                uint32_t sh = p[0];
                if (sh == 0u || (int32_t)(sh - last_seq) <= 0) continue;
                if (p[1] != FIQ_MAGIC || p[2] != sh || REG32(base + FIQ_SEQ_TAIL_OFF) != sh) continue;
                if (best_base == 0u || (int32_t)(sh - best_seq) < 0) {
                    best_seq = sh;
                    best_base = base;
                }
            }
            if (best_base == 0u) {
                uint32_t now = ap_now_ms();
                uint32_t dt = now - idle_t0;
                if (dt > 0u) {
                    idle_ms += dt;
                    idle_t0 = now;
                    g_dx_prof[6] += dt;
                    if (idle_ms == dt) SCHED->rsv0[1] = l1c[6u];
                    SCHED->rsv0[0] = l1c[0u];
                    SCHED->rsv0[2] = l1c[6u];
                }
                /* A capture that has been set going and gives nothing (now and then after Moonlight mode): anew, instead of the stream's end after 500 ms */
                if (ring && g_rr_fast && !g_wide && !g_ml.on && !g_burst_mhz && again < 6u && idle_ms >= 60u * (again + 1u)) {
                    again++;
                    g_ring_again++;
                    iq_ring_stop(dump);
                    ring_begin(ant_sel);
                    ring_hurt(dump);
                    g_rr_seq += 16u;
                }
                continue;
            }
            idle_ms = again = 0u;
            idle_t0 = ap_now_ms();

            /* Fill into next 64 KiB contiguous ping-pong SHARERAM slot while previous slot DMAs out */
            uint32_t b0 = AP_BOUNCE_BASE + ping * FIQ_SLOT_BYTES;
            uint32_t b1 = b0 + FIQ_CHUNK_BYTES;
            uint32_t wire = 2u * FIQ_CHUNK_BYTES;
            if (ring && g_ml.on) {
                if (g_usb.ep1_in_busy && usb_tx_wait_duplex(200u, duplex) != 0) { /* (ml_word()'s went from this very place) */
                    g_stream_tx_err++;
                    exit_why = 5u;
                    break;
                }
                wire = ml_fill(b0, b1, end_bb28);
            } else if (ring && g_wide) {
                wire = wide_fill(b0, b1, best_base, ant_sel, end_bb28);
            } else if (ring) {
                if (!g_rr_fast) {
                    if (g_dsp_state == DSP_ARMED) {
                        iq_ring_stop(dump);
                        dsp_swap(l1c);
                        if (g_dsp_state != DSP_RUNS) {
                            ring_begin(ant_sel);
                            continue;
                        }
                    }
                    if (g_dsp_state == DSP_RUNS) {
                        RX_RATE2 = FIQ_MAGIC;
                        cm7_dsb();
                        g_rr_fast = 1u;
                        ring_begin(ant_sel);
                        g_rr_seq += 16u;
                        continue;
                    }
                }
                wire = ring_fill_slot(b0, b1, best_base, ant_sel, end_bb28, ddc);
            } else {
                fast_copy32(b0, best_base, FIQ_CHUNK_BYTES);
                fast_copy32(b1, best_base + FIQ_CHUNK_BYTES, 28800u);
                REG32(b1 + (FIQ_CHUNK_BYTES - 4u)) = REG32(best_base + FIQ_SEQ_TAIL_OFF);
                cm7_dmb();
                const volatile uint32_t *bh = (const volatile uint32_t *)(uintptr_t)b0;
                uint32_t btail = REG32(b1 + (FIQ_CHUNK_BYTES - 4u));
                if (bh[0] != best_seq || bh[1] != FIQ_MAGIC || bh[2] != best_seq ||
                    btail != best_seq || REG32(best_base) != best_seq) {
                    uint32_t cur_seq = l1c[8u];
                    last_seq = ((int32_t)(cur_seq - best_seq) > 1) ? (cur_seq - 1u) : best_seq;
                    continue;
                }
            }

            if (duplex) {
                volatile uint32_t *tw = (volatile uint32_t *)(uintptr_t)(
                    wire == WIRE_WORDS ? b0 + WIRE_WORDS_TLM : (wire == FIQ_CHUNK_BYTES ? b0 : b1) + (FIQ_TLM_OFF - FIQ_CHUNK_BYTES));
                if (!g_wide && !g_ml.on) rxgain_keep();
                stream_tlm((uint32_t)(uintptr_t)tw);
            }

            /* Wait for prior ping-pong USB3 IN transfer (usually already done in <170 us!) */
            if (usb_tx_wait_duplex(200u, duplex) != 0) {
                g_stream_tx_err++;
                exit_why = 5u;
                break;
            }
            cm7_dsb();
            /* Send whole slot zero-copy; append ZLP only on short 3072 B slots so xHCI completes immediately */
            if (s2_dwc3_bulk_tx_start_zlp(&g_usb, b0, wire, (wire < FIQ_CHUNK_BYTES) ? 1 : 0) != 0) {
                g_stream_tx_err++;
                exit_why = 6u;
                break;
            }
            ping ^= 1u;
            last_seq = best_seq;
            sent++;
            g_stream_tx_ok++;

            if (duplex && (continuous || sent < n_frames)) (void)duplex_poll(8u);
        }

        if (exit_why == 0u) {
            if (!continuous && sent >= n_frames) exit_why = 1u;
            else if (g_duplex_end || g_dx_next_cmd) exit_why = 2u;
            else if (idle_ms >= 250u) exit_why = 3u;
            else exit_why = 4u;
        }
        g_stream_tx_err = (g_stream_tx_err & 0x0fffffffu) | (exit_why << 28);

        if (g_burst_mhz) burst_off(dump, ant_sel); /* (another stream may follow) */
        if (g_ml.on) ml_off(dump);
        g_ml_want = g_ml_tries = g_ml_fails = g_ml_why = g_ml_wide_req = 0u;
        g_hop = 0u;
        g_ml_later = g_ml_latered = 0;
        g_ml_shift = 0;                 /* what was found by looking for the rows at one width is not for the other */
        l1c[0u] = 0u;
        cm7_dsb();
        if (ring) iq_ring_stop(dump);
        (void)usb_tx_wait(200u);
        sched_stop();
        break;
    }

    default:
        send_rsp(req->cmd, 0xdead0001u, NULL, 0u);
        break;
    }
}

int main(void) {
    s2_ap_mpu_init_fpvos();
    cm7_dwt_init();
    ap_calibrate_clock();
    g_ms_last_cyc = cm7_cycles();
    heat_begin();

    (void)s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);
        (void)ap_now_ms();
        heat_poll();

        if (g_usb.configured) {
            if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
            }
            if (g_usb.ep1_out_done) {
                g_usb.ep1_out_done = 0u;
                uint32_t rxlen = g_usb.ep1_out_len;
                if (rxlen >= sizeof(struct fpvs_req)) {
                    struct fpvs_req req;
                    const volatile uint32_t *rw = (const volatile uint32_t *)(uintptr_t)g_usb.dma->bulk_rx_buf;
                    req.magic = rw[0];
                    req.cmd   = rw[1];
                    req.a0    = rw[2];
                    req.a1    = rw[3];
                    if (req.magic == FPVS_MAGIC) {
                        handle_fpvs_cmd(&req);
                    }
                }
                if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                    (void)s2_dwc3_bulk_rx_arm(&g_usb, DUPLEX_RX_ARM);
                }
            }
        }
    }
}
