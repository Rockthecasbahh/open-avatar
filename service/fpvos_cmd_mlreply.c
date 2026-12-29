/*
 * fpvos_cmd_mlreply.c — `fpvos_view ml-reply`: the goggles stand in for a Walksnail Moonlight VRX and send its reply, one burst a
 * cycle, timed from the VTX's own bursts. Bursts come ready made from the PC (a bench command: `ml-link` makes its own).
 *
 *   fpvos_view ml-reply --bursts=FILE [--seconds=N] [--delay-us=5874.14] [--carrier-hz=-493312.5] [--mhz=5842]
 *                       [--ant=1] [--rms=500] [--live-tx [--tx-gain=0x00]] [--dump=FILE [--dump-at=SECONDS]]
 *
 * Without --live-tx nothing is transmitted: the L1C runs the schedule with a program that does not switch the transmitter on
 * (a dry run), and everything else is the same. With it: chain 0, gain within AR8030_S2_TX_GAIN_SAFE_MIN..MAX, the L1C stops
 * 200 ms after our last heartbeat.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sched.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_tx.h"
#include "fpvos_session.h"
#include "fpvos_tx_sched.h"
#include "fpvos_view_internal.h"
#include "ml_mark.h"
#include "s2_loader.h"

#define MLR_BURSTS     32
#define MLR_N          11264u                 /* samples a burst, 11.2 MS/s */
#define MLR_TX_HZ      11.2e6
#define MLR_TPS        (122880.0 / 5600.0)    /* ticks a sample at 5.6 MS/s */
#define MLR_WRAP       ((int64_t)AR8030_BB28_PERIOD_TICKS)
#define MLR_PERIOD_US  7163.10
#define MLR_FIT        64
#define MLR_LEAD_US    30000.0
/* Whether the VTX sends new data: a stalled VTX repeats its last 5 blocks, so each burst is then a copy of the one 5 before.
 * Similarity over 0.3..2.8 ms after the mark, best of lags -1, 0, +1: live 0.09 (at most 0.23), stalled 0.80 (at least 0.74),
 * in two recordings. */
#define MLR_REP_W0     1680                   /* 0.3 ms */
#define MLR_REP_W      14000                  /* 2.5 ms */
#define MLR_REP_SAME   0.5
#define MLR_TRK_WIN    112                    /* tracking: search +-20 us around the prediction */
#define MLR_TRK_OK_US  3.0                    /* a mark further than this from the prediction is not taken */
#define MLR_TRK_LOST   40                     /* this many cycles in a row without a mark: search afresh */
#define MLR_DUMP_SLOTS 1000                   /* --dump: 1 s of slots (22.4 MB), from 1 s into the run */
_Static_assert(MLR_N * 4u / 4u <= S2_DUPLEX_MAX_CHUNK, "one write too long");

typedef struct {
    ar8030_ci16 *iq[MLR_BURSTS];
    ml_mark      mark;
    int16_t      cring[2 * ML_BUF];          /* the samples, stream index i at [2 * (i % ML_BUF)] */
    int16_t      rep[6][2 * (MLR_REP_W + 2)];/* windows of the last 6 bursts */
    double       rep_mark[6];
    uint32_t     rep_n, rep_fresh, rep_same, rep_fresh_s, rep_same_s; /* totals, and since the last status line */
    int          have_slot;
    uint32_t     last_seq;
    int64_t      tick;                       /* unwrapped tick of the last slot's end */
    int64_t      idx;                        /* stream index of the next sample */
    int64_t      idx_tick0;                  /* tick of stream index 0 (from the latest slot) */
    double       marks[MLR_FIT];             /* in ticks */
    int          n_marks, total_marks;
    double       a, b, jit;                  /* fit: mark k = a + b k; residual rms (ticks) */
    int64_t      k0;
    int          fitted;
    double       delay_ticks;
    uint32_t     slot_addr[2];
    uint32_t     next_seq;                   /* the next reply to stage */
    s2_sched_tlm tlm;
    int          tlm_ok;
    int          started;
    uint64_t     last_hb, last_anchor;
    int          anchor_req;
    uint32_t     anchor_tx, anchor_frac, period_q8;
    int          stage_part;                 /* 0: nothing pending; 1..4: the next write; 5: ready to send */
    uint32_t     stage_seq;
    uint32_t     staged, slots_seen, slots_missed, slots_stale;
    uint64_t     t0_us, end_us, next_print; /* end_us: the run phase stops there (0: no end) */
    uint32_t     sent[8], dbg, pulls;              /* packets sent by op; MLR_DEBUG: slots still to print */
    int          tracking, trk_miss;
    double       trk_next;                   /* on-air tick of the next expected VTX burst start */
    uint32_t     trk_got, trk_off, trk_none; /* marks taken, refused for being off the rhythm, not found */
    uint32_t     dump_left;
    uint64_t     dump_from;
    FILE        *dump;                       /* --dump: per slot seq, pay_len, end tick (int64), 5,600 I/Q int16; run phase only */
} mlr_ctx;

static uint64_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

/* fit marks to a straight line in the cycle number */
static void mlr_fit(mlr_ctx *c) {
    const double p0 = MLR_PERIOD_US * AR8030_S2_TICKS_PER_US;
    int n = c->n_marks < MLR_FIT ? c->n_marks : MLR_FIT;
    if (n < 8) return;
    double t0 = c->marks[(c->total_marks - n) % MLR_FIT];
    double sk = 0, st = 0, skk = 0, skt = 0;
    double k[MLR_FIT], t[MLR_FIT];
    for (int i = 0; i < n; i++) {
        t[i] = c->marks[(c->total_marks - n + i) % MLR_FIT] - t0;
        k[i] = floor(t[i] / p0 + 0.5);
        sk += k[i]; st += t[i]; skk += k[i] * k[i]; skt += k[i] * t[i];
    }
    double den = n * skk - sk * sk;
    if (den <= 0) return;
    double b = (n * skt - sk * st) / den, a = (st - b * sk) / n, e = 0;
    for (int i = 0; i < n; i++) { double r = t[i] - (a + b * k[i]); e += r * r; }
    if (fabs(b / p0 - 1.0) > 1e-3) return;
    c->a = a + t0;
    c->b = b;
    c->jit = sqrt(e / n);
    c->fitted = 1;
}

/* the reply's on-air start for the first cycle at or after tick `from` */
static void mlr_predict(const mlr_ctx *c, double from, uint32_t *atx, uint32_t *afr) {
    double t = c->a + c->delay_ticks;
    double k = ceil((from - t) / c->b);
    double on = t + c->b * k;
    double w = fmod(on, (double)MLR_WRAP);
    if (w < 0) w += (double)MLR_WRAP;
    *atx = (uint32_t)floor(w);
    *afr = (uint32_t)floor((w - floor(w)) * 256.0);
}

/* m: a new mark (stream index); its window is in the ring already (marks come 3 ms after the burst starts) */
static void mlr_repeat(mlr_ctx *c, double m) {
    const uint32_t j = c->rep_n % 6u;
    const int64_t base = (int64_t)llround(m) + MLR_REP_W0 - 1;
    if (base + MLR_REP_W + 2 > c->idx) return;
    for (int i = 0; i < MLR_REP_W + 2; i++) {
        const int64_t r = (base + i) % ML_BUF;
        c->rep[j][2 * i] = c->cring[2 * r];
        c->rep[j][2 * i + 1] = c->cring[2 * r + 1];
    }
    c->rep_mark[j] = m;
    c->rep_n++;
    if (c->rep_n < 6u) return;
    const uint32_t o = (c->rep_n - 6u) % 6u;   /* five bursts before */
    const double span = (m - c->rep_mark[o]) / ML_RATE * 1e6 - 5.0 * MLR_PERIOD_US;
    if (fabs(span) > 50.0) return;
    const int16_t *x = c->rep[j] + 2, *y0 = c->rep[o];
    double best = 0.0;
    for (int lag = 0; lag < 3; lag++) {
        const int16_t *y = y0 + 2 * lag;
        double re = 0, im = 0, px = 0, py = 0;
        for (int i = 0; i < MLR_REP_W; i++) {
            const double xr = x[2 * i], xi = x[2 * i + 1], yr = y[2 * i], yi = y[2 * i + 1];
            re += xr * yr + xi * yi;
            im += xi * yr - xr * yi;
            px += xr * xr + xi * xi;
            py += yr * yr + yi * yi;
        }
        const double v = px > 0 && py > 0 ? sqrt((re * re + im * im) / (px * py)) : 0.0;
        if (v > best) best = v;
    }
    if (best > MLR_REP_SAME) { c->rep_same++; c->rep_same_s++; }
    else { c->rep_fresh++; c->rep_fresh_s++; }
}

/* a mark (stream index m, on-air tick t): into the fit, unless the rhythm is known and it is off it */
static int mlr_take(mlr_ctx *c, double m, double t) {
    if (c->fitted && c->n_marks >= 16) {
        const double k = floor((t - c->a) / c->b + 0.5), r = t - (c->a + c->b * k);
        if (fabs(r) > MLR_TRK_OK_US * AR8030_S2_TICKS_PER_US) { c->trk_off++; return 0; }
    }
    c->marks[c->total_marks % MLR_FIT] = t;
    c->total_marks++;
    c->n_marks++;
    c->trk_got++;
    mlr_fit(c);
    mlr_repeat(c, m);
    return 1;
}

static void mlr_track(mlr_ctx *c) {
    for (;;) {
        const double ei = (c->trk_next - (double)c->idx_tick0) / MLR_TPS;   /* the stream index expected */
        if (ei + 16300.0 > (double)c->idx) return;                           /* not all there yet: 2.9 ms, for mlr_repeat too */
        double m;
        int got = ml_mark_at(&c->mark, ei, MLR_TRK_WIN, &m) && mlr_take(c, m, (double)c->idx_tick0 + m * MLR_TPS);
        if (got) c->trk_miss = 0;
        else { c->trk_none++; c->trk_miss++; }
        const double k = floor((c->trk_next - c->a) / c->b + 0.5);
        c->trk_next = c->a + c->b * (k + 1.0);
        if (c->trk_miss >= MLR_TRK_LOST) {           /* lost: search afresh, with a new fit */
            c->tracking = 0;
            c->trk_miss = 0;
            c->n_marks = 0;
            ml_mark_reset(&c->mark, c->idx);
            return;
        }
    }
}

static void mlr_status(mlr_ctx *c) {
    printf("ml-reply: %3.0f s  VTX %d marks, T %.3f us, jitter %.2f us | staged %u, fired %u, missed %u, late %u, "
           "on air seq %u, watchdog %u | slots %u missed %u stale %u | VTX fresh %u, repeating %u | marks %s: taken %u, off %u, none %u\n",
           (double)(now_us() - c->t0_us) / 1e6, c->total_marks, c->b / AR8030_S2_TICKS_PER_US, c->jit / AR8030_S2_TICKS_PER_US,
           c->staged + 2u, c->tlm.fires, c->tlm.misses, c->tlm.late, c->tlm.consume_seq, c->tlm.wd_trips,
           c->slots_seen, c->slots_missed, c->slots_stale, c->rep_fresh_s, c->rep_same_s, c->tracking ? "tracking" : "searching",
           c->trk_got, c->trk_off, c->trk_none);
    c->rep_fresh_s = c->rep_same_s = 0u;
    c->trk_got = c->trk_off = c->trk_none = 0u;
    fflush(stdout);
}

static int mlr_slot_cb(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    mlr_ctx *c = ctx;
    if (c->end_us) {
        const uint64_t now = now_us();
        if (now >= c->next_print) { c->next_print += 1000000u; mlr_status(c); }
        if (now >= c->end_us) return 1;
    }
    const uint32_t seq = rd32(slot + 8u), bb28 = rd32(slot + 12u), pay = rd32(slot + 28u);
    s2_sched_tlm_from_slot(slot, &c->tlm);
    c->tlm_ok = 1;
    if (c->started && c->dbg) {
        c->dbg--;
        printf("dbg pulls %u %6.1f ms seq %u en %u hb_seen %u hb_age %u fires %u miss %u late %u st %u/%u | sent hb %u anc %u wr %u rdy %u\n",
               c->pulls, (double)(now_us() - c->t0_us) / 1e3, seq, c->tlm.enabled, c->tlm.hb_seen, c->tlm.hb_age, c->tlm.fires, c->tlm.misses,
               c->tlm.late, c->tlm.slot_state[0], c->tlm.slot_state[1], c->sent[S2_DUPLEX_OP_HB], c->sent[S2_DUPLEX_OP_ANCHOR],
               c->sent[S2_DUPLEX_OP_WRITE], c->sent[S2_DUPLEX_OP_READY]);
    }
    c->slots_seen++;
    if (pay != S2_FIQ_DDC_BYTES) return g_stop;
    int64_t end = c->have_slot ? ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), c->tick, 122880) : (int64_t)ar8030_bb28_to_ticks(bb28);
    /* the slot numbers do not show every gap (the ring can be a whole lap ahead), and a stale bank can come late: go by time */
    if (c->have_slot && end <= c->tick) { c->slots_stale++; return g_stop; }
    if (!c->have_slot || llabs(end - c->tick - 122880) > 64) {
        if (c->have_slot) c->slots_missed += (uint32_t)llround((double)(end - c->tick) / 122880.0) - 1u;
        ml_mark_reset(&c->mark, c->idx);
    }
    c->have_slot = 1;
    c->last_seq = seq;
    c->tick = end;
    /* sample 0 of this slot is on air at end - 1 ms - the resampler's delay */
    c->idx_tick0 = end - 122880 - AR8030_SLOT_DELAY_TICKS - (int64_t)llround((double)c->idx * MLR_TPS);
    static int16_t ord[2 * AR8030_SLOT_OUT];
    const int16_t *in = (const int16_t *)(const void *)(slot + 64u);
    enum { P = AR8030_SLOT_PHASES, N = AR8030_SLOT_LANES };
    for (int t = 0; t < AR8030_SLOT_OUT; t += P * N)
        for (int n = 0; n < N; n++)
            for (int p = 0; p < P; p++) {
                ord[2 * (t + n * P + p)] = in[2 * (t + p * N + n)];
                ord[2 * (t + n * P + p) + 1] = in[2 * (t + p * N + n) + 1];
            }
    if (c->dump && c->dump_left && ((c->end_us && now_us() >= c->dump_from) || (!c->end_us && getenv("MLR_DUMP_LOCK")))) {
        uint32_t h[4] = { seq, pay, (uint32_t)end, (uint32_t)((uint64_t)end >> 32) };
        fwrite(h, sizeof h, 1u, c->dump);
        fwrite(ord, sizeof ord, 1u, c->dump);
        c->dump_left--;
    }
    ml_dc_remove(ord, AR8030_SLOT_OUT);   /* after the dump, which keeps the samples as they came */
    for (int i = 0; i < AR8030_SLOT_OUT; i++) {
        const int64_t r = (c->idx + i) % ML_BUF;
        c->cring[2 * r] = ord[2 * i];
        c->cring[2 * r + 1] = ord[2 * i + 1];
    }
    ml_mark_add(&c->mark, ord, AR8030_SLOT_OUT);
    c->idx += AR8030_SLOT_OUT;
    if (c->tracking) {
        mlr_track(c);
    } else {
        double m;
        while (ml_mark_next(&c->mark, &m)) {
            const double t = (double)c->idx_tick0 + m * MLR_TPS;
            if (mlr_take(c, m, t) && c->fitted && c->n_marks >= 16 && c->jit < 1.0 * AR8030_S2_TICKS_PER_US) {
                c->tracking = 1;
                c->trk_miss = 0;
                c->trk_next = t + c->b;
                break;
            }
        }
    }
    return g_stop;
}

static int mlr_pull_one(void *ctx, s2_duplex_pkt *pk) {
    mlr_ctx *c = ctx;
    uint64_t now = now_us();
    if (now - c->last_hb > 20000u) {
        c->last_hb = now;
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_HB;
        return 1;
    }
    if (c->started && c->fitted && now - c->last_anchor > 100000u) {
        c->last_anchor = now;
        uint32_t atx, afr;
        mlr_predict(c, (double)c->tick + MLR_LEAD_US * AR8030_S2_TICKS_PER_US, &atx, &afr);
        memset(pk, 0, sizeof *pk);
        pk->op = S2_DUPLEX_OP_ANCHOR;
        pk->a0 = atx;
        pk->a1 = fpvos_sched_anchor_word(afr, (uint32_t)llround(c->b * 256.0));
        return 1;
    }
    if (!c->started || !c->tlm_ok) return 0;
    if (c->stage_part == 0) {
        /* stage the next reply when its slot is free and it is at most one ahead of the one on air */
        uint32_t s = c->next_seq, k = s & 1u;
        if (c->tlm.slot_state[k] != S2_SLOT_FREE || s > c->tlm.consume_seq + 1u) return 0;
        c->stage_seq = s;
        c->stage_part = 1;
    }
    /* four writes of 11,264 bytes (S2_DUPLEX_MAX_CHUNK is 16,384) */
    const uint32_t part = MLR_N * 4u / 4u, k = c->stage_seq & 1u;
    memset(pk, 0, sizeof *pk);
    if (c->stage_part <= 4) {
        const uint32_t off = (uint32_t)(c->stage_part - 1) * part;
        pk->op = S2_DUPLEX_OP_WRITE;
        pk->a0 = c->slot_addr[k] + off;
        pk->a1 = part;
        pk->data = (const uint8_t *)c->iq[c->stage_seq % MLR_BURSTS] + off;
        pk->len = part;
        c->stage_part++;
        return 1;
    }
    pk->op = S2_DUPLEX_OP_READY;
    pk->a0 = k;
    pk->a1 = c->stage_seq;
    c->stage_part = 0;
    c->next_seq++;
    c->staged++;
    return 1;
}

static int mlr_pull_cb(void *ctx, s2_duplex_pkt *pk) {
    mlr_ctx *c = ctx;
    c->pulls++;
    int r = mlr_pull_one(ctx, pk);
    if (r == 1 && pk->op < 8u) c->sent[pk->op]++;
    return r;
}

int cmd_ml_reply(int argc, char **argv) {
    const char *bursts = NULL, *dump = NULL;
    double dump_at = 1.0;
    double delay_us = 5874.14, carrier = -493312.5, rms = 500.0;
    uint32_t mhz = 5842u, ant = 1u, secs = 20u;
    int live = 0;
    uint8_t gain = AR8030_S2_TX_GAIN_SAFE_MIN;
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (!strncmp(a, "--bursts=", 9)) bursts = a + 9;
        else if (!strncmp(a, "--seconds=", 10)) secs = (uint32_t)strtoul(a + 10, NULL, 0);
        else if (!strncmp(a, "--delay-us=", 11)) delay_us = atof(a + 11);
        else if (!strncmp(a, "--carrier-hz=", 13)) carrier = atof(a + 13);
        else if (!strncmp(a, "--mhz=", 6)) mhz = (uint32_t)strtoul(a + 6, NULL, 0);
        else if (!strncmp(a, "--ant=", 6)) ant = (uint32_t)strtoul(a + 6, NULL, 0);
        else if (!strncmp(a, "--rms=", 6)) rms = atof(a + 6);
        else if (!strcmp(a, "--live-tx")) live = 1;
        else if (!strncmp(a, "--dump=", 7)) dump = a + 7;
        else if (!strncmp(a, "--dump-at=", 10)) dump_at = atof(a + 10);
        else if (!strncmp(a, "--tx-gain=", 10)) {
            unsigned long g = strtoul(a + 10, NULL, 0);
            if (g > 0xffu || !ar8030_s2_tx_gain_is_safe((uint8_t)g)) { fprintf(stderr, "ml-reply: unsafe --tx-gain\n"); return 2; }
            gain = (uint8_t)g;
        } else { fprintf(stderr, "ml-reply: unknown option %s\n", a); return 2; }
    }
    if (!bursts || secs < 1u || secs > 120u || ant > 3u || rms <= 0 || rms > 2000 || fabs(carrier) > 2.0e6) {
        fprintf(stderr, "usage: fpvos_view ml-reply --bursts=FILE [--seconds=1..120] [--delay-us=X] [--carrier-hz=X] [--mhz=N] "
                        "[--ant=0..3] [--rms=X] [--live-tx [--tx-gain=N]]\n");
        return 2;
    }
    mlr_ctx *c = calloc(1, sizeof *c);
    if (!c) return 1;
    /* the bursts: complex64 baseband -> carrier and scale -> int16 */
    FILE *f = fopen(bursts, "rb");
    float *raw = malloc((size_t)MLR_BURSTS * MLR_N * 8u);
    if (!f || !raw || fread(raw, 8u, (size_t)MLR_BURSTS * MLR_N, f) != (size_t)MLR_BURSTS * MLR_N) {
        fprintf(stderr, "ml-reply: cannot read %u bursts from %s\n", MLR_BURSTS, bursts);
        return 1;
    }
    fclose(f);
    double peak = 0;
    for (int b = 0; b < MLR_BURSTS; b++) {
        c->iq[b] = malloc(MLR_N * sizeof(ar8030_ci16));
        if (!c->iq[b]) return 1;
        const float *x = raw + (size_t)b * MLR_N * 2u;
        double pw = 0;
        for (uint32_t i = 0; i < MLR_N; i++) pw += (double)x[2 * i] * x[2 * i] + (double)x[2 * i + 1] * x[2 * i + 1];
        const double scale = rms / sqrt(pw / 10512.0);       /* the burst's own samples */
        for (uint32_t i = 0; i < MLR_N; i++) {
            const double ph = 2.0 * M_PI * carrier * i / MLR_TX_HZ, co = cos(ph), si = sin(ph);
            double re = (x[2 * i] * co - x[2 * i + 1] * si) * scale, im = (x[2 * i] * si + x[2 * i + 1] * co) * scale;
            if (fabs(re) > peak) peak = fabs(re);
            if (fabs(im) > peak) peak = fabs(im);
            re = re > 2047 ? 2047 : re < -2047 ? -2047 : re;
            im = im > 2047 ? 2047 : im < -2047 ? -2047 : im;
            c->iq[b][i].i = (int16_t)lrint(re);
            c->iq[b][i].q = (int16_t)lrint(im);
        }
    }
    free(raw);
    printf("ml-reply: %u bursts, rms %.0f, peak %.0f of 2047, carrier %+.1f Hz, %s\n", MLR_BURSTS, rms, peak, carrier,
           live ? "LIVE TRANSMIT" : "DRY RUN (transmitter stays off)");
    c->delay_ticks = delay_us * AR8030_S2_TICKS_PER_US;
    if (getenv("MLR_DEBUG")) c->dbg = (uint32_t)atoi(getenv("MLR_DEBUG"));
    if (dump && !(c->dump = fopen(dump, "wb"))) { fprintf(stderr, "ml-reply: cannot write %s\n", dump); return 1; }
    c->dump_left = MLR_DUMP_SLOTS;   /* MLR_DUMP_LOCK: the lock phase's first second instead */
    c->slot_addr[0] = S2_TX_SLOT0;
    c->slot_addr[1] = S2_TX_SLOT1;

    size_t ap_len = 0, l1c_len = 0;
    uint8_t *ap = fpvos_load_ap_image(&ap_len), *l1c = fpvos_load_l1c_image(&l1c_len);
    int rc = 1, loaded = 0;
    if (ap && l1c) {
        const s2_load_plan plan = { .ap = ap, .ap_len = ap_len, .l1c = l1c, .l1c_len = l1c_len };
        loaded = fpvos_radio_load(&plan, &g_stop) == 0;
    }
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    int ok = loaded && s2_bridge_tune_5g(mhz, 0x104u, &rst, 5000) == 0 && fpvos_dsp_image_load() == 0;
    printf("ml-reply: radio %s, tuned to %u MHz %s\n", loaded ? "loaded" : "NOT loaded", mhz, ok ? "ok, DSP running" : "FAILED");
    const uint32_t sel = ant | S2_STREAM_F_RING | S2_STREAM_F_DDC;
    uint32_t got = 0;

    /* 1. lock to the VTX */
    uint64_t t0 = now_us();
    c->t0_us = t0;
    while (ok && !g_stop && !(c->fitted && c->n_marks >= 32) && now_us() - t0 < 5000000u) {
        if (s2_bridge_stream_duplex(sel, 500u, mlr_slot_cb, c, mlr_pull_cb, c, &g_stop, &got, 3000) != 0 && got == 0) break;
    }
    printf("ml-reply: %d VTX bursts, %s: period %.3f us, jitter %.2f us; slots %u, missed %u, stale %u; VTX fresh %u, repeating %u\n", c->total_marks,
           c->fitted ? "locked" : "NOT locked", c->b / AR8030_S2_TICKS_PER_US, c->jit / AR8030_S2_TICKS_PER_US,
           c->slots_seen, c->slots_missed, c->slots_stale, c->rep_fresh, c->rep_same);
    ok = ok && c->fitted && c->jit < 2.0 * AR8030_S2_TICKS_PER_US;

    /* 2. the schedule */
    if (ok) {
        s2_sched_cfg sc;
        memset(&sc, 0, sizeof sc);
        c->period_q8 = (uint32_t)llround(c->b * 256.0);
        sc.period_q8 = c->period_q8;
        sc.lat_total = (uint32_t)((int32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS + (int32_t)AR8030_S2_PRE_SLOT_ADVANCE);
        sc.burst_ticks = ar8030_s2_txdfe_burst_ticks_at(MLR_N, MLR_TX_HZ);
        sc.slot_addr[0] = c->slot_addr[0];
        sc.slot_addr[1] = c->slot_addr[1];
        sc.slot_nsamp[0] = sc.slot_nsamp[1] = MLR_N;
        static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
        static const uint32_t k_noop_desc[7] = { 0x383c0028u, 0x00000027u, 0x90000000u, 0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u };
        ar8030_s2_rfc_tx_prog prog;
        uint32_t td[2][AR8030_S2_TXDFE_DESC_WORDS];
        if (live) {
            ar8030_s2_rfc_tx_fe_opts fe;
            memset(&fe, 0, sizeof fe);
            fe.fem_bank1_en = 1u; fe.fem_bank1_tx = 0x57u; fe.fem_bank1_rx = 0x4bu;   /* as fpvos_join.c */
            fe.fem_bank2_en = 0u;                                                    /* not the 6 to 7 dB more */
            fe.rx_mute = 1u;
            ok = ar8030_s2_build_rfc_tx_prog_ex(AR8030_S2_TX_5G_SPI_PORT, 1u, gain, 0x20u, sc.burst_ticks, &fe, &prog) == 0 &&
                 ar8030_s2_build_txdfe_desc(c->slot_addr[0], MLR_N, 0x50u, td[0]) == 0 &&
                 ar8030_s2_build_txdfe_desc(c->slot_addr[1], MLR_N, 0x51u, td[1]) == 0 &&
                 ar8030_s2_txdfe_rate(td[0], MLR_TX_HZ) == 0 && ar8030_s2_txdfe_rate(td[1], MLR_TX_HZ) == 0;
            sc.flags = S2_SCHED_F_LIVE | S2_SCHED_F_WAIT;
            sc.spi_words = prog.spi_words; sc.spi_cnt = prog.spi_count;
            sc.desc_words = prog.desc_words; sc.desc_cnt = prog.desc_count;
            sc.txdfe[0] = td[0]; sc.txdfe[1] = td[1];
        } else {
            sc.flags = 0u;
            sc.spi_words = k_noop_spi; sc.spi_cnt = 2u;
            sc.desc_words = k_noop_desc; sc.desc_cnt = 7u;
        }
        s2_sched_tlm t;
        ok = ok && s2_bridge_sched_config(&sc, &t, 3000) == 0;
        /* two replies staged before the start */
        for (uint32_t s = 0; ok && s < 2u; s++)
            ok = s2_bridge_tx_stage_at(c->slot_addr[s], c->iq[s], MLR_N * 4u, 3000) == 0 && s2_bridge_sched_ready(s, s, NULL, 2000) == 0;
        c->next_seq = 2u;
        s2_tx_info txi;
        uint32_t atx = 0, afr = 0;
        ok = ok && s2_bridge_tx_info(&txi, 2000) == 0;
        if (ok) {
            int64_t now_lin = ar8030_unwrap_lin(ar8030_bb28_to_ticks(txi.bb_now), c->tick, 0);
            mlr_predict(c, (double)now_lin + MLR_LEAD_US * AR8030_S2_TICKS_PER_US, &atx, &afr);
            ok = s2_bridge_sched_start(atx, fpvos_sched_anchor_word(afr, c->period_q8), 0u, &t, 2000) == 0;
        }
        printf("ml-reply: schedule %s: T=%.3f us, burst %u ticks, reply %.2f us after each VTX mark\n", ok ? "running" : "FAILED",
               c->b / AR8030_S2_TICKS_PER_US, sc.burst_ticks, delay_us);
        c->started = ok;
    }

    /* 3. run: one continuous stream (a heartbeat at least every 200 ms, or the L1C stops), ahead of ordinary threads, as join */
    if (ok) {
        c->next_print = now_us() + 1000000u;
        c->end_us = now_us() + (uint64_t)secs * 1000000u;
        c->dump_from = now_us() + (uint64_t)(dump_at > 0 ? dump_at * 1e6 : 0);
        c->dump_left = MLR_DUMP_SLOTS;
        struct sched_param rt = { .sched_priority = 2 };
        if (sched_setscheduler(0, SCHED_FIFO, &rt) != 0) (void)setpriority(PRIO_PROCESS, 0, -10);
        int sr = s2_bridge_stream_duplex(sel, S2_DUPLEX_CONTINUOUS, mlr_slot_cb, c, mlr_pull_cb, c, &g_stop, &got, 5000);
        rt.sched_priority = 0;
        (void)sched_setscheduler(0, SCHED_OTHER, &rt);
        if (now_us() < c->end_us && !g_stop) { fprintf(stderr, "ml-reply: stream ended early (%d, %u slots)\n", sr, got); ok = 0; }
        mlr_status(c);
    }
    s2_sched_tlm t;
    if (c->started) s2_bridge_sched_stop(&t, 2000);
    if (c->started) printf("ml-reply: stopped: fired %u, missed %u, late %u, done %u; radio took %u writes, refused %u, held %u, heartbeat %u\n",
                           t.fires, t.misses, t.late, t.done, t.duplex_writes, t.duplex_rejects, t.txdfe_hold, t.heartbeat);
    rc = ok ? 0 : 1;
    if (c->dump) fclose(c->dump);
    if (loaded) printf("ml-reply: DJI's radio %s\n", fpvos_radio_stock() == 0 ? "restored" : "NOT restored");
    return rc;
}
