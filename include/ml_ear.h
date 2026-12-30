/* Does the VTX hear us? While it does it sends a report or a link record about every 0.1 s in front of its video (live 2026-12-30: 818 pauses, the longest 0.22 s). While it does not, none comes, though
 * its video goes on for 2.00 s after the last call that it heard; then it drops the link and is gone for about a second. After something had been in the way for 1 s it heard nothing more of us in 8 of 13
 * cases, also with our calls at the very place where its rows showed it to be. Why is not known: its window may lie beside that place, or it may be tuned beside our carrier. So while it is deaf each
 * call tries another place or carrier (its own carrier was the same within 100 Hz before and after, so that is no hint; the call's tones lie 10.9 kHz apart); when a report comes, which of the last ones it was is found by halves. (That one try a call beats blocks, and the halves: simulated)
 * No hardware in here: test/ml_ear_test.c     SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_EAR_H
#define ML_EAR_H
#include <stdint.h>
#include <string.h>
#define MLE_DEAF      200                       /* banks read right without a word from it: deaf. (Banks, not time: with half of them lost half of its words are lost too. 574 a second) */
#define MLE_DEAF_GAP  100                       /* after something was in the way: its word came within 0.10 s, or not at all */
#define MLE_WAIT_US   400000u                   /* and so long nothing is asked of it. (With few banks right it may hear us well, and another channel may be the way out) */
#define MLE_KNOWN     20                        /* so many words in this link: it is one that sends them */
#define MLE_LAG       24                        /* calls: a word is an answer to one of so many before it */
#define MLE_SILENT    40                        /* calls without a word: these are not heard. (0.28 s: its longest pause was 0.22) */
#define MLE_SOONEST   3                         /* no word can be an answer to a call made later than that: two are on their way already */
#define MLE_DROPS_US  2000000u
#define MLE_REACH     144                       /* samples of 44.8 MS/s to either side */
#define MLE_BACK_HZ   250                       /* found beside our carrier: back to it by so much a call */
typedef struct { int16_t at, hz; } mle_try;     /* later than the place where it should be (samples, in fours); above our carrier */
typedef struct {
    uint64_t told_us, gap_us;                   /* its last word; its picture was back after something in the way */
    uint32_t told;                              /* words in this link */
    int      rights, gap;                       /* banks read right since then; something was in the way since then */
    int      on;                                /* 0: nothing is tried, 1 trying, 2 which one was it, 3 found: on the way back to our carrier, 4 there */
    uint32_t n, sent, asked;                    /* the next try; calls since the start; calls of this look */
    int      half, sure;                        /* the first `half` of cand are being tried; it was heard itself, not only left over */
    mle_try  hist[32], cand[MLE_LAG], found; int cand_n;
} ml_ear;
static inline void mle_new(ml_ear *e) { memset(e, 0, sizeof *e); }
/* Coarse to fine, ours in between: it may come back by itself */
#define MLE_ROUND 75u
static inline mle_try mle_nth(uint32_t n) {
    static const uint8_t T[12] = { 6, 3, 9, 12, 2, 5, 8, 11, 1, 4, 7, 10 };                          /* x 12 samples */
    static const uint8_t F[9] = { 6, 12, 3, 9, 18, 24, 15, 21, 30 };                                  /* x 500 Hz */
    static const uint8_t B[6][2] = { { 3, 6 }, { 6, 6 }, { 9, 6 }, { 3, 12 }, { 6, 12 }, { 9, 12 } };  /* both */
    mle_try t = { 0, 0 };
    n %= MLE_ROUND;                                                                                    /* 36 + 6 + 24, and every eighth ours */
    if (n % 8u == 7u) return t;
    n -= (n + 1u) / 8u;
    if (n < 36u) { const uint32_t k = n / 4u, s = n & 1u; if (n & 2u) t.hz = (int16_t)((s ? -500 : 500) * F[k]); else t.at = (int16_t)((s ? 12 : -12) * T[k]); return t; }
    n -= 36u;
    if (n < 6u) { t.at = (int16_t)((n & 1u ? 12 : -12) * T[9u + n / 2u]); return t; }
    n -= 6u;
    t.at = (int16_t)((n & 1u ? 12 : -12) * B[n / 4u][0]); t.hz = (int16_t)((n & 2u ? -500 : 500) * B[n / 4u][1]);
    return t;
}
static inline int mle_same(mle_try a, mle_try b) { return a.at == b.at && a.hz == b.hz; }
static inline int mle_deaf(const ml_ear *e) { return e->told >= MLE_KNOWN && e->rights >= (e->gap ? MLE_DEAF_GAP : MLE_DEAF); }
/* It may not hear us: nothing is asked of it now */
static inline int mle_unsure(const ml_ear *e, uint64_t now) { return e->told >= MLE_KNOWN && ((e->gap && now - e->gap_us < MLE_WAIT_US) || e->on || mle_deaf(e)); }
/* deaf: from now on each call is another one */
static inline void mle_start(ml_ear *e) { e->on = 1; e->n = e->sent = e->asked = 0; e->cand_n = 0; }
/* a bank read right; the first one after something was in the way: gap (a search under way begins again: it may listen elsewhere now) */
static inline void mle_right(ml_ear *e, int gap, uint64_t now) {
    if (gap) { if (!e->gap) e->gap_us = now; e->gap = 1; e->rights = 0; if (e->on == 1 || e->on == 2) mle_start(e); }
    e->rights++;
}
static inline void mle_halve(ml_ear *e) { e->half = (e->cand_n + 1) / 2; e->asked = 0; if (e->cand_n == 1 && e->sure) { e->found = e->cand[0]; e->on = 3; } }
/* a word from it */
static inline void mle_word(ml_ear *e, uint64_t now) {
    e->told_us = now; e->told++; e->rights = e->gap = 0;
    if (e->on != 1 && e->on != 2) return;
    mle_try sent[MLE_LAG], both[MLE_LAG]; int n = 0, m = 0;
    for (uint32_t k = 1; k <= MLE_LAG && k <= e->sent; k++) {           /* the newest first */
        const mle_try t = e->hist[(e->sent - k) & 31u]; int is = 0;
        for (int i = 0; i < n; i++) is |= mle_same(sent[i], t);
        if (!is) sent[n++] = t;
    }
    if (!n) return;
    for (int i = 0; i < n; i++) for (int k = 0; k < e->cand_n; k++) if (mle_same(sent[i], e->cand[k])) { both[m++] = sent[i]; break; }
    if (m && !(e->on == 2 && !e->sure && e->asked < MLE_SOONEST)) { memcpy(e->cand, both, sizeof both); e->cand_n = m; } else { memcpy(e->cand, sent, sizeof sent); e->cand_n = n; }
    e->on = 2; e->sure = 1;
    mle_halve(e);
}
/* What the next call is to be. seen: its banks still come (otherwise there is nothing to learn, and nothing is used up) */
static inline mle_try mle_call(ml_ear *e, int seen) {
    mle_try t = { 0, 0 };
    if (!e->on) return t;
    if (e->on >= 3) {
        const int h = e->found.hz;
        e->found.hz = (int16_t)(h > MLE_BACK_HZ ? h - MLE_BACK_HZ : h < -MLE_BACK_HZ ? h + MLE_BACK_HZ : 0);
        if (!h) e->on = 4;
        return e->found;
    }
    if (!seen) { e->hist[e->sent++ & 31u] = t; return t; }
    if (e->on == 2 && e->asked >= MLE_SILENT) {        /* none of these */
        if (e->half < e->cand_n) { e->cand_n -= e->half; memmove(e->cand, e->cand + e->half, (size_t)e->cand_n * sizeof *e->cand); e->sure = 0; mle_halve(e); }
        else { e->on = 1; e->cand_n = 0; }
    }
    if (e->on == 2) t = e->cand[e->asked++ % (uint32_t)e->half];
    else t = mle_nth(e->n++);
    e->hist[e->sent++ & 31u] = t;
    return t;
}
/* Its video has ended when it had to, 2.00 s after the last call that it can have heard: it has dropped the link. right: the last bank read right; gone: cycles without */
static inline int mle_dropped(const ml_ear *e, uint64_t right, int gone, uint64_t now) {
    return e->told >= MLE_KNOWN && (e->gap || mle_deaf(e)) && gone >= 4 && now - right > 28000u && right >= e->told_us + MLE_DROPS_US - 50000u && right <= e->told_us + MLE_DROPS_US + 250000u;
}
#endif
