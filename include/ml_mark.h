/*
 * ml_mark.h — finds where each Walksnail Moonlight VTX burst begins, in a stream of 5.6 MS/s samples
 * (our DSP image's resampled slots, in time order). Used on the goggles (fpvos_cmd_mlreply.c) and, the same code, on the PC to
 * calibrate the reply's delay against a recording that has the VRX in it.
 *
 * A VTX burst is about 5.5 ms of signal every 7.163 ms; the VRX's reply (0.94 ms, 0.35 ms before the next VTX burst) sits in
 * the gap. So a burst begins where at least 100 us of quiet are followed by 3 ms of signal with at most 30 us below the
 * threshold, whose first millisecond is at least half the stream's usual level. The mark is where the power, smoothed over 8
 * samples, first reaches half of the burst's level, between two samples.
 *
 * It runs in the USB stream's own thread, once a millisecond, so it works incrementally: rings, no moves, and the level
 * statistics only every 10 ms.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_MARK_H
#define ML_MARK_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define ML_RATE        5600000.0
#define ML_BLK         56                  /* 10 us */
#define ML_NB          1600                /* 16 ms of blocks kept */
#define ML_BUF         (ML_NB * ML_BLK)    /* samples kept */
#define ML_QUIET_BLKS  10                  /* 100 us of quiet before */
#define ML_ON_BLKS     300                 /* 3 ms of signal after */
#define ML_STAT_BLKS   1000                /* new level statistics every 10 ms */
#define ML_GAP         (6 * 5600)          /* no second burst within 6 ms */

typedef struct {
    float   p[ML_BUF];                     /* |x|^2, sample r at p[r % ML_BUF] */
    float   b[ML_NB];                      /* block means, block j at b[j % ML_NB] */
    float   sorted[ML_NB];
    int64_t n;                             /* samples since the reset (r = 0 ..) */
    int64_t nb;                            /* whole blocks since the reset */
    int64_t scan;                          /* next block to look at as a burst start */
    int64_t stat_at;                       /* nb at the last statistics */
    float   lo, hi;
    int64_t first;                         /* stream index of r = 0 */
    double  last;                          /* last mark (stream index), or -1e18 */
} ml_mark;

static inline void ml_mark_reset(ml_mark *m, int64_t first) {
    m->n = m->nb = m->stat_at = 0;
    m->scan = ML_QUIET_BLKS + 1;
    m->lo = m->hi = 0.0f;
    m->first = first;
    m->last = -1e18;
}

/* The receiver's DC offset, which jumps by some 11 dB while the goggles transmit (the gaps between bursts are no longer quiet):
 * taken out of every piece of ML_DC_SEG samples (125 us) of a slot before anything else looks at them. A burst's OFDM samples
 * average to nearly nothing over 700 samples, so its edge does not move. In place; count a multiple of ML_DC_SEG. */
#define ML_DC_SEG      700
static inline void ml_dc_remove(int16_t *iq, int count) {
    for (int s = 0; s + ML_DC_SEG <= count; s += ML_DC_SEG) {
        int32_t si = 0, sq = 0;
        for (int i = s; i < s + ML_DC_SEG; i++) { si += iq[2 * i]; sq += iq[2 * i + 1]; }
        const int32_t di = si / ML_DC_SEG, dq = sq / ML_DC_SEG;
        for (int i = s; i < s + ML_DC_SEG; i++) {
            int32_t a = iq[2 * i] - di, b = iq[2 * i + 1] - dq;
            iq[2 * i] = (int16_t)(a > 32767 ? 32767 : a < -32767 ? -32767 : a);
            iq[2 * i + 1] = (int16_t)(b > 32767 ? 32767 : b < -32767 ? -32767 : b);
        }
    }
}

/* Adds samples (I, Q interleaved int16); the stream index of the first one must follow on from the last call. */
static inline void ml_mark_add(ml_mark *m, const int16_t *iq, int count) {
    for (int i = 0; i < count; i++) {
        const float re = iq[2 * i], im = iq[2 * i + 1];
        m->p[(m->n + i) % ML_BUF] = re * re + im * im;
    }
    m->n += count;
    while ((m->nb + 1) * ML_BLK <= m->n) {
        const float *q = &m->p[(m->nb * ML_BLK) % ML_BUF];   /* ML_BUF is whole blocks: a block never wraps */
        float a = 0.0f;
        for (int i = 0; i < ML_BLK; i++) a += q[i];
        m->b[m->nb % ML_NB] = a / ML_BLK;
        m->nb++;
    }
}

static int ml_cmp_f(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* The next mark not yet given, as a stream index (fractional); 0 if there is none yet. */
static inline int ml_mark_next(ml_mark *m, double *mark) {
    if (m->nb < ML_QUIET_BLKS + ML_ON_BLKS + 4) return 0;
    if (m->hi <= 0.0f || m->nb - m->stat_at >= ML_STAT_BLKS) {
        const int64_t have = m->nb < ML_NB ? m->nb : ML_NB;
        for (int64_t j = 0; j < have; j++) m->sorted[j] = m->b[(m->nb - have + j) % ML_NB];
        qsort(m->sorted, (size_t)have, sizeof *m->sorted, ml_cmp_f);
        m->lo = m->sorted[have / 20];
        m->hi = m->sorted[have * 3 / 4];
        m->stat_at = m->nb;
    }
    const float lo = m->lo, hi = m->hi;
    if (!(hi > 16.0f * lo)) {                                /* no clear burst: look again later */
        if (m->scan < m->nb - ML_ON_BLKS) m->scan = m->nb - ML_ON_BLKS;
        return 0;
    }
    const float thr = lo * 4.0f > hi / 8.0f ? lo * 4.0f : hi / 8.0f;
    const int64_t oldest = m->nb - ML_NB + 3;                /* blocks still in the ring, with room for the fine search */
    if (m->scan < oldest + ML_QUIET_BLKS + 1) m->scan = oldest + ML_QUIET_BLKS + 1;
#define ML_B(j) (m->b[(j) % ML_NB])
    for (; m->scan + ML_ON_BLKS < m->nb; m->scan++) {
        const int64_t k = m->scan;
        if (ML_B(k) < thr || ML_B(k - 1) >= thr) continue;
        int quiet = 1, off = 0;
        for (int64_t j = k - 1 - ML_QUIET_BLKS; j < k - 1 && quiet; j++) quiet = ML_B(j) < thr;
        if (!quiet) continue;
        for (int64_t j = k; j < k + ML_ON_BLKS && off <= 3; j++) off += ML_B(j) < thr;
        if (off > 3) continue;
        double level = 0;
        for (int64_t j = k + 5; j < k + 105; j++) level += ML_B(j);
        level /= 100.0;
        if (level < 0.5 * hi) continue;
        const int64_t from = (k - 2) * ML_BLK, to = (k + 2) * ML_BLK;
        double prev = -1, at = -1;
        for (int64_t i = from; i < to; i++) {
            double a = 0;
            for (int j = 0; j < 8; j++) a += m->p[(i + j) % ML_BUF];
            a /= 8.0;
            if (prev >= 0 && prev < level / 2 && a >= level / 2) {
                at = (double)(i - 1) + (level / 2 - prev) / (a - prev) + 3.5;   /* the middle of the 8 */
                break;
            }
            prev = a;
        }
        if (at < 0) continue;
        const double idx = (double)m->first + at;
        if (idx < m->last + ML_GAP) continue;
        m->last = idx;
        *mark = idx;
        m->scan++;
        return 1;
    }
#undef ML_B
    return 0;
}

/* Tracking, once the rhythm is known: the burst start near stream index `expect` (within +-win samples), by the same rule
 * (the power smoothed over 8 samples reaches half the level of 50..1050 us after), without asking for quiet before it.
 * So our own reply, which ends 125 us before the next VTX burst, cannot hide it. 1 with *mark, or 0: not (all) there, or no
 * burst (level under 8 times the power 60..20 us before: of its quietest 5 us, for the end of our receiver's mute, a spike of 2 us
 * some 7 dB over the burst, lies 16 to 23 us before the place and fell into the mean: live 2026-12-28, a VTX that was there was heard
 * in 10 of 140 cycles, 50 s without a link). Needs the samples up to expect + 1.1 ms. */
static inline int ml_mark_at(const ml_mark *m, double expect, int win, double *mark) {
    const int64_t r0 = (int64_t)(expect - (double)m->first + 0.5);
    const int64_t oldest = m->n - ML_BUF;
    if (r0 - win - 400 < 0 || r0 - win - 400 < oldest || r0 + 6160 > m->n) return 0;
    double level = 0, noise = 0;
    for (int64_t i = r0 + 280; i < r0 + 5880; i++) level += m->p[i % ML_BUF];
    for (int k = 0; k < 8; k++) {
        double a = 0;
        for (int64_t i = r0 - 336 + 28 * k; i < r0 - 308 + 28 * k; i++) a += m->p[i % ML_BUF];
        if (k == 0 || a < noise) noise = a;
    }
    level /= 5600.0;
    noise /= 28.0;
    if (!(level > 8.0 * noise)) return 0;
    double prev = -1;
    for (int64_t i = r0 - win; i < r0 + win; i++) {
        double a = 0;
        for (int j = 0; j < 8; j++) a += m->p[(i + j) % ML_BUF];
        a /= 8.0;
        if (prev >= 0 && prev < level / 2 && a >= level / 2) {
            *mark = (double)m->first + (double)(i - 1) + (level / 2 - prev) / (a - prev) + 3.5;
            return 1;
        }
        prev = a;
    }
    return 0;
}

#endif /* ML_MARK_H */
