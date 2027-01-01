/* On which carrier does a deaf VTX hear us?  Live 2026-12-30 (five deaf spells, 569 calls of all kinds): it hears calls in one window of its own, some +-2 kHz wide, two of three of them, and
 * nothing outside. The window lies still while single calls are heard (four times about 3 kHz below our carrier, once 8), a shift in time of up to 44 samples does nothing. New blocks come three cycles after the call
 * that was heard; without one only the old blocks come again. So every cycle tells something: kept here is how likely the window lies at each place, and the next call goes where it is most likely heard, with the
 * calls that are still on their way reckoned in.  No hardware in here: test/ml_hear_test.c     SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_HEAR_H
#define ML_HEAR_H
#include <stdint.h>
#include <string.h>
#define MHE_STEP   500                          /* Hz */
#define MHE_LOW    (-12000)
#define MHE_N      41                           /* places: -12 to +8 kHz */
#define MHE_LAGS   4                            /* the answer belongs to the call made 2, 3, 4 or 5 cycles before (3 as a rule; the count can be one off) */
#define MHE_FIRST  2
#define MHE_SURE   .85f                         /* so likely within its reach: all calls go there */
#define MHE_LIKE   .22f                         /* so likely: this call several times in a row. (By turns with another one it cannot be told which was heard, as the count may be one off; and the VTX locks on to a steady call) */
#define MHE_HOLD   5
typedef struct {
    float    p[MHE_N];                          /* the window's middle */
    int16_t  hist[8]; uint32_t made;            /* the last calls */
    int      on, best, sure, heard, hold, at;
} ml_hear;
static const float MHE_LAG[MHE_LAGS] = { .10f, .55f, .30f, .05f };
static inline int mhe_hz(int i) { return MHE_LOW + MHE_STEP * i; }
/* a call so far from the window's middle: the chance that it is heard */
static inline float mhe_in(int d) { if (d < 0) d = -d; return d <= 1500 ? .65f : d <= 2000 ? .45f : d <= 2500 ? .20f : .03f; }
static inline void mhe_norm(ml_hear *h) { float s = 0; for (int i = 0; i < MHE_N; i++) s += h->p[i]; for (int i = 0; i < MHE_N; i++) h->p[i] /= s; }
/* what is known before: the places found live so far; last: where it was the last time in this link (0: not known) */
static inline float mhe_before(int hz, int last) {
    const float a = hz >= -5000 && hz <= -1000 ? .08f : hz > -1000 && hz <= 1000 ? .025f : hz >= -10000 && hz < -5000 ? .025f : .008f; const int d = hz - last;
    return a + (last && d <= 1500 && d >= -1500 ? .05f : 0);
}
static inline void mhe_start(ml_hear *h, int last, int ours) {
    memset(h, 0, sizeof *h); h->on = 1;
    for (int i = 0; i < 8; i++) h->hist[i] = (int16_t)ours;
    h->made = 8;
    for (int i = 0; i < MHE_N; i++) { const int d = mhe_hz(i) - ours; h->p[i] = mhe_before(mhe_hz(i), last) * (d <= 1500 && d >= -1500 ? .15f : 1.f); }      /* (our usual calls it has just not heard) */
    mhe_norm(h);
}
/* the next call's carrier */
static inline int mhe_call(ml_hear *h) {
    float most = -1; int at = 0;
    if (!h->sure && h->hold > 0) { h->hold--; h->hist[h->made++ & 7u] = (int16_t)h->at; return h->at; }
    /* the likeliest place, if it stands out: several times */
    if (!h->sure && h->heard) {
        int b = 0; for (int i = 0; i < MHE_N; i++) { float c = 0; for (int k = -3; k <= 3; k++) if (i + k >= 0 && i + k < MHE_N) c += h->p[i + k]; if (c > most + 1e-6f) { most = c; b = i; } }
        if (most > MHE_LIKE) { h->hold = MHE_HOLD - 1; h->at = mhe_hz(b); h->hist[h->made++ & 7u] = (int16_t)h->at; return h->at; }
        most = -1;
    }
    for (int k = 0; k < MHE_N; k++) {
        const int hz = mhe_hz(k); float s = 0;
        for (int i = 0; i < MHE_N; i++) {
            if (h->p[i] < 1e-5f) continue;
            float left = 1; if (!h->sure) for (uint32_t j = 1; j <= 3; j++) left *= 1 - mhe_in(h->hist[(h->made - j) & 7u] - mhe_hz(i));       /* (it may have heard one of those on their way) */
            s += h->p[i] * mhe_in(hz - mhe_hz(i)) * left;
        }
        if (s > most + 1e-6f) { most = s; at = hz; }
    }
    if (h->sure) at = h->best;
    h->hist[h->made++ & 7u] = (int16_t)at;
    return at;
}
/* A cycle was read: news: a new block in it. -> 1: now it is known where it hears us (h->best) */
static inline int mhe_cycle(ml_hear *h, int news) {
    float s = 0, m = 0; int was = h->sure;
    for (int i = 0; i < MHE_N; i++) {
        float y = 0; for (uint32_t l = 0; l < MHE_LAGS; l++) y += MHE_LAG[l] * mhe_in(h->hist[(h->made - 1 - MHE_FIRST - l) & 7u] - mhe_hz(i));
        if (y > .97f) y = .97f; h->p[i] *= news ? y : 1 - y;
    }
    mhe_norm(h);
    for (int i = 0; i < MHE_N; i++) h->p[i] = .985f * h->p[i] + .015f / MHE_N;                       /* (nothing is quite sure: the window may move) */
    h->heard += news;
    for (int i = 0; i < MHE_N; i++) { float c = 0; for (int k = -3; k <= 3; k++) if (i + k >= 0 && i + k < MHE_N) c += h->p[i + k]; if (c > s) s = c; }
    float w = 0; for (int i = 0; i < MHE_N; i++) { float c = 0; for (int k = -3; k <= 3; k++) if (i + k >= 0 && i + k < MHE_N) c += h->p[i + k]; if (c > .9f * s) { m += h->p[i] * (float)mhe_hz(i); w += h->p[i]; } }
    h->sure = h->heard > 0 && s > MHE_SURE;
    if (h->sure && w > 0) { const int b = (int)(m / w); if (!was || b - h->best > 700 || h->best - b > 700) h->best = b; }
    return h->sure && !was;
}
#endif
