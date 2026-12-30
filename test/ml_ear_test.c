/* ml_ear.h with a VTX that hears nothing any more but at one place or carrier.     SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
#include "ml_ear.h"
static int bad, n;
#define IS(x, ...) do { n++; if (!(x)) { if (bad++ < 12) { printf("WRONG: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
#define CYCLE 6969u
/* the VTX: hears a call within w samples and f Hz of where it listens; then it listens there, within 60 samples and 3 kHz */
typedef struct { double at, hz, w, f; uint64_t heard, word; int due; } vtx;
static int hears(vtx *v, double at, double hz, uint64_t now) {
    if (at - v->at > v->w || v->at - at > v->w || hz - v->hz > v->f || v->hz - hz > v->f) return 0;
    v->at = at; v->hz = hz; v->w = 60; v->f = 3000; v->heard = now;
    return 1;
}
/* 1 s in the way, then it listens at (at, hz). -> 1 kept; when: s after the end until its first word; how: calls until found */
static int run(double at, double hz, double w, double f, int lag, int lose, double secs, double *when, int *found, int *ordered) {
    ml_ear e; mle_new(&e); vtx v = { 0, 0, 60, 3000, 0, 0, -1 };
    uint64_t now = 1000000, right = 0, gone_us = 0; int lead = 0, gone = 0, was = 1; mle_try t = { 0, 0 };
    *when = -1; *found = -1; *ordered = 0;
    const uint64_t from = now + 5000000 + (uint64_t)(rand() % 200000), to = from + (uint64_t)(secs * 1e6);
    for (; now < to + 5000000; now += CYCLE) {
        const int in = now >= from && now < to;
        if (now >= to && was) { v.at = at; v.hz = hz; v.w = w; v.f = f; was = 0; }
        t = mle_call(&e, now - right < 100000);
        lead = e.on > 0;
        if (e.on && now < to && *found < 0) *found = -9;
        if (e.on == 4) { if (*found < 0) *found = (int)((now - to) / CYCLE); e.on = 0; v.at -= t.at; lead = 0; t.at = 0; }      /* the schedule goes there */
        if (!in && hears(&v, t.at, t.hz, now) && v.due < 0 && now - v.word > 107000) v.due = 3 + rand() % (lag - 2);
        if (now - v.heard > 2000000) { gone_us = now; break; }
        const int word = v.due > 0 && --v.due == 0;
        if (word) v.due = -1, v.word = now;
        if (in) { gone++; continue; }
        for (int k = 0; k < 4; k++) if (rand() % 100 >= lose) { mle_right(&e, right && now - right > 250000, now); right = now; gone = 0; }
        if (word) { if (now >= to && *when < 0) *when = (now - to) / 1e6; mle_word(&e, now); }                                          /* (in front of a bank's video) */
        if (getenv("SHOW") && now >= to) printf("%.3f on %d call %+d %+d; listens %+.0f %+.0f +-%.0f; word %d, rights %d, cand %d half %d sure %d\n", (now - to) / 1e6, e.on, t.at, t.hz, v.at, v.hz, v.w, word, e.rights, e.cand_n, e.half, e.sure);
        if (!e.on && mle_deaf(&e)) mle_start(&e);
        if (now >= to && now < v.heard + 2000000 && *when < 0 && !mle_unsure(&e, now)) (*ordered)++;
    }
    (void)lead;
    if (gone_us) { gone = 4; IS(mle_dropped(&e, right, gone, right + 4 * CYCLE + 3000), "the drop is not seen: told %.3f s before the last bank, %d banks", (right - e.told_us) / 1e6, e.rights); }
    return !gone_us;
}
int main(void) {
    srand(3);
    if (getenv("SHOW")) { double w; int f, o; for (int i = 0; ; i++) { srand((unsigned)i); const double at = rand() % 281 - 140; char *was = getenv("SHOW"); unsetenv("SHOW"); srand((unsigned)i); (void)rand(); const int k = run(at, 0, 20, 1500, 6, 1, 1.0, &w, &f, &o); setenv("SHOW", was, 1); if (!k) { srand((unsigned)i); (void)rand(); printf("number %d, at %.0f\n", i, at); run(at, 0, 20, 1500, 6, 1, 1.0, &w, &f, &o); return 0; } if (i > 5000) return 0; } }
    ml_ear e; mle_new(&e); double when; int found, ordered;
    { int t0 = 0, f0 = 0, z = 0; for (uint32_t i = 0; i < MLE_ROUND; i++) { const mle_try t = mle_nth(i); t0 += t.at && !t.hz; f0 += t.hz && !t.at; z += !t.at && !t.hz; IS(t.at <= MLE_REACH && t.at >= -MLE_REACH && t.at % 4 == 0, "try %u at %d", i, t.at);
          for (uint32_t k = 0; k < i; k++) IS(!(t.at || t.hz) || !mle_same(t, mle_nth(k)), "try %u is %u again", i, k); }
      IS(t0 == 24 && f0 == 18, "%d places, %d carriers, %d ours", t0, f0, z); printf("a round: %d places, %d carriers, %d ours, %d of both\n", t0, f0, z, (int)MLE_ROUND - t0 - f0 - z); }
    /* it hears all along: nothing is tried, but in pauses; no false alarm with banks lost */
    for (int lose = 0; lose <= 60; lose += 20) {
        mle_new(&e); uint64_t now = 1; int alarms = 0; double next = 0;
        for (int i = 0; i < 400000; i++, now += CYCLE) {
            for (int k = 0; k < 4; k++) if (rand() % 100 >= lose) { mle_right(&e, 0, now); if (now / 1e6 >= next) { mle_word(&e, now); next = now / 1e6 + .06 + rand() % 60 / 1e3; } }
            if (mle_deaf(&e)) { alarms++; mle_word(&e, now); }
        }
        IS(!alarms, "%d of 100 banks lost: %d false alarms in 46 minutes", lose, alarms);
    }
    /* one that never sends a word is not called deaf */
    mle_new(&e); for (int i = 0; i < 100000; i++) mle_right(&e, 0, 1000u * (unsigned)i);
    IS(!mle_deaf(&e) && !mle_unsure(&e, 200000000u), "a VTX without reports is taken for deaf");
    /* deaf after 1 s, 1.3 s: where it listens, how wide */
    static const double W[4] = { 8, 12, 20, 40 };
    for (int s = 0; s < 2; s++) for (int kind = 0; kind < 2; kind++) for (int w = 0; w < 4; w++) {
        int kept = 0, all = 0, orders = 0, most = 0; double sum = 0, worst = 0;
        for (int i = 0; i < 1000; i++) {
            const double at = kind ? 0 : rand() % 281 - 140, hz = kind ? rand() % 24001 - 12000 : 0;
            const int k = run(at, hz, kind ? 12 : W[w], kind ? 60 * W[w] : 1500, 6, 1, s ? 1.3 : 1.0, &when, &found, &ordered);
            all++; kept += k; orders += ordered; if (k && when >= 0) { sum += when; if (when > worst) worst = when; } if (found > most) most = found;
        }
        printf("%.1f s in the way, listens at another %s, +-%.0f %s: kept %d of %d; its word after %.2f s, at most %.2f; found after %d calls at most\n", s ? 1.3 : 1.0, kind ? "carrier" : "place", kind ? 60 * W[w] : W[w], kind ? "Hz" : "samples", kept, all, sum / (kept ? kept : 1), worst, most);
        if (w > 0 && !s && !kind) IS(kept == all, "not kept: %d of %d", all - kept, all);
        if (w > 1 && !s && kind) IS(kept == all, "not kept: %d of %d", all - kept, all);
        IS(!orders, "%d cycles in which something could be ordered of a deaf one", orders);
    }
    /* it hears nothing whatever we try */
    { int k = 0; for (int i = 0; i < 200; i++) k += run(5000, 0, 10, 100, 6, 1, 1.0, &when, &found, &ordered); IS(!k, "kept %d times by magic", k); }
    /* it hears us at once */
    { int k = 0; double worst = 0; for (int i = 0; i < 200; i++) { k += run(0, 0, 60, 3000, 14, 1, 1.0, &when, &found, &ordered); if (when > worst) worst = when; IS(found < 0 && found != -9, "searched though it hears us (%d), its word after %.3f s", found, when); } IS(k == 200, "lost %d times", 200 - k); printf("it hears us at once: its word after %.2f s at most, nothing tried\n", worst); }
    printf("%d of %d right\n", n - bad, n);
    return bad != 0;
}
