/* ml_ear.h with a VTX that behaves as the live ones do: it answers a call that it hears within two cycles, sends its last report every third cycle until it hears another, and drops the
 * link 2.00 s after the last one.     SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "ml_ear.h"
static int bad, n;
#define IS(x, ...) do { n++; if (!(x)) { if (bad++ < 12) { printf("WRONG: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
#define CYCLE 6969u
static double u(void) { return (rand() + .5) / (RAND_MAX + 1.); }
typedef struct { int kept, seen, asked; double first; } res;
/* so long in the way, then it listens at (at, hz), so wide; lose: of 100 banks */
static res run(double at, double hz, double w, double f, double secs, int lose) {
    ml_ear e; memset(&e, 0, sizeof e); res r = { 1, 1, 0, -1 }; uint64_t now = 1000000, right = 0, heard = now, rep_at = 0, rec_at = 0; uint32_t rep = 1, rec = 0;
    int errs = 0, missed = 0, since = 0, was = 0, gone = 0, ans = 0; double sched = 0, wat = 0, whz = 0, ww = 60, wf = 3000; mle_try pipe[2] = { { 0, 0 }, { 0, 0 } };
    const uint64_t from = now + 5000000 + (uint64_t)(u() * 2e5), to = from + (uint64_t)(secs * 1e6);
    for (; now < to + 8000000; now += CYCLE) {
        const int in = now >= from && now < to, dead = now - heard > 2000000u;
        if (now >= to && !was) { was = 1; wat = at; whz = hz; ww = w; wf = f; }
        mle_try t = mle_call(&e, now - right < 30000u, now); if (e.on == 4) { sched += e.found.at; mle_there(&e, now); t.at = 0; t.hz = (int16_t)e.hz; }
        const mle_try c = pipe[0]; pipe[0] = pipe[1]; pipe[1] = t; pipe[1].at = (int16_t)(t.at + sched);
        const int h = !in && !dead && fabs(c.at - wat) <= ww && fabs(c.hz - whz) <= wf;
        if (h) { heard = now; wat = c.at; whz = c.hz; ww = 60; wf = 3000; missed -= missed > 0; if (now - rec_at > 100000) { rec_at = now; ans = 2; } if (now - rep_at > 150000) { rep_at = now; rep++; errs = missed; since = 0; } } else if (missed < 255) missed++;
        if (dead) { r.kept = 0; if (++gone == 6) { r.seen = mle_dropped(&e, right, gone, now); break; } continue; }
        if (in) continue;
        int got = 0; for (int k = 0; k < 4; k++) if (u() * 100 >= lose) { mle_right(&e, right && now - right > 250000u, now); right = now; got = 1; }
        const int says = ans && !--ans, reports = since % 3 == 0 && (since == 0 || now - heard > 20000); since++;
        if (got && says) { (void)mle_word(&e, now, 0, ++rec, 0); if (was && r.first < 0) r.first = (now - to) / 1e6; }
        if (got && reports) (void)mle_word(&e, now, 1, rep, errs);
        if (!e.on && mle_deaf(&e)) mle_start(&e, now);
        if (was && now - heard > 300000 && !mle_unsure(&e, now)) r.asked++;
    }
    return r;
}
static void feed(ml_ear *e, uint64_t *now, int cycles, int words) {
    static uint32_t is = 1000; for (int i = 0; i < cycles; i++, *now += CYCLE) { for (int k = 0; k < 4; k++) mle_right(e, 0, *now); if (words && i % 15 == 0) (void)mle_word(e, *now, 0, ++is, 0); }
}
int main(void) {
    srand(3); ml_ear e; memset(&e, 0, sizeof e); uint64_t now = 1000000;
    for (uint32_t i = 0; i < MLE_TONES + MLE_ROUND; i++) { const mle_try t = mle_nth(i); IS(t.at <= MLE_REACH && t.at >= -MLE_REACH && t.at % 4 == 0 && t.hz <= 22000 && t.hz >= -22000, "try %u at %d, %d", i, t.at, t.hz); if (i < MLE_TONES || (i - MLE_TONES) % MLE_MIX == MLE_MIX - 1) IS(!t.at && t.hz % MLE_TONE == 0, "try %u is not a whole tone off", i); }
    { int own = 0; for (uint32_t i = 0; i < 64; i++) own += !mle_nth(i).at && !mle_nth(i).hz; IS(own >= 6, "only %d of 64 tries are our own call", own); }
    /* it hears all along: no false alarm, with banks lost too */
    for (int lose = 0; lose <= 60; lose += 20) {
        memset(&e, 0, sizeof e); int alarms = 0; double next = 0; uint32_t is = 0; now = 1;
        for (int i = 0; i < 400000; i++, now += CYCLE) for (int k = 0; k < 4; k++) if (rand() % 100 >= lose) {
            mle_right(&e, 0, now); if (now / 1e6 >= next) { const int rep = rand() % 5 < 2; (void)mle_word(&e, now, rep, ++is / 2, 0); next = now / 1e6 + .06 + rand() % 60 / 1e3; }      /* (each second one says the same again) */
            if (mle_deaf(&e)) { alarms++; e.rights = e.same = 0; }
        }
        IS(!alarms, "%d of 100 banks lost: %d false alarms in 46 minutes", lose, alarms);
    }
    memset(&e, 0, sizeof e); for (int i = 0; i < 100000; i++) mle_right(&e, 0, 1000u * (unsigned)i);
    IS(!mle_deaf(&e) && !mle_unsure(&e, 200000000u), "a VTX without reports is taken for deaf");
    /* the same report again and again is no word, and tells within 0.1 s that it is deaf; the search does not end with it */
    memset(&e, 0, sizeof e); now = 1000000; feed(&e, &now, 400, 1); (void)mle_word(&e, now, 1, 77, 0); { const uint64_t told = e.told_us; now += 1000000; mle_right(&e, 1, now); int c = 0;
        while (!mle_deaf(&e) && c < 40) { mle_right(&e, 0, now); if (c % 3 == 0) IS(!mle_word(&e, now, 1, 77, 0), "the same report is a word"); now += CYCLE; c++; } IS(c <= 18, "deaf is seen after %d cycles", c); IS(e.told_us == told, "the last word has moved");
        mle_start(&e, now); for (int i = 0; i < 20; i++) { (void)mle_call(&e, 1, now); (void)mle_word(&e, now, 1, 77, 0); now += CYCLE; } IS(e.on == 1 && e.sent == 20, "an old report ends the search"); }
    /* after an obstacle a new report without missed calls is from before it */
    memset(&e, 0, sizeof e); now = 1000000; feed(&e, &now, 400, 1); now += 1000000; mle_right(&e, 1, now); IS(!mle_word(&e, now, 1, 78, 0) && e.gap, "a report from before the obstacle counts"); IS(!mle_word(&e, now, 1, 79, 200) && e.gap, "one word is enough after an obstacle: it can be from before"); IS(mle_word(&e, now, 0, 4, 0) && !e.gap, "the second one does not count");
    /* the same link record again within two cycles: once */
    IS(mle_word(&e, now + 1000, 0, 5, 0) && !mle_word(&e, now + 8000, 0, 5, 0) && !mle_word(&e, now + 200000, 0, 5, 0) && mle_word(&e, now + 210000, 0, 6, 0), "a link record that comes twice");
    /* a deaf one that says its last link record again and again (live 2026-12-30: 37 and 73 times) */
    memset(&e, 0, sizeof e); now = 1000000; feed(&e, &now, 400, 1); { const uint64_t told = e.told_us; now += 1000000; mle_right(&e, 1, now); int c = 0; while (!mle_deaf(&e) && c < 40) { mle_right(&e, 0, now); (void)mle_word(&e, now, 0, 4242, 0); now += CYCLE; c++; } IS(c <= 18 && e.told_us == told, "deaf with a link record is seen after %d cycles", c); }
    /* nothing seen: no try is used up; a second obstacle: from the beginning */
    mle_start(&e, now); (void)mle_call(&e, 1, now); { const uint32_t at = e.n; for (int i = 0; i < 50; i++) (void)mle_call(&e, 0, now); IS(e.n == at && e.sent == at, "tries used up in the dark"); }
    e.on = 2; e.cand_n = 3; mle_right(&e, 1, now); IS(e.on == 1 && !e.cand_n && !e.sent, "a second obstacle goes on with the old candidates");
    /* found one tone lower: the calls stay there, then go back by a step a word, and never further than the band */
    memset(&e, 0, sizeof e); now = 1000000; feed(&e, &now, 400, 1); e.on = 4; e.found = (mle_try){ 0, -MLE_TONE }; mle_there(&e, now); IS(mle_call(&e, 1, now).hz == -MLE_TONE, "not on the carrier found");
    { int most = 0, last = e.hz; for (int i = 0; i < 1500; i++) { feed(&e, &now, 1, i % 15 == 0); const int h = mle_call(&e, 1, now).hz; if (abs(h - last) > most) most = abs(h - last); last = h; } IS(!last && most <= MLE_BACK_HZ, "back to %d Hz, by up to %d", last, most); }
    e.hz = -2 * MLE_TONE; e.on = 1; e.n = 0; for (int i = 0; i < 400; i++) { const int h = mle_call(&e, 1, now).hz; IS(h <= MLE_FAR && h >= -MLE_FAR, "a call at %d Hz", h); }
    /* deaf: where it listens, how wide */
    static const double AT[7] = { 0, 40, -60, 0, 0, 48, -40 }, HZ[7] = { 0, 0, 0, -10938, 10938, 4500, -6000 };
    for (int k = 0; k < 7; k++) for (int s = 0; s < 2; s++) {
        int kept = 0, asked = 0; double sum = 0; for (int i = 0; i < 300; i++) { const res r = run(AT[k] + u() * 20 - 10, HZ[k] + u() * 600 - 300, 40, 1800, s ? 1.3 : 1, i % 2 ? 1 : 25); kept += r.kept; asked += r.asked > 0; sum += r.first < 0 ? 0 : r.first; IS(r.kept || r.seen, "a drop is not seen"); }
        printf("%.1f s in the way, listens at %+.0f samples, %+.0f Hz: kept %d of 300, its word after %.2f s\n", s ? 1.3 : 1., AT[k], HZ[k], kept, sum / 300);
        IS(kept >= (k > 4 ? s ? 150 : 240 : k > 2 || !k ? 300 : s ? 250 : 280), "%d of 300 kept", kept); IS(asked <= 40, "asked of a deaf one: %d", asked);
    }
    { int k = 0, s = 0; for (int i = 0; i < 300; i++) { const res r = run(5000, 0, 10, 100, 1, i % 2 ? 1 : 25); k += r.kept; s += r.seen; } IS(!k, "kept %d times by magic", k); IS(s >= 297, "%d of 300 drops seen at once", s); }
    /* old blocks again and again: deaf after something was in the way, whatever the number it stops at; new ones, sent twice or with holes: not */
    for (int start = 0; start < 256; start += 5) for (int kind = 0; kind < 4; kind++) {
        ml_ear e; memset(&e, 0, sizeof e); e.known = 1; uint64_t now = 5000000; int at = -1, seq = start;
        mle_right(&e, 1, now);
        for (int i = 0; i < 60; i++) {
            if (i) mle_right(&e, 0, now);
            const int q = kind == 0 ? start + i % 4 : kind == 1 ? seq++ : kind == 2 ? start + i / 2 : (seq += i % 7 ? 1 : 9);
            (void)mle_number(&e, q & 255); if (at < 0 && mle_deaf(&e)) at = i; now += 1742;
        }
        IS(kind ? at < 0 : at >= MLE_STILL && at <= MLE_STILL + 4, "blocks of kind %d from %d: deaf after %d banks", kind, start, at);
    }
    { ml_ear e; memset(&e, 0, sizeof e); e.known = 1; for (int i = 0; i < 60; i++) { mle_right(&e, 0, 1000000 + 1742u * (unsigned)i); (void)mle_number(&e, i & 3); } IS(!mle_deaf(&e), "nothing was in the way: old blocks alone are no reason"); }
    printf("%d of %d right\n", n - bad, n);
    return bad != 0;
}
