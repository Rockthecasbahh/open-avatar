/* Does the VTX hear us? While it does it sends a report or a link record about every 0.1 s in front of its video (live 2026-12-30: 818 pauses, the longest 0.22 s). After something was in the way for 1 s it
 * heard nothing more of us in 3 to 8 of 13 cases, though its video goes on for 2.00 s after the last call that it heard; then it drops the link and is gone for about a second.
 * While it is deaf it sends the last thing it had to say again and again, a report or a link record (up to 93 times, live), made before the obstacle or right after the last call
 * it heard. So only what is new counts as a word; the same again is the sign that it is deaf. When it hears a call the answer is there within 10 ms.
 * It hears calls that come up to 130 samples beside their place (live), so time is not the reason. Our call's tones lie 10.94 kHz apart, and a carrier control that wakes up one tone beside sees nothing wrong,
 * though it can read nothing (inferred: both links that a search brought back live were found 9 kHz lower). So while it is deaf the calls go one tone lower, one higher and as usual in turns; a call that is a
 * whole tone off does not pull at its control. After eight of them all sorts of others too, each fourth one still a whole tone.
 * No hardware in here: test/ml_ear_test.c     SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_EAR_H
#define ML_EAR_H
#include <stdint.h>
#include <string.h>
#define MLE_DEAF      200                       /* banks read right without a word from it: deaf. (Banks, not time: with half of them lost half of its words are lost too. 574 a second) */
#define MLE_DEAF_GAP  100                       /* after something was in the way: its word came within 0.17 s, or not at all */
#define MLE_DEAF_NEW  400                       /* no word yet in this link */
#define MLE_AGAIN     8                         /* the same again so often with nothing new between: deaf. (While it hears us up to four times) */
#define MLE_AGAIN_GAP 5
#define MLE_COMES_US  100000u                   /* after something was in the way it often hears us by itself again: 14 of 27 times within 0.17 s, live; so long nothing is tried */
#ifndef MLE_STILL
#define MLE_STILL     20                        /* after something was in the way: so many banks read in a row with only old blocks in them (5 cycles, 35 ms): deaf. A VTX that does not hear us sends its last blocks again and
                                                 * again and no new picture; one that hears us goes on at once (live: 0.03 s at the most, deaf: 0.7 to 2.7 s, nothing in between) */
#endif
#define MLE_TONE      10938                     /* Hz: 5.6 MHz / 512 */
#define MLE_FAR       30000
#ifndef MLE_TONES
#define MLE_TONES     8u                        /* so many tries of whole tones first */
#endif
#ifndef MLE_MIX
#define MLE_MIX       4u                        /* and then every so many-th one */
#endif
#define MLE_WAIT_US   400000u                   /* after something was in the way, so long nothing is asked of it. (With few banks right it may hear us well, and another channel may be the way out) */
#define MLE_KNOWN     20                        /* so many words: it is one that sends them */
#define MLE_SOONEST   2                         /* a word is the answer to one of the calls from the 2nd to the 8th last: later ones are on their way */
#define MLE_LAG       8
#define MLE_SILENT    40                        /* calls without a word: these are not heard. (0.28 s: its longest pause was 0.22) */
#define MLE_DROPS_US  2000000u
#ifndef MLE_AT
#define MLE_AT        4                         /* samples of 44.8 MS/s a step in time (12 before: a VTX that hears a call goes there with all its timing, and then ran out of our reach) */
#endif
#define MLE_REACH     (12 * MLE_AT)             /* to either side */
#define MLE_BACK_HZ   200                       /* found beside our carrier: back to it by so much a call, once it has heard us there for a while */
#define MLE_STAY_US   1000000u
typedef struct { int16_t at, hz; } mle_try;     /* later than the place where it should be (samples, in fours); above our carrier */
typedef struct {
    int      known;                             /* one that sends words (stays from link to link) */
    uint64_t out_us, last_us;                   /* the last bank before something was in the way; the last one */
    uint64_t told_us, gap_us, found_us;         /* its last word; its picture was back after something in the way; the call it hears was found */
    int      hear;                              /* the search is ml_hear.h's: words are only words */
    int      num, old; uint8_t top;             /* its newest block's number is known; banks in a row with none newer */
    int      maybe;                             /* one word came since something was in the way: it can be from before. The second one counts */
    int      fresh;                             /* a word came since the last call was made */
    int      rest;                              /* our carrier goes back to this one (0) */
    uint32_t told, all;                         /* words in this link; in all, until known */
    uint32_t said; int any, same;               /* its last report, and how often it came again since */
    uint32_t rec;                               /* its last link record */
    int      rights, gap;                       /* banks read right since its last word; something was in the way since then */
    int      on;                                /* 0: nothing is tried, 1 trying, 2 which one was it, 4 found: the schedule is to go there (the caller does it, mle_there()) */
    uint32_t n, sent, asked;                    /* the next try; calls since the start; calls of this look */
    int      half, sure;                        /* the first `half` of cand are being tried; it was heard itself, not only left over */
    mle_try  hist[16], cand[MLE_LAG], found; int cand_n;
    int      hz, hold;                          /* our carrier beside ours, all calls; it went deaf when we went back: we stay */
    mle_try  last; int last_n;                  /* where it was found before: tried first */
    int      wrong; uint64_t vary_us;           /* found, and deaf again soon after: no single call is the right one. Until then all sorts of calls, whatever is heard */
} ml_ear;
static inline void mle_new(ml_ear *e) { const int known = e->known; const uint32_t all = e->all; memset(e, 0, sizeof *e); e->known = known; e->all = all; }     /* a new link */
#define MLE_ROUND 128u
static inline mle_try mle_nth(uint32_t n) {
    static const int8_t T[MLE_ROUND][2] = {                                   /* x 12 samples, x 500 Hz */
        { 0, 1 }, { 0, -9 }, { 8, -1 }, { -8, -1 }, { 0, 10 }, { 1, -3 }, { -4, 1 }, { 1, -14 }, { 5, 1 }, { 0, 21 }, { 1, 6 }, { -8, 9 }, { -8, -10 }, { 8, 9 }, { 8, -10 }, { 0, 0 },
        { 0, -22 }, { -11, 1 }, { 11, 1 }, { -1, 13 }, { -1, -6 }, { 3, -1 }, { -6, -1 }, { 5, 12 }, { -6, 13 }, { -3, -12 }, { 8, -21 }, { -8, -21 }, { 9, -7 }, { -10, -7 }, { 8, 21 }, { 0, 0 },
        { -2, 3 }, { -8, 22 }, { -10, 6 }, { 10, 12 }, { 5, -11 }, { 1, 24 }, { 0, -12 }, { -5, -6 }, { -10, -13 }, { -1, -18 }, { 10, 5 }, { 0, 17 }, { -3, 8 }, { 10, -12 }, { -2, -1 }, { 0, 0 },
        { 5, 6 }, { 0, 4 }, { -10, 13 }, { 4, -6 }, { 1, -24 }, { 10, -1 }, { -6, 5 }, { 6, -3 }, { -10, -1 }, { 3, 9 }, { -5, 19 }, { 0, 7 }, { 0, -4 }, { -8, -4 }, { -5, -22 }, { 0, 0 },
        { 7, 16 }, { 7, 1 }, { 2, 1 }, { -6, -11 }, { 3, -15 }, { 11, -5 }, { 2, -9 }, { 5, -23 }, { -4, 11 }, { -11, 9 }, { 10, 23 }, { -10, -24 }, { -8, 3 }, { 2, 14 }, { -3, 23 }, { 0, 0 },
        { 11, 8 }, { -10, 20 }, { -11, -11 }, { -3, -8 }, { 11, -23 }, { 7, -14 }, { -9, -18 }, { 0, 12 }, { 4, 23 }, { -11, -3 }, { 0, -19 }, { 11, -9 }, { 7, 4 }, { -5, -14 }, { -4, -4 }, { 0, 0 },
        { 10, 18 }, { 6, -8 }, { 6, 11 }, { 0, -7 }, { 10, -17 }, { 8, -4 }, { -1, -10 }, { -9, 17 }, { -4, 5 }, { 3, 4 }, { 0, 25 }, { -5, 24 }, { -7, 7 }, { 2, 20 }, { -7, -8 }, { 0, 0 },
        { 6, -19 }, { 0, -17 }, { -4, -19 }, { 9, 3 }, { -11, 23 }, { 3, -12 }, { -2, 15 }, { -7, -13 }, { -3, -25 }, { -1, -1 }, { 7, -24 }, { -7, 1 }, { 8, 13 }, { 4, 13 }, { 7, 25 }, { 0, 0 },
    };
    static const int8_t tones[8] = { -1, 1, 0, -1, 1, 0, -2, 2 };
    if (n < MLE_TONES) return (mle_try){ 0, (int16_t)(MLE_TONE * tones[n & 7u]) };
    n -= MLE_TONES;
    if (n % MLE_MIX == MLE_MIX - 1) return (mle_try){ 0, (int16_t)(MLE_TONE * tones[(n / MLE_MIX) & 7u]) };
    n = (n - n / MLE_MIX) % MLE_ROUND;
    return (mle_try){ (int16_t)(MLE_AT * T[n][0]), (int16_t)(500 * T[n][1]) };
}
static inline int mle_same(mle_try a, mle_try b) { return a.at == b.at && a.hz == b.hz; }
static inline int mle_deaf(const ml_ear *e) { return e->known && (e->gap || (e->hear && e->found_us && e->last_us - e->found_us < 1000000u)) && e->old >= MLE_STILL ? 1 : e->known && !(e->gap && e->last_us - e->gap_us < MLE_COMES_US) && (e->same >= (e->gap ? MLE_AGAIN_GAP : MLE_AGAIN) || e->rights >= (!e->told ? MLE_DEAF_NEW : e->gap ? MLE_DEAF_GAP : MLE_DEAF)); }
/* It may not hear us: nothing is asked of it now */
static inline int mle_unsure(const ml_ear *e, uint64_t now) { return e->known && ((e->gap && now - e->gap_us < MLE_WAIT_US) || e->on || mle_deaf(e)); }
/* deaf: from now on each call is another one */
static inline void mle_start(ml_ear *e, uint64_t now) {
    if (e->found_us && now - e->found_us < 3000000u) { if (++e->wrong >= 2) { e->vary_us = now + 6000000u; e->wrong = 1; } } else if (e->found_us && now - e->found_us > 20000000u) e->wrong = 0;
    if (e->found_us && e->hz != e->last.hz && !e->hold && !e->gap) e->hold = 1;                               /* (it did not come along) */
    e->on = 1; e->n = e->sent = e->asked = 0; e->cand_n = 0;
}
/* a bank read right; the first one after something was in the way: gap (a search under way begins again: it may listen elsewhere now) */
static inline void mle_right(ml_ear *e, int gap, uint64_t now) {
    if (gap) { e->out_us = e->last_us; e->gap_us = now; e->gap = 1; e->rights = 0; e->same = 0; e->maybe = 0; e->num = e->old = 0; if (e->on == 1 || e->on == 2) { e->on = 1; e->n = e->sent = 0; e->cand_n = 0; } }
    e->rights++; e->last_us = now;
}
/* the number of the block in it (8 bits, they count up) -> 1: a new one */
static inline int mle_number(ml_ear *e, int seq) {
    if (e->num && (int8_t)(uint8_t)(seq - e->top) <= 0) { e->old++; return 0; }
    e->num = 1; e->top = (uint8_t)seq; e->old = 0;
    return 1;
}
static inline void mle_halve(ml_ear *e) { e->half = (e->cand_n + 1) / 2; e->asked = 0; if (e->cand_n == 1 && e->sure) { e->found = e->cand[0]; e->on = 4; } }
/* What it sends: a report (with the calls it has missed lately), or a link record (report = 0); is: its bytes, as a number. -> 1: a word, it has heard a call just now; 0: only the same again, or from before */
static inline int mle_word(ml_ear *e, uint64_t now, int report, uint32_t is, int missed) {
    if (report) {
        if (e->any && is == e->said) { e->same++; return 0; }
        e->any = 1; e->said = is; e->same = 0;
        if (e->gap && !missed) return 0;        /* made before the obstacle: after one it has missed calls (130 to 255, live) */
    } else {
        if (is == e->rec) { e->same++; return 0; }
        e->rec = is; e->same = 0;
    }
    if (e->gap && !e->maybe && !e->on) { e->maybe = 1; e->rights = 0; return 0; }
    e->told_us = now; e->fresh = 1; e->told++; e->rights = e->gap = 0;
    if (!e->known && ++e->all >= MLE_KNOWN) e->known = 1;
    if ((e->on != 1 && e->on != 2) || e->hear || now < e->vary_us) return 1;
    mle_try sent[MLE_LAG], both[MLE_LAG]; int n = 0, m = 0;
    for (uint32_t k = MLE_SOONEST; k <= MLE_LAG && k <= e->sent; k++) {                             /* the newest first */
        const mle_try t = e->hist[(e->sent - k) & 15u]; int is_in = 0;
        for (int i = 0; i < n; i++) is_in |= mle_same(sent[i], t);
        if (!is_in) sent[n++] = t;
    }
    if (!n) return 1;
    for (int i = 0; i < n; i++) for (int k = 0; k < e->cand_n; k++) if (mle_same(sent[i], e->cand[k])) { both[m++] = sent[i]; break; }
    if (m && e->on == 2) { memcpy(e->cand, both, (size_t)m * sizeof *both); e->cand_n = m; } else { memcpy(e->cand, sent, (size_t)n * sizeof *sent); e->cand_n = n; }
    e->on = 2; e->sure = 1;
    mle_halve(e);
    return 1;
}
/* What the next call is to be (hz with our lasting shift in it). seen: its banks still come (otherwise there is nothing to learn, and nothing is used up) */
static inline mle_try mle_call(ml_ear *e, int seen, uint64_t now) {
    mle_try t = { 0, 0 };
    if (e->on == 4) t = e->found;
    else if (!e->on) {                          /* back to our carrier, slowly, while it hears us; if it did not come along the last time we stay */
        const int d = e->hz - e->rest;
        if (d && !e->hold && now - e->found_us > MLE_STAY_US && e->fresh) e->hz -= d > MLE_BACK_HZ ? MLE_BACK_HZ : d < -MLE_BACK_HZ ? -MLE_BACK_HZ : d;
    } else if (seen) {
        if (e->on == 2 && e->asked >= MLE_SILENT) {        /* none of these */
            if (e->half < e->cand_n) { e->cand_n -= e->half; memmove(e->cand, e->cand + e->half, (size_t)e->cand_n * sizeof *e->cand); e->sure = 0; mle_halve(e); }
            else { e->on = 1; e->cand_n = 0; }
        }
        if (e->on == 2) t = e->cand[e->asked++ % (uint32_t)e->half];
        else if (e->last_n && e->n < 2) { e->n++; t = e->last; t.hz = (int16_t)(t.hz - e->hz); }   /* (where it was the last time, twice) */
        else t = mle_nth(e->n++ - (e->last_n ? 2u : 0u));
        e->hist[e->sent++ & 15u] = t;
    }
    e->fresh = 0;
    if (t.hz + e->hz > MLE_FAR || t.hz + e->hz < -MLE_FAR) t.hz = 0;                               /* (the band we send in ends there) */
    t.hz = (int16_t)(t.hz + e->hz);
    return t;
}
/* the schedule has gone to `found`: all calls go there now, and stay on that carrier */
static inline void mle_there(ml_ear *e, uint64_t now) { e->hz += e->found.hz; e->last.at = 0; e->last.hz = (int16_t)e->hz; e->last_n = e->hz != 0; e->found_us = now; e->on = 0; e->rights = 0; }
/* Its video has ended when it had to, 2.00 s after the last call that it can have heard: it has dropped the link. right: the last bank read right; gone: cycles without */
static inline int mle_dropped(const ml_ear *e, uint64_t right, int gone, uint64_t now) {
    if (!e->known || !(e->gap || e->on || mle_deaf(e)) || gone < 4 || now - right <= 28000u) return 0;
    /* (or after the last one before the obstacle: a word right after it can be from before) */
    return (e->told && right >= e->told_us + MLE_DROPS_US - 50000u && right <= e->told_us + MLE_DROPS_US + 250000u) || (e->out_us && e->told_us < e->gap_us + 30000u && right >= e->out_us + MLE_DROPS_US - 30000u && right <= e->out_us + MLE_DROPS_US + 70000u);
}
#endif
