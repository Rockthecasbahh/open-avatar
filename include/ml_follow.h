/* The VTX keeps time by our calls: while it hears them its rows lie at one place against them, within 10 samples (0.2 us; live 2026-12-29, minutes on end). Without them it goes by its own clock and is
 * up to 130 samples (3 us) off after a second, either way. Live it then heard nothing more of us, though its picture reached us again: 1.95 s after the last call that it had heard it dropped the link.
 * (Inferred: its receiver listens in a narrow window only while it is linked. That it does not look at anything else in the call was read in its program.) So after something was in the way we look
 * where its rows lie, and move our calls to it. No hardware in here: test/ml_follow_test.c
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_FOLLOW_H
#define ML_FOLLOW_H
#include <stdint.h>
#include <string.h>
#define MLF_OUT_US   250000u                    /* so long without a bank read right: something was in the way. (Two cycles without a call did no harm, live) */
#define MLF_HOLDS_US 1950000u                   /* it goes on for so long after the last call that it heard */
#define MLF_FIND     60                         /* cycles until the radio core has found its place after a start */
#define MLF_SURE     124                        /* and until we know it */
#define MLF_LOOK     10                         /* cycles for which the place has to stay: the radio core corrects it every eight, by 48 while it is far off */
#define MLF_STEP     40
#define MLF_ROOM     12                         /* samples: closer than that it hears us */
#define MLF_TELLS    24                         /* a move from which on we can tell whether it came along (its drift is up to 10 in the time of a look) */
#define MLF_MOVES    8
typedef struct {
    double home, off, last;                     /* its place while it hears us (samples; it moves with the distance, 0.3 a metre); how far off it is now; the place before */
    int n, back, look, moves, moved, by, heard; /* cycles `home` was made of; it is there again, and may not hear us; the last move; it hears us, that is sure */
    uint64_t ok_us, from;                       /* the last bank read right; the last one before the gap */
} ml_follow;
static inline void mlf_new(ml_follow *f) { memset(f, 0, sizeof *f); }
/* After each cycle. ok: a bank of it was right; still: its place is not being looked for anew (another channel); place, err: where its rows were looked for, and how late they still are (samples). -> how many samples later our calls have to come, or 0 */
static inline int mlf_cycle(ml_follow *f, int ok, int still, double place, double err, uint64_t now) {
    if (f->back && now - f->from > MLF_HOLDS_US + 300000u) f->back = 0;          /* still there: it hears us */
    if (!ok) return 0;
    const uint64_t gap = f->ok_us ? now - f->ok_us : 0u;
    if (f->n >= MLF_SURE && gap >= MLF_OUT_US && !f->back) { f->from = f->ok_us; f->back = gap < MLF_HOLDS_US + 300000u; f->look = f->moves = f->moved = f->by = f->heard = 0; f->last = place; }
    f->ok_us = now;
    if (!still) return 0;
    if (err > 22 || err < -22) err = 0;                                          /* (it says no more than which way: the place follows in steps of 48) */
    const double at = place - err;
    if (!f->back) {
        f->off = 0;
        if (f->n < MLF_SURE) f->n++;
        f->home += (at - f->home) / (f->n <= MLF_FIND ? 1 : f->n < MLF_SURE ? 16 : 64);
        return 0;
    }
    f->off = at - f->home;
    f->look = place - f->last < MLF_STEP && f->last - place < MLF_STEP ? f->look + 1 : 0;
    f->last = place;
    if (f->look < MLF_LOOK || (f->off < MLF_ROOM && f->off > -MLF_ROOM)) return 0;
    if ((f->by >= MLF_TELLS || f->by <= -MLF_TELLS) && f->off * f->by > 0 && 3 * (f->off - f->by) < f->by * (f->by > 0 ? 1 : -1) && 3 * (f->by - f->off) < f->by * (f->by > 0 ? 1 : -1)) {
        f->back = 0; f->heard = 1; f->home = at;                                 /* it came along with our call: it hears us, and its place is another one than before the gap */
        return 0;
    }
    const int by = (int)(f->off < 0 ? f->off - .5 : f->off + .5);
    if (f->moves >= MLF_MOVES || f->moved + by > 600 || f->moved + by < -600) return 0;      /* (13 us: that is not drift) */
    f->look = 0; f->moves++; f->moved += by; f->by = by; f->last = place - by;
    return by;
}
/* While a deaf VTX is being looked for (ml_ear.h) its rows are followed as well: they go away by its own clock (150 samples a second and more, live 2026-12-30), and to each call that it hears. Not followed, they left
 * the reach of our windows after 2 s, and our calls lay beside its own. there: its rows stand out, read or not; home: their place when it hears us. -> as mlf_cycle() */
typedef struct { double home, last; int look, wait, moved; } mlf_search;
static inline void mlf_seek(mlf_search *s, double home) { s->home = home; s->last = home; s->look = s->moved = 0; s->wait = 12; }
static inline int mlf_seeking(mlf_search *s, int there, double place, double err) {
    if (s->wait > 0) { s->wait--; s->last = place; s->look = 0; return 0; }
    if (!there) { s->look = 0; return 0; }
    const double off = place - (err > 22 || err < -22 ? 0 : err) - s->home;
    s->look = place - s->last < MLF_STEP && s->last - place < MLF_STEP ? s->look + 1 : 0;
    s->last = place;
    if (s->look < 3 || (off < 2 * MLF_ROOM && off > -2 * MLF_ROOM)) return 0;
    const int by = (int)(off < 0 ? off - .5 : off + .5);
    if (s->moved + by > 1500 || s->moved + by < -1500) return 0;
    s->moved += by; s->wait = 9; s->look = 0;                                    /* (the radio core corrects the place every eight cycles) */
    return by;
}
/* It may not hear us yet: nothing is asked of it that has to be heard at one moment (another channel) */
static inline int mlf_deaf(const ml_follow *f, uint64_t now) { return f->back && f->ok_us - f->from > 0 && now - f->from < MLF_HOLDS_US + 150000u; }
/* It was there again after the gap and is gone 1.95 s after the last call before it: then it has dropped the link, and can be called anew at once. right: the last bank read right; gone: cycles without.
 * Live its last bank came 2.01 s after that call, three times of three (2026-12-30): gone right then, four cycles are enough. Called while it is still linked it answers as well: no harm done */
static inline int mlf_dropped(const ml_follow *f, uint64_t right, int gone, uint64_t now) {
    if (f->back && gone >= 4 && now - right > 28000u && right >= f->from + 1980000u && right <= f->from + 2040000u) return 1;
    return f->back && gone >= 12 && now - right > 80000u && right >= f->from + MLF_HOLDS_US - 200000u && right <= f->from + MLF_HOLDS_US + 250000u;
}
#endif
