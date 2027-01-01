/* ml_doubt.h - which bitrate comes: an order for another one may not have been heard. After something was in the way the VTX is often deaf for a while, but its picture goes on, at the rate it had. So while in
 * doubt the old rate is decoded until the VTX has said something new, or until nothing can be read at the old one; then there is a short look at the one asked for, and back.
 * Live 2026-12-30: the last bank of the old rate fell into the first cycle of the new one and passed for "the new one works": no picture for 2 s, nothing the VTX said could be read, and
 * the link was given up as too weak while the VTX was still there. So a bank counts for the rate it was decoded at, and a cycle with banks of two rates says nothing about either.
 * Decisions only, no radio code; test: test/ml_doubt_test.c. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_DOUBT_H
#define ML_DOUBT_H
#include <stdint.h>
#define MDT_LEAVE  3u                           /* so many cycles without a bank at the old rate: a look at the one asked for; after each look in vain so many more, up to four times */
#define MDT_LOOK   2u                           /* so long is the look while in doubt: the VTX stands out, so at the right rate its banks come at once */
#define MDT_NONE   6u                           /* the same when there was no doubt about the order */
#define MDT_AFTER  8                            /* the VTX changes 7 cycles after the first call that asks */
typedef struct { int read, doubt, back, turn; uint32_t none; } ml_doubt;      /* turn: looks in vain; read: the rate of the last right bank, 0 none; doubt: ordered while it may not have heard it; back: another one than ordered is decoded again */
typedef struct { int asked, now, mod, right, right_mod, mixed, there, since; } mdt_in;      /* rate asked for; decoded now; of this cycle; banks right, the rate of the last of them; banks of two rates; the VTX stands out; calls since the order, < 0 not sent yet */
static inline void mdt_new(ml_doubt *d) { d->read = d->doubt = d->back = d->turn = 0; d->none = 0u; }
static inline void mdt_asked(ml_doubt *d, int doubt) { d->doubt = doubt; d->back = d->turn = 0; d->none = 0u; }
/* a cycle is done: the rate to decode from here on */
static inline int mdt_cycle(ml_doubt *d, const mdt_in *i) {
    if (i->right) d->read = i->right_mod;
    if (i->mixed || i->mod != i->now) return i->now;
    if (i->right) { d->none = 0u; if (i->mod == i->asked) d->doubt = d->back = d->turn = 0; return i->now; }
    if (!i->there || !d->read) return i->now;
    d->none++;
    if (i->now != i->asked) {
        if (d->none < (i->now != d->read ? MDT_LOOK : MDT_LEAVE * (uint32_t)(d->turn < 3 ? d->turn + 1 : 4)) || i->since < MDT_AFTER) return i->now;
        d->none = 0u; return i->asked;
    }
    if (d->read == i->asked || d->none < (d->doubt || d->back ? MDT_LOOK : MDT_NONE)) return i->now;
    d->none = 0u; d->back = 1;
    return ++d->turn % 4 == 3 ? 12 - i->asked - d->read : d->read;     /* (now and then the third one, if two orders were not heard one after the other) */
}
#endif
