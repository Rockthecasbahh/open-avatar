/* ml_four.h - fewer antennas than were asked for: when does the receiver start again? The capture of four antennas now and then hangs when it is set going; from then on it gives nothing,
 * however often it is tried, until the radio's program is loaded anew, and the picture comes with two antennas (17 minutes of a flight). Loading it anew takes some 9 s
 * without a picture, so never while armed. Header only, no radio code.  SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_FOUR_H
#define ML_FOUR_H
#include <stdint.h>
#define MLN_START  10000        /* ms after the session's first picture: nobody flies yet */
#define MLN_CALM    3000        /* ms disarmed, as the flight controller itself says */
typedef struct { int64_t first, calm; int now, want, had, tries; } ml_four;      /* had: all of them worked since the receiver's last start; tries: starts that brought no more: once is enough, a fault that stays is flown with */
static inline void mln_said(ml_four *f, int now, int want, int64_t t) {
    if (!f->first) f->first = t ? t : 1;
    f->now = now; f->want = want;
    if (now >= want) { f->had = 1; f->tries = 0; }
}
static inline int mln_few(const ml_four *f) { return f->now > 0 && f->now < f->want; }
/* now and then -> 1: start the receiver again. heard: the flight controller's word is fresh; armed as it says */
static inline int mln_due(ml_four *f, int64_t t, int heard, int armed) {
    if (!heard || armed) f->calm = 0; else if (!f->calm) f->calm = t ? t : 1;
    if (!mln_few(f) || (heard && armed)) return 0;
    const int start = t - f->first <= MLN_START && !f->tries, calm = f->calm && t - f->calm >= MLN_CALM && f->had;
    if (!start && !calm) return 0;
    f->tries++; f->had = 0; f->now = 0; f->calm = 0;
    return 1;
}
#endif
