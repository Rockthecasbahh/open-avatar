/* ml_width.h - when the VTX is asked for the 40 MHz channel (50 Mbit/s) and when for 20 MHz again. The change drops the link for about two seconds (ml_link.h: mll_change()), so it is made
 * right after linking, before there is a picture, or when the menu asks; never by itself during a picture that can be seen. For a weaker signal the VTX stays at 40 MHz and is asked
 * for 16-QAM or QPSK instead (ml_rate.h), which costs no picture. Decisions only, no radio code; tests: test/ml_width_test.c. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_WIDTH_H
#define ML_WIDTH_H
#include <stdint.h>
enum { MLW_AT20, MLW_COUNT40, MLW_CALL40, MLW_AT40, MLW_COUNT20, MLW_AGAIN40 };                      /* step */
enum { MLW_NOTHING, MLW_ASK40, MLW_GO40, MLW_ASK20, MLW_GO20, MLW_STAY20 };             /* what to do: start the count, or call with the other cycle; STAY20: only the width named is put back */
#define MLW_SETTLE   300000u                   /* linked at 20 MHz for so long, then the change (Moonlight mode comes 2 s after linking). 1 s until 0.8.1 */
#define MLW_LINK    5000000u                   /* linking anew took 1.0 to 1.5 s live */
#define MLW_AGAIN   8000000u                   /* lost at 40 MHz: a VTX that is still on waits at the width it had, so it is called there first; switched off and on it takes longer than that to start (some 14 s), and is
                                                * found at 20 MHz as before. Saves one of two restarts and the count: ~2 s instead of 4.6 (live 2026-12-29). 4 s until 0.8.2, 2.5 of them silent */
#define MLW_TWICE  60000000u                   /* lost by a signal that grew weaker (behind something, or far): also called at 40 MHz, but a second time within so long at 20 */
#define MLW_READ    4000000u                   /* all places of the rows are looked at within 3.5 s */
#define MLW_DRY     2000000u
#define MLW_OFF     8000000u                   /* nobody for so long: a VTX that is on answers within 3 s, one switched off and on takes some 14 */
#define MLW_FULL   10000000u
typedef struct {
    int step, want;                             /* want: chosen in the menu */
    int hold, weak;                             /* not again before the menu asks or the VTX has been switched off and on; it was for the signal: begin lower at 20 MHz */
    uint64_t full_at, right_at;                 /* at 40 MHz: the last moment with pictures at the full rate; the last bank read */
    int sudden; uint64_t lost_at;               /* called too weak, but it went from the full rate at once: another transmitter near may have looked like it; since when nobody answers at 20 MHz */
    int faded; uint64_t weak_at;                /* the loss under way came with a weaker signal; the last one that did */
    int full;                                   /* at 20 MHz the full rate has held: if the link goes now, the VTX was switched off, not too far away */
    uint64_t at;
} ml_width;
typedef struct {
    uint64_t now, linked, rate_since;           /* us; linked: since when in the state asked for, 0 not */
    uint64_t on, right;                         /* since when Moonlight mode is on at this width, 0 not; the last bank read, 0 none at this width */
    int gone;                                   /* cycles without the VTX (ml_heard.h) */
    int moved;                                  /* a change of channel was not long ago: then the loss is that one's, not the signal's */
    int bind;                                   /* a VTX in pairing mode is looked for: at 20 MHz, at once; 2: which VTX it is has to be read, there as well */
    int lost, count, rate, busy, here;          /* no link; what is left of the count; bits a tone; an order or pairing under way; a channel that the VRX uses 40 MHz on */
} ml_width_in;
#define MLW_SUDDEN  1000000u
/* It went from the full rate at once: switched off. (The rate itself steps down within 0.3 s of that, live 2026-12-29.) Too far away: pictures at a lower rate came first */
static int mlw_sudden(const ml_width *w, const ml_width_in *i) { return i->rate == 6 || (w->full_at && w->right_at <= w->full_at + MLW_SUDDEN); }
static void mlw_want(ml_width *w, int want) { w->want = want; w->hold = w->weak = w->sudden = 0; w->weak_at = 0; }
static int mlw_step(ml_width *w, const ml_width_in *i, const char **why) {
    *why = "";
    if (i->bind && w->step != MLW_AT20) { w->step = MLW_AT20; w->hold = w->weak = w->sudden = w->full = 0; *why = i->bind == 2 ? "the VTX's number is to be read" : "a VTX is to be bound"; return MLW_GO20; }
    switch (w->step) {
    case MLW_AT20:
        if (i->lost) {
            if (!w->lost_at) w->lost_at = i->now;
            if (w->full || (w->sudden && i->now - w->lost_at > MLW_OFF)) w->hold = w->weak = w->sudden = 0;
            w->full = 0;
            return MLW_NOTHING;
        }
        w->lost_at = 0;
        if (i->right && i->now - i->right < 100000u)         /* (kept from the last picture until the link counts as lost, 1.5 s later) */
            w->full = i->rate == 6 && i->on && i->now - i->rate_since > MLW_FULL && i->now - i->on > MLW_FULL;
        if (!w->want || !i->here || w->hold || i->busy || !i->linked || i->now - i->linked < MLW_SETTLE) return MLW_NOTHING;
        w->step = MLW_COUNT40; w->full = 0;
        return MLW_ASK40;
    case MLW_COUNT40:
        if (i->lost) { w->step = MLW_AT20; return MLW_STAY20; }
        if (i->count) return MLW_NOTHING;
        w->step = MLW_CALL40; w->at = i->now;
        return MLW_GO40;
    case MLW_CALL40:
        if (i->linked) { w->step = MLW_AT40; w->at = i->now; w->full_at = w->right_at = 0; return MLW_NOTHING; }
        if (i->now - w->at < MLW_LINK) return MLW_NOTHING;
        w->hold = 1; w->weak = 0; w->step = MLW_AT20; *why = "no link at 40 MHz";
        return MLW_GO20;
    case MLW_AT40:
        if (i->right) w->right_at = i->right;
        if (i->right && i->rate == 6 && i->now - i->right < 100000u) w->full_at = i->now;
        if (i->lost) {
            *why = "link lost at 40 MHz"; w->at = i->now;
            w->faded = !i->moved && !mlw_sudden(w, i);
            const int twice = w->faded && w->weak_at && i->now - w->weak_at < MLW_TWICE;
            if (w->faded) w->weak_at = i->now;
            if (w->want && i->here && !twice) { w->step = MLW_AGAIN40; return MLW_GO40; }
            w->hold = w->weak = 1; w->sudden = 0; w->step = MLW_AT20;
            return MLW_GO20;
        }
        if ((!w->want || !i->here) && i->busy) return MLW_NOTHING;               /* (it would not hear of it now) */
        if (!w->want || !i->here) *why = "chosen";
        else if (i->on && !i->right && i->now - i->on > MLW_READ) { w->hold = 1; *why = "nothing can be read at 40 MHz"; }
        else if (i->on && i->right && i->rate == 2 && i->now - i->right > (i->gone < 10 && !i->busy ? MLW_DRY : 3u * MLW_DRY)) {       /* (a deaf VTX would not hear of it) */
              /* (heard, but not to be read; gone altogether: `lost` comes first) */
            w->hold = w->weak = 1; w->sudden = mlw_sudden(w, i); w->lost_at = 0; *why = "too weak for 40 MHz"; }
        else return MLW_NOTHING;
        w->step = MLW_COUNT20;
        return MLW_ASK20;
    case MLW_AGAIN40:
        if (i->linked) { w->step = MLW_AT40; w->at = i->now; w->full_at = w->right_at = 0; return MLW_NOTHING; }
        if (i->now - w->at < MLW_AGAIN) return MLW_NOTHING;
        w->hold = w->weak = w->faded; w->step = MLW_AT20; *why = "nobody at 40 MHz";
        return MLW_GO20;
    default:
        if (i->count && !i->lost) return MLW_NOTHING;
        w->step = MLW_AT20;
        return MLW_GO20;
    }
}
#endif
