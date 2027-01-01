/* ml_doubt.h: does the receiver find the rate that really comes? With the logic flown on 2026-12-30 beside it (-DOLD shows it alone). SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ml_doubt.h"
#include "ml_width.h"
static int right_, wrong_;
#define IS(x, ...) do { if (x) right_++; else { wrong_++; printf("WRONG: " __VA_ARGS__); printf("\n"); } } while (0)
typedef struct { int read, doubt, back, turn; uint32_t none; } was;
static int old_cycle(was *d, const mdt_in *i) {                       /* as flown */
    if (i->right) { d->read = i->mod; if (i->mod == i->now) d->none = 0u; if (i->mod == i->asked) d->turn = 0; return i->now; }
    if (!i->there || i->mod != i->now || !d->read) return i->now;
    d->none++;
    if (i->now != i->asked) { if (d->none < 2u || i->since < 8) return i->now; d->none = 0u; d->back = d->doubt = 0; return i->asked; }
    if (d->read == i->asked || d->none < 6u) return i->now;
    d->none = 0u; d->back = 1; return d->turn++ & 1 ? 12 - i->asked - d->read : d->read;
}
static uint32_t seed = 1; static double u(void) { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 16777216.0; }
/* An order from 6 to `to` at cycle 0; heard by the VTX at `heard` (or never); of its cycles a share is lost, in groups. Returns the cycles that came right in themselves and were read at a wrong rate; *stuck: the longest row of them */
static int flight(int old, int to, int heard, double lost, int cycles, int *stuck) {
    ml_doubt d; was w = { 6, 1, 0, 0, 0 }; mdt_new(&d); d.read = 6; mdt_asked(&d, 1);
    int now = 6, vtx = 6, away = 0, bad = 0, row = 0, before = 6; *stuck = 0;
    for (int n = 0; n < cycles; n++) {
        if (n == heard + 7) vtx = to;
        if (!old && d.doubt && n == heard + 9) mdt_asked(&d, 0);               /* (its next word says that it heard) */
        if (old && w.doubt && n == heard + 9) w.doubt = 0;
        if ((old ? !w.doubt && !w.back : !d.doubt) && now != to && n >= 8 && (old || n == heard + 9)) now = to;       /* (mlx_slot(): from its new word on, or at once if there was no doubt) */
        if (away) away--; else if (u() < lost) away = 1 + (int)(u() * 5);
        const int straddle = before != now && !away && before == vtx;     /* the first cycle after a change has a bank of the rate before */
        const int right = away ? 0 : straddle ? 1 : now == vtx ? 4 : 0;
        if (!away && now != vtx) { bad++; if (++row > *stuck) *stuck = row; } else if (!away) row = 0;
        const mdt_in in = { to, now, now, right, straddle ? before : now, straddle, 1, n };
        before = now; now = old ? old_cycle(&w, &in) : mdt_cycle(&d, &in);
    }
    return bad;
}
int main(void) {
    /* the live case, cycle by cycle: 64-QAM comes, QPSK is asked for at 0 and never heard; the first look brings one right bank of 64-QAM in a QPSK cycle */
    for (int old = 0; old < 2; old++) {
        ml_doubt d; was w = { 6, 1, 0, 0, 0 }; mdt_new(&d); d.read = 6; mdt_asked(&d, 1); int now = 6, back = -1;
        for (int n = 0; n < 200; n++) {
            const int dead = n >= 30 && n < 34, first = now == 2 && back < 0 && n < 40;
            static int seen; if (!n) seen = 0;
            const int strad = first && !seen; if (strad) seen = 1;
            const mdt_in in = { 2, now, now, now == 6 ? dead ? 0 : 4 : strad, strad ? 6 : now, strad, 1, n };
            now = old ? old_cycle(&w, &in) : mdt_cycle(&d, &in);
            if (seen && now == 6 && back < 0) back = n;
        }
        if (!old) IS(back > 0 && back < 45, "after the live case back at the old rate at cycle %d", back); else IS(back < 0, "the flown logic would have found back at %d: then the test is not the live case", back);
    }
    static const double LOST[3] = { 0, .03, .10 };
    for (int l = 0; l < 3; l++) for (int k = 0; k < 4; k++) {
        const int to = k & 1 ? 4 : 2; int bad[2] = { 0, 0 }, most[2] = { 0, 0 };
        for (int old = 0; old < 2; old++) { seed = 7; for (int n = 0; n < 400; n++) { int s; bad[old] += flight(old, to, k < 2 ? 100000 : 5 + n % 200, LOST[l], 290, &s); if (s > most[old]) most[old] = s; } }
        printf("%-10s order %s, %2.0f %% lost: read at a wrong rate %5.1f cycles of 290 (flown: %5.1f), longest %3d (flown: %3d)\n", to == 2 ? "to QPSK" : "to 16-QAM", k < 2 ? "never heard" : "heard late ", 100 * LOST[l], bad[0] / 400.0, bad[1] / 400.0, most[0], most[1]);
        IS(most[0] <= 16, "%d cycles in a row at a wrong rate", most[0]);
        IS(bad[0] <= bad[1] + 200, "worse than the flown one: %d, %d", bad[0], bad[1]);
    }
    /* a VTX that may be deaf is not called too weak for 40 MHz after 2 s: it would not hear of it, and the link goes with it (live) */
    for (int busy = 0; busy < 2; busy++) {
        ml_width w; memset(&w, 0, sizeof w); mlw_want(&w, 1); w.step = MLW_AT40; int at = 0; const char *why;
        for (int ms = 0; ms < 9000 && !at; ms += 7) { const ml_width_in in = { .now = 60000000u + 1000u * (uint64_t)ms, .linked = 1000000u, .on = 1000000u, .right = 60000000u, .rate = 2, .busy = busy, .here = 1 }; if (mlw_step(&w, &in, &why) == MLW_ASK20) at = ms; }
        IS(busy ? at > 5900 && at < 6200 : at > 1900 && at < 2200, "busy %d: 20 MHz asked for after %d ms", busy, at);
    }
    printf("%d of %d right\n", right_, right_ + wrong_); return wrong_ != 0;
}
