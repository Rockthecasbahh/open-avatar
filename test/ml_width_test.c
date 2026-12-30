/* ml_width_test: ml_width.h (when the goggles ask for the 40 MHz channel) with ml_link.h's messages against a VTX that behaves as its program says and the live runs showed: it hears a
 * call after 5 cycles, changes when the count is at 3, drops the link, and then waits at the width it has; a call that names the other width takes it along (run 2, 2026-12-28).
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>
#include "ml_link.h"
#include "ml_width.h"
#ifndef OLD_RULE
#include "ml_heard.h"
#else                       /* up to 0.6.1 */
static int mlh_gone(int gone, int heard, int sure) { return sure || heard ? 0 : gone + 1; }
#define MLH_HOLD 0u
static int mlh_lost(int gone, int lose, unsigned long long quiet) { (void)quiet; return gone >= lose; }
#endif
typedef struct { int on, w, link, chg, heard, deaf40, behind; uint64_t call; } vtx;     /* behind: something is in the way, for both; call: the last one it heard */
typedef struct {
    ml_width w; mll_vrx v; vtx x; uint64_t t, s04, on, right, rate_since; double cycle; int width, rate, run, off, run_off, busy, here, unread; char log[400]; int asks; uint64_t silent, called; int silences;
    uint64_t dark, shown; int pics; int noise, bad, own; uint32_t dice;
} sim;
static void say(sim *s, const char *a) { char b[48]; snprintf(b, sizeof b, "%.1f:%s ", s->t / 1e6, a); if (strlen(s->log) + strlen(b) < sizeof s->log) strcat(s->log, b); }
static void begin(sim *s, int want) {
    static const uint8_t own[7] = { 0x80, 6, 2, 0x19, 2, 0x12, 0x34 }, set[3] = { 0x66, 0xbf, 0x41 }, q[2] = { 0xa0, 0x69 };
    memset(s, 0, sizeof *s); mll_init(&s->v, own, set, q); mlw_want(&s->w, want); s->x.on = 1; s->x.w = 20; s->width = 20; s->cycle = 7163.05; s->rate = 6; s->here = 1; s->t = 1000;
}
static void swap(sim *s, int mhz) { s->width = mhz; s->cycle = mhz == 40 ? 6968.8 : 7163.05; mll_lost(&s->v); s->s04 = s->on = s->right = 0; s->run = s->run_off = 0; s->silent = 0; s->t += 450000; if (mhz == 20 && s->w.weak) s->rate = 4; else s->rate = 6; s->rate_since = s->t; }
static void go(sim *s, double seconds) {
    static const uint8_t vt[4] = { 0x19, 2, 0xab, 0xcd }; uint8_t m[36]; const uint64_t end = s->t + (uint64_t)(seconds * 1e6);
    while (s->t < end) {
        s->t += (uint64_t)s->cycle;
        if (s->silent && s->t < s->silent) { if (s->t - s->x.call > 1950000u) s->x.link = s->x.heard = 0; continue; }
        s->silent = 0;
        const char *why; const ml_width_in in = { .now = s->t, .linked = s->s04, .rate_since = s->rate_since, .on = s->on, .right = s->right, .gone = s->run_off, .lost = s->v.since == -2, .count = s->v.count, .rate = s->rate, .busy = s->busy, .here = s->here };
        const int a = mlw_step(&s->w, &in, &why);
        if (a == MLW_ASK40 || a == MLW_ASK20 || a == MLW_GO20 || a == MLW_STAY20) mll_change(&s->v, a == MLW_ASK40 ? 40 : 20);
        if (a == MLW_GO20 || a == MLW_STAY20) s->v.count = 0;
        if (a == MLW_ASK40) { say(s, "ask40"); s->asks++; } if (a == MLW_ASK20) say(s, "ask20");
        if (a == MLW_GO40) { swap(s, 40); say(s, "at40"); continue; } if (a == MLW_GO20) { swap(s, 20); say(s, "at20"); continue; }
        (void)mll_next(&s->v, (uint32_t)s->t, m);
        /* the VTX */
        vtx *x = &s->x; const int named = (m[10] >> 4 & 7) == 5 ? 40 : 20, count = m[7] >> 3, waiting = (m[7] & 7) == 7;
        int sends = 0;
        if (x->on) {
            if (x->chg) { x->w = x->chg; x->chg = 0; x->link = x->heard = 0; }
            else if (x->link && !waiting && count == 3 && named != x->w) x->chg = named;
            if (x->link && !waiting && !x->behind) x->call = s->t;
            if (x->link && s->t - x->call > 1950000u) x->link = x->heard = 0;
            if (x->behind) x->heard = 0;
            else if (!x->link && waiting) { if (named != x->w) { x->w = named; x->heard = 0; } if (!(x->deaf40 && x->w == 40)) x->heard++; if (x->heard > 20) { x->link = 1; x->call = s->t; } }
            sends = x->link && x->w == s->width && !x->behind;
        } else { x->link = x->heard = 0; x->w = 20; }
        /* the goggles */
        if (s->v.since == -2) { s->run = sends ? s->run + 1 : 0; if (s->run >= 5) { mll_heard(&s->v, vt); s->run = 0; s->run_off = 0; } }
        else {
            s->dice = s->dice * 1664525u + 1013904223u;
            const int like = s->width == 40 && (int)((s->dice >> 16) % 100u) < s->noise, sure = sends && s->on && !s->v.count && !(s->unread && s->width == 40);
            s->run_off = mlh_gone(s->run_off, sends || like, s->width == 40 ? sure : sends);
            if (s->own && s->on && !s->v.count && (sends || like)) { s->bad = sure ? 0 : s->bad + 1; if (s->bad >= 10 && s->rate > 2 && s->t - s->rate_since > 700000) { s->rate -= 2; s->rate_since = s->t; s->bad = 0; } }
            if (mlh_lost(s->run_off, 210, s->on ? s->t - (s->right > s->on ? s->right : s->on) : MLH_HOLD)) {      /* mlk_call() */
                mll_lost(&s->v); s->on = 0;
                if (s->called && s->right < s->called) { s->called = 0; s->silent = s->t + 2500000u; s->silences++; } else s->called = s->t;
            } }
        if (s->v.since >= MLL_TO_04) { if (!s->s04) s->s04 = s->t; } else s->s04 = 0;
        if (!s->on && s->s04 && s->t - s->s04 > (s->width == 40 ? 300000u : 2000000u) && !s->v.count) { s->on = s->t; say(s, s->width == 40 ? "video50" : "video24"); }
        if (s->on && sends && !s->v.count && !(s->unread && s->width == 40)) { s->right = s->t; s->pics++; }
    }
}
static int bad, all;
static void check(const char *what, int ok, const sim *s) { all++; bad += !ok; printf("%s %s | %s\n", ok ? "right" : "WRONG", what, s->log); }
int main(void) {
    static sim s;
#ifdef HAS_BIND
    begin(&s, 1); go(&s, 12); { const char *why; ml_width_in in = { .now = s.t, .linked = 0, .lost = 1, .rate = 6, .here = 1, .busy = 1, .bind = 1 }; const int was = s.w.step, a = mlw_step(&s.w, &in, &why);
      check("binding asked for at 40 MHz: 20 MHz at once", was == MLW_AT40 && a == MLW_GO20 && s.w.step == MLW_AT20 && !s.w.hold, &s);
      int more = 0; for (int i = 0; i < 9000; i++) { in.now += 7163; in.lost = i % 900 < 300; in.linked = in.lost ? 0 : in.now - 5000000u; more += mlw_step(&s.w, &in, &why) != MLW_NOTHING; }
      check("and nothing else is asked for until it is bound", !more, &s);
      in.bind = in.busy = in.lost = 0; in.linked = in.now - 5000000u; check("then to 40 MHz by itself", mlw_step(&s.w, &in, &why) == MLW_ASK40, &s); }
#endif
    begin(&s, 1); go(&s, 12); check("Standard on CH2: to 40 MHz before there is a picture, once", s.width == 40 && s.on && s.asks == 1 && !strstr(s.log, "video24") && s.on < 6000000u, &s);
    s.x.on = 0; go(&s, 14); s.x.on = 1; go(&s, 15); check("the VTX unplugged at the full rate and plugged in: back at 40", s.width == 40 && s.on && s.asks == 2, &s);
    begin(&s, 1); s.here = 0; go(&s, 30); check("another channel: stays at 20 MHz", s.width == 20 && s.on && !s.asks, &s);
    begin(&s, 0); go(&s, 30); check("24 Mbps chosen: stays at 20 MHz", s.width == 20 && s.on && !s.asks, &s);
    mlw_want(&s.w, 1); go(&s, 8); check("50 chosen in the menu during the picture", s.width == 40 && s.on && s.asks == 1, &s);
    mlw_want(&s.w, 0); go(&s, 8); check("24 chosen again", s.width == 20 && s.on, &s);
    begin(&s, 1); go(&s, 12); s.rate = 4; go(&s, 5); check("weaker signal, 16-QAM: stays at 40 MHz", s.width == 40 && s.on && s.asks == 1, &s);
    s.x.on = 0; go(&s, 14); s.x.on = 1; s.x.w = 40; go(&s, 30); check("lost with a weak signal for 14 s: 20 MHz, and stays there", s.width == 20 && s.on && s.asks == 1 && s.w.weak, &s);
    s.rate = 6; s.rate_since = s.t; go(&s, 15); check("the full rate holds at 20 MHz: no change during the picture", s.width == 20 && s.asks == 1, &s);
    s.x.on = 0; go(&s, 14); s.x.on = 1; go(&s, 15); check("then switched off and on: 40 MHz again", s.width == 40 && s.on && s.asks == 2, &s);
    begin(&s, 1); s.x.deaf40 = 1; go(&s, 25); check("a VTX that does not come at 40 MHz: back at 20, not again", s.width == 20 && s.on && s.asks == 1 && s.on < 13000000u, &s);
    begin(&s, 1); s.unread = 1; go(&s, 25); check("nothing readable at 40 MHz: back at 20, not again", s.width == 20 && s.on && s.asks == 1, &s);
    mlw_want(&s.w, 1); s.unread = 0; go(&s, 10); check("asked for again in the menu: tried again", s.width == 40 && s.on && s.asks == 2, &s);
    s.rate = 2; s.unread = 1; go(&s, 12); check("QPSK and still nothing: 20 MHz at a lower rate", s.width == 20 && s.on && s.w.weak, &s);
    /* the link lost at the full rate though the VTX is on: it waits at 40 MHz and is called there first */
    begin(&s, 1); go(&s, 14); { const uint64_t t = s.t; mll_lost(&s.v); s.x.link = s.x.heard = 0; s.on = 0; go(&s, 6); check("lost at 40 MHz, the VTX still on: called there, no detour by 20", s.width == 40 && s.on && s.asks == 1 && s.on - t < 3000000u, &s); }
    begin(&s, 1); s.busy = 1; go(&s, 8); check("an order under way: waits", s.width == 20 && !s.asks, &s);
    s.busy = 0; go(&s, 8); check("and goes on after it", s.width == 40 && s.on && s.asks == 1, &s);
    begin(&s, 1); while (!s.v.count) go(&s, 0.01); s.x.on = 0; mll_lost(&s.v); go(&s, 1); s.x.on = 1; go(&s, 15); check("the link goes during the count", s.width == 40 && s.on, &s);
    begin(&s, 1); for (int i = 0; i < 40; i++) { s.x.on = i % 3 != 1; s.rate = i % 5 ? 6 : 4; go(&s, 1.7 + i % 7); } s.x.on = 1; go(&s, 25); check("on and off forty times: ends with a picture", s.on && s.t - s.right < 100000u, &s);
    for (int n = 5; n <= 25; n += 5) {
        char what[130]; snprintf(what, sizeof what, "unplugged at 40 MHz, noise like the VTX in %d of 100 cycles, the rate steps down meanwhile: called again, back at 40", n);
        begin(&s, 1); s.noise = n; s.own = 1; go(&s, 14); const uint64_t t = s.t; s.x.on = 0; while (s.v.since != -2 && s.t - t < 30000000u) go(&s, 0.01);
        const double gone = (s.t - t) / 1e6; go(&s, 8); s.x.on = 1; s.rate = 6; s.rate_since = s.t; go(&s, 15); check(what, gone < 8 && s.width == 40 && s.on && s.asks == 2, &s); printf("      gone after %.1f s\n", gone);
    }
    begin(&s, 1); s.noise = 17; go(&s, 12); s.rate = 4; s.rate_since = s.t; go(&s, 4); s.rate = 2; s.rate_since = s.t; go(&s, 4); s.x.on = 0; go(&s, 14); s.x.on = 1; go(&s, 20);
    check("flown away, slower and slower, with noise: 20 MHz, and stays there", s.width == 20 && s.on && s.asks == 1 && s.w.weak, &s);
    begin(&s, 1); s.noise = 17; go(&s, 12); for (int i = 0; i < 30; i++) { s.unread = i & 1; go(&s, i & 1 ? 1.5 : 1.0); } s.unread = 0; go(&s, 3); check("there, but unreadable for 1.5 s again and again: never taken as gone", s.width == 40 && s.on && s.asks == 1, &s);
    for (int k = 0; k < 3; k++) {              /* rehearsal 2026-12-29: another transmitter near looks like the VTX in every cycle */
        static const char *const what[3] = { "unplugged at the full rate, somebody else near: back at 40 when it has started", "the same, but the VTX was on and answers at once at 20 MHz: stays there", "flown away slower and slower, somebody else near, 15 s without it: 20 MHz, and stays there" };
        begin(&s, 1); go(&s, 14); if (k == 2) { s.rate = 4; s.rate_since = s.t; go(&s, 4); s.rate = 2; s.rate_since = s.t; go(&s, 4); }
        s.noise = 100; s.own = 1; if (k == 1) s.unread = 1; else s.x.on = 0; go(&s, k == 1 ? 9 : 15); s.noise = 0; s.unread = 0; s.x.on = 1; go(&s, 20);
        check(what[k], s.on && s.width == (k ? 20 : 40) && s.asks == (k ? 1 : 2), &s);
    }
    /* something in the way of both, the VTX goes on: how long after it is the picture back? Up to 1.9 s it must never have been lost */
    static const double wall[] = { 0.2, 0.5, 1.0, 1.5, 1.9, 2.0, 2.2, 2.5, 3.0, 4.0, 6.0, 9.0 };
    for (int weak = 0; weak < 2; weak++) for (unsigned i = 0; i < sizeof wall / sizeof *wall; i++) {
        char what[130]; begin(&s, 1); s.noise = 17; s.own = 1; go(&s, 12); if (weak) { s.rate = 4; s.rate_since = s.t; go(&s, 1.2); s.rate = 2; s.rate_since = s.t; go(&s, 1.2); }
        s.x.behind = 1; go(&s, wall[i]); const uint64_t t = s.t; s.x.behind = 0; const int pics = s.pics; while (s.pics == pics && s.t - t < 20000000u) go(&s, 0.005);
        const double back = (s.t - t) / 1e6; go(&s, 6);
        snprintf(what, sizeof what, "%.1f s behind something%s: back %.2f s after it", wall[i], weak ? ", weaker and weaker before" : "", back);
        check(what, back < (wall[i] < 1.93 ? 0.02 : wall[i] < 2.6 ? 1.7 : 1.2) && s.on && !s.silences && (s.width == 40 || wall[i] > 8), &s);
    }
    begin(&s, 1); go(&s, 12); s.rate = 2; s.rate_since = s.t - 3000000u; go(&s, 1); for (int i = 0; i < 2; i++) { s.x.behind = 1; go(&s, 3); s.x.behind = 0; go(&s, 6); s.rate = 2; go(&s, 1.5); }
    check("lost twice in a row with a weak signal: 20 MHz the second time", s.width == 20 && s.on && s.w.weak, &s);
    { ml_width w = { 0 }; const char *why; mlw_want(&w, 1); w.step = MLW_AGAIN40; const ml_width_in i = { .now = 9000000, .lost = 1, .here = 1, .bind = 2 }; static sim s2;
      const int go = mlw_step(&w, &i, &why); check("which VTX it is has to be read: 20 MHz at once, and 40 may be asked for again", go == MLW_GO20 && w.step == MLW_AT20 && !w.hold && why[0] == 't', &s2);
      const int then = mlw_step(&w, &i, &why); check("and nothing more is done there", then == MLW_NOTHING && w.step == MLW_AT20, &s2); }
    printf("width: %d right, %d wrong\n", all - bad, bad); return bad != 0;
}
