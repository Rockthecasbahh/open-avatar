/* ml_follow.h against a simulated VTX: it keeps time by our calls while it hears them, by its own clock (up to 3 ppm off) without; linked it hears only calls within a window. The radio core's search for its
 * place is the one of ap_fpvos.c (ml_edges_end()). SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "ml_follow.h"
static double noise(double s) { double x = 0; for (int i = 0; i < 12; i++) x += rand() / (double)RAND_MAX; return (x - 6) * s; }
typedef struct { int linked, heard, moves, moved, told; double at; uint64_t dropped, called; } result;
/* gap: something in the way from 3 s on for so long; ppm: the VTX's clock then; window: samples; use: our rule is used; speed: m/s; lost: in so many of 100 cycles nothing is read */
static result run(double gap, double ppm, double window, int use, double speed, int lost, double secs) {
    ml_follow f; mlf_new(&f);
    result r = { .linked = 1 };
    const double cycle = 6968.8;                 /* us */
    double call = 0, vtx = 0, place = 0, err = 0; int errs = 0, gone = 0; uint64_t heard = 1000000, right = 0;
    for (int k = 0; k * cycle < secs * 1e6; k++) {
        const uint64_t now = 1000000 + (uint64_t)(k * cycle); const double t = k * cycle / 1e6, way = 65 + .3 * speed * t;
        const int away = t >= 3 && t < 3 + gap;
        if (r.linked) {
            if (!away && fabs(vtx - call) <= (t < 3 ? 400 : window)) { vtx += (call - vtx) / 4; heard = now; }
            else vtx += ppm * cycle * 1e-6 * 44.8;
            if (now - heard > 2000000u) { r.linked = 0; r.dropped = now; }
        }
        const double is = way + vtx - call;      /* where its rows are against our cycle */
        const int ok = r.linked && !away && rand() % 100 >= lost && fabs(is - place) < 300;
        if (r.linked && !away) {                 /* the radio core */
            double late = (place - is) * 16 + noise(48); const double most = 22 * 16 + 60;
            late = late > most ? most : late < -most ? -most : late;
            err += (late - err) / 4;
            if (++errs >= 8) { errs = 0; if (fabs(err) > 22 * 16) { place += err > 0 ? -48 : 48; err = 0; } else if (fabs(err) > 6 * 16) { place -= err / 16; err = 0; } }
        }
        if (ok) right = now;
        gone = r.linked && !away ? 0 : gone + 1;     /* (its rows stand out, read or not: ml_heard.h) */
        const int by = mlf_cycle(&f, ok, 1, place, err / 16, now);
        if (by && use) { call += by; place -= by; r.moves++; r.moved += by; }
        else if (by) { f.by = f.moved = 0; f.last = place; }
        if (!r.called && mlf_dropped(&f, right, gone, now)) { r.called = now; r.told = r.linked ? -1 : 1; }
        r.heard |= f.heard;
    }
    r.at = vtx - call;
    return r;
}
int main(void) {
    int bad = 0, n = 0, kept[2] = { 0, 0 }, all = 0, soon = 0, gone = 0, wrongly = 0; double worst = 0, clean = 0;
#define IS(x, ...) do { n++; if (!(x)) { bad++; if (bad < 12) { printf("WRONG: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
    srand(1);
    for (double gap = .3; gap < 1.55; gap += .1) for (double ppm = -3; ppm <= 3.01; ppm += .5) for (int l = 0; l <= 40; l += 20) {
        all++;
        for (int w = 0; w < 2; w++) {
            const result r = run(gap, ppm, 40, w, 0, l, 12);
            kept[w] += r.linked;
            if (w && gap < 1.35) IS(r.linked, "gap %.1f s, %.1f ppm, %d of 100 lost: the link went (moved %d times, %d)", gap, ppm, l, r.moves, r.moved);
            if (!r.linked) { gone++; if (r.told == 1) { const double d = (double)(r.called - r.dropped) / 1e6; soon++; if (d > worst) worst = d; if (!l && d > clean) clean = d; } }
            wrongly += r.told < 0;
        }
    }
    printf("a window of 40 samples, gaps 0.3 to 1.5 s, up to 3 ppm: still linked after it %d of %d without following, %d of %d with it\n", kept[0], all, kept[1], all);
    IS(soon >= gone * 9 / 10, "links that went: %d, noticed at once %d", gone, soon); IS(worst < .1 && clean < .04, "noticed only %.2f s after it went, %.2f with nothing else lost", worst, clean); IS(wrongly == 0, "called although it was linked: %d", wrongly);
    printf("links that went: %d, noticed %d, %.2f s after it at most (%.2f with nothing else lost); called while it was linked: %d\n", gone, soon, worst, clean, wrongly);
    int deaf = 0, seen = 0, late = 0;
    for (double gap = .3; gap < 1.55; gap += .1) for (double ppm = -3; ppm <= 3.01; ppm += 1.5) for (int l = 0; l <= 40; l += 20) {
        const result r = run(gap, ppm, -1, 1, 0, l, 12);
        deaf++; seen += r.told == 1 && !r.heard; late += r.told == 1 && r.called - r.dropped > 200000u;
    }
    printf("a VTX that hears nothing any more whatever we do: %d, noticed as soon as it went %d, more than 0.2 s late %d\n", deaf, seen, late);
    IS(seen >= deaf * 95 / 100 && !late, "a deaf VTX: %d of %d noticed", seen, deaf);
    for (int l = 0; l <= 60; l += 20) { const result r = run(0, 0, 40, 1, 0, l, 60); IS(r.linked && !r.moves, "nothing in the way, %d of 100 lost: moved %d times", l, r.moves); }
    for (double v = -60; v <= 60; v += 30) { const result r = run(1, 1, 400, 1, v, 0, 30); IS(r.linked && abs(r.moved) < 200, "at %.0f m/s: moved by %d", v, r.moved); printf("at %+.0f m/s, 1 s in the way, it hears us all along: moved by %+d in %d, %s\n", v, r.moved, r.moves, r.heard ? "seen that it hears us" : "no need"); }
    for (double g = .3; g < 1.6; g += .3) { const result r = run(g, 0, 40, 1, 0, 0, 12); IS(r.linked && abs(r.moved) <= 26, "no drift, gap %.1f: moved by %d", g, r.moved); }
    /* a deaf VTX being looked for: its rows run away by its own clock and jump to calls it hears; the radio core follows by 48 every eighth cycle, up to 400 */
    for (int v = -300; v <= 300; v += 100) for (int jump = 0; jump <= 44; jump += 44) for (int seen = 0; seen < 2; seen++) {
        mlf_search k; mlf_seek(&k, 205); double rows = 205, place = 205, most = 0; int moved = 0, wait = 0, by = 0;
        for (int c = 0; c < 430; c++) {
            if (wait && !--wait) { rows -= by; place -= by; moved += by; }
            rows += v * .006969; if (jump && c % 40 == 20) rows += c % 80 == 20 ? jump : -jump;
            if (c % 8 == 0) { double d = rows - place; place += d > 48 ? 48 : d < -48 ? -48 : d; if (place > 400) place = 400; if (place < -400) place = -400; }
            const int g = mlf_seeking(&k, seen ? 1 : c % 3 != 0 || 1, place, 0); if (g) { by = g; wait = 2; }
            if (fabs(rows - 205) > most) most = fabs(rows - 205);
        }
        IS(most < 110, "deaf, %d samples a second, jumps of %d: up to %.0f samples from their place", v, jump, most); IS(abs(v) < 100 || moved * v > 0, "moved by %d at %d", moved, v);
    }
    { mlf_search k; mlf_seek(&k, 60); int m = 0; for (int c = 0; c < 300; c++) m |= mlf_seeking(&k, 0, 400, 0) != 0; IS(!m, "moved though its rows do not stand out"); }
    printf("%d of %d right\n", n - bad, n);
    return bad != 0;
}
