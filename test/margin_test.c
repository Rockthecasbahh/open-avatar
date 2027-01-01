/* The bitrate rule (ml_margin.h): a step up beside a router, none at a signal too weak or with too much to put right, and down when it gets hard. SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdio.h>
#include "ml_margin.h"
static int bad;
static void must(const char *what, int ok) { printf("  %-78s %s\n", what, ok ? "right" : "WRONG"); bad += !ok; }
/* cycles until it asks for another rate (0: never in `n`); every `each`/10 cycles one bank is hit: lost, or read with many bits put right */
static int until(ml_margin *m, int n, float db, float put, int each) {
    const int was = m->now;
    for (int i = 1; i <= n; i++) {
        const int hit = each && i * 10 % each < 10, lost = hit && i % 5 == 0;
        const mlm_in in = { lost ? 3 : 4, lost ? 3.75f : hit ? 1.25f : 1.05f, 1.0f, hit && !lost ? 15 + put : put, 0, db };
        if (mlm_cycle(m, &in) != was) return i;
    }
    return 0;
}
static ml_margin at(int mod) { ml_margin m; mlm_want(&m, 6); m.now = mod; m.settle = MLM_SETTLE; return m; }
int main(void) {
    ml_margin m = at(2); int n = until(&m, 1000, 19.5f, 0, 0);
    printf("  (up after %d cycles without a router)\n", n); must("QPSK at 19.5 dB, nothing to put right: 16-QAM within half a second", n && n <= 70 && m.now == 4);
    m = at(2); n = until(&m, 1000, 19.5f, 0, 143); printf("  (up after %d cycles beside one)\n", n); must("the same beside a router's call every 102.4 ms", n && n <= 70 && m.now == 4);
    m = at(2); n = until(&m, 1000, 22, 0, 83); printf("  (up after %d cycles)\n", n); must("one cycle in eight disturbed, as live, at 22 dB: 16-QAM within half a second", n && n <= 70 && m.now == 4);
    m = at(2); must("QPSK at 18 dB: no step up in 7 s", !until(&m, 1000, 18, 0, 143));
    m = at(2); must("QPSK with 3 bits a word to put right: no step up in 7 s", !until(&m, 1000, 22, 3, 143));
    m = at(2); must("a packet in every second cycle: no step up in 7 s", !until(&m, 1000, 22, 0, 20));
    m = at(4); must("16-QAM at 20 dB: no step up to 64-QAM in 7 s, and none down for the router's call", !until(&m, 1000, 20, .5f, 143));
    m = at(4); n = until(&m, 1000, 26, .5f, 143); must("16-QAM at 26 dB: 64-QAM within half a second", n && n <= 70 && m.now == 6);
    m = at(6); (void)until(&m, 50, 26, 1, 0); int to = 6, i = 0; for (; i < 20 && to == 6; i++) { const mlm_in in = { 4, 1.5f + .5f * (float)i, 1.5f + .5f * (float)i, 2, 0, 20 }; to = mlm_cycle(&m, &in); }
    printf("  (down after %d cycles)\n", i); must("64-QAM getting harder by half a pass a cycle: down before the sixth", to < 6 && i <= 6);
    m = at(6); (void)until(&m, 50, 26, 1, 0); for (i = 0, to = 6; i < 9 && to == 6; i++) { const mlm_in in = { 0, 12, 12, -1, 0, 10 }; to = mlm_cycle(&m, &in); }
    must("nothing read at all: QPSK within three cycles", to == 2 && i <= 3);
    printf(bad ? "margin: %d WRONG\n" : "margin: all right\n", bad); return bad != 0;
}
