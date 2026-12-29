/* Checks the goggles' burst builder and link machine (include/ml_burst.h, ml_link.h) against dsp/moonlight/ml_burst_ref.py.
 * ml_burst_test TABLES.bin REF.bin. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_burst.h"
#include "ml_link.h"
#include <time.h>
static mlb_tables T; static mlb_cf ref[MLB_LEN], our[MLB_LEN];
int main(int c, char **v) {
    if (c < 3 || mlb_load(&T, v[1])) { fprintf(stderr, "tables?\n"); return 2; }
    FILE *f = fopen(v[2], "rb"); if (!f) return 2;
    mll_vrx m; static const uint8_t own[7] = { 0x80, 0x06, 0x02, 0x19, 0x02, 0x12, 0x34 }, set[3] = { 0xab, 0xbf, 0x41 }, q[2] = { 0xa0, 0x69 }, vtx[4] = { 0x19, 0x02, 0xab, 0xcd };
    mll_init(&m, own, set, q);
    int n = 0, msg_bad = 0, kind_bad = 0; double worst = 0, pw = 0, clk = 0;
    for (;; n++) {
        int32_t kind; uint8_t rm[36], om[36];
        if (fread(&kind, 4, 1, f) != 1 || fread(rm, 36, 1, f) != 1 || fread(ref, sizeof ref, 1, f) != 1) break;
        if (n == 20) mll_heard(&m, vtx);
        int k = mll_next(&m, 1000000u + 7163u * (uint32_t)n, om);
        msg_bad += memcmp(rm, om, 36) != 0; kind_bad += k != kind;
        clock_t t0 = clock(); mlb_build(&T, om, k, our); clk += (double)(clock() - t0) / CLOCKS_PER_SEC;
        for (int i = 0; i < MLB_LEN; i++) { double dr = our[i].re - ref[i].re, di = our[i].im - ref[i].im, e = dr * dr + di * di;
            if (e > worst) worst = e; pw += ref[i].re * ref[i].re + ref[i].im * ref[i].im; }
    }
    pw /= (double)n * MLB_LEN;
    printf("%d cycles: messages differ %d, layout differs %d; samples worst %.1f dB below the mean power; %.0f us a burst (this PC)\n",
           n, msg_bad, kind_bad, 10 * log10(worst / pw), clk / n * 1e6);
    return msg_bad || kind_bad || worst / pw > 1e-8; }
