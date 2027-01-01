/* ml_joint.h: a tone that four antennas hear alike is gone from their sum; without one the weights are as good as fpvos_comb_weigh()'s; nothing breaks at the ends. SPDX-License-Identifier: AGPL-3.0-or-later */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "ml_weigh.h"
#include "ml_joint.h"
typedef double complex C; enum { N = 1408 };
static double u01(void) { return (rand() + .5) / (RAND_MAX + 1.0); }
static C cn(void) { const double r = sqrt(-log(u01())), a = 2 * M_PI * u01(); return r * cexp(I * a); }
static void cov(C x[4][N], fpvos_comb_cov *o) { for (int i = 0, k = 0; i < 4; i++) { double p = 0; for (int s = 0; s < N; s++) p += creal(x[i][s] * conj(x[i][s])); o->p[i] = (int32_t)fmin(p / 16, 2e9); o->clip[i] = 0;
    for (int j = i + 1; j < 4; j++, k++) { C c = 0; for (int s = 0; s < N; s++) c += x[i][s] * conj(x[j][s]); o->x[k][0] = (int32_t)(creal(c) / 16); o->x[k][1] = (int32_t)(cimag(c) / 16); } } }
int main(void) {
    int wrong = 0;
    for (int tone = 0; tone < 2; tone++) { double old = 0, neu = 0; int worse = 0; const int M = 300;
        for (int m = 0; m < M; m++) { static C r[4][N], q[4][N]; C h[4], t[4]; const double ps = 90000, pn = 900, pt = tone ? 90000 : 0; double v[2];
            for (int i = 0; i < 4; i++) h[i] = cn(), t[i] = cn();
            for (int s = 0; s < N; s++) { const C g = sqrt(ps) * cn(), w = sqrt(pt) * cexp(I * 1.1 * s); for (int i = 0; i < 4; i++) { r[i][s] = h[i] * g + t[i] * w + sqrt(pn) * cn(); q[i][s] = t[i] * w * I + sqrt(pn) * cn(); } }
            fpvos_comb_cov R, Q; cov(r, &R); cov(q, &Q);
            for (int k = 0; k < 2; k++) { fpvos_comb c; fpvos_comb_init_n(&c, 4, 0); c.least[0] = 1; c.quiet[0] = Q; mlw_noise(k ? MLW_FLOOR : MLW_BURST, &R, &c.quiet[0], 4);
                if (k) { if (!mlj_weigh(&c, &R)) wrong++; } else fpvos_comb_weigh(&c, &R, 3);
                C a = 0, b = 0; double e = 0; for (int i = 0; i < 4; i++) { const C w = c.w[i][0] + I * c.w[i][1]; a += w * h[i]; b += w * t[i]; e += creal(w * conj(w)); if (abs(c.w[i][0]) > 32767 || abs(c.w[i][1]) > 32767) wrong++; }
                v[k] = 10 * log10(ps * pow(cabs(a), 2) / (pt * pow(cabs(b), 2) + pn * e)); }
            old += v[0] / M; neu += v[1] / M; worse += v[1] < v[0] - 1.5; }
        printf("%s: %.1f -> %.1f dB, clearly worse %d of %d\n", tone ? "a tone as strong as the signal" : "no tone", old, neu, worse, M);
        if (neu < old + (tone ? 10 : -.2) || worse > M / 50) wrong++; }
    /* the ends: nothing at all, one antenna alone, the largest numbers, antennas that hear exactly the same */
    for (int k = 0; k < 5; k++) { fpvos_comb_cov R = { .p = { 0 } }, Q = { .p = { 0 } }; fpvos_comb c; fpvos_comb_init_n(&c, 4, 0); c.least[0] = 1;
        if (k == 1) R.p[2] = 100000; if (k >= 2) for (int i = 0; i < 4; i++) { R.p[i] = k == 2 ? 2000000000 : 300000; Q.p[i] = k == 3 ? 290000 : k == 4 ? 300000 : 1000000000; }
        if (k >= 3) for (int i = 0; i < 6; i++) { R.x[i][0] = k == 3 ? 299000 : 300000; Q.x[i][0] = k == 3 ? 290000 : 300000; }
        c.quiet[0] = Q; const int got = mlj_weigh(&c, &R); int big = 0; for (int i = 0; i < 4; i++) big |= abs(c.w[i][0]) > 32767 || abs(c.w[i][1]) > 32767; wrong += big; printf("end %d: %d, weights %d %d %d %d\n", k, got, c.w[0][0], c.w[1][0], c.w[2][0], c.w[3][0]); }
    printf("ml_joint_test: %d wrong\n", wrong); return wrong != 0;
}
