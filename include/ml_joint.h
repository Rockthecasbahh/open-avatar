/* ml_joint.h - the antennas' weights against noise that several antennas hear alike: a steady tone, a transmitter that sends on. fpvos_comb_weigh() knows each antenna's
 * noise alone (the diagonal of the quiet row's numbers); what they have in common it cannot take out. Here the whole matrix counts: w = N^-1 h, so that in the sum
 * of the antennas the disturbance cancels. One tone costs one of the four antennas' freedom, no time in the DSP. Whole numbers only, no 64-bit division (the radio core has none).
 * Header only, no radio code. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_JOINT_H
#define ML_JOINT_H
#include <stdint.h>
#include "fpvos_combine.h"
#define MLJ_Q 28
#ifdef __clang__
#define MLJ_SMALL __attribute__((noinline, minsize))   /* (the radio core's fast memory is nearly full) */
#else
#define MLJ_SMALL __attribute__((noinline, unused))
#endif
/* x -= l y, l with MLJ_Q bits behind the point */
static MLJ_SMALL void mlj_less(int64_t x[2], int64_t l0, int64_t l1, const int64_t y[2]) {
    const int64_t y0 = y[0], y1 = y[1];
    x[0] -= (l0 * y0 - l1 * y1) >> MLJ_Q;
    x[1] -= (l0 * y1 + l1 * y0) >> MLJ_Q;
}
/* N t = t for the quiet row's N (n x n, Hermitian), by elimination; N is scaled so that its largest power has MLJ_Q bits. off: antennas left out. 0: no */
static MLJ_SMALL int mlj_solve(const fpvos_comb_cov *q, uint32_t n, uint32_t off, int64_t t[FPVOS_COMB_MAX][2]) {
    int64_t a[FPVOS_COMB_MAX][FPVOS_COMB_MAX][2];
    int32_t most = FPVOS_COMB_FLOOR; uint32_t up = 0u;
    for (uint32_t i = 0u; i < n; i++) if (!(off >> i & 1u) && q->p[i] > most) most = q->p[i];
    while (most < 1 << (MLJ_Q - 1)) { most *= 2; up++; }
    for (uint32_t i = 0u, k = 0u; i < n; i++) {
        const int out = (int)(off >> i & 1u);
        a[i][i][0] = (int64_t)(out ? most >> up : q->p[i] > FPVOS_COMB_FLOOR ? q->p[i] : FPVOS_COMB_FLOOR) * (1 << up); a[i][i][1] = 0;
        a[i][i][0] += a[i][i][0] >> 7;           /* (a little more on the diagonal: the numbers are of 1408 samples) */
        if (out) t[i][0] = t[i][1] = 0;
        for (uint32_t j = i + 1u; j < n; j++, k++) {
            const int no = out || (off >> j & 1u);
            a[i][j][0] = no ? 0 : (int64_t)q->x[k][0] * (1 << up); a[i][j][1] = no ? 0 : (int64_t)q->x[k][1] * (1 << up);
        }
    }
    uint32_t r[FPVOS_COMB_MAX], s[FPVOS_COMB_MAX];   /* 1 / pivot = r / 2^(30 + s) */
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t p = a[i][i][0] > 1 ? (uint32_t)a[i][i][0] : 1u, z = 0u;
        while (p >= 1u << 16) { p = (p + 1u) >> 1; z++; }
        r[i] = (1u << 30) / p; s[i] = z;
        for (uint32_t j = i + 1u; j < n; j++) {  /* l = conj(a_ij) / a_ii; row j -= l row i */
            int64_t l0 = a[i][j][0] * r[i], l1 = -a[i][j][1] * r[i];     /* < 2^60 */
            for (uint32_t b = 0u; b < s[i]; b++) l0 >>= 1, l1 >>= 1;     /* Q30 */
            l0 >>= 2; l1 >>= 2;                                          /* Q28 */
            for (uint32_t m = j; m < n; m++) mlj_less(a[j][m], l0, l1, a[i][m]);
            mlj_less(t[j], l0, l1, t[i]);                                /* (t < 2^31) */
        }
        a[i][i][1] = 0;
        const int64_t least = (int64_t)1 << (MLJ_Q - 16);
        for (uint32_t j = i + 1u; j < n; j++) if (a[j][j][0] < least) a[j][j][0] = least;     /* never below -48 dB of the loudest */
    }
    for (uint32_t i = n; i-- > 0u;) {
        for (uint32_t j = i + 1u; j < n; j++) mlj_less(t[i], a[i][j][0], a[i][j][1], t[j]);   /* x is in units of 2^-MLJ_Q of the loudest power */
        int64_t x0 = t[i][0], x1 = t[i][1];
        /* times 2^28 / pivot: at most 2^16 */
        x0 *= r[i]; x1 *= r[i];                  /* |x| < 2^32, r < 2^16 above p = 2^15 */
        x0 >>= 2; x1 >>= 2;
        for (uint32_t b = 0u; b < s[i]; b++) x0 >>= 1, x1 >>= 1;
        t[i][0] = x0; t[i][1] = x1;
    }
    return 1;
}
/* as fpvos_comb_weigh(c, r, 3), a burst's start, but with all of the quiet row's numbers. 0: nothing found, c->w is as it was */
static MLJ_SMALL int mlj_weigh(fpvos_comb *c, const fpvos_comb_cov *r) {
    const uint32_t n = c->n, np = n * (n - 1u) / 2u;
    const fpvos_comb_cov *q = &c->quiet[c->least[1] < c->least[0]];
    if (c->least[0] == INT64_MAX && c->least[1] == INT64_MAX) return 0;
    c->excl = fpvos_comb_clip_mask(c->excl, r, n, 1);
    fpvos_comb_cov s; uint32_t all = 0u, top = 0u; int32_t best = 0; int32_t v[FPVOS_COMB_MAX][2]; int64_t t[FPVOS_COMB_MAX][2];
    for (uint32_t i = 0u; i < n; i++) {
        s.p[i] = !(c->excl >> i & 1u) && r->p[i] > q->p[i] ? (r->p[i] - q->p[i]) / 2 : 0; all |= (uint32_t)s.p[i];
        int32_t a = s.p[i], b = q->p[i] > FPVOS_COMB_FLOOR ? q->p[i] : FPVOS_COMB_FLOOR;
        while (a >= 1 << 20) a >>= 1, b >>= 1;
        const int32_t snr = (a << 10) / (b ? b : 1); if (a && snr >= best) best = snr + 1, top = i;
    }
    if (!best) return 0;
    for (uint32_t k = 0u, i = 0u; i < n; i++) for (uint32_t j = i + 1u; j < n; j++, k++) for (uint32_t p = 0u; p < 2u; p++) {
        const int32_t d = (c->excl >> i & 1u) || (c->excl >> j & 1u) ? 0 : r->x[k][p] / 2 - q->x[k][p] / 2; s.x[k][p] = d; all |= (uint32_t)(d < 0 ? -d : d);
    }
    for (; all >= 1u << 17; all >>= 1) { for (uint32_t i = 0u; i < n; i++) s.p[i] >>= 1; for (uint32_t k = 0u; k < np; k++) s.x[k][0] >>= 1, s.x[k][1] >>= 1; }
    for (uint32_t i = 0u; i < n; i++) v[i][0] = i == top ? 1 << 13 : 0, v[i][1] = 0;
    for (int k = 0; k < 4; k++) {
        int32_t g[FPVOS_COMB_MAX][2];
        fpvos_comb_times_n(&s, n, (const int32_t (*)[2])v, t);
        if (!fpvos_comb_norm_n(t, g, n)) return 0;
        for (uint32_t i = 0u; i < n; i++) t[i][0] = (int64_t)g[i][0] * (1 << 12), t[i][1] = (int64_t)g[i][1] * (1 << 12);
        if (!mlj_solve(q, n, c->excl, t) || !fpvos_comb_norm_n(t, v, n)) return 0;
    }
    int32_t u[FPVOS_COMB_MAX][2];
    for (uint32_t i = 0u; i < n; i++) u[i][0] = v[i][0], u[i][1] = -v[i][1];
    const int32_t size = fpvos_comb_size_n((const int32_t (*)[2])u, n);
    if (!size) return 0;
    for (uint32_t i = 0u; i < 2u * n; i++) c->w[i >> 1][i & 1u] = u[i >> 1][i & 1u] * FPVOS_COMB_FIRST / size;
    return 1;
}
#endif
