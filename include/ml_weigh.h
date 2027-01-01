/* ml_weigh.h - how much noise the antennas' weights count with. fpvos_comb_weigh() goes by the quiet row between two bursts alone: an antenna that is quiet there
 * gets nearly all the weight, also when what it brings in the burst is not clean (its receiver driven too far, somebody else's packet, another gain than it says).
 * So the burst's own first row has a say: a share of an antenna's signal always counts as noise, and what does not go together with the other antennas may.
 * Header only, no radio code. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_WEIGH_H
#define ML_WEIGH_H
#include <stdint.h>
#include "fpvos_combine.h"
enum { MLW_QUIET, MLW_FLOOR, MLW_EVEN, MLW_BURST, MLW_TURNS, MLW_JOINT, MLW_AB };   /* the quiet row alone; -21 dB of the signal more; -9 dB: nearly alike; and what the others do not hear; by turns, a burst each; all four together against what they hear alike (ml_joint.h); BURST and JOINT by turns */
static inline uint32_t mlw_root(uint32_t v) { uint32_t r = 0u, b = 1u << 30; while (b > v) b >>= 2; while (b) { if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; } return r; }
/* r: the burst's first row; q: the quiet row, its powers are raised */
#ifdef __clang__
#define MLW_SMALL __attribute__((noinline, minsize, unused))   /* once a burst; the radio core's fast memory is nearly full */
#else
#define MLW_SMALL __attribute__((noinline, unused))
#endif
static MLW_SMALL void mlw_noise(uint32_t how, const fpvos_comb_cov *r, fpvos_comb_cov *q, uint32_t n) {
    if (how == MLW_QUIET || how >= MLW_TURNS) return;
    for (uint32_t i = 0u; i < n; i++) q->p[i] += r->p[i] >> (how == MLW_EVEN ? 3 : 7);
    if (how != MLW_BURST || n != 4u) return;
    uint32_t all = 1u, s = 0u, m[4][4];
    for (uint32_t i = 0u; i < 4u; i++) all |= (uint32_t)r->p[i];
    while (all >> s >= 1u << 15) s++;
    for (uint32_t i = 0u, k = 0u; i < 4u; i++) for (uint32_t j = i + 1u; j < 4u; j++, k++) {
        const int32_t re = r->x[k][0] / (1 << s), im = r->x[k][1] / (1 << s);
        m[i][j] = m[j][i] = mlw_root((uint32_t)(re * re) + (uint32_t)(im * im));
    }
    for (uint32_t i = 0u; i < 4u; i++) {        /* the signal in antenna i: |ij| |ik| / |jk|, the most of the three pairs */
        uint32_t most = 0u;
        for (uint32_t j = 0u; j < 4u; j++) for (uint32_t k = j + 1u; k < 4u; k++) {
            if (j == i || k == i || !m[j][k]) continue;
            const uint32_t v = m[i][j] * m[i][k] / m[j][k]; if (v > most) most = v;
        }
        const uint32_t p = (uint32_t)r->p[i] >> s, rest = p > most ? (p - most) << s : 0u;
        if ((int32_t)rest > q->p[i]) q->p[i] = (int32_t)rest;
    }
}
#endif
