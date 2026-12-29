/* ml_offset.h - an antenna's own constant offset in a burst. It jumps by some 20 steps of the converter from cycle to cycle, on antennas 0 and 1, each time we
 * have sent (recordings of 2026-12-29), so the quiet row behind the burst before says where it was, not where it is: up to 30 of a bank's 64 passes went
 * there. The burst's own first rows say it roughly: their mean also holds a tone's share of the signal. It goes back and forth between few places, and the
 * quiet rows before say those exactly: the one the first rows point at is taken, or, if there is none, what they say. Header only, no radio code.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_OFFSET_H
#define ML_OFFSET_H
#include <stdint.h>
enum { MLO_AXES = 8, MLO_KEPT = 8, MLO_TONES = 1728 };
typedef struct { int32_t was[MLO_KEPT][MLO_AXES]; uint32_t n; } ml_offset;      /* sums over a row's samples: I, Q of each antenna */
static inline uint32_t mlo_root(uint32_t v) { uint32_t r = 0u, b = 1u << 30; while (b > v) b >>= 2; while (b) { if (v >= r + b) { v -= r + b; r = (r >> 1) + b; } else r >>= 1; b >>= 2; } return r; }
static inline uint32_t mlo_off(int32_t a, int32_t b) { return a > b ? (uint32_t)(a - b) : (uint32_t)(b - a); }
/* after a quiet row */
static inline void mlo_keep(ml_offset *o, const int32_t *sum, uint32_t axes) { for (uint32_t i = 0u; i < axes && i < MLO_AXES; i++) o->was[o->n % MLO_KEPT][i] = sum[i]; o->n++; }
/* One antenna's I or Q: sum: of the burst's first `rows` rows, `taken` samples of each; power: their mean of I^2 + Q^2 without the offset. -> the offset, as the
 * sum of one row */
static inline int32_t mlo_say(const ml_offset *o, uint32_t axis, int32_t sum, uint32_t power, uint32_t rows, uint32_t taken) {
    sum /= (int32_t)rows;
    const uint32_t far = taken * (mlo_root((power << 4) / (2u * MLO_TONES / 9u)) + 4u) / 6u;    /* twice the first rows' own error (a tone's share of an axis), best on the recordings */
    const uint32_t n = o->n < MLO_KEPT ? o->n : MLO_KEPT;
    uint32_t best = 0xffffffffu; int32_t at = 0;
    for (uint32_t k = 0u; k < n; k++) { const uint32_t d = mlo_off(o->was[k][axis], sum); if (d < best) { best = d; at = o->was[k][axis]; } }
    if (best > far) return sum;
    int32_t all = 0, m = 0;                                                     /* the mean of those at that place */
    for (uint32_t k = 0u; k < n; k++) if (mlo_off(o->was[k][axis], at) <= 5u * taken) { all += (o->was[k][axis] - at) / 8; m++; }
    return at + all / m * 8;
}
#endif
