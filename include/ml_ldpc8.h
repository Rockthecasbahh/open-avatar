/* Moonlight's code words (802.16e, 2,304 bits, rate 1/2; checks 480..575 are odd) on the goggles' own Cortex-A55 cores: layered min-sum in 8 bits, 16 checks at a time.
 * A column is held twice in a row, so a turned one is read without wrapping, and in two copies, one read while the other is written.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_LDPC8_H
#define ML_LDPC8_H
#include <arm_neon.h>
#include <stdint.h>
#include <string.h>
enum { ML8_N = 2304, ML8_K = 1152, ML8_Z = 96, ML8_ROWS = 12, ML8_COLS = 24 };
typedef struct { uint8_t col, turn; } ml8_edge;
#define E(c, t) { c, t }
static const uint8_t ml8_degree[ML8_ROWS] = { 6, 7, 7, 6, 6, 7, 6, 6, 7, 6, 6, 6 };
static const ml8_edge ml8_edges[ML8_ROWS][7] = {
    { E(1,94), E(2,73), E(8,55), E(9,83), E(12,7), E(13,0) }, { E(1,27), E(5,22), E(6,79), E(7,9), E(11,12), E(13,0), E(14,0) },
    { E(3,24), E(4,22), E(5,81), E(7,33), E(11,0), E(14,0), E(15,0) }, { E(0,61), E(2,47), E(8,65), E(9,25), E(15,0), E(16,0) },
    { E(2,39), E(6,84), E(9,41), E(10,72), E(16,0), E(17,0) }, { E(4,46), E(5,40), E(7,82), E(11,79), E(12,0), E(17,0), E(18,0) },
    { E(2,95), E(3,53), E(9,14), E(10,18), E(18,0), E(19,0) }, { E(1,11), E(2,73), E(6,2), E(9,47), E(19,0), E(20,0) },
    { E(0,12), E(4,83), E(5,24), E(7,43), E(11,51), E(20,0), E(21,0) }, { E(5,94), E(7,59), E(10,70), E(11,72), E(21,0), E(22,0) },
    { E(2,7), E(3,65), E(8,39), E(9,49), E(22,0), E(23,0) }, { E(0,43), E(5,66), E(7,41), E(11,26), E(12,7), E(23,0) } };
#undef E
typedef struct { int8_t p[ML8_COLS][2][2 * ML8_Z]; int8_t said[ML8_ROWS][7][ML8_Z]; uint8_t at[ML8_COLS], turned[ML8_COLS]; } __attribute__((aligned(64))) ml8_work;

static inline int ml8_wrong(const ml8_work *w) {              /* any check not met */
    for (int r = 0; r < ML8_ROWS; r++) {
        const int8_t *in[7]; const int deg = ml8_degree[r];
        for (int j = 0; j < deg; j++) { const ml8_edge e = ml8_edges[r][j]; int t = e.turn - w->turned[e.col]; in[j] = w->p[e.col][w->at[e.col]] + (t < 0 ? t + ML8_Z : t); }
        int8x16_t all = vdupq_n_s8(0);
        const int8x16_t odd = vdupq_n_s8(r == 5 ? -1 : 0);
        for (int v = 0; v < ML8_Z; v += 16) {
            int8x16_t x = odd;
            for (int j = 0; j < deg; j++) x = veorq_s8(x, vld1q_s8(in[j] + v));
            all = vorrq_s8(all, x);
        }
        if (vminvq_s8(all) < 0) return 1;
    }
    return 0;
}
static inline __attribute__((always_inline)) void ml8_layer(ml8_work *w, int r, const int deg, const int first) {
    const int8_t *in[7]; int8_t *out[7];
    for (int j = 0; j < deg; j++) {
        const ml8_edge e = ml8_edges[r][j]; int t = e.turn - w->turned[e.col];
        in[j] = w->p[e.col][w->at[e.col]] + (t < 0 ? t + ML8_Z : t);
        w->at[e.col] ^= 1; w->turned[e.col] = e.turn;
        out[j] = w->p[e.col][w->at[e.col]];
    }
    const int8x16_t odd = vdupq_n_s8(r == 5 ? -1 : 0);
    for (int v = 0; v < ML8_Z; v += 16) {
        int8x16_t q[7], a[7], least = vdupq_n_s8(127), next = least, sign = odd;
#pragma clang loop unroll(full)
        for (int j = 0; j < deg; j++) {
            q[j] = first ? vld1q_s8(in[j] + v) : vqsubq_s8(vld1q_s8(in[j] + v), vld1q_s8(w->said[r][j] + v));
            a[j] = vqabsq_s8(q[j]);
            next = vminq_s8(next, vmaxq_s8(least, a[j]));
            least = vminq_s8(least, a[j]);
            sign = veorq_s8(sign, q[j]);
        }
        const int8x16_t l = vsubq_s8(least, vshrq_n_s8(least, 2)), n = vsubq_s8(next, vshrq_n_s8(next, 2));   /* three quarters */
#pragma clang loop unroll(full)
        for (int j = 0; j < deg; j++) {
            const int8x16_t m = vbslq_s8(vceqq_s8(a[j], least), n, l), neg = vshrq_n_s8(veorq_s8(sign, q[j]), 7), s = vsubq_s8(veorq_s8(m, neg), neg), p = vqaddq_s8(q[j], s);
            vst1q_s8(w->said[r][j] + v, s);
            vst1q_s8(out[j] + v, p); vst1q_s8(out[j] + v + ML8_Z, p);
        }
    }
}
/* llr: 2,304 soft values, negative = 1. bits: the 1,152 data bits, one a byte, 0 or 1. Returns passes used, or -1 if the checks are still not met */
static __attribute__((unused)) int ml8_decode(ml8_work *w, const int8_t *llr, int most, uint8_t *bits) {
    for (int c = 0; c < ML8_COLS; c++) { memcpy(w->p[c][0], llr + c * ML8_Z, ML8_Z); memcpy(w->p[c][0] + ML8_Z, llr + c * ML8_Z, ML8_Z); }
    memset(w->at, 0, sizeof w->at); memset(w->turned, 0, sizeof w->turned);
    int n = 0, wrong = ml8_wrong(w);
    if (wrong) memset(w->said, 0, sizeof w->said);
    while (wrong && n < most) {
        n++;
        for (int r = 0; r < ML8_ROWS; r++) if (ml8_degree[r] == 7) ml8_layer(w, r, 7, 0); else ml8_layer(w, r, 6, 0);
        wrong = ml8_wrong(w);
    }
    for (int c = 0; c < ML8_COLS / 2; c++) {
        const int8_t *p = w->p[c][w->at[c]] + (w->turned[c] ? ML8_Z - w->turned[c] : 0);
        for (int v = 0; v < ML8_Z; v += 16) vst1q_u8(bits + c * ML8_Z + v, vshrq_n_u8(vreinterpretq_u8_s8(vld1q_s8(p + v)), 7));
    }
    return wrong ? -1 : n;
}

/* The same with the bits packed, the first of a byte at its top: the checks are then done on whole columns as 96-bit numbers (0.9 us in place of 2.0 on an A55), and the first pass, which
 * nearly every word needs, goes without a check in front of it and without what the checks said before. Returns 1 or more, or -1 */
typedef unsigned __int128 ml8_u96;
static inline ml8_u96 ml8_turned(ml8_u96 x, int t) { return t ? (x << t | x >> (ML8_Z - t)) & (((ml8_u96)1 << ML8_Z) - 1) : x; }
static inline int ml8_packed_wrong(const ml8_work *w, ml8_u96 col[ML8_COLS]) {
    static const uint8_t place[16] = { 128, 64, 32, 16, 8, 4, 2, 1, 128, 64, 32, 16, 8, 4, 2, 1 };
    const uint8x16_t weigh = vld1q_u8(place);
    for (int c = 0; c < ML8_COLS; c++) {
        const int8_t *p = w->p[c][w->at[c]]; uint8x16_t x[6]; uint8_t b[16];
#pragma clang loop unroll(full)
        for (int i = 0; i < 6; i++) x[i] = vandq_u8(vreinterpretq_u8_s8(vshrq_n_s8(vld1q_s8(p + 16 * i), 7)), weigh);
        const uint8x16_t y = vpaddq_u8(vpaddq_u8(x[0], x[1]), vpaddq_u8(x[2], x[3])), z = vpaddq_u8(vpaddq_u8(x[4], x[5]), vpaddq_u8(x[4], x[5]));
        uint64_t hi; uint32_t lo;
        vst1q_u8(b, vpaddq_u8(y, z)); memcpy(&hi, b, 8); memcpy(&lo, b + 8, 4);
        col[c] = (ml8_u96)__builtin_bswap64(hi) << 32 | __builtin_bswap32(lo);
    }
    for (int r = 0; r < ML8_ROWS; r++) {
        ml8_u96 x = r == 5 ? ((ml8_u96)1 << ML8_Z) - 1 : 0;
        for (int j = 0; j < ml8_degree[r]; j++) { const ml8_edge e = ml8_edges[r][j]; const int t = e.turn - w->turned[e.col]; x ^= ml8_turned(col[e.col], t < 0 ? t + ML8_Z : t); }
        if (x) return 1;
    }
    return 0;
}
static __attribute__((unused)) int ml8_decode_packed(ml8_work *w, const int8_t *llr, int most, uint8_t out[ML8_K / 8]) {
    for (int c = 0; c < ML8_COLS; c++) for (int v = 0; v < ML8_Z; v += 16) { const int8x16_t x = vld1q_s8(llr + c * ML8_Z + v); vst1q_s8(w->p[c][0] + v, x); vst1q_s8(w->p[c][0] + ML8_Z + v, x); }
    memset(w->at, 0, sizeof w->at); memset(w->turned, 0, sizeof w->turned);
    for (int r = 0; r < ML8_ROWS; r++) if (ml8_degree[r] == 7) ml8_layer(w, r, 7, 1); else ml8_layer(w, r, 6, 1);
    ml8_u96 col[ML8_COLS];
    int n = 1, wrong;
    while ((wrong = ml8_packed_wrong(w, col)) && n < most) {
        n++;
        for (int r = 0; r < ML8_ROWS; r++) if (ml8_degree[r] == 7) ml8_layer(w, r, 7, 0); else ml8_layer(w, r, 6, 0);
    }
    for (int c = 0; c < ML8_COLS / 2; c++) {
        const ml8_u96 x = ml8_turned(col[c], w->turned[c] ? ML8_Z - w->turned[c] : 0);
        const uint64_t hi = __builtin_bswap64((uint64_t)(x >> 32)); const uint32_t lo = __builtin_bswap32((uint32_t)x);
        memcpy(out + 12 * c, &hi, 8); memcpy(out + 12 * c + 8, &lo, 4);
    }
    return wrong ? -1 : n;
}
/* How many of the 2,304 bits of a word that was just read (`w`, ml8_decode_packed() >= 0) had come wrong: how much there was to spare. (Counting them within the decoder, in every word, was the
 * first form; it cost 3 %. The bitrate's rule needs it slowly, so one word in eight is looked at (1 %), and the decoder stays as it is.) A value of 0 said nothing: it is not counted as wrong but in *blank.
 * A part of the band that is noisy or gone costs little, half of it passed for bits put right, and on the air that kept the bitrate down */
static __attribute__((unused)) int ml8_put_right(const ml8_work *w, const int8_t *llr, int *blank) {
    uint8x16_t n = vdupq_n_u8(0), none = n;
    for (int c = 0; c < ML8_COLS; c++) {
        const int8_t *p = w->p[c][w->at[c]] + (w->turned[c] ? ML8_Z - w->turned[c] : 0);
        for (int v = 0; v < ML8_Z; v += 16) {      /* (144 additions at most: no lane runs over) */
            const int8x16_t x = vld1q_s8(llr + c * ML8_Z + v); const uint8x16_t zero = vceqq_s8(x, vdupq_n_s8(0));
            n = vaddq_u8(n, vshrq_n_u8(vbicq_u8(vreinterpretq_u8_s8(veorq_s8(vld1q_s8(p + v), x)), zero), 7)); none = vaddq_u8(none, vshrq_n_u8(zero, 7));
        }
    }
    *blank += (int)vaddlvq_u8(none);
    return (int)vaddlvq_u8(n);
}
#endif
