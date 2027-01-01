/* ml_part: what each part of the band is worth in each pair of rows of a Moonlight bank at 40 MHz, found from its soft values alone (the words of ml_burst4w.bin), and the values made that much smaller.
 *
 * A Wi-Fi packet of a neighbour lies on a part of our 40 MHz for some rows. The DSP gave such a pair of rows one scale and muted all of it: tones nobody had touched were lost with the others. Now it
 * gives every pair of a burst the same scale (ml_bank.c mb_steady()) and mutes nothing, and here pieces of MLPT_TONES tones of a pair are weighed against each other.
 *   Of an axis the DSP sends w and -(|w| - b): so b, the gain, is known with each tone, and with it where a clean tone has to lie: the distance from there is the noise, b the signal.
 *   Two rules: (1) signal over noise, averaged with the neighbours in frequency: nothing below `lo`, all above `hi`. (2) much louder than the same piece mostly is: a packet lies on the pilots too.
 *   Only what the pieces are worth against each other counts, and the less the whole bank is worth, the less of it: a signal that is weak everywhere is left as it is (it lost up to 1 dB otherwise).
 * Simulated with recorded packets and the real decoder (2027-01-01), a packet of 0.6 ms, words lost: QPSK 92 % before, 0 now; 16-QAM 92, 52; 64-QAM 82, 28 (signal 12 dB stronger).
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_PART_H
#define ML_PART_H
#include <arm_neon.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

enum { MLPT_ROWS = 24, MLPT_PAIRS = 12, MLPT_TONES = 96, MLPT_PIECES = 16, MLPT_ALL = 64 };
typedef struct {
    float   s[MLPT_ROWS][MLPT_PIECES], n[MLPT_ROWS][MLPT_PIECES], b[MLPT_ROWS][MLPT_PIECES];    /* signal, noise, mean gain */
    uint8_t much[MLPT_PAIRS][MLPT_PIECES];  /* what it is worth, of MLPT_ALL */
    int     measured;                       /* (for the threads: pieces of this step that are through) */
} mlpt_bank;

/* A row's pieces measured. Distances in 1/128 of the values' step: clean tones lie at 1.146 b (QPSK), 0.512 b x 1, 3 (16-QAM), b / 4 x 1, 3, 5, 7 (64-QAM) */
static inline void mlpt_measure(mlpt_bank *t, int r, const uint32_t *row, int mod) {
    const int16x8_t unit = vdupq_n_s16(mod == 2 ? 147 : mod == 4 ? 66 : 32), mid = vdupq_n_s16(16); const uint16x8_t five = vdupq_n_u16(31);
    const float power = mod == 2 ? 1 : mod == 4 ? 5 : 21;
    for (int p = 0; p < MLPT_PIECES; p++) {
        int32x4_t s = vdupq_n_s32(0), n = vdupq_n_s32(0), g = vdupq_n_s32(0);
        for (const uint32_t *x = row + MLPT_TONES * p, *const end = x + MLPT_TONES; x < end; x += 4) {
            const uint16x8_t v = vreinterpretq_u16_u32(vld1q_u32(x));
            const int16x8_t w = vabsq_s16(vsubq_s16(vreinterpretq_s16_u16(vandq_u16(v, five)), mid));
            const int16x8_t b = vaddq_s16(w, vsubq_s16(vreinterpretq_s16_u16(vandq_u16(vshrq_n_u16(v, 5), five)), mid));
            const int16x8_t a = vmulq_s16(b, unit);
            int16x8_t e = vshlq_n_s16(w, 7);
            if (mod == 6) e = vabsq_s16(vsubq_s16(e, vshlq_n_s16(a, 2)));
            if (mod >= 4) e = vabsq_s16(vsubq_s16(e, vshlq_n_s16(a, 1)));
            e = vsubq_s16(e, a);
            s = vmlal_s16(vmlal_s16(s, vget_low_s16(a), vget_low_s16(a)), vget_high_s16(a), vget_high_s16(a));
            n = vmlal_s16(vmlal_s16(n, vget_low_s16(e), vget_low_s16(e)), vget_high_s16(e), vget_high_s16(e));
            g = vpadalq_s16(g, b);
        }
        t->s[r][p] = power * (float)vaddlvq_s32(s); t->n[r][p] = (float)vaddlvq_s32(n); t->b[r][p] = (float)vaddvq_s32(g) / (2 * MLPT_TONES);
    }
}

static inline void mlpt_sort(float *v, int n) { for (int i = 1; i < n; i++) { const float x = v[i]; int j = i; for (; j && v[j - 1] > x; j--) v[j] = v[j - 1]; v[j] = x; } }

/* All rows measured: what the pieces are worth. `have`: the pairs that came. Returns how many pieces (of 24 x 16) count less */
static inline int mlpt_judge(mlpt_bank *t, uint32_t have, int mod) {
    static const float k_lo[4] = { 0, 1.70f, 5.01f, 25.1f }, k_hi[4] = { 0, 3.98f, 12.9f, 63.1f };     /* 2.3 .. 6 dB, 7 .. 11.1, 14 .. 18, as measured here */
    const float lo = k_lo[mod / 2], hi = k_hi[mod / 2];
    float ref[MLPT_PIECES], f[MLPT_PAIRS][MLPT_PIECES], v[MLPT_PAIRS * MLPT_PIECES], mean = 0, up[MLPT_PAIRS][MLPT_PIECES];
    int k = 0, less = 0;
    memset(t->much, MLPT_ALL, sizeof t->much);
    if (!(have & 0xfffu)) return 0;
    for (int p = 0; p < MLPT_PIECES; p++) {         /* its usual gain: a third of its rows have less */
        int c = 0;
        for (int r = 0; r < MLPT_ROWS; r++) if (have >> r / 2 & 1u) v[c++] = t->b[r][p];
        mlpt_sort(v, c);
        ref[p] = v[c / 3] > .1f ? v[c / 3] : .1f;
        mean += ref[p] / MLPT_PIECES;
    }
    for (int r = 0; r < MLPT_PAIRS; r++) for (int p = 0; p < MLPT_PIECES; p++) {
        if (!(have >> r & 1u)) continue;
        float a = 0, b = 0;
        for (int j = p ? p - 1 : 0; j <= p + 1 && j < MLPT_PIECES; j++) {       /* (not with the pairs before and after: a packet begins and ends between two, and the clean ones beside it were
                                                                                 * believed as little as it: 0.2 ms over the whole band cost 64-QAM 85 % of the words in place of 1 %) */
            const float w = j == p ? 2.f : 1.f, s = t->s[2 * r][j] + t->s[2 * r + 1][j];
            a += w; b += w * (t->n[2 * r][j] + t->n[2 * r + 1][j]) / (s > 16384.f ? s : 16384.f);
        }
        b /= a;
        float x = (1 / (b > 1e-6f ? b : 1e-6f) - lo) / (hi - lo);
        x = x < 0 ? 0 : x * mean / ref[p];          /* (the values have the gain in them already: the noise alone counts) */
        x = x > 1 ? 1 : x;
        up[r][p] = (t->b[2 * r][p] + t->b[2 * r + 1][p]) / 2 / ref[p];
        if (up[r][p] > 1.25f) { const float y = 1 / (3 * (up[r][p] - 1) * hi); if (y < x) x = y; }
        f[r][p] = v[k++] = x;
    }
    mlpt_sort(v, k);
    const float top = v[k * 3 / 4] > .02f ? v[k * 3 / 4] : .02f;    /* the better quarter's */
    float sure = (top - .45f) / .45f;
    sure = sure < 0 ? 0 : sure > 1 ? 1 : sure;
    for (int r = 0; r < MLPT_PAIRS; r++) for (int p = 0; p < MLPT_PIECES; p++) {
        if (!(have >> r & 1u) || sure <= 0) continue;
        float x = f[r][p] / top;
        if (x >= 1) continue;
        x = powf(x > .004f ? x : .004f, sure);
        if (x >= .8f) continue;
        t->much[r][p] = (uint8_t)((unsigned)(x * MLPT_ALL) | 1u);   /* odd: no product lies between two steps, so none is rounded to one side */
        less += 2;
    }
    return less;
}

/* ... and a row's values made so much smaller: all six of a tone's two axes */
static inline void mlpt_apply(const mlpt_bank *t, int r, uint32_t *row) {
    const uint16x8_t five = vdupq_n_u16(31); const int16x8_t mid = vdupq_n_s16(16);
    for (int p = 0; p < MLPT_PIECES; p++) {
        if (t->much[r / 2][p] == MLPT_ALL) continue;
        const int16x8_t much = vdupq_n_s16(t->much[r / 2][p]);
        for (uint32_t *x = row + MLPT_TONES * p, *const end = x + MLPT_TONES; x < end; x += 4) {
            const uint16x8_t v = vreinterpretq_u16_u32(vld1q_u32(x));
#define MLPT_ONE(u) vreinterpretq_u16_s16(vaddq_s16(vrshrq_n_s16(vmulq_s16(vsubq_s16(vreinterpretq_s16_u16(vandq_u16(u, five)), mid), much), 6), mid))
            const uint16x8_t a = MLPT_ONE(v), b = MLPT_ONE(vshrq_n_u16(v, 5)), c = MLPT_ONE(vshrq_n_u16(v, 10));
#undef MLPT_ONE
            vst1q_u32(x, vreinterpretq_u32_u16(vorrq_u16(a, vorrq_u16(vshlq_n_u16(b, 5), vshlq_n_u16(c, 10)))));
        }
    }
}
#endif
