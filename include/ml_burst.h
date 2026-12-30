/*
 * ml_burst.h — builds a Moonlight VRX reply burst from its 36 message bytes, on the goggles, at 11.2 MS/s.
 * Tables come from dsp/moonlight/ml_tables.py (bits affine in the message; start part and training as samples).
 * Header only, no radio code: the PC test (test/ml_burst_test.c there) uses it as it is.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_BURST_H
#define ML_BURST_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __aarch64__
#include <arm_neon.h>
#endif

#define MLB_PRE    1552                /* start part, samples at 11.2 MS/s */
#define MLB_FFT    1024
#define MLB_CP     128
#define MLB_BITS   2592                /* 6 symbols x 432 tones */
#define MLB_ROW    324                 /* 2592 bits packed */
#define MLB_LEN    (MLB_PRE + 2 * MLB_FFT + 6 * (MLB_CP + MLB_FFT))   /* 10,512 */

typedef struct { float re, im; } mlb_cf;

typedef struct {
    mlb_cf  pre[MLB_PRE], train[MLB_FFT];
    uint8_t c0[2][MLB_BITS];           /* [kind: 0 waiting, 1 linked] */
    uint8_t m[2][288][MLB_ROW];
    float   wr[MLB_FFT], wi[MLB_FFT];  /* the turns of each stage one after the other: stage of 2 k at k */
    uint16_t back[MLB_FFT];            /* each place with its bits turned round */
} mlb_tables;

static int mlb_load(mlb_tables *t, const char *path) {
    FILE *f = fopen(path, "rb");
    char magic[4];
    int ok = f && fread(magic, 4, 1, f) == 1 && !memcmp(magic, "MLT1", 4) &&
             fread(t->pre, sizeof t->pre, 1, f) == 1 && fread(t->train, sizeof t->train, 1, f) == 1;
    for (int k = 0; ok && k < 2; k++)
        ok = fread(t->c0[k], sizeof t->c0[k], 1, f) == 1 && fread(t->m[k], sizeof t->m[k], 1, f) == 1;
    if (f) fclose(f);
    for (int h = 1; h < MLB_FFT; h *= 2) for (int k = 0; k < h; k++) { t->wr[h + k] = (float)cos(M_PI * k / h); t->wi[h + k] = (float)sin(M_PI * k / h); }
    for (int i = 0; i < MLB_FFT; i++) { int b = 0; for (int k = 1; k < MLB_FFT; k *= 2) b = b * 2 + ((i & k) != 0); t->back[i] = (uint16_t)b; }
    return ok ? 0 : -1;
}

/* inverse FFT, numpy's scale (1/N); the values come in at their places back[] */
static void mlb_ifft(const mlb_tables *t, float *restrict re, float *restrict im) {
    for (int i = 0; i < MLB_FFT; i += 4) {                            /* the first two stages: turns by 0 and 90 degrees only */
        const float ar = re[i] + re[i + 1], ai = im[i] + im[i + 1], br = re[i] - re[i + 1], bi = im[i] - im[i + 1];
        const float cr = re[i + 2] + re[i + 3], ci = im[i + 2] + im[i + 3], dr = re[i + 2] - re[i + 3], di = im[i + 2] - im[i + 3];
        re[i] = ar + cr; im[i] = ai + ci; re[i + 2] = ar - cr; im[i + 2] = ai - ci;
        re[i + 1] = br - di; im[i + 1] = bi + dr; re[i + 3] = br + di; im[i + 3] = bi - dr;
    }
    for (int h = 4; h < MLB_FFT; h *= 2) {
        const float *restrict wr = t->wr + h, *restrict wi = t->wi + h;
        for (int i = 0; i < MLB_FFT; i += 2 * h) {
            float *restrict ar = re + i, *restrict ai = im + i, *restrict br = re + i + h, *restrict bi = im + i + h;
            int k = 0;
#ifdef __aarch64__
            for (; k < h; k += 4) {
                const float32x4_t w_r = vld1q_f32(wr + k), w_i = vld1q_f32(wi + k);
                const float32x4_t a_r = vld1q_f32(ar + k), a_i = vld1q_f32(ai + k);
                const float32x4_t b_r = vld1q_f32(br + k), b_i = vld1q_f32(bi + k);
                const float32x4_t u_r = vfmsq_f32(vmulq_f32(b_r, w_r), b_i, w_i);
                const float32x4_t u_i = vfmaq_f32(vmulq_f32(b_r, w_i), b_i, w_r);
                vst1q_f32(br + k, vsubq_f32(a_r, u_r));
                vst1q_f32(bi + k, vsubq_f32(a_i, u_i));
                vst1q_f32(ar + k, vaddq_f32(a_r, u_r));
                vst1q_f32(ai + k, vaddq_f32(a_i, u_i));
            }
#else
            for (; k < h; k++) {
                const float ur = br[k] * wr[k] - bi[k] * wi[k], ui = br[k] * wi[k] + bi[k] * wr[k];
                br[k] = ar[k] - ur; bi[k] = ai[k] - ui; ar[k] += ur; ai[k] += ui;
            }
#endif
        }
    }
}

/* the tone bits [symbol][tone] of a message (36 bytes; only the first 288 bits count) */
static void mlb_bits(const mlb_tables *t, const uint8_t msg[36], int linked, uint8_t bits[MLB_BITS]) {
    uint8_t acc[MLB_ROW] __attribute__((aligned(16)));
    memset(acc, 0, sizeof acc);
    for (int j = 0; j < 288; j++)
        if (msg[j / 8] & (0x80 >> j % 8)) {
            const uint8_t *row = t->m[linked][j];
#ifdef __aarch64__
            for (int i = 0; i < 320; i += 16) vst1q_u8(acc + i, veorq_u8(vld1q_u8(acc + i), vld1q_u8(row + i)));
            for (int i = 320; i < MLB_ROW; i++) acc[i] ^= row[i];
#else
            for (int i = 0; i < MLB_ROW; i++) acc[i] ^= row[i];
#endif
        }
    for (int i = 0; i < MLB_BITS; i++) bits[i] = t->c0[linked][i] ^ (uint8_t)((acc[i / 8] >> (7 - i % 8)) & 1);
}

/* out: MLB_LEN samples, the same size as dsp/moonlight/ml_tables.py's wave11 (a tone of size 1 per 512-point bin) */
static void mlb_build(const mlb_tables *t, const uint8_t msg[36], int linked, mlb_cf out[MLB_LEN]) {
    uint8_t bits[MLB_BITS];
    mlb_bits(t, msg, linked, bits);
    mlb_cf *o = out;
    memcpy(o, t->pre, sizeof t->pre); o += MLB_PRE;
    memcpy(o, t->train, sizeof t->train); o += MLB_FFT;
    memcpy(o, t->train, sizeof t->train); o += MLB_FFT;
    /* The tones are +-2, real: two symbols go through one transform, one as its real and one as its imaginary part, and come apart by their symmetry (a[-n] = a[n]*). Six transforms
     * one by one, not in lanes, took 0.96 ms of the link's thread a beacon, 14 % of all it did (2026-12-29) */
    for (int s = 0; s < 6; s += 2) {
        static __thread float re[MLB_FFT] __attribute__((aligned(16))), im[MLB_FFT] __attribute__((aligned(16)));
        memset(re, 0, sizeof re); memset(im, 0, sizeof im);
        for (int k = 0; k < 432; k++) {
            const int tone = k < 216 ? k - 216 : k - 215, at = t->back[(tone + MLB_FFT) % MLB_FFT];     /* -216..-1, 1..216 */
            re[at] = bits[s * 432 + k] ? -2.0f : 2.0f;               /* x2: the 512-point size */
            im[at] = bits[(s + 1) * 432 + k] ? -2.0f : 2.0f;
        }
        mlb_ifft(t, re, im);
        mlb_cf *a = o + MLB_CP, *b = a + MLB_FFT + MLB_CP;
        const float half_scale = 0.5f / MLB_FFT;
        int n = 0;
#ifdef __aarch64__
        const float32x4_t half = vdupq_n_f32(half_scale);
#define MLB_ROUND(v) ({ const float32x4_t v_ = vrev64q_f32(v); vextq_f32(v_, v_, 2); })
        for (n = 4; n < MLB_FFT; n += 4) {                            /* (the first four by themselves: theirs go round) */
            const float32x4_t r = vld1q_f32(re + n), q = vld1q_f32(im + n), rb = MLB_ROUND(vld1q_f32(re + MLB_FFT - n - 3)), qb = MLB_ROUND(vld1q_f32(im + MLB_FFT - n - 3));
            vst2q_f32(&a[n].re, ((float32x4x2_t){ { vmulq_f32(half, vaddq_f32(r, rb)), vmulq_f32(half, vsubq_f32(q, qb)) } }));
            vst2q_f32(&b[n].re, ((float32x4x2_t){ { vmulq_f32(half, vaddq_f32(q, qb)), vmulq_f32(half, vsubq_f32(rb, r)) } }));
        }
#undef MLB_ROUND
        for (n = 0; n < 4; n++) {
#else
        for (; n < MLB_FFT; n++) {
#endif
            const int m = (MLB_FFT - n) & (MLB_FFT - 1);
            a[n].re = half_scale * (re[n] + re[m]); a[n].im = half_scale * (im[n] - im[m]);
            b[n].re = half_scale * (im[n] + im[m]); b[n].im = half_scale * (re[m] - re[n]);
        }
        memcpy(o, a + MLB_FFT - MLB_CP, MLB_CP * sizeof *a);
        memcpy(b - MLB_CP, b + MLB_FFT - MLB_CP, MLB_CP * sizeof *b);
        o += 2 * (MLB_CP + MLB_FFT);
    }
}

/* That burst turned by the carrier, at this mean size, as the radio takes it. (co, si: cosine and sine of the carrier) */
static void mlb_send(const mlb_cf w[MLB_LEN], const float *restrict co, const float *restrict si, double rms, int16_t (*restrict o)[2]) {
    float pw = 0;
#ifdef __aarch64__
    float32x4_t acc0 = vdupq_n_f32(0.0f), acc1 = vdupq_n_f32(0.0f);
    for (int i = 0; i < MLB_LEN; i += 8) {
        const float32x4x2_t a = vld2q_f32(&w[i].re), b = vld2q_f32(&w[i + 4].re);
        acc0 = vfmaq_f32(acc0, a.val[0], a.val[0]);
        acc0 = vfmaq_f32(acc0, a.val[1], a.val[1]);
        acc1 = vfmaq_f32(acc1, b.val[0], b.val[0]);
        acc1 = vfmaq_f32(acc1, b.val[1], b.val[1]);
    }
    pw = vaddvq_f32(vaddq_f32(acc0, acc1));
#else
    for (int i = 0; i < MLB_LEN; i += 16) { float p = 0; for (int k = 0; k < 16; k++) p += w[i + k].re * w[i + k].re + w[i + k].im * w[i + k].im; pw += p; }
#endif
    const float scale = (float)(rms / sqrt((double)pw / MLB_LEN));
    int i = 0;
#ifdef __aarch64__
    const float32x4_t most = vdupq_n_f32(2047), least = vdupq_n_f32(-2047);
    for (; i < MLB_LEN; i += 8) {                                     /* (as below, to the same rounding) */
        int32x4_t r[2], q[2];
        for (int k = 0; k < 2; k++) {
            const float32x4x2_t x = vld2q_f32(&w[i + 4 * k].re); const float32x4_t c = vld1q_f32(co + i + 4 * k), s = vld1q_f32(si + i + 4 * k);
            const float32x4_t re = vmulq_n_f32(vfmsq_f32(vmulq_f32(x.val[0], c), x.val[1], s), scale), im = vmulq_n_f32(vfmaq_f32(vmulq_f32(x.val[0], s), x.val[1], c), scale);
            r[k] = vcvtnq_s32_f32(vmaxq_f32(vminq_f32(re, most), least)); q[k] = vcvtnq_s32_f32(vmaxq_f32(vminq_f32(im, most), least));
        }
        vst2q_s16(&o[i][0], ((int16x8x2_t){ { vcombine_s16(vmovn_s32(r[0]), vmovn_s32(r[1])), vcombine_s16(vmovn_s32(q[0]), vmovn_s32(q[1])) } }));
    }
#endif
    for (; i < MLB_LEN; i++) {
        float re = (w[i].re * co[i] - w[i].im * si[i]) * scale, im = (w[i].re * si[i] + w[i].im * co[i]) * scale;
        re = re > 2047 ? 2047 : re; re = re < -2047 ? -2047 : re;
        im = im > 2047 ? 2047 : im; im = im < -2047 ? -2047 : im;
        o[i][0] = (int16_t)__builtin_rintf(re); o[i][1] = (int16_t)__builtin_rintf(im);
    }
}
_Static_assert(MLB_LEN % 16 == 0, "in sixteens");

#endif
