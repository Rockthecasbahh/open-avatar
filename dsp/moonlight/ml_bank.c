#include <stdio.h>
#include <stdlib.h>
/* SPDX-License-Identifier: AGPL-3.0-or-later. See ml_bank.h. */
#include "ml_bank.h"
#include "../../include/ar8030_phy.h"
#include "../../include/ar8030_rx_wide.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { SEQ = 2047, N = AR8030_LDPC_N, K = AR8030_LDPC_K, NP = ML_PILOTS / 2 };

/* Tables the DSP would hold */
static uint8_t  s_white[SEQ], s_data[32767], s_target[AR8030_LDPC_CHECKS];
static uint32_t s_map[ML_BANK_WORDS * N];
static int8_t   s_sign[ML_ROWS][ML_PILOTS];             /* pilot signs, by row */
static uint16_t s_ptone[3][ML_PILOTS];                  /* pilot tones, by pair % 3 */
static uint16_t s_dtone[3][ML_DATA];                    /* data tones */
/* the channel between a parity's pilots: the pilot before (index among that parity's) and how far towards the next, Q15 */
static uint8_t  s_before[3][2][ML_TONES];
static int16_t  s_frac[3][2][ML_TONES];
static float    s_twr[1024], s_twi[1024];

static inline int mod(int a, int m) { a %= m; return a < 0 ? a + m : a; }
static inline int carrier(int t) { return t < 864 ? t - 864 : t - 863; }
static int16_t sat16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v); }
static mb_ci16 hw(uint32_t w) { return (mb_ci16){ (int16_t)(w & 0xffffu), (int16_t)(w >> 16) }; }
static mb_ci16 mul16(mb_ci16 a, mb_ci16 b) { return (mb_ci16){ (int16_t)((a.i * b.i - a.q * b.q) >> 15), (int16_t)((a.i * b.q + a.q * b.i) >> 15) }; }

void mb_init(void) {
    static const uint8_t p0[11] = { 0,1,0,1,1,0,1,1,1,1,0 }, w0[11] = { 1,1,1,0,1,1,0,1,1,1,0 };
    static uint8_t pilot[SEQ];
    for (int i = 0; i < SEQ; i++) {
        pilot[i] = i < 11 ? p0[i] : pilot[i - 2] ^ pilot[i - 3] ^ pilot[i - 10] ^ pilot[i - 11];
        s_white[i] = i < 11 ? w0[i] : s_white[i - 9] ^ s_white[i - 11];
    }
    for (int i = 0; i < 32767; i++) s_data[i] = i < 15 ? 1 : s_data[i - 14] ^ s_data[i - 15];
    for (int i = 0; i < AR8030_LDPC_CHECKS; i++) s_target[i] = i / 96 == 5;
#ifdef ML_40MHZ
    ml_order40(s_map);
#else
    ar8030_interleaver_wide(20, 10, s_map);
#endif
    for (int i = 0; i < 1024; i++) { s_twr[i] = (float)cos(-2 * M_PI * i / ML_FFT); s_twi[i] = (float)sin(-2 * M_PI * i / ML_FFT); }
    for (int p = 0; p < 3; p++) {
        int np = 0, nd = 0;
        for (int t = 0; t < ML_TONES; t++) { if (mod(carrier(t), 9) == (8 + 3 * p) % 9) s_ptone[p][np++] = (uint16_t)t; else s_dtone[p][nd++] = (uint16_t)t; }
        for (int parity = 0; parity < 2; parity++) {
            int at[NP], n = 0;
            for (int i = 0; i < ML_PILOTS; i++) if (mod(carrier(s_ptone[p][i]), 2) == parity) at[n++] = s_ptone[p][i];
            for (int t = 0, i = 0; t < ML_TONES; t++) {
                while (i + 2 < n && t >= at[i + 1]) i++;
                double f = (double)(carrier(t) - carrier(at[i])) / (carrier(at[i + 1]) - carrier(at[i]));
                f = f < 0 ? 0 : f > 1 ? 1 : f;
                s_before[p][parity][t] = (uint8_t)i;
                s_frac[p][parity][t] = (int16_t)lrint(f * 32767);
            }
        }
    }
    for (int row = 0; row < ML_ROWS; row++) {
        const int pair = row / 2;
        int phase = row % 2 == 0 ? 1903 + 1364 * pair / 3 : 1903 + (pair ? 1364 * (pair - 1) / 3 : -455) - (pair % 3 == 1);
        phase += 231 * (row / 32);
        for (int n = 0; n < ML_PILOTS; n++) s_sign[row][n] = pilot[(phase + n) % SEQ] ? 1 : -1;
    }
}

void mb_begin(mb_state *st) { memset(st, 0, sizeof *st); st->row_first = -1; }

static void fft(float *re, float *im) {
    for (int i = 1, j = 0; i < ML_FFT; i++) {
        int bit = ML_FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    }
    for (int len = 2; len <= ML_FFT; len <<= 1)
        for (int i = 0; i < ML_FFT; i += len)
            for (int k = 0; k < len / 2; k++) {
                const int a = i + k, b = a + len / 2, w = k * (ML_FFT / len);
                const float tr = re[b] * s_twr[w] - im[b] * s_twi[w], ti = re[b] * s_twi[w] + im[b] * s_twr[w];
                re[b] = re[a] - tr; im[b] = im[a] - ti; re[a] += tr; im[a] += ti;
            }
}

/* As fpvOS's ar8030_burst_row_n(): turned and summed in 16 bits, the window rotated by n / 32 so that the tones' phase is that of
 * the prefix's end, transformed, times 8 / n */
void mb_row(const uint32_t turns[MB_TURN_WORDS], const mb_ci16 *dc, const mb_ci16 *const *x, int ants, int stride, mb_ci16 row[ML_TONES]) {
    static float re[ML_FFT], im[ML_FFT];
    const int n = ML_FFT, times = 1 << turns[MB_TURN_TIMES];
    for (int k = 0; k < n; k++) {
        int si = 0, sq = 0;
        for (int a = 0; a < ants; a++) {
            const mb_ci16 s = x[a][k * stride], v = { (int16_t)(s.i * times - dc[a].i), (int16_t)(s.q * times - dc[a].q) };
            const mb_ci16 w = mul16(hw(turns[MB_TURN_FINE + k % 64]), hw(turns[MB_TURN_COARSE + 32 * a + k / 64])), p = mul16(v, w);
            si += p.i; sq += p.q;
        }
        const int at = (k - n / 32) & (n - 1);
        re[at] = (float)(int16_t)si; im[at] = (float)(int16_t)sq;
    }
    fft(re, im);
    for (int t = 0; t < ML_TONES; t++) {
        const int b = mod(carrier(t), n);
        row[t] = (mb_ci16){ sat16((int32_t)floorf(re[b] * 8.0f / n + 0.5f)), sat16((int32_t)floorf(im[b] * 8.0f / n + 0.5f)) };
    }
}

/* ---- From here on only what the DSP can do: complex products of 16-bit halves, shifted by 12..16 and wrapped to 16 bits; 16-bit
 * adds, xor, and, lane min and max; 32-bit adds of whole words. (ceva_sim: VA.vmpyxp, VB ALU) */
static int16_t w16(int32_t v) { return (int16_t)(uint16_t)(uint32_t)v; }
/* VA.vmpyxp{conj}: a times conj(b) */
static mb_ci16 vmc(mb_ci16 a, mb_ci16 b, int sh) { return (mb_ci16){ w16((int32_t)(((int64_t)a.i * b.i + (int64_t)a.q * b.q) >> sh)), w16((int32_t)(((int64_t)a.q * b.i - (int64_t)a.i * b.q) >> sh)) }; }
static mb_ci16 vm(mb_ci16 a, mb_ci16 b, int sh)  { return (mb_ci16){ w16((int32_t)(((int64_t)a.i * b.i - (int64_t)a.q * b.q) >> sh)), w16((int32_t)(((int64_t)a.i * b.q + (int64_t)a.q * b.i) >> sh)) }; }
static mb_ci16 vadd(mb_ci16 a, mb_ci16 b) { return (mb_ci16){ w16(a.i + b.i), w16(a.q + b.q) }; }
static mb_ci16 vsub(mb_ci16 a, mb_ci16 b) { return (mb_ci16){ w16(a.i - b.i), w16(a.q - b.q) }; }
static int16_t neg_if(int16_t x, int16_t m) { return w16((x ^ m) - m); } /* m = 0 or -1 */
static int16_t mn(int16_t a, int16_t b) { return a < b ? a : b; }
static int16_t mx(int16_t a, int16_t b) { return a > b ? a : b; }

enum { NODES = ML_TONES / 16 + 1, ZS = 12 /* the Alamouti products' shift (vps0 5) */ };

/* A row's channel for the transmit antenna of each parity: its pilots, sign taken off, the mean of three (x 10923 / 2^15), every 16th
 * place between the two pilots around it (as fpvOS's follow()), and the places between those on a straight line (fpvOS's RAMP) */
/* For the DSP's channel job: a row's pilots of a parity in order (their tones, sign masks), and of each 16th tone (and the last; NODES,
 * padded to 112) the pilot before and the fraction */
void mb_channel_tables(int row, int parity, uint32_t tone[96], uint32_t mask[96], uint32_t before[112], uint32_t frac[112]) {
    const int p = (row / 2) % 3;
    int n = 0;
    for (int i = 0; i < ML_PILOTS; i++) {
        const int t = s_ptone[p][i];
        if (mod(carrier(t), 2) != parity) continue;
        tone[n] = (uint32_t)t; mask[n] = s_sign[row][i] > 0 ? 0 : 0xFFFFFFFFu; n++;
    }
    for (int v = 0; v < 112; v++) {
        const int t = v < NODES ? (16 * v < ML_TONES ? 16 * v : ML_TONES - 1) : ML_TONES - 1;
        before[v] = s_before[p][parity][t]; frac[v] = (uint16_t)s_frac[p][parity][t];
    }
}

#ifdef MB_TUNE
int mb_noisy = MB_NOISY, mb_steps = 4, mb_by = 1;
#endif
static uint32_t s_noise;     /* mb_channel()'s: the pilots' distance from their own mean of three, summed */

void mb_channel(const mb_ci16 *y, int row, mb_ci16 h[2][ML_TONES]) {
    const int p = (row / 2) % 3;
    for (int parity = 0; parity < 2; parity++) {
        mb_ci16 raw[NP], c[NP], node[NODES];
        int n = 0;
        for (int i = 0; i < ML_PILOTS; i++) {
            const int t = s_ptone[p][i];
            if (mod(carrier(t), 2) != parity) continue;
            const int16_t m = s_sign[row][i] > 0 ? 0 : -1;
            raw[n++] = (mb_ci16){ neg_if(y[t].i, m), neg_if(y[t].q, m) };
        }
        for (int i = 0; i < n; i++) {
            c[i] = vmc(vadd(vadd(raw[i ? i - 1 : 0], raw[i]), raw[i + 1 < n ? i + 1 : i]), (mb_ci16){ 10923, 0 }, 15);
            /* how far the pilot itself is from that: the row's noise (mb_pair()), |8 d|^2 / 2^15 */
            mb_ci16 d = vsub(raw[i], c[i]);
            for (int k = 0; k < 3; k++) d = vadd(d, d);
            s_noise += (uint16_t)vmc(d, d, 15).i;
        }
        for (int v = 0; v < NODES; v++) {
            const int t = 16 * v < ML_TONES ? 16 * v : ML_TONES - 1, i = s_before[p][parity][t];
            node[v] = vadd(c[i], vmc(vsub(c[i + 1], c[i]), (mb_ci16){ s_frac[p][parity][t], 0 }, 15));
        }
        for (int t = 0; t < ML_TONES; t++) {
            const int v = t / 16;
            h[parity][t] = vadd(node[v], vmc(vsub(node[v + 1], node[v]), (mb_ci16){ (int16_t)(t % 16 * 2048), 0 }, 15));
        }
    }
}

/* Soft values' scale: the value planes are to be 0.75 SOFT sqrt(42) / 7 = 1388.9 at the mean gain's point, so k = 1388.9 / mean, as
 * kq / 2^10: kq = 1388.9 * 1024 * 2 ML_TONES / gsum, by the DSP's division of a number by one above it / 2^15 */
static int scale_of(uint32_t gsum) {
    const uint32_t num = 307202375u, by = gsum >> 4; /* 1388.9 * 1024 * 3456 / 16 */
    return (int)(num / (by > 9376 ? by : 9376)); /* the division wants more than num / 2^15 */
}

#if defined ML_40MHZ && !defined MB_TUNE
/* Rows that something else was on are to be believed less than the others, not less than a fixed limit: a signal that is weak all over has the same noise in every row, was halved four times
 * (until 0.8.7) and then rounded to five bits: nothing but zeros, and QPSK reached no further than 16-QAM (measured 2026-12-30). So: how many of six levels, each half of the one before, a pair's noise
 * is over, less those of the quietest pair of the twelve before (a new group with each burst). A floor that is too high costs nothing, one that is too low the bank: at most one, when the signal
 * gets weaker at once. The DSP keeps these three between its jobs as well */
static int s_least, s_floor, s_left;
/* The other way (the job's flag 16): all of a burst's pairs have the scale of the one with the least gain so far, and none is muted. Each had its own, from the mean of its gains: a Wi-Fi packet on a
 * third of the band made that mean large and the other two thirds small, and the whole pair was halved up to six times on top, so that rounded to five bits nothing was left of tones nobody had touched
 * (2027-01-01: 92 % of the words lost at QPSK, none with this). What a part of the band is worth is found on the host, from the values themselves (ml_part.h) */
int mb_way;
static uint32_t s_steady;
static uint32_t mb_steady(uint32_t gsum) { if (!s_steady || gsum < s_steady) s_steady = gsum; return s_steady; }
static void mb_believed(uint32_t gsum, int *kq) {
    if (!s_left) { s_floor = s_least; s_least = 6; s_left = 12; }
    s_left--;
    int n = 0;
    for (int i = 0; i < 6; i++) n += (int32_t)(gsum - (s_noise << MB_NOISY >> i)) < 0;
    if (n < s_least) s_least = n;
    n -= s_floor;
    if (s_floor) n = n > 1 ? n + 1 : 1;          /* (one level more may be chance: noise near a level's border) */
    while (n-- > 0) *kq -= *kq >> 1;
}
#endif

/* The pair job in the DSP's two passes, on its arrays (dsp/moonlight/ml_pair_dsp.py runs the same on fpvOS's CEVA simulator):
 * pass 1, per place: u, v = the rows with the white signs off (x xor m - m); the conjugates of the Alamouti sums,
 *   zc0 = hA conj(u) + v conj(gB), zc1 = hB conj(u) - v conj(gA), and the gains g0 = |hA|^2 + |gB|^2, g1 = |hB|^2 + |gA|^2 (in the real
 *   half, 0 in the other), all products >> ZS. Then the gains summed, as 32-bit words, and kq from that.
 * pass 2, per place and stream: w = zc conj(-kq) >> 10 (= -k conj(z): Moonlight's I sign), gk = g (kq, kq) >> 10, the outer border
 *   b4 = gk 632 >> 10 (4 / sqrt(42)), |w|, size = |w| - b4, and the planes w, -size, b4 / 2 - |size|, each within +-SOFT.
 *   Nothing is clipped before: a place whose gain is above ~22 times the mean would wrap. */
void mb_pair(int p, const mb_ci16 *y0, const mb_ci16 *y1, mb_ci16 (*planes)[ML_BANK_ROWS][ML_TONES], int sym, int *kq) {
    static mb_ci16 h[2][2][ML_TONES], m[2][ML_TONES], hh[ML_TONES][4], z[ML_TONES][2], g[ML_TONES][2], out[2][3][ML_TONES];
    const int r = 2 * p;
    s_noise = 0;
    mb_channel(y0, r, h[0]);
    mb_channel(y1, r + 1, h[1]);
    const int pa = p % 3 != 2, pb = !pa;
    for (int t = 0; t < ML_TONES; t++) {
        for (int k = 0; k < 2; k++) {
            const int16_t w = s_white[mod(1758 + (r + k) % 32 - carrier(t), SEQ)] ? -1 : 0;
            m[k][t] = (mb_ci16){ w, w };
        }
        hh[t][0] = h[0][pa][t]; hh[t][1] = h[0][pb][t]; hh[t][2] = h[1][pb][t]; hh[t][3] = h[1][pa][t];
    }
    uint32_t gsum = 0;
    for (int t = 0; t < ML_TONES; t++) {
        const mb_ci16 u = vsub((mb_ci16){ (int16_t)(y0[t].i ^ m[0][t].i), (int16_t)(y0[t].q ^ m[0][t].q) }, m[0][t]);
        const mb_ci16 v = vsub((mb_ci16){ (int16_t)(y1[t].i ^ m[1][t].i), (int16_t)(y1[t].q ^ m[1][t].q) }, m[1][t]);
        const mb_ci16 ha = hh[t][0], hb = hh[t][1], ga = hh[t][2], gb = hh[t][3];
        z[t][0] = vadd(vmc(ha, u, ZS), vmc(v, gb, ZS));
        z[t][1] = vsub(vmc(hb, u, ZS), vmc(v, ga, ZS));
        g[t][0] = vadd(vmc(ha, ha, ZS), vmc(gb, gb, ZS));
        g[t][1] = vadd(vmc(hb, hb, ZS), vmc(ga, ga, ZS));
        gsum += (uint32_t)(uint16_t)g[t][0].i + (uint32_t)(uint16_t)g[t][1].i; /* the other half is 0 */
    }
#if defined ML_40MHZ && !defined MB_TUNE
    *kq = scale_of(mb_way ? mb_steady(gsum) : gsum);
#else
    *kq = scale_of(gsum);
#endif
    /* Rows that something else was on (Wi-Fi, 0.3..0.9 ms: 7 % of the rows, live 2026-12-29) are believed less: from a noise of about -19 dB on half as much, a quarter
     * from -16 on, and so on to a sixteenth. All pairs were believed alike before, and the words' corrections ran out over the wrong bits of a few rows */
#ifdef MB_TUNE  /* to try other values from outside */
    for (int i = 0; i < mb_steps; i++) if ((int64_t)gsum - (((int64_t)s_noise << mb_noisy) >> i) < 0) *kq -= *kq >> mb_by;
#else
#ifdef ML_40MHZ
    if (!mb_way) mb_believed(gsum, kq);
#else
    for (int i = 0; i < 4; i++) if ((int32_t)(gsum - (s_noise << (MB_NOISY - i))) < 0) *kq -= *kq >> 1;
#endif
#endif
    if (getenv("MB_GAINS")) fprintf(stderr, "gmean %u p %d kq %d\n", gsum >> 12, p, *kq);
    const mb_ci16 nk = { (int16_t)-*kq, 0 }, both = { (int16_t)*kq, (int16_t)*kq }, c4 = { 632, 0 }, zero = { 0, 0 };
    for (int s = 0; s < 2; s++) for (int t = 0; t < ML_TONES; t++) {
        const mb_ci16 w = vmc(z[t][s], nk, 10), gk = vm(g[t][s], both, 10), b4 = vmc(gk, c4, 10);
        const mb_ci16 nw = vsub(zero, w), a = { mx(w.i, nw.i), mx(w.q, nw.q) };
        const mb_ci16 size = vsub(a, b4), ns = vsub(zero, size), as = { mx(size.i, ns.i), mx(size.q, ns.q) };
        const mb_ci16 c = vsub((mb_ci16){ (int16_t)(b4.i >> 1), (int16_t)(b4.q >> 1) }, as);
        const mb_ci16 v3[3] = { w, ns, c };
        for (int k = 0; k < 3; k++)
            out[s][k][t] = planes[k][sym + s][t] = (mb_ci16){ mn(mx(v3[k].i, -MB_SOFT), MB_SOFT_TOP), mn(mx(v3[k].q, -MB_SOFT), MB_SOFT_TOP) };
    }
    const char *dump = getenv("MB_DUMP");
    static int dumped;
    if (dump && dumped < atoi(getenv("MB_DUMP_N") ? getenv("MB_DUMP_N") : "4")) { /* for the DSP check: inputs and results */
        FILE *f = fopen(dump, dumped++ ? "ab" : "wb");
        if (f) {
            const int32_t head[4] = { p, sym, *kq, (int32_t)gsum };
            fwrite(head, 4, 4, f); fwrite(y0, 4, ML_TONES, f); fwrite(y1, 4, ML_TONES, f); fwrite(m, 4, 2 * ML_TONES, f);
            fwrite(hh, 4, 4 * ML_TONES, f); fwrite(z, 4, 2 * ML_TONES, f); fwrite(g, 4, 2 * ML_TONES, f); fwrite(out, 4, 6 * ML_TONES, f);
            for (int k = 0; k < 2; k++) for (int parity = 0; parity < 2; parity++) { /* the channel job's tables of both rows */
                uint32_t tone[96], mask[96], before[112], frac[112];
                mb_channel_tables(r + k, parity, tone, mask, before, frac);
                fwrite(tone, 4, 96, f); fwrite(mask, 4, 96, f); fwrite(before, 4, 112, f); fwrite(frac, 4, 112, f);
            }
            fclose(f);
        }
    }
}

#ifdef ML_40MHZ
uint32_t mb_pack(mb_ci16 a, mb_ci16 b, mb_ci16 c) {
    const mb_ci16 v[3] = { a, b, c };
    uint32_t w = 0;
    for (int k = 0; k < 3; k++) w |= (uint32_t)((v[k].i + MB_PACK_ADD) >> MB_PACK_SHIFT) << (5 * k) | (uint32_t)((v[k].q + MB_PACK_ADD) >> MB_PACK_SHIFT) << (16 + 5 * k);
    return w;
}
const uint32_t *mb_packed(const mb_state *st, int row) { return st->packed[row]; }
#endif

int mb_symbol(mb_state *st, int r, mb_ci16 *x) {
    if (st->row_first < 0) { /* the first row's power: sum of |y|^2 / 2^16 over the tones, brought into [2^13, 2^15) by 4^up */
        uint32_t power = 0, fine = 0;
        for (int i = 0; i < ML_TONES; i++) power += (uint16_t)vmc(x[i], x[i], 16).i, fine += (uint16_t)vmc(x[i], x[i], 12).i;
        /* a weak row's tones (|y| < 256) all give 0 there: it was then shifted up by 6 whatever it had, and from |y| ~ 128 on the pairs' products
         * wrapped, every word of the burst lost (live 2026-12-28). Below 512 no tone is above 2^25, so its square fits in 16 bits >> 12 as well */
        if (power < 512) power = fine >> 4;
        int up = -2;
        while (up < 6 && ((uint64_t)power << (2 * (up + 3))) < (1u << 19)) up++;
        st->up = up;
        st->row_first = r;
        st->power = power;
#if defined ML_40MHZ && !defined MB_TUNE
        s_left = 0; s_steady = 0;
#endif
        memcpy(st->last_raw, x, sizeof st->last_raw);
    }
    for (int i = 0; i < ML_TONES; i++) { /* VB.vshiftw: wraps */
        x[i].i = st->up < 0 ? (int16_t)(x[i].i >> -st->up) : w16(x[i].i * (1 << st->up));
        x[i].q = st->up < 0 ? (int16_t)(x[i].q >> -st->up) : w16(x[i].q * (1 << st->up));
    }
    if (st->row_first == r && getenv("MB_DUMP_ROWS")) { /* for the DSP check: a burst's first row, its power and shift, and it shifted */
        static int dumped;
        const char *n = getenv("MB_DUMP_ROWS_N");
        FILE *f = dumped < (n ? atoi(n) : 30) ? fopen(getenv("MB_DUMP_ROWS"), dumped ? "ab" : "wb") : NULL;
        if (f) {
            const int32_t head[2] = { (int32_t)st->power, st->up };
            fwrite(head, 4, 2, f); fwrite(st->last_raw, 4, ML_TONES, f); fwrite(x, 4, ML_TONES, f);
            fclose(f); dumped++;
        }
    }
    if (r % 2 == 0) { memcpy(st->held, x, sizeof st->held); return -1; }
    if (st->row_first == r) return -1; /* the even row is not there */
    const int pair = r / 2;
    if (pair == 0) return -1; /* header */
    const int row = 2 * (pair - 1), bank = row / ML_BANK_ROWS, in = row % ML_BANK_ROWS;
    if (bank >= ML_BANKS) return -1;
    mb_pair(pair, st->held, x, st->soft[bank], in, &st->kq);
#ifdef ML_40MHZ
    for (int s = 0; s < 2; s++) for (int t = 0; t < ML_TONES; t++) st->packed[r - 1 + s][t] = mb_pack(st->soft[bank][0][in + s][t], st->soft[bank][1][in + s][t], st->soft[bank][2][in + s][t]);
#endif
    /* for looking: distance of the value planes from the points, in units of the border (value / (border = 4 g k / sqrt(42)) * 4) */
    for (int s = 0; s < 2; s++) for (int d = 0; d < ML_DATA; d++) {
        const int t = s_dtone[pair % 3][d];
        for (int q = 0; q < 2; q++) {
            const mb_ci16 v0 = st->soft[bank][0][in + s][t], v1 = st->soft[bank][1][in + s][t];
            const double v = q ? v0.q : v0.i, b = v < 0 ? -v : v, size = -(q ? v1.q : v1.i);
            const double bord = b - size; /* 4 g k / sqrt(42) */
            if (bord <= 1 || b >= MB_SOFT_TOP || size <= -MB_SOFT || size >= MB_SOFT) continue;
            const double w = v / bord * 4;
            double near = 2 * floor(w / 2) + 1; near = near > 7 ? 7 : near < -7 ? -7 : near;
            st->err += (w - near) * (w - near) / 42; st->points += 1;
        }
    }
    st->rows_in[bank] += 2;
    return in == ML_BANK_ROWS - 2 ? bank : -1;
}

/* Which cell (plane, row in bank, place) each bit of a bank's words comes from */
static uint32_t s_cell[ML_BANK_WORDS * N];
static void cells_make(void) {
    for (int i = 0; i < ML_BANK_WORDS * N; i++) {
        const int a = (int)s_map[i], sym = a / 6 / ML_DATA, d = a / 6 % ML_DATA, plane = a % 6;
        const int pattern = (1 + sym / 2) % 3; /* pair 6 bank + 1 + sym / 2 */
        s_cell[i] = (uint32_t)((((plane % 3) * ML_BANK_ROWS + sym) * ML_TONES + s_dtone[pattern][d]) * 2 + plane / 3); /* int16 in the planes' pairs */
    }
}

/* Moonlight's words meet checks 480..575 as 1, not 0 (s_target). With one word e of the same checks, c xor e meets them all as 0: so
 * fpvOS's decoder, the C one here as the DSP's, takes Moonlight's words as they are when the soft values' signs are turned where e is 1
 * and e is put back on the bits (checked: the words decoded are the same as with the target, as many of them). */
static uint8_t s_e[N];
static void e_make(void) {
    enum { W = (N + 63) / 64 };
    static uint64_t rows[AR8030_LDPC_CHECKS][W + 1];
    static uint8_t bits[N], sum[AR8030_LDPC_CHECKS];
    static int col[AR8030_LDPC_CHECKS];
    memset(rows, 0, sizeof rows);
    for (int j = 0; j < N; j++) {
        memset(bits, 0, sizeof bits); bits[j] = 1;
        ar8030_ldpc_syndrome(bits, NULL, sum);
        for (int i = 0; i < AR8030_LDPC_CHECKS; i++) if (sum[i] & 1) rows[i][j / 64] |= 1ull << (j % 64);
    }
    for (int i = 0; i < AR8030_LDPC_CHECKS; i++) rows[i][W] = s_target[i];
    int rank = 0;
    for (int j = N - 1; j >= 0 && rank < AR8030_LDPC_CHECKS; j--) {
        int r = -1;
        for (int i = rank; i < AR8030_LDPC_CHECKS; i++) if (rows[i][j / 64] >> (j % 64) & 1) { r = i; break; }
        if (r < 0) continue;
        for (int w = 0; w <= W; w++) { const uint64_t t = rows[r][w]; rows[r][w] = rows[rank][w]; rows[rank][w] = t; }
        for (int i = 0; i < AR8030_LDPC_CHECKS; i++)
            if (i != rank && (rows[i][j / 64] >> (j % 64) & 1)) for (int w = 0; w <= W; w++) rows[i][w] ^= rows[rank][w];
        col[rank++] = j;
    }
    memset(s_e, 0, sizeof s_e);
    for (int i = 0; i < rank; i++) s_e[col[i]] = (uint8_t)rows[i][W];
}

int mb_decode(const mb_state *st, int bank, int passes, uint8_t bytes[ML_BANK_BYTES], int *used) {
    static int made;
    if (!made) { cells_make(); e_make(); made = 1; }
    const int16_t *soft = &st->soft[bank][0][0][0].i; (void)soft;
    int bad_words = 0;
    *used = 0;
    memset(bytes, 0, ML_BANK_BYTES);
    for (int w = 0; w < ML_BANK_WORDS; w++) {
        int16_t llr[N]; uint8_t bits[N];
        for (int i = 0; i < N; i++) {
#ifdef ML_40MHZ     /* the five bits of it that go out */
            const uint32_t c = s_cell[w * N + i], at = c / 2;
            const int16_t v = (int16_t)(((int)(st->packed[2 + ML_BANK_ROWS * bank + at / ML_TONES % ML_BANK_ROWS][at % ML_TONES] >> (16 * (c & 1) + 5 * (at / ML_TONES / ML_BANK_ROWS)) & 31) - 16) * 128);
#else
            const int16_t v = soft[s_cell[w * N + i]];   /* within +-SOFT: turning it cannot wrap */
#endif
            llr[i] = s_e[i] ? (int16_t)-v : v;
            bits[i] = llr[i] < 0;
        }
        int bad = ar8030_ldpc_syndrome(bits, NULL, NULL), n = 0;
        for (int most = 1; bad && most <= passes; most = most < 4 ? most + 1 : most * 2) {
            n = most;
            bad = ar8030_ldpc_decode_word(llr, NULL, most, bits, NULL);
        }
        *used += n;
        bad_words += bad != 0;
        for (int i = 0; i < K; i++) {
            const int at = w * K + i;
            if (bits[i] ^ s_e[i] ^ s_data[(5097 + at) % 32767]) bytes[at / 8] |= (uint8_t)(0x80 >> at % 8);
        }
    }
    return bad_words;
}
