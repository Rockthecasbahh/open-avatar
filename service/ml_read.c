/* See ml_read.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_read.h"
#include "ar8030_phy.h"
#include "ar8030_rx_wide.h"
#include <math.h>
#include <string.h>

#define FS 22.4e6
enum { FFT = 2048, CP = 256, SYM = FFT + CP, TONES = 1728, DATA = 1536, PILOTS = 192, ROWS = 50, BANKS = 4, SEQ = 2047, BACK = 32,
       N = AR8030_LDPC_N, K = AR8030_LDPC_K, WORDS = 4, HALF = DATA / 2, RECORD = 288, HEAD = 8, STEP = 256, SOFT = 2000 };

static uint8_t  s_pilot[SEQ], s_white[SEQ], s_data[32767], s_target[AR8030_LDPC_CHECKS];
static uint32_t s_map[48 * N];
static mlr_cf   s_tw[FFT / 2];
static int      s_words;
static int16_t  s_tone[ROWS][PILOTS];                      /* pilots(), worked out once: for every place tried it took 0.5 s a piece on the goggles */
static int8_t   s_sign[ROWS][PILOTS];
static int16_t  s_two[ROWS][PILOTS][2]; static int8_t s_twos[ROWS][PILOTS]; static int s_twon[ROWS];   /* those 18 carriers apart */

static inline mlr_cf mul(mlr_cf a, mlr_cf b)  { return (mlr_cf){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static inline mlr_cf cmul(mlr_cf a, mlr_cf b) { return (mlr_cf){ a.re * b.re + a.im * b.im, a.re * b.im - a.im * b.re }; } /* conj(a) b */
static inline mlr_cf add(mlr_cf a, mlr_cf b)  { return (mlr_cf){ a.re + b.re, a.im + b.im }; }
static inline mlr_cf scale(mlr_cf a, float s) { return (mlr_cf){ a.re * s, a.im * s }; }
static inline float  power(mlr_cf a) { return a.re * a.re + a.im * a.im; }
static inline mlr_cf turn(double a) { return (mlr_cf){ (float)cos(a), (float)sin(a) }; }
static inline int mod(int a, int m) { a %= m; return a < 0 ? a + m : a; }
static inline int carrier(int tone) { return tone < 864 ? tone - 864 : tone - 863; } /* -864..-1, 1..864 */

static void pilots(int row, int tone[PILOTS], int8_t sign[PILOTS]);
static void init(void) {
    static const uint8_t p0[11] = { 0,1,0,1,1,0,1,1,1,1,0 }, w0[11] = { 1,1,1,0,1,1,0,1,1,1,0 };
    if (s_words) return;
    for (int i = 0; i < SEQ; i++) {
        s_pilot[i] = i < 11 ? p0[i] : s_pilot[i - 2] ^ s_pilot[i - 3] ^ s_pilot[i - 10] ^ s_pilot[i - 11];
        s_white[i] = i < 11 ? w0[i] : s_white[i - 9] ^ s_white[i - 11];
    }
    for (int i = 0; i < 32767; i++) s_data[i] = i < 15 ? 1 : s_data[i - 14] ^ s_data[i - 15];
    for (int i = 0; i < AR8030_LDPC_CHECKS; i++) s_target[i] = i / 96 == 5;
    for (int i = 0; i < FFT / 2; i++) s_tw[i] = turn(-2.0 * M_PI * i / FFT);
    for (int r = 0; r < ROWS; r++) {
        int tone[PILOTS];
        pilots(r, tone, s_sign[r]);
        for (int i = 0; i < PILOTS; i++) s_tone[r][i] = (int16_t)tone[i];
        for (int i = 0; i + 2 < PILOTS; i++) {
            if (carrier(tone[i + 2]) - carrier(tone[i]) != 18) continue;
            const int k = s_twon[r]++;
            s_two[r][k][0] = (int16_t)tone[i]; s_two[r][k][1] = (int16_t)tone[i + 2]; s_twos[r][k] = (int8_t)(s_sign[r][i] * s_sign[r][i + 2]);
        }
    }
    s_words = ar8030_interleaver_wide(10, 0, s_map);
}

static void fft(mlr_cf *x) {
    for (int i = 1, j = 0; i < FFT; i++) {
        int bit = FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { const mlr_cf t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= FFT; len <<= 1)
        for (int i = 0; i < FFT; i += len)
            for (int k = 0; k < len / 2; k++) {
                const mlr_cf t = mul(x[i + k + len / 2], s_tw[k * (FFT / len)]), u = x[i + k];
                x[i + k] = add(u, t);
                x[i + k + len / 2] = (mlr_cf){ u.re - t.re, u.im - t.im };
            }
}

/* One row's tones: the window lies BACK samples inside the prefix; that and `late` samples of delay are taken out again */
static void tones(const mlr_cf *x, int at, int row, double cfo, double late, mlr_cf out[TONES]) {
    mlr_cf t[FFT];
    const int from = at + row * SYM + CP - BACK;
    const double step = -2.0 * M_PI * cfo / FS;
    mlr_cf w = turn(step * (from - at));
    const mlr_cf by = turn(step);
    for (int i = 0; i < FFT; i++) { t[i] = mul(x[from + i], w); w = mul(w, by); }
    fft(t);
    const double a = 2.0 * M_PI * (BACK + late) / FFT;
    mlr_cf r = turn(a * carrier(0)); const mlr_cf rb = turn(a);
    for (int k = 0; k < TONES; k++) { out[k] = mul(t[mod(carrier(k), FFT)], r); r = mul(r, rb); if (k == 863) r = turn(a); }
}

/* The same without the carriers' order and the delay's turn undone tone by tone: out[wide + c] is carrier c, turned back by the window's BACK samples */
static void spectrum(const mlr_cf *x, int at, int row, double cfo, mlr_cf *out, int wide) {
    mlr_cf t[FFT];
    const int from = at + row * SYM + CP - BACK;
    const double step = -2.0 * M_PI * cfo / FS;
    mlr_cf w = turn(step * (from - at));
    const mlr_cf by = turn(step);
    for (int i = 0; i < FFT; i++) { t[i] = mul(x[from + i], w); w = mul(w, by); }
    fft(t);
    const double a = 2.0 * M_PI * BACK / FFT;
    mlr_cf r = turn(-a * wide); const mlr_cf rb = turn(a);
    for (int c = -wide; c <= wide; c++) { out[wide + c] = mul(t[mod(c, FFT)], r); r = mul(r, rb); }
}

/* A row's pilot tones and signs: 192, every ninth tone; the two transmit antennas use the even and the odd carriers */
static void pilots(int row, int tone[PILOTS], int8_t sign[PILOTS]) {
    const int pair = row / 2;
    int phase = row % 2 == 0 ? 1903 + 1364 * pair / 3 : 1903 + (pair ? 1364 * (pair - 1) / 3 : -455) - (pair % 3 == 1);
    if (row >= 32) phase += 231;
    for (int t = 0, n = 0; t < TONES; t++) {
        if (mod(carrier(t), 9) != (8 + 3 * pair) % 9) continue;
        tone[n] = t;
        sign[n] = s_pilot[(phase + n) % SEQ] ? 1 : -1;
        n++;
    }
}
/* two[t]: a tone and the one 18 carriers on, multiplied; abs2[t]: how much that is */
static mlr_cf fit(const mlr_cf *two, const float *abs2, int row, float *all) {
    mlr_cf sum = { 0, 0 }; float a = 0;
    for (int k = 0; k < s_twon[row]; k++) {
        const int t = s_two[row][k][0]; const float s = s_twos[row][k];
        sum.re += two[t].re * s; sum.im += two[t].im * s; a += abs2[t];
    }
    *all += a;
    return sum;
}
static void channel(const mlr_cf *y, int row, mlr_cf h[2][TONES]) {
    const int16_t *tone = s_tone[row]; const int8_t *sign = s_sign[row];
    for (int parity = 0; parity < 2; parity++) {
        int at[PILOTS], n = 0;
        mlr_cf raw[PILOTS], p[PILOTS];
        for (int i = 0; i < PILOTS; i++)
            if (mod(carrier(tone[i]), 2) == parity) { at[n] = tone[i]; raw[n++] = scale(y[tone[i]], sign[i]); }
        for (int i = 0; i < n; i++) p[i] = scale(add(add(raw[i ? i - 1 : 0], raw[i]), raw[i + 1 < n ? i + 1 : i]), 1.0f / 3.0f);
        for (int t = 0, i = 0; t < TONES; t++) {
            while (i + 2 < n && t >= at[i + 1]) i++;
            float f = (float)(carrier(t) - carrier(at[i])) / (float)(carrier(at[i + 1]) - carrier(at[i]));
            f = f < 0 ? 0 : f > 1 ? 1 : f;
            h[parity][t] = add(scale(p[i], 1 - f), scale(p[i + 1], f));
        }
    }
}

/* From inside a burst: where its rows begin, which row the first whole one is, and the carrier; by the pilots of four rows. -1: nothing fits */
static int acquire(const mlr_cf *x, int n, int from, int *burst, int *row, double *cfo, double *late, double *fits) {
    static mlr_cf fold[SYM]; static float loud[SYM];
    int rows = (n - from - FFT) / SYM - 1;
    if (rows > 24) rows = 24;
    if (rows < 6) return -1;
    memset(fold, 0, sizeof fold); memset(loud, 0, sizeof loud);
    for (int i = 0; i < rows * SYM; i++) {                 /* where a symbol's end repeats at its start */
        const mlr_cf p = x[from + i], q = x[from + i + FFT];
        fold[i % SYM] = add(fold[i % SYM], cmul(p, q));
        loud[i % SYM] += (power(p) + power(q)) / 2;
    }
    mlr_cf c = { 0, 0 }, best = { 0, 0 }; float l = 0, top = 0; int slot = 0;
    for (int i = 0; i < CP; i++) { c = add(c, fold[i]); l += loud[i]; }
    for (int i = 0; i < SYM; i++) {
        const float s = sqrtf(power(c)) / (l + 1e-20f);
        if (s > top) { top = s; best = c; slot = i; }
        c = add(c, scale(fold[i], -1)); c = add(c, fold[(i + CP) % SYM]);
        l += loud[(i + CP) % SYM] - loud[i];
    }
    *fits = 0;
    if (top < 0.1f) return -1;                             /* noise */
    const double part = atan2(best.im, best.re) / (2 * M_PI) * FS / FFT;
    /* A carrier that is off by whole tones is the same spectrum some places on (and a turn that is the same for all tones, which the products lose): one transform a row */
    enum { WIDE = TONES / 2 + 4 };
    static mlr_cf line[4][2 * WIDE + 1], two[TONES]; static float abs2[TONES]; static mlr_cf sums[9][4][ROWS]; static float alls[9][4][ROWS];
    const int at = from + slot;
    if (at + 4 * SYM + FFT > n) return -1;
    for (int r = 0; r < 4; r++) spectrum(x, at, r, part, line[r], WIDE);
    for (int off = -4; off <= 4; off++) for (int r = 0; r < 4; r++) {
        const mlr_cf *y = line[r] + WIDE + off;
        for (int t = 0; t < TONES; t++) {
            const int k = carrier(t), l = k < 0 && k + 18 >= 0 ? k + 18 + (k + 18 == 0) : k + 18;      /* (no pair of pilots ends on carrier 0) */
            if (l > 864) { two[t] = (mlr_cf){ 0, 0 }; abs2[t] = 0; continue; }
            two[t] = cmul(y[k], y[l]); abs2[t] = sqrtf(power(two[t]));
        }
        for (int row0 = r; row0 + 4 - r <= ROWS; row0++) { alls[off + 4][r][row0] = 0; sums[off + 4][r][row0] = fit(two, abs2, row0, &alls[off + 4][r][row0]); }
    }
    for (int r0 = 0; r0 + 4 <= ROWS; r0++) for (int off = -4; off <= 4; off++) {
        mlr_cf sum = { 0, 0 }; float all = 1e-20f;
        for (int r = 0; r < 4; r++) { sum = add(sum, sums[off + 4][r][r0 + r]); all += alls[off + 4][r][r0 + r]; }
        const float s = sqrtf(power(sum)) / all;
        if (s > *fits) { *fits = s; *burst = at - r0 * SYM; *row = r0; *cfo = part + off * FS / FFT; *late = -atan2(sum.im, sum.re) / (2 * M_PI) * FFT / 18; }
    }
    return *fits < 0.4 ? -1 : 0;
}

static int16_t clip(float v) { return (int16_t)lrintf(v > SOFT ? SOFT : v < -SOFT ? -SOFT : v); }

/* The control banks from the rows that are all there. How many were read right */
static int banks(const mlr_cf *x, int n, int burst, int row, double cfo, double late, mlc_on_message on, void *ctx, int *have) {
    static mlr_cf y[2][TONES], h[2][2][TONES], z[2][DATA];
    static float gain[2][DATA];
    static int16_t air[BANKS][12 * HALF];
    int pairs = (n - burst - 64) / (2 * SYM), right = 0;
    if (pairs > ROWS / 2) pairs = ROWS / 2;
    const int pair0 = (row + 1) / 2;
    int ok[BANKS], any = 0;
    for (int k = 0; k < BANKS; k++) { ok[k] = 1 + 6 * k >= pair0 && 6 + 6 * k < pairs; any += ok[k]; }
    *have = any;
    for (int pair = pair0 < 1 ? 1 : pair0; any && pair < pairs; pair++) {
        const int bank = (pair - 1) / 6;
        if (!ok[bank]) continue;
        for (int r = 0; r < 2; r++) { tones(x, burst, 2 * pair + r, cfo, late, y[r]); channel(y[r], 2 * pair + r, h[r]); }
        const int pa = pair % 3 != 2, pb = !pa;            /* Alamouti, the antennas change carriers from pair to pair (moonlight_rx.c) */
        float mean = 0;
        for (int t = 0, d = 0; t < TONES; t++) {
            if (mod(carrier(t), 9) == (8 + 3 * pair) % 9) continue;
            const float w0 = s_white[mod(1758 + 2 * pair % 32 - carrier(t), SEQ)] ? -1.0f : 1.0f, w1 = s_white[mod(1758 + (2 * pair + 1) % 32 - carrier(t), SEQ)] ? -1.0f : 1.0f;
            const mlr_cf u = scale(y[0][t], w0), v = scale(y[1][t], w1), ha = h[0][pa][t], hb = h[0][pb][t], ga = h[1][pb][t], gb = h[1][pa][t];
            z[0][d] = add(cmul(ha, u), cmul(v, gb)); gain[0][d] = power(ha) + power(gb);
            z[1][d] = add(cmul(hb, u), scale(cmul(v, ga), -1)); gain[1][d] = power(hb) + power(ga);
            mean += gain[0][d] + gain[1][d];
            d++;
        }
        const float k = 0.25f * SOFT / (mean / (2 * DATA) + 1e-20f);
        for (int s = 0; s < 2; s++) for (int d = 0; d < HALF; d++) air[bank][((2 * (pair - 1)) % 12 + s) * HALF + d] = clip(-(z[s][d].re + z[s][d + HALF].re) * k);
    }
    for (int b = 0; b < BANKS; b++) {
        if (!ok[b]) continue;
        uint8_t out[WORDS * K / 8]; int bad = 0;
        memset(out, 0, sizeof out);
        for (int w = 0; w < WORDS && !bad; w++) {
            int16_t llr[N]; uint8_t bits[N];
            for (int i = 0; i < N; i++) { llr[i] = air[b][s_map[w * N + i]]; bits[i] = llr[i] < 0; }
            if (ar8030_ldpc_syndrome(bits, s_target, NULL)) bad = ar8030_ldpc_decode_word(llr, s_target, 16, bits, NULL) != 0;
            for (int i = 0; i < K; i++) { const int at = w * K + i; if (bits[i] ^ s_data[(5097 + at) % 32767]) out[at / 8] |= (uint8_t)(0x80 >> at % 8); }
        }
        if (bad || out[7] != 0x5a || memcmp(out, out + RECORD, HEAD)) continue;     /* two records of 288 with the same head, as in a video bank */
        right++;
        const int len = (int)(((uint32_t)out[3] << 24 | (uint32_t)out[4] << 16 | (uint32_t)out[5] << 8 | out[6]) / 32);
        uint8_t all[2 * (RECORD - HEAD)];
        memcpy(all, out + HEAD, RECORD - HEAD); memcpy(all + RECORD - HEAD, out + RECORD + HEAD, RECORD - HEAD);
        if (len > 4 && len <= (int)sizeof all) mlc_messages(all, len, on, ctx);
    }
    return right;
}

int mlr_read(const mlr_cf *in, int n, double shift, mlc_on_message on, void *ctx, mlr_info *info) {
    static mlr_cf x[MLR_MOST]; static float loud[MLR_MOST / STEP];
    mlr_info none; if (!info) info = &none;
    memset(info, 0, sizeof *info);
    init();
    if (n > MLR_MOST) n = MLR_MOST;
    const mlr_cf by = turn(-2.0 * M_PI * shift / FS); mlr_cf w = { 1, 0 };
    for (int i = 0; i < n; i++) { if (i % 1024 == 0) w = turn(-2.0 * M_PI * shift / FS * i); x[i] = mul(in[i], w); w = mul(w, by); }
    const int blocks = n / STEP; float top = 0;
    for (int k = 0; k < blocks; k++) { loud[k] = 0; for (int j = 0; j < STEP; j++) loud[k] += power(x[k * STEP + j]); if (loud[k] > top) top = loud[k]; }
    int from = 0; while (from < blocks && loud[from] < top / 8) from++;
    int last = -99999, again = 0;
    for (int at = from * STEP; at + 8 * SYM <= n; at += 5600) {   /* a piece may hold the end of one burst and the start of the next */
        int burst, row, have = 0; double cfo, late, fits;
        if (acquire(x, n, at, &burst, &row, &cfo, &late, &fits) != 0) continue;
        const int right = banks(x, n, burst, row, cfo, late, on, ctx, &have);
        if (fits > info->fit) { info->fit = fits; info->cfo_hz = shift + cfo; info->row = row; info->banks = have; }
        if (right) { info->right = right; return right; }
        /* the same burst looked at from further on: seldom better, so three times in all, then on behind it */
        again = burst - last > -400 && burst - last < 400 ? again + 1 : 0; last = burst;
        if (again >= 2 || !have) { const int next = burst + ROWS * SYM - 5600; if (next > at) at = next; }
    }
    return 0;
}
