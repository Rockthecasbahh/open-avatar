/* SPDX-License-Identifier: AGPL-3.0-or-later. See moonlight_rx.h. */
#include "moonlight_rx.h"
#include "../../include/ar8030_phy.h"
#include "../../include/ar8030_rx_wide.h"
#include <math.h>
#include <string.h>

#define FS 22.4e6
enum { SEQ = 2047, BACK = 32, WORDS = ML_BANKS * ML_BANK_WORDS, N = AR8030_LDPC_N, K = AR8030_LDPC_K, SOFT = 2000 };

static uint8_t  s_pilot[SEQ], s_white[SEQ], s_data[32767], s_target[AR8030_LDPC_CHECKS];
static uint32_t s_map[ML_BANK_WORDS * N];
static ml_cf    s_tw[ML_FFT / 2];

/* Only for ml_bench: processor time by stage */
#ifdef ML_TIME
#include <time.h>
double ml_spent[8]; static double s_mark;
static double now(void) { struct timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return t.tv_sec + 1e-9 * t.tv_nsec; }
#define START() (s_mark = now())
#define LAP(k) do { const double t_ = now(); ml_spent[k] += t_ - s_mark; s_mark = t_; } while (0)
#else
#define START() ((void)0)
#define LAP(k) ((void)0)
#endif

void (*ml_on_points)(int, int, const ml_cf *, const float *);
void (*ml_on_user)(int, const uint8_t *, int);
int ml_any_row;

static inline ml_cf mul(ml_cf a, ml_cf b)  { return (ml_cf){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static inline ml_cf cmul(ml_cf a, ml_cf b) { return (ml_cf){ a.re * b.re + a.im * b.im, a.re * b.im - a.im * b.re }; } /* conj(a) b */
static inline ml_cf add(ml_cf a, ml_cf b)  { return (ml_cf){ a.re + b.re, a.im + b.im }; }
static inline ml_cf scale(ml_cf a, float s) { return (ml_cf){ a.re * s, a.im * s }; }
static inline float power(ml_cf a) { return a.re * a.re + a.im * a.im; }
static inline ml_cf turn(double a) { return (ml_cf){ (float)cos(a), (float)sin(a) }; }
static inline int mod(int a, int m) { a %= m; return a < 0 ? a + m : a; }
static inline int carrier(int tone) { return tone < 864 ? tone - 864 : tone - 863; } /* -864..-1, 1..864 */

#ifdef ML_40MHZ
/* The order of a block of 24 rows, 96 code words, found in recordings of the 40 MHz mode: as at 20 MHz, but a block's start moves 4 on from
 * row to row (there 8), from 30 (there 34), a step back comes every 8 stretches of 48 tones (there 4), and the list is entered three rows further on with every tone (there fifteen) */
void ml_order40(uint32_t *at) {
    enum { THIRD = 768 };
    static uint16_t narrow[2 * N], list[THIRD], next[THIRD][97];
    memset(next, 0, sizeof next);
    ar8030_interleaver(0, narrow);                                    /* one bit a step: the place in a third goes by the list alone */
    for (int i = 0; i < N; i++) list[narrow[i] % THIRD] = (uint16_t)(i % THIRD);
    for (int count = 1; count >= 0; count--) {
        for (unsigned p = 0; p < ML_BANK_WORDS * N; p++) {
            const unsigned s = p / 6 / 48, k = p / 6 % 48;
            const unsigned v = (30 + 4 * (s / 32) + 96 - s % 32 / 8 + 48 * (s % 2) + 27 * k) % 96, in = (p + 384 + 240 * (5 - p % 6) + 3 * 48 * 6 * (k + 1)) % THIRD;
            if (count) next[in][v]++; else at[--next[in][v] * THIRD + list[in]] = p;
        }
        for (int in = 0; count && in < THIRD; in++) for (int v = 1; v < 96; v++) next[in][v] = (uint16_t)(next[in][v] + next[in][v - 1]);
    }
}
#endif
void ml_init(void) {
    static const uint8_t p0[11] = { 0,1,0,1,1,0,1,1,1,1,0 }, w0[11] = { 1,1,1,0,1,1,0,1,1,1,0 };
    for (int i = 0; i < SEQ; i++) {
        s_pilot[i] = i < 11 ? p0[i] : s_pilot[i - 2] ^ s_pilot[i - 3] ^ s_pilot[i - 10] ^ s_pilot[i - 11];
        s_white[i] = i < 11 ? w0[i] : s_white[i - 9] ^ s_white[i - 11];
    }
    for (int i = 0; i < 32767; i++) s_data[i] = i < 15 ? 1 : s_data[i - 14] ^ s_data[i - 15];
    for (int i = 0; i < AR8030_LDPC_CHECKS; i++) s_target[i] = i / 96 == 5;
#ifdef ML_40MHZ
    ml_order40(s_map);
#else
    ar8030_interleaver_wide(20, 10, s_map);
#endif
    for (int i = 0; i < ML_FFT / 2; i++) s_tw[i] = turn(-2.0 * M_PI * i / ML_FFT);
}

static void fft(ml_cf *x) {
    for (int i = 1, j = 0; i < ML_FFT; i++) {
        int bit = ML_FFT >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { ml_cf t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= ML_FFT; len <<= 1)
        for (int i = 0; i < ML_FFT; i += len)
            for (int k = 0; k < len / 2; k++) {
                const ml_cf t = mul(x[i + k + len / 2], s_tw[k * (ML_FFT / len)]), u = x[i + k];
                x[i + k] = add(u, t);
                x[i + k + len / 2] = (ml_cf){ u.re - t.re, u.im - t.im };
            }
}

/* One row's tones. The window lies BACK samples inside the prefix; that and `late` samples of delay are taken out again. */
static void tones(const ml_cf *x, int at, int row, double cfo, double late, ml_cf out[ML_TONES]) {
    ml_cf t[ML_FFT];
    const int from = at + row * ML_SYM + ML_CP - BACK;
    const double step = -2.0 * M_PI * cfo / FS;
    ml_cf w = turn(step * (from - at));
    const ml_cf by = turn(step);
    for (int i = 0; i < ML_FFT; i++) { t[i] = mul(x[from + i], w); w = mul(w, by); }
    fft(t);
    for (int k = 0; k < ML_TONES; k++) out[k] = mul(t[mod(carrier(k), ML_FFT)], turn(2.0 * M_PI * carrier(k) * (BACK + late) / ML_FFT));
}

/* A row's pilot tones and signs: 192 of them, every ninth tone. The two transmit antennas use the even and the odd carriers. */
static void pilots(int row, int tone[ML_PILOTS], int8_t sign[ML_PILOTS]) {
    const int pair = row / 2;
    int phase = row % 2 == 0 ? 1903 + 1364 * pair / 3 : 1903 + (pair ? 1364 * (pair - 1) / 3 : -455) - (pair % 3 == 1);
    phase += 231 * (row / 32);
    for (int t = 0, n = 0; t < ML_TONES; t++) {
        if (mod(carrier(t), 9) != (8 + 3 * pair) % 9) continue;
        tone[n] = t;
        sign[n] = s_pilot[(phase + n) % SEQ] ? 1 : -1;
        n++;
    }
}

/* How well a row's pilots fit: neighbours of one antenna against each other, so that neither channel nor timing matters much */
static ml_cf fit(const ml_cf *y, int row, float *all) {
    int tone[ML_PILOTS]; int8_t sign[ML_PILOTS];
    pilots(row, tone, sign);
    ml_cf sum = { 0, 0 };
    for (int i = 0; i + 2 < ML_PILOTS; i++) {
        if (carrier(tone[i + 2]) - carrier(tone[i]) != 18) continue;
        const ml_cf c = scale(cmul(y[tone[i]], y[tone[i + 2]]), (float)(sign[i] * sign[i + 2]));
        sum = add(sum, c);
        *all += sqrtf(power(c));
    }
    return sum;
}

/* h[antenna 0/1 by the carriers' parity][tone] */
static void channel(const ml_cf *y, int row, ml_cf h[2][ML_TONES]) {
    int tone[ML_PILOTS]; int8_t sign[ML_PILOTS];
    pilots(row, tone, sign);
    for (int parity = 0; parity < 2; parity++) {
        int at[ML_PILOTS], n = 0;
        ml_cf raw[ML_PILOTS], p[ML_PILOTS];
        for (int i = 0; i < ML_PILOTS; i++)
            if (mod(carrier(tone[i]), 2) == parity) { at[n] = tone[i]; raw[n++] = scale(y[tone[i]], sign[i]); }
        for (int i = 0; i < n; i++) p[i] = scale(add(add(raw[i ? i - 1 : 0], raw[i]), raw[i + 1 < n ? i + 1 : i]), 1.0f / 3.0f);
        for (int t = 0, i = 0; t < ML_TONES; t++) {
            while (i + 2 < n && t >= at[i + 1]) i++;
            float f = (float)(carrier(t) - carrier(at[i])) / (float)(carrier(at[i + 1]) - carrier(at[i]));
            f = f < 0 ? 0 : f > 1 ? 1 : f;
            h[parity][t] = add(scale(p[i], 1 - f), scale(p[i + 1], f));
        }
    }
}

static int acquire(const ml_cf *const *x, int rx, int n, int from, int to, ml_burst *b, double *late) {
    static ml_cf fold[ML_SYM]; static float loud[ML_SYM];
    if (from < 0) from = 0;
    int rows = 24;   /* fewer in a short piece (a 4 ms snapshot): at least 6 */
    if (from + (rows + 1) * ML_SYM + ML_FFT > n) rows = (n - from - ML_FFT) / ML_SYM - 1;
    if (rows < 6) return -1;
    /* Where a symbol's end repeats at its start, over many symbols */
    memset(fold, 0, sizeof fold); memset(loud, 0, sizeof loud);
    for (int a = 0; a < rx; a++)
        for (int i = 0; i < rows * ML_SYM; i++) {
            const ml_cf p = x[a][from + i], q = x[a][from + i + ML_FFT];
            fold[i % ML_SYM] = add(fold[i % ML_SYM], cmul(p, q));
            loud[i % ML_SYM] += (power(p) + power(q)) / 2;
        }
    ml_cf c = { 0, 0 }, best = { 0, 0 }; float l = 0, top = 0; int slot = 0;
    for (int i = 0; i < ML_CP; i++) { c = add(c, fold[i]); l += loud[i]; }
    for (int i = 0; i < ML_SYM; i++) {
        const float s = sqrtf(power(c)) / (l + 1e-20f);
        if (s > top) { top = s; best = c; slot = i; }
        c = add(c, scale(fold[i], -1)); c = add(c, fold[(i + ML_CP) % ML_SYM]);
        l += loud[(i + ML_CP) % ML_SYM] - loud[i];
    }
    const double part = atan2(best.im, best.re) / (2 * M_PI) * FS / ML_FFT;
    /* Which symbol is row 0, and how many whole tones the carrier is off: only the right pair fits the pilots */
    b->coherence = 0;
    static ml_cf y[ML_TONES];
    b->row_first = 0;
    if (ml_any_row) {
        /* A piece from inside a burst (snapshots): which row its first whole symbol is, by the pilots of four rows */
        static ml_cf yy[9][4][ML_MAX_RX][ML_TONES];
        int at = from + slot; if (at < 0) at += ML_SYM;
        if (at + 4 * ML_SYM + ML_FFT > n) return -1;
        for (int off = -4; off <= 4; off++) for (int r = 0; r < 4; r++) for (int a = 0; a < rx; a++)
            tones(x[a], at, r, part + off * FS / ML_FFT, 0, yy[off + 4][r][a]);
        for (int r0 = 0; r0 + 4 <= ML_ROWS; r0++) for (int off = -4; off <= 4; off++) {
            ml_cf sum = { 0, 0 }; float all = 1e-20f;
            for (int a = 0; a < rx; a++) for (int r = 0; r < 4; r++) sum = add(sum, fit(yy[off + 4][r][a], r0 + r, &all));
            const float s = sqrtf(power(sum)) / all;
            if (s > b->coherence) { b->coherence = s; b->at = at - r0 * ML_SYM; b->row_first = r0; b->cfo_hz = (float)(part + off * FS / ML_FFT); *late = -atan2(sum.im, sum.re) / (2 * M_PI) * ML_FFT / 18; }
        }
        return b->coherence < 0.4f ? -1 : 0;
    }
    for (int at = from + slot; at < to; at += ML_SYM) {
        if (at + 4 * ML_SYM + ML_FFT > n) break;
        for (int off = -4; off <= 4; off++) {
            const double cfo = part + off * FS / ML_FFT;
            ml_cf sum = { 0, 0 }; float all = 1e-20f;
            for (int a = 0; a < rx; a++) for (int r = 0; r < 4; r++) { tones(x[a], at, r, cfo, 0, y); sum = add(sum, fit(y, r, &all)); }
            const float s = sqrtf(power(sum)) / all;
            if (s > b->coherence) { b->coherence = s; b->at = at; b->cfo_hz = (float)cfo; *late = -atan2(sum.im, sum.re) / (2 * M_PI) * ML_FFT / 18; }
        }
    }
    return b->coherence < 0.4f ? -1 : 0;
}

static int16_t clip(float v) { return (int16_t)lrintf(v > SOFT ? SOFT : v < -SOFT ? -SOFT : v); }

int ml_receive(const ml_cf *const *x, int rx, int n, int from, int to, int max_passes, ml_burst *b) {
    static ml_cf y[2][ML_MAX_RX][ML_TONES], h[2][ML_MAX_RX][2][ML_TONES], z[2][ML_DATA];
    static float gain[2][ML_DATA];
    static int16_t air[ML_BANKS][ML_BANK_WORDS * N];
    double late = 0;
    memset(b, 0, sizeof *b);
    START();
    if (acquire(x, rx, n, from, to, b, &late)) return -1;
    /* A burst may be cut off (snapshots): the pairs that are whole, and the banks they fill (bank k: pairs 1 + 6 k .. 6 + 6 k) */
    int pairs = (n - b->at - 64) / (2 * ML_SYM);
    if (pairs > ML_ROWS / 2) pairs = ML_ROWS / 2;
    const int pair0 = (b->row_first + 1) / 2;          /* the first pair whose two rows are both in the samples */
    b->banks_have = 0;
    for (int k = 0; k < ML_BANKS; k++) { b->bank_ok[k] = 1 + ML_BANK_ROWS / 2 * k >= pair0 && ML_BANK_ROWS / 2 * (k + 1) < pairs; b->banks_have += b->bank_ok[k]; }
    if (b->banks_have < 1) return -1;
    LAP(0);
    double off = 0; long points = 0;

    for (int pair = pair0; pair < pairs; pair++) {
        for (int r = 0; r < 2; r++) for (int a = 0; a < rx; a++) {
            tones(x[a], b->at, 2 * pair + r, b->cfo_hz, late, y[r][a]);
            LAP(1);
            channel(y[r][a], 2 * pair + r, h[r][a]);
            LAP(2);
        }
        /* The antennas change carriers from pair to pair and within one. A is the one that sends the first symbol first. */
        const int pa = pair % 3 != 2, pb = !pa;
        int used[ML_DATA]; float white[2][ML_DATA];
        for (int t = 0, d = 0; t < ML_TONES; t++) {
            if (mod(carrier(t), 9) == (8 + 3 * pair) % 9) continue;
            used[d] = t;
            for (int r = 0; r < 2; r++) white[r][d] = s_white[mod(1758 + (2 * pair + r) % 32 - carrier(t), SEQ)] ? -1.0f : 1.0f;
            d++;
        }
        /* Alamouti: row 0 is hA A + hB B, row 1 is hB A* - hA B*. The signs were these in all pairs of the recording. They must not be
         * estimated by comparing the two rows: with one receiver B's share cancels A's in that sum. */
        float mean = 0;
        for (int d = 0; d < ML_DATA; d++) {
            const int t = used[d];
            ml_cf p[2][2] = { { { 0, 0 } } }; float g[2] = { 0, 0 };
            for (int a = 0; a < rx; a++) {
                const ml_cf u = scale(y[0][a][t], white[0][d]), v = scale(y[1][a][t], white[1][d]);
                const ml_cf *ha = &h[0][a][pa][t], *hb = &h[0][a][pb][t], *ga = &h[1][a][pb][t], *gb = &h[1][a][pa][t];
                p[0][0] = add(p[0][0], cmul(*ha, u)); p[0][1] = add(p[0][1], cmul(v, *gb)); g[0] += power(*ha) + power(*gb);
                p[1][0] = add(p[1][0], cmul(*hb, u)); p[1][1] = add(p[1][1], cmul(v, *ga)); g[1] += power(*hb) + power(*ga);
            }
            z[0][d] = add(p[0][0], p[0][1]);
            z[1][d] = add(p[1][0], scale(p[1][1], -1));
            for (int s = 0; s < 2; s++) { gain[s][d] = g[s]; mean += g[s]; }
        }
        mean /= 2 * ML_DATA;
        LAP(3);
        if (ml_on_points) for (int s = 0; s < 2; s++) ml_on_points(pair, s, z[s], gain[s]);
        if (pair == 0) {
            for (int s = 0; s < 2; s++) for (int i = 0; i < 384; i++) {
                float sum = 0; int neg = 0;
                for (int c = 0; c < 4; c++) { const float v = z[s][i + 384 * c].re; sum += v; neg += v < 0; }
                b->header_split += neg < 4 - neg ? neg : 4 - neg;
                if (sum < 0) b->header[s][i / 8] |= (uint8_t)(0x80 >> i % 8);
            }
            continue;
        }
        /* Soft values: products are not divided by the gain, so a faded tone counts less by itself */
        const int row = 2 * (pair - 1), bank = row / ML_BANK_ROWS;
        if (pair == 0 ? 0 : !b->bank_ok[bank]) continue;
        const float unit = 1.0f / sqrtf(42.0f), k = 0.75f * SOFT / (7 * unit) / mean;
        for (int s = 0; s < 2; s++) for (int d = 0; d < ML_DATA; d++) {
            int16_t *to_air = &air[bank][((row % ML_BANK_ROWS + s) * ML_DATA + d) * 6];
            for (int q = 0; q < 2; q++) {
                const float v = q ? z[s][d].im : z[s][d].re, g = gain[s][d], size = fabsf(v) - 4 * unit * g;
                to_air[3 * q] = clip((q ? v : -v) * k);
                to_air[3 * q + 1] = clip(-size * k);
                to_air[3 * q + 2] = clip((2 * unit * g - fabsf(size)) * k);
                const float w = v / (g * unit + 1e-20f);
                float near = 2 * floorf(w / 2) + 1; near = near > 7 ? 7 : near < -7 ? -7 : near;
                off += (w - near) * (w - near) / 42; 
            }
            points++;
        }
        LAP(4);
    }
    b->evm = (float)sqrt(off / points);

    for (int bank = 0; bank < ML_BANKS; bank++) if (b->bank_ok[bank]) for (int w = 0; w < ML_BANK_WORDS; w++) {
        int16_t llr[N]; uint8_t bits[N];
        for (int i = 0; i < N; i++) { llr[i] = air[bank][s_map[w * N + i]]; bits[i] = llr[i] < 0; }
        LAP(5);
        int bad = ar8030_ldpc_syndrome(bits, s_target, NULL), passes = 0;
        for (int most = 1; bad && most <= max_passes; most = most < 4 ? most + 1 : most * 2) {
            passes = most;
            bad = ar8030_ldpc_decode_word(llr, s_target, most, bits, NULL);
        }
        LAP(6);
        b->bad_words += bad != 0; b->passes += passes;
        if (passes > b->max_passes) b->max_passes = passes;
        for (int i = 0; i < K; i++) {
            const int at = w * K + i;
            if (bits[i] ^ s_data[(5097 + at) % 32767]) b->bank[bank][at / 8] |= (uint8_t)(0x80 >> at % 8);
        }
        LAP(7);
    }
    return 0;
}

int ml_bank_video(const uint8_t bank[ML_BANK_BYTES], uint8_t *out, int *seq) {
    enum { RECORDS = ML_BANK_BYTES / 288, RECORD = 288, HEAD = 8, MOST = RECORDS * (RECORD - HEAD) };
    if (bank[7] != 0x5a) return -1;
    for (int r = 1; r < RECORDS; r++) if (memcmp(bank, bank + r * RECORD, HEAD)) return -1;
    const uint32_t length = (uint32_t)bank[1] << 8 | bank[2];
    const uint32_t offset = ((uint32_t)bank[3] << 24 | (uint32_t)bank[4] << 16 | (uint32_t)bank[5] << 8 | bank[6]) / 32;
    if (offset > MOST || length > MOST - offset) return -1;
    uint8_t all[MOST];
    for (int r = 0; r < RECORDS; r++) memcpy(all + r * (RECORD - HEAD), bank + r * RECORD + HEAD, RECORD - HEAD);
    for (uint32_t i = offset + length; i < MOST; i++) if (all[i]) return -1;
    memcpy(out, all + offset, length);
    *seq = bank[0];
    if (ml_on_user) ml_on_user(bank[0], all, (int)offset);
    return (int)length;
}
