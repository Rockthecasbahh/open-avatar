/* See ml_wide_host.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_wide_host.h"
#include "ml_ldpc8.h"
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <time.h>
#include <unistd.h>

#include "ar8030_phy.h"                          /* fpvOS's interleaver: here for the list of places in a third of a word */
#include "ar8030_rx_wide.h"                      /* its order at 20 MHz is the Moonlight's there */

enum { THIRD = 768, K = 1152 };
/* [narrow] first in all of them */
static uint16_t s_bit[2][8][48][6];         /* bit of the word: by stretch of 48 tones (mod 8), tone in it, bit of the tone */
static uint8_t  s_first[2][MLWH_N], s_third[2][3];   /* the line word 0 takes it from; the eighths of a stretch in each third, bits */
static uint8_t  s_mask[MLWH_BYTES];         /* the scrambler's bits */

/* 16-QAM [0], QPSK [1]: the tone's place in a third and which of the two (16-QAM) that have it, x THIRD; the line of the first even and odd word */
static uint16_t s_bit2[2][2][8][48][6];
static uint8_t  s_first2[2][2][2][MLWH_N], s_eighth[2][2][2];   /* [..][which]: the eighths of a stretch it is in, bits */

/* Where bit i of word v is on the air: row x 1536 x held + data tone x held + bit, held = 6, 4, 2 bits a tone (dsp/moonlight/moonlight_rx.c ml_order40()) */
static void order(uint32_t *at, int narrow20, unsigned held) {
    if (narrow20) { (void)ar8030_interleaver_wide(20, held == 6 ? 10 : held == 4 ? 6 : 3, at); return; }
    uint16_t *narrow = calloc(2 * MLWH_N, 2), (*next)[97] = calloc(THIRD, sizeof *next), list[THIRD];
    if (narrow && next) {
        (void)ar8030_interleaver(0, narrow);
        for (int i = 0; i < MLWH_N; i++) list[narrow[i] % THIRD] = (uint16_t)(i % THIRD);
        for (int count = 1; count >= 0; count--) {
            for (unsigned p = 0; p < 16 * held * MLWH_N; p++) {
                const unsigned s = p / held / 48, k = p / held % 48;
                const unsigned v = (30 + 4 * (s / 32) + 96 - s % 32 / 8 + 48 * (s % 2) + 27 * k) % 96, in = (p + 384 + 240 * (held - 1 - p % held) + 3 * 48 * held * (k + 1)) % THIRD;
                if (count) next[in][v]++; else at[--next[in][v] * THIRD + list[in]] = p;
            }
            for (int in = 0; count && in < THIRD; in++) for (int v = 1; v < 96; v++) next[in][v] = (uint16_t)(next[in][v] + next[in][v - 1]);
        }
    }
    free(narrow); free(next);
}

/* The tables for 16-QAM (held 4) and QPSK (2); -1 if the order is not as ml_wide_host.h says */
static int init2(uint32_t *at, int nar, unsigned held) {
    const unsigned m = held == 2, kinds = held / 2, lines = nar ? 48 : 96;
    order(at, nar, held);
    memset(s_bit2[nar][m], 0xff, sizeof s_bit2[nar][m]);
    for (unsigned w = 0; w < (unsigned)mlwh_count(nar, (int)held); w++) for (unsigned i = 0; i < MLWH_N; i++) {
        const uint32_t p = at[w * MLWH_N + i];
        const unsigned tone = p / held % MLWH_DATA, s = tone / 48 % 8, k = tone % 48, b = p % held, line = 4 * (p / held / MLWH_DATA) + 3 - tone / 384;
        const unsigned which = (w % kinds + i / THIRD) % kinds;
        uint16_t *to = &s_bit2[nar][m][s][k][3 * (b / (held / 2)) + b % (held / 2)];     /* (in the three values of a 64-QAM axis) */
        if (*to == 0xffffu) { *to = (uint16_t)(which * THIRD + i % THIRD); s_eighth[nar][m][which] |= (uint8_t)(1u << s); }
        if (*to != which * THIRD + i % THIRD) return -1;
        if (w < kinds) s_first2[nar][m][w][i] = (uint8_t)line;
        if (line != (s_first2[nar][m][w % kinds][i] + 3 * (w / kinds)) % lines) return -1;
    }
    return 0;
}
/* ... and for 64-QAM */
static int init3(uint32_t *at, int nar) {
    const unsigned lines = nar ? 48 : 96;
    order(at, nar, 6);
    for (int i = 0; i < MLWH_N; i++) {
        const unsigned s = at[i] / 6 % MLWH_DATA / 48, k = at[i] / 6 % 48, b = at[i] % 6;
        s_bit[nar][s % 8][k][b] = (uint16_t)i;
        s_third[nar][i / THIRD] |= (uint8_t)(1u << s % 8);
        for (unsigned v = 0; v < lines; v++) {
            const uint32_t p = at[v * MLWH_N + (unsigned)i];
            const unsigned sv = p / 6 % MLWH_DATA / 48, line = 4 * (p / 6 / MLWH_DATA) + 3 - sv / 8;
            if (v == 0) s_first[nar][i] = (uint8_t)line;
            if (sv % 8 != s % 8 || p / 6 % 48 != k || p % 6 != b || line != (s_first[nar][i] + v) % lines) return -1;
        }
    }
    return 0;
}

int mlwh_init(void) {
    static int done;
    if (done) return done > 0 ? 0 : -1;
    uint32_t *at = calloc(MLWH_WORDS * MLWH_N, 4);
    if (!at) return -1;
    done = 1;
    for (int nar = 0; nar < 2; nar++) if (init2(at, nar, 4) || init2(at, nar, 2) || init3(at, nar)) done = -1;
    free(at);
    uint8_t *data = malloc(32767);
    if (!data) { done = 0; return -1; }
    for (int i = 0; i < 32767; i++) data[i] = i < 15 ? 1 : data[i - 14] ^ data[i - 15];
    memset(s_mask, 0, sizeof s_mask);
    for (int i = 0; i < 8 * MLWH_BYTES; i++) if (data[(5097 + i) % 32767]) s_mask[i / 8] |= (uint8_t)(0x80 >> i % 8);
    free(data);
    return done > 0 ? 0 : -1;
}

/* Every ninth tone is a pilot; the places leave out the tone at 0 Hz, so in the upper half they lie one earlier */
void mlwh_row(uint32_t to[MLWH_DATA], const uint32_t *from, int pair) {
    if (!from) { for (int i = 0; i < MLWH_DATA; i++) to[i] = 0x42104210u; return; }     /* 16 in each */
    const int c0 = (8 + 3 * ((1 + pair) % 3)) % 9;
    for (int h = 0; h < 2; h++) {
        const int c = h ? (c0 + 8) % 9 : c0;
        const uint32_t *x = from + h * (MLWH_TONES / 2);
        uint32_t *y = to + h * (MLWH_DATA / 2);
        memcpy(y, x, 4u * (unsigned)c);
        y += c; x += c + 1;
        for (int j = 0; j < 95; j++, x += 9, y += 8) { vst1q_u32(y, vld1q_u32(x)); vst1q_u32(y + 4, vld1q_u32(x + 4)); }
        memcpy(y, x, 4u * (unsigned)(8 - c));
    }
}

/* Clean tones lie half a distance of two neighbours from a border: 0.154, 0.316 and 0.707 of the DSP's unit, which is 10.9 steps */
static const uint8_t k_centre[4] = { 0, 123, 55, 27 };         /* x 16; by mod / 2 */
unsigned mlwh_noise(const uint32_t *x, int mod) {
    /* the two axes' halves of a word are alike: eight values at a time. (24 a lane, at most 229 each) */
    const int16x8_t in = vdupq_n_s16((int16_t)(-5 * (mod / 2 - 1)));
    const uint16x8_t five = vdupq_n_u16(31), mid = vdupq_n_u16(16), c = vdupq_n_u16(k_centre[mod / 2]);
    uint16x8_t sum = vdupq_n_u16(0);
    for (int i = 0; i < MLWH_PIECE; i += 4)
        sum = vabaq_u16(sum, vshlq_n_u16(vabdq_u16(vandq_u16(vshlq_u16(vreinterpretq_u16_u32(vld1q_u32(x + i)), in), five), mid), 4), c);
    return vaddlvq_u16(sum) * 16u / (2u * MLWH_PIECE);
}
/* From where a piece counts half and from where nothing (tried with packets of other senders laid over recorded banks). The measure folds back: from a noise of half a distance on it
 * hardly grows until the values leave the grid, so a middling packet is not told from a weak signal; there a half is right for both.
 * QPSK and 16-QAM go without the half step, 64-QAM's begins later (280 until 0.8.4): a weak signal without any packet was read 2 to 3 dB worse with it. Not later than 360: at a strong packet the DSP's own
 * measure of the noise has the values so small that this one stops at 432 */
static const uint16_t k_less[4][2] = { { 0 }, { 1600, 1600 }, { 830, 830 }, { 360, 440 } };
int mlwh_weigh(uint32_t *row, int mod) {
    const uint16_t *k = k_less[mod / 2];
    int less = 0;
    for (uint32_t *x = row; x < row + MLWH_DATA; x += MLWH_PIECE) {
        const unsigned d = mlwh_noise(x, mod);
        if (d < k[0]) continue;
        less++;
        if (d >= k[1]) for (int i = 0; i < MLWH_PIECE; i += 4) vst1q_u32(x + i, vdupq_n_u32(0x42104210u));
        else for (int i = 0; i < MLWH_PIECE; i += 4)        /* half of v - 16, in five bits: (v + 16) / 2, all six at once */
            vst1q_u32(x + i, vaddq_u32(vandq_u32(vshrq_n_u32(vld1q_u32(x + i), 1), vdupq_n_u32(0x3def3defu)), vdupq_n_u32(0x21082108u)));
    }
    return less;
}

/* The goggles' cores share 256 KB of cache, a bank's values are 221 KB, and memory is slow: so a third of the positions at a time (tones e = 0..2, 2..5 or 5..7 of a stretch's eight, nothing
 * else goes there), sorted by bit and line in 86 KB of the thread's own, and from there turned over into the words */
enum { LINES = 96, LINES20 = 48, MORE = 16, MORE3 = 48 };           /* the lines and behind them the first 16 or, for every third, 48 again */
typedef struct { int8_t at[THIRD * (LINES + MORE3)]; } __attribute__((aligned(64))) sorted;
static inline __attribute__((always_inline)) void sort_eighth(int8_t *s, const int lines, const int length, const uint16_t bit[8][48][6], int third, int e, const uint32_t (*rows)[MLWH_DATA]) {
    const int8x16_t mid = vdupq_n_s8(16); const uint8x16_t five = vdupq_n_u8(31);
    for (int k0 = 0; k0 < 48; k0 += 16) {
        for (int g = 0; g < lines / 16; g++) {
            const uint32_t *x[4];
            for (int j = 0; j < 4; j++) { x[j] = rows[4 * g + j] + 48 * e + k0; if (g < lines / 16 - 1) for (int m = 0; m < 4; m++) __builtin_prefetch(x[j] + 4 * MLWH_DATA + 384 * m); }
            for (int k = 0; k < 16; k += 4) {
                uint32x4_t t[4][4];                 /* [tone][lines 4 j .. 4 j + 3] */
#pragma clang loop unroll(full)
                for (int j = 0; j < 4; j++) {
                    const uint32x4_t a = vld1q_u32(x[j] + k + 384 * 3), b = vld1q_u32(x[j] + k + 384 * 2), c = vld1q_u32(x[j] + k + 384), d = vld1q_u32(x[j] + k);
                    const uint32x4_t p = vtrn1q_u32(a, b), q = vtrn2q_u32(a, b), r = vtrn1q_u32(c, d), u = vtrn2q_u32(c, d);
                    t[0][j] = vreinterpretq_u32_u64(vtrn1q_u64(vreinterpretq_u64_u32(p), vreinterpretq_u64_u32(r)));
                    t[1][j] = vreinterpretq_u32_u64(vtrn1q_u64(vreinterpretq_u64_u32(q), vreinterpretq_u64_u32(u)));
                    t[2][j] = vreinterpretq_u32_u64(vtrn2q_u64(vreinterpretq_u64_u32(p), vreinterpretq_u64_u32(r)));
                    t[3][j] = vreinterpretq_u32_u64(vtrn2q_u64(vreinterpretq_u64_u32(q), vreinterpretq_u64_u32(u)));
                }
                for (int i = 0; i < 4; i++) for (int h = 0; h < 2; h++) {
                    const uint16x8_t w0 = vreinterpretq_u16_u32(t[i][0]), w1 = vreinterpretq_u16_u32(t[i][1]), w2 = vreinterpretq_u16_u32(t[i][2]), w3 = vreinterpretq_u16_u32(t[i][3]);
                    const uint16x8_t lo = h ? vuzp2q_u16(w0, w1) : vuzp1q_u16(w0, w1), hi = h ? vuzp2q_u16(w2, w3) : vuzp1q_u16(w2, w3);
                    const uint8x16_t f[3] = { vandq_u8(vcombine_u8(vmovn_u16(lo), vmovn_u16(hi)), five), vandq_u8(vcombine_u8(vshrn_n_u16(lo, 5), vshrn_n_u16(hi, 5)), five),
                                              vshrq_n_u8(vandq_u8(vcombine_u8(vshrn_n_u16(lo, 8), vshrn_n_u16(hi, 8)), vdupq_n_u8(124)), 2) };
                    for (int b = 0; b < 3; b++) {
                        const unsigned n = bit[e][k0 + k + i][3 * h + b] - (unsigned)(THIRD * third);
                        if (n >= THIRD) continue;
                        int8_t *to = s + (size_t)n * (size_t)length;
                        const int8x16_t y = vsubq_s8(vreinterpretq_s8_u8(f[b]), mid);
                        vst1q_s8(to + 16 * g, y);
                        if (16 * g + lines < length) vst1q_s8(to + lines + 16 * g, y);
                    }
                }
            }
        }
    }
}

/* 16 vectors of 16 bytes turned over: x[n] byte w to out[w] byte n */
static inline __attribute__((always_inline)) void turn16(int8x16_t x[16]) {
    int8x16_t y[16];
#define TURN(to, from) _Pragma("clang loop unroll(full)") for (int i = 0; i < 8; i++) { to[2 * i] = vzip1q_s8(from[i], from[i + 8]); to[2 * i + 1] = vzip2q_s8(from[i], from[i + 8]); }
    TURN(y, x) TURN(x, y) TURN(y, x) TURN(x, y)
#undef TURN
}
static inline __attribute__((always_inline)) void turn_third(mlwh_soft *to, const int nar, int third, const sorted *s) {
    const int lines = nar ? LINES20 : LINES, length = lines + MORE;
    const uint8_t *line = s_first[nar] + THIRD * third;
    for (int i0 = 0; i0 < THIRD; i0 += 64) for (int g = 0; g < lines / 16; g++) {
        int8_t (*l)[MLWH_N] = to->llr + 16 * g;
        if (i0 + 64 < THIRD) for (int n = 0; n < 16; n++) __builtin_prefetch(l[n] + THIRD * third + i0 + 64, 1);
        for (int i = i0; i < i0 + 64; i += 16) {
            int8x16_t x[16];
#pragma clang loop unroll(full)
            for (int n = 0; n < 16; n++) { const int q = line[i + n] + 16 * g; x[n] = vld1q_s8(s->at + (i + n) * length + (q >= lines ? q - lines : q)); }
            turn16(x);
#pragma clang loop unroll(full)
            for (int n = 0; n < 16; n++) vst1q_s8(l[n] + THIRD * third + i, x[n]);
        }
    }
}
/* 16-QAM and QPSK: word kinds x j + e has the line first + 3 j */
static inline __attribute__((always_inline)) void turn_threes(mlwh_soft *to, const int nar, int m, int which, const sorted *s) {
    const int kinds = m ? 1 : 2, lines = nar ? LINES20 : LINES, length = lines + MORE3;
    for (int e = 0; e < kinds; e++) for (int t = 0; t < 3; t++) {
        if ((e + t) % kinds != which) continue;
        const uint8_t *line = s_first2[nar][m][e] + THIRD * t;
        for (int i = 0; i < THIRD; i += 16) for (int g = 0; g < lines / 48; g++) {
            int8x16_t x[16];
            for (int n = 0; n < 16; n++) x[n] = vld3q_s8(s->at + (i + n) * length + (line[i + n] + 48 * g) % lines).val[0];
            turn16(x);
            for (int n = 0; n < 16; n++) vst1q_s8(to->llr[kinds * (16 * g + n) + e] + THIRD * t + i, x[n]);
        }
    }
}
static inline __attribute__((always_inline)) void sort_bank(mlwh_soft *to, const int nar, int mod, int piece, const uint32_t (*rows)[MLWH_DATA]) {
    static __thread sorted s;
    const int lines = nar ? LINES20 : LINES, m = mod == 2;
    if (mod == 6) {
        for (int e = 0; e < 8; e++) if (s_third[nar][piece] >> e & 1u) sort_eighth(s.at, lines, lines + MORE, s_bit[nar], piece, e, rows);
        turn_third(to, nar, piece, &s);
        return;
    }
    for (int e = 0; e < 8; e++) if (s_eighth[nar][m][piece] >> e & 1u) sort_eighth(s.at, lines, lines + MORE3, s_bit2[nar][m], piece, e, rows);
    turn_threes(to, nar, m, piece, &s);
}
void mlwh_sort(mlwh_soft *to, int narrow, int mod, int piece, const uint32_t (*rows)[MLWH_DATA]) {
    if (narrow) sort_bank(to, 1, mod, piece, rows); else sort_bank(to, 0, mod, piece, rows);
}

int mlwh_words(const mlwh_soft *s, int part, int passes, int most, uint8_t bytes[MLWH_BYTES], int *used, int *tried, uint32_t *wrong, int put[3]) {
    static __thread ml8_work w;
    int bad = 0;
    for (int n = 16 * part; n < 16 * part + 16; n++) {
        uint8_t *out = bytes + n * (K / 8); const uint8_t *mask = s_mask + n * (K / 8);
        if (n + 1 < MLWH_WORDS) for (int i = 0; i < MLWH_N; i += 64) __builtin_prefetch(s->llr[n + 1] + i, 0, 2);
        const int took = ml8_decode_packed(&w, s->llr[n], passes, out);
        bad += took < 0; *wrong |= (uint32_t)(took < 0) << (n & 31); *used += took < 0 ? passes : took; ++*tried;
        if (bad >= most) break;
        if (!(n & 7) && took > 0) { put[0] += ml8_put_right(&w, s->llr[n], &put[2]); put[1]++; }
        for (int i = 0; i < K / 8; i += 16) vst1q_u8(out + i, veorq_u8(vld1q_u8(out + i), vld1q_u8(mask + i)));
    }
    return bad;
}

int mlwh_video(const uint8_t bank[MLWH_BYTES], int words, uint8_t all[MLWH_VIDEO_MOST], const uint8_t **video, int *seq, int *users) {
    enum { RECORD = 288, HEAD = 8 };
    const int records = words / 2; const uint32_t room = (uint32_t)records * (RECORD - HEAD);
    *users = 0;
    if (bank[7] != 0x5a) return -1;
    for (int r = 1; r < records; r++) if (memcmp(bank, bank + r * RECORD, HEAD)) return -1;
    const uint32_t length = (uint32_t)bank[1] << 8 | bank[2];
    const uint32_t offset = ((uint32_t)bank[3] << 24 | (uint32_t)bank[4] << 16 | (uint32_t)bank[5] << 8 | bank[6]) / 32;
    if (offset > room || length > room - offset) return -1;
    for (int r = 0; r < records; r++) memcpy(all + r * (RECORD - HEAD), bank + r * RECORD + HEAD, RECORD - HEAD);
    for (uint32_t i = offset + length; i < room; i++) if (all[i]) return -1;
    *video = all + offset; *users = (int)offset; *seq = bank[0];
    return (int)length;
}

int mlwh_video_part(const uint8_t *bank, int words, const uint32_t wrong[3], uint8_t *all, const uint8_t **video, int *length, int *seq, uint16_t runs[MLWH_RUNS][2]) {
    enum { RECORD = 288, HEAD = 8, HOLDS = RECORD - HEAD };
    const int records = words / 2; const uint32_t room = (uint32_t)records * HOLDS;
    uint64_t lost = 0; int first = -1;
    for (int r = 0; r < records; r++) if (wrong[r / 16] >> (2 * (r % 16)) & 3u) lost |= 1ull << r; else if (first < 0) first = r;
    if (first < 0) return -1;
    const uint8_t *h = bank + first * RECORD;
    if (h[7] != 0x5a) return -1;
    for (int r = first + 1; r < records; r++) if (!(lost >> r & 1u) && memcmp(h, bank + r * RECORD, HEAD)) return -1;
    const uint32_t n = (uint32_t)h[1] << 8 | h[2], offset = ((uint32_t)h[3] << 24 | (uint32_t)h[4] << 16 | (uint32_t)h[5] << 8 | h[6]) / 32;
    if (offset > room || n > room - offset) return -1;
    int k = 0; uint32_t to = 0;             /* of the last run */
    for (int r = 0; r < records; r++) {
        if (lost >> r & 1u) continue;
        memcpy(all + r * HOLDS, bank + r * RECORD + HEAD, HOLDS);
        uint32_t a = (uint32_t)r * HOLDS, b = a + HOLDS;
        for (uint32_t i = a > offset + n ? a : offset + n; i < b; i++) if (all[i]) return -1;
        if (a < offset) a = offset;
        if (b > offset + n) b = offset + n;
        if (a >= b) continue;
        a -= offset; b -= offset;
        if (k && to == a) runs[k - 1][1] = (uint16_t)b;
        else { if (k == MLWH_RUNS) return -1; runs[k][0] = (uint16_t)a; runs[k++][1] = (uint16_t)b; }
        to = b;
    }
    *video = all + offset; *length = (int)n; *seq = h[0];
    return k;
}

/* ---- the threads */
static uint64_t us(clockid_t c) { struct timespec t; clock_gettime(c, &t); return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u; }

enum { WEIGHS = 4 };                         /* pieces of the first two steps, six rows each (20 MHz: three) */
static int rows_of(const mlwh_job *j) { return j->out.narrow ? MLWH_ROWS / 2 : MLWH_ROWS; }
enum { WEIGH, PART, SORT, WORDS };          /* the steps; PART only for a bank with out.part: there WEIGH measures, and PART makes the values smaller */
static int parts(const mlwh_job *j) { return j->step == WORDS ? mlwh_count(j->out.narrow, j->out.mod) / 16 : j->step == SORT ? j->out.mod / 2 : WEIGHS; }
/* The next piece of the oldest bank that has one: 8 x step + part, or -1 (locked) */
static int give(mlwh_pool *p, mlwh_job **of) {
    for (uint32_t i = p->out; i != p->in; i++) {
        mlwh_job *j = &p->jobs[i % MLWH_QUEUE];
        if (j->state != 1 || !j->closed || j->given == parts(j)) continue;
        *of = j;
        return 8 * j->step + j->given++;
    }
    return -1;
}
typedef struct { mlwh_pool *p; int k; } who;
static void *run(void *arg) {
    who me = *(who *)arg; mlwh_pool *p = me.p;
    free(arg);
    pthread_mutex_lock(&p->mu);
    while (!p->stop) {
        mlwh_job *j = NULL;
        const int what = give(p, &j), late = p->in - p->out > 5u;                      /* (more than a burst behind: no long tries on hopeless words) */
        if (what < 0) { p->cpu_us[me.k] = us(CLOCK_THREAD_CPUTIME_ID); pthread_cond_wait(&p->cv, &p->mu); continue; }
        pthread_mutex_unlock(&p->mu);
        const int each = rows_of(j) / WEIGHS;
        int bad = 0, used = 0, tried = 0, less = 0, put[3] = { 0, 0, 0 }; uint32_t wrong = 0; const int step = what / 8, part = what % 8;
        const int before = __atomic_load_n(&j->out.bad, __ATOMIC_RELAXED);
        if (step <= PART && j->out.part) {
            for (int r = part * each; r < (part + 1) * each; r++) if (j->out.have >> r / 2 & 1u) { if (step == WEIGH) mlpt_measure(&j->part, r, j->rows[r], j->out.mod); else mlpt_apply(&j->part, r, j->rows[r]); }
            if (step == WEIGH && __atomic_add_fetch(&j->part.measured, 1, __ATOMIC_ACQ_REL) == WEIGHS) less = mlpt_judge(&j->part, j->out.have, j->out.mod);      /* (the last one, before it says that it is done) */
        } else if (step == WEIGH) { for (int r = part * each; r < (part + 1) * each; r++) if (j->out.have >> r / 2 & 1u) less += mlwh_weigh(j->rows[r], j->out.mod); }
        else if (step == SORT) mlwh_sort(&j->soft, j->out.narrow, j->out.mod, part, (const uint32_t (*)[MLWH_DATA])j->rows);
        else if (before <= MLWH_WRONG)      /* (a bank with more wrong ones is given up: the time is the next one's) */
            bad = mlwh_words(&j->soft, part, p->only && p->only != j->out.bank + 1 ? 1 : late && p->passes > 5 ? 5 : p->passes, MLWH_WRONG + 1 - before, j->out.bytes, &used, &tried, &wrong, put);
        if (p->burn && step == WORDS) for (const uint64_t t = us(CLOCK_THREAD_CPUTIME_ID); us(CLOCK_THREAD_CPUTIME_ID) - t < p->burn;) { }      /* bench */
        pthread_mutex_lock(&p->mu);
        __atomic_store_n(&j->out.bad, j->out.bad + bad, __ATOMIC_RELAXED); j->out.used += used; j->out.tried += tried; j->out.put += put[0]; j->out.put_n += put[1]; j->out.blank += put[2]; j->out.less += less;
        if (wrong) j->out.wrong[part / 2] |= wrong;
        if (++j->done == parts(j)) {
            j->done = j->given = 0;
            if (j->step < WORDS) { j->step += j->step == WEIGH && !j->out.part ? 2 : 1; pthread_cond_broadcast(&p->cv); }
            else {
                j->out.done_us = us(CLOCK_MONOTONIC); __atomic_store_n(&j->state, 2, __ATOMIC_RELEASE);
                if (p->wake >= 0) { const uint64_t one = 1u; (void)!write(p->wake, &one, sizeof one); }
            }
        }
    }
    p->cpu_us[me.k] = us(CLOCK_THREAD_CPUTIME_ID);
    pthread_mutex_unlock(&p->mu);
    return NULL;
}

int mlwh_start(mlwh_pool *p, int threads, int passes, int priority) {
    memset(p, 0, sizeof *p);
    if (mlwh_init() != 0) return -1;
    if (posix_memalign((void **)&p->jobs, 64, MLWH_QUEUE * sizeof *p->jobs) != 0) { p->jobs = NULL; return -1; }
    memset(p->jobs, 0, MLWH_QUEUE * sizeof *p->jobs);
    p->passes = passes; p->mod = 6; p->wake = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    p->burn = getenv("FPVOS_FEC_BURN") ? (uint64_t)atoi(getenv("FPVOS_FEC_BURN")) : 0u;     /* bench: us more a piece, 12 pieces a cycle: a signal from the air takes 12 ms of the cores a cycle, the recorded one 8.4 */
    pthread_mutex_init(&p->mu, NULL); pthread_cond_init(&p->cv, NULL);
    for (int k = 0; k < threads && k < MLWH_THREADS_MOST; k++) {
        who *w = malloc(sizeof *w);
        if (!w) break;
        *w = (who){ p, k };
        if (pthread_create(&p->th[k], NULL, run, w) != 0) { free(w); break; }
        const struct sched_param rt = { .sched_priority = priority };
        if (pthread_setschedparam(p->th[k], priority ? SCHED_FIFO : SCHED_OTHER, &rt) != 0) p->plain = 1;
        p->n++;
    }
    return p->n ? 0 : -1;
}
void mlwh_stop(mlwh_pool *p) {
    if (!p->jobs) return;
    pthread_mutex_lock(&p->mu); p->stop = 1; pthread_cond_broadcast(&p->cv); pthread_mutex_unlock(&p->mu);
    for (int k = 0; k < p->n; k++) pthread_join(p->th[k], NULL);
    pthread_mutex_destroy(&p->mu); pthread_cond_destroy(&p->cv);
    free(p->jobs); p->jobs = NULL;
    if (p->wake >= 0) close(p->wake);
    p->wake = -1;
}

void mlwh_slot(mlwh_pool *p, uint32_t cycle, int q, uint32_t have, const uint8_t *pairs, uint64_t now) {
    const int nar = p->narrow, of = nar ? 2 : 3, pairs_in = nar ? 3 : MLWH_SLOT_PAIRS, bank = q / of, part = q % of;      /* (slots of a bank, pairs in one) */
    const uint32_t name = 4u * cycle + (uint32_t)bank;
    mlwh_job *j = p->in != p->out ? &p->jobs[(p->in - 1u) % MLWH_QUEUE] : NULL;            /* (only this thread moves in and out) */
    if (j && j->closed) j = NULL;
    if (j && (j->out.cycle != cycle || j->out.bank != bank || j->out.narrow != nar)) { mlwh_close(p); j = NULL; }
    if (!j) {
        if (p->no_room && p->no_name == name) return;
        p->no_room = p->in - p->out >= MLWH_QUEUE;
        if (p->no_room) { p->no_name = name; p->dropped++; return; }
        j = &p->jobs[p->in % MLWH_QUEUE];
        memset(&j->out, 0, offsetof(mlwh_bank, bytes));
        j->out.cycle = cycle; j->out.bank = bank; j->out.mod = p->mod; j->out.narrow = nar; j->out.part = p->part; j->part.measured = 0; j->out.first_us = now;
        j->step = p->plainly ? SORT : WEIGH; j->given = j->done = j->closed = 0; j->came = 0u;
        pthread_mutex_lock(&p->mu); j->state = 1; p->in++; pthread_mutex_unlock(&p->mu);
    }
    for (int i = 0; i < pairs_in; i++) for (int s = 0; s < 2; s++) {
        uint32_t *row = j->rows[2 * (pairs_in * part + i) + s];
        mlwh_row(row, have >> i & 1u ? (const uint32_t *)(const void *)(pairs + i * MLWH_PAIR_BYTES) + s * MLWH_TONES : NULL, pairs_in * part + i);
    }
    j->out.have |= (have & ((1u << pairs_in) - 1u)) << (pairs_in * part);
    j->out.last_us = now;
    j->came |= 1u << part;
    if (part == of - 1) mlwh_close(p);
}
/* The newest bank gets no more slots: what of it never came counts as not known */
void mlwh_close(mlwh_pool *p) {
    mlwh_job *j = p->in != p->out ? &p->jobs[(p->in - 1u) % MLWH_QUEUE] : NULL;
    if (!j || j->closed) return;
    for (int r = 0; r < rows_of(j); r++) if (!(j->came >> r / (j->out.narrow ? 6 : 8) & 1u)) mlwh_row(j->rows[r], NULL, r / 2);
    pthread_mutex_lock(&p->mu); j->closed = 1; pthread_cond_broadcast(&p->cv); pthread_mutex_unlock(&p->mu);
}
const mlwh_bank *mlwh_next(mlwh_pool *p) {
    if (!p->jobs || p->in == p->out) return NULL;                   /* (only this thread moves them) */
    mlwh_job *j = &p->jobs[p->out % MLWH_QUEUE];
    return __atomic_load_n(&j->state, __ATOMIC_ACQUIRE) == 2 ? &j->out : NULL;
}
void mlwh_free(mlwh_pool *p) {
    pthread_mutex_lock(&p->mu);
    p->jobs[p->out % MLWH_QUEUE].state = 0;
    p->out++;
    pthread_mutex_unlock(&p->mu);
}
