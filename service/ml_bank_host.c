/* See ml_bank_host.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "ml_bank_host.h"
#include <string.h>

enum { K = 1152, VECS = 5, NUM_WORDS = 112, H_FAILS = 16, H_RATE = 0, RATE_SIX = 7 };

static uint8_t s_mask[MLBH_BYTES];          /* the scrambler's bits, a byte for each of the bank's */
static void init(void) {
    static uint8_t data[32767];
    if (data[0]) return;
    for (int i = 0; i < 32767; i++) data[i] = i < 15 ? 1 : data[i - 14] ^ data[i - 15];
    for (int at = 0; at < 8 * MLBH_BYTES; at++) if (data[(5097 + at) % 32767]) s_mask[at / 8] |= (uint8_t)(0x80 >> at % 8);
}

/* ar8030_burst_decode()'s packing: bit i of word v of a pair goes to 16-bit lane 2 (i % 16) + v of vector (i / 16) % 5, shifted in from the top; so a lane's
 * bits i0, i0 + 80, ... lie from bit 16 - their number on. The 16 lanes of one word in one vector are a 16 x 16 square of bits whose columns are 16 bits of the
 * word each: turned over whole. (Bit by bit a 64-QAM bank took 1.07 ms, four of them 4.4 of a cycle's 7.2 ms, and the beacons were not ready in time) */
static void word_out(const uint8_t *pair, int v, uint8_t *out) {
    for (int q = 0; q < VECS; q++) {
        const int n = (K - 1 - 16 * q) / (16 * VECS) + 1;
        uint16_t a[16];
        for (int l = 0; l < 16; l++) { const uint8_t *x = pair + 64 * q + 2 * (2 * l + v); a[l] = (uint16_t)(x[0] | x[1] << 8); }
        for (int j = 8, m = 0x00ff; j; j >>= 1, m ^= m << j)
            for (int k = 0; k < 16; k = (k + j + 1) & ~j) {
                const uint16_t t = (uint16_t)((a[k] ^ a[k + j] >> j) & m);
                a[k] ^= t; a[k + j] ^= (uint16_t)(t << j);
            }
        for (int m = 0; m < n; m++) { const uint16_t x = a[n - 1 - m]; out[10 * m + 2 * q] = (uint8_t)(x >> 8); out[10 * m + 2 * q + 1] = (uint8_t)x; }
    }
}

static uint32_t rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }

int mlbh_bank(const uint8_t bits[MLBH_BITS], const uint8_t head[MLBH_HEAD], int pairs, uint8_t out[MLBH_BYTES], int *bad) {
    init();
    if ((pairs != 8 && pairs != 16 && pairs != MLBH_PAIRS) || rd32(head + 4 * (NUM_WORDS + H_RATE)) != RATE_SIX) return -1;   /* (the image names its rate so at every modulation) */
    int n = 0;
    for (int p = 0; p < pairs; p++) {
        const uint32_t f = rd32(head + 4 * (NUM_WORDS + H_FAILS + p));
        n += (f & 0xfffu) != 0u;
        n += (f >> 16) != 0u;
    }
    *bad = n;
    if (n) return 0;                            /* not corrected: its bytes are not looked at */
    for (int w = 0; w < 2 * pairs; w++) word_out(bits + (w % pairs) * MLBH_PAIR_BYTES, w / pairs, out + w * (K / 8));
    for (int i = 0; i < 2 * pairs * (K / 8); i++) out[i] ^= s_mask[i];
    memset(out + 2 * pairs * (K / 8), 0, (size_t)(MLBH_BYTES - 2 * pairs * (K / 8)));
    return 0;
}

static uint8_t s_all[MLBH_VIDEO_MOST];
static int s_user;
const uint8_t *mlbh_user(int *n) { *n = s_user; return s_all; }

int mlbh_video(const uint8_t bank[MLBH_BYTES], int pairs, uint8_t out[MLBH_VIDEO_MOST], int *seq) {
    enum { RECORD = 288, HEAD = 8 };
    const int records = pairs;                  /* 2 pairs words of 144 bytes */
    const uint32_t most = (uint32_t)records * (RECORD - HEAD);
    if (bank[7] != 0x5a) return -1;
    for (int r = 1; r < records; r++) if (memcmp(bank, bank + r * RECORD, HEAD)) return -1;
    const uint32_t length = (uint32_t)bank[1] << 8 | bank[2];
    const uint32_t offset = ((uint32_t)bank[3] << 24 | (uint32_t)bank[4] << 16 | (uint32_t)bank[5] << 8 | bank[6]) / 32;
    if (offset > most || length > most - offset) return -1;
    uint8_t *const all = s_all;
    s_user = 0;
    for (int r = 0; r < records; r++) memcpy(all + r * (RECORD - HEAD), bank + r * RECORD + HEAD, RECORD - HEAD);
    for (uint32_t i = offset + length; i < most; i++) if (all[i]) return -1;
    memcpy(out, all + offset, length);
    s_user = (int)offset;
    *seq = bank[0];
    return (int)length;
}
