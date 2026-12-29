/* ml_bank: the work the radio's DSP is to do on Moonlight bursts, in C, in fixed point.
 *
 * In the shape of fpvOS's service/ar8030_burst.c: the bridge gives each symbol as a window of int16 samples with a table of turns
 * (the carrier's, and each antenna's weight, the antennas summed before the transform); from there on everything is 16 bits, with
 * 32 bits only where products are summed. The transform alone is done in float here, as fpvOS's model does (the DSP's rounds by a
 * unit or two). The turn tables have fpvOS's layout (fpvos_burst.h: FINE, COARSE, TIMES), so its bridge code can make them.
 *
 * Rows 0 and 1 are the header (not used for video); bank k is rows 2 + 12 k .. 13 + 12 k, its 48 code words corrected once its
 * last row is in.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_BANK_H
#define ML_BANK_H
#include <stdint.h>
#include "moonlight_rx.h"

enum {
    MB_TURN_FINE = 0, MB_TURN_COARSE = 64, MB_TURN_TIMES = 131, MB_TURN_WORDS = 132, /* COARSE: [2][32] */
    MB_WINDOW_BACK = 64,        /* the window begins so many samples before the end of the prefix, as fpvOS's (n / 32) */
    MB_NOISY = 7,               /* noise << this over the gains: a pair is believed half as much (mb_pair()) */
    MB_SOFT = 2000,             /* the soft values' limit, as moonlight_rx */
#ifdef ML_40MHZ                 /* the 50 Mbit/s mode: the DSP does the rows and the soft values only; these go out in 5 bits each (mb_pack()) */
    MB_SOFT_TOP = 1983, MB_PACK_ADD = 2112, MB_PACK_SHIFT = 7
#else
    MB_SOFT_TOP = MB_SOFT
#endif
};
typedef struct { int16_t i, q; } mb_ci16;

typedef struct {
    int     up;                 /* the rows' shift up, set by the first row of a burst */
    int     zshift;             /* the Alamouti sums' shift down, set by the first pair */
    int     row_first;          /* -1: no row yet */
    mb_ci16 held[ML_TONES];     /* an even row, until its pair's odd one comes */
    mb_ci16 last_raw[ML_TONES]; /* for the DSP check: the burst's first row before its shift */
    uint32_t power;             /* and its power, as the DSP sums it */
    mb_ci16 soft[ML_BANKS][3][ML_BANK_ROWS][ML_TONES];    /* planes (value, its size over the outer border, from the inner one), each I and Q, by place */
    int     kq;                 /* the last pair's soft scale, Q15 before the shift up */
    int     rows_in[ML_BANKS];  /* rows of each bank that came */
    /* for looking: */
    double  err, points;        /* distance to the nearest 64-QAM point, squared, in units of the point grid */
#ifdef ML_40MHZ
    uint32_t packed[ML_ROWS][ML_TONES]; /* as the DSP sends them, by row of the burst (2..97) and place */
#endif
} mb_state;

void mb_init(void);
void mb_begin(mb_state *st);
/* Window (2048 samples from `at` + MB... computed by the caller) of `ants` antennas to a row: antenna a's sample k is x[a][k * stride] */
void mb_row(const uint32_t turns[MB_TURN_WORDS], const mb_ci16 *dc, const mb_ci16 *const *x, int ants, int stride, mb_ci16 row[ML_TONES]);
/* Row r (0..49, or 0..97) of a burst, in order. Returns the bank that is complete with it, or -1. */
int  mb_symbol(mb_state *st, int r, mb_ci16 row[ML_TONES]);
/* The pair job alone, as the DSP is to do it: rows 2 p and 2 p + 1 (shifted up already) to their soft values, sym = their first row in
 * the bank (0, 2, .. 10). `planes` [3][12][ML_TONES] receives rows sym and sym + 1; `kq` the scale. */
void mb_pair(int p, const mb_ci16 *y0, const mb_ci16 *y1, mb_ci16 (*planes)[ML_BANK_ROWS][ML_TONES], int sym, int *kq);
/* Its parts, for the DSP check: a row's channel of both parities */
void mb_channel(const mb_ci16 *y, int row, mb_ci16 h[2][ML_TONES]);
void mb_channel_tables(int row, int parity, uint32_t tone[96], uint32_t mask[96], uint32_t before[112], uint32_t frac[112]);
/* A bank's words corrected, at most `passes` passes a word; `bytes` descrambled as moonlight_rx's. Returns the words left wrong;
 * `used`: passes taken in all. */
int  mb_decode(const mb_state *st, int bank, int passes, uint8_t bytes[ML_BANK_BYTES], int *used);
#ifdef ML_40MHZ
/* A tone's six soft values in a word: bits 0..14 the three of I (model bits 0, 1, 2), 16..30 those of Q (3, 4, 5), five bits each, the first lowest,
 * (value + MB_PACK_ADD) >> MB_PACK_SHIFT: 0..31, 16 for nothing known */
uint32_t mb_pack(mb_ci16 a, mb_ci16 b, mb_ci16 c);
const uint32_t *mb_packed(const mb_state *st, int row);
#endif
#endif
