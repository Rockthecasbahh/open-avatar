/* Walksnail Moonlight (AR9201) 20 MHz burst receiver, reference version: samples to HEVC bytes.
 *
 * Written from the waveform facts published in mh1412/Artosyn-Reverse-Engineering (docs/protocols/moonlight-radio.md and
 * the constants of its offline decoder); no code is taken from there. LDPC and interleaver: service/ar8030_ldpc.c (fpvOS).
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef MOONLIGHT_RX_H
#define MOONLIGHT_RX_H
#include <stdint.h>

enum {
    ML_FFT = 2048, ML_CP = 256, ML_SYM = ML_FFT + ML_CP, ML_TONES = 1728, ML_DATA = 1536, ML_PILOTS = 192,
#ifdef ML_40MHZ                 /* the 50 Mbit/s mode: the same rows at twice the speed (give samples of 44.8 MS/s; frequencies count half), and 96 of payload */
    ML_ROWS = 98, ML_BANK_ROWS = 24, ML_BANK_WORDS = 96,
#else
    ML_ROWS = 50,               /* OFDM symbols of a burst: 2 header, 48 payload */
    ML_BANK_ROWS = 12, ML_BANK_WORDS = 48,
#endif
    ML_BANKS = 4, ML_BANK_BYTES = ML_BANK_WORDS * 144, ML_MAX_RX = 4
};
typedef struct { float re, im; } ml_cf;

typedef struct {
    int    at;                  /* sample where row 0's prefix begins */
    float  cfo_hz, coherence;   /* the pilots', 0..1 */
    float  evm;                 /* of the payload, against the nearest 64-QAM point */
    int    bad_words, passes, max_passes; /* over the code words of the banks it has */
    int    banks_have;          /* banks whose rows are all in the samples: 4, fewer in a cut-off burst */
    int    bank_ok[ML_BANKS];   /* which */
    int    row_first;           /* the first row in the samples: 0, or with ml_any_row where the piece begins */
    uint8_t header[2][48];      /* the 384 coded bits of each header symbol, not decoded */
    int    header_split;        /* disagreements between their four copies */
    uint8_t bank[ML_BANKS][ML_BANK_BYTES]; /* descrambled */
} ml_burst;

void ml_init(void);
#ifdef ML_40MHZ
void ml_order40(uint32_t *at);  /* of each bit of a block's 96 words, one after another: where it is on the air (row in the block x 9216 + data tone x 6 + bit) */
#endif
/* nonzero: a piece may begin inside a burst; its first row is found from the pilots (b->row_first), no header needed */
extern int ml_any_row;
/* For looking at a signal: every pair's two equalised streams (z / gain is the point sent, average power 1) */
extern void (*ml_on_user)(int seq, const uint8_t *user, int n);   /* the messages in front of a bank's video */
extern void (*ml_on_points)(int pair, int stream, const ml_cf z[ML_DATA], const float gain[ML_DATA]);
/* x[antenna][sample] at 22.4 MS/s. Looks for a burst whose row 0 begins in [from, to). 0, or -1 if there is none. */
int  ml_receive(const ml_cf *const *x, int rx, int n, int from, int to, int max_passes, ml_burst *b);
/* A bank's video bytes: length, or -1 if its records are not right. `seq`: its number */
int  ml_bank_video(const uint8_t bank[ML_BANK_BYTES], uint8_t *out, int *seq);
#endif
