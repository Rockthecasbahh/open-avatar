/* ml_bank_host: a Moonlight bank as the DSP's decoder leaves it (ml_burst4.bin's job 3: 24 pairs of words, 320 bytes each, then the
 * numbers and head) to its 6,912 bytes, and those to their video. dsp/moonlight/moonlight_rx.c and dsp/moonlight/ml_bank.c do the same.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_BANK_HOST_H
#define ML_BANK_HOST_H
#include <stdint.h>

#define MLBH_PAIRS      24
#define MLBH_WORDS      48
#define MLBH_PAIR_BYTES 320
#define MLBH_BITS       (MLBH_PAIRS * MLBH_PAIR_BYTES)
#define MLBH_HEAD       640                 /* 4 (FPVOS_BURST_NUM_WORDS + FPVOS_BURST_HEAD_WORDS) */
#define MLBH_BYTES      6912                /* 48 words of 1,152 data bits */
#define MLBH_VIDEO_MOST (24 * 280)

/* pairs: 24 at 64-QAM, 16 at 16-QAM, 8 at QPSK (4 a bit of a tone); a bank's bytes are 288 pairs.
 * The bank's bytes; *bad: its words the decoder did not correct (the head's). 0, or -1 if the head is not a bank's. */
int mlbh_bank(const uint8_t bits[MLBH_BITS], const uint8_t head[MLBH_HEAD], int pairs, uint8_t out[MLBH_BYTES], int *bad);
/* Its video (H.265, Annex B): length, or -1 if its records are not right. *seq: its number */
int mlbh_video(const uint8_t bank[MLBH_BYTES], int pairs, uint8_t out[MLBH_VIDEO_MOST], int *seq);
/* The messages in front of the last bank's video (ml_ctl.h mlc_messages()), until the next one */
const uint8_t *mlbh_user(int *n);
#endif
