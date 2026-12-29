/* See ml_bank_run.c. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_BANK_RUN_H
#define ML_BANK_RUN_H
#include "ml_bank.h"

typedef struct {
    int     have[ML_BANKS], bad[ML_BANKS], passes[ML_BANKS];
    uint8_t bytes[ML_BANKS][ML_BANK_BYTES];
    double  evm;
    int     up, zshift, times;
} mb_result;

/* raw[antenna][sample], times `scale` gives the radio's int16; `hz`: the carrier to take off (the float receiver's, plus any shift) */
int mb_run(const ml_cf *const *raw, int ants, int n, double scale, double hz, const ml_burst *b, int passes, mb_result *res);
#endif
