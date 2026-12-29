/* ml_read: the VTX's messages out of a piece of the air (22.4 MS/s, one antenna), on the goggles' own processor. For pairing: a VTX that has no
 * goggles yet answers in its simplest modulation (BPSK, each row's 768 bits twice), and the DSP's program knows only the video's. Not for video:
 * a piece takes some tens of ms. The same steps as dsp/moonlight/moonlight_rx.c.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_READ_H
#define ML_READ_H
#include "ml_ctl.h"
typedef struct { float re, im; } mlr_cf;
#define MLR_MOST 89600          /* samples of a piece: 4 ms, one snapshot of the bridge */
typedef struct { int row, banks, right; double fit, cfo_hz; } mlr_info;
/* x: n samples, the VTX's centre at shift_hz (the rest is found, within +-4 tones of 10.9 kHz). Calls on() for each message; the banks read right */
int mlr_read(const mlr_cf *x, int n, double shift_hz, mlc_on_message on, void *ctx, mlr_info *info);
#endif
