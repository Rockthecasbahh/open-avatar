/* ml_level.h - an antenna turned down by the radio core's own gain control, up again: that control cannot tell the antenna's constant offset from a signal and
 * leaves it down. Header only, no radio code. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_LEVEL_H
#define ML_LEVEL_H
#define MLA_OWN  31623.0     /* 45 dB: enough of the VTX's own signal */
#define MLA_ALL  316228.0    /* 55 dB: the whole stays below this (the core turns down at 59) */
/* The rows' mean power, all: with the offset, own: over the quiet row. -> steps of 2 dB up, 0..4 */
static inline int mla_up(double all, double own) {
    int by = 0;
    if (own <= 0.0) own = 1.0;
    while (by < 4 && own < MLA_OWN && all * 1.585 < MLA_ALL) { own *= 1.585; all += own - own / 1.585; by++; }
    return by;
}
#endif
