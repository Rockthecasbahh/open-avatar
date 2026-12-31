/* ml_heat.h - how hot the goggles' own radio is. The bridge (dsp/m7/ap_fpvos.c heat_*) measures the two amplifiers and the radio chip five times a second and says it in a word of every slot;
 * the receiver takes the middle one of the last five, the menu says when it gets hot. Nothing here stops the transmitter or turns it down: in the air a cut link is worse than a hot radio.
 * The pilot is told in time, and to land when it is critical.
 * The limits: fpvOS lowers its power at 80 C (amplifiers) and 90 C (chip) and stops at 85 and 95 (include/fpvos_tx_pwr.h of bkleiner's tinkerglass-mod-fpvos, commit 69ee8f1).
 * Here: hot 5 C before the first of these, land at the first. In flights and on the bench DJI's own log had 60 C at the most.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_HEAT_H
#define ML_HEAT_H
#include <stdint.h>

#define MLH_NONE   (-128)           /* not known */
#define MLH_AMP    80               /* C: land now */
#define MLH_CHIP   90
#define MLH_EARLY  5                /* "hot" so much before that */
#define MLH_BACK   3                /* and each is over when it is so much cooler again */
#define MLH_OLD_US 3000000u         /* nothing new for so long: not known */
enum { MLH_FINE, MLH_HOT, MLH_LAND };

/* The bridge's word: amplifier 0, amplifier 1, chip (C, signed), and a count of the looks, never 0. The whole word 0: never measured */
static inline uint32_t mlh_byte(int32_t c) { return (uint32_t)(c < -127 || c > 127 ? MLH_NONE : c) & 0xffu; }
static inline uint32_t mlh_word(int32_t amp0, int32_t amp1, int32_t chip, uint32_t looks) {
    return mlh_byte(amp0) | mlh_byte(amp1) << 8 | mlh_byte(chip) << 16 | (looks % 255u + 1u) << 24;
}

typedef struct { uint32_t word; int at, n; int8_t v[3][5]; uint64_t us; } mlh_heat;
/* a slot's word. 1: a new look */
static inline int mlh_take(mlh_heat *h, uint32_t word, uint64_t now_us) {
    if (!(word >> 24) || word >> 24 == h->word >> 24) return 0;
    if (h->us && now_us - h->us > MLH_OLD_US) h->n = h->at = 0;                  /* (what was before a break says nothing now) */
    h->word = word;
    for (int k = 0; k < 3; k++) h->v[k][h->at] = (int8_t)(word >> 8 * k & 0xffu);
    h->at = (h->at + 1) % 5;
    if (h->n < 5) h->n++;
    h->us = now_us;
    return 1;
}
/* the middle of the last five looks of one sensor: a single wrong one is not taken for heat */
static inline int mlh_mid(const mlh_heat *h, int k) {
    int8_t s[5]; int n = 0;
    for (int i = 0; i < h->n; i++) if (h->v[k][i] != MLH_NONE) { int j = n++; for (; j && s[j - 1] > h->v[k][i]; j--) s[j] = s[j - 1]; s[j] = h->v[k][i]; }
    return n < 3 ? MLH_NONE : s[n / 2];
}
/* the hotter amplifier, and the chip; 0: neither is known */
static inline int mlh_now(const mlh_heat *h, uint64_t now_us, int *amp, int *chip) {
    *amp = *chip = MLH_NONE;
    if (!h->n || now_us - h->us > MLH_OLD_US) return 0;
    const int a = mlh_mid(h, 0), b = mlh_mid(h, 1);
    *amp = a > b ? a : b; *chip = mlh_mid(h, 2);
    return *amp != MLH_NONE || *chip != MLH_NONE;
}
/* What the pilot is told, from what was told before. *shown: the temperature that is nearest to its limit */
static inline int mlh_level(int before, int amp, int chip, int *shown) {
    const int a = amp == MLH_NONE ? -1000 : amp - MLH_AMP, c = chip == MLH_NONE ? -1000 : chip - MLH_CHIP, over = a > c ? a : c;
    *shown = a > c ? amp : chip;
    if (over == -1000) return MLH_FINE;
    if (over >= 0 || (before == MLH_LAND && over > -MLH_BACK)) return MLH_LAND;
    return over >= -MLH_EARLY || (before != MLH_FINE && over > -MLH_EARLY - MLH_BACK) ? MLH_HOT : MLH_FINE;
}
/* The words over the picture: for 6 s when it gets critical, then 4 s of every 20. Between them the row under the picture says it: to land one has to see where */
static inline int mlh_box(int64_t since_ms) { return since_ms < 6000 || since_ms % 20000 < 4000; }
#endif
