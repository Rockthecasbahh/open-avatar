/* The radio's temperature (include/ml_heat.h, include/fpvos_thermal.h): the sensors' curves, the word in the slots, the middle of five looks, when the pilot is told what.
 * The curve's points are fpvOS's own test's (test/fpvos_thermal_test.c). SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include "fpvos_thermal.h"
#include "ml_heat.h"
static int good, bad;
#define OK(x) do { if (x) good++; else { bad++; printf("WRONG line %d: %s\n", __LINE__, #x); } } while (0)
static int say(mlh_heat *h, int a, int b, int c, int look, uint64_t us) { return mlh_take(h, mlh_word(a, b, c, (uint32_t)look), us); }
int main(void) {
    /* the amplifiers' sensors: always hotter with a smaller number, right at the known points, an open or shorted one is known as such */
    int before = -100;
    for (int raw = 1005; raw >= 221; raw--) { const int c = fpvos_ntc_raw_to_c((uint16_t)raw); if (c < before || c < -30 || c > 120) { OK(!"the curve goes one way"); break; } before = c; }
    static const int at[][2] = { { 949, 0 }, { 840, 25 }, { 669, 50 }, { 441, 80 }, { 406, 85 }, { 342, 95 }, { 314, 100 } };
    for (unsigned i = 0; i < sizeof at / sizeof *at; i++) OK(fpvos_ntc_raw_to_c((uint16_t)at[i][0]) == at[i][1]);
    static const int broken[] = { 0, 100, 1020, 1023 };
    for (int i = 0; i < 4; i++) OK(fpvos_ntc_raw_to_c((uint16_t)broken[i]) == FPVOS_THERM_FAULT_PA_C);
    /* the chip's five */
    { const uint16_t a[5] = { 481, 481, 481, 481, 481 }, b[5] = { 329, 329, 329, 329, 329 }, c[5] = { 481, 0, 481, 481, 481 }, d[5] = { 481, 481, 0x3ff, 481, 481 };
      OK(fpvos_tsen_avg_d10(a) >= 499 && fpvos_tsen_avg_d10(a) <= 502); OK(fpvos_tsen_avg_d10(b) >= 949 && fpvos_tsen_avg_d10(b) <= 952);
      OK(fpvos_tsen_avg_d10(c) == FPVOS_THERM_FAULT_DIE_D10); OK(fpvos_tsen_avg_d10(d) == FPVOS_THERM_FAULT_DIE_D10); }
    /* the word: there and back for every temperature, never 0, what cannot be said is "not known" */
    { int wrong = 0;
      for (int t = -127; t <= 127; t++) for (uint32_t n = 0; n < 600; n += 7) { const uint32_t w = mlh_word(t, -t, t / 2, n); wrong += (int8_t)(w & 0xff) != t || (int8_t)(w >> 8 & 0xff) != -t || (int8_t)(w >> 16 & 0xff) != t / 2 || !(w >> 24); }
      OK(!wrong); OK((int8_t)(mlh_word(300, 0, 0, 1) & 0xff) == MLH_NONE); wrong = 0;
      for (uint32_t n = 0; n < 100000u; n++) wrong += mlh_word(1, 1, 1, n) >> 24 == mlh_word(1, 1, 1, n + 1u) >> 24; OK(!wrong); }
    /* the looks: the same word counts once; the middle of five; a single wrong value says nothing; one dead sensor leaves the others; old ones are forgotten */
    { mlh_heat h = { 0 }; int a, c; uint64_t us = 1000000u;
      OK(!mlh_now(&h, us, &a, &c)); OK(!mlh_take(&h, 0u, us)); OK(say(&h, 50, 52, 60, 1, us) && !say(&h, 50, 52, 60, 1, us)); OK(!mlh_now(&h, us, &a, &c));
      for (int i = 2; i < 7; i++) OK(say(&h, 50, 52, 60, i, us += 200000u));
      OK(mlh_now(&h, us, &a, &c) && a == 52 && c == 60);
      say(&h, 120, 52, 120, 8, us += 200000u); OK(mlh_now(&h, us, &a, &c) && a == 52 && c == 60);
      say(&h, 121, 52, 120, 9, us += 200000u); OK(mlh_now(&h, us, &a, &c) && a == 52 && c == 60);
      say(&h, 121, 52, 120, 10, us += 200000u); OK(mlh_now(&h, us, &a, &c) && a == 120 && c == 120);
      for (int i = 11; i < 17; i++) say(&h, MLH_NONE, 47, MLH_NONE, i, us += 200000u);
      OK(mlh_now(&h, us, &a, &c) && a == 47 && c == MLH_NONE);
      for (int i = 17; i < 23; i++) say(&h, MLH_NONE, MLH_NONE, MLH_NONE, i, us += 200000u);
      OK(!mlh_now(&h, us, &a, &c));
      for (int i = 23; i < 29; i++) say(&h, 40, 41, 42, i, us += 200000u);
      OK(mlh_now(&h, us + 2900000u, &a, &c)); OK(!mlh_now(&h, us + 3100000u, &a, &c));
      say(&h, 40, 41, 42, 30, us += 9000000u); OK(!mlh_now(&h, us, &a, &c)); }
    /* what is said: by the amplifiers or by the chip, whichever is nearer to its limit; no going to and fro at a limit; nothing known: nothing said */
    { int s;
      OK(mlh_level(MLH_FINE, 60, 67, &s) == MLH_FINE && s == 60); OK(mlh_level(MLH_FINE, 74, 84, &s) == MLH_FINE); OK(mlh_level(MLH_FINE, 75, 60, &s) == MLH_HOT && s == 75);
      OK(mlh_level(MLH_FINE, 60, 85, &s) == MLH_HOT && s == 85); OK(mlh_level(MLH_HOT, 79, 60, &s) == MLH_HOT); OK(mlh_level(MLH_HOT, 80, 60, &s) == MLH_LAND && s == 80); OK(mlh_level(MLH_FINE, 60, 90, &s) == MLH_LAND && s == 90);
      OK(mlh_level(MLH_LAND, 78, 60, &s) == MLH_LAND); OK(mlh_level(MLH_LAND, 77, 60, &s) == MLH_HOT); OK(mlh_level(MLH_HOT, 73, 60, &s) == MLH_HOT); OK(mlh_level(MLH_HOT, 72, 60, &s) == MLH_FINE);
      OK(mlh_level(MLH_FINE, MLH_NONE, 91, &s) == MLH_LAND && s == 91); OK(mlh_level(MLH_FINE, 81, MLH_NONE, &s) == MLH_LAND && s == 81); OK(mlh_level(MLH_LAND, MLH_NONE, MLH_NONE, &s) == MLH_FINE);
      int l = MLH_FINE, changes = 0; for (int i = 0; i < 1000; i++) { const int n = mlh_level(l, 79 + i % 2, 60, &s); changes += n != l; l = n; } OK(l == MLH_LAND && changes <= 2); }
    /* the words over the picture: at once for 6 s, then a fifth of the time */
    { int on = 0; for (int t = 0; t < 6000; t += 100) on += mlh_box(t); OK(on == 60); on = 0; for (int t = 20000; t < 220000; t += 100) on += mlh_box(t); OK(on == 400); }
    printf("ml_heat_test: %d right, %d wrong\n", good, bad);
    return bad != 0;
}
