/* ml_rate_test.c - the rate control (ml_rate.h of the mod) against a made-up link: a bank arrives if the signal is over what its modulation needs.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
#include "ml_rate.h"
static const double need[7] = { 0, 0, 2.5, 0, 8.5, 0, 16 };
static int wrong; static double lost, got;
#define OK(x, ...) do { const int y_ = (x); if (!y_) wrong++; printf("  %s ", y_ ? "right" : "WRONG"); printf(__VA_ARGS__); printf("\n"); } while (0)
static uint64_t t; static int changes; static double other, at_[7];      /* other: the share of banks somebody else spoils, whatever the rate */
static void run(ml_rate *r, double secs, double snr, double swing, int hiccup_every) {
    static int n; lost = got = 0; changes = 0;
    for (const uint64_t end = t + (uint64_t)(secs * 1e6); t < end; t += 7163, n++) {
        uint32_t ok = 0; for (int k = 0; k < 4; k++) ok += snr + swing * (2.0 * rand() / RAND_MAX - 1) > need[r->now] && rand() >= other * RAND_MAX;
        if (hiccup_every && n % hiccup_every < 2) ok = 0;
        lost += 4 - ok; got += ok; at_[r->now] += 7163e-6; const int was = r->now; changes += mlr_cycle(r, ok, t) != was;
    }
}
int main(int argc, char **argv) {
    if (argc > 1) {                                                     /* a live run's banks right of 4, a byte a burst, over and over: does the wanted rate hold? */
        static uint8_t got_[200000]; FILE *f = fopen(argv[1], "rb"); const size_t n = f ? fread(got_, 1, sizeof got_, f) : 0; ml_rate l = { 0 }; int down = 0;
        mlr_want(&l, 6, 0); for (size_t i = 0; i < 5 * n; i++) { const int was = l.now; down += mlr_cycle(&l, got_[i < n ? i : 60 + (i - 60) % (n - 60)], (uint64_t)i * 7163u) < was; }   /* (the first bursts, the link starting, once only) */
        OK(n > 1000 && !down && l.now == 6, "recorded live, %zu bursts five times over: stepped down %d times", n, down);
    }
    ml_rate r = { 0 }; srand(1);
    mlr_want(&r, 6, t); run(&r, 60, 25, 2, 0); OK(r.now == 6 && !changes, "strong: stays at 64-QAM");
    run(&r, 60, 25, 2, 250); OK(r.now == 6 && !changes, "two bursts lost every 1.8 s: %d changes, %.2f %% lost", changes, 100 * lost / (lost + got));
    run(&r, 1, 12, 1, 0); OK(r.now == 4 && lost < 4 * 60 + 60, "12 dB: 16-QAM within a second, %.0f banks lost", lost);
    run(&r, 5, 5, 1, 0); OK(r.now == 2, "5 dB: QPSK");
    run(&r, 60, 25, 1, 0); OK(r.now == 6, "strong again: back at 64-QAM within a minute");
    run(&r, 300, 12, 1, 0); OK(r.now == 4 && changes <= 11, "five minutes at 12 dB: %d changes, %.2f %% lost", changes, 100 * lost / (lost + got));
    run(&r, 300, 12, 1, 0); OK(changes <= 5, "five more: tries less often: %d changes, %.2f %% lost", changes, 100 * lost / (lost + got));
    run(&r, 60, -5, 1, 0); OK(r.now == 2 && lost > 0, "nothing arrives: QPSK, and stays");
    /* the session of 2026-12-29: 64-QAM never holds, 16-QAM does but for half a second of somebody else's signal every 25 s */
    { double at[7] = { 0 }; mlr_want(&r, 6, t); for (int i = 0; i < 40; i++) { for (int p = 0; p < 50; p++) { run(&r, 0.49, 12, 1, 0); at[r.now] += 0.49; } run(&r, 0.5, 6, 1, 0); at[r.now] += 0.5; }
      OK(at[4] + at[6] > 0.5 * 1000, "a disturbance every 25 s for %.0f s: %.0f %% of the time at 16-QAM or more", at[2] + at[4] + at[6], 100 * (at[4] + at[6]) / (at[2] + at[4] + at[6])); }
    mlr_want(&r, 4, t); OK(r.now == 4, "chosen: at once"); run(&r, 400, 25, 1, 0); OK(r.now == 4, "never more than chosen");
    /* somebody else's packets, the same at every rate (live, 2026-12-29): the bits must not be given away */
    { const double p[] = { .02, .05, .08, .16, .25, .35 };
      for (int i = 0; i < 6; i++) { other = p[i]; mlr_want(&r, 6, t); at_[2] = at_[4] = at_[6] = 0; run(&r, 300, 25, 2, 0); const double a = at_[2] + at_[4] + at_[6];
        OK(at_[6] > (p[i] < .3 ? .8 : .7) * a, "%.0f %% spoiled at every rate, five minutes: %.0f %% of the time at 64-QAM, %.0f %% at 16-QAM, %.0f %% at QPSK, %d changes", 100 * p[i], 100 * at_[6] / a, 100 * at_[4] / a, 100 * at_[2] / a, changes); }
      /* both: a weak signal and packets; the slower rate is right, whatever else is lost */
      for (int i = 0; i < 4; i++) { other = p[i]; mlr_want(&r, 6, t); at_[2] = at_[4] = at_[6] = 0; run(&r, 300, 12, 1, 0); const double a = at_[2] + at_[4] + at_[6];
        OK(at_[4] > .8 * a, "12 dB and %.0f %% spoiled: %.0f %% of the time at 16-QAM (64: %.0f %%, QPSK: %.0f %%), %.1f %% lost, %d changes", 100 * p[i], 100 * at_[4] / a, 100 * at_[6] / a, 100 * at_[2] / a, 100 * lost / (lost + got), changes); }
      other = .16; mlr_want(&r, 6, t); run(&r, 60, 25, 2, 0); run(&r, 3, 12, 1, 0); OK(r.now <= 4, "gone back up among packets, then the signal fades: down again within 3 s"); run(&r, 60, 25, 2, 0); OK(r.now == 6, "and up again");
      other = 0; mlr_want(&r, 6, t); run(&r, 60, 15.6, 2, 0); OK(r.now == 4 && 100 * lost / (lost + got) < 8, "just too weak for 64-QAM: 16-QAM, %.1f %% lost", 100 * lost / (lost + got)); }
    /* live, 2026-12-29: 0.4 s of trouble every 12 s, else clean; 0.7.3 spent 50 of 66 s below 64-QAM */
    { mlr_want(&r, 6, t); at_[2] = at_[4] = at_[6] = 0; for (int i = 0; i < 25; i++) { other = 0; run(&r, 11.6, 25, 2, 0); other = .6; run(&r, .4, 25, 2, 0); } other = 0;
      OK(at_[6] > .8 * (at_[2] + at_[4] + at_[6]), "0.4 s of trouble every 12 s for %.0f s: %.0f %% of the time at 64-QAM", at_[2] + at_[4] + at_[6], 100 * at_[6] / (at_[2] + at_[4] + at_[6])); }
    /* left a channel on which 30 of 100 were lost (transmitter-off run of 2026-12-29: the old channel's losses brought the rate down on a clean one) */
    { other = .3; mlr_want(&r, 6, t); run(&r, 25, 25, 2, 0); const int at = r.now; other = 0; mlr_moved(&r, MLR_SETTLE_MOVE, t); OK(r.now == at, "another channel: goes on at the rate it had (%d bits)", at);
      if (r.now != r.want) mlr_want(&r, r.want, t); run(&r, 60, 25, 2, 0); OK(r.now == 6 && !changes, "a clean channel after a bad one: stays at 64-QAM, %d changes", changes);
      other = .3; mlr_want(&r, 6, t); run(&r, 20, 25, 2, 0); other = 0; run(&r, 4, 25, 2, 0); printf("       (without that: %d bits, %d changes within 4 s)\n", r.now, changes); }
    printf("rate control: %d wrong\n", wrong); return wrong != 0;
}
