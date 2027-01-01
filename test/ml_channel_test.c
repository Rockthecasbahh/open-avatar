/* ml_channel_test.c - the channels, what is allowed, and the choice among them (ml_channel.h of the mod). SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
#include "ml_channel.h"
static int wrong;
#define OK(x, ...) do { const int y_ = (x); if (!y_) wrong++; printf("  %s ", y_ ? "right" : "WRONG"); printf(__VA_ARGS__); printf("\n"); } while (0)
static void quiet(mlc_seen *s) { memset(s, 0, sizeof(mlc_seen) * MLC_CHANNELS); for (int i = 0; i < MLC_CHANNELS; i++) s[i].have = 1, s[i].low = 40; }
#define AT(f) mlc_at(f)
int main(void) {
    mlc_seen s[MLC_CHANNELS]; int n = 0, m = 0, w = 0, e = 0;
    for (int i = 0; i < MLC_CHANNELS; i++) { n += mlc_allowed(i, 0); m += mlc_allowed(i, 1); const int f = ml_channels[i].mhz; if (mlc_allowed(i, 0)) e += f - 10 < 5725 || f + 10 > 5875; if (mlc_wide(i, 0)) w += f - 20 < 5725 || f + 20 > 5875; }
    OK(n == 4 && m == 8 && !e && !w, "without FCC %d channels, with it %d; the four and their 40 MHz lie within 5725..5875", n, m);
    OK(!mlc_wide(AT(5735), 0) && mlc_wide(AT(5735), 1) && !mlc_wide(AT(5660), 1) && !mlc_wide(AT(5914), 1), "40 MHz: not on 5735 without FCC, never on 5660 and 5914");
    OK(mlc_power_ok(10, 0) && !mlc_power_ok(19, 0) && !mlc_power_ok(26, 0) && mlc_power_ok(26, 1) && !mlc_power_ok(27, 1) && !mlc_power_ok(11, 1), "power: 25 mW without FCC, up to 1200 mW with it, nothing else");
    OK(!strcmp(mlc_name(AT(5770), 0), "CH2") && !strcmp(mlc_name(AT(5770), 1), "CH4"), "names as on the VRX: 5770 is CH2 without FCC, CH4 with it");
    quiet(s); OK(mlc_best(s, AT(5770), 0, 1, 15, 1) == AT(5770), "all quiet: stays");
    OK(mlc_best(s, AT(5878), 0, 1, 15, 1) != AT(5878) && mlc_allowed(mlc_best(s, AT(5878), 0, 1, 15, 1), 0), "on 5878 when FCC is turned off: goes to an allowed one");
    s[AT(5770)].busy = 40; OK(mlc_best(s, AT(5770), 0, 1, 15, 1) == AT(5839), "a router on 5770: 5839 (the next ones hear it too)");
    s[AT(5770)].busy = 8; OK(mlc_best(s, AT(5770), 0, 1, 15, 1) == AT(5770), "a little traffic: not worth the change");
    quiet(s); s[AT(5839)].busy = 30; s[AT(5805)].busy = 30; s[AT(5770)].busy = 25; OK(mlc_best(s, AT(5839), 0, 0, 15, 1) == AT(5735), "24 Mbit/s wanted: the only quiet one, though it has no 40 MHz");
    OK(mlc_best(s, AT(5839), 1, 1, 15, 1) == AT(5735), "with FCC and 50 Mbit/s: 5735 too, which has 40 MHz then");
    s[AT(5735)].busy = 40; OK(mlc_best(s, AT(5839), 1, 1, 15, 1) == AT(5695), "that one busy as well: 5695");
    quiet(s); s[AT(5770)].loss = 30; s[AT(5770)].loss_us = 1; OK(mlc_allowed(mlc_best(s, AT(5770), 1, 1, 15, 2), 0), "bad on 5770, all others quiet, with FCC: stays within 5725..5850");
    quiet(s); s[AT(5839)].low = 55; OK(mlc_best(s, AT(5839), 0, 1, 15, 1) != AT(5839), "somebody sends all the time on 5839: away");
    { mlc_watch v; memset(&v, 0, sizeof v); quiet(s); const double near = mlc_cost(s, AT(5805), 1, 1, 1000000u), there = mlc_cost(s, AT(5770), 1, 1, 1000000u);
      mlc_refused(&v, s, AT(5770), 1000000u); OK(mlc_cost(s, AT(5805), 1, 1, 1000001u) == near && mlc_cost(s, AT(5770), 1, 1, 1000001u) > there + 10, "the VTX did not come along to 5770: counts there, not against 5805");
      s[AT(5770)].refused = 0; s[AT(5770)].loss = 90; OK(mlc_cost(s, AT(5805), 1, 1, 1000001u) > near + 30, "90 of 100 lost on 5770: counts against 5805 too"); }
    /* how well the VTX hears us there, by its own word (live 2026-12-30: 14 dB on 5878, 22 elsewhere) */
    { quiet(s); const double was = mlc_cost(s, AT(5878), 1, 1, 1);
      for (int i = 0; i < 9; i++) mlc_ear(&s[AT(5878)], 14); for (int i = 0; i < 40; i++) mlc_ear(&s[AT(5770)], 22);
      OK(mlc_cost(s, AT(5878), 1, 1, 1) == was, "nine words are too few to go by");
      mlc_ear(&s[AT(5878)], 14); OK(mlc_cost(s, AT(5878), 1, 1, 1) > was + 9 && mlc_cost(s, AT(5878), 1, 1, 1) < was + 11, "14 dB there, 22 on 5770: costs 10 more");
      OK(s[AT(5770)].ear > 21.99 && s[AT(5770)].ear < 22.01, "the mean");
      for (int i = 0; i < 300; i++) mlc_ear(&s[AT(5878)], 20); OK(mlc_cost(s, AT(5878), 1, 1, 1) == was, "it hears us better now: no longer"); 
      quiet(s); for (int i = 0; i < 20; i++) mlc_ear(&s[AT(5660)], 30), mlc_ear(&s[AT(5770)], 20); OK(mlc_cost(s, AT(5770), 0, 1, 1) == mlc_cost(s, AT(5805), 0, 1, 1), "a channel that is not allowed does not count"); }
    /* the watch: asked after every cycle of 6.97 ms. LOSS(ch): what is lost there, of a hundred */
    { const mlc_now ground = { 1, 0, 1, 0, 0, 4 }, air = { 1, 1, 1, 0, 0, 4 }; mlc_now x; int at, moves; double t;
#define RUN(now_, secs, LOSS) do { x = now_; moves = 0; t = -1; const uint64_t t0 = clk; t0_ = clk; while (clk - t0 < (uint64_t)((secs) * 1e6)) { const int c = at; x.right = 0; for (int b = 0; b < 4; b++) x.right += rand() % 1000 >= 10 * (LOSS); \
        const int to = mlc_cycle(&v, s, at, 1, 1, &x, clk); clk += 6969u; (void)c; if (to >= 0) { if (!mlc_wide(to, 1)) narrow++; if (t < 0) t = (clk - t0) / 1e6; moves++; at = to; mlc_arrived(&v); clk += 60000u; } } } while (0)
#define NEW do { quiet(s); memset(&v, 0, sizeof v); at = AT(5770); } while (0)
      static mlc_watch v; uint64_t clk = 1000000u; uint64_t t0_ = 0; (void)t0_; int narrow = 0; srand(1);
      NEW; RUN(air, 600, 1); OK(!moves, "ten minutes with 1 %% lost: stays");
      NEW; RUN(ground, 600, 2); OK(!moves, "with 2 %%, on the ground: stays");
      NEW; RUN(air, 1.9, 100); OK(!moves, "in the first 2 s of a link: stays");
      NEW; RUN(air, 10, 0); RUN(air, 5, c == AT(5770) ? 25 : 0); OK(moves == 1 && t < .6, "25 %% lost here, none elsewhere: %d move after %.2f s, to %d", moves, t, ml_channels[at].mhz);
      RUN(air, 600, 0); OK(!moves, "good there: stays");
      NEW; RUN(air, 10, 0); RUN(air, 5, c == AT(5770) ? 60 : 0); OK(moves == 1 && t < .3, "60 %% lost: %d move after %.2f s", moves, t);
      NEW; RUN(air, 10, 0); { mlc_now z = air; z.noisy = 1; RUN(z, 5, c == AT(5770) ? 100 : 0); } OK(moves == 1 && t < .1, "nothing comes any more, the noise up: %d move after %.2f s", moves, t);
      NEW; RUN(air, 10, 0); RUN(air, 5, c == AT(5770) ? 100 : 0); OK(moves == 1 && t < .1, "nothing comes, no noise: %d move after %.2f s", moves, t);
      NEW; RUN(air, 10, 0); { mlc_now z = air; z.fade = 1; RUN(z, 5, c == AT(5770) ? 100 : 0); } OK(moves == 1 && t > 1.3 && t < 1.6, "nothing comes and the signal is down: the last thing to try, %d move after %.2f s", moves, t);
      NEW; RUN(air, 10, 0); { mlc_now z = air; z.fade = 1; RUN(z, 5.0, 25); } OK(!moves, "25 %% lost with the signal down: left to the rate's rule");
      NEW; RUN(air, 10, 0); RUN(air, .07, 100); RUN(air, 30, 0); OK(!moves, "nothing for 70 ms, then well again: stays");
      NEW; RUN(air, 10, 0); RUN(air, 30, c == AT(5770) ? 5 : 0); OK(!moves, "5 %% lost while armed: stays");
      NEW; RUN(ground, 10, 0); RUN(ground, 30, c == AT(5770) ? 5 : 0); OK(moves == 1 && t < 6, "5 %% lost, not armed: %d move after %.1f s", moves, t);
      NEW; RUN(air, 10, 0); RUN(air, 5, (int)((clk / 6969u) % 143u) < 20 && c == AT(5770) ? 90 : 0); OK(moves == 1, "a burst of 0.14 s every second: %d move after %.2f s", moves, t);
      NEW; RUN(air, 10, 0); RUN(air, 60, 25); OK(moves >= 2 && moves <= 12, "all channels bad alike for a minute: %d moves", moves);
      RUN(air, 3540, 25); OK(moves <= 460, "for an hour: %d more", moves); RUN(air, 200, 0); RUN(air, 5, c == at && moves == 0 ? 60 : 0); OK(moves >= 1 && t < .3, "well again for a while, then bad here: %.2f s", t);
      NEW; RUN(air, 10, 0); RUN(air, 20, c == AT(5770) || c == AT(5735) || c == AT(5805) ? 50 : 0); OK(ml_channels[at].mhz != 5770 && ml_channels[at].mhz != 5735 && ml_channels[at].mhz != 5805 && moves <= 5, "three bad ones side by side: on %d after %d moves", ml_channels[at].mhz, moves);
      /* live, 2026-12-29, 0.8.0: somebody sends from 5735 to 5839 while we are on 5839. It tried 5735, 5805 and 5770 first and was gone for 5 s */
#define BLOCK (ml_channels[c].mhz >= 5735 && ml_channels[c].mhz <= 5839 ? 95 : 0)
      NEW; at = AT(5839); RUN(air, 10, 0); { mlc_now z = air; z.noisy = 1; RUN(z, 5, BLOCK); } OK(moves == 1 && t < .1 && at == AT(5695), "a router across four channels side by side: %d move after %.2f s, to %d", moves, t, ml_channels[at].mhz);
      { int most = 0; double late = 0; for (int i = 0; i < 100; i++) { NEW; RUN(air, 10, 0); { mlc_now z = air; z.noisy = 1; RUN(z, 1, BLOCK); } if (moves > most) most = moves; if (t > late) late = t; if (at != AT(5695) && at != AT(5878)) most = 99; }
        OK(most <= 2 && late < .1, "the same from 5770, a hundred times: %d moves at most, the first after %.2f s, always out of it within a second", most, late); }
      NEW; RUN(air, 10, 0); { mlc_now z = air; z.noisy = 1; RUN(z, 60, 95); } OK(moves <= 16, "nothing comes on any channel for a minute: %d moves", moves); RUN(air, 3540, 95); OK(moves <= 460, "for an hour: %d more", moves);
      /* live, 2026-12-29: 0.4 s of trouble every 12 s wherever we are; 0.7.3 left once in four */
      NEW; RUN(air, 10, 0); { int left = 0; double worst = 0; for (int i = 0; i < 50; i++) { const int was = at; RUN(air, .4, c == was ? 60 : 0); left += moves == 1; if (t > worst) worst = t; RUN(air, 11.6, 0); left -= moves; } OK(left == 50 && worst < .3, "0.4 s of trouble every 12 s: left %d times of 50, after %.2f s at most", left, worst); }
      NEW; RUN(air, 10, 0); { int tries = 0, first = -1, second = -1; double at2 = 0; const uint64_t t0 = clk; x = air; while (clk - t0 < 20000000u) { x.right = rand() % 4 > 1; const int to = mlc_cycle(&v, s, at, 1, 1, &x, clk); clk += 6969u; if (to >= 0) { if (!tries) first = to; else if (tries == 1) second = to, at2 = (clk - t0) / 1e6; tries++; clk += 90000u; mlc_refused(&v, s, to, clk); mlc_arrived(&v); } }
        OK(tries >= 3 && tries <= 8 && second != first && at2 < 1, "the VTX does not come along: %d tries in 20 s, the second after %.2f s, to another one (%d, %d)", tries, at2, ml_channels[first].mhz, ml_channels[second].mhz); }
      /* something in the way: nothing comes, the rows do not stand out but for noise in n of 100 cycles. Not one change; with the noise up, or with rows that stand out, as before */
      for (int n = 0; n <= 25; n += 5) { int tries = 0; for (int i = 0; i < 60; i++) { NEW; RUN(air, 10, 0); x = air; x.right = 0; const uint64_t t0 = clk; while (clk - t0 < 2000000u) { x.none = rand() % 100 >= n; tries += mlc_cycle(&v, s, at, 1, 1, &x, clk) >= 0; clk += 6969u; } }
        OK(tries <= (n > 17 ? 6 : 2), "something in the way for 2 s, noise like the VTX in %d of 100 cycles: %d changes in 60 times", n, tries); }
      { int tries = 0; for (int i = 0; i < 60; i++) { NEW; RUN(air, 10, 0); x = air; const uint64_t t0 = clk, d = 100000u + (uint64_t)i * 30000u; while (clk - t0 < d + 3000000u) { const int gone = clk - t0 < d; x.right = gone ? 0 : 4; x.none = gone && rand() % 100 >= 17; tries += mlc_cycle(&v, s, at, 1, 1, &x, clk) >= 0; clk += 6969u; } }
        OK(tries <= 2, "something in the way for 0.1 to 1.9 s, then all is well: %d changes in 60 times", tries); }
      NEW; RUN(air, 10, 0); { mlc_now z = air; z.noisy = z.none = 1; RUN(z, 5, c == AT(5770) ? 100 : 0); } OK(moves == 1 && t < .1, "the rows drowned in noise: %d move after %.2f s", moves, t);
      /* a jammer that leaves one cycle in six, the rows not standing out in the others (0.8.3 stayed for good) */
      NEW; RUN(air, 10, 0); { x = air; moves = 0; t = -1; const uint64_t t0 = clk; for (int k = 0; clk - t0 < 5000000u && !moves; k++) { x.right = k % 6 == 5 ? 4 : 0; x.none = !x.right; if (mlc_cycle(&v, s, at, 1, 1, &x, clk) >= 0) { moves++; t = (clk - t0) / 1e6; } clk += 6969u; }
        OK(moves == 1 && t < .5, "five cycles in six gone without a trace: %d move after %.2f s", moves, t); }
      /* its rows hidden in 45 of 100 cycles, nothing readable, no more noise: not for good either */
      NEW; RUN(air, 10, 0); { x = air; x.right = 0; moves = 0; t = -1; const uint64_t t0 = clk; while (clk - t0 < 5000000u && !moves) { x.none = rand() % 100 < 45; if (mlc_cycle(&v, s, at, 1, 1, &x, clk) >= 0) { moves++; t = (clk - t0) / 1e6; } clk += 6969u; }
        OK(moves == 1 && t < 2.2, "its rows hidden in 45 of 100 cycles, nothing readable: %d move after %.2f s", moves, t); }
      /* deep in a crowd: every channel at 100 of 100, then one becomes free */
      { double worst = 0, sum = 0; for (int i = 0; i < 40; i++) { NEW; mlc_now z = air; z.noisy = 1; RUN(air, 10, 0); RUN(z, 30 + i / 4., 100); const int clear = AT(i & 1 ? 5695 : 5878); RUN(z, 60, c == clear ? 0 : 100); double got = 60; if (at == clear) { const uint64_t k0 = clk; (void)k0; got = v.moved > t0_ ? (v.moved - t0_) / 1e6 : 0; } sum += got; if (got > worst) worst = got; }
        OK(worst < 50, "all channels dead for half a minute, then one is free: found after %.0f s on average, %.0f at most", sum / 40, worst); }
      NEW; { mlc_now z = air; z.ok = 0; RUN(z, 60, 60); } OK(!moves, "no picture, or something else under way: never");
      OK(!narrow, "never to one without room for 40 MHz while they run"); }
    uint64_t t = 1000000u; int k;
    srand(2); { int bad = 0; for (k = 0; k < 200000; k++) { for (int i = 0; i < MLC_CHANNELS; i++) s[i] = (mlc_seen){ rand() % 4 > 0, rand() % 101, 30 + rand() % 40, rand() % 100, (uint64_t)(rand() % 2) * t }; const int f = rand() % 2, b = mlc_best(s, rand() % (MLC_CHANNELS + 1) - 1, f, rand() % 2, 15, t); bad += !mlc_allowed(b, f); }
      OK(!bad, "200000 made-up cases: never a channel that is not allowed"); }
    printf("channels: %d wrong\n", wrong); return wrong != 0;
}
