/* ml_four_test.c - when the receiver starts again for the sake of its antennas.  SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include "ml_four.h"
static int right, wrong;
static void check(int ok, const char *what) { if (ok) right++; else { wrong++; printf("WRONG: %s\n", what); } }
/* from, to (ms), a look every 100 ms -> how many starts; `after`: what a start brings */
static int run(ml_four *f, int from, int to, int heard, int armed, int after) { int n = 0; for (int t = from; t < to; t += 100) if (mln_due(f, t, heard, armed)) { n++; if (after) mln_said(f, after, 4, t); } return n; }
int main(void) {
    ml_four f = { 0 };
    mln_said(&f, 2, 4, 1000); check(run(&f, 1000, 2000, 0, 0, 4) == 1, "two at the start: again, also if nothing is known of the arming"); check(run(&f, 2000, 60000, 1, 0, 4) == 0, "four: nothing");
    mln_said(&f, 2, 4, 60000); check(run(&f, 60000, 900000, 1, 1, 4) == 0, "two in flight: never while armed"); check(run(&f, 900000, 902900, 1, 0, 4) == 0, "nor in the first 3 s after"); check(run(&f, 902900, 960000, 1, 0, 4) == 1, "then once");
    mln_said(&f, 2, 4, 960000); check(run(&f, 960000, 999000, 0, 0, 4) == 0, "no word of the arming: no start");
    for (int t = 1000000; t < 1020000; t += 100) if (mln_due(&f, t, 1, t / 2000 % 2)) { check(0, "armed every two seconds: no start"); break; }
    check(run(&f, 1020000, 1100000, 1, 0, 2) == 1, "it brings no more: once"); check(run(&f, 1100000, 9000000, 1, 0, 2) == 0, "for good");
    f = (ml_four){ 0 }; mln_said(&f, 2, 4, 5); check(run(&f, 5, 9000, 1, 1, 2) == 0, "armed already at the start: no"); 
    f = (ml_four){ 0 }; mln_said(&f, 2, 2, 5); check(run(&f, 5, 99000, 1, 0, 2) == 0, "two were asked for: nothing");
    f = (ml_four){ 0 }; mln_said(&f, 2, 4, 5); check(run(&f, 5, 99000, 0, 0, 2) == 1, "a fault that stays, arming unknown: once");
    printf("ml_four_test: %d right, %d wrong\n", right, wrong); return wrong != 0;
}
