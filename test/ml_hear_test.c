/* ml_hear.h on a VTX that behaves as the ones recorded on 2026-12-30: is it found, how soon, and is nothing found where there is nothing?
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "ml_hear.h"
static double u(void) { return (rand() + .5) / (RAND_MAX + 1.); }
static int n, bad;
#define IS(x, ...) do { n++; if (!(x)) { bad++; if (bad < 12) { printf("WRONG: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)
/* -> cycles until it is found at a place the VTX hears, 1000: not within 1 s, 2000: found where it does not hear. It answers the call of three cycles before; slip: or the one beside it */
static int run(double mid, double wide, double p, double slip, int last, int *far) {
    ml_hear h; int calls[256] = { 0 }; mhe_start(&h, last, 0);
    for (int k = 0; k < 143; k++) {
        const int c = calls[k] = mhe_call(&h); if (abs(c) > *far) *far = abs(c);
        const int lag = 3 + (u() < slip ? u() < .5 ? 1 : -1 : 0), heard = k >= lag && fabs(calls[k - lag] - mid) <= wide;
        const int sure = mhe_cycle(&h, u() < (heard ? p : .02));
        float a = 0; for (int i = 0; i < MHE_N; i++) { a += h.p[i]; if (!(h.p[i] >= 0 && h.p[i] <= 1.001f)) a = 9; } IS(a > .99f && a < 1.01f, "the chances are %.3f in all", a);
        if (sure) return fabs(h.best - mid) <= wide + 500 ? k : 2000;
    }
    return 1000;
}
int main(void) {
    enum { N = 1000 }; int far = 0; srand(11);
    for (int hz = -10000; hz <= 6000; hz += 1000) {
        int lost = 0, wrong = 0; double all = 0;
        for (int i = 0; i < N; i++) { const int r = run(hz + 500 * (2 * u() - 1), 2000, .95, .03, 0, &far); lost += r == 1000; wrong += r == 2000; all += r >= 1000 ? 143 : r; }
        printf("window at %+6d Hz: found after %4.0f ms on average, not in %d, wrongly in %d of %d\n", hz, all / N * 6.969, lost, wrong, N);
        IS(lost + wrong <= N / 25, "window at %d Hz: not found in %d, wrongly in %d of %d", hz, lost, wrong, N);
    }
    { double a = 0, b = 0; for (int i = 0; i < N; i++) { a += run(-8000, 2000, .95, .03, 0, &far); b += run(-8000, 2000, .95, .03, -8000, &far); } IS(b < a, "where it was the last time: %.1f cycles, without %.1f", b / N, a / N); }
    IS(far <= 12000, "a call %d Hz beside", far);
    { ml_hear h; mhe_start(&h, 0, 0); int sure = 0, low = 0, high = 0; for (int k = 1; k < 300; k++) { const int c = mhe_call(&h); sure |= mhe_cycle(&h, 0); if (c < low) low = c; if (c > high) high = c; } IS(!sure, "found where nothing answers"); IS(low <= -9500 && high >= 5500, "tried from %d to %d only", low, high); }
    printf("%d of %d right\n", n - bad, n); return bad != 0;
}
