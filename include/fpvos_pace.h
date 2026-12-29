/* Pictures at the camera's pace on a panel that keeps its own rate (100 Hz). Each picture has its capture time; it is shown on the first refresh that
 * comes `offset` later. The offset covers nearly all pictures' ways here (coding, radio, decoder), so what is shown moves as evenly as the panel can:
 * 60 pictures a second for 2, 2, 1 refreshes by turns, always the same, 100 for one each. Handed over as they came, a picture that took longer to
 * send stays short and the one before it long. Times in us, the captures by the camera's clock. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_PACE_H
#define FPVOS_PACE_H
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FPVOS_PACE_N     120       /* the pictures it looks back at: 2 s */
#define FPVOS_PACE_FIRST 30        /* until so many they go out as they come */
/* So many of them may come later than the offset. 8 until 0.7.2: smooth to the last picture, but they lay here for 11 ms on a clean channel and 13 with 2 % lost. With 30 and 6 ms at most below it is
 * 8 ms in both, and the movement as even as before (rms 3.07 ms instead of 3.00; 3.5 with 2 % lost; simulated, 2026-12-29) */
#define FPVOS_PACE_LATE  30
#define FPVOS_PACE_MOST  6000.0    /* it never holds a picture longer than this behind the fastest one. 25 ms with 4 late ones: after lost banks and changes of the rate it held
                                    * all pictures 13..24 ms for seconds, 60 ms in all (live 2026-12-28); a burst comes every 7.2 ms, so one missed fitted in 12 ms; then that picture is shown a refresh later instead */

typedef struct {
    double way[FPVOS_PACE_N];      /* ready less captured, of the last pictures */
    int n, at, since, odd;
    double offset, period, refresh; int on;       /* the panel's period, its last refresh */
    double last;                   /* the last picture's capture */
} fpvos_pace;

static inline void fpvos_pace_init(fpvos_pace *p) { memset(p, 0, sizeof *p); p->period = 1e6 / 100.08; }
static inline int fpvos_pace_cmp(const void *a, const void *b) { const double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }

/* A picture captured at `capture` is ready at `now` */
static inline void fpvos_pace_picture(fpvos_pace *p, double capture, double now) {
    if (p->n && (capture <= p->last || capture - p->last > 1e6)) p->n = p->at = p->since = p->on = 0;    /* another start */
    p->last = capture;
    p->way[p->at] = now - capture;
    p->at = (p->at + 1) % FPVOS_PACE_N;
    if (p->n < FPVOS_PACE_N) p->n++;
    if (p->n < FPVOS_PACE_FIRST || (p->on && ++p->since < 15)) return;
    p->since = 0;
    double w[FPVOS_PACE_N];
    memcpy(w, p->way, (size_t)p->n * sizeof w[0]);
    qsort(w, (size_t)p->n, sizeof w[0], fpvos_pace_cmp);
    double to = w[p->n - 1 - FPVOS_PACE_LATE * p->n / FPVOS_PACE_N];
    if (to > w[0] + FPVOS_PACE_MOST) to = w[0] + FPVOS_PACE_MOST;
    /* longer at once, shorter by steps, larger ones while it is far too long: each step can show in the movement; within 1 ms it stays */
    if (!p->on || to > p->offset + 1000.0) p->offset = to;
    else if (to < p->offset - 1500.0) p->offset -= to < p->offset - 4000.0 ? 1500.0 : 500.0;
    p->on = 1;
}
/* The panel refreshed at `now` */
static inline void fpvos_pace_refresh(fpvos_pace *p, double now) {
    /* `now` is when we woke, never before the refresh and at times long after it: it follows the earliest of them */
    double k = floor((now - p->refresh) / p->period + 0.5);
    if (k < 1.0) k = 1.0;
    double off = now - p->refresh - k * p->period;
    if (off < -500.0 && k > 1.0) k -= 1.0, off += p->period;
    if (p->refresh <= 0.0 || off < -500.0 || (off > 1000.0 && ++p->odd > 25)) { p->refresh = now; p->odd = 0; return; }   /* the first; another timing */
    if (off <= 1000.0) p->odd = 0;
    if (off < 200.0) p->period += off / k / 256.0;
    p->refresh += k * p->period + (off < 0.0 ? off : off < 20.0 ? off : 20.0);
}
static inline double fpvos_pace_next(const fpvos_pace *p, double after) {
    double t = p->refresh + p->period;
    while (t < after) t += p->period;
    return t;
}
/* How many of the n waiting pictures (oldest first, by capture) have had their time at the refresh `at`: the last of them is shown. The next one is
 * left for the next refresh if its time came within the last half of a period: at 100 a second their times lie at the refreshes' edge for long */
static inline int fpvos_pace_due(const fpvos_pace *p, const double *capture, int n, double at) {
    int k = 0;
    while (k < n && capture[k] + p->offset <= at) k++;
    while (k > 1 && n - k < 2 && capture[k - 1] + p->offset > at - 0.5 * p->period) k--;
    return k;
}
#endif
