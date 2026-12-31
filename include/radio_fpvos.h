/*
 * radio_fpvos.h — living beside the fpvOS mod, which loads programs of its own into the same radio.
 *
 * fpvOS holds run/fpvos/view.lock from before it takes the radio until DJI's firmware is back on it. It does not know us
 * (0.1.0 looks for Analog, OpenOFDM and Raven only), so the care is all on our side:
 *
 *   it has the radio already    we do not start (avatar_session.c, fpvos_radio_claim())
 *   it takes it from us         we leave the radio alone and end; fpvOS puts DJI's firmware back later (avatar_session.c,
 *                               fpvos_radio_stock(), preload/guard.c)
 *   Select Aircraft             our row is put in after its row, so that a press on FPVOS ends our session first (preload/aircraft.c)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef RADIO_FPVOS_H
#define RADIO_FPVOS_H

#include <fcntl.h>
#include <stdio.h>
#include <sys/file.h>
#include <unistd.h>

#define RADIO_FPVOS_LOCK "fpvos/view.lock"  /* in tinkerglass's run folder */

/* Whether fpvOS has the radio. run_root: tinkerglass's run folder. Never creates anything there. */
static inline int radio_fpvos(const char *run_root) {
    char p[320];
    const int n = snprintf(p, sizeof p, "%s/" RADIO_FPVOS_LOCK, run_root);
    const int fd = n > 0 && (size_t)n < sizeof p ? open(p, O_RDONLY | O_CLOEXEC) : -1;
    if (fd < 0) return 0;               /* not installed, or never used */
    const int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

#endif /* RADIO_FPVOS_H */
