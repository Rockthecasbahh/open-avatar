/* Temporary N3 playback lease. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef AVATAR_AWAKE_H
#define AVATAR_AWAKE_H
#include <stdint.h>
#include <sys/un.h>
#include <time.h>
#include "tg_contract.h"

#define AV_WAKE_SOCKET TG_PATH_RUN "/avatar/awake.sock"
_Static_assert(sizeof AV_WAKE_SOCKET <= sizeof(((struct sockaddr_un *)0)->sun_path), "lease path");

static inline int64_t av_clock_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* State numbers and reason handling: tinkerglass-mod-analog v0.11.0
 * stock_ui.c:stay_awake and tinkerglass-mod-qol v0.4.0 src/mod.c
 * (0x796935, AGPL-3.0-or-later). Never call EnterBusy with a fake reason. */
enum { AV_ACTIVE = 0, AV_SAVER = 1, AV_BUSY = 3, AV_AWAY = 4 };
enum av_action { AV_REFUSE, AV_TAKE, AV_CONFIRM, AV_LEAVE, AV_KEEP_STATE };
typedef struct { int owned, confirmed; } av_hold;

static inline enum av_action av_step(av_hold *hold, int want, int state, int reason, int disconnected) {
    if (!want) {
        int leave = hold->owned && state == AV_BUSY && !reason;
        *hold = (av_hold){0};
        return leave ? AV_LEAVE : AV_KEEP_STATE;
    }
    /* A later BUSY after our hold disappeared belongs to somebody else. */
    if (hold->confirmed && state != AV_BUSY) hold->owned = 0;
    if (!disconnected) return AV_REFUSE;
    if (state == AV_BUSY) {
        hold->confirmed = 1;
        return AV_CONFIRM;
    }
    if (hold->confirmed || hold->owned || reason ||
        (state != AV_ACTIVE && state != AV_SAVER && state != AV_AWAY)) return AV_REFUSE;
    hold->owned = 1;
    return AV_TAKE; /* must observe BUSY on another UI tick before VDEC */
}

static inline int av_fresh(int64_t now, int64_t beat) {
    return beat > 0 && now >= beat && now - beat < 1000;
}
#endif
