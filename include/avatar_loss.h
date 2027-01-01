/* Shared by the live session and the offline N3 viewer. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef AVATAR_LOSS_H
#define AVATAR_LOSS_H
#include "avatar_menu.h"
#include <string.h>

typedef struct { int64_t since, last, busy; int back; } av_loss;

/* Require two seconds of video before warning. A deliberate retune or camera
 * mode change is not a dropout. Preserve the 40 MHz fast-retune exception. */
static inline int av_loss_step(av_loss *s, av_live *l, const av_menu *m, int64_t now, int away, int moving) {
    const int there = !strcmp(l->link, "video") && l->gap >= 0 && l->gap < 500;
    const int change = l->to_size || l->wide == 3 || now < m->still;
    if (away || l->hunt || l->scanning || (l->bind >= AV_BIND_WAIT && l->bind < AV_BIND_OK)) s->since = s->busy = 0;
    if (!change) s->back = 0;
    else if (there && now - s->last > 500) s->back = 1, s->busy = 0;
    if ((change && !s->back) || (moving && l->wide != 1)) s->busy = now;
    if (there) {
        if (!s->since || now - s->last > 2000) s->since = now;
        s->last = now;
    }
    if (there || !s->since || (!l->lost && (s->last - s->since < 2000 || (s->busy && now - s->busy < 6000)))) l->lost = 0;
    else l->lost = (int)((now - s->last) / 1000) + 1;
    return there;
}
#endif
