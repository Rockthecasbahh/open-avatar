/* Single-clip diagnostics. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef AVATAR_PLAYER_H
#define AVATAR_PLAYER_H
#include "video_out.h"

#define AV_FRAMES 120
#define AV_CLIPS 4
#define AV_SOAK_LOOPS 60
#define AV_MAX_FRAMES (AV_SOAK_LOOPS * AV_FRAMES)
/* Return nonzero to abort. A zero timeout still checks for a stop. */
typedef int (*avatar_wait)(void *ctx, int ms);
int avatar_decoder_idle(void);
fpvos_video_out *avatar_video_open(int codec, int width, int height, int hide_gui, avatar_wait stop, void *ctx);
unsigned avatar_before_display(const fpvos_video_out *v);
unsigned avatar_decode_us(const fpvos_video_out *v, unsigned index);
int avatar_play(const char *assets, unsigned clip, unsigned loops, avatar_wait stop, void *ctx);
extern const char *const avatar_clips[AV_CLIPS];
#endif
