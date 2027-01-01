/* Hardware-only test adapter. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef AVATAR_VT_CODEC_H
#define AVATAR_VT_CODEC_H
#include <stddef.h>
#include <stdint.h>

typedef struct av_decoder av_decoder;
typedef struct {
    const unsigned char *y, *uv;
    int y_stride, uv_stride, width, height;
    unsigned number;
} av_picture;

av_decoder *av_decoder_open(int codec, int width, int height);
int av_decoder_submit(av_decoder *d, const unsigned char *data, size_t len, unsigned number);
int av_decoder_take(av_decoder *d, av_picture *p);
void av_decoder_release(av_decoder *d);
void av_decoder_close(av_decoder *d);
#endif
