/*
 * ml_osd.h - the flight controller's OSD out of the VTX's messages.
 *
 * The VTX passes on what the flight controller says (MSP) as a stream of bytes in its messages 20 42, cut anywhere, in front of a bank's
 * video. Seen in recordings with Betaflight 4.5.1: MSP v1 answers (status, version) and MSP v2 DisplayPort (182) with 35, a number, and the
 * whole 53x20 screen as pieces "length, row, column, attribute, text". That is the format fpvOS's air unit sends, too (ar8030_osd.h). The
 * plain DisplayPort commands (clear, write, draw) are taken as well.
 *
 * A bank that is not right takes its bytes with it: then the checksum is wrong, and the search goes on right after that message's first
 * byte, so that a complete message behind it is not lost.
 *
 * Header-only. SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_OSD_H
#define ML_OSD_H

#include <stdint.h>
#include <string.h>

#include "ar8030_osd.h"

#define MLO_MOST 4096                       /* a whole screen, every cell a piece of its own, is not sent; every cell full is 1180 bytes */
#define MLO_BIT(row) (1u << (row))
#define MLO_ALL ((1u << AR8030_OSD_ROWS) - 1u)

typedef struct {
    ar8030_osd_screen shown, draw;          /* the last whole screen; the one being written with single commands */
    uint32_t said, wrong;                   /* messages of the flight controller; bytes that did not become one */
    int      n;
    uint8_t  buf[MLO_MOST];
} mlo_parser;

static inline uint8_t mlo_crc(const uint8_t *p, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (uint8_t)(c & 0x80u ? c << 1 ^ 0xd5u : c << 1);
    }
    return c;
}
static inline void mlo_write(ar8030_osd_screen *s, int row, int col, uint8_t attr, const uint8_t *text, int n) {
    for (int i = 0; i < n && row < AR8030_OSD_ROWS && col + i < AR8030_OSD_COLS; i++) { s->cell[row][col + i] = text[i]; s->attr[row][col + i] = attr; }
}
/* DisplayPort: 1 if there is a new screen */
static inline int mlo_display(mlo_parser *o, const uint8_t *p, int n) {
    const uint64_t count = o->shown.count;
    if (n < 1) return 0;
    if (p[0] == 0x35 && n >= 3) {
        memset(&o->shown, 0, sizeof o->shown);
        for (int i = 3; i + 4 <= n && p[i] >= 4 && i + p[i] <= n; i += p[i]) mlo_write(&o->shown, p[i + 1], p[i + 2], p[i + 3], p + i + 4, p[i] - 4);
    } else if (p[0] == 1) {                 /* the flight controller gives the screen back */
        memset(&o->shown, 0, sizeof o->shown);
        memset(&o->draw, 0, sizeof o->draw);
    } else if (p[0] == 2) { memset(&o->draw, 0, sizeof o->draw); return 0; }
    else if (p[0] == 3 && n > 4) { mlo_write(&o->draw, p[1], p[2], p[3], p + 4, n - 4); return 0; }
    else if (p[0] == 4) o->shown = o->draw;
    else return 0;
    o->shown.count = count + 1;
    return 1;
}
/* the next bytes of the stream (a message 20 42 without these two): how many new screens there are; the last one is in shown */
static inline int mlo_push(mlo_parser *o, const uint8_t *d, int n) {
    int fresh = 0;
    while (n > 0) {
        const int take = n < MLO_MOST - o->n ? n : MLO_MOST - o->n;
        memcpy(o->buf + o->n, d, (size_t)take);
        o->n += take; d += take; n -= take;
        int at = 0;
        while (at < o->n) {
            const uint8_t *b = o->buf + at;
            const int have = o->n - at;
            int head = 0, size = 0;
            if (b[0] != '$' || (have > 1 && b[1] != 'M' && b[1] != 'X') || (have > 2 && b[2] != '>' && b[2] != '<')) { at++; o->wrong++; continue; }
            if (have < 6) break;
            if (b[1] == 'M') { head = 5; size = b[3]; }
            else {
                if (have < 9) break;
                head = 8; size = b[6] | b[7] << 8;
            }
            if (head + size + 1 > MLO_MOST) { at++; o->wrong++; continue; }
            if (have < head + size + 1) break;
            uint8_t sum = 0;
            if (head == 5) for (int i = 3; i < head + size; i++) sum ^= b[i]; else sum = mlo_crc(b + 3, head + size - 3);
            if (sum != b[head + size]) { at++; o->wrong++; continue; }
            o->said++;
            if ((head == 5 ? b[4] : b[4] | b[5] << 8) == 182) fresh += mlo_display(o, b + head, size);
            at += head + size + 1;
        }
        memmove(o->buf, o->buf + at, (size_t)(o->n - at));
        o->n -= at;
    }
    return fresh;
}
/* the columns used in a row, a bit each */
static inline uint64_t mlo_used(const ar8030_osd_screen *s, int row) {
    uint64_t m = 0;
    for (int c = 0; c < AR8030_OSD_COLS; c++) if (s->cell[row][c] && s->cell[row][c] != ' ') m |= 1ull << c;
    return m;
}

#endif
