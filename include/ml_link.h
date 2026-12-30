/*
 * ml_link.h — the Moonlight VRX's side of linking, one message a cycle. A port of dsp/moonlight/link_seq.py, which
 * reproduces every recorded VRX cycle of its link2 recording (docs/protocol.md). Header only, no radio code.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_LINK_H
#define ML_LINK_H

#include <stdint.h>
#include <string.h>

enum { MLL_TO_02 = 6, MLL_TO_LINKED = 14, MLL_TO_03 = 59, MLL_TO_04 = 86 };

typedef struct {
    uint8_t  own[7];          /* bytes 14-20: 80 06 02 and our address */
    uint8_t  settings[3];     /* bytes 8-10 */
    uint8_t  vtx[4];          /* the partner, once heard */
    uint8_t  quality[2];      /* bytes 11-12 while linking (meaning unknown) */
    uint32_t n;               /* cycles sent */
    int      top;             /* the last step asked for: 2 QPSK, 3 16-QAM, 4 64-QAM; the VTX's video follows it */
    int32_t  since;           /* -2: waiting; else cycles since the VTX was first named */
    int      count;           /* byte 7, bits 3-7: messages until the VTX takes the channel, width and frame type of bytes 8-10 (mll_change()) */
    int      pair;            /* the pairing flag: byte 4, bit 0 (pair1 recording) */
    int      plain;           /* byte 9 without its two change flags (0x0c), as the VRX sends it from the button on until its next change (pair1) */
    const uint8_t *element;   /* a piece of a command (ml_ctl.h) for the next message, once linked */
    int      element_n;
    int      quick;           /* called again after a loss: straight to the state wanted, without 02 and 03 in between, as the VRX does after pairing (pair1, 19.24 s) */
} mll_vrx;

static void mll_init(mll_vrx *v, const uint8_t own[7], const uint8_t settings[3], const uint8_t quality[2]) {
    memset(v, 0, sizeof *v);
    memcpy(v->own, own, 7); memcpy(v->settings, settings, 3); memcpy(v->quality, quality, 2);
    v->since = -2;
    v->top = 4;
}

/* the VTX is there (named us): from the next message on we answer it */
static void mll_heard(mll_vrx *v, const uint8_t vtx[4]) {
    if (v->since != -2) return;
    memcpy(v->vtx, vtx, 4);
    v->since = -1;
}

/* back to waiting (the VTX has gone) */
static void mll_lost(mll_vrx *v) { v->since = -2; v->count = 0; }

/* Another width for a VTX that is linked. It takes byte 10 (bits 4-6: 4 = 20 MHz, 5 = 40; bit 7: the short frame, 40 MHz only) from us
 * then only when a count runs down in byte 7, at 3; the VRX starts it at 6 (read in both baseband programs, 2026-12-28). The VTX then drops
 * the link and waits to be called: mll_lost() once the count is over, and it links as at the start. */
enum { MLL_COUNT = 6 };
static void mll_change(mll_vrx *v, int mhz) {
    v->settings[2] = (uint8_t)((v->settings[2] & 0x0fu) | (mhz == 40 ? 0xd0u : 0x40u));
    v->own[2] = mhz == 40 ? 0x04 : 0x02;          /* set by the VRX's own program, no use found in the VTX's radio */
    v->count = MLL_COUNT;
}

/* the state byte this machine sends (07 waiting/naming, 02, 03, 04) */
static int mll_state(const mll_vrx *v) {
    const int32_t k = v->since;
    const int st = k < MLL_TO_02 ? 0x07 : v->quick && k >= MLL_TO_LINKED ? 0x04 : k < MLL_TO_03 ? 0x02 : k < MLL_TO_04 ? 0x03 : 0x04;
    return st != 0x07 && st > v->top ? v->top : st;
}

/* -> 1 when the message goes in the linked layout. clock_us: our microsecond clock at this burst */
static int mll_next(mll_vrx *v, uint32_t clock_us, uint8_t m[36]) {
    int linked = 0;
    memset(m, 0, 36);
    m[4] = (uint8_t)((v->n & 31u) << 3);
    memcpy(m + 8, v->settings, 3);
    m[13] = 0x02;
    memcpy(m + 14, v->own, 7);
    if (v->since == -2) {
        m[2] = 0x1f; m[3] = 0x48; m[5] = 0x01; m[6] = 0x02; m[7] = 0x07;
        memset(m + 21, 0xff, 4);
        m[25] = 0x23;
        m[26] = (uint8_t)clock_us; m[27] = (uint8_t)(clock_us >> 8); m[28] = (uint8_t)(clock_us >> 16); m[29] = (uint8_t)(clock_us >> 24);
    } else {
        const int32_t k = ++v->since;
        m[2] = 0x16; m[3] = 0xc8; m[6] = 0x01;
        memcpy(m + 21, v->vtx, 4);
        memcpy(m + 11, v->quality, 2);
        m[5] = (uint8_t)(((k < 15 ? 15 - k : 0) << 4) | 1);
        m[7] = (uint8_t)(mll_state(v) | v->count << 3);
        if (v->count) v->count--;
        linked = k >= MLL_TO_LINKED;
        if (linked && v->element_n > 0 && v->element_n <= 11) {   /* byte 2: 22 and what is from byte 25 on, as in the VRX's own (30 c8) */
            m[2] = (uint8_t)(0x16 + v->element_n);
            memcpy(m + 25, v->element, (size_t)v->element_n);
        }
    }
    if (v->pair) m[4] |= 1;
    if (m[7] >> 3) v->plain = 0;
    if (v->plain) m[9] &= 0xf3u;
    v->n++;
    return linked;
}

#endif
