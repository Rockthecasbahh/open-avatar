/* ml_pics: the VTX's video blocks (8-bit numbers, some sent again, some lost) to whole H.265 pictures.
 *
 * Blocks are put in order and doubles dropped. At a hole the strips (slices) it cuts are left out. The VTX sends one slice a row of coding tree
 * blocks; a row that is lost gets a slice made here that goes on from the picture before, moved as that one was (every block merged, nothing left over). Pictures are numbered anew,
 * each on the one before, so lost pictures leave no hole. A key picture with lost rows goes out as an ordinary picture of intra slices, with such
 * rows in the holes: no need to stand still until the next whole one. The first picture must be a whole key picture.
 * The idea of filling lost rows is AVATAR-SBC-VRX's (docs/RESEARCH.md there); this is written from the H.265 standard.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_PICS_H
#define ML_PICS_H
#include <stddef.h>
#include <stdint.h>

#define MLP_ROWS   34               /* rows of coding tree blocks at most */
#define MLP_DEPTH  8                /* blocks that may come before a missing one is given up (two bursts) */
#define MLP_DEPTH40 5               /* at 40 MHz: the VTX sends its last four again right after the newest, so the first of them comes four behind it (wl2.banks: 5 saves as many as 8, 4 loses one); each block waited for is 1.4 ms that all later pictures lose */
#define MLP_FAR    24               /* the VTX sends at most its last few again: three in a row further behind than this are new ones, and our count of their 8-bit numbers was wrong */
#define MLP_BLOCK  13440            /* at 40 MHz; half of it at 20 */
#define MLP_RUNS   12               /* pieces of a damaged block at most */
#define MLP_WAIT   90               /* pictures without a whole key picture until a damaged one will do */

typedef void (*mlp_out)(const uint8_t *annexb, size_t len, int key, void *ctx);
typedef struct { uint8_t *p; size_t n, cap; } mlp_buf;
typedef struct {
    mlp_out out; void *ctx;
    /* the order */
    int64_t next, top;              /* -1: nothing yet */
    int depth;                      /* MLP_DEPTH, MLP_DEPTH40 */
    int moves;                      /* this picture's rows may move as the picture before did (the temporal candidate): as in its own slices */
    int still;                      /* lost rows repeat the picture before without its motion, as until 0.9.3 (to compare) */
    int film;                       /* bench: whole pictures of another encoder; rows cannot be made for them */
    uint8_t gone[256];              /* the numbers given up */
    struct { uint8_t have, runs; uint16_t n, run[MLP_RUNS][2]; uint8_t d[MLP_BLOCK]; } wait[256];     /* runs: 0 whole, else only these pieces are right */
    /* the units */
    mlp_buf in; int synced;
    /* the sequence */
    mlp_buf vps, sps, pps;
    int ok, w, h, ctb, cols, rows, addr_bits, poc_bits, sets, set_bits, sao, amp, tmvp, dep, extra, across, min_cb;
    /* the picture being put together */
    int open, key, src_poc, last_row, poc, started, set;
    mlp_buf row[MLP_ROWS]; uint8_t got[MLP_ROWS];
    mlp_buf au;
    /* when the camera took it: the VTX's microseconds (32 bits), from its notes around each picture; known in out() if stamped */
    uint32_t capture; int stamped;
    /* counts */
    uint32_t mended, late;          /* blocks that came again: into a hole still waited for; after it had been given up */
    int far;                        /* blocks in a row far behind the newest */
    uint16_t behind[17];           /* those of both kinds, by how many blocks they came behind the newest; 16: more */
    uint32_t blocks, doubles, lost, parts, pictures, keys, keys_mended, rows_filled, waiting, odd;
    /* how finely the VTX codes (QP, smaller is finer; 18 is the finest it uses), of the rows since they were last set to 0: [0] key pictures, [1] others */
    struct { uint32_t n, sum, least, most; } fine[2];
} ml_pics;

int  mlp_init(ml_pics *m, mlp_out out, void *ctx);
void mlp_free(ml_pics *m);
/* A block that was read, as it came */
void mlp_block(ml_pics *m, int seq, const uint8_t *d, size_t n);
/* One of which only these pieces [from, to) are right: used in the place of none when the wait for it is over, or replaced if it is sent again and comes whole */
void mlp_part(ml_pics *m, int seq, const uint8_t *d, size_t n, const uint16_t (*run)[2], int runs);
/* Nothing came for long: begin anew with the next key picture */
void mlp_gap(ml_pics *m);           /* the 8-bit numbers may have gone round: counted anew, the pictures go on (their numbers are ours, so no key picture is needed) */
void mlp_reset(ml_pics *m);
#endif
