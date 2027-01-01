/* ml_wide_host: a Moonlight bank of the 40 MHz mode (50 Mbit/s) from the soft values the radio's DSP sends (ml_burst4w.bin: a word a tone, five bits a value) to its
 * 13,824 bytes, on the goggles' own cores, and those to their video. The work comes in small pieces for several threads (mlwh_pool).
 *
 * The order on the air (found in recordings) is regular: bit i of every code word comes from the same tone of 48, the same eighth of a stretch and the same bit of
 * the tone; only the row and the quarter of the row go on with the word: row r, quarter m is "line" 4 r + 3 - m, and word v takes its bit i from line (v - first[i]) mod 96.
 * So whole vectors of 16 words are moved, never single values.
 *
 * With less signal the VTX is asked for 16-QAM or QPSK in the same 40 MHz (mod: 6, 4, 2 bits a tone; 96, 64, 32 words a bank). The DSP does not know: of each axis's three
 * values the first two are 16-QAM's (its threshold is 0.632, 64-QAM's 0.617) and the first is QPSK's. The order is the same rule with fewer bits a tone (checked on recordings: all 320
 * words of a 16-QAM recording right; QPSK follows from the rule and has not been recorded). There a word takes a bit from line first[i] + 3 j, j counting every word (QPSK) or every
 * other one (16-QAM: even and odd words use different tones).
 *
 * At 20 MHz a bank is half as long (12 rows, 48, 32, 16 words) and its order by the same rule with 48 lines; only more of a stretch's eighths belong to a third of a word. Until 0.9.3 the DSP corrected these
 * itself: each pair of rows with a scale of its own, and a word in the third bank of a burst got half the passes. `narrow`: of that width.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_WIDE_HOST_H
#define ML_WIDE_HOST_H
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <stdint.h>
#include "ml_part.h"

enum {
    MLWH_BANKS = 4, MLWH_ROWS = 24, MLWH_TONES = 1728, MLWH_DATA = 1536, MLWH_WORDS = 96, MLWH_N = 2304,
    MLWH_PAIR_BYTES = 2 * 4 * MLWH_TONES, MLWH_SLOT_PAIRS = 4, MLWH_SLOTS = 12,     /* a slot holds eight rows, a bank three slots; at 20 MHz six rows and two slots */
    MLWH_SLOTS20 = 8,
    MLWH_BYTES = 13824, MLWH_RECORDS = 48, MLWH_VIDEO_MOST = MLWH_RECORDS * 280,
    MLWH_SORTS = 3, MLWH_PARTS = 6          /* the pieces of a bank's two steps at 64-QAM: 3 to sort, 6 of 16 words to correct; otherwise mod / 2 and mod */
};
typedef struct { int8_t llr[MLWH_WORDS][MLWH_N]; } __attribute__((aligned(64))) mlwh_soft;

int  mlwh_init(void);                       /* 0; -1 if the order is not as regular as said above */
/* A row's 1,728 words to its 1,536 data tones, `pair` = the row's pair in the bank (0..11); from == NULL: the row is missing, nothing is known */
void mlwh_row(uint32_t to[MLWH_DATA], const uint32_t *from, int pair);
/* Somebody else's packet over a part of a row: its values are wrong and look sure. How far the last value of an axis lies from where a clean tone has it is the noise there; pieces of
 * MLWH_PIECE tones that are noisy count half or nothing. Returns how many */
enum { MLWH_PIECE = 96 };
int  mlwh_weigh(uint32_t row[MLWH_DATA], int mod);
unsigned mlwh_noise(const uint32_t piece[MLWH_PIECE], int mod);     /* of one piece: that distance on average, in 1/256 of the values' step */
/* Step 1, piece 0 .. mod / 2 - 1: the values of the bank's rows by word */
void mlwh_sort(mlwh_soft *to, int narrow, int mod, int piece, const uint32_t (*rows)[MLWH_DATA]);
/* Step 2: words 16 part .. 16 part + 15, corrected in at most `passes` each and descrambled, to their places in the bank's bytes. Returns the words left wrong and their bits in *wrong;
 * *used: the passes; put[0], [1], [2]: bits put right in the words looked at for that (every eighth), their number, values that said nothing. most: so many wrong ones and it gives the rest up; *tried: the words looked at */
int  mlwh_words(const mlwh_soft *s, int part, int passes, int most, uint8_t bytes[MLWH_BYTES], int *used, int *tried, uint32_t *wrong, int put[3]);
/* A bank's words at so many bits a tone; two are a record of its video */
static inline int mlwh_count(int narrow, int mod) { return (narrow ? 8 : 16) * mod; }
/* The bank's video (H.265, Annex B): length, or -1 if its records are not right; *seq: its number; the messages in front of it at `user`, *users bytes (valid as long as `all`) */
int  mlwh_video(const uint8_t bank[MLWH_BYTES], int words, uint8_t all[MLWH_VIDEO_MOST], const uint8_t **video, int *seq, int *users);

/* The same of a bank with some words wrong (at most MLWH_WRONG): its records of two words are used one by one. `runs`: from and to of the video's pieces that are right, their number returned,
 * or -1 if no use can be made of it; *length: the video's with its holes */
enum { MLWH_WRONG = 10, MLWH_RUNS = MLWH_WRONG + 1 };
int  mlwh_video_part(const uint8_t bank[MLWH_BYTES], int words, const uint32_t wrong[3], uint8_t all[MLWH_VIDEO_MOST], const uint8_t **video, int *length, int *seq, uint16_t runs[MLWH_RUNS][2]);

/* ---- the threads: slots in, banks out, in their order */
enum { MLWH_QUEUE = 16, MLWH_THREADS_MOST = 4 };
typedef struct {
    uint32_t cycle; int bank;               /* which */
    uint32_t have;                          /* pairs that came, 12 bits */
    int      mod, narrow;                   /* bits a tone; at 20 MHz: half as many rows and words */
    int      put, put_n, blank;             /* bits put right in put_n of its words, values in them that said nothing */
    int      bad, used, tried;              /* words left wrong, passes taken in all, words looked at; with more than MLWH_WRONG wrong the rest is not tried */
    uint32_t wrong[3];                      /* which, bits */
    int      part;                          /* its values come with one scale a burst, and ml_part.h weighs its pieces; 0: each pair its own scale, mlwh_weigh() */
    int      less;                          /* pieces of its rows that count less, of 24 x 16: somebody else was there too */
    uint64_t first_us, last_us, done_us;    /* its first and last slot, its end */
    uint8_t  bytes[MLWH_BYTES];
} mlwh_bank;
typedef struct {
    mlwh_bank out;
    uint32_t  came;                         /* its slots, bits */
    int       closed, state;                /* no more slots; 0 free, 1 at work, 2 done */
    int       step, given, done;            /* the step's pieces given out and done */
    uint32_t  rows[MLWH_ROWS][MLWH_DATA] __attribute__((aligned(64)));
    mlwh_soft soft;
    mlpt_bank part;
} mlwh_job;
typedef struct {
    mlwh_job       *jobs;                   /* [MLWH_QUEUE], round */
    uint32_t        in, out;                /* the newest and the oldest, counted on */
    int             passes, n, stop, plain, no_room;     /* plain: no real-time priority */
    int             mod, part, narrow;      /* of the banks that begin from now on */
    int             wake;                   /* an eventfd: a bank is done; -1: none */
    int             only;                   /* the bench: 1 + the bank that can be read there, the others get one pass; 0: all alike */
    int             plainly;                /* the bench: all values count alike, as before 0.7 */
    uint32_t        no_name;
    pthread_t       th[MLWH_THREADS_MOST];
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    uint32_t        dropped;                /* banks that found no room */
    uint64_t        cpu_us[MLWH_THREADS_MOST];
    uint64_t burn;                             /* bench */
} mlwh_pool;
int  mlwh_start(mlwh_pool *p, int threads, int passes, int priority);      /* SCHED_FIFO priority; 0: none */
void mlwh_stop(mlwh_pool *p);
/* Slot q (0..11; 0..7 at 20 MHz) of a cycle: `have` its pairs that are there (4 bits; 3), `pairs` their words */
void mlwh_slot(mlwh_pool *p, uint32_t cycle, int q, uint32_t have, const uint8_t *pairs, uint64_t now_us);
void mlwh_close(mlwh_pool *p);              /* the cycle is over: a bank still open gets no more */
/* The next bank that is done, or NULL; mlwh_free() when it has been looked at */
const mlwh_bank *mlwh_next(mlwh_pool *p);
void mlwh_free(mlwh_pool *p);
#endif
