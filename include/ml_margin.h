/* ml_margin.h - which modulation the VTX is asked for, by how hard the decoder had to work, so that a step down comes before banks are lost.
 * Down: the decoder's passes a word say how near a word is to failing, on every channel alike; followed over a few cycles, because the VTX answers an order only nine cycles later.
 * Up: the bits put right a word at the slower rate say whether the faster one will hold; no trying on good luck, a try that fails costs 80 ms of picture. Only bits that said something count (values
 * other than 0): a part of the band that is blank costs 1 dB, but half of its values would pass for bits put right, and on the air that kept the rate at QPSK.
 * And no step up at all at a signal that the faster rate is known not to hold at (mlm_need()): in the flights of 2026-12-31 68 of 82 steps up were undone within 3 s.
 * That the errors of every packet say more than signal strength, and that a sudden jump is somebody else's packet, is known from SoftRate (Vutukuru, Balakrishnan, Jamieson 2009); rule and
 * numbers are our own. Header only, no radio code.  SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_MARGIN_H
#define ML_MARGIN_H
#include <stdint.h>
#include <string.h>
#ifndef MLM_SETTLE
#define MLM_SETTLE 3            /* cycles after a change until it is judged; those until the VTX does it do not come here (a simulation that hands them over: 11) */
#endif
#ifndef MLM_BITS16
#define MLM_BITS16 2.f
#define MLM_BITS4 2.f
#endif
#ifndef MLM_BACK
#define MLM_BACK 14.f          /* dB; simulated flights: 10 gives 2 Mbit/s more, but more silences over 60 ms */
#endif
/* What a rate needs, row 0 over the quiet row in dB as the goggles read it: measured, 56,000 cycles of 2026-12-30 with the corrected DSP, 64-QAM 73 % right at 20 to 22, 98 % from 22 on; 16-QAM 68 % at
 * 16 to 18, 95 % from 18 on; QPSK 99 % at 6, the least there was. up: with something to spare, for a step up; otherwise where it begins to lose.
 * 16-QAM was at 17 until 0.9.4: with the soft values of every row it is read at 96 % at 16 to 18 and 99 % at 19 to 20, like QPSK at the same signal (live, 1 January 2027) */
#ifndef MLM_NEED6
#define MLM_NEED6 21.f
#define MLM_NEED4 16.f
#define MLM_SPARE 3.f
#endif
#ifndef MLM_ROUGH
#define MLM_ROUGH 8            /* of the last 32 cycles may be disturbed for a step up */
#endif
#define MLM_NEED2 5.f
static inline float mlm_need(int mod, int up) { return (mod == 6 ? MLM_NEED6 : mod == 4 ? MLM_NEED4 : MLM_NEED2) + (up ? MLM_SPARE : 0.f); }
/* the signal alone is too weak for this rate: what is lost is not the channel's fault */
static inline int mlm_weak(float db, int mod) { return db != 0.f && db < mlm_need(mod, 0) + 1.f; }
enum { MLM_DELAY = 9, MLM_UP_MIN = 36, MLM_UP_MOST = 2300 };    /* cycles of 7 ms: an order's way; until a step is judged; 0.25 s and 16 s until a step up */
/* a cycle: banks right (0..4); passes a word of all its banks and of its best one (12: lost); bits put right a word, without the blank ones (< 0: none read); noise up; the
 * VTX's signal over the noise in dB */
typedef struct { int right; float passes, best, put_right; int noisy; float db; } mlm_in;
typedef struct {
    int      want, now, settle, went_up;
    float    p, last[4], bits;               /* passes, followed; those of the last four cycles; bits put right, slowly followed */
    float    level, down_at;                 /* the signal, followed (0.15 s), and what it was at the last step down */
    uint32_t n, warn, dead, part, hits, calm, since, wait[2];
    float    puts[9]; uint32_t put_n, rough;    /* bits put right in the last nine cycles; of the last 32, those that were disturbed */
} ml_margin;
static void mlm_clear(ml_margin *m) { m->n = m->warn = m->dead = m->part = m->hits = m->calm = m->put_n = m->rough = 0u; m->p = 1; m->bits = -1; for (int i = 0; i < 4; i++) m->last[i] = 0; }
/* The bits put right, the middle one of the last nine cycles: a packet now and then does not move it. Live, beside a router, whose own call comes every 102.4 ms, one cycle in eight was disturbed; the
 * mean was pulled up by those, and a run of 24 undisturbed ones was rare: with a limit for the signal 1 dB higher that was QPSK for 33 s where 16-QAM was then read at 99 % */
static float mlm_middle(const ml_margin *m) {
    float v[9]; const int n = m->put_n < 9u ? (int)m->put_n : 9;
    for (int i = 0; i < n; i++) { int j = i; for (; j && v[j - 1] > m->puts[i]; j--) v[j] = v[j - 1]; v[j] = m->puts[i]; }
    return n ? v[n / 2] : -1;
}
static void mlm_mark(ml_margin *m, int good) { m->rough = m->rough << 1 | !good; m->calm++; }
static void mlm_want(ml_margin *m, int want) { memset(m, 0, sizeof *m); m->want = m->now = want; m->wait[0] = m->wait[1] = MLM_UP_MIN; mlm_clear(m); }
static int mlm_to(ml_margin *m, int to) {
    if (to < m->now) {
        uint32_t *w = &m->wait[m->now == 6];
        if (m->went_up && m->since < 600u) *w = 3u * *w > MLM_UP_MOST ? MLM_UP_MOST : 3u * *w;       /* it did not hold for 4 s */
        else if (m->since > 3000u) *w = MLM_UP_MIN;
        m->went_up = 0; m->down_at = m->level;
    } else m->went_up = 1;
    m->now = to; m->settle = MLM_SETTLE; m->since = 0u; mlm_clear(m);
    return to;
}
/* after each cycle in which the VTX was there -> the rate to ask for */
static int mlm_cycle(ml_margin *m, const mlm_in *in) {
    static const float near[4] = { 0, 99, 3.4f, 3.8f }, soon[4] = { 0, 99, 5.0f, 5.4f };             /* by mod / 2: too near; will be too near in nine cycles */
    m->since++;
    m->level = m->level == 0 ? in->db : m->level + .05f * (in->db - m->level);
    /* what did not hold did so at a weaker signal: no reason to wait any longer (live, after quick fades, 7 s at QPSK with the signal back at 40 dB) */
    if (m->level > m->down_at + MLM_BACK) m->wait[0] = m->wait[1] = MLM_UP_MIN;
    m->dead = in->right ? 0u : m->dead + 1u;
    if (m->settle) {
        m->settle--;
        if (m->now == 4 && m->settle < 2 && m->dead >= 3u) return mlm_to(m, 2);                      /* the step was not far enough */
        return m->now;
    }
    /* nothing read: at once to QPSK. If there was plenty to spare just before, it may be a packet: one cycle more. (A jammed channel is left by ml_channel.h before the six) */
    if (m->now > 2 && m->dead >= (in->noisy ? 6u : m->p < 1.6f ? 3u : 2u)) return mlm_to(m, 2);
    if (!in->right && m->dead < 3u) { m->calm = 0u; m->warn = 0u; return m->now; }
    /* A fade takes all four banks of a cycle, a packet one or two: while the best one is read with ease the rate is not the matter, unless it goes on (6 of 32 cycles) */
    const int lone = in->right > 0 && in->right < 4 && in->best < (m->now == 6 ? 2.6f : 2.2f);
    m->hits = m->hits << 1 | lone;
    if (lone && __builtin_popcount(m->hits) < 6) { mlm_mark(m, 0); return m->now; }
    if (in->noisy) { m->warn = 0u; mlm_mark(m, 0); return m->now; }                                    /* somebody else's packet: a slower rate does not help */
    const float p = in->right ? in->passes : 12, was = m->last[m->n & 3u];
    float up = m->n >= 4u ? (p - was) / 4 : 0;
    m->last[m->n++ & 3u] = p;
    m->p += .5f * (p - m->p);
    if (up < .06f) up = 0; else if (up > .6f) up = .6f;
    if (in->put_right >= 0) m->puts[m->put_n++ % 9u] = in->put_right;
    m->bits = mlm_middle(m);
    m->part = (m->part << 1 | (in->right < 4)) & 7u;
    if (m->now > 2) {
        m->warn = m->p >= near[m->now / 2] || m->p + MLM_DELAY * up >= soon[m->now / 2] ? m->warn + 1u : 0u;
        if (m->warn >= 2u || __builtin_popcount(m->part) >= 2) return mlm_to(m, m->now == 6 && (m->p + MLM_DELAY * up >= 7 || mlm_weak(m->level, 4)) ? 2 : m->now - 2);
    }
    /* up: enough to spare. At 16-QAM 3 bits are 16 dB on an even channel, 21.5 dB on one of two paths, where 64-QAM needs 15.5 and 20; at QPSK 2 bits are 10.5 and 12.5 dB, where 16-QAM needs 10.5 and 12
     * (made-up banks through the receiver's own code) */
    const float most = m->now == 4 ? MLM_BITS16 : MLM_BITS4; const int well = in->right == 4 && in->put_right >= 0 && in->put_right <= most;
    mlm_mark(m, well);
    if (m->now < m->want && (m->level == 0.f || m->level >= mlm_need(m->now + 2, 1)) && well && m->bits <= most && m->calm >= 24u && __builtin_popcount(m->rough) <= MLM_ROUGH && m->since >= m->wait[m->now == 4]) return mlm_to(m, m->now + 2);
    return m->now;
}
#endif
