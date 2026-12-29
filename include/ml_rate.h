/* ml_rate.h - which modulation the VTX is asked for: the wanted one, less while its banks do not arrive. That a VTX steps down with the receiver's request and
 * that one or two lost bursts must not count is from AVATAR-SBC-VRX's docs/RESEARCH.md; rule and numbers are our own. Header only, no radio code.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_RATE_H
#define ML_RATE_H
#include <stdint.h>
#include <string.h>
enum { MLR_FAST = 40, MLR_SLOW = 700, MLR_SETTLE = 60 };             /* cycles of 7.16 ms: 0.29 s, 5 s, 0.43 s */
/* After a new stream at 40 MHz (linked anew, or another channel): live on 2026-12-29 the first 0.4 to 0.7 s lost most of their banks on channels that then lost none, and the rate went down for 12 s */
enum { MLR_SETTLE_NEW = 200, MLR_SETTLE_MOVE = 60, MLR_SETTLE_HOP = 16 };        /* (the last: within the stream, where the picture is back after two cycles) */
/* A step up is tried after a second without losses, and three times as long after each one that did not last MLR_SOON. Until 0.7.3 it took 6 s to 16-QAM and 12 more to 64-QAM: live on 2026-12-29
 * four disturbances of 0.4 s kept the picture at 15 to 30 Mbit/s for 50 of 66 s. A change of rate costs 0 to 2 cycles (there, seven of them) */
#define MLR_HOLD_MIN(to)  1000000u
#define MLR_QUICK     140
/* Each step up waits on its own account: until 0.5.4 a 64-QAM that did not hold also kept the way from QPSK to 16-QAM shut, for three minutes at a time, though that
 * one held for 20 to 85 s (live 2026-12-29). It waits longer only if the step did not even last MLR_SOON */
#define MLR_HOLD_MOST(to) ((to) == 4 ? 30000000u : 180000000u)
#define MLR_SOON      8000000u
/* Banks right of a thousand over MLR_SLOW, below which it steps down. 64-QAM lost 1.1 % of its banks live and in its worst five seconds 2.3 % (2026-12-28): with 985 for it
 * too it would have gone down to 16 Mbit/s and come back over and over. The pictures that a lost bank hurts are few either way; the rate chosen is to hold */
#define MLR_POOR(now) 970u                                           /* (16-QAM: 985 until 0.7.3, and half of the bits were given away for 1.6 % lost, live 2026-12-29) */
/* A weak signal gets better with a slower rate, somebody else's packets do not: live on 2026-12-29 64-QAM lost 16 % of its banks, 16-QAM 13 % and QPSK 20 %, and three quarters of the
 * picture's bits were given away for nothing. So a step down is judged after MLR_JUDGE cycles: if less than half of the losses are gone it goes back up and stays there, MLR_STAY and twice as
 * long each time, as long as it loses no more than twice what the slower rate did. A rate that lost half of its banks or more is not gone back to that way */
enum { MLR_JUDGE = 420, MLR_WORSE = 280 };                          /* 3 s, 2 s */
#define MLR_STAY      20000000u
#define MLR_STAY_MOST 160000000u
typedef struct {
    int      want, now;                  /* bits of a tone: 2, 4, 6 */
    uint8_t  ok[MLR_SLOW];               /* banks right of the last cycles with the VTX, of 4 */
    uint32_t n, sum, settle;
    uint64_t since, hold[2], good;         /* the last change; how long until a step up; when the wanted rate began to hold */
    int      went_up;
    uint32_t judge, before, slower;      /* a step down is being judged; the loss of a thousand before it and at the slower rate */
    uint64_t stay, stays;                /* how long the last one, and until when */
    uint64_t failed[2];                  /* when each step up last did not hold */
} ml_rate;
static uint32_t mlr_loss(const ml_rate *r, uint32_t last) {          /* of a thousand, over the last cycles */
    uint32_t sum = 0u;
    if (last > r->n) last = r->n;
    if (last > MLR_SLOW) last = MLR_SLOW;
    for (uint32_t k = 1u; k <= last; k++) sum += r->ok[(r->n - k) % MLR_SLOW];
    return last ? 1000u - sum * 250u / last : 0u;
}
static void mlr_to(ml_rate *r, int to, uint64_t now) { r->now = to; r->n = r->sum = 0u; r->settle = MLR_SETTLE; r->since = r->good = now; }
static void mlr_want(ml_rate *r, int want, uint64_t now) { r->want = want; r->hold[0] = MLR_HOLD_MIN(4); r->hold[1] = MLR_HOLD_MIN(6); r->went_up = 0; r->judge = 0u; r->stay = r->stays = 0u; r->failed[0] = r->failed[1] = 0u; mlr_to(r, want, now); }
/* another channel, the VTX still linked: it goes on at the rate it had, but what was lost on the old channel says nothing about this one */
static void mlr_moved(ml_rate *r, uint32_t settle, uint64_t now) { const int at = r->now; mlr_want(r, r->want, now); r->now = at; r->settle = settle; }
static void mlr_try(ml_rate *r, uint64_t now) { r->slower = mlr_loss(r, MLR_SLOW); r->stays = now + MLR_STAY; r->went_up = 1; mlr_to(r, r->now + 2, now); }
/* after each cycle in which the VTX was heard: how many of its four banks were right. -> the rate to ask for */
static int mlr_cycle(ml_rate *r, uint32_t right, uint64_t now) {
    if (r->settle) { r->settle--; return r->now; }                    /* the change itself costs some */
    const uint32_t i = r->n % MLR_SLOW;
    if (r->n >= MLR_SLOW) r->sum -= r->ok[i];
    r->ok[i] = (uint8_t)right; r->sum += right; r->n++;
    uint32_t fast = 0u;
    if (r->n >= MLR_FAST) for (uint32_t k = 1u; k <= MLR_FAST; k++) fast += r->ok[(r->n - k) % MLR_SLOW];
    int bad = r->n >= MLR_FAST && fast < 4u * MLR_FAST * 80u / 100u, poor = r->n >= MLR_SLOW && r->sum < 4u * MLR_SLOW * MLR_POOR(r->now) / 1000u;
    const int awful = r->n >= MLR_FAST && fast < 4u * MLR_FAST / 2u;
    if (r->judge) {
        if (!awful && r->n < MLR_JUDGE && !(r->now < r->want && r->n >= MLR_QUICK && now - r->since >= r->hold[r->now == 4] && mlr_loss(r, MLR_QUICK) <= 5u)) return r->now;   /* (or clean again: a short trouble is over) */
        const uint32_t after = mlr_loss(r, MLR_JUDGE);
        r->judge = 0u;
        if (!awful && r->before < 500u && 2u * after > r->before && r->now < r->want) {
            r->stay = !r->stay ? MLR_STAY : 2u * r->stay > MLR_STAY_MOST ? MLR_STAY_MOST : 2u * r->stay;
            r->stays = now + r->stay; r->slower = after; r->went_up = 0;
            mlr_to(r, r->now + 2, now);
            return r->now;
        }
        if (2u * after <= r->before) r->stay = 0u;
    }
    if (now < r->stays) {
        const uint32_t most = 2u * r->slower > 100u ? 2u * r->slower : 100u;
        bad = awful || (r->n >= MLR_WORSE && mlr_loss(r, MLR_WORSE) > most); poor = 0;
        if (!bad) return r->now;
        r->stays = 0u;                                               /* worse than the slower one after all */
    } else if (r->stays) {                                           /* over: the losses here were not the rate's, so before a slower one the faster one is tried */
        const int k = r->now == 4;
        r->stays = 0u;
        if (r->now < r->want && (bad || poor) && !awful && (!r->failed[k] || now - r->failed[k] >= r->hold[k])) { mlr_try(r, now); return r->now; }
    }
    if ((bad || poor) && r->now > 2) {
        uint64_t *h = &r->hold[r->now == 6];
        if (r->went_up) r->failed[r->now == 6] = now;
        if (r->went_up && now - r->since < MLR_SOON) *h = 3u * *h > MLR_HOLD_MOST(r->now) ? MLR_HOLD_MOST(r->now) : 3u * *h;   /* it was too early */
        else if (now - r->since > 60000000u) *h = MLR_HOLD_MIN(r->now);
        r->went_up = 0;
        /* (a short bad stretch says little: what is judged is the loss over the time before, where there is enough of it) */
        r->before = awful ? 1000u - fast * 1000u / (4u * MLR_FAST) : mlr_loss(r, r->n >= MLR_JUDGE ? MLR_SLOW : r->n);
        r->judge = 1u;
        mlr_to(r, r->now - 2, now);
        return r->now;
    }
    if (r->n >= MLR_SLOW && r->sum < 4u * MLR_SLOW * 995u / 1000u) r->good = now;
    if (r->now < r->want && r->n >= MLR_QUICK && now - r->since >= r->hold[r->now == 4] && mlr_loss(r, MLR_QUICK) <= 5u) { r->went_up = 1; mlr_to(r, r->now + 2, now); return r->now; }
    /* among other senders it is never quite without losses: then twice as long, and the faster rate is tried as above, against the loss here */
    if (r->now < r->want && r->n >= MLR_SLOW && now - r->since >= 2u * r->hold[r->now == 4]) {
        mlr_try(r, now);
        return r->now;
    }
    if (r->now > 2 && now - r->good > 60000000u && r->n >= MLR_SLOW) r->hold[r->now == 6] = MLR_HOLD_MIN(r->now);
    return r->now;
}
#endif
