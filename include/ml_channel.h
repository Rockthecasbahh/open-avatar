/* ml_channel.h - the Moonlight VTX's channels: which there are, which are allowed, where 40 MHz fit, and which one to use. For the session, its menu and the receiver.
 * The two lists are the maker's (read in the VRX's and the VTX's programs): CE 5735, 5770, 5805, 5839; FCC 5660, 5695, 5735, 5770, 5805, 5878, 5914, 5839.
 * Header only, no radio code. SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef ML_CHANNEL_H
#define ML_CHANNEL_H
#include <stdint.h>
#include <string.h>

/* ce: its name in the CE list, "" if it is not in it; wide: the 40 MHz mode there: 0 never, 1 with FCC only, 2 always. The maker's VRX has it on 5695, 5770 and 5878, the VTX's own list 5839 as well.
 * Left out are those where it would reach below 5650 or beyond 5925, and without FCC below 5725 or beyond 5875 */
typedef struct { const char *ce, *fcc; int mhz, wide; } ml_channel;
enum { MLC_CHANNELS = 8, MLC_CHP = 5 };
static const ml_channel ml_channels[MLC_CHANNELS] = {
    { "", "CH1", 5660, 0 }, { "", "CH2", 5695, 1 }, { "CH1", "CH3", 5735, 1 }, { "CH2", "CH4", 5770, 2 }, { "CH3", "CH5", 5805, 2 }, { "CHP", "CHP", 5839, 2 }, { "", "CH6", 5878, 1 }, { "", "CH7", 5914, 0 } };
static inline int mlc_at(int mhz) { for (int i = 0; i < MLC_CHANNELS; i++) if (ml_channels[i].mhz == mhz) return i; return -1; }
static inline int mlc_allowed(int i, int fcc) { return i >= 0 && i < MLC_CHANNELS && (fcc || ml_channels[i].ce[0]); }
static inline int mlc_wide(int i, int fcc) { return mlc_allowed(i, fcc) && ml_channels[i].wide >= (fcc ? 1 : 2); }
static inline const char *mlc_name(int i, int fcc) { return i < 0 || i >= MLC_CHANNELS ? "" : fcc ? ml_channels[i].fcc : ml_channels[i].ce; }
/* The VTX's power (value + 4 = dBm): without FCC the 25 mW of the CE rules, with it up to 1200 mW (the VTX takes 1000 and 1200 only if it is unlocked itself) */
static inline int mlc_power_ok(int v, int fcc) { return v == 10 || (fcc && (v == 19 || v == 21 || v == 23 || v == 24 || v == 25 || v == 26)); }

/* ---- the choice. What is known of a channel: how busy it was when it was listened to, and how the link did there */
typedef struct { int have, busy; double low; double loss; uint64_t loss_us; int refused; double ear; int ear_n; } mlc_seen;    /* ear: how well the VTX hears us there, dB, by its own word (so many) */    /* refused: that loss is a guess, the VTX did not come along: says nothing of the neighbours. busy: % of the time somebody sends; low: its quiet, dB; loss: banks lost of a hundred, when */
#define MLC_SOON_US   10000000u               /* 10 s: left again so soon after coming, or lost there so shortly before */
#define MLC_REACH     150                     /* MHz: so far a trouble may reach */
#define MLC_FORGET_US 120000000u              /* two minutes: the loss counts less and less */
#define MLC_EAR_N     10                      /* words of the VTX until its measure of our calls counts */
static inline void mlc_ear(mlc_seen *s, double db) { if (s->ear_n < 64) s->ear_n++; s->ear += (db - s->ear) / s->ear_n; }
/* What a channel costs: less is better. wide: 50 Mbit/s are wanted */
static inline double mlc_cost(const mlc_seen s[MLC_CHANNELS], int i, int fcc, int wide, uint64_t now) {
    double low = 1e9, c = 0;
    for (int k = 0; k < MLC_CHANNELS; k++) if (s[k].have && mlc_allowed(k, fcc) && s[k].low < low) low = s[k].low;
    if (s[i].have) c += s[i].busy + (s[i].low > low + 3 ? 4 * (s[i].low - low - 3) : 0);
    else c += 15;                                                                            /* not listened to */
    if (!ml_channels[i].ce[0]) c += 10;                                                      /* outside 5725..5850 MHz, where others have rights of their own: by itself only if it is clearly better */
    if (mlc_wide(i, fcc) && wide) {                                                          /* 40 MHz take in half of what the neighbours hear */
        for (int k = 0; k < MLC_CHANNELS; k++) if (k != i && s[k].have) { const int d = ml_channels[k].mhz - ml_channels[i].mhz; if (d > -40 && d < 40) c += s[k].busy / 4.0; }
    } else if (wide) c += 30;                                                                /* half the bitrate */
    double ear = -99; for (int k = 0; k < MLC_CHANNELS; k++) if (s[k].ear_n >= MLC_EAR_N && mlc_allowed(k, fcc) && s[k].ear > ear) ear = s[k].ear;
    if (s[i].ear_n >= MLC_EAR_N && s[i].ear < ear - 3) c += 2 * (ear - s[i].ear - 3);       /* (live 2026-12-30: 14 dB on 5878, 22 on 5735, 5770 and 5805) */
    if (s[i].loss_us && now - s[i].loss_us < MLC_FORGET_US) c += 2 * s[i].loss * (1.0 - (double)(now - s[i].loss_us) / MLC_FORGET_US);
    /* What was just lost next door is likely lost here too: a Wi-Fi router takes 80 MHz and is heard beyond them. (Live on 2026-12-29: 5839 lost, then 5735, 5805 and 5770 tried, all in the
     * same trouble, 5 s; 5695 was well) */
    for (int k = 0; k < MLC_CHANNELS; k++) if (k != i && s[k].loss_us && !s[k].refused && now - s[k].loss_us < MLC_SOON_US) { const int d = ml_channels[k].mhz - ml_channels[i].mhz, far = d < 0 ? -d : d; if (far < MLC_REACH) c += s[k].loss * (1.0 - (double)far / MLC_REACH); }
    return c;
}
/* The best one; `at`, where we are, stays unless another is better by `margin`. all40: only those with room for 40 MHz (the others would cost the running stream) */
static inline int mlc_best_of(const mlc_seen s[MLC_CHANNELS], int at, int fcc, int wide, int all40, double margin, uint64_t now) {
    int best = mlc_allowed(at, fcc) ? at : -1; double c = best < 0 ? 1e9 : mlc_cost(s, at, fcc, wide, now) - margin;
    for (int i = 0; i < MLC_CHANNELS; i++) if (i != at && mlc_allowed(i, fcc) && (!all40 || mlc_wide(i, fcc))) { const double x = mlc_cost(s, i, fcc, wide, now); if (x < c) c = x, best = i; }
    return best;
}
static inline int mlc_best(const mlc_seen s[MLC_CHANNELS], int at, int fcc, int wide, double margin, uint64_t now) { return mlc_best_of(s, at, fcc, wide, 0, margin, now); }

/* ---- while the link stands: is it time to leave? Asked after every cycle of 7 ms. (Until 0.7.2 once a second, and it took 8 bad ones and 10 s of link: far too slow in the air. A change
 * within the stream costs one or two cycles, live on 2026-12-29 in five of five, so leaving early costs next to nothing.) */
#define MLC_BETTER    15.0                    /* for the choice before the first call */
enum { MLC_RING = 700, MLC_START = 280, MLC_NEW = 8 };        /* cycles: 5 s remembered; none left in the first 2 s of a link; the first ones on a new channel do not count */
/* so many cycles with this loss of a thousand: leave for a channel that costs so much less. The first: nothing at all came. The second is where the rate's rule steps down as well
 * (ml_rate.h): the channel is asked first. The last only on the ground */
enum { MLC_DEAD = 20, MLC_DEAD_QUIET = 70, MLC_DEAD_WEAK = 200 };    /* (weak: the signal alone is too low, another channel is the last thing left to try, 1.4 s; 41 of 65 changes in flight were for a weak signal and helped nothing) */
static const struct { int cycles, loss; double better; } mlc_tiers[3] = { { 40, 200, 5 }, { 280, 100, 5 }, { 700, 30, 4 } };
/* Left again within MLC_SOON_US after coming: it was no better there. After the second such one the next waits 4 s, then 8, 16, 32, 64: losses that go along are not the channel's. Only
 * a channel that has not failed just now is worth a try at once while 40 of 100 are lost here, once through all of them (MLC_ROUND) */
#define MLC_ROUND     5
#define MLC_REST_MOST 8000000u                 /* (64 s until 0.8.3: with every channel bad but one that had become free, up to a minute without a picture; found in a simulation) */
#define MLC_GOOD      280                     /* 2 s with less than 3 of 100 lost: this channel was better, and nothing is held against the next change. (0.7.3 counted a change as vain if it came soon after the rest
                                               * before it, however good the channel had been meanwhile: live on 2026-12-29 three of four disturbances fell into such rests, and the rate went down instead) */
typedef struct { uint8_t ok[MLC_RING]; uint32_t n, on, fresh; int moves, vain, round, why, refused, dead, like; double loss; uint64_t moved, rest; } mlc_watch;
typedef struct { int ok, armed, at40, noisy, fade, right, none; } mlc_now;
/* ok: linked with a picture, nothing else under way; armed (or not known); at40: 40 MHz run; noisy: the noise is well above what it was; fade: the signal well below it; right: of the four
 * banks of this cycle, 0 also if nothing was there; none: the VTX's rows did not even stand out.
 * dead, like: cycles since the last bank that was right, and in how many of them the rows stood out. In less than 6 of 10, and no more noise than before (noise alone looks like it in up to 25 of 100): something is in the way, or the VTX is off. That is not the channel's, and nobody would hear the change: we stay and go on
 * calling. (Until 0.8.2 we began a change after 9 such cycles, also live when the VTX was unplugged: going to and fro between two channels then took until 1.8 s after an obstacle of 1.8 s) */
/* (Less than 8 cycles like it say nothing yet: noise alone began a change 0.05 s into a silence, live 2026-12-29. After 2 s the link itself counts as lost, so no longer than that) */
static inline int mlc_empty(uint32_t dead, uint32_t like) { return 10 * like < 6 * dead; }
static inline int mlc_nobody(uint32_t dead, uint32_t like, int noisy) { return dead && dead < 290 && !noisy && (like < 8 || mlc_empty(dead, like)); }
static inline double mlc_lost(const mlc_watch *w, uint32_t last) {
    uint32_t sum = 0u;
    if (last > w->n) last = w->n;
    if (last > MLC_RING) last = MLC_RING;
    for (uint32_t k = 1u; k <= last; k++) sum += w->ok[(w->n - k) % MLC_RING];
    return last ? 1000.0 - sum * 250.0 / last : 0.0;
}
static inline void mlc_arrived(mlc_watch *w) { w->n = 0u; w->fresh = MLC_NEW; w->dead = w->like = 0; }
/* the link was lost: the next one begins anew, with its 2 s in which no channel is left */
static inline void mlc_gone(mlc_watch *w) { w->n = w->on = 0u; w->dead = w->like = 0; }
static inline void mlc_followed(mlc_watch *w) { w->refused = 0; }
/* the VTX did not come along to `to`, and was found again where it was: another one next time if there is one as good; at once, then after 1 s, 2, 4 ... 16 */
static inline void mlc_refused(mlc_watch *w, mlc_seen s[MLC_CHANNELS], int to, uint64_t now) {
    if (to >= 0) { s[to].loss = 10; s[to].loss_us = now; s[to].refused = 1; }
    if (w->vain) w->vain--;
    w->refused++; w->moved = now; w->rest = w->refused < 2 ? 200000u : w->refused > 6 ? 16000000u : 1000000u << (w->refused - 2);
}
/* -> the channel to go to, or -1 */
static inline int mlc_cycle(mlc_watch *w, mlc_seen s[MLC_CHANNELS], int at, int fcc, int wide, const mlc_now *c, uint64_t now) {
    if (!c->ok || at < 0) { mlc_gone(w); return -1; }
    if (w->fresh) { w->fresh--; return -1; }
    if (c->right && w->dead >= 20 && !c->noisy && mlc_empty(w->dead, w->like)) mlc_arrived(w);   /* over: what was lost behind it is not held against the channel (5 cycles until 0.8.3: a
                                                                                             * jammer that left one cycle in six was never left) */
    w->ok[w->n % MLC_RING] = (uint8_t)c->right; w->n++; w->on++; if (c->right) w->dead = w->like = 0; else { w->dead++; w->like += !c->none; }
    if (mlc_nobody(w->dead, w->like, c->noisy)) return -1;
    if (w->n % 140u == 0u) { s[at].loss = mlc_lost(w, MLC_RING) / 10.0; s[at].loss_us = now; s[at].refused = 0; }
    if (w->n >= MLC_GOOD && w->n % 10u == 0u && (w->vain || w->round || w->refused) && mlc_lost(w, MLC_GOOD) < 30) { w->vain = w->round = w->refused = 0; w->rest = 0u; }
    const int rests = w->moved && now - w->moved < w->rest;
    if (w->on < MLC_START || (rests && (w->refused || w->round >= MLC_ROUND || w->n < 40u || w->n % 10u || mlc_lost(w, 40u) < 400))) return -1;
    int why = -1; double loss = 0;
    if (w->n >= MLC_DEAD && !c->right) { const uint32_t need = c->noisy ? MLC_DEAD : c->fade ? MLC_DEAD_WEAK : MLC_DEAD_QUIET; if (w->n >= need && (loss = mlc_lost(w, need)) >= 1000.0) why = 0; }
    for (int i = 0; why < 0 && i < 3; i++) {
        if (w->n < (uint32_t)mlc_tiers[i].cycles || (i < 2 && c->fade) || (i == 2 && c->armed) || (i && w->n % 10u)) continue;
        if (!i && mlc_lost(w, 10u) < mlc_tiers[0].loss / 2) continue;                     /* (it is over already) */
        if ((loss = mlc_lost(w, (uint32_t)mlc_tiers[i].cycles)) >= mlc_tiers[i].loss) why = i + 1;
    }
    if (why < 0) return -1;
    const mlc_seen was = s[at];
    const double last = mlc_lost(w, 8u);                                                   /* how bad it is right now: over the whole time a trouble that has just begun looks small */
    s[at].loss = (last > loss ? last : loss) / 10.0; s[at].loss_us = now; s[at].refused = 0;
    const int to = mlc_best_of(s, at, fcc, wide, c->at40, why ? mlc_tiers[why - 1].better : 0, now);
    if (to < 0 || to == at || (rests && (why > 1 || (s[to].loss_us && now - s[to].loss_us < MLC_SOON_US && s[to].loss >= 5)))) { s[at] = was; return -1; }
    if (rests) w->round++;
    else w->vain = w->moved && now - w->moved < w->rest + MLC_SOON_US ? w->vain + 1 : 0;
    w->rest = w->vain < 2 ? 0u : w->vain > 2 ? MLC_REST_MOST : 4000000u << (w->vain - 2);
    w->moved = now; w->moves++; w->why = why; w->loss = loss / 10.0; w->n = 0u;
    return to;
}
#endif
