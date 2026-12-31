/*
 * ml_ctl.h — what the goggles and a Moonlight VTX tell each other besides the video: settings (a command in the beacon, its answer in the
 * messages before a bank's video), the VTX's reports, and the steps of pairing. Only bytes and times in here, no radio: tested on the PC against
 * the recordings (test/ml_ctl_test.c).
 *
 * The formats are facts from AVATAR-OPENRF's docs/PORTING.md section 6 and native/avatar/bindflow.h (Fire18Parrot, GPL-2.0-only; no code taken) and
 * from the project's own recordings of a real VRX: its two commands and the VTX's answers to them come out of mlc_inner() byte for byte.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_CTL_H
#define ML_CTL_H

#include <stdint.h>
#include <string.h>

#define MLC_PIECE   10            /* bytes of a command in one beacon: with their length byte they fill it (byte 25 on) */
#define MLC_PIECES  8
#define MLC_TRIES   12            /* rounds of 32 beacons (0.23 s) a command is sent for at most; usually 1 to 7 */
enum { MLC_CAMERA = 0x1c, MLC_SYSTEM = 0x0d };
enum { MLC_NONE, MLC_SENDING, MLC_DONE, MLC_NO_ANSWER };

static inline uint16_t mlc_rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static inline uint32_t mlc_rd32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static inline uint16_t mlc_sum(const uint8_t *p, int n) { uint32_t s = 0; for (int i = 0; i < n; i++) s += p[i]; return (uint16_t)s; }

/* The outer frame: ff 5a 0f, length, sum of these five | payload | sum of the payload. Its length */
static inline int mlc_outer(const uint8_t *payload, int n, uint8_t *out) {
    const uint8_t h[5] = { 0xff, 0x5a, 0x0f, (uint8_t)n, (uint8_t)(n >> 8) };
    memcpy(out, h, 5);
    out[5] = (uint8_t)mlc_sum(h, 5);
    memcpy(out + 6, payload, (size_t)n);
    const uint16_t s = mlc_sum(payload, n);
    out[6 + n] = (uint8_t)s; out[7 + n] = (uint8_t)(s >> 8);
    return n + 8;
}
/* The payload of a command: 20, message | ff 5a 00, command, sequence, length, sum of these ten | sum of the data | data. Its length */
static inline int mlc_inner(uint8_t message, uint8_t command, uint16_t seq, const uint8_t *data, int n, uint8_t *out) {
    out[0] = 0x20; out[1] = message;
    uint8_t *h = out + 2;
    h[0] = 0xff; h[1] = 0x5a; h[2] = 0; h[3] = command;
    h[4] = (uint8_t)seq; h[5] = (uint8_t)(seq >> 8);
    h[6] = (uint8_t)n; h[7] = (uint8_t)(n >> 8); h[8] = h[9] = 0;
    h[10] = (uint8_t)mlc_sum(h, 10);
    const uint16_t s = mlc_sum(data, n);
    h[11] = (uint8_t)s; h[12] = (uint8_t)(s >> 8);
    memcpy(h + 13, data, (size_t)n);
    return 15 + n;
}

typedef struct {
    int     state;                /* MLC_* */
    int     n, len[MLC_PIECES];   /* its pieces, each an element of the beacon: length << 2, the bytes */
    uint8_t piece[MLC_PIECES][1 + MLC_PIECE];
    uint8_t want[40]; int want_n; /* how its answer begins; 0: none comes */
    int     tries, most, on;      /* on: a round has begun */
    int     rec;                  /* it is about what the VTX records: its picture stops, but it needs no long pause after it */
} mlc_cmd;

static inline int mlc_pack(mlc_cmd *c, const uint8_t *payload, int n, const uint8_t *want, int want_n, int most) {
    uint8_t f[MLC_PIECES * MLC_PIECE];
    if (n + 8 > (int)sizeof f || want_n > (int)sizeof c->want) return -1;
    const int len = mlc_outer(payload, n, f);
    memset(c, 0, sizeof *c);
    for (int at = 0; at < len; at += MLC_PIECE, c->n++) {
        const int m = len - at < MLC_PIECE ? len - at : MLC_PIECE;
        c->piece[c->n][0] = (uint8_t)(m << 2);
        memcpy(c->piece[c->n] + 1, f + at, (size_t)m);
        c->len[c->n] = m + 1;
    }
    if (want_n) memcpy(c->want, want, (size_t)want_n);
    c->want_n = want_n; c->most = most; c->state = MLC_SENDING;
    return 0;
}

/* The VTX stores what it is sent for good and does not check it: only values seen in the goggles' menus */
static inline int mlc_camera_ok(int command, int v) {
    static const int ev[] = { -10, -7, -3, 0, 3, 7, 10 };
    static const int shutter[] = { 0, 60, 80, 100, 120, 160, 200, 240, 320, 400, 500, 640, 800, 1000, 1250, 1600, 2000, 2500, 3200, 4000, 5000, 6400, 8000 };
    static const int iso[] = { 0, 100, 200, 400, 800, 1600, 3200, 6400, 8000, 10000, 12800, 16000, 20000, 25600, 51200 };
#define IN(l) do { for (unsigned i = 0; i < sizeof l / sizeof *l; i++) if (l[i] == v) return 1; return 0; } while (0)
    switch (command) {
    case 1: case 7: return v >= 0 && v <= 2;                     /* scene: day, race, night; ratio: 4:3, 16:9, 4:3 full */
    case 2: IN(ev);                                              /* exposure, tenths */
    case 3: case 4: case 25: case 26: return v >= 1 && v <= 10;  /* saturation, sharpness; of the VTX's recording */
    case 5: return v == 0 || (v >= 3000 && v <= 7500);           /* white balance, 0 automatic */
    case 6: return v == 0 || v == 180;
    case 9: case 10: return v == 0;                              /* the VTX's recording: start, stop; sent without a value */
    case 11: case 21: case 23: case 24: case 29: case 31: return v == 0 || v == 1;
    case 19: IN(shutter);
    case 20: IN(iso);
    case 22: return v == 5 || v == 10 || v == 30 || v == 255;
    case 27: case 28: return v >= 0 && v <= 3;                   /* noise reduction */
    }
#undef IN
    return 0;
}
static inline int mlc_camera(mlc_cmd *c, int command, int v, uint16_t seq) {
    uint8_t p[40];
    const uint8_t d[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    if (!mlc_camera_ok(command, v)) return -1;
    const int n = mlc_inner(MLC_CAMERA, (uint8_t)command, seq, d, command == 9 || command == 10 ? 0 : 4, p);
    return mlc_pack(c, p, n, p, n, MLC_TRIES);                   /* the answer is the command itself */
}
static inline int mlc_size(mlc_cmd *c, int w, int h, int fps, uint16_t seq) {
    uint8_t p[40];
    if (!((w == 1280 && h == 720) || (w == 1920 && h == 1080)) || (fps != 60 && fps != 100)) return -1;
    const uint8_t d[6] = { 0, (uint8_t)w, (uint8_t)(w >> 8), (uint8_t)h, (uint8_t)(h >> 8), (uint8_t)fps };
    const int n = mlc_inner(MLC_CAMERA, 8, seq, d, 6, p);
    return mlc_pack(c, p, n, p, n, MLC_TRIES);
}
/* What the VTX records itself, on its card: the same command with 1 in front, not 0. Its answer is the command, then its picture starts again (2 to 4 s without one).
 * Heard from a real VRX with a Moonlight on 2026-12-30: the six with 60 and 30 pictures; 9 and 10, start and stop, without any data. 1080p at 100 is in the list
 * of the Moonlight's recording board and in its manual, 720p at 100 on the Mini 1S's page: not heard. The VTX refuses nothing, which VTX has which: ml_rec.h */
static const struct { uint16_t w, h; uint8_t fps; const char *name; } mlc_rec[] = {      /* in the VRX's order */
    { 3840, 2160, 60, "4KP60" }, { 3840, 2160, 30, "4KP30" }, { 2704, 1520, 60, "2.7KP60" }, { 2704, 1520, 30, "2.7KP30" },
    { 1920, 1080, 100, "1080P100" }, { 1920, 1080, 60, "1080P60" }, { 1280, 720, 100, "720P100" }, { 1280, 720, 60, "720P60" } };
#define MLC_RECS ((int)(sizeof mlc_rec / sizeof *mlc_rec))
static inline int mlc_rec_at(int h, int fps) { for (int i = 0; i < MLC_RECS; i++) if (mlc_rec[i].h == h && mlc_rec[i].fps == fps) return i; return -1; }
static inline int mlc_rec_size(mlc_cmd *c, int h, int fps, uint16_t seq) {
    uint8_t p[40];
    const int i = mlc_rec_at(h, fps);
    if (i < 0) return -1;
    const uint8_t d[6] = { 1, (uint8_t)mlc_rec[i].w, (uint8_t)(mlc_rec[i].w >> 8), (uint8_t)h, (uint8_t)(h >> 8), (uint8_t)fps };
    const int n = mlc_inner(MLC_CAMERA, 8, seq, d, 6, p), r = mlc_pack(c, p, n, p, n, MLC_TRIES);
    c->rec = r == 0;
    return r;
}
/* power: value + 4 = dBm: 10 25 mW, 19 200, 21 300, 23 500, 24 600. standby: 1 low power until armed, 0 full power at once (the VTX's own value
 * is the other way round) */
static inline int mlc_system(mlc_cmd *c, uint8_t what, uint8_t v, int three) {
    uint8_t p[40], a[40];
    const uint8_t d[3] = { what, v, 0 }, r[2] = { what, 0 };
    const int n = mlc_inner(MLC_SYSTEM, 4, 0, d, three ? 3 : 2, p), m = mlc_inner(MLC_SYSTEM, 4, 0, r, 2, a);
    return mlc_pack(c, p, n, a, m, MLC_TRIES);
}
static inline int mlc_power(mlc_cmd *c, int v) {
    if (v != 10 && v != 19 && v != 21 && v != 23 && v != 24) return -1;
    return mlc_system(c, 0x35, (uint8_t)v, 1);
}
static inline int mlc_standby(mlc_cmd *c, int on) { return on != 0 && on != 1 ? -1 : mlc_system(c, 0x61, (uint8_t)!on, 0); }
/* After its picture size changed the VTX says so and sends no video until its number comes back */
static inline int mlc_confirm(mlc_cmd *c, uint32_t number) {
    const uint8_t p[5] = { 8, (uint8_t)number, (uint8_t)(number >> 8), (uint8_t)(number >> 16), (uint8_t)(number >> 24) };
    return mlc_pack(c, p, 5, NULL, 0, 2);
}
/* The element for the beacon numbered n (its 5-bit counter), or 0: a piece in every third of a round's 32 */
static inline int mlc_next(mlc_cmd *c, uint32_t n, const uint8_t **element) {
    const uint32_t at = n & 31u;
    if (c->state != MLC_SENDING) return 0;
    if (at == 0u) {
        if (c->tries >= c->most) { c->state = c->want_n ? MLC_NO_ANSWER : MLC_DONE; return 0; }
        c->tries++; c->on = 1;
    }
    if (!c->on || at % 3u || at / 3u >= (uint32_t)c->n) return 0;
    *element = c->piece[at / 3u];
    return c->len[at / 3u];
}
/* 1 if payload is what it waits for */
static inline int mlc_answer(mlc_cmd *c, const uint8_t *payload, int n) {
    if (c->state != MLC_SENDING || !c->tries || !c->want_n || n < c->want_n || memcmp(payload, c->want, (size_t)c->want_n)) return 0;
    c->state = MLC_DONE;
    return 1;
}

/* ---- the VTX's messages: [total][length] and frames, in front of a bank's video and alone in its control banks ---- */

typedef void (*mlc_on_message)(void *ctx, const uint8_t *payload, int n);
static inline int mlc_messages(const uint8_t *u, int n, mlc_on_message on, void *ctx) {
    int got = 0;
    for (int i = 4; i + 8 <= n;) {
        if (u[i] != 0xff || u[i + 1] != 0x5a || u[i + 2] != 0x0f) break;
        const int len = mlc_rd16(u + i + 3);
        if ((uint8_t)mlc_sum(u + i, 5) != u[i + 5] || len < 1 || i + 8 + len > n || mlc_sum(u + i + 6, len) != mlc_rd16(u + i + 6 + len)) break;
        on(ctx, u + i + 6, len);
        got++;
        i += 8 + len;
    }
    return got;
}

typedef struct {
    int      have;                /* a report has come */
    double   volt, temp_c, snr_db;
    int      standby, armed, errors;
    int      rec_have, rec, room; /* it has told its recording (mlc_card()): 0 idle, 1 records, 2 no card or a full one; free on the card, tenths of a GB */
    uint32_t down_khz, up_khz;
} mlc_report;
/* 20 0e: 109 bytes, one to six a second */
static inline int mlc_status(const uint8_t *p, int n, mlc_report *r) {
    if (n < 15 + 41 || p[0] != 0x20 || p[1] != 0x0e) return 0;
    const uint8_t *d = p + 15;
#define BE16(i) ((uint32_t)d[i] << 8 | d[(i) + 1])
#define BE32(i) ((uint32_t)d[i] << 24 | (uint32_t)d[(i) + 1] << 16 | (uint32_t)d[(i) + 2] << 8 | d[(i) + 3])
    (void)0;
    r->have = 1;
    r->volt = BE16(1) * 18.162 / 1023.0;
    r->temp_c = (4825.0 * BE16(3) - 777000.0) / 1e4;
    const double ratio = BE16(5) / 64.0;
    double db = 0, x = ratio;                                    /* 10 log10, without the maths library */
    if (x > 0) { while (x >= 10) { x /= 10; db += 10; } while (x < 1) { x *= 10; db -= 10; }
        double y = (x - 1) / (x + 1), y2 = y * y, t = y, s = 0; for (int k = 1; k < 60; k += 2) { s += t / k; t *= y2; } db += 10 * 2 * s / 2.302585092994046; }
    r->snr_db = db;
    r->errors = d[7]; r->standby = d[12] != 0; r->armed = d[13] != 0;
    r->up_khz = BE32(33); r->down_khz = BE32(37);
#undef BE16
#undef BE32
    return 1;
}
/* 20 2f, its data beginning with 1: the recording and the card, as 1, state, free tenths of a GB (32 bits); after linking, at each change and every 5 s while it
 * records. Without a card all of it was 0 (recorded 2026-12-25), with one 0 and 58.6 GB, then 1 and 58.5 GB (live 2026-12-30) */
static inline int mlc_card(const uint8_t *p, int n, mlc_report *r) {
    if (n < 21 || p[0] != 0x20 || p[1] != 0x2f || p[8] != 6 || p[15] != 1) return 0;
    const uint32_t room = mlc_rd32(p + 17);
    r->rec_have = 1; r->room = room > 1000000u ? 1000000 : (int)room;
    r->rec = p[16] == 1 ? 1 : p[16] == 2 || !room ? 2 : 0;
    return 1;
}
/* 01: the link record: whose goggles it takes us for and who it is (ids as in the beacon) */
static inline int mlc_link(const uint8_t *p, int n, uint8_t goggles[4], uint8_t vtx[4]) {
    if (n < 11 || p[0] != 0x01) return 0;
    memcpy(goggles, p + 3, 4); memcpy(vtx, p + 7, 4);
    return 1;
}
/* 04: its picture's size, and the number it wants back */
static inline int mlc_new_size(const uint8_t *p, int n, int *w, int *h, int *fps, uint32_t *number) {
    if (n < 40 || n > 80 || p[0] != 0x04) return 0;
    *w = (int)mlc_rd32(p + 9); *h = (int)mlc_rd32(p + 13); *fps = (int)mlc_rd32(p + 17); *number = mlc_rd32(p + n - 4);
    return *w >= 16 && *w <= 8192 && *h >= 16 && *h <= 8192;
}

/* ---- pairing ----
 * A  waiting beacons with the pairing flag, no VTX named: until one answers          B  the same: its id is read, several times
 * C  beacons that name it, still with the flag: it takes our id and starts again     D  usual waiting beacons, until it answers again
 * E  the usual link: once video has come for five seconds it has kept us
 * As the VRX did it with this VTX (pair1 recording); the times are those seen on air there.
 * A VTX that knows us (bound to these goggles or to the VRX whose number they use) answers A too, before its button is pressed, naming us and not ffffffff. Named in C it does not start
 * again; it falls silent when the button is pressed, and is then heard in A only (live, 2026-12-29: 25 s went by in D). So: silent in C -> A at once; never silent -> D, no button needed. */
enum { MLP_OFF, MLP_A, MLP_B, MLP_C, MLP_D, MLP_E, MLP_PAIRED, MLP_FAILED };
typedef struct {
    int      step;
    uint64_t t0, ts, last, hold;  /* us: begun; this step began; last heard; video without a break since */
    uint8_t  me[4], id[4];
    struct { uint8_t id[4]; int n, any; } seen[4]; int nseen;
    int      video;
    int      stayed;              /* it never fell silent in step C: it was not in pairing mode, and knows us */
    int      known;               /* it named us and never ffffffff: it knows us and is not in pairing mode */
    int      again;               /* step A once more: a VTX that knows us fell silent, so its button was pressed */
    const char *why;
} mlc_pair;

static inline void mlc_pair_go(mlc_pair *p, int step, uint64_t t) { p->step = step; p->ts = p->last = p->hold = t; p->video = 0; }
static inline void mlc_pair_fail(mlc_pair *p, const char *why) { p->why = why; p->step = MLP_FAILED; }
static inline void mlc_pair_start(mlc_pair *p, const uint8_t me[4], uint64_t t) { memset(p, 0, sizeof *p); memcpy(p->me, me, 4); p->t0 = t; mlc_pair_go(p, MLP_A, t); }
static inline int  mlc_pair_runs(const mlc_pair *p) { return p->step >= MLP_A && p->step <= MLP_E; }
/* a VTX's burst where one that answers us has it */
static inline void mlc_pair_heard(mlc_pair *p, uint64_t t) {
    if (p->step == MLP_A) mlc_pair_go(p, MLP_B, t);
    else if (p->step == MLP_D) mlc_pair_go(p, MLP_E, t);
    p->last = t;
}
/* its link record was read (step B) */
static inline void mlc_pair_id(mlc_pair *p, const uint8_t goggles[4], const uint8_t vtx[4]) {
    static const uint8_t none[4] = { 0xff, 0xff, 0xff, 0xff }, zero[4] = { 0 };
    const int any = !memcmp(goggles, none, 4);
    if (p->step != MLP_B || !memcmp(vtx, none, 4) || !memcmp(vtx, zero, 4) || (!any && memcmp(goggles, p->me, 4))) return;   /* somebody else's */
    int i = 0;
    while (i < p->nseen && memcmp(p->seen[i].id, vtx, 4)) i++;
    if (i == p->nseen) { if (i == 4) return; memcpy(p->seen[i].id, vtx, 4); p->seen[i].n = p->seen[i].any = 0; p->nseen++; }
    p->seen[i].n++; p->seen[i].any |= any;
}
static inline void mlc_pair_video(mlc_pair *p, uint64_t t) {
    if (p->step != MLP_E) return;
    if (!p->video || t - p->last > 1000000u) p->hold = t;
    p->video = 1; p->last = t;
}
/* the link was lost in step E: from waiting on again */
static inline void mlc_pair_lost(mlc_pair *p, uint64_t t) { if (p->step == MLP_E) mlc_pair_go(p, MLP_D, t); }
/* t may be a little older than the last event (the time is taken once for all that a slot brings): then nothing has passed. Until 0.7.6 it was subtracted as it was,
 * "60 s without an answer" was true at once, and no binding on the goggles got further than its first microsecond (until 0.7.6) */
static inline void mlc_pair_tick(mlc_pair *p, uint64_t t) {
    if (!mlc_pair_runs(p)) return;
    if (t < p->t0) t = p->t0;
    if (t < p->ts) t = p->ts;
    if (t < p->last) t = p->last;
    if (p->step == MLP_A && t - p->t0 > 60000000u && t - p->ts > 20000000u) mlc_pair_fail(p, "no VTX answered");
    else if (t - p->t0 > 175000000u) mlc_pair_fail(p, "it took too long");
    else if (p->step == MLP_B && t - p->ts > 1000000u) {
        int c = 0, a = 0, v = 0, w = 0;
        for (int i = 0; i < p->nseen; i++) if (p->seen[i].n >= 2) { c++; v = i; if (p->seen[i].any) { a++; w = i; } }
        if (c > 1 && a != 1) mlc_pair_fail(p, "two VTXs answer: switch one off");
        else if (c) { const int i = c > 1 ? w : v; memcpy(p->id, p->seen[i].id, 4); p->known = !p->seen[i].any; p->again = p->stayed = 0; mlc_pair_go(p, MLP_C, t); }
        else if (t - p->ts > 6000000u) { p->nseen = 0; mlc_pair_go(p, MLP_A, t); }
    }
    else if (p->step == MLP_C && p->known && t - p->last > 700000u) { p->nseen = 0; p->again = 1; mlc_pair_go(p, MLP_A, t); }
    else if (p->step == MLP_C && (t - p->last > 700000u || t - p->ts > 6000000u)) { p->stayed = t - p->last <= 700000u; mlc_pair_go(p, MLP_D, t); }   /* silent: it starts again; never silent: it knew us */
    else if (p->step == MLP_D && t - p->ts > (p->known ? 8000000u : 25000000u)) { p->nseen = 0; p->again = p->known; mlc_pair_go(p, MLP_A, t); }
    else if (p->step == MLP_E && p->video && p->last - p->hold > 5000000u) p->step = MLP_PAIRED;
}
/* ---- which VTX answers ----
 * Every VTX bound to our number answers the usual call, and tells its own in its first record (link2: `01 08`, before it is named). Called by another one's number it links all the same, but
 * none of its video can be read (0 of 920 and 0 of 1507 banks live, 2026-12-29). So its number is read first (0.1 s), then it is named. Not when it was surely this one a
 * moment ago: a link lost in the air comes back without a question. */
#define MLI_SURE  10000000u        /* us; a VTX unplugged and another one plugged in takes longer than that to start */
#define MLI_READ   1500000u        /* no number by then: the last one is called, as before 0.7.9 */
#define MLI_TWO     800000u        /* two of them answer: listened for so long */
#define MLI_OTHER   400000u        /* another one than the last: read twice, or for so long (its number comes some four times a second). The last one: once is enough */
typedef struct {
    int      on;                  /* the number is being read */
    uint64_t one;                 /* the first number was read then */
    uint64_t at, sure;            /* us; since when; when it was last certain: its number or its video was read */
    struct { uint8_t id[4]; int n; } seen[4]; int nseen;
    int      two;                 /* more than one answered */
} mlc_who;
static inline int  mlc_who_need(const mlc_who *w, uint64_t t) { return !w->sure || (t > w->sure && t - w->sure > MLI_SURE); }
static inline void mlc_who_sure(mlc_who *w, uint64_t t) { w->sure = t; }
static inline void mlc_who_start(mlc_who *w, uint64_t t) { const uint64_t s = w->sure; memset(w, 0, sizeof *w); w->sure = s; w->on = 1; w->at = t; }
static inline void mlc_who_id(mlc_who *w, const uint8_t me[4], const uint8_t goggles[4], const uint8_t vtx[4]) {
    static const uint8_t none[4] = { 0xff, 0xff, 0xff, 0xff }, zero[4] = { 0 };
    if (!w->on || memcmp(goggles, me, 4) || !memcmp(vtx, none, 4) || !memcmp(vtx, zero, 4)) return;     /* not bound to us, or in pairing mode */
    int i = 0;
    while (i < w->nseen && memcmp(w->seen[i].id, vtx, 4)) i++;
    if (i == w->nseen) { if (i == 4) return; memcpy(w->seen[i].id, vtx, 4); w->seen[i].n = 0; w->nseen++; }
    w->seen[i].n++;
}
/* 0: go on listening; 1: id is the one that answers; 2: not to be read, id is the last one */
static inline int mlc_who_tick(mlc_who *w, const uint8_t last[4], uint64_t t, uint8_t id[4]) {
    if (!w->on) return 0;
    const uint64_t for_us = t > w->at ? t - w->at : 0;      /* (t may be a little older) */
    int best = 0;
    for (int i = 1; i < w->nseen; i++) if (w->seen[i].n > w->seen[best].n) best = i;
    if (w->nseen > 1) {
        if (for_us < MLI_TWO) return 0;
        w->two = 1;
        for (int i = 0; i < w->nseen; i++) if (!memcmp(w->seen[i].id, last, 4)) best = i;
    } else if (w->nseen) {
        if (!w->one) w->one = t;
        if (memcmp(w->seen[0].id, last, 4) && w->seen[0].n < 2 && t < w->one + MLI_OTHER) return 0;
    } else if (for_us < MLI_READ) return 0;
    memcpy(id, w->nseen ? w->seen[best].id : last, 4);
    w->on = 0; w->sure = t;                                 /* (also if it could not be read: tried for MLI_SURE, then asked again) */
    return w->nseen ? 1 : 2;
}
#endif
