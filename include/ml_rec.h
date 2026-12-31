/*
 * ml_rec.h — recording: what each VTX can record, and when the VTX and the goggles are told to start and to stop. Only values and times in here: tested on
 * the PC (test/ml_rec_test.c). The orders themselves are in ml_ctl.h.
 *
 * As on the stock receiver (the user's Walksnail VRX, watched on 2026-12-30): arming starts, disarming stops, a press in between does the other thing, and a VTX
 * in standby does not record.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef ML_REC_H
#define ML_REC_H

#include <stdint.h>
#include "ml_ctl.h"

/* ---- what each VTX records ----
 * From the makers' pages and manuals (docs/recording.md); only the Moonlight is tested. A VTX does not refuse a size it does not have, so only its own are offered.
 * One whose kind is not known gets the two that all have */
enum { MLT_UNKNOWN, MLT_MOONLIGHT, MLT_GT, MLT_KIT, MLT_MINI, MLT_NANO, MLT_COUNT };
#define MLT_BIT(w, f) (1u << mlc_rec_at(w, f))
static inline const char *mlt_name(int type) {
    static const char *const n[MLT_COUNT] = { "Not known", "Moonlight", "GT, GT2", "Kit V2, Pro", "Mini 1S", "Nano V3" };
    return n[type >= 0 && type < MLT_COUNT ? type : 0];
}
/* may it record at entry `at` of mlc_rec[] while its camera runs at `fps` (60 or 100, 0 not known)? The limits are the Moonlight manual's: 2.7K and 4K only
 * at 60, 100 pictures only at 100 */
static inline int mlt_records(int type, int at, int fps) {
    if (at < 0 || at >= MLC_RECS) return 0;
    const int h = mlc_rec[at].h, f = mlc_rec[at].fps;
    if ((f == 100 && fps == 60) || (h > 1080 && fps == 100)) return 0;
    switch (type) {
    case MLT_MOONLIGHT: return !(h == 720 && f == 100);
    case MLT_GT: return h <= 1080 && !(h == 720 && f == 100);
    case MLT_MINI: return h == 720 || (h == 1080 && f == 60);
    case MLT_NANO: return h == 1080 && f == 60;
    default: return f == 60 && h <= 1080;
    }
}

/* ---- when ---- */
enum { MLV_BOTH, MLV_VTX, MLV_GOGGLES };                          /* what records: the setting "REC Device" */
enum { MLV_START = 1, MLV_STOP = 2 };                             /* to be sent to the VTX now */
enum { MLV_SAY_NOTHING, MLV_SAY_NO_VTX, MLV_SAY_STANDBY, MLV_SAY_NO_CARD, MLV_SAY_NO_ANSWER, MLV_SAY_NOT_STARTED, MLV_SAY_STOPPED, MLV_SAY_GOGGLES, MLV_SAY_GOG_NONE, MLV_SAY_GOG_PC };
enum { MLV_WAITS, MLV_ANSWERED, MLV_FAILED };
#define MLV_TRIES     4
#define MLV_AGAIN   500           /* ms until an order that was not answered is sent again */
#define MLV_ODD    7000           /* the VTX says something else for so long: its board tells its state on a change and every 5 s */
#define MLV_CARD   1500
#define MLV_GOG    6000           /* the goggles' recorder has that long to start */

typedef struct {
    int     armed;                /* as last told, -1 not told yet */
    int     vtx, gog;             /* are to record */
    int64_t vtx_at, gog_at;       /* since when they are, or are not */
    int     due, out, sent;       /* the VTX is to be told; an order is out; which one it was */
    int     tries, again; int64_t next;
    int     seen;                 /* the VTX has said that it records */
    int     told;                 /* it has answered a start and no stop since: then it is told to stop, whatever it says of itself */
    int64_t odd;                  /* since when it says something else than it is to do, 0: it does not */
    int     say;                  /* something for the pilot (MLV_SAY_*): the caller shows it and sets it back */
} mlv_state;
typedef struct {
    int link, tel, armed, standby;
    int rec;                      /* what the VTX says (mlc_card()): 0 idle, 1 records, 2 no card, -1 not known */
    int gog;                      /* the goggles' recorder runs: 0, 1, -1 not known */
    int nocard;                   /* the goggles' card: 0 it is there, 1 there is none, 2 the PC has it (while the USB cable is in, DJI's software hands it over) */
    int device, takeoff;          /* the settings */
    int press;                    /* the record button, or Record in the menu */
    int answer;                   /* MLV_*, to the order that is out */
    int busy;                     /* another order is under way */
} mlv_now;

static inline void mlv_init(mlv_state *s) { *s = (mlv_state){ .armed = -1 }; }
static inline int  mlv_on(const mlv_state *s) { return s->vtx || s->gog; }
static inline void mlv_vtx(mlv_state *s, int on, int rec, int64_t t) {
    if (on ? s->vtx && s->seen : !s->vtx && rec != 1 && !s->told) return;     /* it does already */
    if (on != s->vtx) s->vtx_at = t;
    s->vtx = on; s->due = 1; s->tries = s->again = 0; s->next = t; s->seen = 0; s->odd = 0;
}
static inline void mlv_gog(mlv_state *s, int on, int64_t t) { if (s->gog != on) { s->gog = on; s->gog_at = t; } }
static inline void mlv_gog_start(mlv_state *s, const mlv_now *n, int64_t t) {
    if (n->nocard) s->say = n->nocard == 2 ? MLV_SAY_GOG_PC : MLV_SAY_GOG_NONE; else mlv_gog(s, 1, t);
}

/* Once every look, ten times a second or so. What is to be sent to the VTX now; the goggles' recorder follows s->gog */
static inline int mlv_look(mlv_state *s, const mlv_now *n, int64_t t) {
    const int v = n->device != MLV_GOGGLES, g = n->device != MLV_VTX;
    int act = 0;
    if (n->tel && n->armed != s->armed) {
        const int was = s->armed;
        s->armed = n->armed;
        if (n->takeoff && n->armed) { if (v) mlv_vtx(s, 1, n->rec, t); if (g) mlv_gog_start(s, n, t); }
        else if (n->takeoff && was == 1) { mlv_vtx(s, 0, n->rec, t); mlv_gog(s, 0, t); }
    }
    if (n->press) {
        if (mlv_on(s) || n->rec == 1) { mlv_vtx(s, 0, n->rec, t); mlv_gog(s, 0, t); }
        else {
            if (g) mlv_gog_start(s, n, t);
            if (v && !n->link) s->say = MLV_SAY_NO_VTX;
            else if (v && n->tel && n->standby && !n->armed) s->say = MLV_SAY_STANDBY;
            else if (v) mlv_vtx(s, 1, n->rec, t);
        }
    }
    /* the order: one at a time, the newest wish counts, again if it is not answered; while the link is away it waits */
    if (s->out && n->answer != MLV_WAITS) {
        s->out = 0;
        if (n->answer == MLV_ANSWERED) { s->told = s->sent; s->due = s->sent != s->vtx; s->tries = 0; }
        else if (++s->tries < MLV_TRIES) s->next = t + MLV_AGAIN;
        else { s->due = 0; s->say = MLV_SAY_NO_ANSWER; if (s->sent && s->vtx) { s->vtx = 0; s->vtx_at = t; } }
    }
    if (s->due && !s->out && !n->busy && n->link && t >= s->next) { act = s->vtx ? MLV_START : MLV_STOP; s->sent = s->vtx; s->out = 1; }
    /* what the VTX says against what it is to do */
    if (n->rec < 0 || s->due || s->out || s->vtx == (n->rec == 1)) { s->odd = 0; if (s->vtx && n->rec == 1) s->seen = 1; }
    else if (!s->odd) s->odd = t ? t : 1;
    else if (s->vtx && n->rec == 2 && t - s->odd > MLV_CARD) { s->vtx = 0; s->vtx_at = t; s->odd = 0; s->say = MLV_SAY_NO_CARD; }
    else if (t - s->odd > MLV_ODD) {
        s->odd = 0;
        if (!s->vtx) { s->vtx = s->seen = 1; s->vtx_at = t; }                                        /* it records: from before we came, or it was not to be stopped */
        else if (s->seen) { s->vtx = 0; s->vtx_at = t; s->say = MLV_SAY_STOPPED; }                   /* a full card, heat, its battery changed */
        else if (s->again < 2) { s->again++; s->due = 1; s->next = t; }
        else { s->vtx = 0; s->vtx_at = t; s->say = MLV_SAY_NOT_STARTED; }
    }
    if (n->gog >= 0 && n->gog != s->gog && t - s->gog_at > MLV_GOG) { if (s->gog) s->say = MLV_SAY_GOGGLES; s->gog = n->gog; s->gog_at = t; }
    return act;
}
#endif
