/* ml_rec_test.c — recording: which VTX has which size, when it starts and stops (include/ml_rec.h), and the orders against the ones a Walksnail VRX sent.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <string.h>
#include "ml_rec.h"
static int good, bad;
#define OK(x) do { if (x) good++; else { bad++; printf("wrong, line %d: %s\n", __LINE__, #x); } } while (0)

/* a VTX and goggles as they behave: the VTX does what it is told after `slow` ms, says so after another second; its card may be missing, its answers lost */
static struct { mlv_state s; mlv_now n; int64_t t; int slow, card, deaf, rec, want, said, out; int64_t out_at, want_at, said_at, gog_at; int starts, stops, says[10]; } W;
static void world(int device, int card) { memset(&W, 0, sizeof W); mlv_init(&W.s); W.t = 1000; W.card = card; W.slow = 100;
    W.n = (mlv_now){ .link = 1, .tel = 1, .rec = card ? 0 : 2, .device = device, .takeoff = 1, .standby = 1 }; }
static void go(int ms) {
    for (const int64_t e = W.t + ms; W.t < e; W.t += 100) {
        W.n.answer = MLV_WAITS;
        if (W.out && W.t - W.out_at >= (W.deaf ? 1200 : W.slow)) { W.n.answer = W.deaf ? MLV_FAILED : MLV_ANSWERED; if (!W.deaf && W.card) W.rec = W.out == MLV_START; W.out = 0; W.said_at = W.t + 1000; }
        if (W.t >= W.said_at) W.n.rec = W.card ? W.rec : 2;
        if (W.n.gog != W.s.gog && W.t - W.gog_at > 1500) W.n.gog = W.s.gog;
        if (W.n.gog == W.s.gog) W.gog_at = W.t;
        const int a = mlv_look(&W.s, &W.n, W.t);
        W.n.press = 0;
        if (a) { OK(!W.out); W.out = a; W.out_at = W.t; if (a == MLV_START) W.starts++; else W.stops++; }
        if (W.s.say) { W.says[W.s.say]++; W.s.say = 0; }
    }
}
static void press(void) { W.n.press = 1; go(3000); }
static void arm(int on) { W.n.armed = on; W.n.standby = !on; go(3000); }
static int silent(void) { for (int i = 0; i < 10; i++) if (W.says[i]) return 0; return 1; }
static int is(int vtx, int gog) { return W.s.vtx == vtx && W.s.gog == gog && W.rec == (vtx && W.card) && W.n.gog == gog; }

int main(void) {
    /* the orders. Payloads as heard: 20 1c ff 5a 00 COMMAND, number, length, 0 0, two sums, the data */
    mlc_cmd c;
    static const struct { int h, f; uint8_t d[6]; } heard[] = { { 2160, 30, { 1, 0x00, 0x0f, 0x70, 0x08, 0x1e } }, { 2160, 60, { 1, 0x00, 0x0f, 0x70, 0x08, 0x3c } }, { 1520, 60, { 1, 0x90, 0x0a, 0xf0, 0x05, 0x3c } },
        { 1520, 30, { 1, 0x90, 0x0a, 0xf0, 0x05, 0x1e } }, { 1080, 60, { 1, 0x80, 0x07, 0x38, 0x04, 0x3c } }, { 720, 60, { 1, 0x00, 0x05, 0xd0, 0x02, 0x3c } } };
    for (int i = 0; i < 6; i++) { OK(mlc_rec_size(&c, heard[i].h, heard[i].f, 9) == 0 && c.rec && c.want[0] == 0x20 && c.want[1] == 0x1c && c.want[5] == 8 && c.want_n == 21 && !memcmp(c.want + 15, heard[i].d, 6)); }
    OK(mlc_rec_size(&c, 1080, 100, 1) == 0 && mlc_rec_size(&c, 2160, 100, 1) < 0 && mlc_rec_size(&c, 1520, 100, 1) < 0 && mlc_rec_size(&c, 1440, 60, 1) < 0 && mlc_rec_size(&c, 0, 0, 1) < 0);
    OK(mlc_camera(&c, 9, 0, 3) == 0 && c.want[5] == 9 && c.want[8] == 0 && !c.rec); OK(mlc_camera(&c, 10, 0, 3) == 0 && c.want[5] == 10 && c.want[8] == 0); OK(mlc_camera(&c, 9, 1, 3) < 0 && mlc_camera(&c, 12, 0, 3) < 0 && mlc_camera(&c, 30, 0, 3) < 0);
    /* whole, as recorded from the VRX: start, stop, 4K at 60, the stabilization */
    { static const uint8_t start[] = { 0x20, 0x1c, 0xff, 0x5a, 0, 9, 8, 0, 0, 0, 0, 0, 0x6a, 0, 0 }, stop[] = { 0x20, 0x1c, 0xff, 0x5a, 0, 10, 9, 0, 0, 0, 0, 0, 0x6c, 0, 0 },
          k60[] = { 0x20, 0x1c, 0xff, 0x5a, 0, 8, 0xfd, 0xff, 6, 0, 0, 0, 0x63, 0xc4, 0, 1, 0, 0x0f, 0x70, 8, 0x3c }, eis[] = { 0x20, 0x1c, 0xff, 0x5a, 0, 0x15, 0x1a, 0, 4, 0, 0, 0, 0x8c, 1, 0, 1, 0, 0, 0 };
      OK(mlc_camera(&c, 9, 0, 8) == 0 && c.want_n == 15 && !memcmp(c.want, start, 15)); OK(mlc_camera(&c, 10, 0, 9) == 0 && c.want_n == 15 && !memcmp(c.want, stop, 15));
      OK(mlc_rec_size(&c, 2160, 60, 0xfffd) == 0 && c.want_n == 21 && !memcmp(c.want, k60, 21)); OK(mlc_camera(&c, 21, 1, 0x1a) == 0 && c.want_n == 19 && !memcmp(c.want, eis, 19)); }
    /* the VTX's recorder and card, as it said it: without a card (recorded 2026-12-25), with one, recording, five seconds on; its other word with the same number is not this */
    { static const uint8_t none[] = { 0x20, 0x2f, 0xff, 0x5a, 0, 0, 0, 0, 6, 0, 0, 0, 0x5f, 1, 0, 1, 0, 0, 0, 0, 0 }, idle[] = { 0x20, 0x2f, 0xff, 0x5a, 0, 0, 0, 0, 6, 0, 0, 0, 0x5f, 0x4d, 0, 1, 0, 0x4a, 2, 0, 0 },
          runs[] = { 0x20, 0x2f, 0xff, 0x5a, 0, 0, 0, 0, 6, 0, 0, 0, 0x5f, 0x4e, 0, 1, 1, 0x4a, 2, 0, 0 }, later[] = { 0x20, 0x2f, 0xff, 0x5a, 0, 0, 0, 0, 6, 0, 0, 0, 0x5f, 0x4d, 0, 1, 1, 0x49, 2, 0, 0 },
          other[] = { 0x20, 0x2f, 0xff, 0x5a, 0, 0, 0, 0, 3, 0, 0, 0, 0x5c, 3, 0, 3, 0, 0 };
      mlc_report r = { 0 }; OK(!mlc_card(other, sizeof other, &r) && !r.rec_have); OK(mlc_card(none, sizeof none, &r) && r.rec_have && r.rec == 2 && r.room == 0); OK(mlc_card(idle, sizeof idle, &r) && r.rec == 0 && r.room == 586);
      OK(mlc_card(runs, sizeof runs, &r) && r.rec == 1 && r.room == 586); OK(mlc_card(later, sizeof later, &r) && r.rec == 1 && r.room == 585); OK(!mlc_card(idle, 20, &r));
      uint8_t st[15 + 109] = { 0x20, 0x0e }; st[15 + 18] = 2; OK(mlc_status(st, sizeof st, &r) && r.rec == 1 && r.room == 585); }     /* the report leaves it as it was (its byte 18 is not it, as was thought) */
    /* which VTX has what */
    int n60 = 0, n100 = 0, un = 0, nano = 0, gt = 0;
    for (int i = 0; i < MLC_RECS; i++) { n60 += mlt_records(MLT_MOONLIGHT, i, 60); n100 += mlt_records(MLT_MOONLIGHT, i, 100); un += mlt_records(MLT_UNKNOWN, i, 60); nano += mlt_records(MLT_NANO, i, 60); gt += mlt_records(MLT_GT, i, 60); }
    OK(n60 == 6 && n100 == 3 && un == 2 && nano == 1 && gt == 2);
    OK(mlt_records(MLT_MOONLIGHT, mlc_rec_at(2160, 60), 60) && !mlt_records(MLT_MOONLIGHT, mlc_rec_at(2160, 60), 100) && mlt_records(MLT_MOONLIGHT, mlc_rec_at(1080, 100), 100) && !mlt_records(MLT_MOONLIGHT, mlc_rec_at(1080, 100), 60));
    for (int t = -1; t <= MLT_COUNT; t++) { OK(!mlt_records(t, -1, 60) && !mlt_records(t, MLC_RECS, 60)); if (t != MLT_MOONLIGHT) for (int i = 0; i < 4; i++) OK(!mlt_records(t, i, 60)); int any = 0; for (int i = 0; i < MLC_RECS; i++) any += mlt_records(t, i, 100); OK(any > 0); }

    /* as the user did it on the stock VRX: armed, stopped by hand, started by hand, stopped by hand, started, disarmed */
    for (int dev = 0; dev < 3; dev++) {
        const int v = dev != MLV_GOGGLES, g = dev != MLV_VTX;
        world(dev, 1); go(2000); OK(is(0, 0) && !W.starts && !W.stops);
        arm(1); OK(is(v, g) && W.starts == v); go(60000); OK(is(v, g) && W.starts == v);
        press(); OK(is(0, 0) && W.stops == v); press(); OK(is(v, g)); press(); OK(is(0, 0)); go(20000); OK(is(0, 0)); press(); OK(is(v, g));
        arm(0); OK(is(0, 0) && W.starts == 3 * v && W.stops == 3 * v); go(60000); OK(is(0, 0) && silent());
        arm(1); OK(is(v, g)); press(); OK(is(0, 0)); arm(0); OK(is(0, 0) && silent());                   /* stopped by hand before: disarming does nothing */
    }
    world(MLV_BOTH, 1); W.n.takeoff = 0; go(1000); arm(1); OK(is(0, 0)); press(); OK(is(1, 1)); arm(0); OK(is(1, 1)); press(); OK(is(0, 0) && silent());      /* without Takeoff REC only the button counts */
    world(MLV_VTX, 1); W.n.armed = 1; W.n.standby = 0; go(3000); OK(is(1, 0));                            /* armed already when we come */
    /* standby: nothing to record, and said so; the goggles record all the same */
    world(MLV_BOTH, 1); go(1000); press(); OK(is(0, 1) && W.says[MLV_SAY_STANDBY] == 1); press(); OK(is(0, 0)); world(MLV_VTX, 1); W.n.standby = 0; go(500); press(); OK(is(1, 0) && silent());
    /* no card: said once for each try; and still told to stop at the end, since it had answered */
    world(MLV_VTX, 0); go(1000); arm(1); go(5000); OK(!W.s.vtx && W.says[MLV_SAY_NO_CARD] == 1 && W.starts == 1); arm(0); OK(W.stops == 1); go(20000); OK(W.stops == 1 && W.says[MLV_SAY_NO_CARD] == 1);
    world(MLV_BOTH, 0); go(1000); arm(1); go(5000); OK(!W.s.vtx && W.s.gog); press(); OK(!W.s.gog && !W.s.vtx);
    /* the link is away when it is armed and disarmed: told when it is back */
    world(MLV_VTX, 1); go(1000); arm(1); OK(is(1, 0)); W.n.link = W.n.tel = 0; go(30000); OK(is(1, 0) && W.stops == 0); W.n.link = W.n.tel = 1; W.n.armed = 0; go(3000); OK(is(0, 0) && W.stops == 1);
    world(MLV_VTX, 1); W.n.link = W.n.tel = 0; go(5000); press(); OK(is(0, 0) && W.says[MLV_SAY_NO_VTX] == 1);
    world(MLV_VTX, 1); go(1000); W.n.link = 0; arm(1); OK(W.starts == 0 && W.s.vtx); W.n.link = 1; go(3000); OK(is(1, 0));
    /* no answers: four tries, then said; a stop likewise, and the VTX's own word is taken again later */
    world(MLV_VTX, 1); go(1000); W.deaf = 1; arm(1); go(20000); OK(W.starts == MLV_TRIES && W.says[MLV_SAY_NO_ANSWER] == 1 && !W.s.vtx);
    world(MLV_VTX, 1); go(1000); arm(1); W.deaf = 1; arm(0); go(8000); OK(W.stops == MLV_TRIES && W.says[MLV_SAY_NO_ANSWER] == 1); go(10000); OK(W.s.vtx); W.deaf = 0; press(); OK(is(0, 0));
    /* pressed again before the answer is there: the last wish counts */
    world(MLV_VTX, 1); W.slow = 800; W.n.standby = 0; go(1000); W.n.press = 1; go(200); W.n.press = 1; go(6000); OK(is(0, 0) && W.starts == 1 && W.stops == 1);
    /* another order is under way: ours waits */
    world(MLV_VTX, 1); go(1000); W.n.busy = 1; arm(1); OK(W.starts == 0); W.n.busy = 0; go(2000); OK(is(1, 0));
    /* it stops by itself (a full card, heat): said, and not started again by itself; the next press starts */
    world(MLV_VTX, 1); go(1000); arm(1); go(5000); W.rec = 0; go(12000); OK(!W.s.vtx && W.says[MLV_SAY_STOPPED] == 1 && W.starts == 1); press(); OK(is(1, 0));
    /* it answers and does not record: told twice more, then said */
    world(MLV_VTX, 1); go(1000); W.n.armed = 1; for (int i = 0; i < 400; i++) { W.rec = 0; go(100); } OK(W.starts == 3 && W.says[MLV_SAY_NOT_STARTED] == 1 && !W.s.vtx);
    /* it records when we come: shown, and a press stops it */
    world(MLV_VTX, 1); W.rec = 1; W.n.rec = 1; go(10000); OK(W.s.vtx && silent()); press(); OK(is(0, 0) && W.stops == 1);
    /* a VTX whose report is not understood: its answers alone count */
    world(MLV_VTX, 1); W.said_at = INT64_MAX / 2; W.n.rec = -1; go(1000); W.n.armed = 1; for (int i = 0; i < 50; i++) { W.n.rec = -1; W.said_at = INT64_MAX / 2; go(100); } OK(W.s.vtx && W.starts == 1);
    W.n.armed = 0; for (int i = 0; i < 300; i++) { W.said_at = INT64_MAX / 2; go(100); } OK(!W.s.vtx && W.stops == 1 && silent());
    /* the goggles' recorder does not start, or ends by itself */
    world(MLV_GOGGLES, 1); go(1000); W.gog_at = INT64_MAX / 2; W.n.press = 1; for (int i = 0; i < 100; i++) { W.gog_at = INT64_MAX / 2; W.n.gog = 0; go(100); } OK(!W.s.gog && W.says[MLV_SAY_GOGGLES] == 1);
    /* the goggles have no card, or the PC has it: said at every try, their recorder is left alone, the VTX records all the same */
    for (int no = 1; no <= 2; no++) { const int w = no == 2 ? MLV_SAY_GOG_PC : MLV_SAY_GOG_NONE; world(MLV_BOTH, 1); W.n.nocard = no; go(1000); arm(1); OK(is(1, 0) && W.says[w] == 1); press(); OK(is(0, 0) && W.says[w] == 1); press(); OK(is(1, 0) && W.says[w] == 2);
        W.n.nocard = 0; go(3000); OK(is(1, 0)); arm(0); OK(is(0, 0)); arm(1); OK(is(1, 1) && W.says[w] == 2); }      /* the cable is out: with the next start */
    printf("%d right, %d wrong\n", good, bad);
    return bad != 0;
}
