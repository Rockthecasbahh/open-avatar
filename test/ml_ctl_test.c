/* Tests the mod's include/ml_ctl.h and ml_link.h on the PC: the VRX's own two commands byte for byte, the command table, the answers, the VTX's
 * recorded messages (files of decoded messages, one a line in hex, may be given as arguments), pairing on the times of the pair1 recording.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>
#include <stdlib.h>
#include "ml_link.h"
#include "ml_ctl.h"
static int bad, good;
#define OK(x) do { if (x) good++; else { bad++; printf("FAILED line %d: %s\n", __LINE__, #x); } } while (0)
static int hex(const char *s, uint8_t *o) { int n = 0; unsigned v; while (sscanf(s, "%2x", &v) == 1) { o[n++] = (uint8_t)v; s += 2; while (*s == ' ') s++; if (!*s || *s == '\n') break; } return n; }
static int n_link, n_status, n_size, n_other; static mlc_report rep; static int sw, sh, sf; static uint32_t sn;
static void on(void *c, const uint8_t *p, int n) { uint8_t g[4], v[4]; (void)c;
    if (mlc_link(p, n, g, v)) n_link++; else if (mlc_status(p, n, &rep)) n_status++; else if (mlc_new_size(p, n, &sw, &sh, &sf, &sn)) n_size++; else n_other++; }
int main(int argc, char **argv) {
    uint8_t w[128], p[64], f[96]; int n, m;
    /* 1. the VRX's two commands as recorded (pair1, 19.3789 and 22.2227 s), and the VTX's answer to the first: its copy */
    static const uint8_t z[2] = { 0, 0 }, s62[2] = { 0x62, 0 };
    n = hex("ff 5a 0f 11 00 79 20 1c ff 5a 00 12 f3 ff 02 00 00 00 5f 00 00 00 00 fa 03", w);
    m = mlc_inner(MLC_CAMERA, 0x12, 0xfff3, z, 2, p); m = mlc_outer(p, m, f); OK(m == n && !memcmp(f, w, n));
    n = hex("ff 5a 0f 11 00 79 20 0d ff 5a 00 04 00 00 02 00 00 00 5f 62 00 62 00 af 02", w);
    m = mlc_inner(MLC_SYSTEM, 4, 0, s62, 2, p); m = mlc_outer(p, m, f); OK(m == n && !memcmp(f, w, n));
    /* 2. pieces put together again are the frame; an exact copy answers it, nothing else does */
    mlc_cmd c; const uint8_t *e;
    OK(mlc_camera(&c, 2, -7, 41) == 0 && c.n == 3);
    uint8_t whole[96]; int at = 0, sent = 0; uint8_t mine[40]; const int mn = mlc_inner(MLC_CAMERA, 2, 41, (const uint8_t[4]){ 0xf9, 0xff, 0xff, 0xff }, 4, mine);
    for (uint32_t k = 5; k < 64; k++) { const int l = mlc_next(&c, k, &e); if (l) { OK((k & 31) % 3 == 0 && k >= 32 && e[0] == (l - 1) << 2 && l <= 11); memcpy(whole + at, e + 1, l - 1); at += l - 1; sent++; } }
    m = mlc_outer(mine, mn, f); OK(sent == 3 && at == m && !memcmp(whole, f, m));
    mine[6] ^= 1; OK(!mlc_answer(&c, mine, mn)); mine[6] ^= 1; OK(mlc_answer(&c, mine, mn) && c.state == MLC_DONE); OK(!mlc_next(&c, 64, &e));
    /* 3. no answer: gives up after its rounds */
    OK(mlc_power(&c, 10) == 0); for (uint32_t k = 0; k < 32 * 13; k++) (void)mlc_next(&c, k, &e); OK(c.state == MLC_NO_ANSWER && c.tries == MLC_TRIES);
    n = hex("20 0d ff 5a 00 04 00 00 02 00 00 00 5f 35 00 35 00", w); OK(mlc_power(&c, 10) == 0); (void)mlc_next(&c, 0, &e); OK(mlc_answer(&c, w, n));
    n = hex("20 0d ff 5a 00 04 00 00 02 00 00 00 5f 61 00 61 00", w); OK(mlc_standby(&c, 1) == 0); (void)mlc_next(&c, 0, &e); OK(mlc_answer(&c, w, n));
    /* 4. values that are not in the menus are refused */
    OK(mlc_camera(&c, 2, 4, 1) < 0 && mlc_camera(&c, 5, 2999, 1) < 0 && mlc_camera(&c, 8, 0, 1) < 0 && mlc_camera(&c, 13, 0, 1) < 0 && mlc_camera(&c, 19, 61, 1) < 0 && mlc_power(&c, 25) < 0 && mlc_power(&c, 30) < 0);
    OK(mlc_size(&c, 1920, 1080, 90, 1) < 0 && mlc_size(&c, 1280, 720, 100, 1) == 0 && mlc_size(&c, 3840, 2160, 60, 1) < 0);
    for (int k = 0; k < 256; k++) if (mlc_camera_ok(k, 0) && (k == 0 || k > 31 || k == 8 || (k > 11 && k < 19))) OK(0);
    /* 5. the element in the beacon: as the VRX's own, byte 2 = 22 + its length; the pairing flag as recorded */
    static const uint8_t own[7] = { 0x80, 6, 2, 0x19, 2, 0x12, 0x34 }, set[3] = { 0xab, 0xbf, 0x41 }, q[2] = { 0xa0, 0x69 }, vtx[4] = { 0x19, 2, 0xab, 0xcd };
    mll_vrx v; uint8_t b[36]; mll_init(&v, own, set, q);
    v.pair = 1; v.n = 25; (void)mll_next(&v, 0x29335b15u, b);
    n = hex("00 00 1f 48 c9 01 02 07 ab bf 41 00 00 02 80 06 02 19 02 12 34 ff ff ff ff 23 15 5b 33 29 00 00 00 00 00 00", w); OK(n == 36 && !memcmp(b, w, 36));
    mll_heard(&v, vtx); v.n = 16; (void)mll_next(&v, 0, b); OK(b[2] == 0x16 && b[3] == 0xc8 && b[4] == 0x81 && !memcmp(b + 21, vtx, 4));
    v.pair = 0; v.since = 200; (void)mlc_camera(&c, 1, 2, 7); v.n = 32; const int l = mlc_next(&c, v.n, &e); v.element = e; v.element_n = l; OK(mll_next(&v, 0, b) == 1 && b[2] == 0x16 + 11 && b[25] == 0x28 && b[26] == 0xff && b[35] == 0x5a && b[4] == 0);
    v.element_n = 0; (void)mll_next(&v, 0, b); OK(b[2] == 0x16 && !b[25]);
    /* 6. the VTX's recorded messages */
    for (int a = 1; a < argc; a++) { FILE *fp = fopen(argv[a], "r"); static char line[40000]; static uint8_t x[16000]; if (!fp) { bad++; continue; }
        while (fgets(line, sizeof line, fp)) { int k1, k2, k3, k4, o; char *s = line;
            if (sscanf(line, "%d %d %d %d %n", &k1, &k2, &k3, &k4, &o) == 4 && k4 == 0) s += o; else continue;
            const int len = hex(s, x), un = len > 8 && x[7] == 0x5a ? (int)(((uint32_t)x[3] << 24 | x[4] << 16 | x[5] << 8 | x[6]) / 32) : 0;
            if (un > 4 && un + 8 <= 288 && un + 8 <= len) mlc_messages(x + 8, un, on, NULL); }
        fclose(fp); }
    printf("recorded messages: link %d, status %d (%.2f V, %.1f C, SNR %.1f dB, standby %d, armed %d, %u/%u kHz), size %d (%dx%d at %d, number %u), others %d\n", n_link, n_status, rep.volt, rep.temp_c, rep.snr_db, rep.standby, rep.armed, rep.down_khz, rep.up_khz, n_size, sw, sh, sf, sn, n_other);
    if (argc > 1) OK(n_link > 10 && n_status > 2 && n_size > 0 && sw == 1280 && sh == 720 && sf == 100 && sn == 1 && rep.volt > 7 && rep.volt < 9 && rep.temp_c > 20 && rep.temp_c < 100);
    /* 7. pairing: the pair1 recording's course (answers naming no goggles, a restart of 2 s, then the link) */
    mlc_pair r; const uint8_t me[4] = { 0x19, 2, 0x12, 0x34 }, none[4] = { 255, 255, 255, 255 }; uint64_t t = 1; mlc_pair_start(&r, me, t);
    for (; t < 1500000; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_A);
    for (; t < 4000000 && r.step <= MLP_B; t += 7163) { mlc_pair_heard(&r, t); if ((t / 7163) % 40 == 0) mlc_pair_id(&r, none, vtx); mlc_pair_tick(&r, t); } OK(r.step == MLP_C && !memcmp(r.id, vtx, 4));
    uint64_t t1 = t + 200000; for (; t < t1; t += 7163) { mlc_pair_heard(&r, t); mlc_pair_tick(&r, t); } OK(r.step == MLP_C);
    t1 = t + 2000000; for (; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_D);
    mlc_pair_heard(&r, t); OK(r.step == MLP_E); t1 = t + 3000000; for (; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_E);
    t1 = t + 4500000; for (; t < t1; t += 7163) { mlc_pair_video(&r, t); mlc_pair_tick(&r, t); } OK(r.step == MLP_E); t1 = t + 1000000; for (; t < t1; t += 7163) { mlc_pair_video(&r, t); mlc_pair_tick(&r, t); } OK(r.step == MLP_PAIRED);
    mlc_pair_start(&r, me, 0); for (t = 0; t < 61000000; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_FAILED);
    /* the time a slot is looked at is a little older than the order it brings: nothing has passed yet (until 0.7.6 every binding failed here) */
    mlc_pair_start(&r, me, 5000040); mlc_pair_tick(&r, 5000000); OK(r.step == MLP_A); mlc_pair_heard(&r, 5100040); mlc_pair_tick(&r, 5100000); OK(r.step == MLP_B);
    for (int i = 0; i < 3; i++) mlc_pair_id(&r, none, vtx); mlc_pair_tick(&r, 6200000); OK(r.step == MLP_C); r.last = 6300040; mlc_pair_tick(&r, 6300000); OK(r.step == MLP_C);
    for (t = 6300040; r.step == MLP_C && t < 20000000; t += 7163) { mlc_pair_heard(&r, t); mlc_pair_tick(&r, t); } OK(r.step == MLP_D && r.stayed && t > 12000000 && t < 12500000);
    /* a VTX that knows us, as live on 2026-12-29: it answers step A naming us; its button is pressed two seconds into step C, it falls silent and answers only step A, naming ffffffff */
    mlc_pair_start(&r, me, 0); t = 2000000; mlc_pair_heard(&r, t); for (int i = 0; i < 4; i++) mlc_pair_id(&r, me, vtx); t += 1100000; mlc_pair_tick(&r, t); OK(r.step == MLP_C && r.known);
    for (t1 = t + 2000000; t < t1; t += 7163) { mlc_pair_heard(&r, t); mlc_pair_tick(&r, t); } OK(r.step == MLP_C); for (t1 = t + 800000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_A && r.again);
    mlc_pair_heard(&r, t); for (int i = 0; i < 4; i++) mlc_pair_id(&r, none, vtx); t += 1100000; mlc_pair_tick(&r, t); OK(r.step == MLP_C && !r.known); for (t1 = t + 800000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_D && !r.stayed);
    for (t1 = t + 24000000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_D);      /* it really starts again: 25 s for it as before */
    /* the same without its button: linked without one. Pressed only then, in step E: from step A again within 8 s, also when a minute has passed */
    mlc_pair_start(&r, me, 0); t = 50000000; mlc_pair_heard(&r, t); for (int i = 0; i < 4; i++) mlc_pair_id(&r, me, vtx); for (t1 = t + 7300000; t < t1; t += 7163) { mlc_pair_heard(&r, t); mlc_pair_tick(&r, t); if (r.step == MLP_D) break; }
    OK(r.step == MLP_D && r.stayed && r.known); mlc_pair_heard(&r, t); OK(r.step == MLP_E); t += 3000000; mlc_pair_lost(&r, t); OK(r.step == MLP_D); for (t1 = t + 8100000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_A && r.again && t > 60000000);
    for (t1 = t + 18000000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_A); for (t1 = t + 3000000; t < t1; t += 7163) mlc_pair_tick(&r, t); OK(r.step == MLP_FAILED);
    /* which VTX answers: its number read before it is named. The first one is stored, the second is plugged in (live: 0 of 920 banks) */
    { mlc_who w = { 0 }; const uint8_t first[4] = { 0x19, 2, 0xab, 0xcd }, second[4] = { 0x19, 2, 0xcd, 0xef }; uint8_t id[4]; uint64_t u = 5000000;
      OK(mlc_who_need(&w, u)); mlc_who_start(&w, u + 40); OK(mlc_who_tick(&w, first, u, id) == 0);                          /* (a time a little older) */
      mlc_who_id(&w, me, none, second); OK(!w.nseen); mlc_who_id(&w, me, first, second); OK(!w.nseen);                       /* in pairing mode, or bound to somebody else: not ours */
      mlc_who_id(&w, me, me, second); OK(mlc_who_tick(&w, first, u + 60000, id) == 0); mlc_who_id(&w, me, me, second); OK(mlc_who_tick(&w, first, u + 90000, id) == 1 && !memcmp(id, second, 4) && !w.on && !w.two);
      OK(!mlc_who_need(&w, u + 9000000) && mlc_who_need(&w, u + 10200000)); mlc_who_sure(&w, u + 60000000); OK(!mlc_who_need(&w, u + 69000000)); OK(!mlc_who_need(&w, u + 59999960));   /* a loss in the air: no question */
      mlc_who_start(&w, u); mlc_who_id(&w, me, me, second); OK(mlc_who_tick(&w, first, u + 100000, id) == 0 && mlc_who_tick(&w, first, u + 490000, id) == 0 && mlc_who_tick(&w, first, u + 500000, id) == 1 && !memcmp(id, second, 4));         /* another one, read once only */
      mlc_who_start(&w, u); mlc_who_id(&w, me, me, first); OK(mlc_who_tick(&w, first, u + 30000, id) == 1 && !memcmp(id, first, 4));         /* the last one: once is enough */
      mlc_who_start(&w, u); OK(mlc_who_tick(&w, first, u + 1400000, id) == 0 && mlc_who_tick(&w, first, u + 1500000, id) == 2 && !memcmp(id, first, 4) && !mlc_who_need(&w, u + 1600000));             /* never: the last one is tried */
      mlc_who_start(&w, u); mlc_who_id(&w, me, me, second); mlc_who_id(&w, me, me, second); mlc_who_id(&w, me, me, first); OK(mlc_who_tick(&w, first, u + 100000, id) == 0 && mlc_who_tick(&w, first, u + 800000, id) == 1 && !memcmp(id, first, 4) && w.two); }
    /* the beacon while binding: byte 9 without its change flags, as the VRX's (pair1: b3), until something is changed (bf) */
    { mll_vrx w; const uint8_t ow[7] = { 0x80, 6, 2, 0x19, 2, 0x12, 0x34 }, se[3] = { 0xab, 0xbf, 0x41 }, qu[2] = { 0, 0 }; uint8_t q[36]; mll_init(&w, ow, se, qu); w.pair = w.plain = 1;
      (void)mll_next(&w, 0x29335b15u, q); OK(q[8] == 0xab && q[9] == 0xb3 && q[10] == 0x41 && (q[4] & 1)); mll_heard(&w, vtx); (void)mll_next(&w, 0, q); OK(q[9] == 0xb3 && q[7] == 7);
      w.pair = 0; for (int i = 0; i < 100; i++) (void)mll_next(&w, 0, q); OK(q[9] == 0xb3 && !(q[4] & 1)); mll_change(&w, 40); (void)mll_next(&w, 0, q); OK(q[9] == 0xbf && w.plain == 0); }
    mlc_pair_start(&r, me, 0); mlc_pair_heard(&r, 10); const uint8_t o2[4] = { 0x19, 2, 1, 2 }, ge[4] = { 0x19, 9, 9, 9 };   /* someone else's pair is left alone; ours in pairing mode wins over one that knows us */
    for (int i = 0; i < 3; i++) { mlc_pair_id(&r, ge, o2); } OK(r.nseen == 0); for (int i = 0; i < 3; i++) { mlc_pair_id(&r, me, o2); mlc_pair_id(&r, none, vtx); } mlc_pair_tick(&r, 1200000); OK(r.step == MLP_C && !memcmp(r.id, vtx, 4));
    printf("%d right, %d wrong\n", good, bad); return bad != 0; }
