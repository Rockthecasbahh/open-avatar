/* The Avatar session's screens on the PC: each scene as raw BGRA into the folder given, and the keys' course checked with a pretended receiver.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "avatar_menu.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
static char did[400]; static int ids;
static int order(const char *t) { snprintf(did, sizeof did, "order %s", t); return ++ids; }
static void config(const char *k, const char *v, int r) { snprintf(did + strlen(did), sizeof did - strlen(did), "config %s=%s%s;", k, v, r ? " restart" : ""); }
static void channel(int i) { snprintf(did, sizeof did, "channel %d", i); }
static void scan(int find) { snprintf(did, sizeof did, find ? "scan find" : "scan"); }
static void bind_(void) { snprintf(did, sizeof did, "bind"); }
static void bind_stop(void) { snprintf(did, sizeof did, "bind stop"); }
static int log_tail(char *o, size_t n) { FILE *f = fopen(getenv("AV_LOG"), "r"); if (!f) return 0; fseek(f, -(long)n + 1, SEEK_END); size_t r = fread(o, 1, n - 1, f); fclose(f); o[r] = 0; return (int)r; }
static void record_(void) { snprintf(did, sizeof did, "record"); }
static av_host H = { order, config, channel, scan, record_, bind_, bind_stop, log_tail, ".", "0.5.4" };
static av_menu M; static av_live L; static av_config C = { .feed = 1, .ranging = 1, .weak = 1, .lowbat = 350 };
static tg_ui *ui; static const char *dir; static int64_t now = 1000; static int bad, good, slow_us;
static void shot(const char *name, int menu) {
    char p[300]; struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4);
    if (menu) av_draw(&M, ui, &L, &C, &H, now); else av_feed(ui, &L, &C);
    clock_gettime(CLOCK_MONOTONIC, &b); const int us = (int)((b.tv_sec - a.tv_sec) * 1000000 + (b.tv_nsec - a.tv_nsec) / 1000); if (us > slow_us) slow_us = us;
    if (!strcmp(dir, "-")) { printf("%-20s %6.1f ms\n", name, us / 1e3); return; }
    snprintf(p, sizeof p, "%s/%s.bgra", dir, name); FILE *f = fopen(p, "wb"); if (!f) { bad++; return; } fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f);
}
static int fps_cell(void) { return av_cell_is(&M, AVS_FPS); }
static int key(int k) { did[0] = 0; now += 200; return av_key(&M, &H, &L, &C, k, now); }
static int keys(const char *s) { int r = 0; for (; *s; s++) r = key(*s == 'u' ? TG_UI_UP : *s == 'd' ? TG_UI_DOWN : *s == 'l' ? TG_UI_LEFT : *s == 'r' ? TG_UI_RIGHT : *s == 'o' ? TG_UI_OK : TG_UI_BACK); return r; }
#define OK(x) do { if (x) good++; else { bad++; printf("FAILED line %d: %s (did \"%s\", note \"%s\")\n", __LINE__, #x, did, M.note); } } while (0)
int main(int argc, char **argv) {
    dir = argc > 1 ? argv[1] : "."; if (getenv("AV_ASSETS")) av_brand_load(getenv("AV_ASSETS")); ui = tg_ui_open_canvas("menu_render"); if (!ui) { printf("no fonts\n"); return 1; }
    remove("./vtx-1902abcd.conf");
    memset(&L, 0, sizeof L); L.channel = 5; L.battery = 87; L.ms = L.dist = -1; strcpy(L.link, "wait"); av_init(&M);
    shot("feed_searching", 0);
    { char p[300]; L.lost = 13; memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); av_feed(ui, &L, &C); av_warning(ui, 460, 410, 1000, 190, "SIGNAL LOST", "No picture from the VTX for 12 s  -  calling it on CHP", 1); L.lost = 0;
      if (strcmp(dir, "-")) { snprintf(p, sizeof p, "%s/lost.bgra", dir); FILE *f = fopen(p, "wb"); if (f) { fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f); } } }
    av_parse(&L, "ml-status link=video ok=100 kbps=5210 fps=59 ms=31 dist=42 bars=4 level=52 mv=8590 temp=48 snr=21 standby=1 armed=0 vtx=1902abcd size=1080 cam=100");
    OK(L.tel && L.mv == 8590 && L.kbps == 5210 && !strcmp(L.vtx, "1902abcd") && L.cam == 100 && L.dist == 42);
    OK(av_track(&M, &H, &L, now)); M.low = 2; /* (the 25 mW without FCC mode: tested further down) */ shot("feed_video", 0); C.debug = 1; L.temp = 93; L.bars = 1; L.ok = 61; shot("feed_hot_debug", 0); C.debug = 0; L.temp = 48; L.bars = 4; L.ok = 100;
    /* the battery: a 5 V supply is no empty battery (live 2026-12-29: 5.7 V); one that was full and falls so far is; another VTX counts anew */
    { av_live b; char t[64]; uint32_t c; memset(&b, 0, sizeof b); b.ms = b.dist = -1;
#define LOWB(mv, id) (av_parse(&b, "ml-status link=video ok=100 kbps=5210 fps=59 mv=" #mv " vtx=" id), !strncmp(av_status(&b, &C, &c, t, sizeof t), "VTX Low", 7))
      OK(!LOWB(5700, "19021234")); OK(!LOWB(5200, "19021234")); OK(!LOWB(8300, "19021234")); OK(LOWB(6700, "19021234")); OK(LOWB(5700, "19021234")); OK(!LOWB(5700, "1902abcd")); OK(LOWB(6300, "1902abcd")); OK(LOWB(3300, "19021234")); OK(!LOWB(4100, "19021234")); }
    /* the goggles' own radio: nothing said while it is well, "hot" in the row, "land now" before all else; without its values the last word stands (the session forgets it) */
    { av_live b; char t[96]; uint32_t c; memset(&b, 0, sizeof b); b.ms = b.dist = -1; b.battery = 87; b.channel = 5;
#define RADIO(more) (av_parse(&b, "ml-status link=video ok=100 kbps=47210 fps=60 ms=31 dist=42 bars=4 level=52 mv=8590 temp=48 snr=21 vtx=1902abcd size=1080 cam=60 mod=6 wide=1" more), av_status(&b, &C, &c, t, sizeof t))
      OK(!strcmp(RADIO(" amp=55 chip=61"), "Connected") && b.rad && b.amp == 55 && b.chip == 61 && b.hot == 55); OK(!strcmp(RADIO(" amp=76 chip=61"), "Radio hot 76\xc2\xb0""C")); av_live was = L; L = b; C.debug = 1; shot("feed_radio_hot", 0); C.debug = 0;
      OK(!strcmp(RADIO(" amp=83 chip=61"), "Radio 83\xc2\xb0""C: land now")); OK(!strcmp(RADIO(""), "Radio 83\xc2\xb0""C: land now") && !b.rad); L = b; memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); av_feed(ui, &L, &C);
      av_warning(ui, 460, 780, 1000, 190, "RADIO OVERHEATING", "Radio at 83 \xc2\xb0""C: land now, then let it cool", 0);
      if (strcmp(dir, "-")) { char p[300]; snprintf(p, sizeof p, "%s/radio_land.bgra", dir); FILE *f = fopen(p, "wb"); if (f) { fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f); } }
      OK(!strcmp(RADIO(" amp=60 chip=91"), "Radio 91\xc2\xb0""C: land now")); OK(!strcmp(RADIO(" amp=-128 chip=70"), "Connected") && b.hot == 70); L = b; M.page = 7; av_open(&M, 0); M.page = 7; shot("menu_info_radio", 1); M.page = 0; L = was; }
    /* the quick bar: ISO to 400, answered, kept */
    av_open(&M, 1); keys("rrr"); OK(M.tile == 3); shot("quick_iso", 1); keys("u"); shot("quick_iso_edit", 1); keys("uuu"); keys("o"); OK(!strcmp(did, "order cam 20 400"));
    L.cmd_id = ids; L.cmd_state = AV_SENDING; av_track(&M, &H, &L, now); OK(M.sent_id == ids && !M.known[AVS_ISO]); L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(!M.sent_id && M.known[AVS_ISO] && M.value[AVS_ISO] == 400); shot("quick_done", 1);
    /* the modes. The VTX is at 1080p, 100: no mode's. Standard: the size at once, the bitrate only when the picture has it */
    keys("l"); OK(M.tile == 2); shot("quick_mode_other", 1); keys("u"); shot("quick_mode_edit", 1); keys("o"); OK(!strcmp(did, "order size 1920 1080 60") && M.mode_q == 4); L.cmd_id = ids; L.cmd_state = AV_NO_ANSWER; did[0] = 0; av_track(&M, &H, &L, now); OK(M.big_id && !strcmp(M.note, "Waiting for the picture"));
    now += 9000; av_track(&M, &H, &L, now); OK(!strcmp(M.note, "No answer from the VTX") && !M.big_id && !M.mode_q && !did[0]);
    /* told while the VTX is still busy with the last change: said how long, done once the picture shows it, although "no answer" was said */
    L.hold = 13; keys("u"); keys("o"); OK(M.big_id == ids && M.big_fps == 60 && !M.sent_id); av_track(&M, &H, &L, now); OK(!strcmp(M.note, "Standard in 13 s: the VTX needs a pause")); L.to_size = M.big_size; L.to_fps = M.big_fps; shot("quick_mode_wait", 1);
    /* the same pressed again, here and in the menu: it stays chosen (0.5.3 went back to High) */
    { const int big = M.big_id; L.cam = 100; keys("u"); OK(M.edit && M.pick == 1); keys("do"); OK(!did[0] && M.big_id == big && M.big_fps == 60 && !strcmp(M.note, "Standard in 13 s: the VTX needs a pause"));
      av_open(&M, 0); M.page = 1; M.row = 0; M.col = 0; for (int i = 0; i < 16; i++) { M.row = 1 + i / 4 % 4; M.col = i % 4; if (fps_cell()) break; }
      if (fps_cell()) { shot("menu_mode_wait", 1); keys("o"); OK(M.edit && M.pick == 0); keys("o"); OK(!did[0] && M.big_id == big && M.big_fps == 60); } else OK(!"the frame rate is in the settings");
      M.edit = 0; M.page = 0; M.row = M.col = 0; av_open(&M, 1); M.tile = 2; }
    keys("r"); keys("uo"); OK(M.sent_id == ids && M.big_id); L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(!M.sent_id && M.big_id); keys("do"); OK(!strcmp(did, "order cam 20 400")); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(!M.sent_id && M.value[AVS_ISO] == 400); keys("l"); L.hold = 0; L.cmd_id = M.big_id; L.cmd_state = AV_NO_ANSWER; av_track(&M, &H, &L, now); OK(M.big_id); L.cam = 60; did[0] = 0; av_track(&M, &H, &L, now); L.to_size = 0;
    OK(!M.big_id && !strcmp(did, "config quality=40 MHz;") && !strcmp(M.note, "Done")); C.quality = 3; now += 9000; av_track(&M, &H, &L, now); shot("quick_mode_standard", 1); OK(M.known[AVS_FPS] && M.value[AVS_FPS] == 60 && M.value[AVS_SIZE] == 1080);
    did[0] = 0; keys("uuuo"); OK(!did[0] && !strcmp(M.note, "The camera is set to this")); keys("uuo"); OK(!did[0] && !strcmp(M.note, "This VTX has no race mode")); keys("uu"); shot("quick_mode_race", 1); keys("b");
    /* Standard once more: only after 40 MHz did not hold is it asked for again; on another channel it is said that 50 needs CH2; and what the line says about it */
    { const int ch = L.channel; av_live was = L; did[0] = 0; L.channel = 3; keys("uuuo"); OK(!did[0]); L.wide = 2; keys("uuuo"); OK(!strcmp(did, "config quality=40 MHz;") && !strcmp(M.note, "Done")); did[0] = 0;
      L.channel = 2; keys("uuuo"); OK(!strcmp(did, "config quality=40 MHz;") && !strcmp(M.note, "This channel has 24 Mbps: 50 on others")); shot("quick_mode_24_here", 1); did[0] = 0; now += 9000; av_track(&M, &H, &L, now);
      L.channel = 3; av_parse(&L, "ml-status link=video mod=6 wide=1 size=1080 cam=60"); OK(L.wide == 1); shot("quick_mode_50", 1); L.mod = 4; shot("quick_mode_33", 1); { char b[96]; uint32_t t; L.wide = 3; L.lost = 0; OK(!strcmp(av_status(&L, &C, &t, b, sizeof b), "Changing to 50 Mbps")); C.quality = 2; OK(!strcmp(av_status(&L, &C, &t, b, sizeof b), "Changing to 24 Mbps")); C.quality = 3; }
      L = was; L.channel = ch; L.wide = 0; }
    keys("uo"); OK(!strcmp(did, "order size 1280 720 100") && M.mode_q == 3); L.cmd_id = ids; L.cmd_state = AV_DONE; did[0] = 0; av_track(&M, &H, &L, now); OK(!did[0] && !M.big_id); L.size = 720; L.cam = 100; av_track(&M, &H, &L, now); OK(!strcmp(did, "config quality=64-QAM;") && !M.big_id && M.value[AVS_FPS] == 100); C.quality = 2; now += 9000; av_track(&M, &H, &L, now); shot("quick_mode_high", 1);
    C.quality = 1; did[0] = 0; keys("uuuo"); OK(!strcmp(did, "config quality=64-QAM;") && !strcmp(M.note, "Done")); C.quality = 2; now += 9000; av_track(&M, &H, &L, now);
    /* the signal carries only 16 Mbps for now: said so; the two last tiles; round from the first to the last */
    av_parse(&L, "ml-status link=video ok=100 kbps=15210 fps=100 ms=31 dist=42 bars=3 level=52 mv=8590 temp=48 snr=21 standby=1 armed=0 vtx=1902abcd mod=4 size=720 cam=100"); OK(L.mod == 4); shot("quick_mode_weaker", 1); L.mod = 6;
    keys("rr"); OK(M.tile == 4); keys("uuo"); OK(!strncmp(did, "order cam 19 ", 13)); L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(M.known[AVS_SHUTTER]); shot("quick_shutter", 1);
    keys("r"); OK(M.tile == 5); keys("u"); shot("quick_wb_edit", 1); keys("uo"); OK(!strncmp(did, "order cam 5 ", 12)); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(M.known[AVS_WB]); now += 9000; av_track(&M, &H, &L, now); shot("quick_wb", 1);
    /* tried on the picture while choosing: only a value the choice rests on, one order at a time; Back brings the one before, a press keeps it */
    { const int v0 = M.value[AVS_WB]; int a = 0; did[0] = 0;
      keys("u"); av_track(&M, &H, &L, now); OK(!did[0]); keys("u"); av_track(&M, &H, &L, now + 100); OK(!did[0]); now += 300; av_track(&M, &H, &L, now); OK(!strncmp(did, "order cam 5 ", 12)); a = ids; did[0] = 0;
      keys("u"); now += 400; av_track(&M, &H, &L, now); OK(ids == a); L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(ids == a + 1 && !strncmp(did, "order cam 5 ", 12)); shot("quick_wb_try", 1);
      keys("b"); OK(!M.edit && M.goal[AVS_WB]); OK(ids == a + 1); L.cmd_id = ids; av_track(&M, &H, &L, now); { char w[40]; snprintf(w, sizeof w, "order cam 5 %d", v0); OK(ids == a + 2 && !strcmp(did, w)); } L.cmd_id = ids; av_track(&M, &H, &L, now); OK(M.value[AVS_WB] == v0 && !M.sent_id && !M.goal[AVS_WB]);
      a = ids; keys("ub"); now += 500; av_track(&M, &H, &L, now); OK(ids == a);                               /* back before anything was sent: nothing is */
      keys("u"); now += 500; av_track(&M, &H, &L, now); OK(ids == a + 1); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(!strcmp(M.note, "Press to keep it, Back to undo")); shot("quick_wb_note", 1); keys("o"); OK(ids == a + 1 && !strcmp(M.note, "Done") && M.value[AVS_WB] != v0);
      keys("u"); now += 500; av_track(&M, &H, &L, now); OK(ids == a + 2); av_leave(&M, now); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(ids == a + 3); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(!M.sent_id);     /* the bar closes by itself */
      keys("u"); now += 500; av_track(&M, &H, &L, now); L.cmd_id = ids; L.cmd_state = AV_NO_ANSWER; av_track(&M, &H, &L, now); OK(!M.goal[AVS_WB] && !strcmp(M.note, "No answer from the VTX")); L.cmd_state = AV_DONE; keys("b"); now += 9000; av_track(&M, &H, &L, now); L.cmd_id = ids; av_track(&M, &H, &L, now); }
    { const int a = ids; keys("l"); OK(M.tile == 4); keys("u"); now += 500; av_track(&M, &H, &L, now); OK(ids == a + 1 && !strncmp(did, "order cam 19 ", 13)); L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now);
      OK(!strcmp(M.note, "Press to keep it, Back to undo")); keys("b"); av_track(&M, &H, &L, now); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(!M.sent_id); now += 9000; av_track(&M, &H, &L, now); keys("r"); OK(M.tile == 5); }   /* (another setting: seen at once) */
    /* the last tile: Record. One press starts or stops; what the VTX says of its card */
    keys("r"); OK(M.tile == 6); did[0] = 0; keys("uddu"); OK(!M.edit && !did[0]); C.recdev = MLV_VTX; L.rec = 0; shot("quick_record", 1); keys("o"); OK(!strcmp(did, "record") && !M.edit); L.rec = 2; now += 9000; av_track(&M, &H, &L, now); shot("quick_record_no_card", 1);
    L.rec = 1; L.rec_vtx = 1; L.rec_gog = 1; L.rec_s = 133; { char b[96]; uint32_t t; OK(!strcmp(av_status(&L, &C, &t, b, sizeof b), "REC  2:13")); av_live w = L; w.lost = 3; OK(!strcmp(av_status(&w, &C, &t, b, sizeof b), "SIGNAL LOST  2 s")); w = L; w.bars = 0; OK(!strcmp(av_status(&w, &C, &t, b, sizeof b), "Weak Signal"));
      w = L; snprintf(w.say, sizeof w.say, "The VTX has no card"); w.say_tone = 0xffffc23du; OK(!strcmp(av_status(&w, &C, &t, b, sizeof b), "The VTX has no card")); } shot("quick_recording", 1);
    L.rec = 0; L.rec_vtx = L.rec_gog = L.rec_s = 0;
    keys("r"); OK(M.tile == 0); keys("ll"); OK(M.tile == 5); keys("lll"); L.size = 1080;
    keys("l"); keys("u"); OK(M.edit); keys("b"); OK(!M.edit); keys("u"); shot("quick_channel", 1); keys("o"); OK(!strcmp(did, "channel 2")); keys("d"); OK(M.pick == 4); keys("ddd"); OK(M.pick == 5); keys("b"); keys("l"); keys("o"); OK(!strcmp(did, "scan find"));
    L.hunt = 4; strcpy(L.link, "wait"); av_track(&M, &H, &L, now); shot("quick_hunt", 1); did[0] = 0; keys("o"); OK(!did[0]); L.hunted = 1; L.hunt = 0; L.channel = 3; av_track(&M, &H, &L, now); OK(!strcmp(M.note, "VTX found on CH2")); shot("quick_found", 1);
    L.hunt = 1; av_track(&M, &H, &L, now); L.hunt = 0; L.hunted = 2; av_track(&M, &H, &L, now); OK(!strcmp(M.note, "No VTX answered: calling on CH2")); shot("quick_none", 1); L.channel = 5; strcpy(L.link, "video"); L.scanning = 1; shot("quick_scanning", 1); L.scanning = 0;
    L.scanned = 1; const double db[4] = { 3.1, 18, 9.5, 2.2 }; const int bu[4] = { 0, 31, 12, 1 }; for (int i = 0; i < 4; i++) { L.scan[i + 2].have = 1; L.scan[i + 2].db = db[i]; L.scan[i + 2].low = 2; L.scan[i + 2].busy = bu[i]; }
    now += 20000; av_track(&M, &H, &L, now); shot("quick_scanned", 1); OK(keys("b") == 1);
    L.armed = 1; keys("o"); OK(!did[0] && !strcmp(M.note, "Not while armed")); L.armed = 0;
    /* the menu */
    now += 20000; av_track(&M, &H, &L, now); av_open(&M, 0); shot("menu_channel", 1); keys("ddd"); OK(M.page == 0 && M.row == 3); shot("menu_channel_bind", 1); keys("o"); shot("menu_bind_ask", 1); keys("o"); OK(!did[0]); keys("oro"); OK(!strcmp(did, "bind") && M.page == 9);
    L.bind = AV_BIND_WAIT; strcpy(L.link, "pair"); shot("menu_bind_wait", 1); L.bind = AV_BIND_AGAIN; shot("menu_bind_again", 1); L.bind = AV_BIND_FAILED; shot("menu_bind_failed", 1); keys("o"); OK(!strcmp(did, "bind")); L.bind = AV_BIND_HEARD; keys("b"); OK(!strcmp(did, "bind stop") && M.page == 0 && M.row == 3); L.bind = 0; strcpy(L.link, "video");
    keys("uu"); OK(M.row == 1 && M.col == 0); keys("o"); OK(M.ask == 1); shot("menu_channel_ask", 1); keys("ro"); OK(!strcmp(did, "channel 4")); keys("uo"); OK(M.row == 0 && !M.ask && !strcmp(M.note, "Only with FCC Mode (Settings)")); shot("menu_channel_fcc_only", 1); keys("rro"); OK(M.ask == 1); keys("b");
    /* Automatic; with FCC on: the other names, all eight, the quick bar's as well */
    C.autoch = 1; keys("dd"); OK(M.row == 2); keys("l"); if (M.col) keys("l"); keys("o"); OK(M.edit && M.pick == 0); keys("o"); OK(!strcmp(did, "config auto_channel=false;")); C.autoch = 0; keys("oo"); OK(!strcmp(did, "config auto_channel=true;")); C.autoch = 1; shot("menu_channel_auto", 1);
    L.fcc = C.fcc = 1; for (int i = 0; i < 8; i++) if (!L.scan[i].have) { L.scan[i].have = 1; L.scan[i].db = 4; L.scan[i].low = 2; L.scan[i].busy = 3 * i; } shot("menu_channel_fcc", 1); keys("uuo"); OK(M.ask == 1); shot("menu_channel_ask_fcc", 1); keys("ro"); OK(!strcmp(did, "channel 0")); keys("b"); av_open(&M, 1); now += 20000; av_track(&M, &H, &L, now); shot("quick_scanned_fcc", 1); keys("ruuu"); OK(M.pick == 0); shot("quick_channel_fcc", 1); keys("uo"); OK(!strcmp(did, "channel 1")); keys("b");
    L.fcc = C.fcc = 0; M.low = 2; av_open(&M, 0); if (M.page) { M.page = 0; } M.row = 0; M.col = 0; keys("u"); OK(M.row == -1); shot("menu_tabs", 1); keys("r"); OK(M.page == 1); keys("d"); now += 20000; av_track(&M, &H, &L, now); shot("menu_settings", 1);
    keys("o"); OK(M.page == 2); shot("menu_camera", 1); keys("ro"); OK(M.edit && M.pick == 3); keys("u"); shot("menu_camera_edit", 1); keys("o"); OK(!strcmp(did, "order cam 2 3")); keys("o"); OK(M.edit); did[0] = 0; keys("uo"); OK(!did[0] && M.goal[AVS_EV]); L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(M.known[AVS_EV] && M.value[AVS_EV] == 3 && M.sent_id == ids && !strcmp(did, "order cam 2 7")); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(M.value[AVS_EV] == 7 && !M.sent_id); shot("menu_camera_done", 1);
    keys("b"); OK(M.page == 1 && M.row == 0 && M.col == 0); keys("ro"); OK(M.page == 3); shot("menu_display", 1); keys("ro"); OK(!strcmp(M.note, "Not available on the Goggles 3")); keys("bro"); OK(M.page == 4); OK(!M.note[0]); L.tel = 1; L.rec = 0; shot("menu_record", 1); did[0] = 0;
    /* what the VTX records: a VTX not known yet has two sizes; its model is told once and kept with its number */
    { const int cam = L.cam, sb = L.standby; int seen = 0; L.cam = 60; C.recdev = MLV_VTX; C.takeoff = 1;
      M.known[AVS_TYPE] = M.known[AVS_RECSIZE] = M.known[AVS_EIS] = 0; keys("o"); OK(M.edit && M.pick == 5 && !strcmp(M.note, "For more sizes choose the VTX Model")); shot("menu_record_unknown", 1); keys("u"); OK(M.pick == 7); keys("u"); OK(M.pick == 5); keys("d"); OK(M.pick == 7); keys("b"); OK(!did[0]);
      keys("dddd"); OK(M.row == 4 && M.col == 0); keys("r"); keys("o"); OK(M.edit && M.pick == 1); shot("menu_record_model", 1); keys("o"); OK(!did[0] && M.known[AVS_TYPE] && M.value[AVS_TYPE] == MLT_MOONLIGHT && !strcmp(M.note, "Done"));
      keys("uuuul"); OK(M.row == 0 && M.col == 0); keys("o"); OK(M.pick == 5); for (int i = 0; i < 8; i++) { seen |= 1 << M.pick; keys("u"); } OK(seen == 0xaf); keys("b");      /* 4K, 2.7K, 1080 and 720 at 60, not at 100 */
      keys("ouu"); OK(M.pick == 0); shot("menu_record_4k", 1); keys("o"); OK(!strcmp(did, "order recsize 2160 60") && M.still > now && !strncmp(M.note, "Sending", 7)); keys("o"); keys("b"); now += 15000; av_track(&M, &H, &L, now); OK(M.sent_id);
      L.cmd_id = ids; L.cmd_state = AV_DONE; av_track(&M, &H, &L, now); OK(!M.sent_id && M.value[AVS_RECSIZE] == 2160060 && !strcmp(M.note, "Done")); did[0] = 0;
      L.cam = 100; seen = 0; keys("o"); for (int i = 0; i < 8; i++) { seen |= 1 << M.pick; keys("u"); } OK(seen == 0xb0); keys("b"); L.cam = 60;                                    /* High Frame Rate: 1080P100, 1080P60, 720P60 */
      keys("dd"); OK(av_cell_is(&M, AVS_EIS)); keys("ouo"); OK(!did[0] && !strcmp(M.note, "Only when recording at 2.7K")); M.value[AVS_RECSIZE] = 1520060; keys("ouo"); OK(!strcmp(did, "order cam 21 1")); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(M.value[AVS_EIS] == 1); did[0] = 0;
      L.rec_vtx = 1; keys("oo"); OK(!did[0] && !strcmp(M.note, "Stop the recording first")); keys("uu"); keys("ouo"); OK(!did[0] && !strcmp(M.note, "Stop the recording first")); L.rec_vtx = 0; L.armed = 1; keys("ouo"); OK(!did[0] && !strcmp(M.note, "Not while armed")); L.armed = 0;
      keys("r"); keys("o"); OK(M.edit && M.pick == MLV_VTX); keys("d"); keys("o"); OK(!strcmp(did, "config rec_device=Both;")); keys("r"); keys("oo"); OK(!strcmp(did, "config takeoff_rec=false;")); did[0] = 0;
      keys("d"); keys("o"); OK(!M.edit && !strcmp(M.note, "Not from here: format the card in a computer")); keys("do"); OK(!strcmp(M.note, "H.264: the VTX has no other")); keys("llddo"); OK(!strcmp(did, "record") && !M.edit); keys("rr"); L.rec = 2; keys("o"); OK(!strcmp(M.note, "No card in the VTX, or it is full")); now += 9000; av_track(&M, &H, &L, now); shot("menu_record_no_card", 1);
      L.rec = 1; L.rec_vtx = 1; L.rec_s = 7; shot("menu_recording", 1); L.rec = 0; L.rec_vtx = L.rec_s = 0; keys("ll"); keys("uuuu"); OK(M.row == 0 && M.col == 0); L.cam = cam; L.standby = sb; }
    keys("bro"); OK(M.page == 5); shot("menu_device", 1); keys("dro"); OK(!M.ask && !strcmp(M.note, "Not available on the Goggles 3")); keys("ro"); OK(M.page == 7); shot("menu_info", 1); L.mod = 2; C.quality = 2; shot("menu_info_weaker", 1); L.mod = 6; { const int ch = L.channel; L.channel = 2; C.quality = 3; shot("menu_info_24_here", 1); L.channel = 3; L.wide = 1; shot("menu_info_50", 1); L.wide = 2; shot("menu_info_not_held", 1); L.wide = 0; L.channel = ch; C.quality = 2; } keys("bdllo"); OK(M.page == 8); shot("menu_help", 1); keys("b"); OK(M.page == 5); keys("uo"); OK(M.ask == 4); keys("ro"); OK(strstr(did, "overlay_logs=false") && strstr(did, "low_battery=3.5 V"));
    keys("b"); OK(M.page == 1); keys("d"); OK(M.row == 1); keys("lll"); { const int col = M.col;
    /* FCC mode: only 25 mW without it; asked before it goes on, not when it goes off; not in the air */
    keys("o"); OK(M.edit); keys("uuu"); OK(M.pick == 0); keys("o"); OK(!M.ask && !strcmp(did, "order power 10")); L.cmd_id = ids; av_track(&M, &H, &L, now);
    keys("d"); OK(M.row == 2); M.col = 2; keys("o"); OK(M.edit && M.pick == 1); shot("menu_fcc_edit", 1); keys("o"); OK(M.ask == 5 && !did[0]); shot("menu_fcc_ask", 1); keys("o"); OK(!did[0] && !M.ask); L.armed = 1; keys("oo"); OK(!M.ask && !strcmp(M.note, "Not while armed")); L.armed = 0; keys("oo"); OK(M.ask == 5); keys("ro"); OK(!strcmp(did, "config fcc=true; restart;") || !strncmp(did, "config fcc=true", 15)); C.fcc = L.fcc = 1; shot("menu_fcc_on", 1);
    M.row = 1; M.col = col; keys("o"); keys("uuu"); keys("o"); OK(!M.ask && !strcmp(did, "order power 23"));      /* (more power: at once, without a question) */ L.cmd_id = ids; av_track(&M, &H, &L, now); keys("o"); keys("uuu"); keys("o"); OK(!M.ask && !strcmp(did, "order power 26")); L.cmd_id = ids; av_track(&M, &H, &L, now);
    M.row = 2; M.col = 2; keys("oo"); OK(!M.ask && !strncmp(did, "config fcc=false", 16) && !strcmp(M.note, "FCC off: 4 channels, 25 mW")); C.fcc = L.fcc = 0;
    /* then the VTX is told 25 mW by itself: once, four seconds after, not in the air */
    did[0] = 0; const int a = ids; L.armed = 1; for (int i = 0; i < 10; i++) { now += 1000; av_track(&M, &H, &L, now); } OK(ids == a); L.armed = 0; now += 100; av_track(&M, &H, &L, now); OK(ids == a + 1 && !strcmp(did, "order power 10")); L.cmd_id = ids; av_track(&M, &H, &L, now); OK(M.value[AVS_POWER] == 10 && M.low == 2); for (int i = 0; i < 30; i++) { now += 1000; av_track(&M, &H, &L, now); } OK(ids == a + 1);
    L.fcc = C.fcc = 1; av_track(&M, &H, &L, now); M.row = 1; M.col = col; keys("ouuuo"); OK(!M.ask && !strcmp(did, "order power 23")); L.cmd_id = ids; av_track(&M, &H, &L, now); }
    L.fcc = C.fcc = 0; L.channel = 2; C.quality = 2; did[0] = 0; keys("rrouo"); OK(!strcmp(did, "config quality=40 MHz;") && !strcmp(M.note, "This channel has 24 Mbps: 50 on others")); C.quality = 3; shot("menu_settings_50", 1); C.quality = 1; did[0] = 0; keys("ouo"); OK(!strcmp(did, "config quality=64-QAM;")); C.quality = 2; keys("ddd"); OK(M.row == 4); keys("l"); OK(M.col == 1); keys("oo"); OK(!strcmp(did, "config overlay_logs=true;")); keys("lo"); OK(M.page == 6); shot("menu_log", 1); keys("uuu"); OK(M.scroll == 3); keys("d"); OK(M.scroll == 2); keys("b"); OK(M.page == 1 && M.row == 4 && M.col == 0); OK(keys("b") == 1);
    /* another VTX: other values; the first's come back from its file */
    strcpy(L.vtx, "11223344"); av_track(&M, &H, &L, now); OK(!M.known[AVS_ISO]); strcpy(L.vtx, "1902abcd"); av_track(&M, &H, &L, now); OK(M.known[AVS_ISO] && M.value[AVS_ISO] == 400 && M.value[AVS_POWER] == 23 && M.value[AVS_FPS] == 100); remove("./vtx-1902abcd.conf"); remove("./vtx-11223344.conf");
    /* any keys, long: no crash, nothing out of its page */
    /* the bind page: steps, "Bound", then the menu fades and is to be closed. The end of an earlier binding does not close it */
    now += 20000; av_open(&M, 0); L.bind = AV_BIND_OK; L.fresh = 1; keys("dddo"); keys("ro"); OK(!strcmp(did, "bind")); OK(av_bound(&M, &L, now) == -1); L.fresh = 0; L.bind = AV_BIND_WAIT; OK(av_bound(&M, &L, now) == -1); shot("bind_1_press", 1);
    L.bind = AV_BIND_AGAIN; OK(av_bound(&M, &L, now) == -1); L.bind = AV_BIND_LINK; OK(av_bound(&M, &L, now) == -1); shot("bind_2_link", 1); L.fresh = 1; { uint32_t tone; char b[64]; OK(!strcmp(av_status(&L, &C, &tone, b, sizeof b), "Bound")); } OK(av_bound(&M, &L, now) == 255); shot("bind_3_bound", 1);
    now += 1250; OK(av_bound(&M, &L, now) > 100 && av_bound(&M, &L, now) < 150); shot("bind_4_fading", 1); now += 260; OK(av_bound(&M, &L, now) == 0); av_open(&M, 0); OK(av_bound(&M, &L, now) == -1); L.bind = L.fresh = 0;
    { static av_live q; av_parse(&q, "ml-status gap=1 link=video two=1 bind=5 new=1902cdef"); OK(q.two == 1 && q.fresh && !strcmp(q.bound, "1902cdef")); av_parse(&q, "ml-status link=video"); OK(!q.two && !q.fresh); }
    strcpy(L.saved, "1902cdef, 1902abcd"); M.page = 7; shot("info_saved", 1); av_open(&M, 0);
    /* beside the flight controller's OSD: its last row free; only its first; neither: what stands in its way is left out */
    { static const struct { const char *name; unsigned long long top, low; int where; } W[3] = { { "osd_low", 0x7fc00000ull, 0, AV_FEED_LOW }, { "osd_top", 0, 0xffull << 20, AV_FEED_TOP }, { "osd_both", 0x7fc00000ull, 0xffull << 40, AV_FEED_LOW } };
      C.osd = 1; L.osd = 1;
      for (int i = 0; i < 3; i++) { L.osd_top = W[i].top; L.osd_low = W[i].low; OK(av_feed_where(&L, &C) == W[i].where); memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); av_feed_at(ui, &L, &C, W[i].where);
        int out = 0; const int y0 = i == 1 ? 0 : 1026, y1 = i == 1 ? 54 : 1080; for (int y = 0; y < TG_UI_H; y++) if (y < y0 || y >= y1) for (int x = 0; x < TG_UI_W; x++) out += tg_ui_pixels(ui)[(size_t)y * TG_UI_W + (size_t)x] != 0; OK(!out);
        int hit = 0; if (i == 2) for (int y = 1026; y < 1080; y++) for (int x = 6 + 40 * 36; x < 6 + 48 * 36; x++) hit += tg_ui_pixels(ui)[(size_t)y * TG_UI_W + (size_t)x] != 0; OK(!hit);
        if (strcmp(dir, "-")) { char q[300]; snprintf(q, sizeof q, "%s/%s.bgra", dir, W[i].name); FILE *f = fopen(q, "wb"); fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f); } }
      C.osd = 0; OK(av_feed_where(&L, &C) == AV_FEED_USUAL); C.osd = 1; L.osd = 0; OK(av_feed_where(&L, &C) == AV_FEED_USUAL);
      av_live q = L; av_parse(&q, "ml-status link=video osd=1 top=7fc00000 low=1fffffffffffff"); OK(q.osd == 1 && q.osd_top == 0x7fc00000ull && q.osd_low == (1ull << 53) - 1); av_parse(&q, "ml-status link=video"); OK(!q.osd);
      av_menu n; av_init(&n); av_open(&n, 0); OK(av_osd_rows(&n, 0) == 0xfffff && av_osd_rows(&n, 1) == 0); av_open(&n, 1); OK(av_osd_rows(&n, 1) == 0x3fff); }
    /* the start: the logotype uncovered, whole, fading, gone */
    if (getenv("AV_ASSETS")) { static const int at[4][2] = { { 110, 255 }, { 255, 255 }, { 255, 90 }, { 255, 0 } }; static const char *const nm[4] = { "hello_1", "hello_2", "hello_3", "hello_4" };
      for (int i = 0; i < 4; i++) { memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); OK(av_splash(ui, 430, 385, 1060, 310, at[i][0], at[i][1])); if (strcmp(dir, "-")) { char q[300]; snprintf(q, sizeof q, "%s/%s.bgra", dir, nm[i]); FILE *f = fopen(q, "wb"); fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f); } if (i == 3) for (size_t k = 0; k < (size_t)TG_UI_W * TG_UI_H; k++) if (tg_ui_pixels(ui)[k]) { bad++; break; } } }
    srand(5); for (int i = 0; i < (strcmp(dir, "-") ? 300000 : 20000); i++) { L.bind = rand() % 40 ? L.bind : rand() % 8; L.armed = rand() % 50 ? L.armed : rand() % 2; if (key(1 + rand() % 6)) av_open(&M, rand() % 3 == 0); L.cmd_id = ids; L.cmd_state = rand() % 3 ? AV_DONE : AV_NO_ANSWER; av_track(&M, &H, &L, now); if (M.page < 0 || M.page > 9 || M.row < -1 || M.row > 4 || M.col < 0 || M.col > 3) { bad++; break; } if (i % 3000 == 0) { memset(tg_ui_pixels(ui), 0, 100); av_draw(&M, ui, &L, &C, &H, now); } } remove("./vtx-1902abcd.conf");
    memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); av_hello(ui, 610, 470, 700, 140, 255, "Avatar started"); if (strcmp(dir, "-")) { char p[300]; snprintf(p, sizeof p, "%s/hello.bgra", dir); FILE *f = fopen(p, "wb"); fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f); fclose(f); }
    { struct timespec a, b; av_open(&M, 0); av_draw(&M, ui, &L, &C, &H, now); clock_gettime(CLOCK_MONOTONIC, &a); for (int i = 0; i < 10; i++) av_feed_again(&M, ui, &L, &C); clock_gettime(CLOCK_MONOTONIC, &b); printf("feed row alone %.1f ms\n", ((b.tv_sec - a.tv_sec) * 1e3 + (b.tv_nsec - a.tv_nsec) / 1e6) / 10); }
    printf("%d right, %d wrong; slowest screen %d us here\n", good, bad, slow_us); return bad != 0;
}
