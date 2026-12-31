/* The example screens of the README: the menu's own drawing with values as measured on air (47 Mbit/s, 32 ms at 1080p60), as raw BGRA into the folder given.
 * test/examples.py lays them over a photo. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "avatar_menu.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int order(const char *t) { (void)t; return 1; }
static void config(const char *k, const char *v, int r) { (void)k; (void)v; (void)r; }
static void number(int i) { (void)i; }
static void nothing(void) { }
static int log_tail(char *o, size_t n) { (void)n; o[0] = 0; return 0; }
static av_host H = { order, config, number, number, nothing, nothing, nothing, log_tail, ".", "" };
static av_menu M; static av_live L; static av_config C = { .quality = 3, .feed = 1, .ranging = 1, .weak = 1, .lowbat = 350, .osd = 1, .fcc = 1, .autoch = 1 };
static tg_ui *ui; static const char *dir; static int bad;
static void save(const char *name) {
    char p[300]; snprintf(p, sizeof p, "%s/%s.bgra", dir, name);
    FILE *f = fopen(p, "wb"); if (!f || fwrite(tg_ui_pixels(ui), 4, (size_t)TG_UI_W * TG_UI_H, f) != (size_t)TG_UI_W * TG_UI_H) bad = 1;
    if (f) fclose(f);
}
static void clear(void) { memset(tg_ui_pixels(ui), 0, (size_t)TG_UI_W * TG_UI_H * 4); }
static void page(const char *name, int p, int row, int col) { av_open(&M, 0); M.page = p; M.row = row; M.col = col; clear(); av_draw(&M, ui, &L, &C, &H, 100000); save(name); }
int main(int argc, char **argv) {
    static const int busy[AV_CHANNELS] = { 3, 0, 9, 41, 22, 1, 6, 2 };
    static const struct { int what, value; } set[] = { { AVS_SCENE, 0 }, { AVS_EV, 0 }, { AVS_SAT, 5 }, { AVS_SHARP, 5 }, { AVS_WB, 0 }, { AVS_ROTATE, 0 }, { AVS_RATIO, 1 }, { AVS_SHUTTER, 0 }, { AVS_ISO, 0 },
        { AVS_ISOMODE, 0 }, { AVS_DNR2, 0 }, { AVS_DNR3, 0 }, { AVS_EIS, 0 }, { AVS_FLICKER, 0 }, { AVS_POWER, 24 }, { AVS_STANDBY, 1 }, { AVS_SIZE, 1080 }, { AVS_FPS, 60 } };
    dir = argc > 1 ? argv[1] : "."; if (getenv("AV_ASSETS")) av_brand_load(getenv("AV_ASSETS"));
    ui = tg_ui_open_canvas("examples"); if (!ui) { printf("no fonts\n"); return 1; }
    memset(&L, 0, sizeof L); L.channel = 5; L.battery = 87; L.fcc = 1; av_init(&M); M.low = 2;
    av_parse(&L, "ml-status link=video ok=100 kbps=46900 mod=6 wide=1 fps=60 ms=32 dist=184 bars=4 level=52 mv=15640 temp=48 snr=21 standby=0 armed=1 vtx=1902abcd size=1080 cam=60");
    for (int i = 0; i < AV_CHANNELS; i++) { L.scan[i].have = 1; L.scan[i].busy = busy[i]; L.scan[i].low = 2; L.scan[i].db = busy[i] > 30 ? 24 : 4 + busy[i] / 3.0; }
    av_track(&M, &H, &L, 90000);
    for (size_t i = 0; i < sizeof set / sizeof *set; i++) { M.value[set[i].what] = set[i].value; M.known[set[i].what] = 1; }
    clear(); av_feed_at(ui, &L, &C, AV_FEED_LOW); save("flight");
    av_open(&M, 1); M.tile = 2; clear(); av_draw(&M, ui, &L, &C, &H, 100000); save("quick");
    L.armed = 0; L.standby = 1; L.dist = 2;                       /* on the ground, before arming */
    page("channel", 0, 2, 0); page("settings", 1, 2, 1); page("camera", 2, 0, 0); page("record", 4, 0, 0);
    printf("%s\n", bad ? "NOT all written" : "6 examples written"); return bad;
}
