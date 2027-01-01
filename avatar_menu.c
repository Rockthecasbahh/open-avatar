/* See include/avatar_menu.h. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "avatar_menu.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- colours: orange and purple ---- */
#define ORANGE    0xffff8a1fu
#define ORANGE_HI 0xffffb45cu
#define PURPLE    0xff8f5cf0u
#define LINE      0x99a884e8u
#define CELL      0xb82a1448u
#define CELL_SEL  0xe0522a86u
#define FRAME     0xff7a45d6u
#define WHITE     0xffffffffu
#define SOFT      0xffd4c6ecu
#define OFF       0xff83769au
#define GREEN     0xff46d17cu
#define RED       0xffff5a4du
#define AMBER     0xffffc23du

/* a channel's name in the list in use; one that is not in it has its FCC name */
static const char *ch_name(const av_live *l, int i) { return mlc_allowed(i, l->fcc) ? mlc_name(i, l->fcc) : mlc_name(i, 1); }

/* ---- what can be set on the VTX ---- */
typedef struct { int v; const char *s; } opt;
#define OPTS(...) (const opt[]){ __VA_ARGS__ }, (int)(sizeof((const opt[]){ __VA_ARGS__ }) / sizeof(opt))
#define ONE_TO_TEN OPTS({ 1, "1" }, { 2, "2" }, { 3, "3" }, { 4, "4" }, { 5, "5" }, { 6, "6" }, { 7, "7" }, { 8, "8" }, { 9, "9" }, { 10, "10" })
#define OFF_ON OPTS({ 0, "Off" }, { 1, "On" })
#define NOISE OPTS({ 0, "Off" }, { 1, "Low" }, { 2, "Mid" }, { 3, "High" })
static const struct { const char *key, *order; const opt *o; int n, first; } SET[AVS_COUNT] = {   /* first: where the choice starts while nothing is known */
    [AVS_SCENE]    = { "scene", "cam 1 %d", OPTS({ 0, "Day" }, { 1, "Race" }, { 2, "Night" }), 0 },
    [AVS_EV]       = { "ev", "cam 2 %d", OPTS({ -10, "-1.0" }, { -7, "-0.7" }, { -3, "-0.3" }, { 0, "0" }, { 3, "+0.3" }, { 7, "+0.7" }, { 10, "+1.0" }), 3 },
    [AVS_SAT]      = { "saturation", "cam 3 %d", ONE_TO_TEN, 4 },
    [AVS_SHARP]    = { "sharpness", "cam 4 %d", ONE_TO_TEN, 4 },
    [AVS_WB]       = { "wb", "cam 5 %d", OPTS({ 0, "Auto" }, { 3000, "3000 K" }, { 4000, "4000 K" }, { 5000, "5000 K" }, { 5600, "5600 K" }, { 6500, "6500 K" }, { 7500, "7500 K" }), 0 },
    [AVS_ROTATE]   = { "rotate", "cam 6 %d", OPTS({ 0, "0\xc2\xb0" }, { 180, "180\xc2\xb0" }), 0 },
    [AVS_RATIO]    = { "ratio", "cam 7 %d", OPTS({ 0, "4:3" }, { 1, "16:9" }, { 2, "4:3 Full" }), 1 },
    [AVS_DNR3]     = { "dnr3d", "cam 27 %d", NOISE, 1 },
    [AVS_SHUTTER]  = { "shutter", "cam 19 %d", OPTS({ 0, "Auto" }, { 60, "1/60" }, { 80, "1/80" }, { 100, "1/100" }, { 120, "1/120" }, { 160, "1/160" }, { 200, "1/200" }, { 240, "1/240" },
                       { 320, "1/320" }, { 400, "1/400" }, { 500, "1/500" }, { 640, "1/640" }, { 800, "1/800" }, { 1000, "1/1000" }, { 1250, "1/1250" }, { 1600, "1/1600" }, { 2000, "1/2000" },
                       { 2500, "1/2500" }, { 3200, "1/3200" }, { 4000, "1/4000" }, { 5000, "1/5000" }, { 6400, "1/6400" }, { 8000, "1/8000" }), 0 },
    [AVS_ISO]      = { "iso", "cam 20 %d", OPTS({ 0, "Auto" }, { 100, "100" }, { 200, "200" }, { 400, "400" }, { 800, "800" }, { 1600, "1600" }, { 3200, "3200" }, { 6400, "6400" }, { 8000, "8000" },
                       { 10000, "10000" }, { 12800, "12800" }, { 16000, "16000" }, { 20000, "20000" }, { 25600, "25600" }, { 51200, "51200" }), 0 },
    [AVS_ISOMODE]  = { "isomode", "cam 29 %d", OPTS({ 0, "Highest" }, { 1, "Fixed" }), 0 },
    [AVS_DNR2]     = { "dnr2d", "cam 28 %d", NOISE, 1 },
    [AVS_RECSIZE]  = { "recsize", "", OPTS({ 2160060, "4KP60" }, { 2160030, "4KP30" }, { 1520060, "2.7KP60" }, { 1520030, "2.7KP30" }, { 1080100, "1080P100" }, { 1080060, "1080P60" },
                       { 720100, "720P100" }, { 720060, "720P60" }), 5 },      /* height * 1000 + rate, in the order of mlc_rec[] */
    [AVS_LOOP]     = { "loop", "cam 11 %d", OFF_ON, 1 },
    [AVS_EIS]      = { "eis", "cam 21 %d", OFF_ON, 0 },
    [AVS_RECTIME]  = { "rectime", "cam 22 %d", OPTS({ 5, "5 min" }, { 10, "10 min" }, { 30, "30 min" }, { 255, "One file" }), 0 },
    [AVS_RSAT]     = { "recsaturation", "cam 25 %d", ONE_TO_TEN, 4 },
    [AVS_RSHARP]   = { "recsharpness", "cam 26 %d", ONE_TO_TEN, 4 },
    [AVS_FLICKER]  = { "antiflicker", "cam 31 %d", OFF_ON, 0 },
    [AVS_POWER]    = { "power", "power %d", OPTS({ 10, "25 mW" }, { 19, "200 mW" }, { 21, "350 mW" }, { 23, "500 mW" }, { 24, "700 mW" }, { 25, "1000 mW" }, { 26, "1200 mW" }), 0 },
    [AVS_STANDBY]  = { "standby", "standby %d", OFF_ON, 1 },
    [AVS_SIZE]     = { "size", "", OPTS({ 720, "720p" }, { 1080, "1080p" }), 1 },
    [AVS_FPS]      = { "fps", "", OPTS({ 60, "Standard" }, { 100, "High" }), 1 },
    [AVS_TYPE]     = { "type", "", OPTS({ MLT_UNKNOWN, "Not known" }, { MLT_MOONLIGHT, "Moonlight" }, { MLT_GT, "GT, GT2" }, { MLT_KIT, "Kit V2, Pro" }, { MLT_MINI, "Mini 1S" }, { MLT_NANO, "Nano V3" }), 1 },
};
/* The picture's modes. As in the stock menus 100 frames a second go with 720p and 1080p with 60; the stock's "Standard" and "High" bitrate are 25 Mbit/s in a
 * 20 MHz channel and 50 in 40 MHz. In 20 MHz the VTX has 8, 16 or 24 Mbit/s of video (QPSK, 16-QAM, 64-QAM), in 40 MHz about 16, 33 or 50; on which channels: ml_channel.h. The receiver asks for less by itself while the signal does not carry it (ml_rate.h), and for
 * 20 MHz if 40 cannot be received at all (ml_width.h) */
#define MODES 3
static const struct { const char *name; int size, fps, quality; } MODE[MODES] = { { "Standard", 1080, 60, 3 }, { "High Frame Rate", 720, 100, 2 }, { "Race", 0, 0, 0 } };
static int mode_at(const av_live *l) { for (int i = 0; i < MODES; i++) if (MODE[i].size && MODE[i].size == l->size && MODE[i].fps == l->cam) return i; return -1; }

/* ---- the mod's own ---- */
enum { C_QUALITY, C_OVERLAY, C_FEED, C_DEBUG, C_RANGING, C_WEAK, C_LOWBAT, C_ANTENNAS, C_FCC, C_AUTO, C_OSD, C_RECDEV, C_TAKEOFF, C_COUNT };
static const struct { const char *key; const char *const *shown, *const *stored; int n, restart; } CFG[C_COUNT] = {
#define L(...) (const char *const[]){ __VA_ARGS__ }
    [C_QUALITY]  = { "quality", L("8 Mbps", "16 Mbps", "24 Mbps", "50 Mbps"), L("QPSK", "16-QAM", "64-QAM", "40 MHz"), 4, 0 },
    [C_OVERLAY]  = { "overlay_logs", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_FEED]     = { "feed", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_DEBUG]    = { "debug", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_RANGING]  = { "ranging", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_WEAK]     = { "weak_signal", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_LOWBAT]   = { "low_battery", L("Off", "3.3 V", "3.4 V", "3.5 V", "3.6 V", "3.7 V"), L("Off", "3.3 V", "3.4 V", "3.5 V", "3.6 V", "3.7 V"), 6, 0 },
    [C_ANTENNAS] = { "antennas", L("All four", "Two"), L("All four", "Two"), 2, 1 },
    [C_FCC]      = { "fcc", L("Off", "On"), L("false", "true"), 2, 1 },
    [C_AUTO]     = { "auto_channel", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_OSD]      = { "osd", L("Off", "On"), L("false", "true"), 2, 0 },
    [C_RECDEV]   = { "rec_device", L("Both", "VTX", "Goggles"), L("Both", "VTX", "Goggles"), 3, 0 },      /* MLV_* */
    [C_TAKEOFF]  = { "takeoff_rec", L("Off", "On"), L("false", "true"), 2, 0 },
#undef L
};
static int cfg_at(const av_config *c, int k) {
    switch (k) {
    case C_QUALITY: return c->quality;
    case C_OVERLAY: return c->overlay;
    case C_FEED: return c->feed;
    case C_DEBUG: return c->debug;
    case C_RANGING: return c->ranging;
    case C_WEAK: return c->weak;
    case C_LOWBAT: return c->lowbat < 330 ? 0 : c->lowbat > 370 ? 5 : (c->lowbat - 330) / 10 + 1;
    case C_FCC: return c->fcc;
    case C_AUTO: return c->autoch;
    case C_OSD: return c->osd;
    case C_RECDEV: return c->recdev;
    case C_TAKEOFF: return c->takeoff;
    default: return c->antennas == 1;
    }
}

/* ---- pages, as on the VRX ---- */
enum { P_CHANNEL, P_SETTINGS, P_CAMERA, P_DISPLAY, P_RECORD, P_DEVICE, P_LOG, P_INFO, P_HELP, P_BIND, P_COUNT };
enum { K_NONE, K_PAGE, K_SET, K_CFG, K_CH, K_SCAN, K_BIND, K_RESET, K_MODE, K_REC, K_CARD };
enum { WHY_GOGGLES, WHY_RACE, WHY_FORMAT, WHY_H264, WHY_COLOR };          /* why a greyed one is */
enum { ASK_NONE, ASK_CHANNEL, ASK_SCAN, ASK_BIND, ASK_RESET, ASK_FCC };
typedef struct { const char *name; int kind, arg; } cell;
typedef struct { int n; cell c[4]; } line;
static const struct { const char *title; int up, rows; line r[5]; } PAGE[P_COUNT] = {
    [P_CHANNEL] = { "Channel", -1, 4, {
        { 4, { { "", K_CH, 0 }, { "", K_CH, 1 }, { "", K_CH, 2 }, { "", K_CH, 3 } } },
        { 4, { { "", K_CH, 4 }, { "", K_CH, 5 }, { "", K_CH, 6 }, { "", K_CH, 7 } } },
        { 2, { { "Automatic", K_CFG, C_AUTO }, { "Refresh", K_SCAN, 0 } } },
        { 1, { { "Bind", K_BIND, 0 } } } } },
    [P_SETTINGS] = { "Settings", -1, 5, {
        { 4, { { "Camera", K_PAGE, P_CAMERA }, { "Display", K_PAGE, P_DISPLAY }, { "Record Set", K_PAGE, P_RECORD }, { "Device", K_PAGE, P_DEVICE } } },
        { 3, { { "Transmit Power", K_SET, AVS_POWER }, { "Resolution", K_SET, AVS_SIZE }, { "Bitrate", K_CFG, C_QUALITY } } },
        { 3, { { "Frame Rate", K_SET, AVS_FPS }, { "Standby Mode", K_SET, AVS_STANDBY }, { "FCC Mode", K_CFG, C_FCC } } },
        { 3, { { "Low Battery", K_CFG, C_LOWBAT }, { "Feed Info", K_CFG, C_FEED }, { "Broadcast", K_NONE, 0 } } },
        { 3, { { "Log", K_PAGE, P_LOG }, { "Overlay Logs", K_CFG, C_OVERLAY }, { "Antennas", K_CFG, C_ANTENNAS } } } } },
    [P_CAMERA] = { "Camera", P_SETTINGS, 5, {
        { 3, { { "Scene", K_SET, AVS_SCENE }, { "EV Value", K_SET, AVS_EV }, { "Saturation", K_SET, AVS_SAT } } },
        { 3, { { "Sharpness", K_SET, AVS_SHARP }, { "White Balance", K_SET, AVS_WB }, { "Rotate", K_SET, AVS_ROTATE } } },
        { 3, { { "Ratio", K_SET, AVS_RATIO }, { "3D DNR", K_SET, AVS_DNR3 }, { "Shutter Speed", K_SET, AVS_SHUTTER } } },
        { 3, { { "ISO", K_SET, AVS_ISO }, { "ISO MOD", K_SET, AVS_ISOMODE }, { "2D DNR", K_SET, AVS_DNR2 } } },
        { 2, { { "Stabilization (VTX recording)", K_SET, AVS_EIS }, { "Anti-flicker", K_SET, AVS_FLICKER } } } } },
    [P_DISPLAY] = { "Display", P_SETTINGS, 4, {
        { 3, { { "Debug", K_CFG, C_DEBUG }, { "Brightness", K_NONE, 0 }, { "Focus Mode", K_NONE, 0 } } },
        { 3, { { "Betaflight OSD", K_CFG, C_OSD }, { "OSD Position", K_NONE, 0 }, { "Font Update", K_NONE, 0 } } },
        { 3, { { "Custom Font", K_NONE, 0 }, { "Viewfinder", K_NONE, 0 }, { "Viewfinder Edit", K_NONE, 0 } } },
        { 1, { { "Proximity Sensor", K_NONE, 0 } } } } },
    [P_RECORD] = { "Record Set", P_SETTINGS, 5, {
        { 3, { { "VTX REC", K_SET, AVS_RECSIZE }, { "REC Device", K_CFG, C_RECDEV }, { "Takeoff REC", K_CFG, C_TAKEOFF } } },
        { 3, { { "REC Loop", K_SET, AVS_LOOP }, { "Format SD Card", K_NONE, WHY_FORMAT }, { "Format VTX", K_NONE, WHY_FORMAT } } },
        { 3, { { "Built-in EIS", K_SET, AVS_EIS }, { "REC Time", K_SET, AVS_RECTIME }, { "REC Format", K_NONE, WHY_H264 } } },
        { 3, { { "Color", K_NONE, WHY_COLOR }, { "Saturation", K_SET, AVS_RSAT }, { "Sharpness", K_SET, AVS_RSHARP } } },
        { 3, { { "Record", K_REC, 0 }, { "VTX Model", K_SET, AVS_TYPE }, { "VTX Card", K_CARD, 0 } } } } },
    [P_DEVICE] = { "Device", P_SETTINGS, 4, {
        { 3, { { "Buzzer", K_NONE, 0 }, { "Ranging Mode", K_CFG, C_RANGING }, { "Weak Signal", K_CFG, C_WEAK } } },
        { 3, { { "Reset All", K_RESET, 0 }, { "Reset VTX", K_NONE, 0 }, { "Device Info", K_PAGE, P_INFO } } },
        { 3, { { "Instruction", K_PAGE, P_HELP }, { "Switch Mode", K_NONE, WHY_RACE }, { "LED Color", K_NONE, 0 } } },
        { 3, { { "WiFi Bitrate", K_NONE, 0 }, { "Anti-flicker", K_SET, AVS_FLICKER }, { "Head Tracking", K_NONE, 0 } } } } },
    [P_LOG]  = { "Log", P_SETTINGS, 0, { { 0 } } },
    [P_INFO] = { "Device Info", P_DEVICE, 0, { { 0 } } },
    [P_HELP] = { "Instruction", P_DEVICE, 0, { { 0 } } },
    [P_BIND] = { "Bind", P_CHANNEL, 0, { { 0 } } },
};
static const cell *cell_at(const av_menu *m) { return PAGE[m->page].rows && m->row >= 0 ? &PAGE[m->page].r[m->row].c[m->col] : NULL; }

/* ---- drawing: shapes with smooth edges ---- */
static inline void blend(uint32_t *d, uint32_t c, int cov) {        /* straight alpha, c over what is there */
    const uint32_t a = (c >> 24) * (uint32_t)cov / 255u, o = *d;
    if (!a) return;
    if (a == 255u) { *d = c; return; }
    const uint32_t da = (o >> 24) * (255u - a) / 255u, oa = a + da;
    uint32_t r = 0;
    for (int s = 0; s < 24; s += 8) r |= (((c >> s & 255u) * a + (o >> s & 255u) * da) / oa) << s;
    *d = oa << 24 | r;
}
/* A run of whole pixels: what lies under it is mostly one colour, blended once */
static void run(uint32_t *d, int n, uint32_t c) {
    uint32_t was = 0, now = 0; int have = 0;
    for (int i = 0; i < n; i++) {
        const uint32_t o = d[i];
        if (!have || o != was) { was = now = o; blend(&now, c, 255); have = 1; }
        d[i] = now;
    }
}
static void box(uint32_t *px, int x, int y, int w, int h, uint32_t c) { for (int k = y; k < y + h; k++) run(px + (size_t)k * TG_UI_W + x, w, c); }
/* ---- the logo (assets/logo_*.rgba, brand/gen_brand.py) ---- */
typedef struct { int w, h; uint32_t *px; } pic;
static pic TYPE, TYPE_S;                                             /* the logotype for the start; the same, small */
static void pic_load(pic *p, const char *dir, const char *name) {
    char path[300]; unsigned char h[12];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    FILE *f = fopen(path, "rb");
    if (p->px || !f) { if (f) fclose(f); return; }
    if (fread(h, 1, 12, f) == 12 && !memcmp(h, "NC02", 4)) {
        const int w = h[4] | h[5] << 8 | h[6] << 16, n = h[8] | h[9] << 8 | h[10] << 16;
        uint32_t *px = w > 0 && n > 0 && w <= TG_UI_W && n <= TG_UI_H ? malloc((size_t)w * (size_t)n * 4) : NULL;
        unsigned char r[5]; int k = 0;                              /* runs: count, RGBA */
        while (px && k < w * n && fread(r, 1, 5, f) == 5 && r[0] && k + r[0] <= w * n) for (int i = 0; i < r[0]; i++) px[k++] = (uint32_t)r[4] << 24 | (uint32_t)r[1] << 16 | (uint32_t)r[2] << 8 | r[3];
        if (px && k == w * n) *p = (pic){ w, n, px }; else free(px);
    }
    fclose(f);
}
void av_brand_load(const char *dir) { pic_load(&TYPE, dir, "logo_type.rgba"); pic_load(&TYPE_S, dir, "logo_type_small.rgba"); }
/* columns before `upto` (soft over SOFT_W of them) */
#define SOFT_W 90
static void pic_draw(uint32_t *px, const pic *p, int x, int y, int alpha, int upto) {
    for (int k = 0; p->px && k < p->h; k++) for (int i = 0; i < p->w && i < upto; i++) {
        const uint32_t c = p->px[(size_t)k * (size_t)p->w + (size_t)i];
        if (c >> 24) blend(px + (size_t)(y + k) * TG_UI_W + x + i, c, upto - i < SOFT_W ? alpha * (upto - i) / SOFT_W : alpha);
    }
}
typedef struct { float x, y; } pt;
static void poly(uint32_t *px, const pt *p, int n, uint32_t c) {
    static float cov[TG_UI_W + 2];
    float y0 = 1e9f, y1 = -1e9f;
    for (int i = 0; i < n; i++) { if (p[i].y < y0) y0 = p[i].y; if (p[i].y > y1) y1 = p[i].y; }
    for (int y = y0 < 0 ? 0 : (int)y0; y < TG_UI_H && (float)y < y1; y++) {
        int lo = TG_UI_W, hi = -1;
        for (int s = 0; s < 4; s++) {
            const float yy = (float)y + 0.125f + 0.25f * (float)s;
            float x[12]; int k = 0;
            for (int i = 0; i < n && k < 12; i++) {
                const pt a = p[i], b = p[(i + 1) % n];
                if ((a.y <= yy) != (b.y <= yy)) x[k++] = a.x + (yy - a.y) * (b.x - a.x) / (b.y - a.y);
            }
            for (int i = 1; i < k; i++) for (int j = i; j && x[j] < x[j - 1]; j--) { const float t = x[j]; x[j] = x[j - 1]; x[j - 1] = t; }
            for (int i = 0; i + 1 < k; i += 2) {
                const float l = x[i] < 0 ? 0 : x[i], r = x[i + 1] > TG_UI_W ? TG_UI_W : x[i + 1];
                if (r <= l) continue;
                const int li = (int)l, ri = (int)r;
                if (li < lo) lo = li;
                if (ri > hi) hi = ri;
                if (li == ri) cov[li] += 0.25f * (r - l);
                else { cov[li] += 0.25f * ((float)(li + 1) - l); cov[ri] += 0.25f * (r - (float)ri); for (int q = li + 1; q < ri; q++) cov[q] += 0.25f; }
            }
        }
        if (hi >= TG_UI_W) hi = TG_UI_W - 1;
        uint32_t *row = px + (size_t)y * TG_UI_W;
        for (int q = lo; q <= hi;) {
            int e = q;
            while (e <= hi && cov[e] >= 0.9999f) cov[e++] = 0;
            if (e > q) { run(row + q, e - q, c); q = e; continue; }
            blend(row + q, c, (int)(cov[q] * 255.0f + 0.5f));
            cov[q++] = 0;
        }
        cov[TG_UI_W] = cov[TG_UI_W + 1] = 0;
    }
}
static void stroke(uint32_t *px, float x0, float y0, float x1, float y1, float w, uint32_t c) {
    const float dx = x1 - x0, dy = y1 - y0, l = sqrtf(dx * dx + dy * dy);
    if (l <= 0) return;
    const float nx = -dy / l * w / 2, ny = dx / l * w / 2;
    const pt q[4] = { { x0 + nx, y0 + ny }, { x1 + nx, y1 + ny }, { x1 - nx, y1 - ny }, { x0 - nx, y0 - ny } };
    poly(px, q, 4, c);
}
static void path(uint32_t *px, const pt *p, int n, int closed, float w, uint32_t c) {
    for (int i = 0; i + !closed < n; i++) stroke(px, p[i].x, p[i].y, p[(i + 1) % n].x, p[(i + 1) % n].y, w, c);
}
void av_clear(tg_ui *ui, int x, int y, int w, int h) {
    uint32_t *px = tg_ui_pixels(ui);
    for (int k = y; k < y + h; k++) memset(px + (size_t)k * TG_UI_W + x, 0, (size_t)w * 4);
}
/* text over a picture: with a dark edge */
static int label(tg_ui *ui, int font, int x, int y, const char *s, uint32_t c) {
    const uint32_t dark = (c >> 24) * 0xb0u / 255u << 24 | 0x0a0414u;
    tg_ui_text(ui, font, x + 2, y + 2, s, dark);
    tg_ui_text(ui, font, x - 1, y + 1, s, dark);
    return tg_ui_text(ui, font, x, y, s, c);
}
static void centred(tg_ui *ui, int font, int x, int w, int y, const char *s, uint32_t c) { tg_ui_text(ui, font, x + (w - tg_ui_text_width(ui, font, s)) / 2, y, s, c); }
static void chevron(uint32_t *px, float x, float y, int up, uint32_t c) {
    const float d = up ? -7.0f : 7.0f;
    stroke(px, x - 11, y - d / 2, x, y + d / 2 + (up ? -0.5f : 0.5f), 4, c);
    stroke(px, x + 11, y - d / 2, x, y + d / 2 + (up ? -0.5f : 0.5f), 4, c);
}
static void bars(tg_ui *ui, int x, int y, int n, uint32_t c) {      /* four, 44 wide, 40 high */
    for (int i = 0; i < 4; i++) {
        const int h = 13 + 9 * i;
        tg_ui_rect(ui, x + 12 * i, y + 40 - h, 9, h, 2, i < n ? c : 0x66b8a8d8u);
    }
}

/* ---- the feed row ---- */
static int cells(int mv) { int n = (mv + 4349) / 4350; return n < 1 ? 1 : n; }
/* A VTX on a 5 V supply or a USB plug reads 4.4 to 5.9 V: as two cells that would be under 3 V each, an empty battery (live 2026-12-29: 5.7 V, warned all the time). It is one only if it had more before */
static int low_battery(const av_live *l, const av_config *c) {
    const int n = cells(l->mv);
    return l->tel && c->lowbat && l->mv > 2500 && l->mv < n * c->lowbat * 10 && (l->mv >= n * 3000 || l->mv_top >= n * 3000);
}

static int chan(const av_live *l) { const int c = l->hunt ? l->hunt - 1 : l->channel; return c >= 0 && c < AV_CHANNELS ? c : MLC_CHP; }   /* the one we are on */

static const char *mode_name(int size, int fps, char *o, size_t n);
/* the channels on which the VTX has 40 MHz; what a choice comes to on this channel; and what is asked for right now, Mbit/s */
static int wide_here(const av_live *l) { return mlc_wide(chan(l), l->fcc); }
static int rate_of(const av_live *l, int q) { return q >= 3 ? wide_here(l) ? 50 : 24 : 8 * (q + 1); }
static int rate_now(const av_live *l, const av_config *c) { return !l->mod ? rate_of(l, c->quality) : l->wide == 1 ? l->mod == 6 ? 50 : l->mod == 4 ? 33 : 16 : 4 * l->mod; }
static int av_records(const av_live *l) { return l->rec_vtx || l->rec_gog || (l->tel && l->rec == 1); }
const char *av_status(const av_live *l, const av_config *c, uint32_t *tone, char *buf, size_t n) {
    static const char *const bind[] = { "", "Press the bind button", "Binding: VTX found", "Binding: pairing", "Binding: VTX restarts", "Binding: linking", "Bound", "Bind failed" };
    *tone = AMBER;
    if (l->hunt) return "Looking for the VTX";
    if (l->scanning) return "Scanning channels";
    if (l->bind == AV_BIND_LINK && l->fresh) { *tone = GREEN; return "Bound"; }
    if (l->bind >= AV_BIND_WAIT && l->bind < AV_BIND_OK) return bind[l->bind];
    if (l->two) { *tone = RED; return "Two VTXs on: switch one off"; }
    if (l->lost) { *tone = RED; snprintf(buf, n, "SIGNAL LOST  %d s", l->lost - 1); return buf; }
    if (l->heat == MLH_LAND) { *tone = RED; snprintf(buf, n, "Radio %d\xc2\xb0""C: land now", l->hot); return buf; }
    if (l->say[0]) { *tone = l->say_tone; return l->say; }
    if (!strcmp(l->link, "off")) return "Receiver starting";
    if (l->wide == 3) return c->quality >= 3 && wide_here(l) ? "Changing to 50 Mbps" : "Changing to 24 Mbps";
    if (!strcmp(l->link, "link")) return "Linking";
    if (strcmp(l->link, "video")) { *tone = ORANGE; return l->saved[0] ? "Searching VTX" : "No VTX bound yet"; }
    if (l->to_size) {
        char nm[24]; const char *t = mode_name(l->to_size, l->to_fps, nm, sizeof nm);
        if (l->hold > 0) snprintf(buf, n, "%s in %d s", t, l->hold); else snprintf(buf, n, "Changing to %s", t);
        return buf;
    }
    if (l->heat == MLH_HOT) { *tone = RED; snprintf(buf, n, "Radio hot %d\xc2\xb0""C", l->hot); return buf; }
    if (l->tel && l->temp >= 90) { *tone = RED; snprintf(buf, n, "VTX Overheating %d\xc2\xb0""C", l->temp); return buf; }
    if (low_battery(l, c)) { *tone = RED; snprintf(buf, n, "VTX Low Battery %.1fV", l->mv / 1000.0); return buf; }
    if (c->weak && l->bars <= 1) { *tone = RED; return "Weak Signal"; }
    if (av_records(l)) { *tone = l->tel && l->armed ? GREEN : WHITE; snprintf(buf, n, "REC  %d:%02d", l->rec_s / 60, l->rec_s % 60); return buf; }
    if (l->tel && l->armed) { *tone = GREEN; return "Armed"; }
    if (l->tel && l->standby) { *tone = AMBER; return "Standby Mode, low RF power"; }
    *tone = GREEN;
    return "Connected";
}

static void icon_goggles(uint32_t *px, float x, float y, uint32_t c) {
    const pt o[8] = { { x + 6, y }, { x + 50, y }, { x + 56, y + 8 }, { x + 56, y + 26 }, { x + 49, y + 34 }, { x + 7, y + 34 }, { x, y + 26 }, { x, y + 8 } };
    path(px, o, 8, 1, 4, c);
    const pt g[4] = { { x + 11, y + 10 }, { x + 45, y + 10 }, { x + 41, y + 21 }, { x + 15, y + 21 } };
    poly(px, g, 4, c);
}
static void icon_drone(uint32_t *px, float x, float y, uint32_t c) {
    stroke(px, x + 9, y + 6, x + 41, y + 28, 5, c); stroke(px, x + 41, y + 6, x + 9, y + 28, 5, c);
    for (int k = 0; k < 4; k++) { const float cx = x + (k & 1 ? 41.0f : 9.0f), cy = y + (k & 2 ? 28.0f : 6.0f); stroke(px, cx - 10, cy, cx + 10, cy, 4, c); }
    const pt b[4] = { { x + 18, y + 11 }, { x + 32, y + 11 }, { x + 32, y + 23 }, { x + 18, y + 23 } };
    poly(px, b, 4, c);
}
/* "12.3" big, "Mbps" small; returns where it ends */
static int reading(tg_ui *ui, int x, int y, const char *v, const char *unit, uint32_t c) {
    const int wide = tg_ui_text_width(ui, TG_FONT_STRONG, "0");         /* every figure takes the same room: the unit stays where it is while the value changes */
    int figures = 1;
    for (const char *t = v; *t; t++) figures &= (*t >= '0' && *t <= '9') || *t == '.';
    if (!figures) x += label(ui, TG_FONT_STRONG, x, y, v, c);
    else for (; *v; v++) {
        const char one[2] = { *v, 0 };
        const int w = tg_ui_text_width(ui, TG_FONT_STRONG, one), room = *v == '.' ? w : wide;
        (void)label(ui, TG_FONT_STRONG, x + (room - w) / 2, y, one, c);
        x += room;
    }
    return x + 6 + label(ui, TG_FONT_SMALL, x + 6, y + 8, unit, c == WHITE ? SOFT : c);
}

int av_feed_where(const av_live *l, const av_config *c) {
    if (!c->osd || !l->osd) return AV_FEED_USUAL;
    return l->osd_low && !l->osd_top ? AV_FEED_TOP : AV_FEED_LOW;
}
void av_feed(tg_ui *ui, const av_live *l, const av_config *c) { av_feed_at(ui, l, c, AV_FEED_USUAL); }
/* does the OSD write between x0 and x1? */
static int taken(unsigned long long columns, int x0, int x1) {
    for (int i = (x0 - 6) / 36; i <= (x1 - 6) / 36 && i < 53; i++) if (columns >> i & 1) return 1;
    return 0;
}
void av_feed_at(tg_ui *ui, const av_live *l, const av_config *c, int where) {
    uint32_t *px = tg_ui_pixels(ui);
    const unsigned long long cols = where == AV_FEED_LOW ? l->osd_low : 0;
    const int y = where == AV_FEED_TOP ? 7 : where == AV_FEED_LOW ? AV_FEED_Y + 58 : AV_FEED_Y + 40, video = !strcmp(l->link, "video");
    char s[80];
    /* a soft dark foot, so that it can be read over a bright picture */
    if (where == AV_FEED_USUAL) for (int k = 0; k < AV_FEED_H; k++) {
        const uint32_t a = (uint32_t)(130 * k / AV_FEED_H);
        run(px + (size_t)(AV_FEED_Y + k) * TG_UI_W, TG_UI_W, a << 24 | 0x0c0418u);
    } else if (!cols) for (int k = 0; k < 54; k++) {                    /* the OSD's one row, darkest at the edge of the picture */
        const uint32_t a = (uint32_t)(130 * k / 54);
        run(px + (size_t)(where == AV_FEED_TOP ? 53 - k : TG_UI_H - 54 + k) * TG_UI_W, TG_UI_W, a << 24 | 0x0c0418u);
    }
    int x = 120;
    /* the goggles' battery */
    const uint32_t gc = l->battery >= 0 && l->battery <= 15 && !l->charging ? RED : WHITE;
    const int bat = !taken(cols, x, x + 145);
    if (bat) icon_goggles(px, (float)x, (float)y + 2, gc == RED ? RED : ORANGE);
    if (l->battery >= 0) snprintf(s, sizeof s, "%d", l->battery); else snprintf(s, sizeof s, "--");
    if (bat) (void)reading(ui, x + 68, y - 1, s, "%", gc);
    /* the VTX's supply */
    x = 302;
    const int lowb = low_battery(l, c);
    const int vtx = !taken(cols, x, x + 145);
    if (vtx) icon_drone(px, (float)x, (float)y + 2, l->tel ? lowb ? RED : ORANGE : OFF);
    if (l->tel) snprintf(s, sizeof s, "%.1f", l->mv / 1000.0); else snprintf(s, sizeof s, "--");
    if (vtx) (void)reading(ui, x + 62, y - 1, s, "V", l->tel ? lowb ? RED : WHITE : OFF);
    x = 474;
    if (video) snprintf(s, sizeof s, "%.1f", l->kbps / 1000.0); else snprintf(s, sizeof s, "--");
    if (!taken(cols, x, x + 150)) (void)reading(ui, x, y - 1, s, "Mbps", video ? WHITE : OFF);
    x = 642;
    if (video && l->ms >= 0) snprintf(s, sizeof s, "%d", l->ms); else snprintf(s, sizeof s, "--");
    if (!taken(cols, x, x + 90)) (void)reading(ui, x, y - 1, s, "ms", video && l->ms >= 0 ? WHITE : OFF);
    /* the status, in the middle */
    uint32_t tone;
    char buf[64];
    const char *st = av_status(l, c, &tone, buf, sizeof buf);
    int w = tg_ui_text_width(ui, TG_FONT_SMALL, st) + 64;
    if (w < 300) w = 300;
    const float x0 = 960 - w / 2.0f, x1 = 960 + w / 2.0f, y0 = (float)y - 6, y1 = (float)y + 44;
    if (!taken(cols, (int)x0, (int)x1)) {
        const pt box[4] = { { x0 + 14, y0 }, { x1 - 14, y0 }, { x1, y1 }, { x0, y1 } };
        poly(px, box, 4, 0xb0200e38u);
        path(px, box, 4, 1, 2.5f, (tone & 0xffffffu) | 0xc0000000u);
        centred(ui, TG_FONT_SMALL, (int)x0, w, y + 4, st, tone);
        if (av_records(l)) tg_ui_rect(ui, (int)x0 + 26, y + 10, 18, 18, 9, RED);      /* whatever the words say */
    }
    /* how far, the channel, the signal */
    if (c->ranging && !taken(cols, 1255, 1345)) {
        if (video && l->dist >= 0) snprintf(s, sizeof s, "%d", l->dist); else snprintf(s, sizeof s, "--");
        (void)reading(ui, 1255, y - 1, s, "m", video && l->dist >= 0 ? WHITE : OFF);
    }
    const int ch = chan(l);
    snprintf(s, sizeof s, "%d", ml_channels[ch].mhz);
    if (!taken(cols, 1430, 1560)) (void)reading(ui, 1430, y - 1, ch_name(l, ch), s, WHITE);
    const int n = video ? l->bars : 0;
    const int sig = !taken(cols, 1610, 1765);
    if (sig) bars(ui, 1610, y - 1, n, n >= 3 ? GREEN : n == 2 ? AMBER : RED);
    if (video) snprintf(s, sizeof s, "%d", l->ok); else snprintf(s, sizeof s, "--");
    if (sig) (void)reading(ui, 1672, y - 1, s, "%", video ? n >= 3 ? WHITE : n == 2 ? AMBER : RED : OFF);
    if (c->debug && where == AV_FEED_USUAL) {
        if (l->tel) snprintf(s, sizeof s, "%d fps   level %d dB   SNR %d dB   VTX %d\xc2\xb0""C", l->fps, l->level, l->snr, l->temp);
        else snprintf(s, sizeof s, "%d fps   level %d dB", l->fps, l->level);
        if (l->rad) snprintf(s + strlen(s), sizeof s - strlen(s), "   Radio %d\xc2\xb0""C", l->hot);
        label(ui, TG_FONT_SMALL, 960 - tg_ui_text_width(ui, TG_FONT_SMALL, s) / 2, AV_FEED_Y + 2, s, SOFT);
    }
}

void av_hello(tg_ui *ui, int x, int y, int w, int h, int alpha, const char *text) {
    const uint32_t a = (uint32_t)(alpha < 0 ? 0 : alpha > 255 ? 255 : alpha);
    av_clear(ui, x, y, w, h);
    if (!a) return;
    const pt p[4] = { { (float)x + 40, (float)y + 6 }, { (float)(x + w) - 40, (float)y + 6 }, { (float)(x + w) - 6, (float)(y + h) - 6 }, { (float)x + 6, (float)(y + h) - 6 } };
    poly(tg_ui_pixels(ui), p, 4, a * 0xd0u / 255u << 24 | 0x2a1448u);
    path(tg_ui_pixels(ui), p, 4, 1, 4, a << 24 | (ORANGE & 0xffffffu));
    const int font = tg_ui_text_width(ui, TG_FONT_TITLE, text) < w - 100 ? TG_FONT_TITLE : TG_FONT_BODY;
    centred(ui, font, x, w, y + (h - tg_ui_line_height(ui, font)) / 2, text, a << 24 | 0xffffffu);
}

/* ---- values ---- */
void av_warning(tg_ui *ui, int x, int y, int w, int h, const char *title, const char *text, int lit) {
    const pt p[4] = { { (float)x + 50, (float)y + 6 }, { (float)(x + w) - 50, (float)y + 6 }, { (float)(x + w) - 6, (float)(y + h) - 6 }, { (float)x + 6, (float)(y + h) - 6 } };
    av_clear(ui, x, y, w, h);
    poly(tg_ui_pixels(ui), p, 4, lit ? 0xe0a01018u : 0xe0600810u);
    path(tg_ui_pixels(ui), p, 4, 1, 6, lit ? 0xffffffffu : RED);
    centred(ui, TG_FONT_TITLE, x, w, y + 34, title, WHITE);
    centred(ui, TG_FONT_BODY, x, w, y + 112, text, WHITE);
}

static int find(int s, int v) { for (int i = 0; i < SET[s].n; i++) if (SET[s].o[i].v == v) return i; return -1; }
/* which option is in force: -1 not known */
static int set_at(const av_menu *m, const av_live *l, int s) {
    if (m->big_id && (s == AVS_SIZE || s == AVS_FPS)) return find(s, s == AVS_SIZE ? m->big_size : m->big_fps);      /* on its way: that is what was chosen */
    if (s == AVS_SIZE && l->size) return find(s, l->size);           /* these two are seen in the picture */
    if (s == AVS_FPS && l->cam) return find(s, l->cam);
    if (s == AVS_STANDBY && l->tel && l->standby) return 1;          /* and this in the VTX's report, while it stands by */
    if (m->goal[s]) return m->goal[s] - 1;                           /* being sent */
    if (m->sent_id && m->sent_what == s) return find(s, m->sent_value);
    return m->known[s] ? find(s, m->value[s]) : -1;
}
static void value_text(const av_menu *m, const av_live *l, const av_config *c, const cell *k, int at, char *out, size_t n) {
    out[0] = 0;
    (void)c;
    if (k->kind == K_SET) snprintf(out, n, "%s", at < 0 ? "\xe2\x80\x94" : SET[k->arg].o[at].s);
    else if (k->kind == K_CFG) snprintf(out, n, "%s", CFG[k->arg].shown[at < 0 ? 0 : at]);
    if (k->kind == K_REC) snprintf(out, n, "%s", av_records(l) ? "Stop" : "Start");
    if (k->kind == K_CARD && l->tel && (l->rec == 0 || l->rec == 1)) snprintf(out, n, "%d.%d GB", l->room / 10, l->room % 10);      /* (free, as the VRX has it) */
    else if (k->kind == K_CARD) snprintf(out, n, "%s", l->tel && l->rec == 2 ? "No SD" : "\xe2\x80\x94");
    if (k->kind == K_CFG && k->arg == C_QUALITY && at == 3 && !wide_here(l)) snprintf(out, n, "50 (here 24)");
}
static int value_at(const av_menu *m, const av_live *l, const av_config *c, const cell *k) { return k->kind == K_SET ? set_at(m, l, k->arg) : k->kind == K_CFG ? cfg_at(c, k->arg) : -1; }
static int value_n(const av_live *l, const cell *k) { return k->kind == K_SET ? k->arg == AVS_POWER && !l->fcc ? 1 : SET[k->arg].n : k->kind == K_CFG ? CFG[k->arg].n : 0; }

/* What this VTX records (ml_rec.h): by its kind and by the rate its camera runs at */
_Static_assert(MLC_RECS == 8, "the options of AVS_RECSIZE are mlc_rec[]");
static int type_of(const av_menu *m) { return m->known[AVS_TYPE] ? m->value[AVS_TYPE] : MLT_UNKNOWN; }
static int may(const av_menu *m, const av_live *l, const cell *k, int at) { return k->kind != K_SET || k->arg != AVS_RECSIZE || mlt_records(type_of(m), at, l->cam); }
/* the next option that may be chosen, from `at` on */
static int next_may(const av_menu *m, const av_live *l, const cell *k, int at, int by, int n) { for (int i = 0; i < n && !may(m, l, k, at); i++) at = (at + by + n) % n; return at; }

static void values_path(const av_menu *m, const av_host *h, char *out, size_t n) { snprintf(out, n, "%s/vtx-%s.conf", h->data_dir ? h->data_dir : ".", m->vtx); }
static void values_load(av_menu *m, const av_host *h) {
    char p[300], s[80];
    memset(m->known, 0, sizeof m->known);
    values_path(m, h, p, sizeof p);
    FILE *f = fopen(p, "re");
    while (f && fgets(s, sizeof s, f)) {
        char *e = strchr(s, '=');
        if (!e) continue;
        *e = 0;
        const int v = atoi(e + 1);
        for (int i = 0; i < AVS_COUNT; i++) if (!strcmp(SET[i].key, s) && find(i, v) >= 0) { m->value[i] = v; m->known[i] = 1; }
    }
    if (f) fclose(f);
}
static void values_save(const av_menu *m, const av_host *h) {
    char p[300], t[310];
    if (!m->vtx[0]) return;
    values_path(m, h, p, sizeof p);
    snprintf(t, sizeof t, "%s.new", p);
    FILE *f = fopen(t, "we");
    if (!f) return;
    for (int i = 0; i < AVS_COUNT; i++) if (m->known[i]) fprintf(f, "%s=%d\n", SET[i].key, m->value[i]);
    if (fclose(f) == 0) (void)rename(t, p); else (void)remove(t);
}

/* ---- the menu's own state ---- */
static void note(av_menu *m, const char *s, uint32_t tone, int64_t until) { snprintf(m->note, sizeof m->note, "%s", s); m->note_tone = tone; m->note_until = until; }

/* a size and rate by the name of their mode */
static const char *mode_name(int size, int fps, char *o, size_t n) {
    for (int i = 0; i < MODES; i++) if (MODE[i].size && MODE[i].size == size && MODE[i].fps == fps) return MODE[i].name;
    snprintf(o, n, "%dp %d fps", size, fps);
    return o;
}
/* the mode chosen, also while the VTX does not have it yet */
static int mode_now(const av_menu *m, const av_live *l) {
    if (!m->big_id) return mode_at(l);
    for (int i = 0; i < MODES; i++) if (MODE[i].size && MODE[i].size == m->big_size && MODE[i].fps == m->big_fps) return i;
    return -1;
}

/* Camera settings are tried on the picture while they are being chosen (2026-12-29): the VTX is sent a value once the choice has rested on it for TRY_MS
 * (it stores each one, so not every step), a press keeps it, Back sends the one from before. */
#define TRY_MS 250
static int tried(int s) { return s == AVS_SCENE || s == AVS_EV || s == AVS_SAT || s == AVS_SHARP || s == AVS_WB || s == AVS_DNR3 || s == AVS_DNR2 || s == AVS_SHUTTER || s == AVS_ISO; }
static int tried_cell(const cell *k) { return k && k->kind == K_SET && tried(k->arg); }
static int trying(const av_menu *m, int s);
static void try_begin(av_menu *m, const cell *k, int at) { if (tried_cell(k)) m->orig = at; }
static void try_pick(av_menu *m, const av_live *l, const cell *k, int64_t now) {
    if (!tried_cell(k) || strcmp(l->link, "video")) return;
    m->goal[k->arg] = m->pick + 1; m->due[k->arg] = now + TRY_MS;
}
static void try_undo(av_menu *m, const cell *k, int64_t now) {
    if (!tried_cell(k)) return;
    const int s = k->arg, sent = m->sent_id && m->sent_what == s;
    m->goal[s] = 0;
    if (m->orig >= 0) { if (sent || !m->known[s] || m->value[s] != SET[s].o[m->orig].v) { m->goal[s] = m->orig + 1; m->due[s] = now; note(m, "Back to what it was", SOFT, now + 3000); } }
    else if (sent || m->known[s]) note(m, "Stays as shown: the value before is not known", AMBER, now + 5000);
}
static int send_order(av_menu *m, const av_host *h, int s, int at, int64_t now) {
    char o[64];
    if (s == AVS_RECSIZE) snprintf(o, sizeof o, "recsize %d %d", SET[s].o[at].v / 1000, SET[s].o[at].v % 1000);
    else snprintf(o, sizeof o, SET[s].order, SET[s].o[at].v);
    const int id = h->order(o);
    if (id <= 0) { note(m, "The receiver is not running", RED, now + 4000); return 0; }
    m->sent_id = id; m->sent_what = s; m->sent_value = SET[s].o[at].v; m->sent_at = now;
    if (s == AVS_RECSIZE || s == AVS_EIS) m->still = now + 12000;
    return 1;
}
/* what is due now, one order at a time */
static int try_step(av_menu *m, const av_host *h, const av_live *l, int64_t now) {
    if (m->sent_id) return 0;
    for (int s = 0; s < AVS_COUNT; s++) if (m->goal[s] && now >= m->due[s]) {
        const int at = m->goal[s] - 1;
        if (strcmp(l->link, "video") || (m->known[s] && m->value[s] == SET[s].o[at].v)) { m->goal[s] = 0; continue; }
        if (!send_order(m, h, s, at, now)) { m->goal[s] = 0; continue; }
        return 1;
    }
    return 0;
}
void av_init(av_menu *m) { memset(m, 0, sizeof *m); m->page = P_SETTINGS; }
void av_open(av_menu *m, int quick) {
    m->quick = quick; m->edit = 0; m->ask = ASK_NONE; m->scroll = 0; m->bind_ran = 0; m->bound_at = 0;
    if (!quick && (m->page != P_CHANNEL || m->row > 3)) { m->page = P_CHANNEL; m->row = m->col = 0; }
    if (!m->sent_id && !m->big_id) m->note[0] = 0;
}

int av_track(av_menu *m, const av_host *h, const av_live *l, int64_t now) {
    int changed = 0;
    if (l->vtx[0] && strcmp(l->vtx, m->vtx)) { snprintf(m->vtx, sizeof m->vtx, "%s", l->vtx); values_load(m, h); m->low = 0; m->low_at = 0; changed = 1; }
    if (m->sent_id && l->cmd_id == m->sent_id && l->cmd_state != AV_SENDING) {
        if (l->cmd_state == AV_DONE) {
            m->value[m->sent_what] = m->sent_value; m->known[m->sent_what] = 1;
            const int quiet = m->low == 1 && m->sent_what == AVS_POWER;      /* (the 25 mW nobody pressed for) */
            if (m->sent_what == AVS_POWER && m->sent_value == 10) m->low = 2;
            values_save(m, h);
            if (quiet) { }
            else if (trying(m, m->sent_what)) note(m, "Press to keep it, Back to undo", ORANGE_HI, now + 10000);
            else note(m, "Done", GREEN, now + 3000);
        } else { note(m, l->cmd_state == AV_NO_ANSWER ? "No answer from the VTX" : "Not possible now", RED, now + 5000); m->goal[m->sent_what] = 0; }
        m->sent_id = 0;
        changed = 1;
    }
    if (m->low == 1 && !m->sent_id) { m->low = 0; m->low_at = now + 10000; }     /* not answered: again */
    if (m->sent_id && now - m->sent_at > (m->sent_what == AVS_RECSIZE ? 30000 : 9000)) {      /* (a size waits up to 20 s for the one before) */
        note(m, "No answer from the VTX", RED, now + 5000); m->goal[m->sent_what] = 0; m->sent_id = 0; changed = 1; }   /* (the receiver started again meanwhile) */
    /* without FCC the VTX may still have the power an earlier setting or another receiver gave it, and it keeps that: 25 mW is sent once to each, four seconds after its picture came. Not in the air */
    if (l->fcc) m->low = 0, m->low_at = 0;
    else if (strcmp(l->link, "video") || !l->vtx[0]) { if (m->low != 2) m->low_at = 0; }
    else if (!m->low_at) m->low_at = now + 4000;
    else if (!m->low && now >= m->low_at && !m->sent_id && !m->big_id && l->tel && !l->armed && !m->edit && send_order(m, h, AVS_POWER, 0, now)) m->low = 1;
    changed |= try_step(m, h, l, now);
    /* a size or rate: the VTX sets its camera up anew, and takes the next one 20 s after the last (the receiver waits with it) */
    if (m->big_id) {
        const int there = !strcmp(l->link, "video") && l->size == m->big_size && l->cam == m->big_fps, mine = l->cmd_id == m->big_id && l->cmd_state != AV_SENDING;
        if (there || (mine && l->cmd_state == AV_DONE)) { note(m, "Done", GREEN, now + 3000); m->big_id = 0; changed = 1; }
        else if (mine && l->cmd_state == AV_NO_ANSWER && !m->big_late) { m->big_late = now; note(m, "Waiting for the picture", AMBER, now + 8000); changed = 1; }   /* (seen live: done all the same) */
        else if ((mine && l->cmd_state != AV_NO_ANSWER) || (m->big_late && now - m->big_late > 8000) || now - m->big_at > 40000) {
            note(m, mine && l->cmd_state != AV_NO_ANSWER ? "Not possible now" : "No answer from the VTX", RED, now + 5000); m->big_id = m->mode_q = 0; changed = 1;
        }
        else if (l->hold > 0) {
            char s[64];
            char nm[24];
            snprintf(s, sizeof s, "%s in %d s: the VTX needs a pause", mode_name(m->big_size, m->big_fps, nm, sizeof nm), l->hold);
            if (strcmp(s, m->note)) changed = 1;
            note(m, s, AMBER, now + 2500);
        }
    }
    /* a mode's bitrate, once the picture has the mode's size and rate (only then the VTX has all it needs to go on) */
    if (m->mode_q && !m->big_id) {
        if (!strcmp(l->link, "video") && l->size == m->big_size && l->cam == m->big_fps) {
            const int q = m->mode_q - 1;
            m->mode_q = 0; changed = 1;                     /* (first: while it is set the session sends no other bitrate) */
            h->config(CFG[C_QUALITY].key, CFG[C_QUALITY].stored[q], 0);
        } else if (now - m->big_at > 60000) m->mode_q = 0;
    }
    /* what the picture shows is what the VTX has: kept, the next start opens the decoder for it */
    if (m->vtx[0] && !strcmp(l->vtx, m->vtx) && !strcmp(l->link, "video") && !m->big_id) {
        const int v[2] = { l->size, l->cam }, k[2] = { AVS_SIZE, AVS_FPS };
        int other = 0;
        for (int i = 0; i < 2; i++) if (v[i] && find(k[i], v[i]) >= 0 && (!m->known[k[i]] || m->value[k[i]] != v[i])) { m->value[k[i]] = v[i]; m->known[k[i]] = 1; other = 1; }
        if (other) values_save(m, h);
    }
    if (m->was_hunt && !l->hunt && l->hunted) {
        char s[64];
        snprintf(s, sizeof s, l->hunted == 1 ? "VTX found on %s" : "No VTX answered: calling on %s", ch_name(l, chan(l)));
        note(m, s, l->hunted == 1 ? GREEN : RED, now + (l->hunted == 1 ? 5000 : 9000));
    }
    if (m->was_hunt != l->hunt) { m->was_hunt = l->hunt; changed = 1; }
    if (m->note[0] && m->note_until && now > m->note_until) { m->note[0] = 0; changed = 1; }
    return changed;
}

/* the picture stops for these: not while the VTX says it is armed */
static int flying(av_menu *m, const av_live *l, int64_t now) {
    if (!(l->tel && l->armed && !strcmp(l->link, "video"))) return 0;
    note(m, "Not while armed", RED, now + 4000);
    return 1;
}
/* size and rate: one order for both; a later one takes the place of one that still waits */
static int send_big(av_menu *m, const av_host *h, const av_live *l, int hh, int f, int64_t now) {
    char o[64];
    if (m->big_id && m->big_size == hh && m->big_fps == f) {            /* chosen already, on its way */
        if (l->hold > 0) { char nm[24]; snprintf(o, sizeof o, "%s in %d s: the VTX needs a pause", mode_name(hh, f, nm, sizeof nm), l->hold); note(m, o, AMBER, now + 2500); }
        else note(m, "Still sending", AMBER, now + 3000);
        return 0;
    }
    if (m->big_id && !l->hold) { note(m, "Still sending", AMBER, now + 3000); return 0; }
    snprintf(o, sizeof o, "size %d %d %d", hh == 720 ? 1280 : 1920, hh, f);
    const int big = h->order(o);
    if (big <= 0) { note(m, "The receiver is not running", RED, now + 4000); return 0; }
    m->big_id = big; m->big_size = hh; m->big_fps = f; m->big_at = now; m->big_late = 0; m->mode_q = 0;
    note(m, "Sending\xe2\x80\xa6", AMBER, now + 8000);
    return 1;
}
static void send_mode(av_menu *m, const av_host *h, const av_live *l, const av_config *c, int at, int64_t now) {
    const int q = MODE[at].quality, other = q != c->quality || (q == 3 && l->wide == 2);      /* (40 MHz did not hold: asked for again) */
    if (!MODE[at].size) { note(m, "This VTX has no race mode", RED, now + 4000); return; }
    if (strcmp(l->link, "video")) { note(m, "No VTX connected", RED, now + 4000); return; }
    if (flying(m, l, now)) return;
    if (!m->big_id && MODE[at].size == l->size && MODE[at].fps == l->cam) {
        if (other) h->config(CFG[C_QUALITY].key, CFG[C_QUALITY].stored[q], 0);
        if (other && q == 3 && !wide_here(l)) note(m, "This channel has 24 Mbps: 50 on others", AMBER, now + 5000);
        else note(m, other ? "Done" : "The camera is set to this", other ? GREEN : SOFT, now + 2500);
        return;
    }
    if (send_big(m, h, l, MODE[at].size, MODE[at].fps, now) && other) m->mode_q = q + 1;
}
static void send_set(av_menu *m, const av_host *h, const av_live *l, int s, int at, int64_t now) {
    const int v = SET[s].o[at].v;
    if (s == AVS_TYPE) {                        /* kept here, with the VTX's number: it cannot be read from the VTX yet */
        if (!m->vtx[0]) { note(m, "No VTX connected", RED, now + 4000); return; }
        m->value[s] = v; m->known[s] = 1; values_save(m, h);
        note(m, v == MLT_MOONLIGHT ? "Done" : v ? "Done. Recording is not tested on this one yet" : "Then only 1080P60 and 720P60", v == MLT_MOONLIGHT ? GREEN : AMBER, now + 6000);
        return;
    }
    if (s == AVS_POWER && !mlc_power_ok(v, l->fcc)) { note(m, "More than 25 mW needs FCC Mode", RED, now + 4000); return; }
    if (strcmp(l->link, "video")) { note(m, "No VTX connected", RED, now + 4000); return; }
    if (s == AVS_SIZE || s == AVS_FPS) {        /* as in the stock menus: 1080p has the standard frame rate, the high one 720p; back from there it is 1080p again */
        int hh = s == AVS_SIZE ? v : m->big_id ? m->big_size : l->size ? l->size : 1080, f = s == AVS_FPS ? v : m->big_id ? m->big_fps : l->cam ? l->cam : 60;
        if (s == AVS_SIZE && hh == 1080) f = 60;
        if (s == AVS_FPS && f == 100) hh = 720;
        if (s == AVS_FPS && f == 60 && (m->big_id ? m->big_fps : l->cam) == 100) hh = 1080;
        if (!m->big_id && hh == l->size && f == l->cam) { note(m, "The camera is set to this", SOFT, now + 2500); return; }   /* (the VTX would not answer) */
        (void)send_big(m, h, l, hh, f, now);
        return;
    }
    if (s == AVS_RECSIZE || s == AVS_EIS) {     /* its picture stops for 2 to 4 s */
        if (flying(m, l, now)) return;
        if (l->rec_vtx || (l->tel && l->rec == 1)) { note(m, "Stop the recording first", RED, now + 4000); return; }
        if (s == AVS_EIS && v && m->known[AVS_RECSIZE] && m->value[AVS_RECSIZE] / 1000 != 1520) { note(m, "Only when recording at 2.7K", RED, now + 4000); return; }
        if (!m->sent_id && send_order(m, h, s, at, now)) { note(m, "Sending\xe2\x80\xa6 the picture stops for some 3 s", AMBER, now + 12000); return; }
    }
    if (tried(s)) {                             /* kept: the VTX may have it already, or gets it after the one under way */
        if (!m->sent_id && m->known[s] && m->value[s] == v) { m->goal[s] = 0; note(m, "Done", GREEN, now + 3000); return; }
        m->goal[s] = at + 1; m->due[s] = now;
        note(m, "Sending\xe2\x80\xa6", AMBER, now + 8000);
        (void)try_step(m, h, l, now);
        return;
    }
    if (m->sent_id) { note(m, "Still sending", AMBER, now + 3000); return; }
    if (send_order(m, h, s, at, now)) note(m, "Sending\xe2\x80\xa6", AMBER, now + 8000);
}
static void apply(av_menu *m, const av_host *h, const av_live *l, const cell *k, int at, int64_t now) {
    if (k->kind == K_SET) {
        if ((k->arg == AVS_SIZE || k->arg == AVS_FPS) && flying(m, l, now)) return;
        send_set(m, h, l, k->arg, at, now);
    } else if (k->kind == K_CFG) {
        if (CFG[k->arg].restart && flying(m, l, now)) return;
        h->config(CFG[k->arg].key, CFG[k->arg].stored[at], CFG[k->arg].restart);
        if (k->arg == C_QUALITY && at == 3 && !wide_here(l)) note(m, "This channel has 24 Mbps: 50 on others", AMBER, now + 5000);
        else if (k->arg == C_FCC && !at) note(m, "FCC off: 4 channels, 25 mW", GREEN, now + 5000);
        else if (k->arg == C_AUTO) note(m, at ? "The quietest channel is used" : "The channel stays as it is", GREEN, now + 4000);
        else note(m, CFG[k->arg].restart ? "Receiver starts again" : "Done", GREEN, now + 3000);
    }
}
static void rec_press(av_menu *m, const av_host *h, const av_live *l, int64_t now) {
    if (m->sent_id && m->sent_what == AVS_RECSIZE) { note(m, "The VTX is changing its recording", AMBER, now + 3000); return; }
    note(m, av_records(l) ? "Stopping\xe2\x80\xa6" : "Starting\xe2\x80\xa6", AMBER, now + 1500);
    h->record();
}
static void ask(av_menu *m, int what, int arg) { m->ask = what; m->ask_arg = arg; m->ask_sel = 0; }
static void go(av_menu *m, int page) { m->back_row[m->page] = m->row; m->back_col[m->page] = m->col; m->page = page; m->row = m->col = m->scroll = 0; }

static void answer(av_menu *m, const av_host *h, const av_live *l, int64_t now) {
    const int what = m->ask, arg = m->ask_arg;
    m->ask = ASK_NONE;
    switch (what) {
    case ASK_CHANNEL: h->channel(arg); note(m, "Changing channel", AMBER, now + 6000); break;
    case ASK_SCAN: h->scan(0); note(m, "Scanning\xe2\x80\xa6", AMBER, now + 9000); break;
    case ASK_BIND: go(m, P_BIND); m->bind_ran = 0; m->bound_at = 0; h->bind(); break;
    case ASK_RESET:
        for (int k = 0; k < C_COUNT; k++) {
            static const int dflt[C_COUNT] = { [C_FEED] = 1, [C_RANGING] = 1, [C_WEAK] = 1, [C_LOWBAT] = 3, [C_AUTO] = 1, [C_OSD] = 1, [C_RECDEV] = MLV_VTX, [C_TAKEOFF] = 1 };
            h->config(CFG[k].key, CFG[k].stored[dflt[k]], 0);
        }
        note(m, "Settings reset", GREEN, now + 3000);
        break;
    case ASK_FCC: h->config(CFG[C_FCC].key, "true", 1); note(m, "FCC on: 8 channels, up to 1200 mW", GREEN, now + 5000); break;
    default: break;
    }
}

#define TILES 7
static const cell TILE[TILES] = { { "Scan", K_SCAN, 0 }, { "Channel", K_CH, 0 }, { "Mode", K_MODE, 0 }, { "ISO", K_SET, AVS_ISO },
                                  { "Shutter", K_SET, AVS_SHUTTER }, { "White Balance", K_SET, AVS_WB }, { "Record", K_REC, 0 } };
int av_cell_is(const av_menu *m, int setting) { const cell *k = m->row >= 0 && m->row < PAGE[m->page].rows && m->col < PAGE[m->page].r[m->row].n ? cell_at(m) : NULL; return k && k->kind == K_SET && k->arg == setting; }
/* the value being chosen */
static const cell *chosen(const av_menu *m) { return !m->edit ? NULL : m->quick ? &TILE[m->tile] : cell_at(m); }
static int trying(const av_menu *m, int s) { const cell *k = chosen(m); return tried_cell(k) && k->arg == s; }
void av_leave(av_menu *m, int64_t now) { if (m->edit) try_undo(m, chosen(m), now); m->edit = 0; }

static int quick_key(av_menu *m, const av_host *h, const av_live *l, const av_config *c, int key, int64_t now) {
    const cell *k = &TILE[m->tile];
    (void)c;
    if (key == TG_UI_BACK) { if (m->edit) { av_leave(m, now); return 0; } return 1; }
    if (key == TG_UI_LEFT || key == TG_UI_RIGHT) { av_leave(m, now); m->tile = (m->tile + (key == TG_UI_RIGHT ? 1 : TILES - 1)) % TILES; m->edit = 0; return 0; }
    const int n = k->kind == K_CH ? AV_CHANNELS : k->kind == K_MODE ? MODES : value_n(l, k), at = k->kind == K_CH ? l->channel : k->kind == K_MODE ? mode_now(m, l) : value_at(m, l, c, k);
    if ((key == TG_UI_UP || key == TG_UI_DOWN) && n) {
        if (!m->edit) { m->edit = 1; try_begin(m, k, at); m->pick = at >= 0 ? at : k->kind == K_SET ? SET[k->arg].first : 0; if (at < 0) return 0; }
        m->pick += key == TG_UI_UP ? 1 : -1;
        if (m->pick < 0) m->pick = n - 1;
        if (m->pick >= n) m->pick = 0;
        while (k->kind == K_CH && !mlc_allowed(m->pick, l->fcc)) m->pick = (m->pick + (key == TG_UI_UP ? 1 : n - 1)) % n;
        try_pick(m, l, k, now);
        return 0;
    }
    if (key != TG_UI_OK) return 0;
    if (k->kind == K_SCAN) { if (!l->hunt && !l->scanning && !flying(m, l, now)) { h->scan(1); note(m, "Looking for the VTX\xe2\x80\xa6", AMBER, now + 9000); } return 0; }
    if (k->kind == K_REC) { rec_press(m, h, l, now); return 0; }
    if (!m->edit) return 0;
    m->edit = 0;
    if (k->kind == K_CH) { if (m->pick != l->channel && !flying(m, l, now)) { h->channel(m->pick); note(m, "Changing channel", AMBER, now + 6000); } }
    else if (k->kind == K_MODE) send_mode(m, h, l, c, m->pick, now);
    else apply(m, h, l, k, m->pick, now);
    return 0;
}

static int menu_key(av_menu *m, const av_host *h, const av_live *l, const av_config *c, int key, int64_t now) {
    if (m->ask) {
        if (key == TG_UI_BACK) m->ask = ASK_NONE;
        else if (key == TG_UI_LEFT || key == TG_UI_RIGHT) m->ask_sel = !m->ask_sel;
        else if (key == TG_UI_OK) { if (m->ask_sel) answer(m, h, l, now); else m->ask = ASK_NONE; }
        return 0;
    }
    const cell *k = cell_at(m);
    if (m->edit && k) {
        const int n = value_n(l, k);
        if (key == TG_UI_BACK) av_leave(m, now);
        else if (key == TG_UI_UP) { m->pick = next_may(m, l, k, (m->pick + 1) % n, 1, n); try_pick(m, l, k, now); }
        else if (key == TG_UI_DOWN) { m->pick = next_may(m, l, k, (m->pick + n - 1) % n, -1, n); try_pick(m, l, k, now); }
        else if (key == TG_UI_OK) {
            m->edit = 0;
            if (k->kind == K_CFG && k->arg == C_FCC && m->pick && !c->fcc) { if (!flying(m, l, now)) ask(m, ASK_FCC, 0); }
            else apply(m, h, l, k, m->pick, now);
        }
        return 0;
    }
    if (key == TG_UI_BACK || (key == TG_UI_LEFT && !PAGE[m->page].rows)) {
        const int up = PAGE[m->page].up;
        if (m->page == P_BIND && l->bind >= AV_BIND_WAIT && l->bind < AV_BIND_OK) h->bind_stop();
        if (up < 0) return 1;
        m->page = up; m->row = m->back_row[up]; m->col = m->back_col[up]; m->scroll = 0;
        return 0;
    }
    if (!PAGE[m->page].rows) {                                         /* a page of text */
        if (key == TG_UI_UP) m->scroll++;
        if (key == TG_UI_DOWN && m->scroll) m->scroll--;
        if (key == TG_UI_OK && m->page == P_BIND && l->bind == AV_BIND_FAILED) { m->bind_ran = 0; h->bind(); }
        return 0;
    }
    const int tabs = PAGE[m->page].up < 0;                             /* row -1: the tabs */
    if (m->row < 0) {
        if (key == TG_UI_LEFT || key == TG_UI_RIGHT) { m->page = m->page == P_CHANNEL ? P_SETTINGS : P_CHANNEL; }
        if (key == TG_UI_DOWN || key == TG_UI_OK) { m->row = m->col = 0; }
        return 0;
    }
    const line *r = &PAGE[m->page].r[m->row];
    switch (key) {
    case TG_UI_LEFT: if (m->col > 0) m->col--; break;
    case TG_UI_RIGHT: if (m->col < r->n - 1) m->col++; break;
    case TG_UI_UP: case TG_UI_DOWN: {
        const int to = m->row + (key == TG_UI_DOWN ? 1 : -1);
        if (to < 0) { if (tabs) m->row = -1; break; }
        if (to >= PAGE[m->page].rows) break;
        const int nn = PAGE[m->page].r[to].n;
        m->col = ((2 * m->col + 1) * nn - 1) / (2 * r->n);             /* the cell under this one's middle, the left of two */
        m->row = to;
        break;
    }
    case TG_UI_OK:
        /* A view-only host has neither commands nor live device information. */
        if (!h->order && (k->kind != K_PAGE || !PAGE[k->arg].rows)) {
            note(m, "Offline preview - navigation only", AMBER, now + 3500);
            break;
        }
        switch (k->kind) {
        case K_NONE:
            note(m, k->arg == WHY_RACE ? "This VTX has no race mode" : k->arg == WHY_FORMAT ? "Not from here: format the card in a computer" : k->arg == WHY_H264 ? "H.264: the VTX has no other" : k->arg == WHY_COLOR ? "Standard: the VTX has no other" : "Not available on the Goggles 3", OFF, now + 3500);
            break;
        case K_PAGE: go(m, k->arg); break;
        case K_SET: case K_CFG: {
            const int at = value_at(m, l, c, k);
            m->edit = 1; try_begin(m, k, at); m->pick = at >= 0 ? at : k->kind == K_SET ? SET[k->arg].first : 0;
            if (value_n(l, k) == 2 && at >= 0 && !(m->big_id && k->kind == K_SET && (k->arg == AVS_SIZE || k->arg == AVS_FPS))) m->pick = !at;    /* of two, the other is
                                                                        * meant; not while the last choice is still on its way: that press took it back (live, 2026-12-29) */
            m->pick = next_may(m, l, k, m->pick, 1, value_n(l, k));
            if (k->kind == K_SET && k->arg == AVS_RECSIZE && type_of(m) == MLT_UNKNOWN) note(m, "For more sizes choose the VTX Model", AMBER, now + 6000);
            break;
        }
        case K_REC: rec_press(m, h, l, now); break;
        case K_CARD: note(m, l->tel && l->rec == 2 ? "No card in the VTX, or it is full" : "Free on the VTX's card", SOFT, now + 3500); break;
        case K_CH: if (!mlc_allowed(k->arg, l->fcc)) note(m, "Only with FCC Mode (Settings)", OFF, now + 3500); else if (k->arg == l->channel) note(m, "This is the channel in use", SOFT, now + 2500); else if (!flying(m, l, now)) ask(m, ASK_CHANNEL, k->arg); break;
        case K_SCAN: if (!l->scanning && !l->hunt && !flying(m, l, now)) ask(m, ASK_SCAN, 0); break;
        case K_BIND: if (!flying(m, l, now)) ask(m, ASK_BIND, 0); break;
        case K_RESET: ask(m, ASK_RESET, 0); break;
        default: break;
        }
        break;
    default: break;
    }
    return 0;
}
int av_key(av_menu *m, const av_host *h, const av_live *l, const av_config *c, int key, int64_t now) {
    if (m->quick) return quick_key(m, h, l, c, key, now);
    const int page = m->page; const int64_t until = m->note_until;
    const int r = menu_key(m, h, l, c, key, now);
    if (m->page != page && m->note_until == until && !m->sent_id && !m->big_id) m->note[0] = 0;      /* an earlier page's note */
    return r;
}

/* ---- the menu ---- */
#define PX 220
#define PW 1474
#define HEAD_Y 296
#define ROW_Y 372
#define ROW_H 108

static void cell_box(uint32_t *px, int x, int y, int w, int h, int sel, int edit) {
    const int t = sel ? 5 : 2, u = sel ? 2 : 1;                          /* the edge's width, and how much of it lies outside */
    const uint32_t c = sel ? edit ? ORANGE : WHITE : LINE;
    box(px, x, y, w, h, sel ? CELL_SEL : CELL);
    box(px, x - u, y - u, w + t, t, c); box(px, x - u, y + h - u, w + t, t, c);
    box(px, x - u, y + t - u, t, h - t, c); box(px, x + w - u, y + t - u, t, h - t, c);
}
/* how busy a channel was: 0 (free) .. 4 */
static int crowded(const av_live *l, int ch) {
    double low = 1e9;
    for (int i = 0; i < AV_CHANNELS; i++) if (l->scan[i].have && l->scan[i].low < low) low = l->scan[i].low;
    /* by the share of the time in which someone sends; one who sends all the time shows in the quietest moments, against the other channels */
    const double over = l->scan[ch].low - low;
    const int a = over >= 12 ? 4 : over >= 8 ? 3 : over >= 5 ? 2 : 0, b = l->scan[ch].busy >= 50 ? 4 : l->scan[ch].busy >= 25 ? 3 : l->scan[ch].busy >= 10 ? 2 : l->scan[ch].busy >= 3 ? 1 : 0;
    return a > b ? a : b;
}
static const char *const CROWD[] = { "Free", "Quiet", "Some traffic", "Busy", "Very busy" };
static uint32_t crowd_tone(int n) { return n <= 1 ? GREEN : n == 2 ? AMBER : RED; }

static void tabs_draw(av_menu *m, tg_ui *ui, uint32_t *px) {
    static const char *const name[4] = { "Channel", "Share", "Settings", "Playback" };
    int p = m->page;
    while (PAGE[p].up >= 0) p = PAGE[p].up;
    const int on = p == P_CHANNEL ? 0 : 2;
    const float xs[5] = { 290, 624, 958, 1292, 1626 };
    const pt bar[4] = { { 330, 117 }, { 1586, 117 }, { 1626, 223 }, { 290, 223 } };
    poly(px, bar, 4, 0xc8200d3au);
    for (int i = 0; i < 4; i++) {
        const float l0 = i ? xs[i] : 330, r0 = i < 3 ? xs[i + 1] : 1586;
        const pt t[4] = { { l0, 117 }, { r0, 117 }, { xs[i + 1], 223 }, { xs[i], 223 } };
        if (i == on) poly(px, t, 4, ORANGE);
        if (i == on && m->row < 0) path(px, t, 4, 1, 5, WHITE);
        if (i) stroke(px, xs[i], 131, xs[i], 209, 2, LINE);
        centred(ui, TG_FONT_STRONG, (int)xs[i], 334, 149, name[i], i == on ? 0xff240c3cu : i == 0 || i == 2 ? WHITE : OFF);
    }
    path(px, bar, 4, 1, 3, FRAME);
}
static void frame_draw(uint32_t *px) {
    const pt o[8] = { { 180, 223 }, { 1733, 223 }, { 1794, 290 }, { 1794, 880 }, { 1715, 958 }, { 198, 958 }, { 119, 880 }, { 119, 290 } };
    poly(px, o, 8, 0x8c14082au);
    path(px, o, 8, 1, 3, FRAME);
    stroke(px, 760, 958, 1153, 958, 10, ORANGE);
    stroke(px, 119, 420, 119, 760, 11, PURPLE); stroke(px, 1794, 420, 1794, 760, 11, PURPLE);
    stroke(px, 134, 921, 184, 971, 4, ORANGE); stroke(px, 1779, 921, 1729, 971, 4, ORANGE);
}
int av_splash(tg_ui *ui, int x, int y, int w, int h, int shown, int alpha) {
    if (!TYPE.px) return 0;
    uint32_t *px = tg_ui_pixels(ui);
    const uint32_t a = (uint32_t)(alpha < 0 ? 0 : alpha > 255 ? 255 : alpha);
    av_clear(ui, x, y, w, h);
    if (!a) return 1;
    const float l = (float)x + 4, t = (float)y + 4, r = (float)(x + w) - 4, b = (float)(y + h) - 4;
    const pt o[8] = { { l + 60, t }, { r - 60, t }, { r, t + 60 }, { r, b - 60 }, { r - 60, b }, { l + 60, b }, { l, b - 60 }, { l, t + 60 } };
    poly(px, o, 8, a * 0xf4u / 255u << 24 | 0x2a1448u);
    path(px, o, 8, 1, 3, a << 24 | (PURPLE & 0xffffffu));
    pic_draw(px, &TYPE, x + (w - TYPE.w) / 2, y + (h - TYPE.h) / 2, (int)a, shown * (TYPE.w + SOFT_W) / 255);
    return 1;
}
static void head_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l) {
    char s[120] = "";
    int chain[4], n = 0;
    for (int p = m->page; p >= 0 && n < 4; p = PAGE[p].up) chain[n++] = p;
    box(px, PX, HEAD_Y, PW, 68, 0xb83a1c62u);
    int x = PX + 30;
    for (int i = n - 1; i >= 0; i--) {
        x += tg_ui_text(ui, TG_FONT_STRONG, x, HEAD_Y + 14, PAGE[chain[i]].title, i ? SOFT : ORANGE_HI);
        if (i) { x += 18; stroke(px, (float)x, HEAD_Y + 24, (float)x + 9, HEAD_Y + 34, 4, SOFT); stroke(px, (float)x + 9, HEAD_Y + 34, (float)x, HEAD_Y + 44, 4, SOFT); x += 28; }
    }
    if (m->note[0]) snprintf(s, sizeof s, "%s", m->note);
    else if (l->vtx[0]) snprintf(s, sizeof s, "VTX %s", l->vtx);
    const int w = tg_ui_text_width(ui, m->note[0] ? TG_FONT_STRONG : TG_FONT_SMALL, s);
    tg_ui_text(ui, m->note[0] ? TG_FONT_STRONG : TG_FONT_SMALL, PX + PW - 30 - w, HEAD_Y + (m->note[0] ? 14 : 20), s, m->note[0] ? m->note_tone : OFF);
}
static void grid_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l, const av_config *c) {
    for (int r = 0; r < PAGE[m->page].rows; r++) {
        const line *ln = &PAGE[m->page].r[r];
        for (int pass = 0; pass < 2; pass++)                           /* the chosen one last: its edge lies over the others' */
            for (int i = 0; i < ln->n; i++) {
                const cell *k = &ln->c[i];
                const int sel = m->row == r && m->col == i, edit = sel && m->edit;
                if (sel != pass) continue;
                const int n = ln->n == 1 && m->page == P_DISPLAY ? 3 : ln->n;     /* (a cell alone in a page of three) */
                const int x = PX + PW * i / n, w = PX + PW * (i + 1) / n - x, y = ROW_Y + r * ROW_H;
                cell_box(px, x, y, w, ROW_H, sel, edit);
                const uint32_t tc = k->kind == K_NONE ? OFF : WHITE;
                char v[48];
                if (k->kind == K_PAGE && k->arg != P_LOG && k->arg != P_INFO && k->arg != P_HELP) {      /* it opens a page: an arrow says so */
                    centred(ui, TG_FONT_STRONG, x, w - 24, y + 32, k->name, tc);
                    const float ax = (float)(x + w / 2 - 12 + tg_ui_text_width(ui, TG_FONT_STRONG, k->name) / 2 + 18), ay = (float)y + 54;
                    stroke(px, ax, ay - 10, ax + 9, ay, 4, ORANGE);
                    stroke(px, ax + 9, ay, ax, ay + 10, 4, ORANGE);
                    continue;
                }
                if (k->kind == K_BIND || k->kind == K_SCAN || k->kind == K_RESET || (k->kind == K_PAGE)) {
                    const int wide = ln->n == 1;
                    if (k->kind == K_BIND) {                           /* a button of its own, as the one on the VRX's case */
                        const int bw = 420, bx = x + (w - bw) / 2;
                        const pt b[4] = { { (float)bx + 22, (float)y + 20 }, { (float)(bx + bw) - 22, (float)y + 20 }, { (float)(bx + bw), (float)y + 88 }, { (float)bx, (float)y + 88 } };
                        poly(px, b, 4, sel ? ORANGE : 0xff6a35c4u);
                        path(px, b, 4, 1, 3, sel ? WHITE : ORANGE);
                        centred(ui, TG_FONT_STRONG, x, w, y + 34, "BIND", sel ? 0xff240c3cu : WHITE);
                        tg_ui_text(ui, TG_FONT_SMALL, x + 30, y + 40, "New VTX", SOFT);
                        const char *t = l->vtx[0] ? l->vtx : "";
                        tg_ui_text(ui, TG_FONT_SMALL, x + w - 30 - tg_ui_text_width(ui, TG_FONT_SMALL, t), y + 40, t, OFF);
                        continue;
                    }
                    if (k->kind == K_SCAN) {
                        tg_ui_text(ui, TG_FONT_STRONG, x + 30, y + 32, k->name, tc);
                        const char *t = l->scanning ? "Scanning\xe2\x80\xa6" : l->scanned ? "Look at the channels again" : "Show how busy the channels are";
                        tg_ui_text(ui, TG_FONT_SMALL, x + w - 30 - tg_ui_text_width(ui, TG_FONT_SMALL, t), y + 40, t, l->scanning ? AMBER : SOFT);
                        continue;
                    }
                    (void)wide;
                    centred(ui, TG_FONT_STRONG, x, w, y + 32, k->name, tc);
                    continue;
                }
                if (k->kind == K_CH) {
                    const int on = k->arg == chan(l), may = mlc_allowed(k->arg, l->fcc);
                    if (on) tg_ui_rect(ui, x + 14, y + 20, 8, ROW_H - 40, 4, ORANGE);
                    tg_ui_text(ui, TG_FONT_STRONG, x + 36, y + 16, may ? ch_name(l, k->arg) : "\xe2\x80\x94", on ? ORANGE_HI : may ? WHITE : OFF);
                    snprintf(v, sizeof v, "%d MHz", ml_channels[k->arg].mhz);
                    tg_ui_text(ui, TG_FONT_SMALL, x + 36, y + 64, v, may ? SOFT : OFF);
                    const char *t = !may ? "FCC only" : l->scan[k->arg].have ? CROWD[crowded(l, k->arg)] : on ? "In use" : mlc_wide(k->arg, l->fcc) ? "50 Mbps" : "24 Mbps";
                    const uint32_t tone = !may ? OFF : l->scan[k->arg].have ? crowd_tone(crowded(l, k->arg)) : on ? ORANGE_HI : OFF;
                    tg_ui_text(ui, TG_FONT_SMALL, x + w - 26 - tg_ui_text_width(ui, TG_FONT_SMALL, t), y + 64, t, tone);
                    if (may && l->scan[k->arg].have) bars(ui, x + w - 74, y + 17, crowded(l, k->arg), tone);
                    continue;
                }
                tg_ui_text(ui, TG_FONT_BODY, x + 30, y + 32, k->name, tc);
                if (k->kind == K_NONE) continue;
                value_text(m, l, c, k, edit ? m->pick : value_at(m, l, c, k), v, sizeof v);
                int vw = tg_ui_text_width(ui, TG_FONT_STRONG, v);
                const int tight = 30 + tg_ui_text_width(ui, TG_FONT_BODY, k->name) + 18 + vw + 56 > w;      /* "Transmit Power  1200 mW" */
                if (tight) vw = tg_ui_text_width(ui, TG_FONT_SMALL, v);
                tg_ui_text(ui, tight ? TG_FONT_SMALL : TG_FONT_STRONG, x + w - 56 - vw, y + (tight ? 40 : 32), v, k->kind == K_REC ? av_records(l) ? RED : ORANGE_HI : k->kind == K_CARD && l->tel && l->rec == 2 ? AMBER : edit ? ORANGE_HI : 0xffffd9b0u);
                if (k->kind == K_REC || k->kind == K_CARD) continue;
                chevron(px, (float)(x + w) - 32, (float)y + 40, 1, edit ? ORANGE : OFF);
                chevron(px, (float)(x + w) - 32, (float)y + 68, 0, edit ? ORANGE : OFF);
            }
    }
}
static void lines_draw(tg_ui *ui, uint32_t *px, const char *const *s, int n) {
    cell_box(px, PX, ROW_Y, PW, 5 * ROW_H, 0, 0);
    for (int i = 0; i < n; i++) {
        const char *t = strchr(s[i], '|');
        char a[80];
        const int y = ROW_Y + 26 + i * 50;
        if (!t) { tg_ui_text(ui, TG_FONT_BODY, PX + 36, y, s[i], WHITE); continue; }
        snprintf(a, sizeof a, "%.*s", (int)(t - s[i]), s[i]);
        tg_ui_text(ui, TG_FONT_BODY, PX + 36, y, a, SOFT);
        tg_ui_text(ui, TG_FONT_STRONG, PX + 420, y, t + 1, WHITE);
    }
}
static void info_draw(tg_ui *ui, uint32_t *px, const av_live *l, const av_config *c, const av_host *h) {
    char b[10][96]; const char *s[10]; int n = 0;
    const int v = !strcmp(l->link, "video");
    snprintf(b[n++], 96, "Mod|open-avatar %s", h->version ? h->version : "");
    snprintf(b[n++], 96, "VTX|%.8s%s%.60s", l->vtx[0] ? l->vtx : "\xe2\x80\x94", l->saved[0] ? "   Saved: " : "", l->saved);
    if (v) snprintf(b[n++], 96, "Picture|%dp, camera at %d fps, panel at 100 Hz", l->size, l->cam); else snprintf(b[n++], 96, "Picture|none");
    const int most = rate_of(l, c->quality), is = rate_now(l, c);
    if (v && is < most) snprintf(b[n++], 96, l->wide == 2 ? "Bitrate|up to %d Mbps now; %d did not hold" : "Bitrate|up to %d Mbps now; %d when the signal carries it", is, most);
    else snprintf(b[n++], 96, "Bitrate|up to %d Mbps%s", most, c->quality == 3 && !wide_here(l) ? " here; 50 on other channels" : "");
    snprintf(b[n++], 96, "Channel|%s, %d MHz%s", ch_name(l, chan(l)), ml_channels[chan(l)].mhz, l->fcc ? ", FCC mode" : "");
    if (l->tel) snprintf(b[n++], 96, "VTX supply, heat|%.2f V, %d \xc2\xb0""C", l->mv / 1000.0, l->temp); else snprintf(b[n++], 96, "VTX supply, heat|\xe2\x80\x94");
    if (l->rad && l->amp != MLH_NONE && l->chip != MLH_NONE) snprintf(b[n++], 96, "Goggles' radio|%d \xc2\xb0""C, its amplifiers %d \xc2\xb0""C", l->chip, l->amp);
    else if (l->rad) snprintf(b[n++], 96, "Goggles' radio|%d \xc2\xb0""C", l->hot); else snprintf(b[n++], 96, "Goggles' radio|\xe2\x80\x94");
    if (l->tel) snprintf(b[n++], 96, "Signal at the VTX|%d dB over noise", l->snr); else snprintf(b[n++], 96, "Signal at the VTX|\xe2\x80\x94");
    if (v) snprintf(b[n++], 96, "Signal here|%d dB, %d %% of the data right", l->level, l->ok); else snprintf(b[n++], 96, "Signal here|\xe2\x80\x94");
    if (l->battery >= 0) snprintf(b[n++], 96, "Goggles battery|%d %%%s", l->battery, l->charging ? ", charging" : ""); else snprintf(b[n++], 96, "Goggles battery|\xe2\x80\x94");
    for (int i = 0; i < n; i++) s[i] = b[i];
    lines_draw(ui, px, s, n);
    pic_draw(px, &TYPE_S, PX + PW - 40 - TYPE_S.w, ROW_Y + 5 * ROW_H - 36 - TYPE_S.h, 255, 1 << 20);
}
static void help_draw(tg_ui *ui, uint32_t *px) {
    static const char *const s[] = {
        "Joystick up|Quick menu: channel, mode, camera, recording", "Joystick press|This menu; press on a value to change it",
        "Up / Down|Change the value, press to send it", "Back|One step back; closes the menu", "Hold Back|Leave open-avatar, back to DJI",
        "Values|The VTX never tells its settings: shown is", "|what was last sent from these goggles", "Distance|An estimate, counted from where it linked",
        "ISO, Shutter|Some VTXs store them without using them", "FCC Mode|Settings; off in Europe and wherever it is not allowed" };
    lines_draw(ui, px, s, 10);
}
static void log_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_host *h) {
    static char t[24000];
    cell_box(px, PX, ROW_Y, PW, 5 * ROW_H, 0, 0);
    const int n = h->log_tail ? h->log_tail(t, sizeof t) : 0;
    enum { SHOWN = 16 };
    const char *ln[400]; int k = 0;
    for (char *s = t, *e; n > 0 && *s && k < 400; s = e + 1) { ln[k++] = s; if (!(e = strchr(s, '\n'))) break; *e = 0; }
    if (m->scroll > (k > SHOWN ? k - SHOWN : 0)) m->scroll = k > SHOWN ? k - SHOWN : 0;
    for (int i = 0; i < SHOWN; i++) {
        const int q = k - SHOWN - m->scroll + i;
        if (q < 0 || q >= k) continue;
        char one[112];
        snprintf(one, sizeof one, "%.108s", ln[q]);
        for (int w; one[0] && (w = tg_ui_text_width(ui, TG_FONT_SMALL, one)) > PW - 50;) { size_t z = strlen(one); one[z - (z > 8 ? 4 : 1)] = 0; }
        tg_ui_text(ui, TG_FONT_SMALL, PX + 24, ROW_Y + 12 + i * 33, one, i == SHOWN - 1 && !m->scroll ? WHITE : SOFT);
    }
    if (k > SHOWN) {
        const int hh = 5 * ROW_H - 24, bh = hh * SHOWN / k < 30 ? 30 : hh * SHOWN / k, top = (hh - bh) * (k - SHOWN - m->scroll) / (k - SHOWN);
        tg_ui_rect(ui, PX + PW - 14, ROW_Y + 12 + top, 6, bh, 3, ORANGE);
    }
}
#define BOUND_HOLD 1000                        /* "Bound": shown, then the menu fades to the picture */
#define BOUND_FADE  500
int av_bound(av_menu *m, const av_live *l, int64_t now) {
    if (m->quick || m->page != P_BIND) return -1;
    if (l->bind >= AV_BIND_WAIT && l->bind < AV_BIND_LINK) { m->bind_ran = 1; m->bound_at = 0; }      /* (the end of an earlier binding is not this one's) */
    if (!m->bound_at && m->bind_ran && (l->bind == AV_BIND_OK || (l->bind == AV_BIND_LINK && l->fresh))) m->bound_at = now;
    if (!m->bound_at) return -1;
    const int64_t t = now - m->bound_at;
    return t < BOUND_HOLD ? 255 : t < BOUND_HOLD + BOUND_FADE ? 1 + (int)(254 * (BOUND_HOLD + BOUND_FADE - t) / BOUND_FADE) : 0;
}
static void bind_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l, int64_t now) {
    static const char *const step[5] = { "Press the bind button on the VTX", "VTX found, reading its number", "Pairing with it", "The VTX starts again", "Linking" };
    cell_box(px, PX, ROW_Y, PW, 5 * ROW_H, 0, 0);
    if (m->bound_at) {
        const int h = tg_ui_line_height(ui, TG_FONT_TITLE), y = ROW_Y + (5 * ROW_H - h) / 2;
        centred(ui, TG_FONT_TITLE, PX, PW, y, "Bound", GREEN);
        return;
    }
    const int at = l->bind;
    for (int i = 0; i < 5; i++) {
        const int y = ROW_Y + 40 + i * 74, done = at > i + 1 && at != AV_BIND_FAILED, here = at == i + 1;
        const uint32_t c = done ? GREEN : here ? ORANGE : OFF;
        tg_ui_outline(ui, PX + 60, y, 40, 40, 20, 4, c);
        if (done) tg_ui_rect(ui, PX + 70, y + 10, 20, 20, 10, c);
        if (here && (now / 400) % 2 == 0) tg_ui_rect(ui, PX + 70, y + 10, 20, 20, 10, c);
        tg_ui_text(ui, here ? TG_FONT_STRONG : TG_FONT_BODY, PX + 130, y + 2, step[i], done || here ? WHITE : OFF);
    }
    const char *t = at == AV_BIND_OK ? "Bound" : at == AV_BIND_FAILED ? "No VTX could be bound. Press the joystick to try again." : !at ? "Starting\xe2\x80\xa6" : at == AV_BIND_WAIT ? "Press it once, then wait" : "Leave the VTX on";
    tg_ui_text(ui, TG_FONT_BODY, PX + 60, ROW_Y + 430, t, at == AV_BIND_OK ? GREEN : at == AV_BIND_FAILED ? RED : SOFT);
}
static void ask_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l) {
    char title[64], a[96] = "", b[96] = "";
    const char *ok = "OK";
    switch (m->ask) {
    case ASK_CHANNEL: snprintf(title, sizeof title, "Change to %s, %d MHz?", ch_name(l, m->ask_arg), ml_channels[m->ask_arg].mhz);
        snprintf(a, sizeof a, "The VTX is told and goes along. If the picture is not"); snprintf(b, sizeof b, "back after 15 s, switch the VTX off and on."); ok = "Change"; break;
    case ASK_SCAN: snprintf(title, sizeof title, "Look how busy the channels are?"); snprintf(a, sizeof a, "The picture stops for some 10 seconds."); ok = "Scan"; break;
    case ASK_BIND: snprintf(title, sizeof title, "Bind a VTX?"); snprintf(a, sizeof a, "The picture stops. Then press the button on the VTX."); snprintf(b, sizeof b, "Only one VTX nearby may be in bind mode."); ok = "Bind"; break;
    case ASK_RESET: snprintf(title, sizeof title, "Reset this mod's settings?"); snprintf(a, sizeof a, "Channel, bound VTX and the VTX's own settings stay."); ok = "Reset"; break;
    case ASK_FCC: snprintf(title, sizeof title, "Turn FCC mode on?"); snprintf(a, sizeof a, "8 channels and up to 1200 mW. Not allowed in Europe and"); snprintf(b, sizeof b, "many other places: turn it off before you travel."); ok = "Turn on"; break;
    default: break;
    }
    const pt all[8] = { { 180, 223 }, { 1733, 223 }, { 1794, 290 }, { 1794, 880 }, { 1715, 958 }, { 198, 958 }, { 119, 880 }, { 119, 290 } };
    poly(px, all, 8, 0x90080214u);
    const float x = 420, y = 400, w = 1080, h = 330;
    const pt o[8] = { { x + 40, y }, { x + w - 40, y }, { x + w, y + 40 }, { x + w, y + h - 40 }, { x + w - 40, y + h }, { x + 40, y + h }, { x, y + h - 40 }, { x, y + 40 } };
    poly(px, o, 8, 0xf4220f3cu);
    path(px, o, 8, 1, 4, ORANGE);
    centred(ui, TG_FONT_TITLE, (int)x, (int)w, (int)y + 28, title, WHITE);
    centred(ui, TG_FONT_BODY, (int)x, (int)w, (int)y + 112, a, SOFT);
    centred(ui, TG_FONT_BODY, (int)x, (int)w, (int)y + 154, b, SOFT);
    for (int i = 0; i < 2; i++) {
        const float bx = x + 190 + 380 * (float)i;
        const pt t[4] = { { bx + 18, y + 226 }, { bx + 302, y + 226 }, { bx + 320, y + 292 }, { bx, y + 292 } };
        const int s = m->ask_sel == i;
        poly(px, t, 4, s ? ORANGE : 0xff4a2684u);
        path(px, t, 4, 1, 3, s ? WHITE : LINE);
        centred(ui, TG_FONT_STRONG, (int)bx, 320, (int)y + 239, i ? ok : "Cancel", s ? 0xff240c3cu : WHITE);
    }
}

static void quick_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l, const av_config *c) {
    static const char *const name[TILES] = { "Scan", "Channel", "Mode", "ISO", "Shutter", "White Balance", "Record" };
    char v[48], s[64];
    static const int edge[TILES + 1] = { 130, 320, 540, 910, 1110, 1330, 1590, 1790 };   /* the mode's name is long */
    const int y = AV_BAR_Y + 56, h = 150;
    /* what the scan found, or what is going on, over the tiles */
    if (l->hunt) snprintf(s, sizeof s, "Looking for the VTX on %s\xe2\x80\xa6", ch_name(l, chan(l)));
    if (m->note[0] || l->scanning || l->hunt) { const char *t = l->hunt ? s : l->scanning ? "Scanning\xe2\x80\xa6" : m->note; label(ui, TG_FONT_STRONG, 960 - tg_ui_text_width(ui, TG_FONT_STRONG, t) / 2, AV_BAR_Y + 4, t, l->scanning || l->hunt ? AMBER : m->note_tone); }
    else if (l->scanned) {
        int x = 960 - 620, n = 0;
        for (int i = 0; i < AV_CHANNELS; i++) n += l->scan[i].have && mlc_allowed(i, l->fcc);
        for (int i = 0; i < AV_CHANNELS; i++) if (l->scan[i].have && mlc_allowed(i, l->fcc)) {
            const int b = crowded(l, i);
            if (n > 4) snprintf(s, sizeof s, "%s", ch_name(l, i)); else snprintf(s, sizeof s, "%s  %s", ch_name(l, i), CROWD[b]);
            bars(ui, x, AV_BAR_Y + 2, b, crowd_tone(b));
            label(ui, TG_FONT_SMALL, x + 58, AV_BAR_Y + 10, s, crowd_tone(b));
            x += n > 4 ? 155 : 325;
        }
    }
    for (int pass = 0; pass < 2; pass++) for (int i = 0; i < TILES; i++) {
        const int sel = i == m->tile, edit = sel && m->edit, x = edge[i], w = edge[i + 1] - x;
        if (sel != pass) continue;
        cell_box(px, x, y, w, h, sel, edit);
        centred(ui, TG_FONT_SMALL, x, w, y + 18, name[i], sel ? ORANGE_HI : SOFT);
        if (i == 0) snprintf(v, sizeof v, "%s", l->scanning || l->hunt ? "\xe2\x80\xa6" : "Start");
        else if (i == 1) snprintf(v, sizeof v, "%s", ch_name(l, edit ? m->pick : chan(l)));
        else if (i == 2) {                                              /* another size and rate than the modes': as it is */
            const int at = edit ? m->pick : mode_now(m, l);
            snprintf(v, sizeof v, "%s", at >= 0 ? MODE[at].name : l->size && l->cam ? "Other" : "\xe2\x80\x94");
        } else if (i == 6) snprintf(v, sizeof v, "%s", av_records(l) ? "Stop" : "Start");
        else {
            const cell k = { NULL, K_SET, i == 3 ? AVS_ISO : i == 4 ? AVS_SHUTTER : AVS_WB };
            value_text(m, l, c, &k, edit ? m->pick : value_at(m, l, c, &k), v, sizeof v);
        }
        centred(ui, TG_FONT_STRONG, x, w, y + 66, v, edit ? ORANGE_HI : WHITE);
        if (i == 1) { snprintf(s, sizeof s, edit || !c->autoch ? "%d MHz" : "%d MHz  auto", ml_channels[edit ? m->pick : chan(l)].mhz); centred(ui, TG_FONT_SMALL, x, w, y + 108, s, SOFT); }
        else if (i == 0) centred(ui, TG_FONT_SMALL, x, w, y + 108, "Find the VTX", SOFT);
        else if (i == 6) {
            const int on = av_records(l), none = c->recdev != MLV_GOGGLES && l->tel && l->rec == 2;
            if (on) snprintf(s, sizeof s, "%s", l->rec_vtx && l->rec_gog ? "VTX, goggles" : l->rec_gog ? "Goggles" : "VTX");
            else snprintf(s, sizeof s, "%s", none ? "VTX: no card" : c->recdev == MLV_VTX ? "On the VTX" : c->recdev == MLV_GOGGLES ? "In the goggles" : "VTX, goggles");
            centred(ui, TG_FONT_SMALL, x, w, y + 108, s, on ? RED : none ? AMBER : SOFT);
        }
        else if (i == 2) {                                              /* the VTX's picture; the goggles' panel stays at 100 Hz */
            const int busy = !edit && (m->big_id || m->mode_q), size = edit ? MODE[m->pick].size : l->size, fps = edit ? MODE[m->pick].fps : l->cam, rate = edit ? rate_of(l, MODE[m->pick].quality) : rate_now(l, c);
            if (busy && l->hold && m->big_id) snprintf(s, sizeof s, "%dp %d fps in %d s", m->big_size, m->big_fps, l->hold);
            else if (busy) snprintf(s, sizeof s, "Setting\xe2\x80\xa6");
            else if (size && fps) snprintf(s, sizeof s, "%dp  %d fps  %d Mbps", size, fps, rate);
            else snprintf(s, sizeof s, "%s", edit ? "Not on this VTX" : "VTX camera");
            centred(ui, TG_FONT_SMALL, x, w, y + 108, s, busy ? AMBER : edit ? size ? ORANGE : RED : SOFT);
        }
        else if (edit) centred(ui, TG_FONT_SMALL, x, w, y + 108, "press to keep", ORANGE);
        if (i && i != 6 && sel) { chevron(px, (float)(x + w) - 34, (float)y + 72, 1, edit ? ORANGE : SOFT); chevron(px, (float)(x + w) - 34, (float)y + 100, 0, edit ? ORANGE : SOFT); }
    }
    stroke(px, (float)edge[0], (float)(y + h) + 7, (float)edge[TILES], (float)(y + h) + 7, 5, ORANGE);
}

/* A camera setting chosen in the full menu: the menu makes way for the picture, only this one stays */
static void strip_draw(av_menu *m, tg_ui *ui, uint32_t *px, const av_live *l, const av_config *c) {
    const cell *k = chosen(m); const int w = 760, x = 960 - w / 2, y = AV_BAR_Y + 56, h = 150; char v[48];
    if (m->note[0]) label(ui, TG_FONT_STRONG, 960 - tg_ui_text_width(ui, TG_FONT_STRONG, m->note) / 2, AV_BAR_Y + 4, m->note, m->note_tone);
    cell_box(px, x, y, w, h, 1, 1);
    centred(ui, TG_FONT_SMALL, x, w, y + 18, k->name, ORANGE_HI);
    value_text(m, l, c, k, m->pick, v, sizeof v);
    centred(ui, TG_FONT_STRONG, x, w, y + 58, v, WHITE);
    centred(ui, TG_FONT_SMALL, x, w, y + 108, "up, down: try    press: keep    Back: undo", SOFT);
    chevron(px, (float)(x + w) - 44, (float)y + 66, 1, ORANGE); chevron(px, (float)(x + w) - 44, (float)y + 94, 0, ORANGE);
}
static void shade(uint32_t *px, int y0, int y1) {                      /* the picture stays visible, darker */
    for (int y = y0; y < y1; y++) {
        const uint32_t a = 0x68u + (uint32_t)(0x30 * y / TG_UI_H), p = a << 24 | 0x0c0418u;
        uint32_t *row = px + (size_t)y * TG_UI_W;
        for (int x = 0; x < TG_UI_W; x++) row[x] = p;
    }
}
unsigned av_osd_rows(const av_menu *m, int open) {
    if (!open) return 0xfffffu;
    return m->quick || tried_cell(chosen(m)) ? (1u << (AV_BAR_Y + 14) / 54) - 1u : 0u;       /* (what is above the bar; a note over it reaches 10 lines into the last one) */
}

void av_feed_again(const av_menu *m, tg_ui *ui, const av_live *l, const av_config *c) {
    if (m->quick || tried_cell(chosen(m))) av_clear(ui, 0, AV_FEED_Y, TG_UI_W, AV_FEED_H);
    else { shade(tg_ui_pixels(ui), AV_FEED_Y, AV_FEED_Y + AV_FEED_H); }
    av_feed(ui, l, c);
}

void av_draw(av_menu *m, tg_ui *ui, const av_live *l, const av_config *c, const av_host *h, int64_t now) {
    uint32_t *px = tg_ui_pixels(ui);
    if (m->quick) {
        av_clear(ui, 0, AV_BAR_Y, TG_UI_W, AV_BAR_H);
        quick_draw(m, ui, px, l, c);
        av_feed(ui, l, c);
        return;
    }
    if (tried_cell(chosen(m))) {
        av_clear(ui, 0, 0, TG_UI_W, TG_UI_H);
        strip_draw(m, ui, px, l, c);
        av_feed(ui, l, c);
        return;
    }
    /* what does not change from key to key: drawn once for each tab, then copied */
    static uint32_t *kept; static int kept_for = -1;
    int top = m->page;
    while (PAGE[top].up >= 0) top = PAGE[top].up;
    const int what = 2 * top + (m->row < 0);
    if (!kept) { kept = malloc((size_t)TG_UI_W * AV_FEED_Y * 4); kept_for = -1; }
    if (kept && kept_for == what) { memcpy(px, kept, (size_t)TG_UI_W * AV_FEED_Y * 4); shade(px, AV_FEED_Y, TG_UI_H); }
    else {
        shade(px, 0, TG_UI_H);
        tabs_draw(m, ui, px);
        frame_draw(px);
        if (kept) { memcpy(kept, px, (size_t)TG_UI_W * AV_FEED_Y * 4); kept_for = what; }
    }
    head_draw(m, ui, px, l);
    if (PAGE[m->page].rows) grid_draw(m, ui, px, l, c);
    else if (m->page == P_LOG) log_draw(m, ui, px, h);
    else if (m->page == P_INFO) info_draw(ui, px, l, c, h);
    else if (m->page == P_HELP) help_draw(ui, px);
    else bind_draw(m, ui, px, l, now);
    if (m->ask) ask_draw(m, ui, px, l);
    av_feed(ui, l, c);
    const int seen = av_bound(m, l, now);
    if (seen >= 0 && seen < 255) for (size_t i = 0; i < (size_t)TG_UI_W * TG_UI_H; i++) px[i] = (px[i] >> 24) * (uint32_t)seen / 255u << 24 | (px[i] & 0xffffffu);     /* straight alpha */
}

/* ---- ml-status key=value ... ---- */
void av_parse(av_live *l, const char *s) {
    l->tel = 0; l->rec = -1; l->bind = 0; l->hold = 0; l->fresh = 0; l->two = 0; l->osd = 0; l->rad = 0;
    while ((s = strchr(s, ' '))) {
        char k[12], v[16];
        s++;
        if (sscanf(s, "%11[a-z]=%15[^ \n]", k, v) != 2) continue;
        const int n = atoi(v);
        if (!strcmp(k, "link")) snprintf(l->link, sizeof l->link, "%.11s", v);
        else if (!strcmp(k, "ok")) l->ok = n;
        else if (!strcmp(k, "kbps")) l->kbps = n;
        else if (!strcmp(k, "mod")) l->mod = n;
        else if (!strcmp(k, "wide")) l->wide = n;
        else if (!strcmp(k, "fps")) l->fps = n;
        else if (!strcmp(k, "gap")) l->gap = n;
        else if (!strcmp(k, "ms")) l->ms = n;
        else if (!strcmp(k, "dist")) l->dist = n;
        else if (!strcmp(k, "bars")) l->bars = n;
        else if (!strcmp(k, "level")) l->level = n;
        else if (!strcmp(k, "mv")) { l->mv = n; l->tel = 1; if (n > l->mv_top) l->mv_top = n; }
        else if (!strcmp(k, "temp")) l->temp = n;
        else if (!strcmp(k, "amp")) l->amp = n;
        else if (!strcmp(k, "chip")) { l->chip = n; l->rad = 1; }
        else if (!strcmp(k, "snr")) l->snr = n;
        else if (!strcmp(k, "standby")) l->standby = n;
        else if (!strcmp(k, "armed")) l->armed = n;
        else if (!strcmp(k, "rec")) l->rec = n;
        else if (!strcmp(k, "room")) l->room = n;
        else if (!strcmp(k, "vtx")) { if (strncmp(l->vtx, v, 8)) l->mv_top = l->mv; snprintf(l->vtx, sizeof l->vtx, "%.8s", v); }
        else if (!strcmp(k, "size")) l->size = n;
        else if (!strcmp(k, "cam")) l->cam = n;
        else if (!strcmp(k, "bind")) l->bind = n;
        else if (!strcmp(k, "hold")) l->hold = n;
        else if (!strcmp(k, "two")) l->two = n;
        else if (!strcmp(k, "osd")) l->osd = n;
        else if (!strcmp(k, "top")) l->osd_top = strtoull(v, NULL, 16);
        else if (!strcmp(k, "low")) l->osd_low = strtoull(v, NULL, 16);
        else if (!strcmp(k, "new")) l->fresh = 1, snprintf(l->bound, sizeof l->bound, "%.8s", v);
        else if (!strcmp(k, "cmd")) (void)sscanf(v, "%d:%d", &l->cmd_id, &l->cmd_state);
    }
    if (l->rad) l->heat = mlh_level(l->heat, l->amp, l->chip, &l->hot);      /* (else as it was: the session forgets it after a while) */
}
