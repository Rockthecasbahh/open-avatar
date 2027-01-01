/* N3 diagnostic app. This translation unit has no receiver, subprocess or order transport.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "avatar_loss.h"
#include "owners.h"
#include "tg_contract.h"
#include "tgc.h"
#ifdef AVATAR_N3_PLAYER
#include "player.h"
#include "awake.h"
#include <sys/socket.h>
#endif
#include <stdlib.h>
#ifdef __ANDROID__
#include <sys/system_properties.h>
#endif

_Static_assert(TG_UI_W == 1920 && TG_UI_H == 1080, "N3 single panel");
static const av_host preview = { .version = "N3 offline" };
static const av_config config = { .feed = 1 };
typedef struct {
    av_menu menu;
    av_live live;
    av_loss loss;
    int opened, height, fd;
#ifdef AVATAR_N3_PLAYER
    unsigned clip;
    int play;
#endif
    int64_t start;
} viewer;

static int compatible(const char *platform, const char *model, const char *version, const char *build) {
    return !strcmp(platform, "zv300") && !strcmp(model, "e3t_zv300") &&
           !strcmp(version, "10.00.69.07") && !strcmp(build, "41539");
}

static const char *admit(viewer *v, const char *run, const char *analog) {
    *v = (viewer){ .fd = -1, .live = { .link = "wait", .gap = -1, .battery = -1, .ms = -1, .rec = -1,
        .channel = MLC_CHP, .say = "Offline preview", .say_tone = 0xffffb45cu } };
    const char *why = viewer_conflict(run, analog);
    if (why) return why;
    av_init(&v->menu);
    char path[512];
    if (snprintf(path, sizeof path, "%s/avatar/session.lock", run) >= (int)sizeof path) return "Invalid run path";
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0) return "Session lock unavailable";
    if (flock(fd, LOCK_EX | LOCK_NB)) { close(fd); return "Avatar already running or lock error"; }
    v->fd = fd;
    return NULL;
}

static int key(viewer *v, int k, int64_t now) {
    if (k == TG_UI_EXIT || (k == TG_UI_BACK && !v->opened)) return 1;
    if (v->opened) {
        if (av_key(&v->menu, &preview, &v->live, &config, k, now)) v->opened = 0;
    } else if (k == TG_UI_OK) {
        av_open(&v->menu, 0);
        v->opened = 1;
    } else if (k == TG_UI_RIGHT || k == TG_UI_LEFT) {
#ifdef AVATAR_N3_PLAYER
        v->clip = (v->clip + (k == TG_UI_RIGHT ? 1 : AV_CLIPS - 1)) % AV_CLIPS;
    } else if (k == TG_UI_UP || k == TG_UI_DOWN) {
        v->play = k == TG_UI_UP ? 1 : AV_SOAK_LOOPS;
#else
        v->height = k == TG_UI_LEFT ? 0 : v->height == 720 ? 1080 : 720;
        v->start = now;
#endif
    }
    return 0;
}

static void banner(tg_ui *ui) {
    tg_ui_rect(ui, 0, 0, 1920, 90, 0, 0xff261543u);
    tg_ui_text(ui, TG_FONT_STRONG, 85, 23, "OPEN AVATAR     |     OFFLINE     |     N3  60 Hz", 0xffffffffu);
}

#ifndef AVATAR_N3_PLAYER
/* Synthetic BGRA, one panel. 720p uses a 3:2 nearest-neighbour expansion. */
static int frame(uint32_t *dst, const uint32_t *src, int w, int h, int fps) {
    if (fps != 60 || !((h == 720 && w == 1280) || (h == 1080 && w == 1920))) return -1;
    if (h == 1080) { if (dst != src) memcpy(dst, src, (size_t)w*h*4); return 0; }
    for (int y = 0; y < 1080; y++) {
        const uint32_t *row = src + (y * 2 / 3) * w;
        for (int x = 0; x < w; x += 2) { *dst++ = row[x]; *dst++ = row[x]; *dst++ = row[x+1]; }
    }
    return 0;
}

static void pattern(uint32_t *p, int h, unsigned n) {
    const int w = h * 16 / 9;
    for (int x = 0; x < w; x++) p[x] = 0xff000000u | ((x * 255u / w) << 16) | ((n * 3u & 255u) << 8) | (x / 80 % 2 ? 200 : 80);
    for (int y = 1; y < h; y++) memcpy(p + y*w, p, (size_t)w*4);
    const int pos = (int)(n % 120) * (w-16) / 120;
    for (int y = 0; y < h; y++) memset(p + y*w + pos, 255, 16*4);
}

/* tg_ui_key(0) returns before poll. Even on a late frame Back must be read. */
static int key_wait(const viewer *v, int64_t now, int64_t presented) {
    if (!v->height || v->opened) return 250;
    int64_t next = (now - v->start) * 60 / 1000 + 1;
    int64_t due = v->start + (next * 1000 + 59) / 60 - presented;
    return due > 1 ? (int)due : 2;
}

static void draw(viewer *v, tg_ui *ui, uint32_t *small, int64_t now) {
    uint32_t *px = tg_ui_pixels(ui);
    if (v->height) {
        uint32_t *input = v->height == 720 ? small : px;
        pattern(input, v->height, (unsigned)((now - v->start)*60/1000));
        frame(px, input, v->height*16/9, v->height, 60);
        av_parse(&v->live, v->height == 720 ? "ml-status link=video size=720 cam=60 fps=60" : "ml-status link=video size=1080 cam=60 fps=60");
        v->live.gap = 0;
    } else {
        tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, 0xff150d2au);
        strcpy(v->live.link, "wait"); v->live.gap = -1;
    }
    av_loss_step(&v->loss, &v->live, &v->menu, now, 0, 0);
    if (v->opened) av_draw(&v->menu, ui, &v->live, &config, &preview, now);
    else {
        if (v->live.lost) av_warning(ui, 460, 400, 1000, 190, "SIGNAL LOST", "Synthetic input stopped", 1);
        else if (!v->height) av_hello(ui, 350, 370, 1220, 150, 255, "Display test");
        tg_ui_text(ui, TG_FONT_STRONG, 355, 615, "Synthetic input only - no radio", 0xffffb45cu);
        tg_ui_text(ui, TG_FONT_BODY, 355, 705, "OK: menu    Right: test 720p / 1080p    Left: no signal    Back: exit", 0xffffffffu);
    }
    banner(ui);
    if (v->height) tg_ui_text(ui, TG_FONT_BODY, 1480, 25, v->height == 720 ? "TEST 720p60" : "TEST 1080p60", 0xffffb45cu);
}

#else
static void draw_clip(viewer *v, tg_ui *ui, int64_t now) {
    tg_ui_rect(ui, 0, 0, TG_UI_W, TG_UI_H, 0, 0xff150d2au);
    if (v->opened) {
        av_draw(&v->menu, ui, &v->live, &config, &preview, now);
    } else {
        av_hello(ui, 350, 370, 1220, 150, 255, avatar_clips[v->clip]);
        tg_ui_text(ui, TG_FONT_STRONG, 355, 615, "Bench only - keep aircraft and other video sources off", 0xffffb45cu);
        tg_ui_text(ui, TG_FONT_BODY, 355, 705, "Left/Right: clip    Up: once    Down: 120s    OK: menu    Back: exit", 0xffffffffu);
    }
    banner(ui);
}

#ifdef __ANDROID__
typedef struct {
    tg_ui *ui;
    int fd, lost;
    int64_t last;
} video_lease;

static int receive_beat(video_lease *lease) {
    int64_t tick;
    for (;;) {
        ssize_t n = recv(lease->fd, &tick, sizeof tick, MSG_DONTWAIT);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        if (n != sizeof tick || tick <= 0) return -1;
        lease->last = tick;
    }
    return lease->last ? av_fresh(av_clock_ms(), lease->last) ? 1 : -1 : 0;
}

static int stop_clip(void *arg, int ms) {
    video_lease *lease = arg;
    int k = tg_ui_key(lease->ui, ms > 1 ? ms : 2);
    if (k == TG_UI_EXIT || k == TG_UI_BACK) return 1;
    if (receive_beat(lease) == 1) return 0;
    lease->lost = 1;
    return 1;
}

static int play_guarded(viewer *v, tg_ui *ui) {
    /* Keep this descriptor open until process exit, like session.lock: only
     * then are the decoder's handles and asynchronous callbacks gone. */
    video_lease lease = { .ui = ui, .fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0) };
    struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = AV_WAKE_SOCKET };
    if (lease.fd >= 0 && !connect(lease.fd, (struct sockaddr *)&a, sizeof a)) {
        const int64_t end = av_clock_ms() + 3000;
        while (av_clock_ms() < end) {
            int k = tg_ui_key(ui, 20);
            if (k == TG_UI_EXIT || k == TG_UI_BACK) return 0;
            int beat = receive_beat(&lease);
            if (beat < 0) break;
            if (beat) {
                int rc = avatar_play(TG_PATH_CURRENT "/mods/avatar/assets", v->clip, v->play, stop_clip, &lease);
                if (lease.lost) tgc_log('W', "avatar", "wake: lost confirmation, playback stopped");
                return rc || lease.lost;
            }
        }
    }
    tgc_log('W', "avatar", "wake: not confirmed, VDEC refused");
    return 1;
}

static int choose_clip(viewer *v) {
    /* Never initialize the display HAL twice. A popup uses core.display,
     * not VIDEO0. Hide the card, retaining SDK Back for the entire clip. */
    tg_ui *ui = tg_ui_open_popup_at("avatar", 0, 0, TG_UI_W, TG_UI_H);
    if (!ui) return 1;
    int rc = 0;
    int64_t last = tgc_mono_ms();
    while (!v->play) {
        draw_clip(v, ui, tgc_mono_ms());
        if (tg_ui_present(ui)) { rc = 1; break; }
        int k = tg_ui_key(ui, 500);
        int64_t now = tgc_mono_ms();
        if (k != TG_UI_NONE) last = now;
        if (now - last >= 60000 || key(v, k, now)) break;
    }
    if (v->play) {
        tg_ui_hide(ui);
        rc = play_guarded(v, ui);
    }
    tg_ui_close(ui);
    return rc;
}
#endif
#endif

#ifdef __ANDROID__
int main(void) {
    char model[PROP_VALUE_MAX] = "", version[PROP_VALUE_MAX] = "", build[PROP_VALUE_MAX] = "";
    __system_property_get("ro.product.device", model);
    __system_property_get("ro.dji.build.version", version);
    __system_property_get("ro.build.version.incremental", build);
    if (!compatible(TG_PLATFORM, model, version, build)) {
        fprintf(stderr, "Avatar preview: requires N3 01.00.1500 / 41539, got %s %s %s\n", model, version, build);
        return 2;
    }
    viewer v;
    const char *why = admit(&v, TG_PATH_RUN, TG_PATH_ANALOG_DIR);
    if (why) {
        /* Even a refusal card would obscure the other viewer's picture. */
        tgc_log('W', "avatar", "preview refused: %s", why);
        return 1;
    }
#ifdef AVATAR_N3_PLAYER
    /* Keep session.lock through process teardown: live HAL threads and their
     * ION mappings are reclaimed on exit, never recycled in this process. */
    return choose_clip(&v);
#else
    tg_ui *ui = tg_ui_open("avatar");
    uint32_t *small = ui ? malloc(1280*720*4) : NULL;
    int rc = 1;
    if (small) {
        int64_t last = tgc_mono_ms();
        for (;;) {
            int64_t now = tgc_mono_ms();
            draw(&v, ui, small, now);
            if (tg_ui_present(ui)) break;
            int k = tg_ui_key(ui, key_wait(&v, now, tgc_mono_ms()));
            now = tgc_mono_ms();
            if (k != TG_UI_NONE) last = now;
            if (now - last >= 60000 || key(&v, k, now)) { rc = 0; break; }
        }
    }
    free(small);
    if (ui) tg_ui_close(ui);
    close(v.fd);
    return rc;
#endif
}
#endif
