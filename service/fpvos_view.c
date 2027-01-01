/*
 * fpvos_view.c — Goggles 3 host service & bench CLI for fpvOS on Sparrow2 DSP.
 *
 * Subcommands:
 *   session     What the menu starts: link to the air unit until another aircraft is chosen (fpvos_session.c)
 *   replay FILE Bench-test VC8000D H.265 decode + VIDEO0 scanout with an Annex-B .h265 or
 *               fpvOS 0x80-framed record file (--width=W --height=H --fps=N --raw-hevc)
 *   stock       Restore DJI's stock O4 radio firmware (resets Sparrow2 + restarts dji_sdrs_agent)
 *   join        Link to a paired air unit: uplink replies, live video, OSD (fpvos_join.c)
 *   tx-cal      Measure the transmit timing (fpvos_cmd_txcal.c)
 *   ml-reply    Stand in for a Walksnail Moonlight VRX (fpvos_cmd_mlreply.c)
 *   ml-link     Take the Moonlight VRX's part in linking: own beacon, live messages (fpvos_cmd_mllink.c)
 *   osd-test    Made-up OSD in DJI's overlay, without the radio
 *   self-test   Verify MAC, WiMAX LDPC, air command, and rhythm tracker on device
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ar8030_osd.h"
#include "fpvos_osd_link.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "s2_loader.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "video_out.h"
#include "panel_out.h"
#include "radio_fpvos.h"

volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

typedef struct {
    fpvos_video_out *vout;
    uint32_t frame_us;
    uint64_t next_pts;
    uint32_t submitted;
    int follow; unsigned fps; int seconds;
} replay_ctx;

/* --pictures: an Annex B file picture by picture, over and over for 8 s, each `jitter` ms late at most, as over a radio */
static void replay_pictures(replay_ctx *rc, const uint8_t *d, size_t n, double jitter) {
    static size_t at[4096]; int pics = 0, slice = 1;
    for (size_t i = 0; i + 5 < n; i++) {
        if (d[i] || d[i + 1] || d[i + 2] != 1) continue;
        const int t = d[i + 3] >> 1 & 63;
        const int first = t < 32 ? d[i + 5] >> 7 : t == 32 || t == 33 || t == 34 || t == 35 || t == 39;   /* a picture's first slice, or what comes before it */
        if (first && slice && pics < 4095) at[pics++] = i && !d[i - 1] ? i - 1 : i;
        slice = t < 32;
        if (t < 32 && first) slice = 1;
        i += 2;
    }
    at[pics] = n;
    const double step = 1e6 / rc->fps, t0 = (double)mono_us() + 50000.0;
    const int all = (int)(rc->seconds * rc->fps);
    static struct { uint64_t pts; double taken; } was[256];     /* when the picture was `taken`, by our clock */
    double way = 0, way2 = 0, way_most = 0, wait = 0, shown_at = 0, pause = 0; int ways = 0, long_ = 0;
    double last = 0;
    uint64_t tp; uint32_t td, tn; double sum = 0, most = 0; int got = 0;           /* how long the decoder had each picture */
    for (int k = 0; k < all && !g_stop && pics; k++) {
        while (fpvos_video_timing(rc->vout, &tp, &td, &tn)) {
            sum += td / 1e3; got++; if (td / 1e3 > most) most = td / 1e3;
            for (int j = 0; j < 256; j++) if (was[j].pts == tp && k > all / 2) {     /* (the panel is locked by then) */
                const double at = (double)tp + td + tn, w = (at - was[j].taken) / 1e3;
                way += w; way2 += w * w; wait += tn / 1e3; ways++; if (w > way_most) way_most = w;
                if (shown_at > 0 && at - shown_at > pause) pause = at - shown_at;
                if (shown_at > 0 && at - shown_at > 1.5 * step) long_++;
                shown_at = at;
            }
        }
        double due = t0 + k * step + jitter * 1000.0 * (rand() / (RAND_MAX + 1.0));
        if (due < last) due = last;
        last = due;
        while ((double)mono_us() < due) usleep((useconds_t)(due - (double)mono_us() > 200 ? 200 : 20));
        const uint64_t pts = mono_us(); const int i = k % pics;
        was[k & 255].pts = pts; was[k & 255].taken = t0 + k * step;
        if (rc->follow) fpvos_video_captured(rc->vout, pts, 1000000u + (uint64_t)(k * step));
        if (fpvos_video_submit_au(rc->vout, d + at[i], at[i + 1] - at[i], pts) == 0) rc->submitted++;
        if (k == all / 4) { uint32_t s[5]; fpvos_video_stays(rc->vout, s); fpvos_video_handover(rc->vout, s); }
    }
    fprintf(stderr, "fpvos_view: in the decoder %.1f ms a picture (%d looked at), up to %.1f; %d given in %.2f s\n", got ? sum / got : 0.0, got, most, all, ((double)mono_us() - t0) / 1e6);
    if (ways) fprintf(stderr, "fpvos_view: second half: taken to panel %.1f ms (spread %.1f, most %.1f), of it ready to panel %.1f; %d pictures, %d pauses over one and a half pictures, longest %.1f ms\n", way / ways, sqrt(way2 / ways - way / ways * way / ways), way_most, wait / ways, ways, long_, pause / 1e3);
    uint32_t s[5], ho[3];
    fpvos_video_stays(rc->vout, s);
    fpvos_video_handover(rc->vout, ho);
    fprintf(stderr, "fpvos_view: refreshes missed %u, handed over too late %u, at most %d us after the plan\n", ho[0], ho[1], (int)ho[2]);
    fprintf(stderr, "fpvos_view: %d pictures in the file; on the panel for 1, 2, 3, 4, more refreshes: %u %u %u %u %u; held %d us\n", pics, s[0], s[1], s[2], s[3], s[4], fpvos_video_paced(rc->vout));
}

static int cmd_replay(int argc, char **argv) {
    if (argc < 3) {
        fprintf(stderr, "usage: fpvos_view replay <file> [--width=1280] [--height=720] [--fps=60] [--raw-hevc]\n");
        return 2;
    }
    const char *path = argv[2];
    int w = 1280, h = 720, fps = 60, raw_hevc = 0, follow = 0, pictures = 0, again = 0, w2 = 0, h2 = 0, seconds = 8; double jitter = 0; char then[256] = "";
    for (int i = 3; i < argc; i++) {
        if (!strncmp(argv[i], "--width=", 8)) w = atoi(argv[i] + 8);
        else if (!strncmp(argv[i], "--height=", 9)) h = atoi(argv[i] + 9);
        else if (!strncmp(argv[i], "--fps=", 6)) fps = atoi(argv[i] + 6);
        else if (!strcmp(argv[i], "--raw-hevc")) raw_hevc = 1;
        else if (!strcmp(argv[i], "--follow")) follow = 1;
        else if (!strcmp(argv[i], "--pace")) follow = 2;
        else if (!strcmp(argv[i], "--pictures")) pictures = 1;
        else if (!strncmp(argv[i], "--jitter=", 9)) jitter = atof(argv[i] + 9);
        else if (!strncmp(argv[i], "--then=", 7)) { if (sscanf(argv[i] + 7, "%255[^,],%d,%d", then, &w2, &h2) != 3) return 2; if (!again) again = 1; }   /* with --pictures: another film of another size, by turns */
        else if (!strncmp(argv[i], "--again=", 8)) again = atoi(argv[i] + 8);
        else if (!strncmp(argv[i], "--seconds=", 10)) seconds = atoi(argv[i] + 10);
    }
    if (fps < 1) fps = 60;
    if (!raw_hevc && !pictures) { fprintf(stderr, "fpvos_view: --raw-hevc or --pictures\n"); return 2; }

    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "fpvos_view: cannot open %s: %s\n", path, strerror(errno));
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long fsz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsz <= 0 || fsz > (16L << 20)) {
        fclose(f);
        fprintf(stderr, "fpvos_view: invalid file size %ld\n", fsz);
        return 1;
    }
    uint8_t *data = malloc((size_t)fsz);
    if (!data || fread(data, 1, (size_t)fsz, f) != (size_t)fsz) {
        free(data);
        fclose(f);
        fprintf(stderr, "fpvos_view: read failed\n");
        return 1;
    }
    fclose(f);

    fpvos_video_out *vout = fpvos_video_open(FPVOS_CODEC_HEVC, w, h, 1);
    if (!vout) {
        free(data);
        fprintf(stderr, "fpvos_view: VC8000D / VIDEO0 unavailable\n");
        return 1;
    }

    replay_ctx rc = { .vout = vout, .frame_us = (uint32_t)(1000000 / fps), .next_pts = mono_us(), .submitted = 0, .follow = follow, .fps = (unsigned)fps, .seconds = seconds > 0 && seconds <= 60 ? seconds : 8 };
    if (follow == 2) fpvos_video_pace(vout);
    if (follow == 1) fprintf(stderr, "fpvos_view: the panel %s\n", fpvos_video_follow(vout, (unsigned)fps) == 0 ? "follows" : "cannot follow");
    fprintf(stderr, "fpvos_view: replaying %s (%ld B, %dx%d @ %d fps, %s)\n",
            path, fsz, w, h, fps, pictures ? "picture by picture" : "raw-hevc");

    if (pictures) replay_pictures(&rc, data, (size_t)fsz, jitter);
    for (int k = 0; pictures && k < again && !g_stop; k++) {
        const int two = !(k & 1);
        FILE *g = fopen(two ? then : path, "rb");
        uint8_t *d2 = malloc(16u << 20);
        const size_t n2 = g && d2 ? fread(d2, 1, 16u << 20, g) : 0;
        if (g) fclose(g);
        uint32_t s1 = 0, s2 = 0, s3 = 0, s4 = 0;
        fpvos_video_stats(rc.vout, &s1, &s2, &s3, &s4);
        const uint64_t t = mono_us();
        rc.vout = vout = fpvos_video_again(rc.vout, FPVOS_CODEC_HEVC, two ? w2 : w, two ? h2 : h, 1);
        fprintf(stderr, "fpvos_view: before: decoded %u pushed %u; size %dx%d: decoder %s after %u ms\n", s1, s2, two ? w2 : w, two ? h2 : h, vout ? "open" : "NOT open", (unsigned)((mono_us() - t) / 1000u));
        if (!vout || !n2) return 1;
        if (follow == 2) fpvos_video_pace(vout);
        replay_pictures(&rc, d2, n2, jitter);
        free(d2);
    }
    while (raw_hevc && !pictures && !g_stop) {
        if (fpvos_video_submit_au(vout, data, (size_t)fsz, rc.next_pts) != 0) break;
        rc.submitted++;
        rc.next_pts += rc.frame_us;
        usleep(rc.frame_us);
    }

    uint32_t dec = 0, pushed = 0, recl = 0, errs = 0;
    fpvos_video_stats(vout, &dec, &pushed, &recl, &errs);
    fprintf(stderr, "fpvos_view: replay done (submitted=%u decoded=%u pushed=%u reclaimed=%u errors=%u)\n",
            rc.submitted, dec, pushed, recl, errs);

    fpvos_video_close(vout);
    free(data);
    return 0;
}

uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len) {
    char paths[2][384];
    int npaths = 0;

    char exe[320];
    ssize_t elen = readlink("/proc/self/exe", exe, sizeof exe - 1u);
    if (elen > 0) {
        exe[elen] = 0;
        char *slash = strrchr(exe, '/');
        if (slash) {
            *slash = 0; /* .../bin */
            char *parent = strrchr(exe, '/');
            if (parent) {
                *parent = 0; /* mod root */
                snprintf(paths[npaths++], sizeof paths[0], "%s/assets/%s", exe, rel_name);
            }
        }
    }
    snprintf(paths[npaths++], sizeof paths[0], TG_PATH_CURRENT "/mods/avatar/assets/%s", rel_name);

    for (int i = 0; i < npaths; i++) {
        FILE *f = fopen(paths[i], "rb");
        if (!f) continue;
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || (size_t)sz > max_len) { fclose(f); continue; }
        uint8_t *buf = malloc((size_t)sz);
        if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
            free(buf);
            fclose(f);
            continue;
        }
        fclose(f);
        *out_len = (size_t)sz;
        fprintf(stderr, "fpvos_view: loaded %s (%zu B)\n", paths[i], *out_len);
        return buf;
    }
    fprintf(stderr, "fpvos_view: missing asset %s\n", rel_name);
    return NULL;
}

uint8_t *fpvos_load_ap_image(size_t *out_len) {
    return load_asset_file("fpvos_ap.bin", (size_t)TG_S2DSP_AP_STANDALONE_MAX, out_len);
}

uint8_t *fpvos_load_l1c_image(size_t *out_len) {
    return load_asset_file("fpvos_l1c_standalone.bin", 65536u, out_len);
}

int fpvos_dsp_image_load(void) {
    size_t bl = 0u, il = 0u;
    uint8_t *b = load_asset_file("fpvos_dsp_boot.bin", 4096u, &bl), *im = load_asset_file("fpvos_dsp.bin", 0x30000u, &il);
    int rc = b && im ? s2_bridge_dsp_image(b, bl, im, il) : -1;
    if (rc != 0) fprintf(stderr, "fpvos_view: could not stage the DSP image\n");
    free(b);
    free(im);
    return rc;
}

const char *fpvos_run_root(void) {
    const char *r = getenv("TG_RUN_ROOT");
    return r && *r ? r : TG_PATH_RUN;
}

/* Bench: a made-up OSD in DJI's overlay for a while, without radio or picture. */
static int cmd_osd_test(int argc, char **argv) {
    const int seconds = argc > 2 ? atoi(argv[2]) : 20;
    fpvos_osd_link l;
    if (fpvos_osd_link_open(&l, fpvos_run_root()) != 0) return 1;
    int taken = 0;
    for (int t = 0; t < seconds * 10 && !g_stop; t++) {
        ar8030_osd_screen s;
        char line[AR8030_OSD_COLS + 1];
        memset(&s, 0, sizeof s);
        memset(s.cell[0], '-', sizeof s.cell[0]);
        memset(s.cell[AR8030_OSD_ROWS - 1], '-', sizeof s.cell[0]);
        int n = snprintf(line, sizeof line, "FPVOS OSD TEST %d.%d", t / 10, t % 10);
        memcpy(&s.cell[4][15], line, (size_t)n);
        struct timespec now;                    /* how old is what the panel shows: compare with the clock when it is captured */
        clock_gettime(CLOCK_BOOTTIME, &now);
        n = snprintf(line, sizeof line, "%05d.%02d", (int)(now.tv_sec % 100000), (int)(now.tv_nsec / 10000000));
        memcpy(&s.cell[2][10], line, (size_t)n);
        for (int c = 0x20; c < 0x100; c++) s.cell[7 + (c - 0x20) / 32][10 + c % 32] = (uint8_t)c; /* the font */
        fpvos_osd_link_screen(&l, &s);
        if (t % 10 == 0) taken = fpvos_osd_link_tick(&l, -1, -1); /* (no values: DJI's signs for them would stay until its UI starts again) */
        usleep(100000);
    }
    fpvos_osd_link_close(&l);
    printf("osd-test: %s\n", taken ? "the preload took the screens" : "no preload listening");
    return taken ? 0 : 1;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    const char *cmd = (argc > 1) ? argv[1] : "";

    if (!strcmp(cmd, "replay")) return cmd_replay(argc, argv);
    if (!strcmp(cmd, "panel-guard")) return panel_out_guard_main(fpvos_video_panel_reset);
    if (!strcmp(cmd, "osd-test")) return cmd_osd_test(argc, argv);

    const int stock = !strcmp(cmd, "stock");
    if (stock || !strcmp(cmd, "ml-link")) {
        const char *why = NULL;
        if (stock && radio_fpvos(fpvos_run_root())) return fpvos_radio_stock() == 0 ? 0 : 1;   /* nothing to put back: fpvOS will */
        if (fpvos_radio_claim(&why) != 0) {
            fprintf(stderr, "fpvos_view: %s\n", why);
            return 1;
        }
        return !stock ? cmd_ml_link(argc, argv) : fpvos_radio_stock() == 0 ? 0 : 1;
    }

    fprintf(stderr, "usage: fpvos_view ml-link|stock|replay <file>|osd-test\n");
    return 2;
}
