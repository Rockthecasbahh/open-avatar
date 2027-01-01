/* Host adapter, never staged. Exercise the N3 branch of Avatar video_out.c
 * with a hardware-only VT decoder. The sink is a 60 Hz model, NOT a panel.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "codec.h"
#include <assert.h>
#include "../service/video_out.c"
#include "../n3/device.c"
#include "../n3/session.c"

static struct {
    vdec_open_cfg_t cfg;
    disp_pop_cb pop;
    void *owner;
    av_decoder *vt;
    int w, h, codec, damaged, busy, aborted, acquired, releases;
    int revoke, rival, plane_busy, attempts;
    unsigned in, out, next, pending, last;
    uint64_t vsync, decode[AV_FRAMES], pts[AV_FRAMES], handoff[AV_FRAMES];
    void *frames[N_FRAME_BUFS], *shown;
    pthread_mutex_t lock;
    const char *snap;
} mac = { .lock = PTHREAD_MUTEX_INITIALIZER };

static unsigned marker(const unsigned char *y, unsigned stride, int scaled) {
    int factor = scaled ? 3 : 2;
    unsigned n = 0;
    for (unsigned i = 0; i < 8; ++i) {
        unsigned z = y[144*factor/2 * stride + (80+32*i)*factor/2];
        assert(z < 40 || z > 210);
        n = n*2 + (z > 128);
    }
    return n;
}

/* Replace only the board-specific allocation, decode, scaler and display
 * calls. The real pool, queue, scaler thread, frame cycle and drain run. */
int avatar_decoder_idle(void) { return !mac.busy && !viewer_conflict("run", "analog"); }
static int device_open(const char *name, void *config, void **out) {
    if (!strcmp(name, "/dev/vdec0")) {
        assert(mac.acquired && !mac.vt);
        mac.cfg = *(vdec_open_cfg_t *)config;
        assert(mac.cfg.codec == (unsigned)mac.codec);
        mac.vt = av_decoder_open(mac.codec, mac.w, mac.h);
        if (!mac.vt) return -1;
    } else assert(!strcmp(name, "/dev/ion0") || !strcmp(name, "/dev/dji_display"));
    *out = &mac;
    return 0;
}
static int device_start(void *dev, void *cfg) {
    assert(dev == &mac);
    if (mac.rival && !mac.vt) {
        /* A different viewer starts after VIDEO0 was acquired but before VDEC. */
        assert(mac.acquired && !mkdir("analog", 0700));
        int fd = open("analog/service.lock", O_RDWR | O_CREAT, 0600);
        assert(fd >= 0 && !flock(fd, LOCK_EX | LOCK_NB));
    }
    if (mac.vt) {
        vdec_start_cfg_t *d = cfg;
        assert(d->no_reorder && d->stride_align == 256 && d->pool->nframes == N_FRAME_BUFS);
    }
    return 0;
}
static int alloc_mem(void *dev, void **p, uint32_t size, uint32_t align, uint32_t a, uint32_t b) {
    assert(dev == &mac && !a && !b);
    return posix_memalign(p, align, size);
}
static int map_mem(void *mem, void **va) { *va = mem; return !mem; }
static int display_open(void *dev, void **disp, uint8_t vop) {
    assert(!vop && dev == &mac); *disp = dev; return 0;
}
static int acquire(void *disp, uint8_t mode, int8_t *plane) {
    assert(disp == &mac && !mac.acquired && mode == 6 && *plane == 4);
    ++mac.attempts;
    if (mac.plane_busy) return -1;
    mac.acquired = 1;
    return 0;
}
static int blend(void *disp, int8_t plane, void *cfg) {
    disp_blend_t *b = cfg;
    return !(disp == &mac && plane == 4 && b->enable && !b->hoffset && !b->voffset);
}
static int cycle(void *disp, int8_t plane, disp_pop_cb cb, void *user) {
    assert(disp == &mac && plane == 4); mac.pop = cb; mac.owner = user; return 0;
}
static int release(void *disp, int8_t plane) {
    assert(mac.acquired && plane == 4 && disp == &mac);
    mac.acquired = 0; ++mac.releases;
    return 0;
}
static int refresh(void *disp) {
    assert(disp == &mac);
    if (!mac.vsync) mac.vsync = mono_us() + 8333;
    uint64_t now = mono_us();
    if (mac.vsync > now) usleep((useconds_t)(mac.vsync - now));
    mac.vsync += 16667;
    return 0;
}
static int push(void *disp, int8_t plane, void *desc) {
    assert(mac.acquired && plane == 4 && disp == &mac && U32(desc, FRM_W) == 1920 && U32(desc, FRM_H) == 1080);
    unsigned char *y = PTR(desc, FRM_MEM);
    unsigned stride = U32(desc, FRM_STRIDE), n = marker(y, stride, mac.h == 720);
    assert(n < AV_FRAMES && (!mac.out || mac.last < n || (mac.last == 119 && !n)));
    if (mac.damaged) assert(n < 17 || n >= 30);
    if (n == 1) {
        fpvos_video_out *v = mac.owner;
        pthread_mutex_lock(&v->mu);
        assert(v->timing_tail != 0); /* first refresh observed before the second AU */
        pthread_mutex_unlock(&v->mu);
    }
    mac.handoff[n] = mono_us() - mac.pts[n];
    mac.last = n;
    ++mac.out;
    if (mac.snap && n == 64) {
        FILE *f = fopen(mac.snap, "wb"); assert(f);
        for (int i = 0; i < 1620; ++i) assert(fwrite(y + stride*i, 1, 1920, f) == 1920);
        assert(!fclose(f));
    }
    if (mac.shown) mac.pop(disp, plane, mac.shown, mac.owner);
    mac.shown = desc;
    return 0;
}
static int decode(void *dev, void *arg) {
    assert(dev == &mac);
    void **request = arg;
    pthread_mutex_lock(&mac.lock);
    if (request[0]) {
        assert(!request[1] && mac.pending < N_FRAME_BUFS);
        for (unsigned i = 0; i < mac.pending; ++i) assert(mac.frames[i] != request[0]);
        mac.frames[mac.pending++] = request[0];
        pthread_mutex_unlock(&mac.lock);
        return 0;
    }
    assert(mac.pending);
    void *fb = mac.frames[--mac.pending], *s = request[1];
    pthread_mutex_unlock(&mac.lock);
    unsigned n = mac.next++ % AV_FRAMES;
    if (mac.damaged && n == 17) { n = 30; mac.next = 31; }
    assert(n < AV_FRAMES && U32(s, STRM_H) == (unsigned)mac.h);
    uint64_t pts = U64(s, STRM_PTS), t = mono_us();
    if (av_decoder_submit(mac.vt, PTR(s, STRM_MEM), U32(s, STRM_LEN), n)) return -1;
    av_picture p;
    if (av_decoder_take(mac.vt, &p) != 1) return -1;
    mac.decode[n] = mono_us() - t;
    assert(marker(p.y, p.y_stride, 0) == n);
    unsigned char *out = PTR(fb, FRM_MEM);
    unsigned stride = U32(fb, FRM_STRIDE);
    for (int i = 0; i < p.height; ++i) memcpy(out + i*stride, p.y + i*p.y_stride, p.width);
    out += U32(fb, FRM_UV_OFF);
    for (int i = 0; i < p.height/2; ++i) memcpy(out + i*stride, p.uv + i*p.uv_stride, p.width);
    av_decoder_release(mac.vt);
    U32(fb, FRM_VALID_A) = stride*mac.h;
    U32(fb, FRM_VALID_B) = stride*mac.h/2;
    U64(fb, FRM_PTS) = pts;
    mac.pts[n] = pts;
    ++mac.in;
    typedef int (*callback)(void *, void *);
    ((callback)mac.cfg.strm_empty_cb)(mac.cfg.user[0], s);
    return ((callback)mac.cfg.frame_full_cb)(mac.cfg.user[2], fb);
}

/* The Mac has no DJI C2D. Keep chroma pairs together at 3:2. */
int fpvos_enlarge_open(fpvos_enlarge *e, void *hal) {
    (void)hal; memset(e, 0, sizeof *e); return mac.h == 720 ? 0 : -1;
}
int fpvos_enlarge_picture(fpvos_enlarge *e, void *to, void *from) {
    uint64_t start = mono_us();
    for (int uv = 0; uv <= 1; ++uv) {
        const unsigned char *src = PTR(from, FRM_MEM);
        unsigned char *dst = PTR(to, FRM_MEM);
        if (uv) { src += U32(from, FRM_UV_OFF); dst += U32(to, FRM_UV_OFF); }
        for (int y = 0; y < (uv ? 540 : 1080); ++y) {
            const unsigned char *row = src + y*2/3 * U32(from, FRM_STRIDE);
            if (y % 3 == 1) {
                memcpy(dst, dst - U32(to, FRM_STRIDE), 1920);
            } else if (uv) {
                for (int x = 0; x < 320; ++x) {
                    memcpy(dst + 6*x, row + 4*x, 2);
                    memcpy(dst + 6*x + 2, row + 4*x, 4);
                }
            } else {
                for (int x = 0; x < 640; ++x) {
                    dst[3*x] = dst[3*x+1] = row[2*x];
                    dst[3*x+2] = row[2*x+1];
                }
            }
            dst += U32(to, FRM_STRIDE);
        }
    }
    uint32_t elapsed = (uint32_t)(mono_us()-start);
    ++e->n; e->us_sum += elapsed; if (elapsed > e->us_worst) e->us_worst = elapsed;
    return 0;
}
static int wait_key(void *ctx, int ms) {
    (void)ctx;
    if (ms > 0) usleep((useconds_t)ms * 1000);
    return (mac.revoke && mac.acquired) || (mac.aborted && mac.in >= 6);
}

static void controller(void) {
    av_hold hold = {0};
    assert(av_step(&hold, 1, AV_ACTIVE, 0, 0) == AV_REFUSE && !hold.owned);
    assert(av_step(&hold, 1, -1, 0, 1) == AV_REFUSE && !hold.owned);
    assert(av_step(&hold, 1, AV_SAVER, 0, 1) == AV_TAKE && !hold.confirmed);
    assert(av_step(&hold, 1, AV_BUSY, 0, 1) == AV_CONFIRM && hold.confirmed);
    assert(av_step(&hold, 0, AV_BUSY, 0, 0) == AV_LEAVE && !hold.owned);
    assert(av_step(&hold, 1, AV_ACTIVE, 0, 1) == AV_TAKE);
    assert(av_step(&hold, 1, AV_BUSY, 0, 1) == AV_CONFIRM);
    assert(av_step(&hold, 1, AV_ACTIVE, 0, 1) == AV_REFUSE);
    assert(av_step(&hold, 0, AV_BUSY, 0, 0) == AV_KEEP_STATE && !hold.owned);
    assert(av_step(&hold, 1, AV_BUSY, 0, 1) == AV_CONFIRM && !hold.owned);
    assert(av_step(&hold, 0, AV_BUSY, 0, 0) == AV_KEEP_STATE);
    assert(av_step(&hold, 1, AV_ACTIVE, 0, 1) == AV_TAKE);
    assert(av_step(&hold, 0, AV_BUSY, 1, 0) == AV_KEEP_STATE && !hold.owned);
    assert(av_fresh(1999, 1000) && !av_fresh(2000, 1000) && !av_fresh(100, 101));
    assert(compatible("zv300", "e3t_zv300", "10.00.69.07", "41539"));
    assert(!compatible("zv300", "e3t_zv300", "10.00.69.07", "41538"));
    assert(!mkdir("run",0700) && !mkdir("run/avatar",0700));
    viewer v;
    assert(!admit(&v, "run", "analog") && v.fd >= 0 && !v.play && !v.clip);
    assert(!mkdir("analog", 0700) && !close(open("analog/flying", O_CREAT | O_WRONLY, 0600)));
    assert(!avatar_decoder_idle());
    assert(!unlink("analog/flying") && avatar_decoder_idle());
    tg_ui *ui = tg_ui_open_canvas("avatar"); assert(ui);
    draw_clip(&v, ui, 0);
    for (unsigned i=1; i<=4; ++i) { assert(!key(&v, TG_UI_RIGHT, i)); assert(v.clip == i%4 && !v.play); }
    assert(!key(&v, TG_UI_OK, 50) && v.opened);
    assert(!key(&v, TG_UI_UP, 600) && !v.play);
    assert(!key(&v, TG_UI_BACK, 1300) && !v.opened);
    assert(!key(&v, TG_UI_LEFT, 1400) && v.clip == 3 && !v.play);
    assert(!key(&v, TG_UI_UP, 1510) && v.play == 1 && !mac.vt);
    assert(!key(&v, TG_UI_DOWN, 1610) && v.play == AV_SOAK_LOOPS && !mac.vt);
    tg_ui_close(ui); close(v.fd);
    assert(!mkdir("proc",0700) && !mkdir("proc/1",0700) && !mkdir("proc/1/fd",0700));
    assert(!idle_at("missing", "/dev/null") && !idle_at("proc", "missing"));
    assert(idle_at("proc", "/dev/null"));
    assert(!symlink("/dev/null", "proc/1/fd/8") && !idle_at("proc", "/dev/null"));
    /* A newer 720p picture supersedes an unscaled one. It was never pushed. */
    fpvos_video_out out = { .big = 1, .mu = PTHREAD_MUTEX_INITIALIZER,
        .big_cv = PTHREAD_COND_INITIALIZER, .ret_cv = PTHREAD_COND_INITIALIZER };
    uint64_t older[FRM_DESC_SZ/8] = {0}, newer[FRM_DESC_SZ/8] = {0};
    out.todo = older;
    U32(newer, FRM_VALID_A) = U32(newer, FRM_VALID_B) = 1;
    assert(!cb_frame_full(&out, newer) && out.todo == newer);
    unsigned pushed, skipped;
    fpvos_video_stats(&out, NULL, &pushed, &skipped, NULL);
    assert(!pushed && skipped == 1 && avatar_before_display(&out) == 1);
    assert(out.ret_n == 1 && out.ret_q[0] == older);
    pthread_cond_destroy(&out.ret_cv);
    pthread_cond_destroy(&out.big_cv);
    pthread_mutex_destroy(&out.mu);
    puts("PASS controller: explicit start, version, Back, armed, busy and unknown device");
}

/* Bypass the CRC layer only on the host: give VT a truncated VCL NAL
 * after a clean IDR, and verify exact output at the next closed GOP. */
static void broken_slice(const char *file) {
    FILE *f = fopen(file, "rb"); assert(f && !fseek(f, 24, SEEK_SET));
    av_decoder *vt = av_decoder_open(mac.codec, mac.w, mac.h); assert(vt);
    unsigned char *au = malloc(1u<<20); assert(au);
    for (unsigned i = 0; i <= 30; ++i) {
        uint32_t h[3]; assert(fread(h, sizeof h, 1, f) == 1 && h[0] <= (1u<<20));
        assert(fread(au, 1, h[0], f) == h[0]);
        if (i > 1 && i != 30) continue;
        size_t len = h[0];
        if (i == 1) {
            unsigned off = 3;
            while (off + 4 < len && (au[off] || au[off+1] || au[off+2] != 1)) ++off;
            assert(off + 6 < len);
            len = off + 4 + mac.codec;
        }
        int r = av_decoder_submit(vt, au, len, i);
        av_picture pic;
        if (i == 1) printf("truncated slice result=%s\n", r ? "rejected" : "concealed");
        else assert(!r && av_decoder_take(vt, &pic) == 1 && marker(pic.y, pic.y_stride, 0) == i);
        av_decoder_release(vt);
    }
    av_decoder_close(vt); fclose(f); free(au);
    puts("PASS actual VT slice damage, decoded IDR=30");
}

int main(int argc, char **argv) {
    if (argc == 1) { controller(); return 0; }
    assert(argc >= 4);
    unsigned clip = (unsigned)atoi(argv[2]); assert(clip < 4);
    mac.codec = clip / 2; mac.w = clip%2 ? 1920 : 1280; mac.h = clip%2 ? 1080 : 720;
    if (!strcmp(argv[3], "slice")) { broken_slice(argv[1]); return 0; }
    mac.damaged = !strcmp(argv[3], "crc"); mac.busy = !strcmp(argv[3], "busy");
    mac.aborted = !strcmp(argv[3], "back"); mac.snap = argc > 4 ? argv[4] : NULL;
    mac.revoke = !strcmp(argv[3], "revoke");
    mac.rival = !strcmp(argv[3], "rival");
    mac.plane_busy = !strcmp(argv[3], "plane-busy");
    H.loaded = 1; H.device_open = device_open; H.device_start = device_start;
    H.mem_alloc = alloc_mem; H.mem_map = map_mem; H.decstrm = decode;
    H.display_open = display_open; H.aquire_plane = acquire; H.release_plane = release;
    H.reg_pop_cb = cycle; H.push_frame = push; H.blending_set = blend; H.wait_sync = refresh;
    unsigned loops = !strcmp(argv[3], "loop") ? 2 : 1;
    int rc = avatar_play(argv[1], clip, loops, wait_key, NULL);
    if (mac.revoke || mac.rival || mac.plane_busy) {
        assert(rc && !mac.vt && !mac.acquired && mac.attempts == 1 && mac.releases == !mac.plane_busy);
        puts("PASS refused before VDEC and left VIDEO0 free");
        return 0;
    }
    if (mac.busy || !strcmp(argv[3], "invalid")) {
        assert(rc && !mac.vt && !mac.acquired && !mac.releases);
        puts("PASS refused before hardware open"); return 0;
    }
    if (rc) return rc;
    assert(mac.releases == 1 && !mac.acquired && mac.vt);
    assert(mac.in == (mac.aborted ? 6 : mac.damaged ? 107 : loops * AV_FRAMES));
    assert(mac.out && mac.out <= mac.in);
    if (!mac.aborted) assert(mac.last == 119);
    printf("VT hardware=verified input=%u output=%u missing_at_sink=%u last=%u\n", mac.in, mac.out, mac.in-mac.out, mac.last);
    for (unsigned i=0; i < AV_FRAMES; ++i) if (mac.decode[i])
        printf("VT_FRAME %u %llu %llu\n", i, (unsigned long long)mac.decode[i], (unsigned long long)mac.handoff[i]);
    av_decoder_close(mac.vt);
    return 0;
}
