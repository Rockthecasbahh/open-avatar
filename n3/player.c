/* Offline Annex B source for Avatar's actual video_out.c. No transport,
 * reconfiguration or fallback. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "player.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#ifdef __ANDROID__
#include "tgc.h"
#include "tg_contract.h"
#define REPORT(...) tgc_log('I', "avatar", __VA_ARGS__)
#else
#define REPORT(...) do { printf(__VA_ARGS__); putchar('\n'); } while (0)
#endif

const char *const avatar_clips[] = { "H.264 720p60", "H.264 1080p60", "HEVC 720p60", "HEVC 1080p60" };
static const char *const names[] = { "avc720.avt", "avc1080.avt", "hevc720.avt", "hevc1080.avt" };

static uint64_t now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

/* NDK mods may not link libz. CRC is a damage detector, not authentication. */
static uint32_t checksum(const unsigned char *p, size_t size) {
    uint32_t c = ~0u;
    while (size--) {
        c ^= *p++;
        for (int i = 0; i < 8; ++i) c = (c >> 1) ^ (0xedb88320u & -(c & 1u));
    }
    return ~c;
}

static int compare(const void *a, const void *b) {
    unsigned x = *(const unsigned *)a, y = *(const unsigned *)b;
    return (x > y) - (x < y);
}

static void latency(const char *name, unsigned *values, unsigned count) {
    if (!count) { REPORT("%s_us unavailable", name); return; }
    qsort(values, count, sizeof *values, compare);
    REPORT("%s_us n=%u p50=%u p95=%u max=%u", name, count, values[(count-1)/2],
           values[(95*count-1)/100], values[count-1]);
}

static int resources(const char *when) {
    struct rusage r;
    if (when && !getrusage(RUSAGE_SELF, &r)) {
        long rss = r.ru_maxrss;
#ifdef __APPLE__
        rss /= 1024;
#endif
        REPORT("%s peak_rss_KiB=%ld cpu_us=%lld", when, rss,
               (r.ru_utime.tv_sec + r.ru_stime.tv_sec)*1000000LL + r.ru_utime.tv_usec + r.ru_stime.tv_usec);
    }
#ifdef __ANDROID__
    /* Same read-only monitor as core.settings: never start a stopped sensor. */
    char path[256];
    int start = 0, temp[8], n = 0;
    FILE *f = fopen(TG_PATH_SOC_MONITOR "/start", "r");
    if (f) { if (fscanf(f, "%d", &start) != 1) start = 0; fclose(f); }
    while (start && n < 8) {
        snprintf(path, sizeof path, TG_PATH_SOC_MONITOR "/temp%d", n);
        f = fopen(path, "r");
        if (!f) break;
        int ok = fscanf(f, "%d", &temp[n]);
        fclose(f);
        if (ok != 1 || temp[n] < 0) break;
        ++n;
    }
    if (n != 5) { REPORT("SoC sensors unavailable: %d/5", n); return 0; }
    qsort(temp, n, sizeof *temp, compare);
    if (when) REPORT("%s SoC_mC median=%d max=%d", when, (temp[(n-1)/2]+temp[n/2])/2, temp[n-1]);
    if (temp[0] <= 0 || temp[n-1] >= 80000) {
        REPORT("SoC outside diagnostic limits min=%d max=%d", temp[0], temp[n-1]);
        return 0;
    }
#endif
    return 1;
}

/* AVT1 is little-endian on both arm64 targets. Verify framing before touching
 * the HAL. Only the four immutable assets in the mod are selectable. */
typedef struct { uint32_t len, idr, crc; } record;
static int inspect(FILE *f, int codec, int w, int h, size_t *largest) {
    uint32_t hdr[6];
    if (!f || fread(hdr, sizeof hdr, 1, f) != 1 || memcmp(hdr, "AVT1", 4) ||
        hdr[1] != (unsigned)codec || hdr[2] != (unsigned)w || hdr[3] != (unsigned)h ||
        hdr[4] != 60 || hdr[5] != AV_FRAMES) return -1;
    if (fseek(f, 0, SEEK_END)) return -1;
    long end = ftell(f);
    if (end < 24 || end > 8*1024*1024 || fseek(f, 24, SEEK_SET)) return -1;
    for (unsigned i = 0; i < AV_FRAMES; ++i) {
        record r;
        if (fread(&r, sizeof r, 1, f) != 1 || r.len < 6 || r.len > (1u<<20) ||
            r.idr != (i % 30 == 0) || fseek(f, r.len, SEEK_CUR)) return -1;
        if (*largest < r.len) *largest = r.len;
    }
    return ftell(f) == end ? fseek(f, 24, SEEK_SET) : -1;
}

int avatar_play(const char *assets, unsigned clip, unsigned loops, avatar_wait stop, void *ctx) {
    if (!loops || loops > AV_SOAK_LOOPS) return 1;
    const unsigned total = loops * AV_FRAMES;
    char path[1024];
    if (clip >= AV_CLIPS || snprintf(path, sizeof path, "%s/%s", assets, names[clip]) >= (int)sizeof path) return 1;
    const int codec = clip / 2, w = clip % 2 ? 1920 : 1280, h = clip % 2 ? 1080 : 720;
    FILE *f = fopen(path, "rb");
    size_t largest = 0;
    unsigned char *data = NULL;
    unsigned *samples = NULL;
    fpvos_video_out *v = NULL;
    int rc = 1;
    if (inspect(f, codec, w, h, &largest) || !(data = malloc(largest)) ||
        !(samples = malloc(3 * total * sizeof *samples))) {
        REPORT("%s: invalid or missing AVT1 file / insufficient memory", names[clip]);
        goto done;
    }
    if (!avatar_decoder_idle()) { REPORT("VDEC busy or unknown; playback refused"); goto done; }
    if (!resources("start")) goto done;
    const uint64_t begin = now_us();
#ifdef __ANDROID__
    const int lease = 1;
#else
    const int lease = 0;
#endif
    if (stop(ctx, 0)) goto done;
    v = avatar_video_open(codec, w, h, lease, stop, ctx);
    if (!v) { REPORT("VDEC/display unavailable; no fallback"); goto done; }
    unsigned submitted = 0, bad = 0, withheld = 0, resumed = 0, late = 0;
    unsigned decoded = 0, pushed = 0, skipped = 0, errors = 0;
    int need_idr = 0, aborted = 0;
    const uint64_t base = now_us();
    uint64_t epoch = base;
    unsigned *dec = samples, *ready = dec + total, *refresh = ready + total, nd = 0, nr = 0;
    uint64_t pts_out;
    for (unsigned i = 0; i < total; ++i) {
        if (i && i % 60 == 0) {
            /* Drain the 128-entry timing ring without stopping the decoder.
             * The next closed GOP continues on the same monotonic clock. */
            while (nr < total && fpvos_video_timing(v, &pts_out, &ready[nr], &refresh[nr])) ++nr;
            if (i % 600 == 0) REPORT("progress au=%u refresh=%u late=%u", i, nr, late);
            if (!resources(i % 600 == 0 ? "sample" : NULL)) goto done;
            if (i % AV_FRAMES == 0 && fseek(f, 24, SEEK_SET)) {
                REPORT("cannot rewind AVT1 at AU %u", i);
                goto done;
            }
        }
        record r;
        if (fread(&r, sizeof r, 1, f) != 1 || r.len < 6 || r.len > largest || r.idr != (i%30 == 0) ||
            fread(data, 1, r.len, f) != r.len) { REPORT("AVT1 changed during playback"); goto done; }
        const int valid = checksum(data, r.len) == r.crc;
        const uint64_t due = epoch + (uint64_t)i * 1000000 / 60;
        for (;;) {
            uint64_t t = now_us();
            if (stop(ctx, t >= due ? 0 : (int)((due-t+999)/1000))) { aborted = 1; break; }
            if (now_us() >= due) break;
        }
        if (aborted) break;
        fpvos_video_stats(v, &decoded, NULL, NULL, &errors);
        if (errors || submitted > decoded + 10) { REPORT("HAL error or stalled VDEC at AU %u", i); goto done; }
        if (!valid) { ++bad; need_idr = 1; continue; }
        if (need_idr && !r.idr) { ++withheld; continue; }
        if (need_idr) { resumed = i; need_idr = 0; }
        const uint64_t pts = now_us();
        if (pts > due + 16667) ++late;
        if (fpvos_video_submit_au(v, data, r.len, pts)) { REPORT("submit failed at AU %u", i); goto done; }
        ++submitted;
        /* A cold decoder takes several frame periods. Do not send a burst
         * to catch up with the pre-roll. Align subsequent AUs to the first
         * actual refresh after a picture arrived, not the decoder open. */
        if (submitted == 1) {
            uint64_t first;
            while (!fpvos_video_timing(v, &first, ready, refresh)) {
                if (now_us() - pts > 350000) { REPORT("first picture timed out"); goto done; }
                if (stop(ctx, 2)) { aborted = 1; break; }
            }
            if (aborted) break;
            if (first != pts) { REPORT("first picture timestamp mismatch"); goto done; }
            nr = 1;
            epoch = first + ready[0] + refresh[0] - (uint64_t)(i+1)*1000000/60;
        }
    }
    /* Drain the asynchronous decoder, scaler and last refresh, but never
     * wait for a frame that was discarded in favour of a newer one. */
    uint64_t deadline = now_us() + 350000;
    while (!aborted && now_us() < deadline) {
        fpvos_video_stats(v, &decoded, &pushed, &skipped, &errors);
        if (errors || (submitted == decoded && pushed + avatar_before_display(v) >= decoded)) break;
        aborted = stop(ctx, 3);
    }
    if (!aborted) aborted = stop(ctx, 34);
    fpvos_video_stats(v, &decoded, &pushed, &skipped, &errors);
    for (unsigned i = 0; i < decoded && i < total; ++i) {
        unsigned us = avatar_decode_us(v, i);
        if (us) dec[nd++] = us;
    }
    while (nr < total && fpvos_video_timing(v, &pts_out, &ready[nr], &refresh[nr])) ++nr;
    REPORT("%s submit=%u decoded=%u pushed=%u refresh=%u skip=%u before_display=%u late=%u crc=%u withheld=%u resumed=%u errors=%u abort=%d",
           names[clip], submitted, decoded, pushed, nr, skipped, avatar_before_display(v), late, bad, withheld, resumed, errors, aborted);
    REPORT("open_us=%llu elapsed_us=%llu", (unsigned long long)(base-begin), (unsigned long long)(now_us()-begin));
    latency("decode", dec, nd);
    latency("submit_to_ready", ready, nr);
    latency("ready_to_refresh", refresh, nr);
    rc = !aborted && (errors || !nr || need_idr || decoded != submitted || pushed != decoded);
done:
    if (v) { fpvos_video_close(v); resources("finish"); }
    free(samples);
    free(data);
    if (f) fclose(f);
    return rc;
}
