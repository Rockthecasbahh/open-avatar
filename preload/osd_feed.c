/*
 * osd_feed.c — the air unit's OSD in DJI's own overlay.
 *
 * fpvos_view sends every screen over a socket (fpvos_osd_link.h). A thread here turns it into the events an O4 air
 * unit would send and calls DisplayPortProcess with them, which queues the picture for the UI thread itself. No O4
 * events come meanwhile: fpvos_view has the radio.
 *
 * One screen at a time. DJI's UI takes one message a round from its queue (MwMsgProcess), a screen is several, and with
 * the processor busy (50 Mbps) the rounds are few: seen on the goggles, the OSD on the panel was 8 s old and fell further
 * behind. So the queue is counted at both ends, the newest screen goes in when it is empty (those in between are left
 * out), and the UI thread takes all of a screen in one round.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "displayport_feed.h"
#include "fpvos_osd_link.h"
#include "osd.h"
#include "tg_fpvos_contract.h"

#define TICK_MS 250
#define STUCK_MS 1500                   /* nothing taken for so long: our count is wrong, go on without it */

static const tg_host *H;
static int g_sock = -1;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* ---- DJI's queue, counted: what is pushed (the feed thread, and DJI's timer) and what the UI thread has taken ---- */

static int g_wake = -1;                 /* eventfd: the queue is empty again */
static int g_in, g_out;                 /* atomic */
static int64_t g_from;                  /* atomic: when the screen that is in the queue came to us, 0: none */
static int g_age_n, g_age_sum, g_age_max; /* ms from there until the UI takes it. UI thread; the feed thread reads and clears them */

#define EXPORT __attribute__((visibility("default")))
#define QUEUE_ENDS(name, what) \
    EXPORT int name##_Push(const void *data) { \
        static int (*real)(const void *); \
        if (!real) *(void **)&real = dlsym(RTLD_NEXT, #name "_Push"); \
        if (!real) return -1; \
        __atomic_add_fetch(&g_in, 1, __ATOMIC_ACQ_REL); \
        const int r = real(data); \
        if (r < 0) __atomic_sub_fetch(&g_in, 1, __ATOMIC_ACQ_REL); \
        return r; \
    } \
    EXPORT void name##_Update_##what(void *self) {          /* the last thing it does with a message */ \
        static void (*real)(void *); \
        if (!real) *(void **)&real = dlsym(RTLD_NEXT, #name "_Update_" #what); \
        if (real) real(self); \
        taken(); \
    }
static void taken(void) {
    const uint64_t one = 1;
    if (__atomic_add_fetch(&g_out, 1, __ATOMIC_ACQ_REL) - __atomic_load_n(&g_in, __ATOMIC_ACQUIRE) < 0) return;
    const int64_t from = __atomic_exchange_n(&g_from, 0, __ATOMIC_ACQ_REL);
    if (from) {
        const int age = (int)(mono_ms() - from);
        g_age_n++;
        g_age_sum += age;
        if (age > g_age_max) g_age_max = age;
    }
    if (g_wake >= 0) (void)!write(g_wake, &one, sizeof one);
}
QUEUE_ENDS(DeviceExternalFlycontrolDisplayPortRows, DisplayPortRows)
QUEUE_ENDS(DeviceExternalFlycontrolDisplayPortCmd, DisplayPortCmd)

/* UI thread, between two batches of its signals: the messages up to the end of the screen, which it would take one a round */
#define TAKE_MAX 64
static int (*g_take)(void);
static void take_all(void *arg) {
    (void)arg;
    for (int i = 0; i < TAKE_MAX && __atomic_load_n(&g_in, __ATOMIC_ACQUIRE) - __atomic_load_n(&g_out, __ATOMIC_ACQUIRE) > 0; i++) (void)g_take();
}

/* Feed thread: 1 if DJI's UI has taken all of it */
static int queue_empty(int64_t now) {
    static int seen;
    static int64_t since;
    const int out = __atomic_load_n(&g_out, __ATOMIC_ACQUIRE), in = __atomic_load_n(&g_in, __ATOMIC_ACQUIRE);
    if (in - out <= 0) { seen = out; since = now; return 1; }
    if (out != seen) { seen = out; since = now; }
    if (now - since < STUCK_MS) return 0;
    __atomic_store_n(&g_in, out, __ATOMIC_RELEASE);
    TG_LOG(H, TG_WARN, "OSD: %d of the UI's messages were not taken for %d ms", in - out, STUCK_MS);
    since = now;
    return 1;
}

static void *feed_thread(void *arg) {
    (void)arg;
    static fpvos_osd_msg m;
    dp_process_fn process = NULL;
    int on = 0, ui = 0, told = 0, linked = 0;
    int pending = 0;                    /* m holds a screen that is not drawn yet; short messages leave it alone */
    int64_t heard = 0, ticked = 0, began = 0, fresh = 0;
    unsigned came = 0, shown = 0;
    for (;;) {
        struct pollfd p[2] = { { .fd = g_sock, .events = POLLIN }, { .fd = g_wake, .events = POLLIN } };
        const int busy = on || (ui && !stock_osd_settled());
        const int ready = poll(p, g_wake >= 0 ? 2 : 1, busy ? TICK_MS : -1);
        uint64_t woken;
        if (ready > 0 && p[1].revents) (void)!read(g_wake, &woken, sizeof woken);
        const int64_t now = mono_ms();
        int end = on && now - heard > FPVOS_OSD_LOST_MS;
        const ssize_t n = ready > 0 ? recv(g_sock, &m, sizeof m, MSG_DONTWAIT) : 0;
        if (n >= (ssize_t)FPVOS_OSD_HEADER && m.magic == FPVOS_OSD_MAGIC) {
            const int screen = m.type == FPVOS_OSD_SCREEN && n == (ssize_t)sizeof m;
            heard = now;
            end = on && m.type == FPVOS_OSD_BYE;
            if (on && m.type == FPVOS_OSD_ALIVE && m.kbps >= 0) { stock_osd_link(m.kbps, m.quality); linked = 1; }  /* (Avatar has these in its own row) */
            if (m.type == FPVOS_OSD_SAY) stock_osd_say(m.kbps, m.quality);
            if (screen && !on) {
                if (!process) *(void **)&process = dlsym(RTLD_DEFAULT, "DisplayPortProcess");
                if (!ui) ui = stock_osd_start(H) == 0;
                if (!g_take) *(void **)&g_take = dlsym(RTLD_DEFAULT, "MwMsgProcess");
                if (!process || !ui) {
                    if (!told) TG_LOG(H, TG_WARN, "no OSD: this UI lacks %s", process ? "its symbols" : "DisplayPortProcess");
                    told = 1;
                    continue;
                }
                on = 1;
                told = 0;
                began = now;
                came = shown = 0;
                TG_LOG(H, TG_INFO, "OSD: started");
            }
            if (screen) { pending = 1; came++; fresh = now; }
        }
        uint32_t next;
        const int more = recv(g_sock, &next, sizeof next, MSG_DONTWAIT | MSG_PEEK) > 0; /* a newer one is there already */
        if (on && !end && pending && !more && queue_empty(now)) {
            /* The UI asks for the canvas setting only when the overlay opens, which the first heartbeat does */
            const int layout = stock_osd_layout();
            if (layout == TG_OSD_UI_LAYOUT_HD) {
                __atomic_store_n(&g_from, fresh, __ATOMIC_RELEASE);
                dp_screen(process, m.cell, m.page);
                if (g_take) stock_osd_post(take_all);
                pending = 0;
                shown++;
            } else if (!layout) {
                dp_command(process, DP_HEARTBEAT);
                if (!told && now - began > FPVOS_OSD_LOST_MS) {
                    TG_LOG(H, TG_WARN, "no OSD: the UI does not tell its canvas layout");
                    told = 1;
                }
            } else if (!told) {
                TG_LOG(H, TG_WARN, "no OSD: set the goggles' canvas layout to HD (53x20), it is %d", layout);
                told = 1;
            }
        }
        if (end) {
            on = pending = 0;
            /* Empty it; without heartbeats it closes after 5 s. Not DP_RELEASE: that waits for the overlay's timer thread
             * while it holds the lock that thread takes at each tick, and once in a while neither ever goes on. */
            dp_command(process, DP_CLEAR);
            dp_command(process, DP_DRAW);
            if (linked) stock_osd_link(0, 0);
            TG_LOG(H, TG_INFO, "OSD: ended; %u screens came, %u shown, %d ms old when the UI took them, at most %d",
                   came, shown, g_age_n ? g_age_sum / g_age_n : 0, g_age_max);
            g_age_n = g_age_sum = g_age_max = 0;
        }
        if (ui && (end || now - ticked >= TICK_MS)) {
            ticked = now;
            stock_osd_set(on);
        }
    }
    return NULL;
}

void osd_feed_start(const tg_host *host) {
    H = host;
    char run[200];
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) <= 0) return;
    int n = snprintf(a.sun_path, sizeof a.sun_path, "%s/" TG_OSD_UI_SOCKET_FILE, run);
    if (n < 0 || (size_t)n >= sizeof a.sun_path) return;
    (void)unlink(a.sun_path);
    g_sock = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    g_wake = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
    pthread_t t;
    if (g_sock < 0 || bind(g_sock, (struct sockaddr *)&a, sizeof a) < 0 || pthread_create(&t, NULL, feed_thread, NULL) != 0) {
        TG_LOG(H, TG_WARN, "no OSD: %s: %s", a.sun_path, strerror(errno));
        if (g_sock >= 0) close(g_sock);
        return;
    }
    pthread_detach(t);
}
