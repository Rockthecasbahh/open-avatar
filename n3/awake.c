/* Only in the opt-in N3 video diagnostic. No hooks, no config writes.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#define _GNU_SOURCE
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/system_properties.h>
#include <unistd.h>
#include "tg.h"
#include "tg_sym.h"
#include "awake.h"

TG_MOD("avatar");
static const tg_host *H;
static const tg_display_api *display;
static struct {
    void *idle, *idle_class, *status, *status_class;
    void *(*object)(void *, void *);
    int (*state)(void *), (*reason)(void *), (*linked)(void *), (*motors)(void *);
    void (*take)(void *), (*leave)(void *);
} api;

/* Resolve lazily, after DJI has loaded its UI. Same exported symbols and
 * signatures as Analog stock_ui.c and QoL src/mod.c (see awake.h). */
static int resolve(void) {
#define GET(field, name) if (!(*(void **)(&api.field) = tg_sym(name))) return 0
    GET(object, "EwGetAutoObject");
    GET(idle, "DuPowerManagementgIdleManager");
    GET(idle_class, "__vmt_DuPowerManagementIdleManager");
    GET(state, "MxPowerManagementIdleManager_OnGetState");
    GET(reason, "MxPowerManagementIdleManager_Busy");
    GET(take, "MxPowerManagementIdleManager_onBecomeBusy");
    GET(leave, "MxPowerManagementIdleManager_onLeaveBusy");
    GET(status, "DuOSDgCommonStatus");
    GET(status_class, "__vmt_DuOSDCommonStatus");
    GET(linked, "DuOSDCommonStatus_OnGetIsUavConnectedProp");
    GET(motors, "DuOSDCommonStatus_OnGetIsMotorUpProp");
#undef GET
    return 1;
}

/* One worker and at most one outstanding callback. No pointer to a worker
 * stack crosses ui_post; Embedded Wizard objects never leave the UI thread. */
static atomic_int pending;
static int64_t reply;
static void tick(void *arg) {
    static av_hold hold;
    const int want = arg != NULL;
    void *idle = api.object(api.idle, api.idle_class);
    void *status = want ? api.object(api.status, api.status_class) : NULL;
    int disconnected = status && !(api.linked(status) & 255) && !(api.motors(status) & 255);
    int state = idle ? api.state(idle) : -1;
    int reason = idle ? api.reason(idle) & 255 : -1;
    int first = !hold.confirmed;
    enum av_action action = av_step(&hold, want, state, reason, disconnected);
    reply = 0;
    if (action == AV_TAKE) {
        api.take(idle);
        TG_LOG(H, TG_INFO, "wake: requested from state=%d", state);
    } else if (action == AV_CONFIRM) {
        if (first) TG_LOG(H, TG_INFO, "wake: confirmed busy owned=%d", hold.owned);
        reply = av_clock_ms();
    } else if (action == AV_REFUSE) {
        TG_LOG(H, TG_WARN, "wake: refused state=%d disconnected=%d", state, disconnected);
        reply = -1;
    } else {
        if (action == AV_LEAVE) api.leave(idle);
        TG_LOG(H, TG_INFO, "wake: end released=%d reason=%d", action == AV_LEAVE, reason);
    }
    atomic_store(&pending, 0);
}

static void post(int want) {
    atomic_store(&pending, 1);
    while (display->ui_post(tick, want ? &pending : NULL) != 0) usleep(50000);
    /* If the UI stalls the client expires independently; do not race a
     * queued callback by starting a second lease or reusing its reply. */
    while (atomic_load(&pending)) usleep(10000);
}

static int player(int fd) {
    struct ucred peer;
    socklen_t len = sizeof peer;
    if (getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &peer, &len) || len != sizeof peer) return 0;
    char path[64];
    snprintf(path, sizeof path, "/proc/%d/exe", peer.pid);
    struct stat client, installed;
    return !stat(path, &client) && !stat(TG_PATH_CURRENT "/mods/avatar/bin/avatar", &installed) &&
        client.st_dev == installed.st_dev && client.st_ino == installed.st_ino;
}

static void serve(int fd) {
    if (!player(fd) || !resolve()) {
        TG_LOG(H, TG_WARN, "wake: unverified peer or missing UI API");
        return;
    }
    struct pollfd peer = { .fd = fd, .events = POLLIN };
    for (;;) {
        post(1);
        if (reply && send(fd, &reply, sizeof reply, MSG_NOSIGNAL | MSG_DONTWAIT) != sizeof reply) {
            /* A full queue is not proof that the hardware was released. */
            if (errno != EAGAIN && errno != EINTR) break;
            if (reply < 0) continue;
        }
        int rc;
        do { rc = poll(&peer, 1, reply < 0 ? -1 : 150); } while (rc < 0 && errno == EINTR);
        if (rc) break; /* peer exit, including a crash */
    }
    post(0);
}

static void *listener(void *unused) {
    (void)unused;
    struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = AV_WAKE_SOCKET };
    int sock = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (sock < 0) goto failed;
    unlink(a.sun_path); /* specific to this mod, leftover from a UI restart */
    if (bind(sock, (struct sockaddr *)&a, sizeof a) || listen(sock, 1)) goto failed;
    TG_LOG(H, TG_INFO, "wake: idle, waiting for local player");
    for (;;) {
        int fd = accept4(sock, NULL, NULL, SOCK_CLOEXEC);
        if (fd < 0) { if (errno == EINTR) continue; break; }
        serve(fd);
        close(fd);
    }
failed:
    TG_LOG(H, TG_WARN, "wake: listener unavailable errno=%d", errno);
    if (sock >= 0) close(sock);
    return NULL;
}

static int prop(const char *key, const char *expected) {
    char value[PROP_VALUE_MAX];
    return __system_property_get(key, value) > 0 && !strcmp(value, expected);
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    if (strcmp(TG_PLATFORM, "zv300") || !prop("ro.product.device", "e3t_zv300") ||
        !prop("ro.dji.build.version", "10.00.69.07") || !prop("ro.build.version.incremental", "41539")) return -1;
    H = host;
    display = host->service_get(TG_SERVICE_DISPLAY, 2);
    pthread_t thread;
    if (!display || pthread_create(&thread, NULL, listener, NULL)) return -1;
    pthread_detach(thread);
    return 0;
}
