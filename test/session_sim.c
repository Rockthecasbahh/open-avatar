/* session_sim.c — drives the real avatar_session on the PC (in a chroot under WSL, test/session_sim.sh): this program is the receiver
 * (called as fpvos_view), core.display's side of the files, the buttons (uinput) and the user, who checks what happens.
 * No radio, no goggles. SPDX-License-Identifier: AGPL-3.0-or-later */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/uinput.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "tg_contract.h"
#include "tg_popup.h"

#define RUN TG_PATH_RUN
#define SEEN "/sim/receiver.log"
static int64_t ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000; }

/* ---- the receiver ---- */
static volatile sig_atomic_t r_stop;
static void r_sig(int s) { (void)s; r_stop = 1; }
static void seen(const char *f, ...) { FILE *o = fopen(SEEN, "a"); va_list a; va_start(a, f); vfprintf(o, f, a); va_end(a); fputc('\n', o); fclose(o); }
static int receiver(int argc, char **argv) {
    signal(SIGINT, r_sig);
    char all[600] = "";
    for (int i = 1; i < argc; i++) snprintf(all + strlen(all), sizeof all - strlen(all), " %s", argv[i]);
    seen("run%s", all);
    if (argc > 1 && !strcmp(argv[1], "stock")) return 0;
    if (access("/sim/crash", F_OK) == 0) { usleep(300000); return 7; }
    const char *vtx = "1902abcd";
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "--vtx=", 6)) vtx = argv[i] + 6;
        if (strncmp(argv[i], "--scan=", 7)) continue;
        for (char *s = argv[i] + 7; s && *s; s = strchr(s, ',') ? strchr(s, ',') + 1 : NULL) { usleep(200000); printf("ml-scan mhz=%d db=%.1f low=%.1f busy=%d ms=25\n", atoi(s), 30.0 + atoi(s) % 7, 28.0, atoi(s) % 3 * 40); fflush(stdout); }
        printf("ml-scan done=1\n");
        for (int k = 1; k < argc; k++) if (!strcmp(argv[k], "--pick-channel")) { FILE *f = fopen("/sim/pick", "r"); int at; if (f) { if (fscanf(f, "%d", &at) == 1) printf("ml-channel mhz=%d picked=1\n", at); fclose(f); } }     /* the quietest */
        fflush(stdout);
    }
    int mod = 2, size = 1080, cam = 100, dec = 1080, told = 0; const char *hunt = NULL; int64_t hunt_at = 0, hold = 0;
    { FILE *f = fopen("/sim/size", "r"); if (f) { if (fscanf(f, "%d %d", &size, &cam) < 1) size = 1080; fclose(f); } }     /* the VTX keeps its picture size */
    for (int i = 1; i < argc; i++) { if (!strncmp(argv[i], "--hunt=", 7)) hunt = argv[i] + 7; if (!strcmp(argv[i], "--view-size=720")) dec = 720; if (!strncmp(argv[i], "--view-mod=", 11)) mod = atoi(argv[i] + 11); }
    if (hunt) { printf("ml-hunt mhz=%d\n", atoi(hunt)); fflush(stdout); hunt_at = ms(); }
    int cmd = 0, state = 0, bind = 0, rec = 0; int64_t stands = 0, cmd_at = 0, bind_at = 0, next = 0; char in[400]; size_t have = 0;
    fcntl(0, F_SETFL, O_NONBLOCK);
    while (!r_stop) {
        struct pollfd pf = { 0, POLLIN, 0 };
        poll(&pf, 1, 20);
        ssize_t n = read(0, in + have, sizeof in - 1 - have);
        if (n > 0) { have += (size_t)n; in[have] = 0; char *nl; while ((nl = strchr(in, '\n'))) { *nl = 0; seen("order %s", in);
            char what[80]; int id, to; if (sscanf(in, "%*d channel %d", &to) == 1) { printf("ml-channel mhz=%d %s\n", to, access("/sim/refuse", F_OK) == 0 ? "refused=1" : "moving=1"); fflush(stdout); }
            else if (sscanf(in, "%*d auto %d", &to) == 1 || strstr(in, " osd ")) { }
            else if (sscanf(in, "%d %79[^\n]", &id, what) == 2 && sscanf(what, "rate %d", &mod) != 1) { cmd = id; state = 1; cmd_at = ms(); if (!strcmp(what, "cam 9 0")) rec = 1; if (!strcmp(what, "cam 10 0")) rec = 0; if (!strncmp(what, "recsize ", 8)) stands = ms() + 3300; int w; if (sscanf(what, "size %d %d %d", &w, &size, &cam) == 3) { FILE *f = fopen("/sim/size", "w"); fprintf(f, "%d %d", size, cam); fclose(f); hold = ms() + 5000; } if (!strcmp(what, "bind")) { bind = 1; bind_at = ms(); } if (!strcmp(what, "cancel")) bind = 0; }
            have = strlen(nl + 1); memmove(in, nl + 1, have + 1); } }
        const int64_t t = ms();
        if (state == 1 && t - cmd_at > 300) state = 2;
        if (hunt && t - hunt_at > 700) {                            /* nobody on this one: the next; the VTX is where /sim/vtx says, or nowhere */
            FILE *f = fopen("/sim/vtx", "r"); int at = 0; if (f) { if (fscanf(f, "%d", &at) != 1) at = 0; fclose(f); }
            const char *c = strchr(hunt, ',');
            if (atoi(hunt) == at) { printf("ml-hunt mhz=%d found=1\n", at); hunt = NULL; }
            else if (!c) { printf("ml-hunt mhz=5842 none=1\n"); hunt = NULL; }
            else { hunt = c + 1; hunt_at = t; printf("ml-hunt mhz=%d\n", atoi(hunt)); }
            fflush(stdout);
        }
        { static int said; int n4 = 0; FILE *f = hunt ? NULL : fopen("/sim/ants", "r"); if (f) { if (fscanf(f, "%d", &n4) == 1 && n4 != said) { said = n4; printf("ml-ants %d of 4\n", n4); fflush(stdout); } fclose(f); } }     /* the capture of four hangs */
        if (!hunt && size != dec && !told) { told = 1; printf("ml-size %d\n", size); fflush(stdout); }     /* a decoder that cannot be opened again */
        if (bind && bind < 6 && t - bind_at > 350) { bind++; bind_at = t; }
        if (t < next) continue;
        next = t + 250;
        { static char other[12]; FILE *f = fopen("/sim/other", "r"); if (f) { if (fscanf(f, "%8s", other) == 1) vtx = other; fclose(f); if (bind == 6) bind = 0; } }      /* another VTX is plugged in */
        static int64_t good; const int away = access("/sim/lost", F_OK) == 0 || t < stands;       /* /sim/lost: the VTX is unplugged */
        if (!away || !good) good = t;
        printf("ml-status gap=%d link=%s ok=98 kbps=5200 fps=60 ms=31 dist=12 bars=4 level=49", hunt ? -1 : (int)(t - good), hunt ? "wait" : bind && bind < 6 ? "pair" : t - good > 1000 ? "silent" : "video");
        { FILE *f = fopen("/sim/osd", "r"); char o[80]; if (f) { if (fgets(o, sizeof o, f)) printf("%s", o); fclose(f); } }
        { FILE *f = fopen("/sim/heat", "r"); int amp, chip; if (f) { if (fscanf(f, "%d %d", &amp, &chip) == 2) printf(" amp=%d chip=%d", amp, chip); fclose(f); } }      /* how hot the goggles' radio is */
        if (hold > t) printf(" hold=%d", (int)((hold - t) / 1000) + 1);
        if (!bind || bind == 6) { const int armed = access("/sim/armed", F_OK) == 0, card = access("/sim/card", F_OK) == 0;                                  /* /sim/armed, /sim/awake (not in standby), /sim/card: the VTX's */
            printf(" mv=8590 temp=33 snr=21 standby=%d armed=%d rec=%d room=%d vtx=%s size=%d cam=%d", !armed && access("/sim/awake", F_OK) != 0, armed, card ? rec : 2, card ? 586 : 0, bind == 6 ? "a1b2c3d4" : vtx, size, cam); }
        if (cmd) printf(" cmd=%d:%d", cmd, state); printf(" mod=%d wide=%d", mod == 8 ? 6 : mod, access("/sim/width", F_OK) == 0 ? 3 : access("/sim/at20", F_OK) != 0 && mod == 8);     /* /sim/width: the channel's width is being changed; /sim/at20: it is not wide */
        if (bind) printf(" bind=%d", bind);
        if (bind == 6) printf(" new=a1b2c3d4");
        printf("\n");
        { FILE *f = fopen("/sim/move", "r"); int to = 0; if (f) { if (fscanf(f, "%d", &to) == 1) printf("ml-channel mhz=%d moving=1\n", to); fclose(f); unlink("/sim/move"); } }
        printf("ml-decode: 5.0 s  gain -7/5 dB, carrier -3496198 Hz | banks 556: corrected 544\n");
        fflush(stdout);
    }
    seen("ended");
    usleep(200000);
    return 0;
}

/* ---- the buttons ---- */
static int ui_dev(const char *name, const int *codes, int n) {
    int fd = open("/dev/uinput", O_WRONLY | O_NONBLOCK);
    if (fd < 0) { perror("uinput"); return -1; }
    ioctl(fd, UI_SET_EVBIT, EV_KEY);
    for (int i = 0; i < n; i++) ioctl(fd, UI_SET_KEYBIT, codes[i]);
    struct uinput_setup s = { .id = { .bustype = BUS_VIRTUAL } };
    snprintf(s.name, sizeof s.name, "%s", name);
    if (ioctl(fd, UI_DEV_SETUP, &s) || ioctl(fd, UI_DEV_CREATE)) { perror("uinput create"); return -1; }
    char sys[64], p[200];
    ioctl(fd, UI_GET_SYSNAME(sizeof sys), sys);
    snprintf(p, sizeof p, "/sys/devices/virtual/input/%s", sys);
    for (int k = 0; k < 40; k++) {
        DIR *d = opendir(p); struct dirent *e; int ma, mi;
        while (d && (e = readdir(d))) if (!strncmp(e->d_name, "event", 5)) {
            char q[500]; snprintf(q, sizeof q, "%s/%s/dev", p, e->d_name);
            FILE *f = fopen(q, "r"); const int ok = f && fscanf(f, "%d:%d", &ma, &mi) == 2; if (f) fclose(f);
            char node[60]; snprintf(node, sizeof node, "/dev/input/%s", name); unlink(node);
            if (ok && mknod(node, S_IFCHR | 0600, makedev((unsigned)ma, (unsigned)mi)) == 0) { closedir(d); return fd; }
        }
        if (d) closedir(d);
        usleep(50000);
    }
    fprintf(stderr, "no event node for %s\n", name); return -1;
}
static int K0, K3;
static void ev(int code, int v) {
    struct input_event e[2] = { { .type = EV_KEY, .code = (uint16_t)code, .value = v }, { .type = EV_SYN } };
    if (write(code == TG_KEY_OK_CODE || code == TG_KEY_BACK_CODE ? K0 : K3, e, sizeof e) < 0) perror("key");
}

/* ---- core.display ---- */
static struct { int lease, popup, over; int px, py, pw, ph, ox, oy, ow, oh, over_alpha, popup_drawn, over_top; int64_t over_from, over_gone; char line[80]; } G;
static void touch(const char *p) { int fd = open(p, O_CREAT | O_WRONLY, 0644); if (fd >= 0) close(fd); }
static void frame(const char *path, int over) {
    int fd = open(path, O_RDONLY); struct stat st;
    if (fd < 0 || fstat(fd, &st)) { if (fd >= 0) close(fd); return; }
    const tg_popup_hdr *h = mmap(NULL, (size_t)st.st_size, PROT_READ, MAP_SHARED, fd, 0); close(fd);
    if (h == MAP_FAILED) return;
    if (h->magic == TG_POPUP_MAGIC) {
        const uint8_t *p = (const uint8_t *)(h + 1); int top = 0, drawn = 0, toplog = 0; const size_t n = (size_t)h->w * h->h;
        for (size_t i = 0; i < n; i += 5) { const int a = p[4 * i + 3]; if (a > top) top = a; drawn += a > 0; if (a && over && h->y + (int)(i / h->w) < 400) toplog = 1; }
        if (over) { G.ox = h->x; G.oy = h->y; G.ow = h->w; G.oh = h->h; G.over_alpha = top; G.over_top = toplog; } else { G.px = h->x; G.py = h->y; G.pw = h->w; G.ph = h->h; G.popup_drawn = drawn; }
    }
    munmap((void *)(uintptr_t)h, (size_t)st.st_size);
}
static void display(void) {
    const int lease = access(RUN "/" TG_FILE_GUI_HIDE, F_OK) == 0, popup = access(RUN "/" TG_FILE_POPUP, F_OK) == 0, over = access(RUN "/" TG_FILE_OVERLAY, F_OK) == 0;
    if (lease && !G.lease) { usleep(5000); FILE *f = fopen(RUN "/" TG_FILE_GUI_HIDE, "r"); if (f) { if (!fgets(G.line, sizeof G.line, f)) G.line[0] = 0; fclose(f); } touch(RUN "/" TG_FILE_GUI_HIDDEN); }
    if (!lease && G.lease) unlink(RUN "/" TG_FILE_GUI_HIDDEN);
    if (popup && !G.popup) touch(RUN "/" TG_FILE_POPUP ".shown");
    if (!popup && G.popup) unlink(RUN "/" TG_FILE_POPUP ".shown");
    if (over && !G.over) G.over_from = ms();
    if (!over && G.over) G.over_gone = ms();
    G.lease = lease; G.popup = popup; G.over = over;
    if (popup) frame(RUN "/" TG_FILE_POPUP, 0);
    if (over) frame(RUN "/" TG_FILE_OVERLAY, 1); else G.over_alpha = 0;
}
static void run_for(int t) { const int64_t e = ms() + t; do { display(); usleep(8000); } while (ms() < e); }

/* ---- the user ---- */
static int right, wrong; static int64_t T0;
static void check(int ok, const char *f, ...) { va_list a; va_start(a, f); printf("%6.2f  %s ", (double)(ms() - T0) / 1e3, ok ? "right" : "WRONG"); vprintf(f, a); va_end(a); putchar('\n'); fflush(stdout); if (ok) right++; else wrong++; }
static void press(const char *s) {
    for (; *s; s++) {
        const int c = *s == 'u' ? TG_KEY_UP_CODE : *s == 'd' ? 103 : *s == 'l' ? 106 : *s == 'r' ? 105 : *s == 'o' ? TG_KEY_OK_CODE : TG_KEY_BACK_CODE;
        ev(c, 1); run_for(60); ev(c, 0); run_for(260);
    }
}
static void hold_back(int t) { ev(TG_KEY_BACK_CODE, 1); run_for(t); ev(TG_KEY_BACK_CODE, 0); }
static char text[65536];
static const char *slurp(const char *p) { FILE *f = fopen(p, "r"); size_t n = f ? fread(text, 1, sizeof text - 1, f) : 0; if (f) fclose(f); text[n] = 0; return text; }
static const char *last_run(void) { slurp(SEEN); char *r = text, *p, *l = text; while ((p = strstr(r, "run ml-link"))) { l = p; r = p + 1; } char *e = strchr(l, '\n'); if (e) *e = 0; return l; }
static int runs(void) { int n = 0; slurp(SEEN); for (char *p = text; (p = strstr(p, "run ml-link")); p++) n++; return n; }
static int wait_runs(int n, int t) { const int64_t e = ms() + t; while (ms() < e) { run_for(50); if (runs() >= n) { run_for(100); return 1; } }     /* (the line may be half written) */ return 0; }
static int has(const char *file, const char *what) { return strstr(slurp(file), what) != NULL; }
static pid_t S;
static int gone(int t, int *st) { const int64_t e = ms() + t; while (ms() < e) { run_for(30); if (waitpid(S, st, WNOHANG) == S) return 1; } return 0; }
static void session(void) {
    memset(&G, 0, sizeof G); T0 = ms();
    if ((S = fork()) == 0) { int o = open("/sim/session.out", O_CREAT | O_WRONLY | O_APPEND, 0644); dup2(o, 1); dup2(o, 2); execl(TG_PATH_CURRENT "/mods/avatar/bin/avatar_session", "avatar_session", (char *)NULL); _exit(127); }
}
static void conf(const char *s) { FILE *f = fopen(TG_PATH_CONFIG "/avatar.conf", "w"); fputs(s, f); fclose(f); }

int main(int argc, char **argv) {
    const char *b = strrchr(argv[0], '/');
    if (!strcmp(b ? b + 1 : argv[0], "fpvos_view")) return receiver(argc, argv);
    const int part = argc > 1 ? atoi(argv[1]) : 1;
    static const int k0[] = { TG_KEY_BACK_CODE, TG_KEY_OK_CODE }, k3[] = { TG_KEY_UP_CODE, 103, 106, 105 };
    if ((K0 = ui_dev(TG_KEY_BACK_DEV, k0, 2)) < 0 || (K3 = ui_dev(TG_KEY_UP_DEV, k3, 4)) < 0) return 2;
    int st = 0;
    if (part == 5) conf("quality=QPSK\n");
    if (part == 7) { conf("fcc=1\nchannel=5914\n"); FILE *f = fopen("/sim/pick", "w"); fputs("5878", f); fclose(f); }
    session();
    if (part == 1) {                                                    /* start, message, quick bar, menu, leave */
        int64_t from = 0, faded = 0; int seen_top = 0, falling = 1, was = 256;
        while (ms() - T0 < 4000 && !faded) { run_for(8); if (G.over && G.oy == 385 && G.over_alpha) { if (!from) from = ms(); if (G.over_alpha > was + 1) falling = 0; was = G.over_alpha; if (was > seen_top) seen_top = was; } else if (from) faded = ms(); }
        check(from && faded && faded - from <= 1500 && seen_top > 200 && falling, "the logotype after %d ms, for %d ms, fading", (int)(from - T0), (int)(faded - from));
        check(G.lease && strstr(G.line, "alpha=255 keys=108,28"), "the lease, with the two buttons: %.40s", G.line);
        const char *r = last_run();
        check(strstr(r, "--mhz=5842") && strstr(r, "--settings=abbf41") && strstr(r, "--ctl") && strstr(r, "--no-lease") && strstr(r, "--view-four") && strstr(r, "--view-mod=8") && strstr(r, "--wide") && strstr(r, "--scan=5738,5773,5808,5842") && strstr(r, "--pick-channel") && strstr(r, "--auto-channel") && !strstr(r, "--fcc"), "the receiver's start:%s", r + 3);
        run_for(700);
        check(G.over && G.oy == 976 && G.ow == 1920 && G.oh == 104 && !G.over_top, "the feed row alone, no log: card %d,%d %dx%d", G.ox, G.oy, G.ow, G.oh);
        check(access(RUN "/avatar/feed_row", F_OK) == 0, "DJI's battery sign told to go");
        press("u"); run_for(300);
        check(G.popup && G.px == 0 && G.py == 742 && G.pw == 1920 && G.ph == 338 && G.popup_drawn > 10000, "up: the quick bar, card %d,%d %dx%d, %d drawn", G.px, G.py, G.pw, G.ph, G.popup_drawn);
        press("rrr"); press("o"); press("u"); press("o"); run_for(900);
        check(has(SEEN, " cam 20 "), "ISO chosen: %.60s", strstr(slurp(SEEN), "order") ? strstr(text, "order") : "nothing sent");
        press("b"); run_for(200);
        check(!G.popup, "Back closes the bar");
        check(waitpid(S, &st, WNOHANG) == 0, "and the session goes on");
        press("o"); run_for(400);
        check(G.popup && G.py == 0 && G.ph == 1080 && G.popup_drawn > 100000, "OK: the full menu, %d drawn", G.popup_drawn);
        press("b"); run_for(200); if (G.popup) press("b");
        run_for(300); check(!G.popup && G.over && G.oy == 976, "Back closes it, the feed row is back");
        touch(RUN "/" TG_FILE_UI_BUSY); press("o"); check(!G.popup, "with a menu of DJI's open the button is not ours"); unlink(RUN "/" TG_FILE_UI_BUSY); run_for(200);
        check(has(SEEN, " osd fffff") && has(SEEN, " osd 3fff") && has(SEEN, " osd 0"), "the flight controller's OSD: whole, over the bar, none behind the menu");
        { FILE *f = fopen("/sim/osd", "w"); fputs(" osd=1 top=0 low=ff00000", f); fclose(f); } run_for(1200); check(G.over && G.oy == 0 && G.oh == 54, "its last row used: the feed row at the top, card %d,%d %dx%d", G.ox, G.oy, G.ow, G.oh);
        { FILE *f = fopen("/sim/osd", "w"); fputs(" osd=1 top=7fc00000 low=0", f); fclose(f); } run_for(1200); check(G.over && G.oy == 976 && G.over_alpha, "its first row used: the feed row in the last");
        unlink("/sim/osd"); run_for(600);
        press("u"); const int64_t t = ms(); while (G.popup && ms() - t < 14000) run_for(50);
        check(!G.popup && ms() - t > 8000, "left alone, the bar closes after %.1f s", (double)(ms() - t) / 1e3);
        hold_back(1700); const int ok = gone(6000, &st);
        check(ok && WIFEXITED(st) && WEXITSTATUS(st) == 0, "Back held: the session ends, exit %d", WEXITSTATUS(st));
        check(has(SEEN, "run stock"), "DJI's radio is put back"); run_for(100);
        check(!G.lease && !G.over && !G.popup && access(RUN "/avatar/feed_row", F_OK), "lease, cards and the battery's flag are gone");
        check(!has("/sim/session.out", "ml-status"), "status lines are not in the log");
    } else if (part == 2) {                                             /* channel, scan, bind, settings from elsewhere */
        run_for(2600);
        { FILE *f = fopen("/sim/vtx", "w"); fputs("5773", f); fclose(f); }
        press("u"); run_for(250); press("o"); check(wait_runs(2, 5000) && strstr(last_run(), "--hunt=5842,5738,5773,5808"), "Scan: started again to look for the VTX, the channel in use first");
        run_for(3000); check(has("/sim/session.out", "ml-hunt mhz=5773 found=1") && G.popup, "found on CH2, the bar still open");
        run_for(2600); check(has(TG_PATH_CONFIG "/avatar.conf", "channel=5770") && runs() == 2, "CH2 is kept, the receiver goes on without another start (%d)", runs());
        unlink("/sim/vtx"); press("o"); check(wait_runs(3, 5000) && strstr(last_run(), "--hunt=5773,5808,5842,5738"), "Scan with the VTX off, from CH2 on");
        run_for(5800); check(has("/sim/session.out", "none=1") && has(TG_PATH_CONFIG "/avatar.conf", "channel=5770") && runs() == 3, "no answer: CH2 stays");
        conf("channel=CHP\n"); check(wait_runs(4, 6000) && strstr(last_run(), "--mhz=5842") && !strstr(last_run(), "--scan"), "back to CHP, the name of 0.6.2 understood; not listened to again"); press("b"); run_for(300); if (G.popup) press("b");
        press("o"); run_for(250); press("ddro"); run_for(300); press("ro"); check(wait_runs(5, 5000) && strstr(last_run(), "--scan=5738,5773,5808,5842"), "Refresh in the menu: how busy the channels are");
        run_for(1800); check(has("/sim/session.out", "ml-scan done=1") && G.popup, "looked at, the menu still open");
        press("b"); run_for(300); if (G.popup) press("b"); run_for(300);
        press("o"); run_for(250); press("uuo"); press("ro"); run_for(900); check(runs() == 5 && has(SEEN, "channel 5735") && has("/sim/session.out", "Moving to CH1, 5735 MHz"), "a channel chosen in the menu: the VTX is told, no new start");
        check(has(TG_PATH_CONFIG "/avatar.conf", "channel=5735") && (has(TG_PATH_CONFIG "/avatar.conf", "auto_channel=0") || has(TG_PATH_CONFIG "/avatar.conf", "auto_channel=false")), "kept, and not chosen by itself any more"); run_for(2600); check(runs() == 5, "still no new start");
        touch("/sim/refuse"); press("dllo"); press("ro"); check(wait_runs(6, 6000) && !strstr(last_run(), "--scan") && !strstr(last_run(), "--auto-channel") && strstr(last_run(), "--mhz=5808"), "the VTX cannot be told: started again on the new one:%.200s", last_run() + 3); unlink("/sim/refuse");
        run_for(800); press("b"); press("b"); run_for(300); if (G.popup) press("b");
        conf("channel=CH2\nquality=16-QAM\n"); check(wait_runs(7, 6000) && strstr(last_run(), "--mhz=5773") && strstr(last_run(), "--settings=66bf41") && strstr(last_run(), "--view-mod=4"), "set on the console's page: started again, 5770 MHz, 16-QAM");
        run_for(800);
        conf("overlay_logs=1\nchannel=CH2\nquality=16-QAM\n"); run_for(3200); { const int64_t t_ = ms(); while (ms() - t_ < 1000 && !(G.over && G.over_top && G.oy < 100)) run_for(10); }     /* (it may be looked at while it is drawn) */
        check(G.over && G.over_top && G.oy < 100, "Overlay Logs: the card at the top left"); check(runs() == 7, "without another start");
        conf("overlay_logs=0\nfeed=0\nchannel=CH2\nquality=16-QAM\n"); run_for(3500); check(!G.over && access(RUN "/avatar/feed_row", F_OK), "logs and feed info off: nothing over the picture, DJI's battery back");
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended");
    } else if (part == 3) {                                             /* bind; Back held in the menu */
        run_for(2600);
        press("o"); run_for(200); press("ddddddo"); run_for(300); press("ro"); run_for(600);
        check(strstr(slurp(SEEN), " bind") != NULL, "BIND pressed and confirmed: the receiver was told");
        run_for(3000); check(has(TG_PATH_DATA "/avatar/bound", "a1b2c3d4"), "paired: the new VTX is stored");
        run_for(1200); check(!G.popup, "bound: the menu went away by itself");
        check(has(TG_PATH_DATA "/avatar/saved", "a1b2c3d4\n1902abcd\n"), "both VTXs are in the list, the new one first");
        static char own[16]; snprintf(own, sizeof own, "%.8s", slurp(TG_PATH_DATA "/avatar/own"));
        { static char w[40]; snprintf(w, sizeof w, "--own=800602%s", own); check(strlen(own) == 8 && !strncmp(own, "1902", 4) && strstr(last_run(), w), "the goggles made themselves a number, and the receiver has it"); }
        { const int n = runs(); FILE *f = fopen("/sim/other", "w"); fputs("1902abcd\n", f); fclose(f); run_for(1200);
          check(has(TG_PATH_DATA "/avatar/saved", "1902abcd\na1b2c3d4\n") && has(TG_PATH_DATA "/avatar/bound", "1902abcd") && runs() == n && !strstr(strstr(slurp(SEEN), " bind") + 5, " bind"), "the first one plugged in again: in use without binding");
          f = fopen("/sim/other", "w"); fputs("a1b2c3d4\n", f); fclose(f); run_for(1200); check(has(TG_PATH_DATA "/avatar/bound", "a1b2c3d4"), "and the second one"); unlink("/sim/other"); }
        press("o"); run_for(400); check(G.popup, "the menu opens again");
        ev(TG_KEY_BACK_CODE, 1); run_for(1900); ev(TG_KEY_BACK_CODE, 0);
        check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held in the open menu: the session ends");
        session(); run_for(1500); check(strstr(last_run(), "--vtx=a1b2c3d4") != NULL, "the next session calls the new VTX");
        { static char w[40]; snprintf(w, sizeof w, "--own=800602%s", own); check(strstr(last_run(), w) != NULL && has(TG_PATH_DATA "/avatar/own", own), "under the same number as before"); }
        kill(S, SIGTERM); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "a signal ends it cleanly");
    } else if (part == 5) {                                             /* the camera's rate and size */
        run_for(2600);
        press("u"); run_for(250); press("rr"); press("u"); press("o"); run_for(700);
        check(has(SEEN, " size 1920 1080 60"), "Mode, Standard: the camera is told 1080p, 60: %.60s", strstr(slurp(SEEN), "order") ? strstr(text, "order") : "nothing sent");
        check(has(SEEN, " rate 8") && has(TG_PATH_CONFIG "/avatar.conf", "quality=40 MHz") && runs() == 1, "then 50 Mbps, the link going on (%d start)", runs()); run_for(1500); check(G.popup, "the bar still open");
        press("u"); press("o"); run_for(700); check(has(SEEN, " size 1280 720 100"), "High Frame Rate: 720p, 100");
        run_for(5000); check(runs() == 2 && strstr(last_run(), "--view-size=720") && strstr(last_run(), "--view-mod=6") && strstr(last_run(), "--wide") && has(TG_PATH_CONFIG "/avatar.conf", "quality=64-QAM"), "its decoder opened for 720p, begun with 24 Mbps");
        conf("quality=16-QAM\n"); run_for(3000); check(has(SEEN, " rate 4") && runs() == 2, "a bitrate set on the console's page: told to the receiver, no start");
        press("rrr"); press("uu"); press("o"); run_for(600); check(has(SEEN, " cam 5 "), "White Balance: %.40s", strstr(slurp(SEEN), " cam 5 ") ? strstr(text, " cam 5 ") : "nothing sent");
        press("l"); press("uu"); press("o"); run_for(600); check(has(SEEN, " cam 19 "), "Shutter: %.40s", strstr(slurp(SEEN), " cam 19 ") ? strstr(text, " cam 19 ") : "nothing sent");
        { const int n = runs(); run_for(2500); check(runs() == n && n == 2, "and stays (%d starts)", runs()); }
        press("b"); run_for(300); if (G.popup) press("b"); run_for(300);
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended");
        session(); run_for(1500); check(strstr(last_run(), "--view-size=720") != NULL, "the next session starts with 720p at once"); kill(S, SIGTERM); check(gone(6000, &st), "ended");
    } else if (part == 6) {                                             /* the signal is lost: said over the picture */
        run_for(5200); check(G.over && G.oy == 976 && !has("/sim/session.out", "signal is lost"), "a picture: the feed row alone");
        touch("/sim/lost"); { const int64_t t = ms(); while (ms() - t < 3000 && !(G.over && G.oy == 410 && G.over_alpha)) run_for(10); check(G.oy == 410 && G.oh == 670 && ms() - t < 1500, "the VTX unplugged: the warning after %d ms", (int)(ms() - t)); }
        run_for(2500); check(G.oy == 410 && G.over_alpha > 200, "and it stays");
        press("u"); run_for(400); check(G.popup && G.over && G.oy == 410, "with the quick bar open too"); press("b"); run_for(300);
        press("o"); run_for(400); check(G.popup, "the menu can be opened"); press("b"); run_for(300); if (G.popup) press("b"); run_for(300); check(G.oy == 410, "and the warning is still there after it");
        unlink("/sim/lost"); { const int64_t t = ms(); while (ms() - t < 3000 && G.oy != 976) run_for(10); check(G.oy == 976 && ms() - t < 1200, "the picture is back: the warning goes after %d ms", (int)(ms() - t)); }
        run_for(2600); touch("/sim/lost"); run_for(300); unlink("/sim/lost"); run_for(900); check(G.oy == 976, "a gap of 0.3 s: no warning");
        #define MOVE(to) do { FILE *f = fopen("/sim/move.new", "w"); if (f) { fputs(to, f); fclose(f); rename("/sim/move.new", "/sim/move"); } } while (0)
        #define WARNED(what) do { const int64_t t = ms(); while (ms() - t < 3000 && !(G.over && G.oy == 410 && G.over_alpha)) run_for(10); check(G.oy == 410 && ms() - t < 1500, what ": the warning after %d ms", (int)(ms() - t)); } while (0)
        run_for(2300); MOVE("5770"); touch("/sim/lost"); run_for(200); unlink("/sim/lost"); run_for(900); check(G.oy == 976 && has("/sim/session.out", "Moving to CH2, 5770"), "at 40 MHz, a change of channel that works: no warning");
        { FILE *f = fopen("/sim/slow_flash", "w"); fputs("1500", f); fclose(f); }      /* storing takes 3 s: file and folder */
        run_for(300); MOVE("5735"); { const int64_t t = ms(); while (ms() - t < 3000 && !has("/sim/session.out", "Moving to CH1, 5735")) run_for(10); press("u"); while (ms() - t < 3000 && !G.popup) run_for(10);
          check(G.popup && ms() - t < 1200 && !has(TG_PATH_CONFIG "/avatar.conf", "channel=5735"), "storing the channel takes 3 s: the quick bar opens meanwhile, %d ms after the move", (int)(ms() - t)); run_for(250); press("b"); }
        run_for(3600); check(runs() == 1 && has(TG_PATH_CONFIG "/avatar.conf", "channel=5735") && !G.popup && G.oy == 976, "then it is stored; no warning, no new start (starts %d, stored %d, bar %d, row at %d)", runs(), has(TG_PATH_CONFIG "/avatar.conf", "channel=5735"), G.popup, G.oy);
        MOVE("5770"); run_for(3800); check(has(TG_PATH_CONFIG "/avatar.conf", "channel=5770") && runs() == 1, "the next one too"); unlink("/sim/slow_flash");
        run_for(1500); touch("/sim/lost"); MOVE("5735"); WARNED("unplugged, and Avatar looks on another channel"); unlink("/sim/lost"); run_for(1200); check(G.oy == 976, "and it goes again");
        touch("/sim/at20"); run_for(2300); MOVE("5805"); touch("/sim/lost"); run_for(2000); check(G.oy == 976, "at 20 MHz a change of channel takes longer: no warning"); unlink("/sim/lost"); run_for(6500); unlink("/sim/at20");
        touch("/sim/width"); touch("/sim/lost"); run_for(1200); unlink("/sim/lost"); run_for(2600); check(G.oy == 976, "back from a change of width"); touch("/sim/lost"); WARNED("lost right after it"); unlink("/sim/lost"); run_for(700); unlink("/sim/width"); run_for(2300);
        touch("/sim/width"); touch("/sim/lost"); run_for(2500); check(G.oy == 976, "the channel's width is being changed: no warning"); unlink("/sim/lost"); run_for(700); unlink("/sim/width"); run_for(2300);
        conf("channel=CH2\n"); check(wait_runs(2, 6000), "another channel"); run_for(1500); check(G.oy == 976, "chosen by the user: no warning");
        conf("channel=CH2\nfeed=0\n"); run_for(3500); check(!G.over, "feed info off: nothing over the picture"); touch("/sim/lost"); run_for(1500); check(G.over && G.oy == 410, "the warning comes all the same");
        conf("channel=CH2\noverlay_logs=1\n"); run_for(3000); check(G.over && G.oy < 100, "with the log's card"); unlink("/sim/lost"); run_for(1200);
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended"); check(has("/sim/session.out", "the picture is back"), "both in the log");
    } else if (part == 8) {                                             /* the goggles' radio gets hot: said, and nothing else done about it */
        #define HEAT(w) do { FILE *f = fopen("/sim/heat.new", "w"); if (f) { fputs(w, f); fclose(f); rename("/sim/heat.new", "/sim/heat"); } } while (0)
        #define SHOWN(y, most) ({ const int64_t t_ = ms(); while (ms() - t_ < (most) && !(G.over && G.oy == (y) && G.over_alpha)) run_for(10); (G.over && G.oy == (y)) ? (int)(ms() - t_) : -1; })
        HEAT("55 58"); run_for(5200); check(G.oy == 976 && !has("/sim/session.out", "the goggles' radio:"), "55 and 58 C: nothing is said");
        HEAT("76 60"); run_for(900); check(G.oy == 976 && has("/sim/session.out", "76 C, hot, said in the feed row"), "76 C: said in the row under the picture");
        HEAT("81 60"); { const int d = SHOWN(780, 2000); const int64_t t0 = ms(); check(d >= 0 && d < 1000 && G.oh == 300 && has("/sim/session.out", "81 C, critical"), "81 C: the words over the picture after %d ms", d);
          press("u"); run_for(400); check(G.popup && G.oy == 780, "with the quick bar open too"); press("b"); run_for(300);
          const int off = SHOWN(976, 8000); check(off >= 0 && ms() - t0 > 4500 && ms() - t0 < 7000, "gone after %.1f s: the ground can be seen", (double)(ms() - t0) / 1e3);
          touch("/sim/lost"); check(SHOWN(410, 3000) >= 0, "the signal lost as well: said in the middle"); unlink("/sim/lost"); check(SHOWN(976, 3000) >= 0, "and gone with the picture's return");
          const int again = SHOWN(780, 16000); check(again >= 0 && ms() - t0 > 18000 && ms() - t0 < 21500, "said again after %.1f s", (double)(ms() - t0) / 1e3); }
        HEAT("78 60"); run_for(900); check(!has("/sim/session.out", "78 C"), "78 C: still critical, no going to and fro");
        HEAT("70 60"); check(SHOWN(976, 2000) >= 0 && has("/sim/session.out", "70 C, not hot any more"), "70 C: over");
        HEAT("60 91"); check(SHOWN(780, 2000) >= 0 && has("/sim/session.out", "91 C, critical"), "the chip at 91 C: likewise");
        unlink("/sim/heat"); run_for(8000); check(!has("/sim/session.out", "not known any more"), "no values: it holds for a while"); run_for(3500); check(has("/sim/session.out", "not known any more") && G.oy == 976, "then it is forgotten, and said so in the log");
        { int n = 0; slurp(SEEN); for (char *p = text; (p = strstr(p, "order ")); p++) n += strstr(p, " osd ") != p + 7;       /* (the 25 mW at the first link are told in every session without the FCC mode) */
          check(runs() == 1 && n == 1 && has(SEEN, "order 2 power 10") && !has(SEEN, "ended") && !has(SEEN, "run stock"), "through all of it the receiver went on as it was: no order because of the heat, no new start"); }
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended");
    } else if (part == 9) {                                             /* recording: arming, the buttons, disarming; on the VTX and in the goggles */
        #define COUNT(w) ({ int n_ = 0; slurp(SEEN); for (char *p_ = text; (p_ = strstr(p_, w)); p_++) n_++; n_; })
        #define BY(w, n, most) ({ const int64_t t_ = ms(); while (ms() - t_ < (most) && COUNT(w) < (n)) run_for(20); COUNT(w) == (n) ? (int)(ms() - t_) : -1; })
        #define FILE_IS(p, is, most) ({ const int64_t t_ = ms(); while (ms() - t_ < (most) && (access(p, F_OK) == 0) != (is)) run_for(20); (access(p, F_OK) == 0) == (is); })
        #define START " cam 9 0"
        #define STOP " cam 10 0"
        #define A RUN "/avatar/"
        conf("rec_device=VTX\n"); touch("/sim/card"); run_for(4200); check(!COUNT(START) && !COUNT(STOP), "linked, not armed: nothing is recorded");
        touch("/sim/armed"); { const int d = BY(START, 1, 2000); check(d >= 0 && d < 700, "armed: the VTX is told to record after %d ms", d); } run_for(1500); check(COUNT(START) == 1 && !COUNT(STOP), "once");
        press("u"); run_for(400); press("l"); press("o"); check(BY(STOP, 1, 1500) >= 0, "Record in the quick bar: stopped"); run_for(1200); press("o"); check(BY(START, 2, 1500) >= 0, "and started again"); press("b"); run_for(1200);
        touch(A "rec_press"); check(BY(STOP, 2, 1500) >= 0 && FILE_IS(A "rec_press", 0, 300), "the goggles' record button: stopped"); run_for(1200); touch(A "rec_press"); check(BY(START, 3, 1500) >= 0, "and started"); run_for(1500);
        unlink("/sim/armed"); { const int d = BY(STOP, 3, 2000); check(d >= 0 && d < 700, "disarmed: stopped after %d ms", d); } run_for(9000); check(COUNT(START) == 3 && COUNT(STOP) == 3, "and it stays so: %d, %d", COUNT(START), COUNT(STOP));
        touch(A "rec_press"); run_for(700); check(COUNT(START) == 3 && has("/sim/session.out", "No recording in Standby Mode"), "in standby: said, nothing sent");
        press("o"); run_for(400); press("urdrrooo"); check(COUNT("recsize 1080 60") == 1, "the size it records at");
        { int warned = 0; const int64_t e = ms() + 5500; while (ms() < e) { run_for(30); if (G.over && G.oy == 410) warned = 1; } check(!warned && !has("/sim/session.out", "signal is lost"), "its picture stands still for 3 s: no lost signal"); }
        for (int i = 0; i < 3 && G.popup; i++) press("b");
        conf("rec_device=Goggles\n"); run_for(2500); touch(A "rec_press"); run_for(700); check(has("/sim/session.out", "The goggles have no card") && access(A "rec_on", F_OK) != 0, "the goggles have no card: said"); mkdir("/mnt", 0755); mkdir("/mnt/media_rw", 0755); mkdir("/mnt/media_rw/sdcard0", 0755); conf("\n"); run_for(2500);
        touch("/sim/armed"); check(BY(START, 4, 2000) >= 0 && FILE_IS(A "rec_on", 1, 500), "both: the goggles' recorder is asked as well"); touch(A "rec_runs"); run_for(7000);
        check(access(A "rec_on", F_OK) == 0 && !has("/sim/session.out", "The goggles do not record"), "it runs"); unlink("/sim/armed"); check(BY(STOP, 4, 2000) >= 0 && FILE_IS(A "rec_on", 0, 500), "disarmed: both stop"); unlink(A "rec_runs"); run_for(1500);
        unlink("/sim/card"); conf("rec_device=VTX\n"); run_for(2500); touch("/sim/armed"); run_for(4500); check(has("/sim/session.out", "No card in the VTX, or it is full"), "no card: said"); unlink("/sim/armed"); run_for(1500); check(COUNT(STOP) == 5, "and stopped all the same");
        touch("/sim/card"); touch("/sim/awake"); run_for(800); touch(A "rec_press"); check(BY(START, 6, 2000) >= 0, "started by hand on the ground"); run_for(1500);
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0 && COUNT(STOP) == 6, "Back held: the VTX stops recording before the session ends");
    } else if (part == 10) {                                            /* the fpvOS mod beside us: it holds its lock while it has the radio */
        mkdir(RUN "/fpvos", 0755); const int fd = open(RUN "/fpvos/view.lock", O_RDWR | O_CREAT | O_CLOEXEC, 0644);
        run_for(3600); check(runs() == 1 && !has(SEEN, "run stock"), "fpvOS is installed and does not run: our session goes on");
        flock(fd, LOCK_EX | LOCK_NB); const int64_t t = ms(); const int g = gone(4000, &st);
        check(g && WEXITSTATUS(st) == 0, "fpvOS takes the radio: our session has ended after %d ms", (int)(ms() - t));
        check(has("/sim/session.out", "fpvOS takes the radio") && has(SEEN, "ended") && runs() == 1, "said in the log; the receiver was told to stop and not started again");
        session(); check(gone(9000, &st) && WEXITSTATUS(st) == 1 && runs() == 1 && has("/sim/session.out", "not started: fpvOS has the radio"), "fpvOS runs: not started, and said");
        flock(fd, LOCK_UN); session(); check(wait_runs(2, 6000), "fpvOS has ended: it starts"); run_for(3000);
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended"); close(fd);
    } else if (part == 7) {                                             /* the FCC mode, on and off; the channel chosen by itself */
        run_for(3600); const char *r = last_run();
        check(strstr(r, "--fcc") && strstr(r, "--mhz=5917") && strstr(r, "--scan=5663,5698,5738,5773,5808,5842,5881,5917") && strstr(r, "--pick-channel"), "FCC on: all eight listened to, 5914 the one before:%.120s", r + 3);
        check(has("/sim/session.out", "Channel CH6, 5878 MHz, is used") && has(TG_PATH_CONFIG "/avatar.conf", "channel=5878") && runs() == 1, "the quietest is taken and kept, no new start");
        run_for(4500); check(!has(SEEN, " power "), "no power is sent by itself");
        conf("fcc=0\nchannel=5878\n"); check(wait_runs(2, 6000) && !strstr(last_run(), "--fcc") && strstr(last_run(), "--mhz=5842") && !strstr(last_run(), "--scan"), "FCC off: started again on CHP, without it");
        run_for(6500); check(has(SEEN, " power 10"), "and the VTX is told 25 mW"); { int n = 0; slurp(SEEN); for (char *p = text; (p = strstr(p, " power ")); p++) n++; check(n == 1, "once"); }
        conf("fcc=0\nchannel=5695\n"); run_for(3500); check(runs() == 2 && !strstr(slurp(SEEN), "--mhz=5698"), "an FCC channel from the console's page is not used");
        conf("fcc=0\nauto_channel=0\nchannel=5839\n"); run_for(2600); check(runs() == 2 && has(SEEN, " auto 0"), "Automatic off: told to the receiver, no start");
        hold_back(1700); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Back held: ended");
    } else {                                                            /* a receiver that fails; the page's Stop */
        { FILE *f = fopen("/sim/ants", "w"); fputs("2", f); fclose(f); } check(wait_runs(2, 6000) && has("/sim/session.out", "Two antennas only"), "two of four antennas at the start: the receiver starts again"); run_for(4000); check(runs() == 2, "once, then the picture goes on with two");
        run_for(2600); touch(RUN "/avatar/leave"); check(gone(6000, &st) && WEXITSTATUS(st) == 0, "Stop on the page, or another aircraft: ended");
        touch("/sim/crash"); const int n = runs(); session(); check(gone(15000, &st), "a receiver that keeps stopping: the session gives up after %d tries", runs() - n);
        check(runs() - n == 3 && has("/sim/session.out", "giving up") && strstr(slurp(SEEN), "run stock"), "three, and DJI's radio is put back"); unlink("/sim/crash");
        touch(RUN "/avatar/flying"); session(); check(gone(9000, &st) && WEXITSTATUS(st) == 1 && runs() - n == 3, "an armed O4 aircraft: not started"); unlink(RUN "/avatar/flying");
    }
    if (waitpid(S, &st, WNOHANG) == 0) kill(S, SIGKILL);
    printf("part %d: %d right, %d wrong\n", part, right, wrong);
    return wrong != 0;
}
