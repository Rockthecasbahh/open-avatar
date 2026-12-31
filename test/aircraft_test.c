/* aircraft_test.c — the OPEN AVATAR row over a pretended menu of DJI's with three aircraft, and with the fpvOS mod's row under it, whose hooks do what
 * fpvOS 0.1.0's do. After fpvOS's fpvos_aircraft_test.c, and that after OpenOFDM's. SPDX-License-Identifier: AGPL-3.0-or-later */
#define FPVOS_AIRCRAFT_TEST 1
#include "../preload/aircraft.c"
#include <stdarg.h>
#include <stdlib.h>
#include <dirent.h>
#include <sys/stat.h>

#define STOCK 3
static int right, wrong, g_in_session, g_set = -1, g_posted;
static char g_tiles[STOCK][256], g_dir[] = "/tmp/avatar_row_XXXXXX";
static void *const DISMISS = (void *)0x1234;
static void check(int ok, const char *what) { if (ok) right++; else wrong++; printf("%s %s\n", ok ? "right" : "WRONG", what); }
int stock_osd_in_session(void) { return g_in_session; }

static int s_size(void *ds) { (void)ds; return STOCK; }
static void *s_at(void *ds, int i) { (void)ds; return i >= 0 && i < STOCK ? g_tiles[i] : NULL; }
static void s_set(void *self, int i) { (void)self; g_set = i; }
static void *f_str(const char *s) { return strdup(s); }
static void *f_share(void *s) { return s; }
static void *f_obj(const void *c, long a) { (void)c; (void)a; return calloc(1, 80); }
static void *f_copy(void *t) { void *n = malloc(256); memcpy(n, t, 256); return n; }
static void f_post(slot_t s, void *sender) { (void)sender; g_posted += s.fn == DISMISS; }

/* fpvOS's row, under ours */
static char o_tile[256], o_lock[300]; static int o_started, o_left;
static int o_size(void *ds) { return s_size(ds) + 1; }
static void *o_at(void *ds, int i) { return i == STOCK ? o_tile : s_at(ds, i); }
static void o_set(void *self, int i) {
    const int on = fpvos_lock_held(o_lock);
    if (i == STOCK) o_started++;
    else {
        if (!on) { s_set(self, i); return; }
        o_left++;
        if (i < STOCK && i != *(int32_t *)((char *)self + UAV_INDEX)) { s_set(self, i); return; }
    }
    f_post((slot_t){ self, DISMISS }, self);
}

static int asked(void) { /* the launch request, taken away */
    int n = 0; DIR *d = opendir(g_dir);
    for (struct dirent *e; (e = readdir(d));) if (!strncmp(e->d_name, "launch-", 7)) {
        char p[400], b[64] = ""; snprintf(p, sizeof p, "%s/%s", g_dir, e->d_name);
        const int fd = open(p, O_RDONLY); (void)!read(fd, b, sizeof b - 1); close(fd); unlink(p); n += !strcmp(b, "avatar --start\n");
    }
    closedir(d); return n;
}
static int told(void) { return unlink(g_leave) == 0; }
#define FRESH() (g_posted = 0, g_set = -1, o_started = o_left = 0)

int main(void) {
    const size_t ps = (size_t)sysconf(_SC_PAGESIZE);
    (void)icon_load;
    if (!mkdtemp(g_dir)) return 2;
    snprintf(g_launch, sizeof g_launch, "%s/launch-", g_dir); snprintf(g_lock, sizeof g_lock, "%s/session.lock", g_dir);
    snprintf(g_leave, sizeof g_leave, "%s/leave", g_dir); snprintf(g_run_root, sizeof g_run_root, "%s", g_dir);
    char self[1024] = { 0 }; *(int32_t *)(self + UAV_INDEX) = 1;                                    /* the aircraft DJI's UI has */
    for (int i = 0; i < STOCK; i++) *(int32_t *)(g_tiles[i] + TILE_TYPE) = TILE_TYPE_UAV_SWITCH;
    for (int two = 0; two < 2; two++) {
        printf("%s\n", two ? "-- with fpvOS's row" : "-- alone");
        void **vmt = mmap(NULL, ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0), **got = mmap(NULL, ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        ew_syms_t s = { .ds_vmt = vmt, .set_slot = got, .dismiss = DISMISS, .value_class = (void *)1, .new_str = f_str, .share_str = f_share, .new_obj = f_obj, .copy_tile = f_copy, .post = f_post, .stock_size = s_size };
        vmt[SLOT_SIZE] = two ? (void *)o_size : (void *)s_size; vmt[SLOT_AT] = two ? (void *)o_at : (void *)s_at; got[0] = two ? (void *)o_set : (void *)s_set;
        const int row = STOCK + two;
        check(aircraft_install(&s), "put in");
        int (*size)(void *) = (int (*)(void *))vmt[SLOT_SIZE]; void *(*at)(void *, int) = (void *(*)(void *, int))vmt[SLOT_AT]; void (*set)(void *, int) = (void (*)(void *, int))got[0];
        char *t = at(NULL, row);
        check(size(NULL) == row + 1 && t && !strcmp(*(char **)(t + TILE_TITLE), "OPEN AVATAR"), "our row is the last one");
        check(at(NULL, 0) == g_tiles[0] && at(NULL, 2) == g_tiles[2] && (!two || at(NULL, STOCK) == o_tile), "the others are as they were");

        FRESH(); set(self, row); check(asked() == 1 && g_posted == 1 && g_set == -1 && !o_left, "pressed: a session starts, the menu closes");
        FRESH(); set(self, 2); check(g_set == 2 && !asked() && !told(), "an aircraft of DJI's: goes on to DJI");
        if (two) { FRESH(); set(self, STOCK); check(o_started == 1 && !asked() && !told(), "FPVOS: goes on to fpvOS"); }

        const int fd = open(g_lock, O_RDWR | O_CREAT, 0644); (void)flock(fd, LOCK_EX | LOCK_NB); g_in_session = 1;
        check(ticked(1) == row, "our session runs: our row has the tick");
        FRESH(); set(self, row); check(!asked() && !told() && g_posted == 1, "our row again: nothing but the menu closes");
        FRESH(); set(self, 1); check(told() && g_posted == 1 && g_set == -1, "DJI's aircraft: our session is told to end");
        if (two) { FRESH(); set(self, STOCK); check(told() && !o_started && g_posted == 1, "FPVOS: our session is told to end, fpvOS does not get the radio yet"); }
        close(fd); g_in_session = 0;

        char dir[320]; snprintf(dir, sizeof dir, "%s/fpvos", g_dir); (void)mkdir(dir, 0755); snprintf(o_lock, sizeof o_lock, "%s/view.lock", dir);
        const int of = open(o_lock, O_RDWR | O_CREAT, 0644);
        FRESH(); set(self, row); check(asked() == 1, "fpvOS is there and does not run: a session starts");
        (void)flock(of, LOCK_EX | LOCK_NB);
        check(ticked(3) == 3, "fpvOS runs: the tick is as fpvOS says");
        FRESH(); set(self, row);
        if (two) check(!asked() && o_left == 1 && g_posted == 1 && g_set == -1, "OPEN AVATAR while fpvOS runs: fpvOS ends, no session of ours yet, the menu closes once");
        else check(!asked() && g_set == 1, "fpvOS runs without a row: no session, and DJI is asked for the aircraft it has");
        FRESH(); set(self, 2); check(g_set == 2 && !told() && (!two || o_left == 1), "DJI's aircraft while fpvOS runs: goes on, not our business");
        close(of); unlink(o_lock); (void)rmdir(dir);
    }
    unlink(g_lock); (void)rmdir(g_dir);
    printf("aircraft_test: %d right, %d wrong\n", right, wrong);
    return wrong != 0;
}
