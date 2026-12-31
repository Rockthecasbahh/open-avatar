/* radio_test.c — who has the radio (service/fpvos_session.c): the other mods' locks, and that DJI's firmware is not put back while fpvOS has the radio.
 * No radio: the loader is pretended. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "../service/fpvos_session.c"

static int right, wrong, stocked;
static char g_dir[] = "/tmp/avatar_radio_XXXXXX";
static void check(int ok, const char *what) { if (ok) right++; else wrong++; printf("%s %s\n", ok ? "right" : "WRONG", what); }
const char *fpvos_run_root(void) { return g_dir; }
volatile sig_atomic_t g_stop;
int s2_radio_stock(int wait) { (void)wait; stocked++; return 0; }
int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop) { (void)plan; (void)stop; return 0; }

/* fpvos_radio_claim() keeps the lock until its process ends: each try in a process of its own. "" if it got the radio */
static const char *claim(void) {
    static char say[100]; int p[2]; memset(say, 0, sizeof say); if (pipe(p)) return "pipe";
    const pid_t k = fork();
    if (!k) { const char *why = ""; if (fpvos_radio_claim(&why) == 0) why = ""; (void)!write(p[1], why, strlen(why)); _exit(0); }
    close(p[1]); (void)!read(p[0], say, sizeof say - 1); close(p[0]); waitpid(k, NULL, 0); return say;
}
static int held(const char *name) { char d[300], *s; snprintf(d, sizeof d, "%s/%s", g_dir, name); s = strrchr(d, '/'); *s = 0; (void)mkdir(d, 0755); *s = '/'; const int fd = open(d, O_RDWR | O_CREAT | O_CLOEXEC, 0644); return flock(fd, LOCK_EX | LOCK_NB) == 0 ? fd : -1; }
static int there(const char *name) { char p[300]; snprintf(p, sizeof p, "%s/avatar/%s", g_dir, name); return access(p, F_OK) == 0; }

int main(void) {
    if (!mkdtemp(g_dir)) return 2;
    char p[300]; snprintf(p, sizeof p, "%s/fpvos", g_dir);
    check(!radio_fpvos(g_dir) && access(p, F_OK) != 0, "no fpvOS: it has no radio, and nothing is made in its name");
    check(!*claim(), "nobody has the radio: we get it");
    int fd = held("fpvos/view.lock");
    check(fd >= 0 && radio_fpvos(g_dir) && !strcmp(claim(), "fpvOS has the radio"), "fpvOS has it: refused, and said");
    s2_load_plan plan; memset(&plan, 0, sizeof plan);
    check(fpvos_radio_load(&plan, NULL) == 0 && there("radio"), "(our note that the radio is taken)");
    check(fpvos_radio_stock() == 0 && !stocked && !there("radio"), "fpvOS took it from us: DJI's firmware is not put back by us, our note goes");
    close(fd);
    check(!radio_fpvos(g_dir) && !*claim(), "fpvOS has ended: its file is still there, and we get the radio");
    (void)fpvos_radio_load(&plan, NULL);
    check(fpvos_radio_stock() == 0 && stocked == 1 && !there("radio"), "without fpvOS we put DJI's firmware back");
    fd = held("open_ofdm/view.lock"); check(!strcmp(claim(), "OpenOFDM has the radio"), "OpenOFDM: refused"); close(fd);
    fd = held("avatar/view.lock"); check(!strcmp(claim(), "Avatar already runs"), "ourselves: refused"); close(fd);
    snprintf(p, sizeof p, "rm -r '%s'", g_dir); (void)!system(p);
    printf("radio_test: %d right, %d wrong\n", right, wrong);
    return wrong != 0;
}
