/* Host-only synthetic input and the actual preview controller. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "../n3/session.c"
#include <assert.h>
#include <sys/stat.h>
#include <sys/wait.h>
static void snap(tg_ui *ui, const char *path) {
    FILE *f = fopen(path, "wb"); assert(f);
    assert(fwrite(tg_ui_pixels(ui), 4, 1920*1080, f) == 1920*1080); assert(!fclose(f));
}
static const char *enter(viewer *v) { return admit(v, "run", "analog"); }
static void leave(viewer *v) { assert(key(v, TG_UI_BACK, 7000)); assert(!close(v->fd)); assert(!busy("run/avatar/session.lock")); }
static void handover(const char *file, const char *owner) {
    int fd = open(file, O_RDWR | O_CREAT, 0600); assert(fd >= 0 && !flock(fd, LOCK_EX | LOCK_NB));
    viewer v; const char *why = enter(&v);
    assert(v.fd < 0 && why && strstr(why, owner) && busy(file) == 1);
    close(fd); assert(!enter(&v) && v.fd >= 0 && !busy(file)); leave(&v);
    printf("%s -> refusal while held -> release -> Avatar preview\n", owner);
}
int main(void) {
    assert(compatible("zv300", "e3t_zv300", "10.00.69.07", "41539"));
    assert(!compatible("zv902", "e3t_zv300", "10.00.69.07", "41539"));
    assert(!compatible("zv300", "e3t_zv902", "10.00.69.07", "41539"));
    assert(!compatible("zv300", "e3t_zv300", "10.00.59.41", "41539"));
    assert(!compatible("zv300", "e3t_zv300", "10.00.69.07", "415390"));
    assert(!mkdir("run",0700) && !mkdir("run/avatar",0700) && !mkdir("analog",0700));
    tg_ui *ui = tg_ui_open_canvas("avatar"); assert(ui);
    uint32_t *p = malloc(1920*1080*4), *dest = tg_ui_pixels(ui); assert(p);
    viewer v, second;
    assert(!close(open("analog/flying", O_CREAT | O_WRONLY, 0600)));
    const char *why = enter(&v);
    assert(why && strstr(why, "armed") && v.fd < 0 && access("run/avatar/session.lock", F_OK));
    assert(!unlink("analog/flying"));
    assert(!enter(&v) && v.fd >= 0 && access("run/fpvos",F_OK) != 0);
    assert(enter(&second) && second.fd < 0 && busy("run/avatar/session.lock"));
    draw(&v,ui,p,1); snap(ui,"waiting.bgra");
    assert(!key(&v,TG_UI_OK,10) && v.opened); draw(&v,ui,p,10); snap(ui,"menu.bgra");
    /* Channel -> tabs -> Settings -> Camera -> refuse editing. */
    assert(!key(&v,TG_UI_UP,11) && !key(&v,TG_UI_RIGHT,12) && !key(&v,TG_UI_DOWN,13));
    assert(!key(&v,TG_UI_OK,20)); assert(!key(&v,TG_UI_OK,30));
    assert(!v.menu.edit && !v.menu.sent_id && strstr(v.menu.note,"Offline preview"));
    assert(!key(&v,TG_UI_BACK,40) && !key(&v,TG_UI_BACK,50) && !v.opened);
    assert(frame(dest,p,1280,720,100) < 0 && frame(dest,p,1920,720,60) < 0);
    for (int h = 720; h <= 1080; h += 360) {
        const int w = h*16/9;
        assert(!key(&v,TG_UI_RIGHT,100) && v.height == h);
        assert(key_wait(&v, 100, 105) == 12);
        assert(key_wait(&v, 100, 117) > 0 && key_wait(&v, 100, 155) > 0);
        for (int n=0;n<60;n++) {
            for (int i=0;i<w*h;i++) p[i] = (uint32_t)(n*3000000+i);
            assert(!frame(dest,p,w,h,60));
            for (int y=0;y<1080;y++) for (int x=0;x<1920;x++)
                assert(dest[y*1920+x] == (uint32_t)(n*3000000+y*h/1080*w+x*w/1920));
        }
        draw(&v,ui,p,100); assert(v.live.cam==60 && v.live.size==h);
        char status[64]; uint32_t tone;
        assert(!strcmp(av_status(&v.live, &config, &tone, status, sizeof status), "Offline preview"));
        snap(ui,h==720 ? "720.bgra" : "1080.bgra");
        printf("%dp60: 60 synthetic frames, all 1920x1080 pixels OK\n", h);
    }
    draw(&v,ui,p,1600); draw(&v,ui,p,2400);
    assert(!key(&v,TG_UI_LEFT,3000)); draw(&v,ui,p,3000); assert(v.live.lost); snap(ui,"lost.bgra");
    assert(!key(&v,TG_UI_RIGHT,3100)); draw(&v,ui,p,3100); assert(!v.live.lost); leave(&v);
    handover("analog/service.lock","Analog");
    assert(!mkdir("run/fpvos",0700) && !mkdir("run/open_ofdm",0700));
    handover("run/fpvos/view.lock","fpvOS"); handover("run/open_ofdm/view.lock","OpenOFDM");
    assert(!unlink("run/fpvos/view.lock") && !symlink("view.lock","run/fpvos/view.lock"));
    why = enter(&v); assert(why && v.fd < 0 && strstr(why,"Unknown")); assert(!unlink("run/fpvos/view.lock"));
    pid_t pid=fork(); assert(pid>=0);
    if (!pid) { _exit(!enter(&v) && v.fd >= 0 ? 42 : 1); } /* abnormal exit without cleanup */
    int st; assert(waitpid(pid,&st,0)==pid && WIFEXITED(st) && WEXITSTATUS(st)==42);
    assert(!enter(&v) && v.fd>=0 && !v.height && !v.opened && !v.live.lost); leave(&v);
    assert(access("run/avatar/radio",F_OK)!=0 && access("run/avatar/leave",F_OK)!=0);
    tg_ui_close(ui); free(p); puts("version, armed/unknown, duplicate, read-only menu, Back, loss/recovery, crash/reentry OK");
}
