/* N3 41539 only. SPDX-License-Identifier: AGPL-3.0-or-later */
#include "player.h"
#include "owners.h"
#include "tg_contract.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>

/* From OpenOFDM/tinkerglass-mod-fpvos 1acda90, service/video_out.c,
 * copyright 2026 Benedikt Kleiner (AGPL-3.0-or-later). N3's optional
 * codec dump writer asserts on its inotify watch outside DJI. Disable
 * only that writer, never emulate the decoder, allocator or display. */
#ifdef __ANDROID__
#define NO_DUMP(name) int name(void); int name(void) { return 0; }
NO_DUMP(debug_hub_init)
NO_DUMP(debug_hub_deinit)
NO_DUMP(debug_hub_set_dump_enable)
NO_DUMP(debug_hub_set_dump_disable)
NO_DUMP(debug_hub_dump_debuggerd)
NO_DUMP(debug_hub_dump_frame_buffer)
NO_DUMP(debug_hub_dump_stream_buffer)
#endif

/* One decoder per process and per session.lock. Also refuse other users of
 * the stock device, including aliases. A snapshot is not a kernel lock:
 * the bench must stay disconnected from live sources for the entire clip. */
static int idle_at(const char *proc, const char *node) {
    struct stat target;
    if (stat(node, &target) || !S_ISCHR(target.st_mode)) return 0;
    DIR *root = opendir(proc);
    if (!root) return 0;
    int idle = 0;
    for (;;) {
        errno = 0;
        struct dirent *p = readdir(root);
        if (!p) { idle = !errno; break; }
        if (*p->d_name < '0' || *p->d_name > '9') continue;
        char path[64];
        if (snprintf(path, sizeof path, "%s/fd", p->d_name) >= (int)sizeof path) break;
        int fd = openat(dirfd(root), path, O_RDONLY | O_CLOEXEC | O_DIRECTORY);
        if (fd < 0 && errno == ENOENT) continue; /* process exited */
        if (fd < 0) break;
        DIR *files = fdopendir(fd);
        if (!files) { close(fd); break; }
        int clear = 0;
        for (;;) {
            errno = 0;
            struct dirent *e = readdir(files);
            if (!e) { clear = !errno; break; }
            if (*e->d_name == '.') continue;
            struct stat s;
            if (fstatat(fd, e->d_name, &s, 0)) {
                if (errno == ENOENT) continue; /* descriptor closed */
                break;
            }
            if (S_ISCHR(s.st_mode) && s.st_rdev == target.st_rdev) break;
        }
        closedir(files);
        if (!clear) break;
    }
    closedir(root);
    return idle;
}

#ifdef __ANDROID__
int avatar_decoder_idle(void) {
    return !viewer_conflict(TG_PATH_RUN, TG_PATH_ANALOG_DIR) && idle_at("/proc", "/dev/hantrodec");
}
#endif
