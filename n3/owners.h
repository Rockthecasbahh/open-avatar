/* Observations only: never create or change another viewer's files.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef AVATAR_N3_OWNERS_H
#define AVATAR_N3_OWNERS_H
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

static inline int busy(const char *path) {
    int fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0) return errno == ENOENT ? 0 : -1;
    struct stat s;
    int result = -1;
    if (!fstat(fd, &s) && S_ISREG(s.st_mode)) {
        if (!flock(fd, LOCK_SH | LOCK_NB)) result = 0;
        else if (errno == EWOULDBLOCK) result = 1;
    }
    close(fd);
    return result;
}

/* A missing flying flag does not mean disarmed. Video also requires a fresh
 * report from the stock UI and a separate check of the decoder device. */
static inline const char *viewer_conflict(const char *run, const char *analog) {
    char path[512];
    struct stat s;
    int n = snprintf(path, sizeof path, "%s/flying", analog);
    if (n < 0 || n >= (int)sizeof path) return "Invalid Analog path";
    if (!lstat(path, &s)) return "Aircraft armed - stay in O4";
    if (errno != ENOENT) return "Unknown aircraft state";
    const char *files[] = { "service.lock", "fpvos/view.lock", "open_ofdm/view.lock" };
    const char *owners[] = { "Analog active", "fpvOS active", "OpenOFDM active" };
    for (unsigned i = 0; i < sizeof files / sizeof *files; ++i) {
        n = snprintf(path, sizeof path, "%s/%s", i ? run : analog, files[i]);
        if (n < 0 || n >= (int)sizeof path) return "Invalid run path";
        int state = busy(path);
        if (state < 0) return "Unknown viewer owner";
        if (state) return owners[i];
    }
    return NULL;
}
#endif
