// SPDX-License-Identifier: BSD-2-Clause-Patent
// Read-only filter for the instrumented launch.js stream. One process per batch.
#include <errno.h>
#include <inttypes.h>
#include <libproc.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/proc_info.h>
#include <time.h>
#include <unistd.h>

// The private XNU flavor returns kernel thread IDs. PROC_PIDLISTTHREADS
// instead returns cthread_self pointers, unsuitable for PIDTHREADID64INFO.
#ifndef PROC_PIDLISTTHREADIDS
#define PROC_PIDLISTTHREADIDS 28
#endif

struct Target {
    uint64_t epoch, start_us, tid;
    int pid;
};

static int sample(struct Target *t) {
    // fill_taskthreadlist returns task queue order. Pin its first entry once.
    // Never switch to another worker if that thread or the application exits.
    const uint64_t before = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000;
    if (before < t->start_us || before - t->start_us > 9500000) return ERANGE;
    errno = 0;
    if (!t->tid && (proc_pidinfo(t->pid, PROC_PIDLISTTHREADIDS, 0,
                                    &t->tid, sizeof(t->tid)) != (int)sizeof(t->tid) || !t->tid))
        return errno ? errno : ESRCH;
    struct proc_threadinfo info = {0};
    if (proc_pidinfo(t->pid, PROC_PIDTHREADID64INFO, t->tid, &info, sizeof(info))
        != (int)sizeof(info)) return errno ? errno : ESRCH;
    const uint64_t after = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000;
    // pth_*_time are ns per fill_taskthreadinfo. Timestamp the read midpoint.
    printf("maincpu %" PRIu64 " %d %" PRIu64 " %" PRIu64 " %" PRIu64
           " %" PRIu64 " %d %d %" PRIu64 "\n",
           t->epoch, t->pid, t->tid, (before + after) / 2 - t->start_us,
           info.pth_user_time, info.pth_system_time, info.pth_run_state,
           info.pth_curpri, after - before);
    return 0;
}

int main(void) {
    struct Target target = {0};
    char line[1024];
    struct pollfd input = {STDIN_FILENO, POLLIN, 0};
    // Don't hide queued boundary markers from poll behind a stdio buffer.
    setvbuf(stdin, NULL, _IONBF, 0);
    for (;;) {
        int ready = poll(&input, 1, target.pid ? 5 : -1);
        if (ready < 0) {
            if (errno == EINTR) continue;
            return 1;
        }
        if (ready) {
            if (!fgets(line, sizeof(line), stdin)) break;
            fputs(line, stdout);
            if (!strncmp(line, "launch ", 7)) target.pid = 0;
            if (strncmp(line, "main_begin ", 11)) continue;
            target = (struct Target){0};
            if (sscanf(line, "main_begin %" SCNu64 " %d %" SCNu64,
                       &target.epoch, &target.pid, &target.start_us) != 3 ||
                target.pid <= 0 || !target.start_us) return 2;
        }
        int err = sample(&target);
        if (err) {
            printf("maincpu_error %" PRIu64 " %d %d\n", target.epoch, target.pid, err);
            target.pid = 0;
        }
    }
    return ferror(stdin) || fflush(stdout) != 0;
}
