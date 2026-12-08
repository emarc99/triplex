#define _POSIX_C_SOURCE 200809L
#define _QNX_SOURCE

#include "triplex.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_running = 1;

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static uint64_t thread_cpu_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0) {
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
    }
    return 0ULL;
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <lane_id 0..2>\n", argv[0]);
        return EXIT_FAILURE;
    }

    uint32_t lane_id = (uint32_t)strtoul(argv[1], NULL, 10);
    if (lane_id >= TRIPLEX_NUM_LANES) {
        fprintf(stderr, "Invalid lane_id %u\n", lane_id);
        return EXIT_FAILURE;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    /* Allocate deterministic 64-byte state in a dedicated anonymous page so
     * seu-ray can target it cleanly via /proc/<pid>/as.
     */
    void *page = mmap(NULL, 4096, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANON, -1, 0);
    if (page == MAP_FAILED) {
        perror("mmap");
        return EXIT_FAILURE;
    }
    memset(page, 0, 4096);
    triplex_lane_state_t *st = (triplex_lane_state_t *)page;
    triplex_guidance_init(st);

    int coid = -1;
    for (int tries = 0; tries < 250 && g_running; tries++) {
        coid = name_open(TRIPLEX_LOCKSTEP_NAME, 0);
        if (coid != -1) break;
        struct timespec req = { 0, 20000000L };
        nanosleep(&req, NULL);
    }
    if (coid == -1) {
        perror("name_open triplex_lockstep");
        munmap(page, 4096);
        return EXIT_FAILURE;
    }

    triplex_lane_msg_t msg;
    triplex_work_reply_t work;

    memset(&msg, 0, sizeof(msg));
    msg.type        = 0x00; /* Non-_IO message */
    msg.subtype     = TRIPLEX_MSG_READY;
    msg.lane_id     = lane_id;
    msg.pid         = (int32_t)getpid();
    msg.tick_seq    = st->tick_seq;
    msg.state_vaddr = (uint64_t)(uintptr_t)st;
    msg.cpu_ns      = thread_cpu_ns();
    msg.valid       = 1U;
    triplex_state_extract_scrub(st, &msg.state);

    while (g_running) {
        memset(&work, 0, sizeof(work));
        if (MsgSend(coid, &msg, sizeof(msg), &work, sizeof(work)) == -1) {
            break;
        }

        if (work.cmd == TRIPLEX_WORK_EXIT) {
            break;
        }

        /* Apply majority checkpoint scrub before stepping if healed/restarted */
        if (work.has_scrub != 0U || work.cmd == TRIPLEX_WORK_SCRUB) {
            triplex_state_apply_scrub(st, &work.scrub, triplex_default_gains());
        }

        double fx_n = 0.0;
        double fy_n = 0.0;
        uint32_t crc = 0U;
        triplex_guidance_step(st, &work.sensor, &fx_n, &fy_n, &crc);

        memset(&msg, 0, sizeof(msg));
        msg.type        = 0x00;
        msg.subtype     = TRIPLEX_MSG_RESULT;
        msg.lane_id     = lane_id;
        msg.pid         = (int32_t)getpid();
        msg.tick_seq    = st->tick_seq;
        msg.state_vaddr = (uint64_t)(uintptr_t)st;
        msg.cpu_ns      = thread_cpu_ns();
        msg.fx_n        = fx_n;
        msg.fy_n        = fy_n;
        msg.crc32c      = crc;
        msg.valid       = 1U;
        triplex_state_extract_scrub(st, &msg.state);
    }

    name_close(coid);
    munmap(page, 4096);
    return EXIT_SUCCESS;
}
