#define _POSIX_C_SOURCE 200809L

#include "triplex.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static bool write_exact(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, p + off, len - off);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            return false;
        }
        off += (size_t)n;
    }
    return true;
}

static bool read_exact(int fd, void *buf, size_t len) {
    uint8_t *p = (uint8_t *)buf;
    size_t off = 0;
    while (off < len) {
        ssize_t n = read(fd, p + off, len - off);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            return false;
        }
        off += (size_t)n;
    }
    return true;
}

/* ============================================================================
 * Unit Tests
 * ========================================================================== */

static void test_abi_and_crc(void) {
    assert(sizeof(triplex_lane_state_t) == 64U);
    assert(sizeof(triplex_scrub_state_t) == 56U);
    assert(triplex_crc32c("123456789", 9) == 0xE3069283U);

    triplex_lane_state_t a, b;
    triplex_guidance_init(&a);
    triplex_guidance_init(&b);
    /* Simulate distinct ASLR virtual addresses for k_gains */
    b.guard_ptr = a.guard_ptr ^ 0x0000123400005000ULL;
    assert(triplex_canonical_crc(&a, -12.345, 3.210) ==
           triplex_canonical_crc(&b, -12.345, 3.210));
    assert(triplex_canonical_crc(&a, -12.345, 3.210) !=
           triplex_canonical_crc(&a,  50.000, 3.210));
    printf("[PASS] ABI layout (64B), CRC-32C vector (0xE3069283), ASLR invariance\n");
}

static void test_voter_truth_table(void) {
    triplex_lane_reply_t r[3];
    memset(r, 0, sizeof(r));
    for (int i = 0; i < 3; i++) {
        r[i].valid  = true;
        r[i].fx_n   = -10.5;
        r[i].fy_n   = 2.25;
        r[i].crc32c = 0xAABBCCDDU;
        r[i].state.est_x_m = 10.0;
    }

    triplex_vote_result_t vr;
    bool abort_latch = false;

    /* 3oo3 Unanimous */
    triplex_vote(TRIPLEX_MODE_TRIPLEX_2OO3, r, &abort_latch, &vr);
    assert(vr.outcome == VOTE_3OO3_UNANIMOUS);
    assert(vr.faulted_mask == 0U);
    assert(!vr.need_scrub);
    assert(fabs(vr.voted_fx_n - (-10.5)) < 1e-9);

    /* 2oo3 Masked (Lane 1 lies with +50 N) */
    r[1].fx_n = 50.0;
    r[1].crc32c = 0xDEADBEEFU;
    triplex_vote(TRIPLEX_MODE_TRIPLEX_2OO3, r, &abort_latch, &vr);
    assert(vr.outcome == VOTE_2OO3_MASKED);
    assert(vr.faulted_mask == (1U << 1));
    assert(vr.need_scrub);
    assert(fabs(vr.voted_fx_n - (-10.5)) < 1e-9);

    /* 2oo2 Degraded (Lane 0 crashes / invalid) */
    r[1].fx_n = -10.5;
    r[1].crc32c = 0xAABBCCDDU;
    r[0].valid = false;
    r[0].crashed = true;
    triplex_vote(TRIPLEX_MODE_TRIPLEX_2OO3, r, &abort_latch, &vr);
    assert(vr.outcome == VOTE_2OO2_DEGRADED);
    assert(vr.faulted_mask == (1U << 0));
    assert(vr.need_scrub);
    assert(fabs(vr.voted_fx_n - (-10.5)) < 1e-9);

    /* Safe Hold (no 2 lanes agree) */
    r[2].fx_n = 1.0;
    r[2].crc32c = 0x11111111U;
    triplex_vote(TRIPLEX_MODE_TRIPLEX_2OO3, r, &abort_latch, &vr);
    assert(vr.outcome == VOTE_SAFE_HOLD);
    assert(fabs(vr.voted_fx_n) < 1e-9);

    /* 1oo2 Dual Abort on disagreement */
    r[0].valid = true;
    r[1].valid = true;
    r[1].fx_n = 50.0;
    r[1].crc32c = 0xBAD00001U;
    abort_latch = false;
    triplex_vote(TRIPLEX_MODE_DUAL_1OO2, r, &abort_latch, &vr);
    assert(vr.outcome == VOTE_1OO2_ABORT);
    assert(abort_latch);
    assert(fabs(vr.voted_fx_n) < 1e-9);

    printf("[PASS] 2oo3 / 2oo2 / Safe-Hold / 1oo2-Abort voter truth table\n");
}

static void test_histogram_and_nominal_docking(void) {
    triplex_hist_t h;
    triplex_hist_init(&h);
    for (int i = 0; i < 99; i++) triplex_hist_record(&h, 10000ULL);
    triplex_hist_record(&h, 25000ULL);
    assert(h.count == 100ULL);
    assert(h.max_us == 25000ULL);
    uint64_t p50 = triplex_hist_percentile(&h, 0.50);
    assert(p50 >= 8192ULL && p50 <= 16383ULL);

    triplex_plant_t plant;
    triplex_plant_init(&plant);
    triplex_lane_state_t st;
    triplex_guidance_init(&st);

    for (uint32_t t = 0; t < 6000U && plant.phase == PHASE_APPROACH; t++) {
        rcs_sensor_frame_t s = {
            .tick = plant.tick,
            .phase = plant.phase,
            .timestamp_ns = 0ULL,
            .x_m = plant.x_m,
            .y_m = plant.y_m,
            .vx_mps = plant.vx_mps,
            .vy_mps = plant.vy_mps
        };
        double fx = 0.0, fy = 0.0;
        uint32_t crc = 0U;
        triplex_guidance_step(&st, &s, &fx, &fy, &crc);
        triplex_plant_step(&plant, fx, fy);
    }

    assert(plant.phase == PHASE_DOCKED);
    assert(plant.x_m <= TRIPLEX_DOCK_X_M);
    assert(fabs(plant.vx_mps) <= TRIPLEX_DOCK_VX_MAX_MPS);
    assert(fabs(plant.y_m) <= TRIPLEX_DOCK_Y_M);
    printf("[PASS] Histogram percentiles & nominal CW docking (docked at t=%.2fs, x=%.3fm, vx=%.3fm/s)\n",
           plant.sim_time_s, plant.x_m, plant.vx_mps);
}

/* ============================================================================
 * Multi-Process Real /proc/<pid>/mem Integration Harness
 * ========================================================================== */

typedef struct {
    pid_t pid;
    int fd;
    uint64_t vaddr;
} test_lane_t;

static void child_worker(uint32_t id, int fd, pid_t parent_pid) {
    prctl(PR_SET_PTRACER, (unsigned long)parent_pid, 0, 0, 0);
    void *page = mmap(NULL, 4096, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANON, -1, 0);
    if (page == MAP_FAILED) _exit(2);
    memset(page, 0, 4096);
    triplex_lane_state_t *st = (triplex_lane_state_t *)page;
    triplex_guidance_init(st);

    triplex_lane_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.subtype = TRIPLEX_MSG_READY;
    msg.lane_id = id;
    msg.pid = (int32_t)getpid();
    msg.state_vaddr = (uint64_t)(uintptr_t)st;
    msg.valid = 1U;
    triplex_state_extract_scrub(st, &msg.state);
    if (!write_exact(fd, &msg, sizeof(msg))) _exit(3);

    triplex_work_reply_t work;
    while (read_exact(fd, &work, sizeof(work))) {
        if (work.cmd == TRIPLEX_WORK_EXIT) break;
        if (work.has_scrub || work.cmd == TRIPLEX_WORK_SCRUB) {
            triplex_state_apply_scrub(st, &work.scrub, triplex_default_gains());
        }
        double fx = 0.0, fy = 0.0;
        uint32_t crc = 0U;
        triplex_guidance_step(st, &work.sensor, &fx, &fy, &crc);

        memset(&msg, 0, sizeof(msg));
        msg.subtype = TRIPLEX_MSG_RESULT;
        msg.lane_id = id;
        msg.pid = (int32_t)getpid();
        msg.tick_seq = st->tick_seq;
        msg.state_vaddr = (uint64_t)(uintptr_t)st;
        msg.fx_n = fx;
        msg.fy_n = fy;
        msg.crc32c = crc;
        msg.valid = 1U;
        triplex_state_extract_scrub(st, &msg.state);
        if (!write_exact(fd, &msg, sizeof(msg))) break;
    }
    close(fd);
    munmap(page, 4096);
    _exit(0);
}

static void test_kill_lane(test_lane_t *ln) {
    if (ln->fd >= 0) {
        close(ln->fd);
        ln->fd = -1;
    }
    if (ln->pid > 0) {
        kill(ln->pid, SIGKILL);
        int st = 0;
        waitpid(ln->pid, &st, 0);
        ln->pid = 0;
    }
}

static void test_spawn_lane(uint32_t id, test_lane_t *ln) {
    int sv[2];
    assert(socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);
    pid_t parent = getpid();
    pid_t pid = fork();
    assert(pid >= 0);
    if (pid == 0) {
        close(sv[0]);
        child_worker(id, sv[1], parent);
        _exit(0);
    }
    close(sv[1]);
    ln->pid = pid;
    ln->fd = sv[0];

    triplex_lane_msg_t ready;
    assert(read_exact(ln->fd, &ready, sizeof(ready)));
    ln->vaddr = ready.state_vaddr;
}

static void inject_proc_mem(const test_lane_t *ln, uint32_t offset, uint8_t mask) {
    char pbuf[64];
    snprintf(pbuf, sizeof(pbuf), "/proc/%d/mem", (int)ln->pid);
    int fd = open(pbuf, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "FATAL: open(%s, O_RDWR) failed: %s\n", pbuf, strerror(errno));
        assert(fd != -1);
    }
    uint8_t b = 0U;
    off_t addr = (off_t)(ln->vaddr + offset);
    assert(lseek(fd, addr, SEEK_SET) != (off_t)-1);
    assert(read(fd, &b, 1) == 1);
    b ^= mask;
    assert(lseek(fd, addr, SEEK_SET) != (off_t)-1);
    assert(write(fd, &b, 1) == 1);
    close(fd);
}

typedef struct {
    uint32_t final_phase;
    bool abort_latched;
    double final_x;
    double final_vx;
    uint64_t missed_cycles;
    uint64_t prevented;
    uint64_t heals;
    uint64_t max_heal_us;
    uint64_t segvs_observed;
    uint64_t sefis_observed;
    uint64_t sdcs_observed;
} campaign_stats_t;

static campaign_stats_t run_mp_campaign(uint32_t mode, int num_flips, const char *fixed_kind) {
    test_lane_t lanes[3];
    for (int i = 0; i < 3; i++) {
        lanes[i].pid = 0;
        lanes[i].fd = -1;
        lanes[i].vaddr = 0ULL;
    }

    uint32_t n_lanes = (mode == TRIPLEX_MODE_SINGLE) ? 1U :
                       (mode == TRIPLEX_MODE_DUAL_1OO2 ? 2U : 3U);
    for (uint32_t i = 0; i < n_lanes; i++) {
        test_spawn_lane(i, &lanes[i]);
    }

    triplex_plant_t plant;
    triplex_plant_init(&plant);
    bool abort_latch = false;
    bool pending_scrub[3] = { false, false, false };
    triplex_scrub_state_t scrub_buf[3];
    memset(scrub_buf, 0, sizeof(scrub_buf));

    campaign_stats_t stats;
    memset(&stats, 0, sizeof(stats));

    const char *kinds[3] = { "sdc", "sefi", "crash" };
    int flips_done = 0;

    for (uint32_t tick = 0; tick < 6000U && plant.phase == PHASE_APPROACH; tick++) {
        /* Inject flips cleanly starting at tick 120, spaced every 80 ticks */
        if (flips_done < num_flips && tick >= 120U && ((tick - 120U) % 80U) == 0U) {
            uint32_t lid = (n_lanes == 1U) ? 0U :
                           (n_lanes == 2U ? 1U : (uint32_t)(flips_done % 3));
            const char *k = fixed_kind ? fixed_kind : kinds[flips_done % 3];
            if (strcmp(k, "sdc") == 0) {
                inject_proc_mem(&lanes[lid], TRIPLEX_SEU_OFF_INTEG_EXP, TRIPLEX_SEU_MASK_INTEG_EXP);
            } else if (strcmp(k, "sefi") == 0) {
                inject_proc_mem(&lanes[lid], TRIPLEX_SEU_OFF_FILTER_ITERS, TRIPLEX_SEU_MASK_FILTER_ITERS);
            } else {
                inject_proc_mem(&lanes[lid], TRIPLEX_SEU_OFF_GUARD_PTR, TRIPLEX_SEU_MASK_GUARD_PTR);
            }
            flips_done++;
        }

        rcs_sensor_frame_t sensor = {
            .tick = plant.tick,
            .phase = plant.phase,
            .timestamp_ns = 0ULL,
            .x_m = plant.x_m,
            .y_m = plant.y_m,
            .vx_mps = plant.vx_mps,
            .vy_mps = plant.vy_mps
        };

        for (uint32_t i = 0; i < n_lanes; i++) {
            triplex_work_reply_t wrep;
            memset(&wrep, 0, sizeof(wrep));
            wrep.cmd = pending_scrub[i] ? TRIPLEX_WORK_SCRUB : TRIPLEX_WORK_STEP;
            wrep.expected_tick = sensor.tick + 1U;
            wrep.sensor = sensor;
            wrep.has_scrub = pending_scrub[i] ? 1U : 0U;
            wrep.scrub = scrub_buf[i];
            pending_scrub[i] = false;
            assert(write_exact(lanes[i].fd, &wrep, sizeof(wrep)));
        }

        triplex_lane_reply_t replies[3];
        memset(replies, 0, sizeof(replies));
        struct pollfd pfds[3];
        for (uint32_t i = 0; i < 3U; i++) {
            pfds[i].fd = (i < n_lanes) ? lanes[i].fd : -1;
            pfds[i].events = POLLIN;
            pfds[i].revents = 0;
        }

        uint64_t deadline = now_ns() + 20000000ULL; /* 20 ms for WSL2 CFS scheduling margin */
        for (;;) {
            int rem_cnt = 0;
            for (uint32_t i = 0; i < n_lanes; i++) {
                if (pfds[i].fd >= 0) rem_cnt++;
            }
            if (rem_cnt == 0) break;
            uint64_t cur = now_ns();
            if (cur >= deadline) break;
            int wms = (int)((deadline - cur + 999999ULL) / 1000000ULL);
            if (wms < 1) wms = 1;
            int pr = poll(pfds, 3U, wms);
            if (pr <= 0) continue;

            for (uint32_t i = 0; i < n_lanes; i++) {
                if (pfds[i].fd < 0 || pfds[i].revents == 0) continue;
                triplex_lane_msg_t rmsg;
                if (!read_exact(pfds[i].fd, &rmsg, sizeof(rmsg))) {
                    replies[i].crashed = true;
                    int wst = 0;
                    waitpid(lanes[i].pid, &wst, 0);
                    assert(WIFSIGNALED(wst) && WTERMSIG(wst) == SIGSEGV);
                    close(lanes[i].fd);
                    lanes[i].fd = -1;
                    lanes[i].pid = 0;
                    stats.segvs_observed++;
                } else {
                    replies[i].valid  = true;
                    replies[i].fx_n   = rmsg.fx_n;
                    replies[i].fy_n   = rmsg.fy_n;
                    replies[i].crc32c = rmsg.crc32c;
                    replies[i].state  = rmsg.state;
                }
                pfds[i].fd = -1;
            }
        }

        for (uint32_t i = 0; i < n_lanes; i++) {
            if (pfds[i].fd >= 0) {
                replies[i].timed_out = true;
                stats.sefis_observed++;
            }
        }

        triplex_vote_result_t vr;
        triplex_vote(mode, replies, &abort_latch, &vr);

        if (vr.outcome == VOTE_2OO3_MASKED) {
            stats.prevented++;
            stats.sdcs_observed++;
        } else if (vr.outcome == VOTE_2OO2_DEGRADED) {
            stats.prevented++;
        } else if (vr.outcome == VOTE_SAFE_HOLD) {
            stats.missed_cycles++;
        }

        triplex_plant_step(&plant, vr.voted_fx_n, vr.voted_fy_n);

        if (mode == TRIPLEX_MODE_TRIPLEX_2OO3 && vr.need_scrub) {
            for (uint32_t i = 0; i < 3U; i++) {
                if ((vr.faulted_mask & (1U << i)) != 0U) {
                    uint64_t t0 = now_ns();
                    test_kill_lane(&lanes[i]);
                    test_spawn_lane(i, &lanes[i]);
                    uint64_t h_us = (now_ns() - t0) / 1000ULL;
                    pending_scrub[i] = true;
                    scrub_buf[i] = vr.scrub_state;
                    stats.heals++;
                    if (h_us > stats.max_heal_us) stats.max_heal_us = h_us;
                }
            }
        }
    }

    for (uint32_t i = 0; i < n_lanes; i++) {
        test_kill_lane(&lanes[i]);
    }

    stats.final_phase = plant.phase;
    stats.abort_latched = abort_latch;
    stats.final_x = plant.x_m;
    stats.final_vx = plant.vx_mps;
    return stats;
}

static void test_single_fault_proofs(void) {
    /* 1. Prove +0x35 ^= 0x80 causes a genuine OS hardware SIGSEGV (not SIGKILL) */
    test_lane_t l0;
    test_spawn_lane(0U, &l0);
    rcs_sensor_frame_t sensor = {
        .tick = 1U, .phase = PHASE_APPROACH, .timestamp_ns = 0ULL,
        .x_m = 15.0, .y_m = 0.5, .vx_mps = -0.5, .vy_mps = 0.0
    };
    triplex_work_reply_t work;
    memset(&work, 0, sizeof(work));
    work.cmd = TRIPLEX_WORK_STEP;
    work.expected_tick = 1U;
    work.sensor = sensor;
    assert(write_exact(l0.fd, &work, sizeof(work)));
    triplex_lane_msg_t rmsg;
    assert(read_exact(l0.fd, &rmsg, sizeof(rmsg)));

    inject_proc_mem(&l0, TRIPLEX_SEU_OFF_GUARD_PTR, TRIPLEX_SEU_MASK_GUARD_PTR);
    assert(write_exact(l0.fd, &work, sizeof(work)));
    int wst = 0;
    assert(waitpid(l0.pid, &wst, 0) == l0.pid);
    assert(WIFSIGNALED(wst) && WTERMSIG(wst) == SIGSEGV);
    close(l0.fd);

    /* 2. Prove +0x3B ^= 0x40 causes a genuine CPU spin hang (child alive, times out >5 ms) */
    test_lane_t l2;
    test_spawn_lane(2U, &l2);
    assert(write_exact(l2.fd, &work, sizeof(work)));
    assert(read_exact(l2.fd, &rmsg, sizeof(rmsg)));

    inject_proc_mem(&l2, TRIPLEX_SEU_OFF_FILTER_ITERS, TRIPLEX_SEU_MASK_FILTER_ITERS);
    assert(write_exact(l2.fd, &work, sizeof(work)));
    struct pollfd pfd = { .fd = l2.fd, .events = POLLIN, .revents = 0 };
    assert(poll(&pfd, 1, 5) == 0);
    assert(waitpid(l2.pid, &wst, WNOHANG) == 0); /* Still spinning alive */
    test_kill_lane(&l2);

    printf("[PASS] Direct /proc/pid/mem fault proofs: SIGSEGV (sig=11) & SEFI runaway spin (>5ms alive)\n");
}

int main(void) {
    signal(SIGPIPE, SIG_IGN);

    test_abi_and_crc();
    test_voter_truth_table();
    test_histogram_and_nominal_docking();
    test_single_fault_proofs();

    /* Baseline 1: 1-Lane fails under real /proc/<pid>/mem exponent bit-flip */
    campaign_stats_t s1 = run_mp_campaign(TRIPLEX_MODE_SINGLE, 1, "sdc");
    assert(s1.final_phase != PHASE_DOCKED);
    printf("[PASS] Baseline 1-Lane failed docking on /proc/pid/mem SDC flip (phase=%s, x=%.2fm)\n",
           triplex_phase_name(s1.final_phase), s1.final_x);

    /* Baseline 2: 1oo2 Dual aborts thrusters under real /proc/<pid>/mem exponent bit-flip -> fails docking */
    campaign_stats_t s2 = run_mp_campaign(TRIPLEX_MODE_DUAL_1OO2, 1, "sdc");
    assert(s2.abort_latched);
    assert(s2.final_phase != PHASE_DOCKED);
    printf("[PASS] Baseline 1oo2 Dual forced thruster abort on /proc/pid/mem SDC flip (phase=%s, x=%.2fm, vx=%.2fm/s)\n",
           triplex_phase_name(s2.final_phase), s2.final_x, s2.final_vx);

    /* Triplex 3oo3: 24-hit randomized South Atlantic Anomaly storm (8 SDC + 8 SEFI + 8 SIGSEGV).
     * Note: On WSL2, /proc/sys/kernel/core_pattern pipes SIGSEGV through /wsl-capture-crash
     * (~29 ms socket EOF latency), so the 20 ms voter deadline cleanly masks both SEFI hangs
     * and SIGSEGV crashes via timeout with 0 missed cycles.
     */
    campaign_stats_t s3 = run_mp_campaign(TRIPLEX_MODE_TRIPLEX_2OO3, 24, NULL);
    assert(s3.final_phase == PHASE_DOCKED);
    assert(s3.missed_cycles == 0ULL);
    assert(s3.heals == 24ULL);
    assert(s3.sdcs_observed == 8ULL);
    assert((s3.sefis_observed + s3.segvs_observed) == 16ULL);
    assert(s3.final_x <= TRIPLEX_DOCK_X_M);
    assert(fabs(s3.final_vx) <= TRIPLEX_DOCK_VX_MAX_MPS);

    printf("[PASS] Triplex 3oo3 DOCKED through 24 real /proc/pid/mem SEUs "
           "(8 SDC + 16 SEFI/SIGSEGV) | missed=%llu heals=%llu max_heal=%llu us "
           "x=%.3fm vx=%.3fm/s\n",
           (unsigned long long)s3.missed_cycles,
           (unsigned long long)s3.heals,
           (unsigned long long)s3.max_heal_us,
           s3.final_x, s3.final_vx);
    fflush(stdout);

    return 0;
}
