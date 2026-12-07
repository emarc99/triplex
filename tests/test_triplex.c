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

int main(void) {
    test_abi_and_crc();
    test_voter_truth_table();
    test_histogram_and_nominal_docking();
    return 0;
}
