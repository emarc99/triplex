#define _POSIX_C_SOURCE 200809L
#include "triplex.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* Static immutable controller gains referenced via st->guard_ptr (+0x30).
 * Flipping bit 47 of guard_ptr (+0x35 ^= 0x80) produces a non-canonical
 * pointer and triggers a real hardware SIGSEGV in triplex_guidance_step().
 */
static const double k_triplex_gains[4] = {
    320.0, /* [0] kp_vx: axial velocity proportional gain (N / (m/s)) */
    120.0, /* [1] ki_vx: axial integral gain */
    85.0,  /* [2] kp_y:  lateral position gain (N / m) */
    320.0  /* [3] kd_y:  lateral velocity damping gain (N / (m/s)) */
};

static double clamp_d(double v, double lo, double hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double sanitize_thrust(double v) {
    if (isnan(v)) {
        /* DAC rail saturation on NaN: hard-over +50.0 N */
        return TRIPLEX_MAX_THRUST_N;
    }
    if (isinf(v)) {
        return signbit(v) ? -TRIPLEX_MAX_THRUST_N : TRIPLEX_MAX_THRUST_N;
    }
    return clamp_d(v, -TRIPLEX_MAX_THRUST_N, TRIPLEX_MAX_THRUST_N);
}

const double *triplex_default_gains(void) {
    return k_triplex_gains;
}

/* ============================================================================
 * CRC-32C (Castagnoli, poly 0x82F63B78)
 * Standard check: triplex_crc32c("123456789", 9) == 0xE3069283
 * ========================================================================== */

uint32_t triplex_crc32c(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1) ^ (0x82F63B78U & mask);
        }
    }
    return ~crc;
}

uint32_t triplex_canonical_crc(const triplex_lane_state_t *st, double fx_n, double fy_n) {
    struct {
        triplex_scrub_state_t s;
        int64_t qfx_mn;
        int64_t qfy_mn;
    } canon;

    memset(&canon, 0, sizeof(canon));
    triplex_state_extract_scrub(st, &canon.s);
    canon.qfx_mn = (int64_t)llround(sanitize_thrust(fx_n) * 1000.0);
    canon.qfy_mn = (int64_t)llround(sanitize_thrust(fy_n) * 1000.0);
    return triplex_crc32c(&canon, sizeof(canon));
}

void triplex_state_extract_scrub(const triplex_lane_state_t *st, triplex_scrub_state_t *out) {
    out->est_x_m      = st->est_x_m;
    out->est_y_m      = st->est_y_m;
    out->est_vx_mps   = st->est_vx_mps;
    out->est_vy_mps   = st->est_vy_mps;
    out->integ_x      = st->integ_x;
    out->integ_y      = st->integ_y;
    out->filter_iters = st->filter_iters;
    out->tick_seq     = st->tick_seq;
}

void triplex_state_apply_scrub(triplex_lane_state_t *st, const triplex_scrub_state_t *in,
                               const double *gains_ptr) {
    st->est_x_m      = in->est_x_m;
    st->est_y_m      = in->est_y_m;
    st->est_vx_mps   = in->est_vx_mps;
    st->est_vy_mps   = in->est_vy_mps;
    st->integ_x      = in->integ_x;
    st->integ_y      = in->integ_y;
    st->guard_ptr    = (uint64_t)(uintptr_t)(gains_ptr ? gains_ptr : k_triplex_gains);
    st->filter_iters = in->filter_iters;
    st->tick_seq     = in->tick_seq;
}

