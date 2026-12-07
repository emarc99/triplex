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

/* ============================================================================
 * 2D Clohessy-Wiltshire LEO Rendezvous Physics Plant
 * ========================================================================== */

void triplex_plant_init(triplex_plant_t *p) {
    memset(p, 0, sizeof(*p));
    p->x_m    = TRIPLEX_INIT_X_M;
    p->y_m    = TRIPLEX_INIT_Y_M;
    p->vx_mps = TRIPLEX_INIT_VX_MPS;
    p->vy_mps = TRIPLEX_INIT_VY_MPS;
    p->phase  = PHASE_APPROACH;
}

static void cw_accel(double x, double vx, double vy, double fx, double fy,
                     double *ax, double *ay) {
    const double n = TRIPLEX_LEO_N_RAD_S;
    const double m = TRIPLEX_CRAFT_MASS_KG;
    *ax = (fx / m) + (2.0 * n * vy) + (3.0 * n * n * x);
    *ay = (fy / m) - (2.0 * n * vx);
}

void triplex_plant_step(triplex_plant_t *p, double fx_n, double fy_n) {
    if (p->phase != PHASE_APPROACH) {
        p->last_fx_n = 0.0;
        p->last_fy_n = 0.0;
        return;
    }

    double fx = sanitize_thrust(fx_n);
    double fy = sanitize_thrust(fy_n);
    const double dt = TRIPLEX_DT_SEC;

    /* RK2 (Heun) integration of Clohessy-Wiltshire equations */
    double ax1, ay1, ax2, ay2;
    cw_accel(p->x_m, p->vx_mps, p->vy_mps, fx, fy, &ax1, &ay1);

    double x_mid  = p->x_m + dt * p->vx_mps;
    double vx_mid = p->vx_mps + dt * ax1;
    double vy_mid = p->vy_mps + dt * ay1;
    cw_accel(x_mid, vx_mid, vy_mid, fx, fy, &ax2, &ay2);

    p->x_m    += 0.5 * dt * (p->vx_mps + vx_mid);
    p->y_m    += 0.5 * dt * (p->vy_mps + vy_mid);
    p->vx_mps += 0.5 * dt * (ax1 + ax2);
    p->vy_mps += 0.5 * dt * (ay1 + ay2);

    p->last_fx_n = fx;
    p->last_fy_n = fy;
    p->tick++;
    p->sim_time_s += dt;

    if (p->x_m <= TRIPLEX_DOCK_X_M) {
        if (fabs(p->vx_mps) <= TRIPLEX_DOCK_VX_MAX_MPS &&
            fabs(p->y_m)    <= TRIPLEX_DOCK_Y_M &&
            fabs(p->vy_mps) <= TRIPLEX_DOCK_VY_MAX_MPS &&
            p->x_m >= -0.05) {
            p->phase = PHASE_DOCKED;
        } else if (p->x_m <= 0.0 ||
                   fabs(p->vx_mps) > TRIPLEX_COLLIDE_VX_MPS ||
                   fabs(p->y_m)    > TRIPLEX_COLLIDE_Y_M) {
            p->phase = PHASE_COLLISION;
            p->collision_count++;
        }
    } else if (p->x_m > 35.0 || fabs(p->y_m) > 12.0 || p->sim_time_s > 90.0) {
        p->phase = PHASE_ABORTED;
    }
}

/* ============================================================================
 * Guidance Law (Zero Fault Branches — Fails Only From Real RAM State Corruption)
 * ========================================================================== */

void triplex_guidance_init(triplex_lane_state_t *st) {
    memset(st, 0, sizeof(*st));
    st->est_x_m      = TRIPLEX_INIT_X_M;
    st->est_y_m      = TRIPLEX_INIT_Y_M;
    st->est_vx_mps   = TRIPLEX_INIT_VX_MPS;
    st->est_vy_mps   = TRIPLEX_INIT_VY_MPS;
    st->integ_x      = 0.0;
    st->integ_y      = 0.0;
    st->guard_ptr    = (uint64_t)(uintptr_t)k_triplex_gains;
    st->filter_iters = TRIPLEX_NOMINAL_ITERS;
    st->tick_seq     = 0U;
}

void triplex_guidance_step(triplex_lane_state_t *st, const rcs_sensor_frame_t *sensor,
                           double *out_fx_n, double *out_fy_n, uint32_t *out_crc) {
    /* 1. Dereference guard_ptr (+0x30): non-canonical bit-flip causes real SIGSEGV */
    const double *gains = (const double *)(uintptr_t)st->guard_ptr;
    const double kp_vx = gains[0];
    const double ki_vx = gains[1];
    const double kp_y  = gains[2];
    const double kd_y  = gains[3];

    /* 2. Fixed-count observer refinement loop (+0x38 filter_iters):
     * volatile sink ensures compiler cannot elide loop when filter_iters is
     * bit-flipped to 0x40000004 (1B+ iterations -> triggers SCHED_SPORADIC cap).
     */
    volatile double observer_sink = 0.0;
    double est_x  = st->est_x_m;
    double est_y  = st->est_y_m;
    double est_vx = st->est_vx_mps;
    double est_vy = st->est_vy_mps;
    const double alpha = 0.75;

    for (uint32_t iter = 0; iter < st->filter_iters; iter++) {
        est_x  += alpha * (sensor->x_m    - est_x);
        est_y  += alpha * (sensor->y_m    - est_y);
        est_vx += alpha * (sensor->vx_mps - est_vx);
        est_vy += alpha * (sensor->vy_mps - est_vy);
        observer_sink = est_x * 1e-12;
    }
    (void)observer_sink;

    st->est_x_m    = est_x;
    st->est_y_m    = est_y;
    st->est_vx_mps = est_vx;
    st->est_vy_mps = est_vy;
    st->tick_seq   = sensor->tick;

    if (sensor->phase != PHASE_APPROACH) {
        *out_fx_n = 0.0;
        *out_fy_n = 0.0;
        *out_crc  = triplex_canonical_crc(st, 0.0, 0.0);
        return;
    }

    /* Smooth square-root-rational braking glide slope */
    double x_pos = (est_x > 0.0) ? est_x : 0.0;
    double vx_ref = -(0.030 + (0.32 * x_pos) / sqrt(x_pos + 0.90));
    double err_vx = vx_ref - est_vx;

    /* Update axial integrator ONLY while uncorrupted so a live IEEE-754
     * exponent SEU inside st->integ_x (+0x20..+0x27) propagates straight into
     * raw_fx and exposes the silent corruption to the 2oo3 voter.
     */
    if (isfinite(st->integ_x) && fabs(st->integ_x) < 1.0) {
        st->integ_x = clamp_d(st->integ_x + err_vx * TRIPLEX_DT_SEC, -0.25, 0.25);
    }
    if (isfinite(st->integ_y) && fabs(st->integ_y) < 1.0) {
        st->integ_y = clamp_d(st->integ_y - est_y * TRIPLEX_DT_SEC, -0.25, 0.25);
    }

    const double n = TRIPLEX_LEO_N_RAD_S;
    const double m = TRIPLEX_CRAFT_MASS_KG;
    double ff_x = -m * (2.0 * n * est_vy + 3.0 * n * n * est_x);
    double ff_y =  m * (2.0 * n * est_vx);

    double raw_fx = kp_vx * err_vx + ki_vx * st->integ_x + ff_x;
    double raw_fy = -kp_y * est_y - kd_y * est_vy + 15.0 * st->integ_y + ff_y;

    double fx = sanitize_thrust(raw_fx);
    double fy = sanitize_thrust(raw_fy);

    *out_fx_n = fx;
    *out_fy_n = fy;
    *out_crc  = triplex_canonical_crc(st, fx, fy);
}

/* ============================================================================
 * 2oo3 Exact Quorum Voter (plus 1-Lane and 1oo2 Dual baselines)
 * ========================================================================== */

static bool replies_match(const triplex_lane_reply_t *a, const triplex_lane_reply_t *b) {
    if (!a->valid || !b->valid) return false;
    if (a->crc32c != b->crc32c) return false;
    if (llround(a->fx_n * 1000.0) != llround(b->fx_n * 1000.0)) return false;
    if (llround(a->fy_n * 1000.0) != llround(b->fy_n * 1000.0)) return false;
    return true;
}

void triplex_vote(uint32_t mode, const triplex_lane_reply_t replies[TRIPLEX_NUM_LANES],
                  bool *io_abort_latch, triplex_vote_result_t *out) {
    memset(out, 0, sizeof(*out));

    if (mode == TRIPLEX_MODE_SINGLE) {
        if (replies[0].valid) {
            out->outcome    = VOTE_SINGLE;
            out->voted_fx_n = sanitize_thrust(replies[0].fx_n);
            out->voted_fy_n = sanitize_thrust(replies[0].fy_n);
            out->agreed_crc = replies[0].crc32c;
            out->scrub_state = replies[0].state;
        } else {
            out->outcome      = VOTE_SAFE_HOLD;
            out->faulted_mask = 0x1U;
            out->abort_latch  = true;
            if (io_abort_latch) *io_abort_latch = true;
        }
        return;
    }

    if (mode == TRIPLEX_MODE_DUAL_1OO2) {
        bool already_aborted = (io_abort_latch && *io_abort_latch);
        if (!already_aborted && replies_match(&replies[0], &replies[1])) {
            out->outcome     = VOTE_1OO2_AGREE;
            out->voted_fx_n  = sanitize_thrust(replies[0].fx_n);
            out->voted_fy_n  = sanitize_thrust(replies[0].fy_n);
            out->agreed_crc  = replies[0].crc32c;
            out->scrub_state = replies[0].state;
        } else {
            /* 1oo2 cannot tell which of the 2 channels lied: must abort! */
            out->outcome     = VOTE_1OO2_ABORT;
            out->abort_latch = true;
            if (io_abort_latch) *io_abort_latch = true;
            if (!replies[0].valid) out->faulted_mask |= 0x1U;
            if (!replies[1].valid) out->faulted_mask |= 0x2U;
            if (replies[0].valid && replies[1].valid &&
                !replies_match(&replies[0], &replies[1])) {
                out->faulted_mask |= 0x3U;
            }
        }
        return;
    }

    /* TRIPLEX_MODE_TRIPLEX_2OO3 */
    bool m01 = replies_match(&replies[0], &replies[1]);
    bool m02 = replies_match(&replies[0], &replies[2]);
    bool m12 = replies_match(&replies[1], &replies[2]);

    if (m01 && m02) {
        out->outcome      = VOTE_3OO3_UNANIMOUS;
        out->voted_fx_n   = sanitize_thrust(replies[0].fx_n);
        out->voted_fy_n   = sanitize_thrust(replies[0].fy_n);
        out->agreed_crc   = replies[0].crc32c;
        out->scrub_state  = replies[0].state;
        out->faulted_mask = 0U;
        out->need_scrub   = false;
        return;
    }

    if (m01) {
        out->outcome      = replies[2].valid ? VOTE_2OO3_MASKED : VOTE_2OO2_DEGRADED;
        out->voted_fx_n   = sanitize_thrust(replies[0].fx_n);
        out->voted_fy_n   = sanitize_thrust(replies[0].fy_n);
        out->agreed_crc   = replies[0].crc32c;
        out->scrub_state  = replies[0].state;
        out->faulted_mask = (1U << 2);
        out->need_scrub   = true;
        return;
    }

    if (m02) {
        out->outcome      = replies[1].valid ? VOTE_2OO3_MASKED : VOTE_2OO2_DEGRADED;
        out->voted_fx_n   = sanitize_thrust(replies[0].fx_n);
        out->voted_fy_n   = sanitize_thrust(replies[0].fy_n);
        out->agreed_crc   = replies[0].crc32c;
        out->scrub_state  = replies[0].state;
        out->faulted_mask = (1U << 1);
        out->need_scrub   = true;
        return;
    }

    if (m12) {
        out->outcome      = replies[0].valid ? VOTE_2OO3_MASKED : VOTE_2OO2_DEGRADED;
        out->voted_fx_n   = sanitize_thrust(replies[1].fx_n);
        out->voted_fy_n   = sanitize_thrust(replies[1].fy_n);
        out->agreed_crc   = replies[1].crc32c;
        out->scrub_state  = replies[1].state;
        out->faulted_mask = (1U << 0);
        out->need_scrub   = true;
        return;
    }

    /* Fewer than 2 agreeing lanes: fail-safe zero-thrust hold */
    out->outcome      = VOTE_SAFE_HOLD;
    out->voted_fx_n   = 0.0;
    out->voted_fy_n   = 0.0;
    out->faulted_mask = 0x7U;
    out->need_scrub   = false;
}

/* ============================================================================
 * Fixed-Memory Log2 Histogram (Zero Allocation in RT Loop)
 * ========================================================================== */

void triplex_hist_init(triplex_hist_t *h) {
    memset(h, 0, sizeof(*h));
    h->min_us = UINT64_MAX;
}

void triplex_hist_record(triplex_hist_t *h, uint64_t value_us) {
    size_t b = 0;
    if (value_us >= 2ULL) {
        uint64_t v = value_us;
        while (v >= 2ULL && b + 1 < TRIPLEX_HIST_BUCKETS) {
            v >>= 1;
            b++;
        }
    }
    h->buckets[b]++;
    h->count++;
    h->sum_us += value_us;
    if (value_us < h->min_us) h->min_us = value_us;
    if (value_us > h->max_us) h->max_us = value_us;
}

uint64_t triplex_hist_percentile(const triplex_hist_t *h, double q) {
    if (h->count == 0) return 0ULL;
    double target = q * (double)h->count;
    if (target < 1.0) target = 1.0;

    uint64_t cum = 0;
    for (size_t b = 0; b < TRIPLEX_HIST_BUCKETS; b++) {
        uint64_t c = h->buckets[b];
        if (c == 0) continue;
        if ((double)(cum + c) >= target) {
            uint64_t lo = (b == 0) ? 0ULL : (1ULL << b);
            uint64_t hi = (b == 0) ? 1ULL : ((1ULL << (b + 1)) - 1ULL);
            double frac = (target - (double)cum) / (double)c;
            if (frac < 0.0) frac = 0.0;
            if (frac > 1.0) frac = 1.0;
            uint64_t est = lo + (uint64_t)llround(frac * (double)(hi - lo));
            if (est < h->min_us) est = h->min_us;
            if (est > h->max_us) est = h->max_us;
            return est;
        }
        cum += c;
    }
    return h->max_us;
}

/* ============================================================================
 * Telemetry Snapshot & Static JSON Serialization
 * ========================================================================== */

void triplex_telemetry_init(triplex_telemetry_t *t, const char *target_label) {
    memset(t, 0, sizeof(*t));
    snprintf(t->target_label, sizeof(t->target_label), "%s",
             target_label ? target_label : "Unknown");
    t->mode = TRIPLEX_MODE_TRIPLEX_2OO3;
    triplex_plant_init(&t->plant);
    triplex_hist_init(&t->cycle_hist);
    triplex_hist_init(&t->vote_hist);
}

void triplex_log_event(triplex_telemetry_t *t, uint64_t ts_ms, const char *level, const char *msg) {
    uint32_t idx = t->event_head % TRIPLEX_EVENT_RING_SIZE;
    triplex_event_t *ev = &t->events[idx];
    ev->tick = t->total_ticks;
    ev->ts_ms = ts_ms;
    snprintf(ev->level, sizeof(ev->level), "%s", level ? level : "INFO");
    snprintf(ev->msg, sizeof(ev->msg), "%s", msg ? msg : "");
    t->event_head = (t->event_head + 1U) % TRIPLEX_EVENT_RING_SIZE;
    if (t->event_count < TRIPLEX_EVENT_RING_SIZE) {
        t->event_count++;
    }
}

const char *triplex_mode_name(uint32_t mode) {
    switch (mode) {
    case TRIPLEX_MODE_SINGLE:       return "1-Lane (No Redundancy)";
    case TRIPLEX_MODE_DUAL_1OO2:    return "1oo2 Dual (Fail-Abort)";
    case TRIPLEX_MODE_TRIPLEX_2OO3: return "3oo3 Triplex (2oo3 Self-Healing)";
    default:                        return "Unknown";
    }
}

const char *triplex_phase_name(uint32_t phase) {
    switch (phase) {
    case PHASE_APPROACH:  return "APPROACH";
    case PHASE_DOCKED:    return "DOCKED";
    case PHASE_ABORTED:   return "ABORTED";
    case PHASE_COLLISION: return "COLLISION";
    default:              return "UNKNOWN";
    }
}

const char *triplex_vote_name(uint32_t outcome) {
    switch (outcome) {
    case VOTE_NONE:           return "NONE";
    case VOTE_SINGLE:         return "SINGLE";
    case VOTE_1OO2_AGREE:     return "1OO2_AGREE";
    case VOTE_1OO2_ABORT:     return "1OO2_ABORT";
    case VOTE_3OO3_UNANIMOUS: return "3OO3_UNANIMOUS";
    case VOTE_2OO3_MASKED:    return "2OO3_MASKED";
    case VOTE_2OO2_DEGRADED:  return "2OO2_DEGRADED";
    case VOTE_SAFE_HOLD:      return "SAFE_HOLD";
    default:                  return "UNKNOWN";
    }
}

const char *triplex_lane_status_name(uint32_t status) {
    switch (status) {
    case LANE_OFFLINE:         return "OFFLINE";
    case LANE_SYNCED:          return "SYNCED";
    case LANE_DIVERGED_SDC:    return "DIVERGED_SDC";
    case LANE_HANG_SEFI:       return "HANG_SEFI";
    case LANE_CRASHED_SIGSEGV: return "CRASHED_SIGSEGV";
    case LANE_RESPAWNING:      return "RESPAWNING";
    default:                   return "UNKNOWN";
    }
}

static size_t append_json_escaped(char *dst, size_t cap, size_t off, const char *s) {
    for (size_t i = 0; s[i] != '\0'; i++) {
        unsigned char c = (unsigned char)s[i];
        const char *esc = NULL;
        char tmp[8];
        if (c == '\"') esc = "\\\"";
        else if (c == '\\') esc = "\\\\";
        else if (c == '\n') esc = "\\n";
        else if (c == '\r') esc = "\\r";
        else if (c == '\t') esc = "\\t";
        else if (c < 0x20) {
            snprintf(tmp, sizeof(tmp), "\\u%04x", (unsigned)c);
            esc = tmp;
        }
        if (esc) {
            size_t el = strlen(esc);
            if (off + el < cap) memcpy(dst + off, esc, el);
            off += el;
        } else {
            if (off + 1 < cap) dst[off] = (char)c;
            off++;
        }
    }
    return off;
}

size_t triplex_telemetry_to_json(const triplex_telemetry_t *t, char *buf, size_t cap) {
    size_t off = 0;
#define J_APPEND(...) do { \
    int n_ = snprintf(buf + (off < cap ? off : cap), \
                      (off < cap ? cap - off : 0), __VA_ARGS__); \
    if (n_ > 0) off += (size_t)n_; \
} while (0)

    uint64_t cyc_p50 = triplex_hist_percentile(&t->cycle_hist, 0.50);
    uint64_t cyc_p99 = triplex_hist_percentile(&t->cycle_hist, 0.99);
    uint64_t cyc_max = t->cycle_hist.count ? t->cycle_hist.max_us : 0ULL;
    uint64_t vot_p50 = triplex_hist_percentile(&t->vote_hist, 0.50);
    uint64_t vot_p99 = triplex_hist_percentile(&t->vote_hist, 0.99);
    uint64_t vot_max = t->vote_hist.count ? t->vote_hist.max_us : 0ULL;

    J_APPEND("{\"target\":\"");
    off = append_json_escaped(buf, cap, off, t->target_label);
    J_APPEND("\",\"mode\":%u,\"mode_name\":\"%s\",\"hog_mode\":%u,"
             "\"vote_outcome\":%u,\"vote_name\":\"%s\",\"abort_latched\":%s,"
             "\"plant\":{\"x_m\":%.4f,\"y_m\":%.4f,\"vx_mps\":%.4f,\"vy_mps\":%.4f,"
             "\"last_fx_n\":%.3f,\"last_fy_n\":%.3f,\"tick\":%u,\"phase\":%u,"
             "\"phase_name\":\"%s\",\"sim_time_s\":%.2f,\"unauthorized_writes\":%u,"
             "\"collision_count\":%u},"
             "\"voted_fx_n\":%.3f,\"voted_fy_n\":%.3f,\"max_corrupt_fx_n\":%.3f,"
             "\"counters\":{\"total_ticks\":%llu,\"unanimous_ticks\":%llu,"
             "\"masked_ticks\":%llu,\"corrupted_prevented\":%llu,\"missed_cycles\":%llu,"
             "\"total_seus\":%llu,\"total_heals\":%llu,\"last_heal_us\":%llu,"
             "\"max_heal_us\":%llu},"
             "\"cycle_us\":{\"count\":%llu,\"p50\":%llu,\"p99\":%llu,\"max\":%llu,\"buckets\":[",
             t->mode, triplex_mode_name(t->mode), t->hog_mode,
             t->vote_outcome, triplex_vote_name(t->vote_outcome),
             t->abort_latched ? "true" : "false",
             t->plant.x_m, t->plant.y_m, t->plant.vx_mps, t->plant.vy_mps,
             t->plant.last_fx_n, t->plant.last_fy_n, t->plant.tick, t->plant.phase,
             triplex_phase_name(t->plant.phase), t->plant.sim_time_s,
             t->plant.unauthorized_writes, t->plant.collision_count,
             t->voted_fx_n, t->voted_fy_n, t->max_corrupt_fx_n,
             (unsigned long long)t->total_ticks,
             (unsigned long long)t->unanimous_ticks,
             (unsigned long long)t->masked_ticks,
             (unsigned long long)t->corrupted_prevented,
             (unsigned long long)t->missed_cycles,
             (unsigned long long)t->total_seus,
             (unsigned long long)t->total_heals,
             (unsigned long long)t->last_heal_us,
             (unsigned long long)t->max_heal_us,
             (unsigned long long)t->cycle_hist.count,
             (unsigned long long)cyc_p50,
             (unsigned long long)cyc_p99,
             (unsigned long long)cyc_max);

    for (size_t b = 0; b < TRIPLEX_HIST_BUCKETS; b++) {
        J_APPEND("%s%llu", (b > 0 ? "," : ""), (unsigned long long)t->cycle_hist.buckets[b]);
    }
    J_APPEND("]},\"vote_us\":{\"count\":%llu,\"p50\":%llu,\"p99\":%llu,\"max\":%llu},"
             "\"lanes\":[",
             (unsigned long long)t->vote_hist.count,
             (unsigned long long)vot_p50,
             (unsigned long long)vot_p99,
             (unsigned long long)vot_max);

    for (size_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        const triplex_lane_telemetry_t *ln = &t->lanes[i];
        J_APPEND("%s{\"id\":%zu,\"pid\":%d,\"state_vaddr\":\"0x%llx\","
                 "\"status\":%u,\"status_name\":\"%s\",\"faults_total\":%u,"
                 "\"crc32c\":\"0x%08x\",\"raw_fx_n\":%.3f,\"raw_fy_n\":%.3f,"
                 "\"last_rtt_us\":%llu,\"cpu_ns\":%llu,\"last_heal_us\":%llu,"
                 "\"last_seu_addr\":\"0x%llx\",\"last_seu_old\":\"0x%02x\","
                 "\"last_seu_new\":\"0x%02x\"}",
                 (i > 0 ? "," : ""), i, ln->pid, (unsigned long long)ln->state_vaddr,
                 ln->status, triplex_lane_status_name(ln->status), ln->faults_total,
                 ln->crc32c, ln->raw_fx_n, ln->raw_fy_n,
                 (unsigned long long)ln->last_rtt_us,
                 (unsigned long long)ln->cpu_ns,
                 (unsigned long long)ln->last_heal_us,
                 (unsigned long long)ln->last_seu_addr,
                 (unsigned)ln->last_seu_old,
                 (unsigned)ln->last_seu_new);
    }

    J_APPEND("],\"events\":[");
    uint32_t cnt = t->event_count;
    uint32_t start = (t->event_count < TRIPLEX_EVENT_RING_SIZE)
                     ? 0U
                     : t->event_head;
    for (uint32_t i = 0; i < cnt; i++) {
        uint32_t idx = (start + i) % TRIPLEX_EVENT_RING_SIZE;
        const triplex_event_t *ev = &t->events[idx];
        J_APPEND("%s{\"tick\":%llu,\"ts_ms\":%llu,\"level\":\"%s\",\"msg\":\"",
                 (i > 0 ? "," : ""),
                 (unsigned long long)ev->tick,
                 (unsigned long long)ev->ts_ms,
                 ev->level);
        off = append_json_escaped(buf, cap, off, ev->msg);
        J_APPEND("\"}");
    }
    J_APPEND("]}");

    if (cap > 0) {
        buf[(off < cap) ? off : (cap - 1)] = '\0';
    }
#undef J_APPEND
    return off;
}
