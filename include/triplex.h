#ifndef TRIPLEX_H
#define TRIPLEX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Triplex Constants & QNX 8.0 / POSIX ABI Contract
 * ========================================================================== */

#define TRIPLEX_NUM_LANES               3U
#define TRIPLEX_TICK_HZ                 100U
#define TRIPLEX_DT_SEC                  0.010

/* ISS 408 km LEO circular orbital mean motion (~92.7 min period) */
#define TRIPLEX_LEO_N_RAD_S             0.001131
#define TRIPLEX_CRAFT_MASS_KG           420.0
#define TRIPLEX_MAX_THRUST_N            50.0

/* Initial 20 m R-bar / V-bar final proximity rendezvous approach */
#define TRIPLEX_INIT_X_M                20.0
#define TRIPLEX_INIT_Y_M                1.60
#define TRIPLEX_INIT_VX_MPS             -0.35
#define TRIPLEX_INIT_VY_MPS             -0.08

/* Soft-capture docking gate vs collision thresholds */
#define TRIPLEX_DOCK_X_M                0.10
#define TRIPLEX_DOCK_Y_M                0.06
#define TRIPLEX_DOCK_VX_MAX_MPS         0.08
#define TRIPLEX_DOCK_VY_MAX_MPS         0.04
#define TRIPLEX_COLLIDE_VX_MPS          0.12
#define TRIPLEX_COLLIDE_Y_M             0.18

/* Real-time & SCHED_SPORADIC bounds (post-APS QNX 8.0 enforcement) */
#define TRIPLEX_NOMINAL_ITERS           4U
#define TRIPLEX_SPORADIC_PRIO_HIGH      55
#define TRIPLEX_SPORADIC_PRIO_LOW       12
#define TRIPLEX_SPORADIC_MAX_REPL       4
#define TRIPLEX_SPORADIC_BUDGET_NS      1500000L   /* 1.5 ms high-prio budget */
#define TRIPLEX_SPORADIC_PERIOD_NS      10000000L  /* 10.0 ms repl period */
#define TRIPLEX_ARBITER_PRIO            62
#define TRIPLEX_RCS_PRIO                60
#define TRIPLEX_STATE_PRIO              15
#define TRIPLEX_LANE_TIMEOUT_NS         2000000LL  /* 2.0 ms MsgReceive timeout */

/* Real RAM bit-flip (SEU) byte offsets inside triplex_lane_state_t */
#define TRIPLEX_SEU_OFF_INTEG_EXP       0x27U
#define TRIPLEX_SEU_MASK_INTEG_EXP      0x40U      /* IEEE-754 exp MSB -> hard-over */
#define TRIPLEX_SEU_OFF_GUARD_PTR       0x35U
#define TRIPLEX_SEU_MASK_GUARD_PTR      0x80U      /* x86_64 bit-47 -> non-canonical SIGSEGV */
#define TRIPLEX_SEU_OFF_FILTER_ITERS    0x3BU
#define TRIPLEX_SEU_MASK_FILTER_ITERS   0x40U      /* 4 -> 0x40000004 iters -> SEFI hang */

/* QNX 8.0 pathname-space & lockstep channel endpoints */
#define TRIPLEX_DEV_SENSORS             "/dev/rcs/sensors"
#define TRIPLEX_DEV_THRUSTER            "/dev/rcs/thruster"
#define TRIPLEX_DEV_STATE               "/dev/triplex/state"
#define TRIPLEX_DEV_CTL                 "/dev/triplex/ctl"
#define TRIPLEX_LOCKSTEP_NAME           "triplex_lockstep"
#define TRIPLEX_PULSE_TICK              1
#define TRIPLEX_ARBITER_TOKEN           0x54524950U /* "TRIP" */

/* Host verification fallback endpoints */
#define TRIPLEX_HOST_SOCK_PATH          "/tmp/triplex_lockstep.sock"
#define TRIPLEX_HOST_STATE_PATH         "/tmp/triplex_state.json"

#define TRIPLEX_HIST_BUCKETS            20
#define TRIPLEX_EVENT_RING_SIZE         24
#define TRIPLEX_JSON_CAP                8192

/* ============================================================================
 * Enumerations
 * ========================================================================== */

typedef enum {
    TRIPLEX_MODE_SINGLE       = 0,
    TRIPLEX_MODE_DUAL_1OO2    = 1,
    TRIPLEX_MODE_TRIPLEX_2OO3 = 2
} triplex_mode_t;

typedef enum {
    PHASE_APPROACH  = 0,
    PHASE_DOCKED    = 1,
    PHASE_ABORTED   = 2,
    PHASE_COLLISION = 3
} triplex_dock_phase_t;

typedef enum {
    VOTE_NONE           = 0,
    VOTE_SINGLE         = 1,
    VOTE_1OO2_AGREE     = 2,
    VOTE_1OO2_ABORT     = 3,
    VOTE_3OO3_UNANIMOUS = 4,
    VOTE_2OO3_MASKED    = 5,
    VOTE_2OO2_DEGRADED  = 6,
    VOTE_SAFE_HOLD      = 7
} triplex_vote_outcome_t;

typedef enum {
    LANE_OFFLINE         = 0,
    LANE_SYNCED          = 1,
    LANE_DIVERGED_SDC    = 2,
    LANE_HANG_SEFI       = 3,
    LANE_CRASHED_SIGSEGV = 4,
    LANE_RESPAWNING      = 5
} triplex_lane_status_t;

typedef enum {
    SEU_KIND_SDC  = 0, /* Silent Data Corruption: IEEE-754 exponent flip */
    SEU_KIND_SEFI = 1, /* Single-Event Functional Interrupt: loop bound flip */
    SEU_KIND_SEGV = 2  /* Pointer bit-flip -> hardware SIGSEGV */
} triplex_seu_kind_t;

typedef enum {
    TRIPLEX_WORK_STEP  = 1,
    TRIPLEX_WORK_SCRUB = 2,
    TRIPLEX_WORK_EXIT  = 3
} triplex_work_cmd_t;

typedef enum {
    TRIPLEX_MSG_READY  = 1,
    TRIPLEX_MSG_RESULT = 2
} triplex_lane_msg_type_t;

typedef enum {
    HOG_OFF  = 0,
    HOG_LOW  = 1, /* CPU 0 lower priority than arbiter (FIFO/RR 10) */
    HOG_HIGH = 2  /* CPU 0 equal/competing priority with arbiter (FIFO 62) */
} triplex_hog_mode_t;

/* ============================================================================
 * 64-Byte Radiation-Target State Struct (Exact ABI Layout)
 * ========================================================================== */

typedef struct {
    double   est_x_m;       /* +0x00 */
    double   est_y_m;       /* +0x08 */
    double   est_vx_mps;    /* +0x10 */
    double   est_vy_mps;    /* +0x18 */
    double   integ_x;       /* +0x20 (+0x27 XOR 0x40 => exponent bit flip) */
    double   integ_y;       /* +0x28 */
    uint64_t guard_ptr;     /* +0x30 (+0x35 XOR 0x80 => non-canonical ptr -> SIGSEGV) */
    uint32_t filter_iters;  /* +0x38 (+0x3B XOR 0x40 => 0x40000004 iters -> SEFI) */
    uint32_t tick_seq;      /* +0x3C */
} triplex_lane_state_t;

_Static_assert(sizeof(triplex_lane_state_t) == 64, "triplex_lane_state_t must be 64 bytes");
_Static_assert(offsetof(triplex_lane_state_t, integ_x) == 0x20, "integ_x offset mismatch");
_Static_assert(offsetof(triplex_lane_state_t, guard_ptr) == 0x30, "guard_ptr offset mismatch");
_Static_assert(offsetof(triplex_lane_state_t, filter_iters) == 0x38, "filter_iters offset mismatch");
_Static_assert(offsetof(triplex_lane_state_t, tick_seq) == 0x3C, "tick_seq offset mismatch");

/* Canonical ASLR-invariant state snapshot used for CRC-32C & lane scrubbing */
typedef struct {
    double   est_x_m;
    double   est_y_m;
    double   est_vx_mps;
    double   est_vy_mps;
    double   integ_x;
    double   integ_y;
    uint32_t filter_iters;
    uint32_t tick_seq;
} triplex_scrub_state_t;

_Static_assert(sizeof(triplex_scrub_state_t) == 56, "triplex_scrub_state_t must be 56 bytes");


#ifdef __cplusplus
}
#endif

#endif /* TRIPLEX_H */
