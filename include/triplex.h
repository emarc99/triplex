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
#define TRIPLEX_LANE_TIMEOUT_NS         5000000LL  /* 5.0 ms MsgReceive timeout */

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

/* ============================================================================
 * IPC & Device Protocol Structures
 * ========================================================================== */

typedef struct {
    uint32_t tick;
    uint32_t phase;
    uint64_t timestamp_ns;
    double   x_m;
    double   y_m;
    double   vx_mps;
    double   vy_mps;
} rcs_sensor_frame_t;

typedef struct {
    uint32_t tick;
    uint32_t vote_outcome;
    double   fx_n;
    double   fy_n;
    uint32_t arbiter_token;
    uint32_t flags;
} rcs_thruster_cmd_t;

typedef struct {
    uint16_t type;       /* QNX _IO_MSG or host triplex_lane_msg_type_t */
    uint16_t subtype;    /* triplex_lane_msg_type_t */
    uint32_t lane_id;
    int32_t  pid;
    uint32_t tick_seq;
    uint64_t state_vaddr;
    uint64_t cpu_ns;
    double   fx_n;
    double   fy_n;
    uint32_t crc32c;
    uint32_t valid;
    triplex_scrub_state_t state;
} triplex_lane_msg_t;

typedef struct {
    uint32_t cmd;          /* triplex_work_cmd_t */
    uint32_t expected_tick;
    rcs_sensor_frame_t sensor;
    uint32_t has_scrub;
    uint32_t reserved;
    triplex_scrub_state_t scrub;
} triplex_work_reply_t;

/* ============================================================================
 * Plant, Voter, Histogram, & Telemetry Structures
 * ========================================================================== */

typedef struct {
    double   x_m;
    double   y_m;
    double   vx_mps;
    double   vy_mps;
    double   last_fx_n;
    double   last_fy_n;
    uint32_t tick;
    uint32_t phase;
    double   sim_time_s;
    uint32_t unauthorized_writes;
    uint32_t collision_count;
} triplex_plant_t;

typedef struct {
    bool     valid;
    bool     timed_out;
    bool     crashed;
    double   fx_n;
    double   fy_n;
    uint32_t crc32c;
    uint64_t rtt_us;
    uint64_t cpu_ns;
    triplex_scrub_state_t state;
} triplex_lane_reply_t;

typedef struct {
    uint32_t outcome;
    double   voted_fx_n;
    double   voted_fy_n;
    uint32_t faulted_mask;  /* Bit i set if lane i diverged / timed out / crashed */
    uint32_t agreed_crc;
    bool     need_scrub;
    bool     abort_latch;
    triplex_scrub_state_t scrub_state;
} triplex_vote_result_t;

typedef struct {
    uint64_t buckets[TRIPLEX_HIST_BUCKETS];
    uint64_t count;
    uint64_t sum_us;
    uint64_t min_us;
    uint64_t max_us;
} triplex_hist_t;

typedef struct {
    uint64_t tick;
    uint64_t ts_ms;
    char     level[8];
    char     msg[128];
} triplex_event_t;

typedef struct {
    int32_t  pid;
    uint64_t state_vaddr;
    uint32_t status;
    uint32_t faults_total;
    uint32_t crc32c;
    uint32_t reserved;
    double   raw_fx_n;
    double   raw_fy_n;
    uint64_t last_rtt_us;
    uint64_t cpu_ns;
    uint64_t last_heal_us;
    uint64_t last_seu_addr;
    uint8_t  last_seu_old;
    uint8_t  last_seu_new;
    uint8_t  pad[6];
} triplex_lane_telemetry_t;

typedef struct {
    char     target_label[48];
    uint32_t mode;
    uint32_t hog_mode;
    uint32_t vote_outcome;
    bool     abort_latched;
    triplex_plant_t plant;
    double   voted_fx_n;
    double   voted_fy_n;
    double   max_corrupt_fx_n;
    uint64_t total_ticks;
    uint64_t unanimous_ticks;
    uint64_t masked_ticks;
    uint64_t corrupted_prevented;
    uint64_t missed_cycles;
    uint64_t total_seus;
    uint64_t total_heals;
    uint64_t last_heal_us;
    uint64_t max_heal_us;
    triplex_hist_t cycle_hist;
    triplex_hist_t vote_hist;
    triplex_lane_telemetry_t lanes[TRIPLEX_NUM_LANES];
    uint32_t event_head;
    uint32_t event_count;
    triplex_event_t events[TRIPLEX_EVENT_RING_SIZE];
} triplex_telemetry_t;

/* ============================================================================
 * Core Portable Functions (src/triplex_core.c)
 * ========================================================================== */

uint32_t triplex_crc32c(const void *data, size_t len);
uint32_t triplex_canonical_crc(const triplex_lane_state_t *st, double fx_n, double fy_n);

void triplex_state_extract_scrub(const triplex_lane_state_t *st, triplex_scrub_state_t *out);
void triplex_state_apply_scrub(triplex_lane_state_t *st, const triplex_scrub_state_t *in,
                               const double *gains_ptr);

void triplex_plant_init(triplex_plant_t *p);
void triplex_plant_step(triplex_plant_t *p, double fx_n, double fy_n);

const double *triplex_default_gains(void);
void triplex_guidance_init(triplex_lane_state_t *st);
void triplex_guidance_step(triplex_lane_state_t *st, const rcs_sensor_frame_t *sensor,
                           double *out_fx_n, double *out_fy_n, uint32_t *out_crc);

void triplex_vote(uint32_t mode, const triplex_lane_reply_t replies[TRIPLEX_NUM_LANES],
                  bool *io_abort_latch, triplex_vote_result_t *out);

void triplex_hist_init(triplex_hist_t *h);
void triplex_hist_record(triplex_hist_t *h, uint64_t value_us);
uint64_t triplex_hist_percentile(const triplex_hist_t *h, double q);

void triplex_telemetry_init(triplex_telemetry_t *t, const char *target_label);
void triplex_log_event(triplex_telemetry_t *t, uint64_t ts_ms, const char *level, const char *msg);
size_t triplex_telemetry_to_json(const triplex_telemetry_t *t, char *buf, size_t cap);

const char *triplex_mode_name(uint32_t mode);
const char *triplex_phase_name(uint32_t phase);
const char *triplex_vote_name(uint32_t outcome);
const char *triplex_lane_status_name(uint32_t status);

#ifdef __cplusplus
}
#endif

#endif /* TRIPLEX_H */
