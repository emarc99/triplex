#define _POSIX_C_SOURCE 200809L
#define _QNX_SOURCE

#include "triplex.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <secpol/secpol.h>
#include <signal.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <sys/syspage.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

extern char **environ;

typedef union {
    struct _pulse pulse;
    triplex_lane_msg_t lane;
} mgr_rx_t;

typedef struct {
    pid_t pid;
    int32_t active_scoid;
    int parked_rcvid;
    bool expecting_reply;
    bool pending_scrub;
    bool respawning;
    triplex_scrub_state_t scrub_buf;
    uint64_t dispatch_cyc;
    uint64_t fault_start_cyc;
    uint64_t prev_cpu_ns;
} lane_rt_t;

static volatile sig_atomic_t g_running = 1;
static char g_lane_bin[256] = "/usr/bin/triplex-lane";

static lane_rt_t g_lanes[TRIPLEX_NUM_LANES];
static triplex_telemetry_t g_telem;
static triplex_scrub_state_t g_last_good_scrub;

static pthread_mutex_t g_snap_mtx = PTHREAD_MUTEX_INITIALIZER;
static char g_json_snapshot[TRIPLEX_JSON_CAP];
static size_t g_json_len = 0;

static int g_pending_mode = -1;
static int g_pending_reset = 0;
static int g_pending_hog = -1;
static char g_pending_seu_log[128] = "";
static bool g_has_pending_seu_log = false;

static pthread_mutex_t g_hog_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_hog_cv  = PTHREAD_COND_INITIALIZER;
static uint32_t g_hog_state = HOG_OFF;

static iofunc_attr_t g_attr_state;
static iofunc_attr_t g_attr_ctl;

static uint64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t cycles_to_us(uint64_t dc, uint64_t cps) {
    if (cps == 0ULL) return 0ULL;
    return (uint64_t)(((__uint128_t)dc * 1000000ULL) / (__uint128_t)cps);
}

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static void resolve_lane_binary(const char *override_path) {
    if (override_path && access(override_path, X_OK) == 0) {
        snprintf(g_lane_bin, sizeof(g_lane_bin), "%s", override_path);
        return;
    }
    const char *candidates[] = {
        "/usr/bin/triplex-lane",
        "./triplex-lane",
        "./build/qnx/triplex-lane",
        "/data/triplex/triplex-lane"
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        if (access(candidates[i], X_OK) == 0) {
            snprintf(g_lane_bin, sizeof(g_lane_bin), "%s", candidates[i]);
            return;
        }
    }
}

/* Measure cross-process CPU consumption using QNX ClockId() + clock_gettime()
 * (requires PROCMGR_AID_XPROCESS_QUERY) to verify SCHED_SPORADIC containment.
 */
static uint64_t query_lane_cpu_ns(pid_t pid) {
    if (pid <= 0) return 0ULL;
    int cid = ClockId(pid, 1);
    if (cid == -1) {
        cid = ClockId(pid, 0);
    }
    if (cid == -1) return 0ULL;
    struct timespec ts;
    if (clock_gettime((clockid_t)cid, &ts) == 0) {
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
    }
    return 0ULL;
}

static void reap_zombies_nonblocking(void) {
    int st = 0;
    while (waitpid(-1, &st, WNOHANG) > 0) {
        /* Reap terminated lane replicas without blocking the 100 Hz arbiter */
    }
}

static void kill_lane_if_alive(uint32_t id) {
    /* If the lane is REPLY-blocked on our lockstep channel, unblock it with
     * MsgError BEFORE SIGKILL so QNX Neutrino can deliver the fatal signal
     * immediately without waiting for _PULSE_CODE_UNBLOCK handling.
     */
    if (g_lanes[id].parked_rcvid != 0) {
        MsgError(g_lanes[id].parked_rcvid, ECANCELED);
        g_lanes[id].parked_rcvid = 0;
    }
    if (g_lanes[id].pid > 0) {
        kill(g_lanes[id].pid, SIGKILL);
        g_lanes[id].pid = 0;
    }
    g_lanes[id].active_scoid = -1;
    g_lanes[id].expecting_reply = false;
    reap_zombies_nonblocking();
}

static int spawn_lane(uint32_t id) {
    char id_str[8];
    snprintf(id_str, sizeof(id_str), "%u", id);
    char *argv[] = { g_lane_bin, id_str, NULL };

    pid_t pid = 0;
    int rc = -1;
    posix_spawnattr_t attr;
    if (posix_spawnattr_init(&attr) == 0) {
        /* Transition child replica from arbiter_t -> lane_t per image/policy.txt
         * ("derive_type arbiter_t lane lane_t"), or explicit "lane_t" in --secpol=open.
         */
        if (secpol_posix_spawnattr_settypeid(NULL, &attr, "lane", 0) == 0 ||
            secpol_posix_spawnattr_settypeid(NULL, &attr, "lane_t", SECPOL_TYPE_NAME) == 0) {
            rc = posix_spawn(&pid, g_lane_bin, NULL, &attr, argv, environ);
        }
        posix_spawnattr_destroy(&attr);
    }
    if (rc != 0) {
        rc = posix_spawn(&pid, g_lane_bin, NULL, NULL, argv, environ);
    }
    if (rc != 0) {
        return -1;
    }
    g_lanes[id].pid = pid;
    g_lanes[id].parked_rcvid = 0;
    g_lanes[id].expecting_reply = false;
    g_lanes[id].prev_cpu_ns = 0ULL;
    g_telem.lanes[id].pid = (int32_t)pid;
    return 0;
}

/* ============================================================================
 * CPU 0 Interference Demonstration Thread (hog off / low=10 / high=63)
 * ========================================================================== */

static void *hog_thread_fn(void *arg) {
    (void)arg;
    ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)1U); /* Same CPU 0 as arbiter */

    volatile uint64_t sink = 0;
    uint32_t active_mode = HOG_OFF;

    while (g_running) {
        pthread_mutex_lock(&g_hog_mtx);
        while (g_running && g_hog_state == HOG_OFF) {
            active_mode = HOG_OFF;
            pthread_cond_wait(&g_hog_cv, &g_hog_mtx);
        }
        uint32_t next_mode = g_hog_state;
        pthread_mutex_unlock(&g_hog_mtx);

        if (!g_running) break;

        if (next_mode != active_mode) {
            active_mode = next_mode;
            struct sched_param sp;
            memset(&sp, 0, sizeof(sp));
            /* Keep LOW hog at prio 9 (below sshd prio 10, state prio 15, and arbiter prio 62) */
            sp.sched_priority = (active_mode == HOG_HIGH) ? 63 : 9;
            SchedSet(0, 0, SCHED_FIFO, &sp);
        }

        if (active_mode == HOG_LOW) {
            /* Continuous busy spin at prio 9: arbiter (prio 62) preempts cleanly */
            for (int k = 0; k < 20000; k++) {
                sink += (uint64_t)k * 3ULL;
            }
        } else if (active_mode == HOG_HIGH) {
            /* 8.5 ms CPU burst at prio 63 then 3.5 ms sleep to prove priority inversion
             * cleanly shifts 100 Hz cycle periods into the 16..32 ms histogram bucket.
             */
            uint64_t t0 = monotonic_ns();
            while (monotonic_ns() - t0 < 8500000ULL) {
                sink += 1ULL;
            }
            struct timespec slp = { 0, 3500000L };
            nanosleep(&slp, NULL);
        }
    }
    (void)sink;
    return NULL;
}

/* ============================================================================
 * Low-Priority Resource Manager Thread: /dev/triplex/state & /dev/triplex/ctl
 * ========================================================================== */

static int state_io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    char local[TRIPLEX_JSON_CAP];
    size_t total = 0;

    pthread_mutex_lock(&g_snap_mtx);
    total = g_json_len;
    if (total >= sizeof(local)) total = sizeof(local) - 1U;
    memcpy(local, g_json_snapshot, total);
    local[total] = '\0';
    pthread_mutex_unlock(&g_snap_mtx);

    if ((size_t)ocb->offset >= total) {
        MsgReply(ctp->rcvid, 0, NULL, 0);
        return _RESMGR_NOREPLY;
    }

    size_t nleft = total - (size_t)ocb->offset;
    size_t req = _IO_READ_GET_NBYTES(msg);
    size_t nbytes = (req < nleft) ? req : nleft;

    MsgReply(ctp->rcvid, (int)nbytes, local + ocb->offset, nbytes);
    ocb->offset += (off_t)nbytes;
    return _RESMGR_NOREPLY;
}

static int ctl_io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    if (nbytes > 256U) return EMSGSIZE;
    if (nbytes > (size_t)ctp->info.srcmsglen - (size_t)ctp->offset - sizeof(io_write_t)) {
        return EBADMSG;
    }

    char cmd[257];
    memset(cmd, 0, sizeof(cmd));
    if (nbytes > 0U && resmgr_msgget(ctp, cmd, nbytes, sizeof(msg->i)) == -1) {
        return errno;
    }
    cmd[nbytes] = '\0';
    while (nbytes > 0U && (cmd[nbytes - 1U] == '\n' || cmd[nbytes - 1U] == '\r' || cmd[nbytes - 1U] == ' ')) {
        cmd[--nbytes] = '\0';
    }

    pthread_mutex_lock(&g_snap_mtx);
    if (strcmp(cmd, "mode single") == 0) g_pending_mode = TRIPLEX_MODE_SINGLE;
    else if (strcmp(cmd, "mode dual") == 0) g_pending_mode = TRIPLEX_MODE_DUAL_1OO2;
    else if (strcmp(cmd, "mode triplex") == 0) g_pending_mode = TRIPLEX_MODE_TRIPLEX_2OO3;
    else if (strcmp(cmd, "reset") == 0) g_pending_reset = 1;
    else if (strcmp(cmd, "hog off") == 0) g_pending_hog = HOG_OFF;
    else if (strcmp(cmd, "hog low") == 0) g_pending_hog = HOG_LOW;
    else if (strcmp(cmd, "hog high") == 0) g_pending_hog = HOG_HIGH;
    else if (strncmp(cmd, "seu ", 4) == 0) {
        snprintf(g_pending_seu_log, sizeof(g_pending_seu_log), "%.*s",
                 (int)(sizeof(g_pending_seu_log) - 1), cmd);
        g_has_pending_seu_log = true;
    }
    pthread_mutex_unlock(&g_snap_mtx);

    _IO_SET_WRITE_NBYTES(ctp, _IO_WRITE_GET_NBYTES(msg));
    return _RESMGR_NPARTS(0);
}

static void *state_resmgr_thread(void *arg) {
    (void)arg;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = TRIPLEX_STATE_PRIO;
    SchedSet(0, 0, SCHED_RR, &sp);

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) return NULL;

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t c_st, c_ctl;
    resmgr_io_funcs_t io_st, io_ctl;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &c_st, _RESMGR_IO_NFUNCS, &io_st);
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &c_ctl, _RESMGR_IO_NFUNCS, &io_ctl);

    io_st.read   = state_io_read;
    io_ctl.write = ctl_io_write;

    iofunc_attr_init(&g_attr_state, S_IFNAM | 0444, 0, 0);
    iofunc_attr_init(&g_attr_ctl,   S_IFNAM | 0666, 0, 0);

    secpol_file_t *sh = secpol_open(NULL, 0);
    bool perms = false;

    if (secpol_resmgr_attach(sh, dpp, &rattr, TRIPLEX_DEV_STATE, _FTYPE_ANY, 0,
                             &c_st, &io_st, &g_attr_state, &perms) == -1) {
        resmgr_attach(dpp, &rattr, TRIPLEX_DEV_STATE, _FTYPE_ANY, 0, &c_st, &io_st, &g_attr_state);
    }
    if (secpol_resmgr_attach(sh, dpp, &rattr, TRIPLEX_DEV_CTL, _FTYPE_ANY, 0,
                             &c_ctl, &io_ctl, &g_attr_ctl, &perms) == -1) {
        resmgr_attach(dpp, &rattr, TRIPLEX_DEV_CTL, _FTYPE_ANY, 0, &c_ctl, &io_ctl, &g_attr_ctl);
    }

    resmgr_context_t *ctp = resmgr_context_alloc(dpp);
    while (g_running && ctp != NULL) {
        ctp = resmgr_block(ctp);
        if (ctp == NULL) break;
        resmgr_handler(ctp);
    }
    if (sh != NULL) secpol_close(sh);
    return NULL;
}

/* ============================================================================
 * Helpers for Lockstep Channel & RCS Device I/O
 * ========================================================================== */

static int open_retry(const char *path, int oflag) {
    for (int i = 0; i < 200 && g_running; i++) {
        int fd = open(path, oflag);
        if (fd != -1) return fd;
        struct timespec req = { 0, 20000000L };
        nanosleep(&req, NULL);
    }
    return -1;
}

static int find_lane_by_scoid(int32_t scoid) {
    for (int i = 0; i < (int)TRIPLEX_NUM_LANES; i++) {
        if (g_lanes[i].active_scoid == scoid) return i;
    }
    return -1;
}

static void publish_json_snapshot(void) {
    char tmp[TRIPLEX_JSON_CAP];
    size_t len = triplex_telemetry_to_json(&g_telem, tmp, sizeof(tmp));
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1U;
    tmp[len++] = '\n';
    if (len < sizeof(tmp)) tmp[len] = '\0';

    pthread_mutex_lock(&g_snap_mtx);
    memcpy(g_json_snapshot, tmp, len + 1U);
    g_json_len = len;
    pthread_mutex_unlock(&g_snap_mtx);
}

static void apply_pending_controls(int fd_thruster, uint64_t cps) {
    int p_mode = -1, p_reset = 0, p_hog = -1;
    char seu_line[128] = "";
    bool has_seu = false;

    pthread_mutex_lock(&g_snap_mtx);
    p_mode  = g_pending_mode;  g_pending_mode  = -1;
    p_reset = g_pending_reset; g_pending_reset = 0;
    p_hog   = g_pending_hog;   g_pending_hog   = -1;
    if (g_has_pending_seu_log) {
        snprintf(seu_line, sizeof(seu_line), "%s", g_pending_seu_log);
        g_has_pending_seu_log = false;
        has_seu = true;
    }
    pthread_mutex_unlock(&g_snap_mtx);

    if (has_seu) {
        unsigned lid = 0, oldb = 0, newb = 0;
        unsigned long long addr = 0ULL;
        char kind[16] = "";
        if (sscanf(seu_line, "seu %u %llx %x %x %15s", &lid, &addr, &oldb, &newb, kind) == 5 &&
            lid < TRIPLEX_NUM_LANES) {
            g_telem.total_seus++;
            g_telem.lanes[lid].faults_total++;
            g_telem.lanes[lid].last_seu_addr = (uint64_t)addr;
            g_telem.lanes[lid].last_seu_old  = (uint8_t)oldb;
            g_telem.lanes[lid].last_seu_new  = (uint8_t)newb;
            char msg[128];
            snprintf(msg, sizeof(msg),
                     "SEU [%s] injected in Lane %u @ 0x%llx (0x%02x -> 0x%02x)",
                     kind, lid, addr, oldb, newb);
            triplex_log_event(&g_telem, monotonic_ms(), "FAULT", msg);
        }
    }

    if (p_hog >= HOG_OFF && p_hog <= HOG_HIGH) {
        g_telem.hog_mode = (uint32_t)p_hog;
        pthread_mutex_lock(&g_hog_mtx);
        g_hog_state = (uint32_t)p_hog;
        pthread_cond_broadcast(&g_hog_cv);
        pthread_mutex_unlock(&g_hog_mtx);
        triplex_hist_init(&g_telem.cycle_hist);
        char msg[128];
        snprintf(msg, sizeof(msg), "CPU 0 Hog set to %s (histogram reset)",
                 p_hog == HOG_OFF ? "OFF" : (p_hog == HOG_LOW ? "LOW (prio 9)" : "HIGH (prio 63)"));
        triplex_log_event(&g_telem, monotonic_ms(), "INFO", msg);
    }

    if (p_mode >= TRIPLEX_MODE_SINGLE && p_mode <= TRIPLEX_MODE_TRIPLEX_2OO3 &&
        (uint32_t)p_mode != g_telem.mode) {
        g_telem.mode = (uint32_t)p_mode;
        p_reset = 1;
        char msg[128];
        snprintf(msg, sizeof(msg), "Mode switched to %s", triplex_mode_name(g_telem.mode));
        triplex_log_event(&g_telem, monotonic_ms(), "INFO", msg);
    }

    if (p_reset) {
        rcs_thruster_cmd_t rcmd;
        memset(&rcmd, 0, sizeof(rcmd));
        rcmd.arbiter_token = TRIPLEX_ARBITER_TOKEN;
        rcmd.flags = 1U;
        ssize_t rw = write(fd_thruster, &rcmd, sizeof(rcmd));
        (void)rw;

        g_telem.abort_latched = false;
        g_telem.max_corrupt_fx_n = 0.0;
        g_telem.total_ticks = 0ULL;
        g_telem.unanimous_ticks = 0ULL;
        g_telem.masked_ticks = 0ULL;
        g_telem.corrupted_prevented = 0ULL;
        g_telem.missed_cycles = 0ULL;
        g_telem.total_seus = 0ULL;
        g_telem.total_heals = 0ULL;
        g_telem.last_heal_us = 0ULL;
        g_telem.max_heal_us = 0ULL;
        triplex_hist_init(&g_telem.cycle_hist);
        triplex_hist_init(&g_telem.vote_hist);
        triplex_plant_init(&g_telem.plant);

        triplex_scrub_state_t clean;
        clean.est_x_m      = TRIPLEX_INIT_X_M;
        clean.est_y_m      = TRIPLEX_INIT_Y_M;
        clean.est_vx_mps   = TRIPLEX_INIT_VX_MPS;
        clean.est_vy_mps   = TRIPLEX_INIT_VY_MPS;
        clean.integ_x      = 0.0;
        clean.integ_y      = 0.0;
        clean.filter_iters = TRIPLEX_NOMINAL_ITERS;
        clean.tick_seq     = 0U;
        g_last_good_scrub  = clean;

        for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
            g_telem.lanes[i].faults_total = 0U;
            g_telem.lanes[i].last_heal_us = 0ULL;
            g_telem.lanes[i].last_seu_addr = 0ULL;
            g_telem.lanes[i].last_seu_old = 0U;
            g_telem.lanes[i].last_seu_new = 0U;
        }

        uint32_t needed = (g_telem.mode == TRIPLEX_MODE_SINGLE) ? 1U :
                          (g_telem.mode == TRIPLEX_MODE_DUAL_1OO2 ? 2U : 3U);
        for (uint32_t i = 0; i < needed; i++) {
            /* If a lane is hung in SEFI or corrupted from a non-healing baseline mode,
             * respawn a fresh process cleanly so the new run starts pristine.
             */
            if (g_lanes[i].pid <= 0 || g_telem.lanes[i].status != LANE_SYNCED) {
                kill_lane_if_alive(i);
                g_lanes[i].fault_start_cyc = ClockCycles();
                g_lanes[i].respawning = false;
                g_lanes[i].pending_scrub = true;
                g_lanes[i].scrub_buf = clean;
                spawn_lane(i);
            } else {
                g_lanes[i].pending_scrub = true;
                g_lanes[i].scrub_buf = clean;
            }
        }
        (void)cps;
        triplex_log_event(&g_telem, monotonic_ms(), "INFO", "Docking approach reset to 20.0 m");
    }
}

int main(int argc, char *argv[]) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    resolve_lane_binary(argc > 1 ? argv[1] : NULL);

    memset(g_lanes, 0, sizeof(g_lanes));
    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        g_lanes[i].active_scoid = -1;
    }

    triplex_telemetry_init(&g_telem, "QNX SDP 8.0 (QEMU x86_64)");
    triplex_log_event(&g_telem, monotonic_ms(), "INFO", "Triplex lockstep arbiter booting");
    publish_json_snapshot();

    /* Pin arbiter to CPU 0 at SCHED_FIFO priority 62 */
    ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)1U);
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = TRIPLEX_ARBITER_PRIO;
    SchedSet(0, 0, SCHED_FIFO, &sp);

    /* Retain exact minimum runtime abilities (including PROCMGR_AID_XPROCESS_QUERY
     * for ClockId(pid, 1), PROCMGR_AID_PUBLIC_CHANNEL for name_attach/resmgr, and
     * PROCMGR_AID_PRIORITY/SCHEDULE for worker threads), then lock all others.
     */
    procmgr_ability(0,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SPAWN,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SETTYPEID,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PATHSPACE,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PUBLIC_CHANNEL,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_CHANNEL_CONNECT,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_CONNECTION,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_XPROCESS_QUERY,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SIGNAL,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_WAIT,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PRIORITY,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_SCHEDULE,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_TIMER,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PROT_EXEC,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_MAP_FIXED,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY  | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL);

    int fd_sensors = open_retry(TRIPLEX_DEV_SENSORS, O_RDONLY);
    int fd_thruster = open_retry(TRIPLEX_DEV_THRUSTER, O_RDWR);
    if (fd_sensors == -1 || fd_thruster == -1) {
        fprintf(stderr, "Failed to open %s or %s (is drv-rcs running?)\n",
                TRIPLEX_DEV_SENSORS, TRIPLEX_DEV_THRUSTER);
        return EXIT_FAILURE;
    }

    name_attach_t *attach = name_attach(NULL, TRIPLEX_LOCKSTEP_NAME, 0);
    if (attach == NULL) {
        perror("name_attach triplex_lockstep");
        return EXIT_FAILURE;
    }

    pthread_t state_th, hog_th;
    pthread_create(&state_th, NULL, state_resmgr_thread, NULL);
    pthread_create(&hog_th,   NULL, hog_thread_fn, NULL);

    /* Spawn the 3 isolated replica processes */
    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        if (spawn_lane(i) == -1) {
            perror("posix_spawn triplex-lane");
            return EXIT_FAILURE;
        }
    }

    uint64_t cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;

    /* Create 100 Hz (10 ms) real-time pulse timer on our lockstep channel */
    int self_coid = ConnectAttach(0, 0, attach->chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent tick_ev;
    SIGEV_PULSE_INIT(&tick_ev, self_coid, TRIPLEX_ARBITER_PRIO, TRIPLEX_PULSE_TICK, 0);
    timer_t timer_id;
    if (timer_create(CLOCK_MONOTONIC, &tick_ev, &timer_id) == -1) {
        perror("timer_create");
        return EXIT_FAILURE;
    }

    struct itimerspec it;
    memset(&it, 0, sizeof(it));
    it.it_value.tv_sec = 0;
    it.it_value.tv_nsec = 150000000L; /* 150 ms initial settle for 3 lane spawns */
    it.it_interval.tv_sec = 0;
    it.it_interval.tv_nsec = 10000000L; /* 10 ms = 100 Hz */
    timer_settime(timer_id, 0, &it, NULL);

    uint64_t last_tick_cyc = 0ULL;
    struct sigevent unblock_ev;
    SIGEV_UNBLOCK_INIT(&unblock_ev);

    while (g_running) {
        mgr_rx_t rx;
        struct _msg_info rinfo;
        int rcvid = MsgReceive(attach->chid, &rx, sizeof(rx), &rinfo);
        if (rcvid == -1) {
            if (errno == EINTR) continue;
            break;
        }

        if (rcvid == 0) {
            if (rx.pulse.code == _PULSE_CODE_UNBLOCK) {
                MsgError(rx.pulse.value.sival_int, EINTR);
                continue;
            }
            if (rx.pulse.code == _PULSE_CODE_DISCONNECT) {
                int lid = find_lane_by_scoid(rx.pulse.scoid);
                ConnectDetach(rx.pulse.scoid);
                if (lid >= 0) {
                    g_lanes[lid].active_scoid = -1;
                    g_lanes[lid].parked_rcvid = 0;
                    g_lanes[lid].pid = 0;
                    g_telem.lanes[lid].status = LANE_CRASHED_SIGSEGV;
                    if (g_telem.mode == TRIPLEX_MODE_TRIPLEX_2OO3 && !g_lanes[lid].respawning) {
                        g_lanes[lid].fault_start_cyc = ClockCycles();
                        g_lanes[lid].respawning = true;
                        g_lanes[lid].pending_scrub = true;
                        g_lanes[lid].scrub_buf = g_last_good_scrub;
                        spawn_lane((uint32_t)lid);
                    }
                }
                reap_zombies_nonblocking();
                continue;
            }

            if (rx.pulse.code != TRIPLEX_PULSE_TICK) {
                continue;
            }

            /* === 100 Hz Control Cycle === */
            reap_zombies_nonblocking();
            uint64_t now_cyc = ClockCycles();
            if (last_tick_cyc != 0ULL) {
                uint64_t cyc_us = cycles_to_us(now_cyc - last_tick_cyc, cps);
                triplex_hist_record(&g_telem.cycle_hist, cyc_us);
            }
            last_tick_cyc = now_cyc;

            apply_pending_controls(fd_thruster, cps);

            rcs_sensor_frame_t sensor;
            memset(&sensor, 0, sizeof(sensor));
            if (lseek(fd_sensors, 0, SEEK_SET) == (off_t)-1 ||
                read(fd_sensors, &sensor, sizeof(sensor)) != (ssize_t)sizeof(sensor)) {
                g_telem.missed_cycles++;
                continue;
            }
            /* Keep telemetry plant view synchronized */
            g_telem.plant.tick   = sensor.tick;
            g_telem.plant.phase  = sensor.phase;
            g_telem.plant.x_m    = sensor.x_m;
            g_telem.plant.y_m    = sensor.y_m;
            g_telem.plant.vx_mps = sensor.vx_mps;
            g_telem.plant.vy_mps = sensor.vy_mps;

            /* Read thruster telemetry summary infrequently or track locally */
            uint32_t expected_mask = 0U;
            uint32_t num_active = (g_telem.mode == TRIPLEX_MODE_SINGLE) ? 1U :
                                  (g_telem.mode == TRIPLEX_MODE_DUAL_1OO2 ? 2U : 3U);

            /* Parallel lockstep fan-out via immediate back-to-back MsgReply */
            uint64_t vote_t0 = ClockCycles();
            for (uint32_t i = 0; i < num_active; i++) {
                if (g_lanes[i].parked_rcvid != 0) {
                    triplex_work_reply_t wrep;
                    memset(&wrep, 0, sizeof(wrep));
                    wrep.cmd           = g_lanes[i].pending_scrub ? TRIPLEX_WORK_SCRUB : TRIPLEX_WORK_STEP;
                    wrep.expected_tick = sensor.tick + 1U;
                    wrep.sensor        = sensor;
                    wrep.has_scrub     = g_lanes[i].pending_scrub ? 1U : 0U;
                    wrep.scrub         = g_lanes[i].pending_scrub ? g_last_good_scrub : g_lanes[i].scrub_buf;

                    int trcv = g_lanes[i].parked_rcvid;
                    g_lanes[i].parked_rcvid = 0;
                    g_lanes[i].pending_scrub = false;
                    g_lanes[i].expecting_reply = true;
                    g_lanes[i].dispatch_cyc = ClockCycles();
                    if (MsgReply(trcv, EOK, &wrep, sizeof(wrep)) == 0) {
                        expected_mask |= (1U << i);
                    } else {
                        g_lanes[i].expecting_reply = false;
                    }
                }
            }

            if (expected_mask == 0U && g_telem.total_ticks < 20ULL) {
                /* Wait one more startup settle tick for initial lane READY handshakes */
                publish_json_snapshot();
                continue;
            }

            triplex_lane_reply_t replies[TRIPLEX_NUM_LANES];
            memset(replies, 0, sizeof(replies));
            uint32_t collected_mask = 0U;
            uint64_t deadline_ns = monotonic_ns() + (uint64_t)TRIPLEX_LANE_TIMEOUT_NS;

            while ((collected_mask & expected_mask) != expected_mask) {
                uint64_t cur_ns = monotonic_ns();
                if (cur_ns >= deadline_ns) break;
                uint64_t rem_ns = deadline_ns - cur_ns;

                TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, &unblock_ev, &rem_ns, NULL);
                mgr_rx_t irx;
                struct _msg_info irinfo;
                int ircv = MsgReceive(attach->chid, &irx, sizeof(irx), &irinfo);
                if (ircv == -1) {
                    if (errno == ETIMEDOUT) break;
                    if (errno == EINTR) continue;
                    break;
                }
                if (ircv == 0) {
                    if (irx.pulse.code == _PULSE_CODE_UNBLOCK) {
                        MsgError(irx.pulse.value.sival_int, EINTR);
                    } else if (irx.pulse.code == _PULSE_CODE_DISCONNECT) {
                        int lid = find_lane_by_scoid(irx.pulse.scoid);
                        ConnectDetach(irx.pulse.scoid);
                        if (lid >= 0) {
                            g_lanes[lid].active_scoid = -1;
                            g_lanes[lid].parked_rcvid = 0;
                            g_lanes[lid].expecting_reply = false;
                            replies[lid].crashed = true;
                            collected_mask |= (1U << lid);
                            g_telem.lanes[lid].status = LANE_CRASHED_SIGSEGV;
                            g_lanes[lid].pid = 0;
                        }
                        reap_zombies_nonblocking();
                    }
                    continue;
                }

                if (irx.pulse.type == _IO_CONNECT) {
                    MsgReply(ircv, EOK, NULL, 0);
                    continue;
                }
                if (irx.pulse.type >= _IO_BASE && irx.pulse.type <= _IO_MAX) {
                    MsgError(ircv, ENOSYS);
                    continue;
                }

                uint32_t lid = irx.lane.lane_id;
                if (lid >= TRIPLEX_NUM_LANES) {
                    MsgError(ircv, EINVAL);
                    continue;
                }
                if (g_lanes[lid].pid > 0 && (pid_t)irx.lane.pid != g_lanes[lid].pid) {
                    MsgError(ircv, ECANCELED);
                    continue;
                }

                g_lanes[lid].active_scoid = irinfo.scoid;
                g_lanes[lid].parked_rcvid = ircv;
                g_lanes[lid].pid          = (pid_t)irx.lane.pid;
                g_telem.lanes[lid].pid         = irx.lane.pid;
                g_telem.lanes[lid].state_vaddr = irx.lane.state_vaddr;
                g_telem.lanes[lid].cpu_ns      = irx.lane.cpu_ns;

                if (irx.lane.subtype == TRIPLEX_MSG_READY) {
                    g_lanes[lid].prev_cpu_ns = irx.lane.cpu_ns;
                    if (g_lanes[lid].respawning) {
                        uint64_t h_us = cycles_to_us(ClockCycles() - g_lanes[lid].fault_start_cyc, cps);
                        g_lanes[lid].respawning = false;
                        g_telem.total_heals++;
                        g_telem.last_heal_us = h_us;
                        if (h_us > g_telem.max_heal_us) g_telem.max_heal_us = h_us;
                        g_telem.lanes[lid].last_heal_us = h_us;
                        char msg[128];
                        snprintf(msg, sizeof(msg),
                                 "Lane %u scrubbed & restored to 3oo3 lockstep in %llu us",
                                 lid, (unsigned long long)h_us);
                        triplex_log_event(&g_telem, monotonic_ms(), "HEAL", msg);
                    }
                    g_telem.lanes[lid].status = LANE_SYNCED;
                    continue;
                }

                if (irx.lane.subtype == TRIPLEX_MSG_RESULT &&
                    (expected_mask & (1U << lid)) != 0U) {
                    uint64_t rtt_us = cycles_to_us(ClockCycles() - g_lanes[lid].dispatch_cyc, cps);
                    g_lanes[lid].expecting_reply = false;
                    collected_mask |= (1U << lid);

                    replies[lid].valid  = (irx.lane.valid != 0U);
                    replies[lid].fx_n   = irx.lane.fx_n;
                    replies[lid].fy_n   = irx.lane.fy_n;
                    replies[lid].crc32c = irx.lane.crc32c;
                    replies[lid].rtt_us = rtt_us;
                    replies[lid].cpu_ns = irx.lane.cpu_ns;
                    replies[lid].state  = irx.lane.state;

                    g_telem.lanes[lid].crc32c      = irx.lane.crc32c;
                    g_telem.lanes[lid].raw_fx_n    = irx.lane.fx_n;
                    g_telem.lanes[lid].raw_fy_n    = irx.lane.fy_n;
                    g_telem.lanes[lid].last_rtt_us = rtt_us;
                }
            }

            /* Audit any active lanes that missed the 2 ms deadline (SEFI / hang) */
            for (uint32_t i = 0; i < num_active; i++) {
                if ((expected_mask & (1U << i)) != 0U && (collected_mask & (1U << i)) == 0U) {
                    replies[i].timed_out = true;
                    g_lanes[i].expecting_reply = false;
                    uint64_t burn_ns = query_lane_cpu_ns(g_lanes[i].pid);
                    uint64_t delta_us = (burn_ns > g_lanes[i].prev_cpu_ns)
                                        ? ((burn_ns - g_lanes[i].prev_cpu_ns) / 1000ULL)
                                        : 0ULL;
                    g_telem.lanes[i].status = LANE_HANG_SEFI;
                    char msg[128];
                    snprintf(msg, sizeof(msg),
                             "Lane %u timed out >5 ms (ClockId CPU burn=%llu us, SCHED_SPORADIC capped)",
                             i, (unsigned long long)delta_us);
                    triplex_log_event(&g_telem, monotonic_ms(), "FAULT", msg);
                } else if (replies[i].valid) {
                    g_lanes[i].prev_cpu_ns = replies[i].cpu_ns;
                }
            }

            triplex_vote_result_t vres;
            triplex_vote(g_telem.mode, replies, &g_telem.abort_latched, &vres);
            if (vres.outcome == VOTE_3OO3_UNANIMOUS ||
                vres.outcome == VOTE_2OO3_MASKED ||
                vres.outcome == VOTE_2OO2_DEGRADED) {
                g_last_good_scrub = vres.scrub_state;
            }

            uint64_t vote_us = cycles_to_us(ClockCycles() - vote_t0, cps);
            triplex_hist_record(&g_telem.vote_hist, vote_us);

            g_telem.total_ticks++;
            g_telem.vote_outcome = vres.outcome;
            g_telem.voted_fx_n   = vres.voted_fx_n;
            g_telem.voted_fy_n   = vres.voted_fy_n;

            if (vres.outcome == VOTE_3OO3_UNANIMOUS) {
                g_telem.unanimous_ticks++;
                for (uint32_t i = 0; i < 3U; i++) {
                    if (replies[i].valid) g_telem.lanes[i].status = LANE_SYNCED;
                }
            } else if (vres.outcome == VOTE_2OO3_MASKED || vres.outcome == VOTE_2OO2_DEGRADED) {
                g_telem.masked_ticks++;
                g_telem.corrupted_prevented++;
                for (uint32_t i = 0; i < 3U; i++) {
                    if ((vres.faulted_mask & (1U << i)) != 0U && replies[i].valid) {
                        g_telem.lanes[i].status = LANE_DIVERGED_SDC;
                        double dev = replies[i].fx_n - vres.voted_fx_n;
                        if (dev < 0) dev = -dev;
                        if (dev > g_telem.max_corrupt_fx_n) {
                            g_telem.max_corrupt_fx_n = replies[i].fx_n;
                        }
                        char msg[128];
                        snprintf(msg, sizeof(msg),
                                 "SDC masked on Lane %u: raw Fx=%.2f N rejected, voted=%.2f N",
                                 i, replies[i].fx_n, vres.voted_fx_n);
                        triplex_log_event(&g_telem, monotonic_ms(), "MASKED", msg);
                    }
                }
            } else if (vres.outcome == VOTE_1OO2_ABORT) {
                triplex_log_event(&g_telem, monotonic_ms(), "ABORT",
                                  "1oo2 dual mismatch: cannot isolate liar -> thrusters cut off");
            }

            /* Command /dev/rcs/thruster exclusively from arbiter_t */
            rcs_thruster_cmd_t tcmd;
            memset(&tcmd, 0, sizeof(tcmd));
            tcmd.tick          = sensor.tick;
            tcmd.vote_outcome  = vres.outcome;
            tcmd.fx_n          = vres.voted_fx_n;
            tcmd.fy_n          = vres.voted_fy_n;
            tcmd.arbiter_token = TRIPLEX_ARBITER_TOKEN;
            if (write(fd_thruster, &tcmd, sizeof(tcmd)) != (ssize_t)sizeof(tcmd)) {
                g_telem.missed_cycles++;
            } else if (g_telem.plant.phase == PHASE_APPROACH) {
                g_telem.plant.sim_time_s += TRIPLEX_DT_SEC;
                g_telem.plant.last_fx_n = vres.voted_fx_n;
                g_telem.plant.last_fy_n = vres.voted_fy_n;
            }

            /* Self-heal any faulted lane in 3oo3 Triplex mode via kill + posix_spawn + scrub */
            if (g_telem.mode == TRIPLEX_MODE_TRIPLEX_2OO3 && vres.need_scrub) {
                for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
                    if ((vres.faulted_mask & (1U << i)) != 0U && !g_lanes[i].respawning) {
                        g_lanes[i].fault_start_cyc = ClockCycles();
                        g_lanes[i].respawning = true;
                        g_lanes[i].pending_scrub = true;
                        g_lanes[i].scrub_buf = vres.scrub_state;
                        g_telem.lanes[i].status = LANE_RESPAWNING;
                        kill_lane_if_alive(i);
                        spawn_lane(i);
                    }
                }
            }

            /* Poll unauthorized_writes count from /dev/rcs/thruster */
            {
                char tbuf[256];
                if (lseek(fd_thruster, 0, SEEK_SET) != (off_t)-1) {
                    ssize_t tn = read(fd_thruster, tbuf, sizeof(tbuf) - 1U);
                    if (tn > 0) {
                        tbuf[tn] = '\0';
                        char *uw = strstr(tbuf, "\"unauthorized_writes\":");
                        if (uw != NULL) {
                            unsigned cnt = 0;
                            if (sscanf(uw, "\"unauthorized_writes\":%u", &cnt) == 1) {
                                g_telem.plant.unauthorized_writes = cnt;
                            }
                        }
                    }
                }
            }

            publish_json_snapshot();
            continue;
        }

        /* Non-tick channel traffic (initial READY / late reconnects / _IO_CONNECT) */
        if (rx.pulse.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (rx.pulse.type >= _IO_BASE && rx.pulse.type <= _IO_MAX) {
            MsgError(rcvid, ENOSYS);
            continue;
        }

        uint32_t lid = rx.lane.lane_id;
        if (lid >= TRIPLEX_NUM_LANES) {
            MsgError(rcvid, EINVAL);
            continue;
        }
        if (g_lanes[lid].pid > 0 && (pid_t)rx.lane.pid != g_lanes[lid].pid) {
            MsgError(rcvid, ECANCELED);
            continue;
        }
        g_lanes[lid].active_scoid = rinfo.scoid;
        g_lanes[lid].parked_rcvid = rcvid;
        g_lanes[lid].pid          = (pid_t)rx.lane.pid;
        g_telem.lanes[lid].pid         = rx.lane.pid;
        g_telem.lanes[lid].state_vaddr = rx.lane.state_vaddr;
        g_telem.lanes[lid].cpu_ns      = rx.lane.cpu_ns;
        g_lanes[lid].prev_cpu_ns       = rx.lane.cpu_ns;
        if (g_lanes[lid].respawning) {
            uint64_t h_us = cycles_to_us(ClockCycles() - g_lanes[lid].fault_start_cyc, cps);
            g_lanes[lid].respawning = false;
            g_telem.total_heals++;
            g_telem.last_heal_us = h_us;
            if (h_us > g_telem.max_heal_us) g_telem.max_heal_us = h_us;
            g_telem.lanes[lid].last_heal_us = h_us;
            char msg[128];
            snprintf(msg, sizeof(msg),
                     "Lane %u scrubbed & restored to 3oo3 lockstep in %llu us",
                     lid, (unsigned long long)h_us);
            triplex_log_event(&g_telem, monotonic_ms(), "HEAL", msg);
        }
        g_telem.lanes[lid].status = LANE_SYNCED;
    }

    /* Clean shutdown */
    timer_delete(timer_id);
    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        kill_lane_if_alive(i);
    }
    pthread_mutex_lock(&g_hog_mtx);
    pthread_cond_broadcast(&g_hog_cv);
    pthread_mutex_unlock(&g_hog_mtx);
    pthread_join(hog_th, NULL);
    name_detach(attach, 0);
    close(fd_sensors);
    close(fd_thruster);
    return EXIT_SUCCESS;
}
