#define _POSIX_C_SOURCE 200809L
#define _QNX_SOURCE

#include "triplex.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <secpol/secpol.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include <sys/resmgr.h>
#include <time.h>
#include <unistd.h>

static pthread_mutex_t g_plant_mtx = PTHREAD_MUTEX_INITIALIZER;
static triplex_plant_t g_plant;
static volatile sig_atomic_t g_running = 1;

static secpol_file_t *g_secpol = NULL;
static uint32_t g_arbiter_type_id = SECPOL_INVALID_TYPE;
static pid_t g_authorized_arbiter_pid = 0;

static iofunc_attr_t g_attr_sensors;
static iofunc_attr_t g_attr_thruster;

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

/* Verify that writes to /dev/rcs/thruster originate exclusively from arbiter_t
 * (enforced via QNX security policy type ID + ConnectClientInfoExt when
 * secpol is active, plus arbiter token and registered arbiter PID check).
 */
static bool is_client_authorized_arbiter(resmgr_context_t *ctp, const rcs_thruster_cmd_t *cmd) {
    if (cmd->arbiter_token != TRIPLEX_ARBITER_TOKEN) {
        return false;
    }

    if (g_secpol != NULL) {
        if (g_arbiter_type_id == SECPOL_INVALID_TYPE) {
            g_arbiter_type_id = secpol_get_type_id(g_secpol, "arbiter_t");
        }
        if (g_arbiter_type_id != SECPOL_INVALID_TYPE) {
            struct _client_info *cinfo = NULL;
            if (ConnectClientInfoExt(ctp->info.scoid, &cinfo,
                                     _NTO_CLIENTINFO_GETGROUPS | _NTO_CLIENTINFO_GETTYPEID) != 0 ||
                cinfo == NULL) {
                return false;
            }
            bool type_ok = true;
            /* When a binary security policy is active in procnto (--secpol=secure),
             * _NTO_CI_TYPE_ID is set and we strictly require client_tid == arbiter_t.
             * In --secpol=open generation mode, procnto leaves _NTO_CI_TYPE_ID clear
             * and we fall through to exclusive arbiter token + PID enforcement below.
             */
            if ((cinfo->flags & _NTO_CI_TYPE_ID) != 0U) {
                uint32_t client_tid = *(const uint32_t *)(const void *)&cinfo->cred.grouplist[cinfo->cred.ngroups];
                type_ok = (client_tid == g_arbiter_type_id);
            }
            ClientInfoExtFree(&cinfo);
            if (!type_ok) {
                return false;
            }
        }
    }

    pid_t caller = ctp->info.pid;
    if (g_authorized_arbiter_pid == 0) {
        g_authorized_arbiter_pid = caller;
    } else if (caller != g_authorized_arbiter_pid) {
        /* Allow takeover only if previous arbiter exited */
        if (kill(g_authorized_arbiter_pid, 0) == -1 && errno == ESRCH) {
            g_authorized_arbiter_pid = caller;
        } else {
            return false;
        }
    }
    return true;
}

static int sensors_io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    rcs_sensor_frame_t frame;
    pthread_mutex_lock(&g_plant_mtx);
    frame.tick         = g_plant.tick;
    frame.phase        = g_plant.phase;
    frame.timestamp_ns = monotonic_ns();
    frame.x_m          = g_plant.x_m;
    frame.y_m          = g_plant.y_m;
    frame.vx_mps       = g_plant.vx_mps;
    frame.vy_mps       = g_plant.vy_mps;
    pthread_mutex_unlock(&g_plant_mtx);

    size_t total = sizeof(frame);
    if ((size_t)ocb->offset >= total) {
        MsgReply(ctp->rcvid, 0, NULL, 0);
        return _RESMGR_NOREPLY;
    }

    size_t nleft = total - (size_t)ocb->offset;
    size_t req = _IO_READ_GET_NBYTES(msg);
    size_t nbytes = (req < nleft) ? req : nleft;

    MsgReply(ctp->rcvid, (int)nbytes, ((const uint8_t *)&frame) + ocb->offset, nbytes);
    ocb->offset += (off_t)nbytes;
    return _RESMGR_NOREPLY;
}

static int thruster_io_read(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    char buf[256];
    pthread_mutex_lock(&g_plant_mtx);
    int len = snprintf(buf, sizeof(buf),
                       "{\"tick\":%u,\"phase\":%u,\"x_m\":%.4f,\"y_m\":%.4f,"
                       "\"vx_mps\":%.4f,\"vy_mps\":%.4f,\"last_fx_n\":%.3f,"
                       "\"last_fy_n\":%.3f,\"unauthorized_writes\":%u}\n",
                       g_plant.tick, g_plant.phase, g_plant.x_m, g_plant.y_m,
                       g_plant.vx_mps, g_plant.vy_mps, g_plant.last_fx_n,
                       g_plant.last_fy_n, g_plant.unauthorized_writes);
    pthread_mutex_unlock(&g_plant_mtx);

    if (len < 0) len = 0;
    size_t total = (size_t)len;
    if ((size_t)ocb->offset >= total) {
        MsgReply(ctp->rcvid, 0, NULL, 0);
        return _RESMGR_NOREPLY;
    }

    size_t nleft = total - (size_t)ocb->offset;
    size_t req = _IO_READ_GET_NBYTES(msg);
    size_t nbytes = (req < nleft) ? req : nleft;

    MsgReply(ctp->rcvid, (int)nbytes, buf + ocb->offset, nbytes);
    ocb->offset += (off_t)nbytes;
    return _RESMGR_NOREPLY;
}

static int thruster_io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    if (nbytes > 256U) return EMSGSIZE;
    if (nbytes > (size_t)ctp->info.srcmsglen - (size_t)ctp->offset - sizeof(io_write_t)) {
        return EBADMSG;
    }

    uint8_t buf[257];
    memset(buf, 0, sizeof(buf));
    if (nbytes > 0U && resmgr_msgget(ctp, buf, nbytes, sizeof(msg->i)) == -1) {
        return errno;
    }

    /* Support ASCII "reset" only from authorized arbiter */
    if (nbytes == sizeof(rcs_thruster_cmd_t)) {
        rcs_thruster_cmd_t cmd;
        memcpy(&cmd, buf, sizeof(cmd));

        if (!is_client_authorized_arbiter(ctp, &cmd)) {
            pthread_mutex_lock(&g_plant_mtx);
            g_plant.unauthorized_writes++;
            pthread_mutex_unlock(&g_plant_mtx);
            return EPERM;
        }

        pthread_mutex_lock(&g_plant_mtx);
        if ((cmd.flags & 1U) != 0U) {
            uint32_t saved_unauth = g_plant.unauthorized_writes;
            uint32_t saved_coll = g_plant.collision_count;
            triplex_plant_init(&g_plant);
            g_plant.unauthorized_writes = saved_unauth;
            g_plant.collision_count = saved_coll;
        } else {
            triplex_plant_step(&g_plant, cmd.fx_n, cmd.fy_n);
        }
        pthread_mutex_unlock(&g_plant_mtx);

        _IO_SET_WRITE_NBYTES(ctp, nbytes);
        return _RESMGR_NPARTS(0);
    }

    /* Any rogue string/payload write fails authorization check */
    pthread_mutex_lock(&g_plant_mtx);
    g_plant.unauthorized_writes++;
    pthread_mutex_unlock(&g_plant_mtx);
    return EPERM;
}

int main(void) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = TRIPLEX_RCS_PRIO;
    SchedSet(0, 0, SCHED_FIFO, &sp);

    pthread_mutex_lock(&g_plant_mtx);
    triplex_plant_init(&g_plant);
    pthread_mutex_unlock(&g_plant_mtx);

    g_secpol = secpol_open(NULL, 0);
    if (g_secpol != NULL) {
        g_arbiter_type_id = secpol_get_type_id(g_secpol, "arbiter_t");
    }

    dispatch_t *dpp = dispatch_create();
    if (dpp == NULL) {
        perror("dispatch_create");
        return EXIT_FAILURE;
    }

    resmgr_attr_t rattr;
    memset(&rattr, 0, sizeof(rattr));
    rattr.nparts_max = 1;
    rattr.msg_max_size = 2048;

    resmgr_connect_funcs_t cfuncs_s, cfuncs_t;
    resmgr_io_funcs_t iofuncs_s, iofuncs_t;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs_s, _RESMGR_IO_NFUNCS, &iofuncs_s);
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &cfuncs_t, _RESMGR_IO_NFUNCS, &iofuncs_t);

    iofuncs_s.read  = sensors_io_read;
    iofuncs_t.read  = thruster_io_read;
    iofuncs_t.write = thruster_io_write;

    iofunc_attr_init(&g_attr_sensors,  S_IFNAM | 0444, 0, 0);
    iofunc_attr_init(&g_attr_thruster, S_IFNAM | 0666, 0, 0);

    bool perms_set = false;
    int id_s = secpol_resmgr_attach(g_secpol, dpp, &rattr, TRIPLEX_DEV_SENSORS,
                                    _FTYPE_ANY, 0, &cfuncs_s, &iofuncs_s,
                                    &g_attr_sensors, &perms_set);
    if (id_s == -1) {
        id_s = resmgr_attach(dpp, &rattr, TRIPLEX_DEV_SENSORS, _FTYPE_ANY, 0,
                             &cfuncs_s, &iofuncs_s, &g_attr_sensors);
    }
    if (id_s == -1) {
        perror("resmgr_attach sensors");
        return EXIT_FAILURE;
    }

    int id_t = secpol_resmgr_attach(g_secpol, dpp, &rattr, TRIPLEX_DEV_THRUSTER,
                                    _FTYPE_ANY, 0, &cfuncs_t, &iofuncs_t,
                                    &g_attr_thruster, &perms_set);
    if (id_t == -1) {
        id_t = resmgr_attach(dpp, &rattr, TRIPLEX_DEV_THRUSTER, _FTYPE_ANY, 0,
                             &cfuncs_t, &iofuncs_t, &g_attr_thruster);
    }
    if (id_t == -1) {
        perror("resmgr_attach thruster");
        return EXIT_FAILURE;
    }

    /* Drop unnecessary privileged abilities after attaching paths */
    procmgr_ability(0,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_PATHSPACE,
                    PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL);

    resmgr_context_t *ctp = resmgr_context_alloc(dpp);
    while (g_running && ctp != NULL) {
        ctp = resmgr_block(ctp);
        if (ctp == NULL) break;
        resmgr_handler(ctp);
    }

    if (g_secpol != NULL) secpol_close(g_secpol);
    return EXIT_SUCCESS;
}
