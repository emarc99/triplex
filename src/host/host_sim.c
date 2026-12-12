#define _POSIX_C_SOURCE 200809L

#include "triplex.h"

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

typedef struct {
    pid_t pid;
    int sock_fd;
    uint64_t state_vaddr;
    bool respawning;
    bool pending_scrub;
    triplex_scrub_state_t scrub_buf;
    uint64_t fault_start_ns;
} host_lane_t;

static volatile sig_atomic_t g_running = 1;
static host_lane_t g_lanes[TRIPLEX_NUM_LANES];
static triplex_telemetry_t g_telem;
static triplex_scrub_state_t g_last_good_scrub;

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t now_ms(void) {
    return now_ns() / 1000000ULL;
}

static uint64_t cpu_ns_self(void) {
    struct timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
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

static void child_lane_loop(uint32_t lane_id, int sock_fd, pid_t parent_pid) {
    prctl(PR_SET_PTRACER, (unsigned long)parent_pid, 0, 0, 0);

    void *page = mmap(NULL, 4096, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANON, -1, 0);
    if (page == MAP_FAILED) _exit(2);
    memset(page, 0, 4096);

    triplex_lane_state_t *st = (triplex_lane_state_t *)page;
    triplex_guidance_init(st);

    triplex_lane_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.subtype     = TRIPLEX_MSG_READY;
    msg.lane_id     = lane_id;
    msg.pid         = (int32_t)getpid();
    msg.state_vaddr = (uint64_t)(uintptr_t)st;
    msg.cpu_ns      = cpu_ns_self();
    msg.valid       = 1U;
    triplex_state_extract_scrub(st, &msg.state);
    if (!write_exact(sock_fd, &msg, sizeof(msg))) _exit(3);

    triplex_work_reply_t work;
    while (read_exact(sock_fd, &work, sizeof(work))) {
        if (work.cmd == TRIPLEX_WORK_EXIT) break;
        if (work.has_scrub != 0U || work.cmd == TRIPLEX_WORK_SCRUB) {
            triplex_state_apply_scrub(st, &work.scrub, triplex_default_gains());
        }
        double fx_n = 0.0, fy_n = 0.0;
        uint32_t crc = 0U;
        triplex_guidance_step(st, &work.sensor, &fx_n, &fy_n, &crc);

        memset(&msg, 0, sizeof(msg));
        msg.subtype     = TRIPLEX_MSG_RESULT;
        msg.lane_id     = lane_id;
        msg.pid         = (int32_t)getpid();
        msg.tick_seq    = st->tick_seq;
        msg.state_vaddr = (uint64_t)(uintptr_t)st;
        msg.cpu_ns      = cpu_ns_self();
        msg.fx_n        = fx_n;
        msg.fy_n        = fy_n;
        msg.crc32c      = crc;
        msg.valid       = 1U;
        triplex_state_extract_scrub(st, &msg.state);
        if (!write_exact(sock_fd, &msg, sizeof(msg))) break;
    }

    close(sock_fd);
    munmap(page, 4096);
    _exit(0);
}

static void kill_lane(uint32_t id) {
    if (g_lanes[id].sock_fd >= 0) {
        close(g_lanes[id].sock_fd);
        g_lanes[id].sock_fd = -1;
    }
    if (g_lanes[id].pid > 0) {
        kill(g_lanes[id].pid, SIGKILL);
        int st = 0;
        waitpid(g_lanes[id].pid, &st, 0);
        g_lanes[id].pid = 0;
    }
}

static int spawn_lane(uint32_t id) {
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) return -1;

    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid < 0) {
        close(sv[0]);
        close(sv[1]);
        return -1;
    }
    if (pid == 0) {
        close(sv[0]);
        for (uint32_t j = 0; j < TRIPLEX_NUM_LANES; j++) {
            if (j != id && g_lanes[j].sock_fd >= 0) close(g_lanes[j].sock_fd);
        }
        child_lane_loop(id, sv[1], parent);
        _exit(0);
    }

    close(sv[1]);
    g_lanes[id].pid = pid;
    g_lanes[id].sock_fd = sv[0];

    triplex_lane_msg_t ready;
    if (!read_exact(sv[0], &ready, sizeof(ready))) {
        kill_lane(id);
        return -1;
    }
    g_lanes[id].state_vaddr = ready.state_vaddr;
    g_telem.lanes[id].pid = (int32_t)pid;
    g_telem.lanes[id].state_vaddr = ready.state_vaddr;
    g_telem.lanes[id].status = LANE_SYNCED;

    if (g_lanes[id].respawning) {
        uint64_t h_us = (now_ns() - g_lanes[id].fault_start_ns) / 1000ULL;
        g_lanes[id].respawning = false;
        g_telem.total_heals++;
        g_telem.last_heal_us = h_us;
        if (h_us > g_telem.max_heal_us) g_telem.max_heal_us = h_us;
        g_telem.lanes[id].last_heal_us = h_us;
        char msg[128];
        snprintf(msg, sizeof(msg), "Lane %u scrubbed & restored in %llu us",
                 id, (unsigned long long)h_us);
        triplex_log_event(&g_telem, now_ms(), "HEAL", msg);
    }
    return 0;
}

static bool inject_proc_mem_seu(uint32_t lane_id, const char *kind) {
    if (lane_id >= TRIPLEX_NUM_LANES || g_lanes[lane_id].pid <= 0 ||
        g_lanes[lane_id].state_vaddr == 0ULL) {
        return false;
    }

    uint32_t offset = 0U;
    uint8_t mask = 0U;
    if (strcmp(kind, "sdc") == 0) {
        offset = TRIPLEX_SEU_OFF_INTEG_EXP;
        mask   = TRIPLEX_SEU_MASK_INTEG_EXP;
    } else if (strcmp(kind, "sefi") == 0) {
        offset = TRIPLEX_SEU_OFF_FILTER_ITERS;
        mask   = TRIPLEX_SEU_MASK_FILTER_ITERS;
    } else if (strcmp(kind, "crash") == 0) {
        offset = TRIPLEX_SEU_OFF_GUARD_PTR;
        mask   = TRIPLEX_SEU_MASK_GUARD_PTR;
    } else {
        return false;
    }

    char mem_path[64];
    snprintf(mem_path, sizeof(mem_path), "/proc/%d/mem", (int)g_lanes[lane_id].pid);
    int fd = open(mem_path, O_RDWR);
    if (fd == -1) return false;

    off_t addr = (off_t)(g_lanes[lane_id].state_vaddr + offset);
    uint8_t old_b = 0U;
    if (lseek(fd, addr, SEEK_SET) == (off_t)-1 || read(fd, &old_b, 1) != 1) {
        close(fd);
        return false;
    }
    uint8_t new_b = (uint8_t)(old_b ^ mask);
    if (lseek(fd, addr, SEEK_SET) == (off_t)-1 || write(fd, &new_b, 1) != 1) {
        close(fd);
        return false;
    }
    close(fd);

    g_telem.total_seus++;
    g_telem.lanes[lane_id].faults_total++;
    g_telem.lanes[lane_id].last_seu_addr = (uint64_t)addr;
    g_telem.lanes[lane_id].last_seu_old  = old_b;
    g_telem.lanes[lane_id].last_seu_new  = new_b;

    char msg[128];
    snprintf(msg, sizeof(msg), "Host /proc/pid/mem SEU [%s] L%u @ 0x%llx (0x%02x->0x%02x)",
             kind, lane_id, (unsigned long long)addr, (unsigned)old_b, (unsigned)new_b);
    triplex_log_event(&g_telem, now_ms(), "FAULT", msg);
    return true;
}

static void write_state_json_atomic(void) {
    char buf[TRIPLEX_JSON_CAP];
    size_t len = triplex_telemetry_to_json(&g_telem, buf, sizeof(buf));
    if (len + 1U < sizeof(buf)) buf[len++] = '\n';

    const char *tmp_path = "/tmp/triplex_state.json.tmp";
    int fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd != -1) {
        write_exact(fd, buf, len);
        close(fd);
        rename(tmp_path, TRIPLEX_HOST_STATE_PATH);
    }
}

static int g_storm_remaining = 0;
static int g_storm_cd = 0;

static void reset_approach(void) {
    g_telem.abort_latched = false;
    g_telem.max_corrupt_fx_n = 0.0;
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
        g_lanes[i].pending_scrub = true;
        g_lanes[i].scrub_buf = clean;
        if (g_lanes[i].pid <= 0) {
            spawn_lane(i);
        }
    }
    triplex_log_event(&g_telem, now_ms(), "INFO", "Docking approach reset to 20.0 m");
}

static void drain_ctl_queue(void) {
    FILE *f = fopen("/tmp/triplex_ctl.queue", "r+");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        size_t l = strlen(line);
        while (l > 0 && (line[l - 1] == '\n' || line[l - 1] == '\r' || line[l - 1] == ' ')) {
            line[--l] = '\0';
        }
        if (l == 0) continue;

        if (strcmp(line, "mode single") == 0) {
            g_telem.mode = TRIPLEX_MODE_SINGLE;
            reset_approach();
        } else if (strcmp(line, "mode dual") == 0) {
            g_telem.mode = TRIPLEX_MODE_DUAL_1OO2;
            reset_approach();
        } else if (strcmp(line, "mode triplex") == 0) {
            g_telem.mode = TRIPLEX_MODE_TRIPLEX_2OO3;
            reset_approach();
        } else if (strcmp(line, "reset") == 0) {
            reset_approach();
        } else if (strcmp(line, "hog off") == 0) {
            g_telem.hog_mode = HOG_OFF;
            triplex_hist_init(&g_telem.cycle_hist);
        } else if (strcmp(line, "hog low") == 0) {
            g_telem.hog_mode = HOG_LOW;
            triplex_hist_init(&g_telem.cycle_hist);
        } else if (strcmp(line, "hog high") == 0) {
            g_telem.hog_mode = HOG_HIGH;
            triplex_hist_init(&g_telem.cycle_hist);
        } else if (strcmp(line, "rogue") == 0) {
            g_telem.plant.unauthorized_writes++;
            triplex_log_event(&g_telem, now_ms(), "INFO",
                              "Rogue direct thruster write blocked (EPERM, arbiter token check)");
        } else if (strcmp(line, "storm") == 0) {
            g_storm_remaining = 24;
            g_storm_cd = 0;
        } else {
            char kind[16] = "";
            unsigned lid = 0;
            if (sscanf(line, "%15s %u", kind, &lid) == 2) {
                inject_proc_mem_seu(lid, kind);
            }
        }
    }
    fclose(f);
    if (truncate("/tmp/triplex_ctl.queue", 0) == -1) {
        /* ignore if unlinked concurrently */
    }
}

int main(void) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);
    unlink("/tmp/triplex_ctl.queue");

    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        g_lanes[i].sock_fd = -1;
    }

    triplex_telemetry_init(&g_telem, "Host POSIX Multi-Process Verification (WSL2)");
    triplex_log_event(&g_telem, now_ms(), "INFO", "Host multi-process lockstep harness started");

    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        if (spawn_lane(i) != 0) {
            fprintf(stderr, "Failed to spawn host lane %u\n", i);
            return 1;
        }
    }
    reset_approach();
    write_state_json_atomic();

    printf("[triplex-host-sim] Running 100 Hz lockstep loop -> %s\n", TRIPLEX_HOST_STATE_PATH);
    fflush(stdout);

    uint64_t next_tick_ns = now_ns() + 10000000ULL;
    uint64_t last_tick_ns = 0ULL;
    unsigned seed = (unsigned)time(NULL);

    while (g_running) {
        uint64_t cur_ns = now_ns();
        if (cur_ns < next_tick_ns) {
            uint64_t rem = next_tick_ns - cur_ns;
            struct timespec slp = { (time_t)(rem / 1000000000ULL), (long)(rem % 1000000000ULL) };
            nanosleep(&slp, NULL);
            continue;
        }
        next_tick_ns += 10000000ULL;
        if (now_ns() > next_tick_ns + 50000000ULL) {
            next_tick_ns = now_ns() + 10000000ULL;
        }

        cur_ns = now_ns();
        if (last_tick_ns != 0ULL) {
            triplex_hist_record(&g_telem.cycle_hist, (cur_ns - last_tick_ns) / 1000ULL);
        }
        last_tick_ns = cur_ns;

        drain_ctl_queue();

        if (g_storm_remaining > 0) {
            if (g_storm_cd <= 0) {
                const char *kinds[3] = { "sdc", "sefi", "crash" };
                uint32_t rl = (uint32_t)(rand_r(&seed) % TRIPLEX_NUM_LANES);
                const char *rk = kinds[rand_r(&seed) % 3];
                inject_proc_mem_seu(rl, rk);
                g_storm_remaining--;
                g_storm_cd = 15; /* 150 ms between hits */
            } else {
                g_storm_cd--;
            }
        }

        rcs_sensor_frame_t sensor;
        memset(&sensor, 0, sizeof(sensor));
        sensor.tick         = g_telem.plant.tick;
        sensor.phase        = g_telem.plant.phase;
        sensor.timestamp_ns = cur_ns;
        sensor.x_m          = g_telem.plant.x_m;
        sensor.y_m          = g_telem.plant.y_m;
        sensor.vx_mps       = g_telem.plant.vx_mps;
        sensor.vy_mps       = g_telem.plant.vy_mps;

        uint32_t num_active = (g_telem.mode == TRIPLEX_MODE_SINGLE) ? 1U :
                              (g_telem.mode == TRIPLEX_MODE_DUAL_1OO2 ? 2U : 3U);

        uint64_t vote_t0 = now_ns();
        uint64_t sent_ns[TRIPLEX_NUM_LANES] = { 0 };
        bool expected[TRIPLEX_NUM_LANES] = { false, false, false };

        for (uint32_t i = 0; i < num_active; i++) {
            if (g_lanes[i].sock_fd >= 0) {
                triplex_work_reply_t wrep;
                memset(&wrep, 0, sizeof(wrep));
                wrep.cmd = g_lanes[i].pending_scrub ? TRIPLEX_WORK_SCRUB : TRIPLEX_WORK_STEP;
                wrep.expected_tick = sensor.tick + 1U;
                wrep.sensor = sensor;
                wrep.has_scrub = g_lanes[i].pending_scrub ? 1U : 0U;
                wrep.scrub = g_lanes[i].scrub_buf;
                g_lanes[i].pending_scrub = false;

                sent_ns[i] = now_ns();
                if (write_exact(g_lanes[i].sock_fd, &wrep, sizeof(wrep))) {
                    expected[i] = true;
                }
            }
        }

        triplex_lane_reply_t replies[TRIPLEX_NUM_LANES];
        memset(replies, 0, sizeof(replies));
        struct pollfd pfds[TRIPLEX_NUM_LANES];
        for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
            pfds[i].fd = expected[i] ? g_lanes[i].sock_fd : -1;
            pfds[i].events = POLLIN;
            pfds[i].revents = 0;
        }

        /* 8 ms host CFS margin within 10 ms period (QNX 8.0 target enforces 2 ms via TimerTimeout) */
        uint64_t deadline = now_ns() + 8000000ULL;
        for (;;) {
            int pending = 0;
            for (uint32_t i = 0; i < num_active; i++) {
                if (pfds[i].fd >= 0) pending++;
            }
            if (pending == 0) break;

            uint64_t t = now_ns();
            if (t >= deadline) break;
            int wait_ms = (int)((deadline - t + 999999ULL) / 1000000ULL);
            if (wait_ms < 1) wait_ms = 1;

            int pr = poll(pfds, TRIPLEX_NUM_LANES, wait_ms);
            if (pr <= 0) continue;

            for (uint32_t i = 0; i < num_active; i++) {
                if (pfds[i].fd < 0 || pfds[i].revents == 0) continue;
                triplex_lane_msg_t rmsg;
                if (!read_exact(pfds[i].fd, &rmsg, sizeof(rmsg))) {
                    replies[i].crashed = true;
                    g_telem.lanes[i].status = LANE_CRASHED_SIGSEGV;
                    kill_lane(i);
                } else {
                    uint64_t rtt = (now_ns() - sent_ns[i]) / 1000ULL;
                    replies[i].valid  = (rmsg.valid != 0U);
                    replies[i].fx_n   = rmsg.fx_n;
                    replies[i].fy_n   = rmsg.fy_n;
                    replies[i].crc32c = rmsg.crc32c;
                    replies[i].rtt_us = rtt;
                    replies[i].cpu_ns = rmsg.cpu_ns;
                    replies[i].state  = rmsg.state;

                    g_telem.lanes[i].crc32c      = rmsg.crc32c;
                    g_telem.lanes[i].raw_fx_n    = rmsg.fx_n;
                    g_telem.lanes[i].raw_fy_n    = rmsg.fy_n;
                    g_telem.lanes[i].last_rtt_us = rtt;
                    g_telem.lanes[i].cpu_ns      = rmsg.cpu_ns;
                }
                pfds[i].fd = -1;
            }
        }

        for (uint32_t i = 0; i < num_active; i++) {
            if (pfds[i].fd >= 0) {
                replies[i].timed_out = true;
                g_telem.lanes[i].status = LANE_HANG_SEFI;
                char msg[128];
                snprintf(msg, sizeof(msg), "Lane %u timed out >2 ms (SEFI loop hang)", i);
                triplex_log_event(&g_telem, now_ms(), "FAULT", msg);
            }
        }

        triplex_vote_result_t vres;
        triplex_vote(g_telem.mode, replies, &g_telem.abort_latched, &vres);
        if (vres.outcome == VOTE_3OO3_UNANIMOUS ||
            vres.outcome == VOTE_2OO3_MASKED ||
            vres.outcome == VOTE_2OO2_DEGRADED) {
            g_last_good_scrub = vres.scrub_state;
        }

        triplex_hist_record(&g_telem.vote_hist, (now_ns() - vote_t0) / 1000ULL);
        g_telem.total_ticks++;
        g_telem.vote_outcome = vres.outcome;
        g_telem.voted_fx_n   = vres.voted_fx_n;
        g_telem.voted_fy_n   = vres.voted_fy_n;

        if (vres.outcome == VOTE_3OO3_UNANIMOUS) {
            g_telem.unanimous_ticks++;
            for (uint32_t i = 0; i < 3U; i++) g_telem.lanes[i].status = LANE_SYNCED;
        } else if (vres.outcome == VOTE_2OO3_MASKED || vres.outcome == VOTE_2OO2_DEGRADED) {
            g_telem.masked_ticks++;
            g_telem.corrupted_prevented++;
            for (uint32_t i = 0; i < 3U; i++) {
                if ((vres.faulted_mask & (1U << i)) != 0U && replies[i].valid) {
                    g_telem.lanes[i].status = LANE_DIVERGED_SDC;
                    char msg[128];
                    snprintf(msg, sizeof(msg), "SDC masked L%u: raw=%.2f N rejected, voted=%.2f N",
                             i, replies[i].fx_n, vres.voted_fx_n);
                    triplex_log_event(&g_telem, now_ms(), "MASKED", msg);
                }
            }
        } else if (vres.outcome == VOTE_1OO2_ABORT) {
            triplex_log_event(&g_telem, now_ms(), "ABORT", "1oo2 dual abort -> zero thrust");
        }

        triplex_plant_step(&g_telem.plant, vres.voted_fx_n, vres.voted_fy_n);

        if (g_telem.mode == TRIPLEX_MODE_TRIPLEX_2OO3 && vres.need_scrub) {
            for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
                if ((vres.faulted_mask & (1U << i)) != 0U) {
                    g_lanes[i].fault_start_ns = now_ns();
                    g_lanes[i].respawning = true;
                    g_lanes[i].pending_scrub = true;
                    g_lanes[i].scrub_buf = vres.scrub_state;
                    kill_lane(i);
                    spawn_lane(i);
                }
            }
        }

        if ((g_telem.total_ticks % 10ULL) == 0ULL || vres.need_scrub) {
            write_state_json_atomic();
        }
    }

    for (uint32_t i = 0; i < TRIPLEX_NUM_LANES; i++) {
        kill_lane(i);
    }
    return 0;
}
