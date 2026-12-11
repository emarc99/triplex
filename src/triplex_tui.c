#define _POSIX_C_SOURCE 200809L

#include "triplex.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_running = 1;

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static bool json_get_str(const char *json, const char *key, char *out, size_t cap) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    size_t i = 0;
    while (p[i] && p[i] != '\"' && i + 1U < cap) {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';
    return true;
}

static bool json_get_double(const char *json, const char *key, double *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    *out = strtod(p, NULL);
    return true;
}

static bool json_get_u64(const char *json, const char *key, uint64_t *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    *out = strtoull(p, NULL, 10);
    return true;
}

static const char *resolve_state_path(const char *override_path) {
    if (override_path) return override_path;
    if (access(TRIPLEX_DEV_STATE, R_OK) == 0) return TRIPLEX_DEV_STATE;
    return TRIPLEX_HOST_STATE_PATH;
}

static bool read_file_all(const char *path, char *buf, size_t cap) {
    int fd = open(path, O_RDONLY);
    if (fd == -1) return false;
    size_t tot = 0;
    while (tot + 1U < cap) {
        ssize_t n = read(fd, buf + tot, cap - 1U - tot);
        if (n <= 0) break;
        tot += (size_t)n;
    }
    close(fd);
    buf[tot] = '\0';
    return tot > 0U;
}

static void render_range_bar(double x_m, char *bar, size_t width) {
    double clamped = (x_m < 0.0) ? 0.0 : (x_m > 20.0 ? 20.0 : x_m);
    size_t pos = (size_t)((clamped / 20.0) * (double)(width - 1U));
    for (size_t i = 0; i < width; i++) {
        bar[i] = (i == 0) ? '|' : ((i == pos) ? '>' : '-');
    }
    bar[width] = '\0';
}

int main(int argc, char *argv[]) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    const char *path = resolve_state_path(argc > 1 ? argv[1] : NULL);
    char json[TRIPLEX_JSON_CAP];

    printf("\033[2J\033[?25l");
    fflush(stdout);

    while (g_running) {
        if (!read_file_all(path, json, sizeof(json))) {
            printf("\033[H\033[1;33m[TRIPLEX TUI]\033[0m Waiting for %s...\n", path);
            fflush(stdout);
            struct timespec slp = { 0, 200000000L };
            nanosleep(&slp, NULL);
            continue;
        }

        char target[64] = "Unknown", mode_name[64] = "-", phase_name[32] = "-", vote_name[32] = "-";
        double x_m = 0, y_m = 0, vx = 0, vy = 0, fx = 0, fy = 0, sim_t = 0;
        uint64_t ticks = 0, unan = 0, masked = 0, prevented = 0, missed = 0, seus = 0, heals = 0;
        uint64_t last_heal = 0, p50 = 0, p99 = 0, max_us = 0, unauth = 0, hog = 0;

        json_get_str(json, "target", target, sizeof(target));
        json_get_str(json, "mode_name", mode_name, sizeof(mode_name));
        json_get_str(json, "phase_name", phase_name, sizeof(phase_name));
        json_get_str(json, "vote_name", vote_name, sizeof(vote_name));

        json_get_double(json, "x_m", &x_m);
        json_get_double(json, "y_m", &y_m);
        json_get_double(json, "vx_mps", &vx);
        json_get_double(json, "vy_mps", &vy);
        json_get_double(json, "voted_fx_n", &fx);
        json_get_double(json, "voted_fy_n", &fy);
        json_get_double(json, "sim_time_s", &sim_t);

        json_get_u64(json, "total_ticks", &ticks);
        json_get_u64(json, "unanimous_ticks", &unan);
        json_get_u64(json, "masked_ticks", &masked);
        json_get_u64(json, "corrupted_prevented", &prevented);
        json_get_u64(json, "missed_cycles", &missed);
        json_get_u64(json, "total_seus", &seus);
        json_get_u64(json, "total_heals", &heals);
        json_get_u64(json, "last_heal_us", &last_heal);
        json_get_u64(json, "unauthorized_writes", &unauth);
        json_get_u64(json, "hog_mode", &hog);

        const char *cyc_blk = strstr(json, "\"cycle_us\":");
        if (cyc_blk) {
            json_get_u64(cyc_blk, "p50", &p50);
            json_get_u64(cyc_blk, "p99", &p99);
            json_get_u64(cyc_blk, "max", &max_us);
        }

        char bar[41];
        render_range_bar(x_m, bar, 40U);

        const char *ph_col = (strcmp(phase_name, "DOCKED") == 0) ? "\033[1;32m" :
                             (strcmp(phase_name, "APPROACH") == 0 ? "\033[1;36m" : "\033[1;31m");

        printf("\033[H\033[J");
        printf("\033[1;36m================================================================================\033[0m\n");
        printf("  \033[1;37mTRIPLEX\033[0m | Target: \033[33m%-26s\033[0m | Mode: \033[1;35m%s\033[0m\n",
               target, mode_name);
        printf("\033[1;36m================================================================================\033[0m\n");
        printf("  Phase: %s%-10s\033[0m  t=%.2fs   ISS [%-40s] x=%6.2fm  y=%+5.2fm\n",
               ph_col, phase_name, sim_t, bar, x_m, y_m);
        printf("  Vel: vx=%+6.3f m/s  vy=%+6.3f m/s | Voted RCS: Fx=%+6.2f N  Fy=%+6.2f N | Vote: \033[1m%s\033[0m\n",
               vx, vy, fx, fy, vote_name);
        printf("--------------------------------------------------------------------------------\n");
        printf("  Ticks: %llu (3oo3=%llu, Masked=%llu) | Corrupt Rejected: \033[1;32m%llu\033[0m | Missed: %llu\n",
               (unsigned long long)ticks, (unsigned long long)unan, (unsigned long long)masked,
               (unsigned long long)prevented, (unsigned long long)missed);
        printf("  SEUs: %llu | Heals: %llu (last=%llu us) | Rogue Blocked: %llu | Hog=%s\n",
               (unsigned long long)seus, (unsigned long long)heals, (unsigned long long)last_heal,
               (unsigned long long)unauth,
               hog == 0 ? "OFF" : (hog == 1 ? "LOW(10)" : "HIGH(63)"));
        printf("  100 Hz Period Jitter: p50=%llu us   p99=%llu us   max=%llu us\n",
               (unsigned long long)p50, (unsigned long long)p99, (unsigned long long)max_us);
        printf("--------------------------------------------------------------------------------\n");
        printf("  LANE   PID      VADDR            STATUS           CRC-32C      RAW_FX   RTT_US\n");

        const char *lanes_blk = strstr(json, "\"lanes\":[");
        if (lanes_blk) {
            const char *cur = lanes_blk;
            for (int i = 0; i < 3; i++) {
                char needle[24];
                snprintf(needle, sizeof(needle), "\"id\":%d,", i);
                const char *lp = strstr(cur, needle);
                if (!lp) continue;
                int pid = 0;
                char vaddr[32] = "-", st_name[24] = "-", crc[24] = "-";
                double rfx = 0.0;
                uint64_t rtt = 0;
                uint64_t u_pid = 0;
                json_get_u64(lp, "pid", &u_pid);
                pid = (int)u_pid;
                json_get_str(lp, "state_vaddr", vaddr, sizeof(vaddr));
                json_get_str(lp, "status_name", st_name, sizeof(st_name));
                json_get_str(lp, "crc32c", crc, sizeof(crc));
                json_get_double(lp, "raw_fx_n", &rfx);
                json_get_u64(lp, "last_rtt_us", &rtt);

                const char *sc = (strcmp(st_name, "SYNCED") == 0) ? "\033[32m" : "\033[1;31m";
                printf("  L%-3d  %-7d  %-15s  %s%-15s\033[0m  %-10s  %+7.2f  %6llu\n",
                       i, pid, vaddr, sc, st_name, crc, rfx, (unsigned long long)rtt);
            }
        }

        printf("--------------------------------------------------------------------------------\n");
        printf("  Recent Events:\n");
        const char *ev_blk = strstr(json, "\"events\":[");
        if (ev_blk) {
            const char *p = ev_blk;
            const char *last_msgs[5] = { NULL, NULL, NULL, NULL, NULL };
            int found = 0;
            while ((p = strstr(p, "\"msg\":\"")) != NULL) {
                last_msgs[found % 5] = p + 7;
                found++;
                p += 7;
            }
            int show = (found < 5) ? found : 5;
            int start = (found >= 5) ? (found - 5) : 0;
            for (int k = 0; k < show; k++) {
                const char *m = last_msgs[(start + k) % 5];
                char line[96];
                size_t j = 0;
                while (m[j] && m[j] != '\"' && j + 1U < sizeof(line)) {
                    line[j] = m[j];
                    j++;
                }
                line[j] = '\0';
                printf("   * %s\n", line);
            }
        }
        printf("\033[1;36m================================================================================\033[0m\n");
        fflush(stdout);

        struct timespec slp = { 0, 100000000L }; /* 10 Hz refresh */
        nanosleep(&slp, NULL);
    }

    printf("\033[?25h\n");
    return 0;
}
