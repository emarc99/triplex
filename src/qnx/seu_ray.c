#define _POSIX_C_SOURCE 200809L
#define _QNX_SOURCE

#include "triplex.h"

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static int read_state_json(char *buf, size_t cap) {
    int fd = open(TRIPLEX_DEV_STATE, O_RDONLY);
    if (fd == -1) return -1;
    size_t tot = 0;
    while (tot + 1U < cap) {
        ssize_t n = read(fd, buf + tot, cap - 1U - tot);
        if (n <= 0) break;
        tot += (size_t)n;
    }
    close(fd);
    buf[tot] = '\0';
    return (tot > 0U) ? 0 : -1;
}

static bool lookup_lane_target(uint32_t lane_id, int32_t *out_pid, uint64_t *out_vaddr) {
    char json[TRIPLEX_JSON_CAP];
    if (read_state_json(json, sizeof(json)) != 0) return false;

    char needle[32];
    snprintf(needle, sizeof(needle), "\"id\":%u,\"pid\":", lane_id);
    const char *p = strstr(json, needle);
    if (p == NULL) return false;

    int32_t pid = 0;
    unsigned long long vaddr = 0ULL;
    if (sscanf(p, "\"id\":%*u,\"pid\":%d,\"state_vaddr\":\"0x%llx\"", &pid, &vaddr) != 2) {
        return false;
    }
    if (pid <= 0 || vaddr == 0ULL) return false;
    *out_pid = pid;
    *out_vaddr = (uint64_t)vaddr;
    return true;
}

static void notify_ctl_seu(uint32_t lane_id, uint64_t addr, uint8_t old_b, uint8_t new_b,
                           const char *kind) {
    int fd = open(TRIPLEX_DEV_CTL, O_WRONLY);
    if (fd == -1) return;
    char msg[128];
    int n = snprintf(msg, sizeof(msg), "seu %u %llx %02x %02x %s",
                     lane_id, (unsigned long long)addr,
                     (unsigned)old_b, (unsigned)new_b, kind);
    if (n > 0) {
        ssize_t wn = write(fd, msg, (size_t)n);
        (void)wn;
    }
    close(fd);
}

static int inject_bitflip(const char *kind, uint32_t lane_id) {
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
        fprintf(stderr, "Unknown SEU kind '%s' (expected sdc | sefi | crash)\n", kind);
        return 1;
    }

    int32_t pid = 0;
    uint64_t base = 0ULL;
    if (!lookup_lane_target(lane_id, &pid, &base)) {
        fprintf(stderr, "Lane %u is offline or state unreadable\n", lane_id);
        return 1;
    }

    char as_path[64];
    snprintf(as_path, sizeof(as_path), "/proc/%d/as", pid);
    int fd = open(as_path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "open(%s, O_RDWR) failed: %s (check PROCMGR_AID_XPROCESS_DEBUG / --secure-procfs)\n",
                as_path, strerror(errno));
        return 1;
    }

    off_t target_addr = (off_t)(base + (uint64_t)offset);
    uint8_t old_b = 0U;
    if (lseek(fd, target_addr, SEEK_SET) == (off_t)-1 ||
        read(fd, &old_b, 1) != 1) {
        perror("read /proc/<pid>/as");
        close(fd);
        return 1;
    }

    uint8_t new_b = (uint8_t)(old_b ^ mask);
    if (lseek(fd, target_addr, SEEK_SET) == (off_t)-1 ||
        write(fd, &new_b, 1) != 1) {
        perror("write /proc/<pid>/as");
        close(fd);
        return 1;
    }
    close(fd);

    printf("SEU [%s] -> Lane %u (pid=%d) @ 0x%llx : 0x%02x -> 0x%02x (XOR 0x%02x)\n",
           kind, lane_id, pid, (unsigned long long)target_addr,
           (unsigned)old_b, (unsigned)new_b, (unsigned)mask);
    notify_ctl_seu(lane_id, (uint64_t)target_addr, old_b, new_b, kind);
    return 0;
}

static int attempt_rogue_thruster_write(void) {
    int fd = open(TRIPLEX_DEV_THRUSTER, O_WRONLY);
    if (fd == -1) {
        printf("ROGUE BLOCKED at open(%s): errno=%d (%s) [secpol/driver enforced]\n",
               TRIPLEX_DEV_THRUSTER, errno, strerror(errno));
        return 0;
    }

    rcs_thruster_cmd_t evil;
    memset(&evil, 0, sizeof(evil));
    evil.tick          = 9999U;
    evil.fx_n          = TRIPLEX_MAX_THRUST_N;
    evil.fy_n          = TRIPLEX_MAX_THRUST_N;
    evil.arbiter_token = 0xBAD00001U;

    ssize_t n = write(fd, &evil, sizeof(evil));
    int saved_err = errno;
    close(fd);

    if (n == -1) {
        printf("ROGUE BLOCKED at write(%s): errno=%d (%s) [unauthorized client rejected by drv-rcs]\n",
               TRIPLEX_DEV_THRUSTER, saved_err, strerror(saved_err));
        return 0;
    }

    fprintf(stderr, "SECURITY FAILURE: unauthorized thruster write succeeded (%zd bytes)\n", n);
    return 1;
}

static int run_storm(int hits, int interval_ms) {
    const char *kinds[3] = { "sdc", "sefi", "crash" };
    unsigned seed = (unsigned)time(NULL) ^ (unsigned)getpid();
    int successes = 0;

    printf("Starting South Atlantic Anomaly (SAA) storm: %d hits every %d ms...\n",
           hits, interval_ms);

    for (int i = 0; i < hits; i++) {
        uint32_t lane = (uint32_t)(rand_r(&seed) % TRIPLEX_NUM_LANES);
        const char *kind = kinds[rand_r(&seed) % 3];
        if (inject_bitflip(kind, lane) == 0) {
            successes++;
        }
        struct timespec slp = {
            interval_ms / 1000,
            (long)(interval_ms % 1000) * 1000000L
        };
        nanosleep(&slp, NULL);
    }

    printf("SAA storm complete: %d/%d real RAM bit-flips injected\n", successes, hits);
    return (successes > 0) ? 0 : 1;
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        fprintf(stderr,
                "Usage:\n"
                "  %s sdc <lane 0..2>\n"
                "  %s sefi <lane 0..2>\n"
                "  %s crash <lane 0..2>\n"
                "  %s rogue\n"
                "  %s storm [hits=24] [interval_ms=180]\n",
                argv[0], argv[0], argv[0], argv[0], argv[0]);
        return 1;
    }

    if (strcmp(argv[1], "rogue") == 0) {
        return attempt_rogue_thruster_write();
    }
    if (strcmp(argv[1], "storm") == 0) {
        int hits = (argc >= 3) ? atoi(argv[2]) : 24;
        int interval_ms = (argc >= 4) ? atoi(argv[3]) : 180;
        if (hits < 1) hits = 1;
        if (interval_ms < 20) interval_ms = 20;
        return run_storm(hits, interval_ms);
    }
    if (argc < 3) {
        fprintf(stderr, "Missing lane_id (0..2)\n");
        return 1;
    }

    uint32_t lane = (uint32_t)strtoul(argv[2], NULL, 10);
    if (lane >= TRIPLEX_NUM_LANES) {
        fprintf(stderr, "Invalid lane_id %u\n", lane);
        return 1;
    }
    return inject_bitflip(argv[1], lane);
}
