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

int main(void) {
    test_abi_and_crc();
    return 0;
}
