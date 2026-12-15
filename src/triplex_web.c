#define _POSIX_C_SOURCE 200809L

#include "triplex.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <signal.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __QNX__
#include <secpol/secpol.h>
#endif

extern char **environ;

static volatile sig_atomic_t g_running = 1;
static char g_html_path[256] = "dashboard/index.html";
static char g_seubin_path[256] = "/usr/bin/seu-ray";

static char *g_html_buf = NULL;
static size_t g_html_len = 0;

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static void resolve_paths(const char *html_override) {
    if (html_override && access(html_override, R_OK) == 0) {
        snprintf(g_html_path, sizeof(g_html_path), "%s", html_override);
    } else {
        const char *cands[] = {
            "/system/share/triplex/index.html",
            "/usr/share/triplex/index.html",
            "./dashboard/index.html",
            "../dashboard/index.html",
            "/data/triplex/index.html"
        };
        for (size_t i = 0; i < sizeof(cands) / sizeof(cands[0]); i++) {
            if (access(cands[i], R_OK) == 0) {
                snprintf(g_html_path, sizeof(g_html_path), "%s", cands[i]);
                break;
            }
        }
    }

    const char *seucands[] = {
        "/system/bin/seu-ray",
        "/usr/bin/seu-ray",
        "./seu-ray",
        "./build/qnx/seu-ray",
        "/data/triplex/seu-ray"
    };
    for (size_t i = 0; i < sizeof(seucands) / sizeof(seucands[0]); i++) {
        if (access(seucands[i], X_OK) == 0) {
            snprintf(g_seubin_path, sizeof(g_seubin_path), "%s", seucands[i]);
            break;
        }
    }
}

static bool load_html(void) {
    int fd = open(g_html_path, O_RDONLY);
    if (fd == -1) return false;
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size <= 0) {
        close(fd);
        return false;
    }
    g_html_len = (size_t)st.st_size;
    g_html_buf = (char *)malloc(g_html_len + 1U);
    if (!g_html_buf) {
        close(fd);
        return false;
    }
    size_t tot = 0;
    while (tot < g_html_len) {
        ssize_t n = read(fd, g_html_buf + tot, g_html_len - tot);
        if (n <= 0) break;
        tot += (size_t)n;
    }
    close(fd);
    g_html_len = tot;
    g_html_buf[tot] = '\0';
    return tot > 0U;
}

static size_t read_state_file(char *out, size_t cap) {
    const char *path = (access(TRIPLEX_DEV_STATE, R_OK) == 0)
                       ? TRIPLEX_DEV_STATE
                       : TRIPLEX_HOST_STATE_PATH;
    int fd = open(path, O_RDONLY);
    if (fd == -1) return 0U;
    size_t tot = 0;
    while (tot + 1U < cap) {
        ssize_t n = read(fd, out + tot, cap - 1U - tot);
        if (n <= 0) break;
        tot += (size_t)n;
    }
    close(fd);
    out[tot] = '\0';
    return tot;
}

static void reap_zombies(void) {
    int st = 0;
    while (waitpid(-1, &st, WNOHANG) > 0) {
    }
}

static int spawn_seu_helper(char *const argv_s[], bool wait_sync) {
    pid_t pid = 0;
    int rc = -1;
#ifdef __QNX__
    posix_spawnattr_t attr;
    if (posix_spawnattr_init(&attr) == 0) {
        if (secpol_posix_spawnattr_settypeid(NULL, &attr, "fault", 0) == 0 ||
            secpol_posix_spawnattr_settypeid(NULL, &attr, "fault_t", SECPOL_TYPE_NAME) == 0) {
            rc = posix_spawn(&pid, g_seubin_path, NULL, &attr, argv_s, environ);
        }
        posix_spawnattr_destroy(&attr);
    }
#endif
    if (rc != 0) {
        rc = posix_spawn(&pid, g_seubin_path, NULL, NULL, argv_s, environ);
    }
    if (rc != 0) {
        return -1;
    }
    if (wait_sync) {
        int st = 0;
        waitpid(pid, &st, 0);
    }
    return 0;
}

static int dispatch_command(const char *cmd_in) {
    reap_zombies();
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "%s", cmd_in);
    size_t len = strlen(cmd);
    while (len > 0U && (cmd[len - 1U] == '\n' || cmd[len - 1U] == '\r' || cmd[len - 1U] == ' ')) {
        cmd[--len] = '\0';
    }
    if (len == 0U) return -1;

    /* On QNX target (/dev/triplex/ctl exists): route mode/reset/hog to ctl and
     * fault commands to seu-ray.
     */
    if (access(TRIPLEX_DEV_CTL, W_OK) == 0) {
        if (strncmp(cmd, "mode ", 5) == 0 ||
            strcmp(cmd, "reset") == 0 ||
            strncmp(cmd, "hog ", 4) == 0) {
            int fd = open(TRIPLEX_DEV_CTL, O_WRONLY);
            if (fd == -1) return -1;
            ssize_t wn = write(fd, cmd, len);
            close(fd);
            return (wn == (ssize_t)len) ? 0 : -1;
        }

        /* Accept both "sdc 1" and "seu sdc 1" prefixes */
        const char *scmd = (strncmp(cmd, "seu ", 4) == 0) ? (cmd + 4) : cmd;
        char arg1[32] = "", arg2[32] = "";
        int parts = sscanf(scmd, "%31s %31s", arg1, arg2);
        if (parts >= 1 && access(g_seubin_path, X_OK) == 0) {
            if (strcmp(arg1, "rogue") == 0 || strcmp(arg1, "storm") == 0) {
                char *argv_s[] = { g_seubin_path, arg1, NULL };
                if (spawn_seu_helper(argv_s, strcmp(arg1, "rogue") == 0) == 0) {
                    return 0;
                }
            } else if (parts == 2 &&
                       (strcmp(arg1, "sdc") == 0 ||
                        strcmp(arg1, "sefi") == 0 ||
                        strcmp(arg1, "crash") == 0)) {
                char *argv_s[] = { g_seubin_path, arg1, arg2, NULL };
                if (spawn_seu_helper(argv_s, true) == 0) {
                    return 0;
                }
            }
        }
        return -1;
    }

    /* Host harness control queue fallback */
    int fd = open("/tmp/triplex_ctl.queue", O_WRONLY | O_CREAT | O_APPEND, 0666);
    if (fd == -1) return -1;
    char line[140];
    int ln = snprintf(line, sizeof(line), "%s\n", cmd);
    ssize_t wn = write(fd, line, (size_t)ln);
    close(fd);
    return (wn == (ssize_t)ln) ? 0 : -1;
}

static void send_all(int cfd, const char *buf, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(cfd, buf + sent, len - sent, 0);
        if (n <= 0) break;
        sent += (size_t)n;
    }
}

static void send_http_reply(int cfd, int code, const char *status_text,
                            const char *ctype, const char *body, size_t body_len) {
    char hdr[512];
    int hn = snprintf(hdr, sizeof(hdr),
                      "HTTP/1.1 %d %s\r\n"
                      "Content-Type: %s\r\n"
                      "Content-Length: %zu\r\n"
                      "Cache-Control: no-store\r\n"
                      "Connection: close\r\n\r\n",
                      code, status_text, ctype, body_len);
    if (hn > 0) send_all(cfd, hdr, (size_t)hn);
    if (body && body_len > 0U) send_all(cfd, body, body_len);
}

static void handle_client(int cfd) {
    struct timeval tv = { 1, 0 };
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    char req[4096];
    size_t used = 0;
    const char *hdr_end = NULL;
    size_t content_len = 0;

    while (used + 1U < sizeof(req)) {
        ssize_t rn = recv(cfd, req + used, sizeof(req) - 1U - used, 0);
        if (rn <= 0) break;
        used += (size_t)rn;
        req[used] = '\0';

        if (!hdr_end) {
            hdr_end = strstr(req, "\r\n\r\n");
            if (hdr_end) {
                const char *cl = strstr(req, "Content-Length:");
                if (!cl) cl = strstr(req, "content-length:");
                if (cl && cl < hdr_end) {
                    content_len = (size_t)strtoul(cl + 15, NULL, 10);
                }
            }
        }
        if (hdr_end) {
            size_t hdr_bytes = (size_t)(hdr_end + 4 - req);
            if (used >= hdr_bytes + content_len) break;
        }
    }
    if (used == 0U) {
        close(cfd);
        return;
    }

    char method[16] = "", path[128] = "";
    if (sscanf(req, "%15s %127s", method, path) != 2) {
        send_http_reply(cfd, 400, "Bad Request", "text/plain", "Bad Request", 11U);
        close(cfd);
        return;
    }

    if (strcmp(method, "GET") == 0 && (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)) {
        if (g_html_buf != NULL) {
            send_http_reply(cfd, 200, "OK", "text/html; charset=utf-8", g_html_buf, g_html_len);
        } else {
            const char *msg = "dashboard/index.html not found\n";
            send_http_reply(cfd, 404, "Not Found", "text/plain", msg, strlen(msg));
        }
    } else if (strcmp(method, "GET") == 0 && strcmp(path, "/api/state") == 0) {
        char state[TRIPLEX_JSON_CAP];
        size_t slen = read_state_file(state, sizeof(state));
        if (slen > 0U) {
            send_http_reply(cfd, 200, "OK", "application/json", state, slen);
        } else {
            const char *err = "{\"error\":\"waiting for triplex telemetry\"}\n";
            send_http_reply(cfd, 503, "Service Unavailable", "application/json", err, strlen(err));
        }
    } else if (strcmp(method, "POST") == 0 && strcmp(path, "/api/cmd") == 0) {
        const char *body = strstr(req, "\r\n\r\n");
        body = body ? (body + 4) : "";
        /* Accept either raw command text or {"cmd":"..."} */
        char parsed_cmd[128] = "";
        const char *cfield = strstr(body, "\"cmd\":\"");
        if (cfield != NULL) {
            cfield += 7;
            size_t k = 0;
            while (cfield[k] && cfield[k] != '\"' && k + 1U < sizeof(parsed_cmd)) {
                parsed_cmd[k] = cfield[k];
                k++;
            }
            parsed_cmd[k] = '\0';
        } else {
            snprintf(parsed_cmd, sizeof(parsed_cmd), "%s", body);
        }

        if (dispatch_command(parsed_cmd) == 0) {
            const char *ok = "{\"ok\":true}\n";
            send_http_reply(cfd, 200, "OK", "application/json", ok, strlen(ok));
        } else {
            const char *bad = "{\"ok\":false}\n";
            send_http_reply(cfd, 400, "Bad Request", "application/json", bad, strlen(bad));
        }
    } else {
        const char *nf = "Not Found\n";
        send_http_reply(cfd, 404, "Not Found", "text/plain", nf, strlen(nf));
    }

    close(cfd);
}

int main(int argc, char *argv[]) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    int port = (argc >= 2) ? atoi(argv[1]) : 8080;
    if (port <= 0 || port > 65535) port = 8080;

    resolve_paths(argc >= 3 ? argv[2] : NULL);
    load_html();

    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd == -1) {
        perror("socket");
        return 1;
    }
    int yes = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)port);

    if (bind(sfd, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
        perror("bind");
        close(sfd);
        return 1;
    }
    if (listen(sfd, 16) == -1) {
        perror("listen");
        close(sfd);
        return 1;
    }

    printf("[triplex-web] Listening on http://0.0.0.0:%d (html=%s)\n", port, g_html_path);
    fflush(stdout);

    while (g_running) {
        reap_zombies();
        int cfd = accept(sfd, NULL, NULL);
        if (cfd == -1) {
            if (errno == EINTR) continue;
            break;
        }
        handle_client(cfd);
    }

    close(sfd);
    free(g_html_buf);
    return 0;
}
