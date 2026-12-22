/**
 * @file xcar_localization.c
 * @brief 在本机回放 XZ 轨迹和同步的墙面系、载体系速度波形
 *
 * 从 reference_trajectory 目录读取 imu_udp.csv 和 wall_odom.csv，在线计算两条轨迹。
 */
#define _POSIX_C_SOURCE 200809L

#include "wall_fusion_config.h"
#include "wall_replay.h"
#include "replay_page.h"

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <time.h>
#include <signal.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

extern char **environ;

static volatile sig_atomic_t gStop;

static void on_stop(int signo)
{
    (void)signo;
    gStop = 1;
}

static int write_all(int fd, const char *buf, size_t len)
{
    size_t off = 0;

    while (off < len)
    {
        ssize_t n = write(fd, buf + off, len - off);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return -1;
        }
        if (n == 0)
        {
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}


static int append_text(char **buf, size_t *len, size_t *cap, const char *text)
{
    size_t add = strlen(text);
    char *grown;

    if (*len + add + 1 > *cap)
    {
        size_t next = (*cap == 0) ? 4096 : *cap;
        while (*len + add + 1 > next)
        {
            next *= 2;
        }
        grown = realloc(*buf, next);
        if (grown == NULL)
        {
            return -1;
        }
        *buf = grown;
        *cap = next;
    }
    memcpy(*buf + *len, text, add + 1);
    *len += add;
    return 0;
}

static int append_escaped(char **buf, size_t *len, size_t *cap, const char *text)
{
    char tmp[16];

    for (; *text != '\0'; text++)
    {
        const char *piece = tmp;
        if (*text == '&')
        {
            piece = "&amp;";
        }
        else if (*text == '<')
        {
            piece = "&lt;";
        }
        else if (*text == '>')
        {
            piece = "&gt;";
        }
        else if (*text == '"')
        {
            piece = "&quot;";
        }
        else
        {
            tmp[0] = *text;
            tmp[1] = '\0';
        }
        if (append_text(buf, len, cap, piece) != 0)
        {
            return -1;
        }
    }
    return 0;
}

static int append_series(char **buf, size_t *len, size_t *cap, const wallReplayPoint_t *pts, size_t count)
{
    char item[192];

    for (size_t i = 0; i < count; i++)
    {
        const wallReplayPoint_t *p = &pts[i];
        const char *sep = (i == 0) ? "" : ",";
        /* [相对毫秒, X, Z, Vx, Vz, Vxb, Vzb]。缺失值不能作为零速绘制。 */
        int wrote;
        if (isfinite(p->vx_mps) && isfinite(p->vz_mps) && isfinite(p->vxb_mps) && isfinite(p->vzb_mps))
            wrote = snprintf(item, sizeof(item), "%s[%.3f,%.5f,%.5f,%.7g,%.7g,%.7g,%.7g]",
                             sep, p->t_ms, p->x_m, p->z_m, p->vx_mps, p->vz_mps, p->vxb_mps, p->vzb_mps);
        else
            wrote = snprintf(item, sizeof(item), "%s[%.3f,%.5f,%.5f,null,null,null,null]",
                             sep, p->t_ms, p->x_m, p->z_m);
        if (wrote < 0 || (size_t)wrote >= sizeof(item) || append_text(buf, len, cap, item) != 0)
        {
            return -1;
        }
    }
    return 0;
}

static int build_page(const wallReplay_t *replay, const char *source, char **page, size_t *page_len)
{
    char *buf = NULL;
    size_t len = 0, cap = 0;
    char meta[160];

    /* 首屏只给时间范围和数据源信息，不嵌入整段轨迹或速度。 */
    snprintf(meta, sizeof(meta), "duration:%.17g, wheels:%s, referenceSpeed:%s",
             wallReplayDurationMs(replay), wallReplayHasWheels(replay) ? "true" : "false",
             wallReplayHasReferenceSpeed(replay) ? "true" : "false");
    if (append_text(&buf, &len, &cap, PAGE_HEAD) != 0 ||
        append_escaped(&buf, &len, &cap, source) != 0 ||
        append_text(&buf, &len, &cap, PAGE_MID) != 0 ||
        append_text(&buf, &len, &cap, meta) != 0 ||
        append_text(&buf, &len, &cap, PAGE_TAIL) != 0)
    {
        free(buf);
        return -1;
    }
    *page = buf;
    *page_len = len;
    return 0;
}

static double monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + ts.tv_nsec * 1.0e-6;
}

/* 每个事件流使用 fork 后独立的滤波状态。定位/续播先从原点推到指定时刻，
 * 然后才启动 1:1 时钟。轮速选择和积分步长始终由采集时间决定。 */
static void stream_replay(int client, wallReplay_t *replay, double at, bool play, pid_t parent)
{
    static const char headers[] = "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
                                  "Cache-Control: no-store, no-transform\r\nConnection: close\r\n\r\n";
    static const char failure[] = "event: failure\ndata: 解算失败，请查看终端日志\n\n";
    const double duration = wallReplayDurationMs(replay);
    double until = fmin(at, duration);
    double epoch = 0.0;
    char *buf = NULL;
    size_t cap = 0;
    struct pollfd peer = {.fd = client, .events = POLLIN};

    if (write_all(client, headers, sizeof(headers) - 1) != 0)
        return;
    while (!gStop && getppid() == parent)
    {
        wallReplayBatch_t batch;
        size_t len = 0;
        char prefix[96];
        const bool done = !play || until >= duration;
        snprintf(prefix, sizeof(prefix), "data: {\"t\":%.17g,\"done\":%s,\"s\":[",
                 until, done ? "true" : "false");
        if (wallReplayAdvance(replay, until, &batch) != 0 ||
            append_text(&buf, &len, &cap, prefix) != 0 ||
            append_series(&buf, &len, &cap, batch.collected, batch.nCollected) != 0 ||
            append_text(&buf, &len, &cap, "],\"f\":[") != 0 ||
            append_series(&buf, &len, &cap, batch.fusion, batch.nFusion) != 0 ||
            append_text(&buf, &len, &cap, "]}\n\n") != 0)
        {
            (void)write_all(client, failure, sizeof(failure) - 1);
            break;
        }
        if (write_all(client, buf, len) != 0 || done)
            break;
        if (epoch == 0.0)
            epoch = monotonic_ms() - until;
        /* 浏览器暂停或离开时关闭连接；等待期间也立即响应断开。 */
        if (poll(&peer, 1, 25) != 0)
            break;
        until = fmin(duration, monotonic_ms() - epoch);
    }
    free(buf);
}

static void serve_client(int client, const char *page, size_t page_len, wallReplay_t *replay, pid_t parent)
{
    char req[2048];
    size_t got = 0;
    char header[256];
    int wrote;

    while (got + 1 < sizeof(req))
    {
        ssize_t n = read(client, req + got, sizeof(req) - 1 - got);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return;
        got += (size_t)n;
        req[got] = '\0';
        if (strstr(req, "\r\n\r\n") != NULL)
            break;
    }
    static const char stream[] = "GET /stream?at=";
    if (strncmp(req, stream, sizeof(stream) - 1) == 0)
    {
        const char *start = req + sizeof(stream) - 1;
        char *end;
        double at = strtod(start, &end);
        bool play = strncmp(end, "&play=1 HTTP/", 13) == 0;
        if (end != start && isfinite(at) && at >= 0 && (play || strncmp(end, "&play=0 HTTP/", 13) == 0))
        {
            stream_replay(client, replay, at, play, parent);
            return;
        }
    }
    if (strncmp(req, "GET / HTTP/", 11) != 0)
    {
        static const char missing[] = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
        (void)write_all(client, missing, sizeof(missing) - 1);
        return;
    }
    wrote = snprintf(header, sizeof(header),
                     "HTTP/1.1 200 OK\r\n"
                     "Content-Type: text/html; charset=utf-8\r\n"
                     "Content-Length: %zu\r\n"
                     "Connection: close\r\n"
                     "Cache-Control: no-store\r\n"
                     "\r\n",
                     page_len);
    if (wrote < 0 || (size_t)wrote >= sizeof(header))
    {
        return;
    }
    if (write_all(client, header, (size_t)wrote) != 0)
    {
        return;
    }
    (void)write_all(client, page, page_len);
}

static int open_browser(const char *url)
{
    pid_t pid;
    char *argv[] = {"xdg-open", (char *)url, NULL};
    struct sigaction sa;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = SIG_IGN;
    sigaction(SIGCHLD, &sa, NULL);
    if (posix_spawnp(&pid, "xdg-open", NULL, NULL, argv, environ) != 0)
    {
        return -1;
    }
    return 0;
}

static int serve(const char *page, size_t page_len, wallReplay_t *replay)
{
    int fd;
    struct sockaddr_in addr;
    socklen_t addr_len = sizeof(addr);
    int opt = 1;
    static char url[64];
    struct sigaction sa;

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        perror("socket");
        return -1;
    }
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(0);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
        listen(fd, 8) != 0 ||
        getsockname(fd, (struct sockaddr *)&addr, &addr_len) != 0)
    {
        perror("listen");
        close(fd);
        return -1;
    }

    snprintf(url, sizeof(url), "http://127.0.0.1:%u/", (unsigned)ntohs(addr.sin_port));
    const pid_t parent = getpid();
    printf("轨迹页：%s\n", url);
    fflush(stdout);
    if (open_browser(url) != 0)
    {
        fprintf(stderr, "没能自动打开浏览器，请手动打开上面的地址\n");
    }

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_stop;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    printf("Ctrl+C 结束\n");
    fflush(stdout);

    while (!gStop)
    {
        int client = accept(fd, NULL, NULL);
        pid_t child;
        struct timeval tv;

        if (client < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            perror("accept");
            break;
        }
        tv.tv_sec = 2;
        tv.tv_usec = 0;
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        child = fork();
        if (child == 0)
        {
            close(fd);
            serve_client(client, page, page_len, replay, parent);
            fflush(stdout);
            close(client);
            _exit(0);
        }
        close(client);
        if (child < 0)
        {
            perror("fork");
        }
    }
    close(fd);
    return 0;
}

int main(int argc, char **argv)
{
    const char *config_path = (argc >= 2) ? argv[1] : "config/wall_fusion.conf";
    wallFusionConfig_t cfg;
    char *page = NULL;
    size_t page_len = 0;
    int rc;

    signal(SIGPIPE, SIG_IGN);
    signal(SIGCHLD, SIG_IGN);
    if (wallFusionConfigLoad(config_path, &cfg) != WALL_FUSION_OK)
    {
        fprintf(stderr, "读配置失败：%s\n请在仓库根目录运行，或传入配置路径\n", config_path);
        return 1;
    }
    wallReplay_t *replay = wallReplayOpen(&cfg);
    if (!replay)
        return 1;
    if (build_page(replay, cfg.referenceTrajectory, &page, &page_len) != 0)
    {
        fprintf(stderr, "生成网页失败\n");
        wallReplayClose(replay);
        return 1;
    }
    rc = serve(page, page_len, replay);
    wallReplayClose(replay);
    free(page);
    return (rc == 0) ? 0 : 1;
}
