/**
 * @file score_fusion.c
 * @brief 用配置里的采集目录给当前卡尔曼参数打分
 *
 * SCORE 一行：整段相对蓝线的均方根，以及停车段红线相对本段末尾的最大偏离。
 */
#include "wall_fusion_config.h"
#include "wall_replay.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct
{
    double t_s;
    float left_mps;
    float right_mps;
} wheel_t;

static int split_count(const char *line)
{
    int n = 1;

    for (const char *p = line; *p != '\0' && *p != '\n'; p++)
    {
        if (*p == ',')
        {
            n++;
        }
    }
    return n;
}

static int copy_field(const char *line, int index, char *dst, size_t dst_n)
{
    int i = 0;
    const char *p = line;
    const char *start;

    while ((i < index) && (*p != '\0'))
    {
        if (*p == ',')
        {
            i++;
        }
        p++;
    }
    if (i != index)
    {
        return -1;
    }
    start = p;
    while ((*p != '\0') && (*p != ',') && (*p != '\n') && (*p != '\r'))
    {
        p++;
    }
    if ((size_t)(p - start) >= dst_n)
    {
        return -1;
    }
    memcpy(dst, start, (size_t)(p - start));
    dst[p - start] = '\0';
    return 0;
}

static int field_index(const char *header, const char *name)
{
    int n = split_count(header);
    char field[128];

    for (int i = 0; i < n; i++)
    {
        if ((copy_field(header, i, field, sizeof(field)) == 0) && (strcmp(field, name) == 0))
        {
            return i;
        }
    }
    return -1;
}

static int load_wheels(const char *dir, wheel_t **out, size_t *count)
{
    char path[1200];
    FILE *fp;
    char line[4096];
    int i_t;
    int i_l;
    int i_r;
    wheel_t *pts = NULL;
    size_t n = 0;
    size_t cap = 0;
    double t0 = 0.0;
    int have_t0 = 0;

    if (snprintf(path, sizeof(path), "%s/wall_odom.csv", dir) >= (int)sizeof(path))
    {
        return -1;
    }
    fp = fopen(path, "r");
    if (fp == NULL)
    {
        return -1;
    }
    if (fgets(line, (int)sizeof(line), fp) == NULL)
    {
        fclose(fp);
        return -1;
    }
    i_t = field_index(line, "mono_ms");
    i_l = field_index(line, "left_mps");
    i_r = field_index(line, "right_mps");
    if ((i_t < 0) || (i_l < 0) || (i_r < 0))
    {
        fclose(fp);
        return -1;
    }
    while (fgets(line, (int)sizeof(line), fp) != NULL)
    {
        char text[64];
        char *end = NULL;
        double t_ms;
        float left;
        float right;

        if ((copy_field(line, i_t, text, sizeof(text)) != 0) || ((t_ms = strtod(text, &end), end == text)))
        {
            continue;
        }
        if ((copy_field(line, i_l, text, sizeof(text)) != 0) || ((left = strtof(text, &end), end == text)))
        {
            continue;
        }
        if ((copy_field(line, i_r, text, sizeof(text)) != 0) || ((right = strtof(text, &end), end == text)))
        {
            continue;
        }
        if (!have_t0)
        {
            t0 = t_ms;
            have_t0 = 1;
        }
        if (n == cap)
        {
            size_t next = (cap == 0) ? 256 : (cap * 2);
            wheel_t *grown = realloc(pts, next * sizeof(*grown));
            if (grown == NULL)
            {
                free(pts);
                fclose(fp);
                return -1;
            }
            pts = grown;
            cap = next;
        }
        pts[n].t_s = (t_ms - t0) / 1000.0;
        pts[n].left_mps = left;
        pts[n].right_mps = right;
        n++;
    }
    fclose(fp);
    *out = pts;
    *count = n;
    return (n > 0) ? 0 : -1;
}

static int interp(const wallReplayPoint_t *pts, size_t n, double t_ms, double *x, double *y)
{
    size_t lo = 0;
    size_t hi = n - 1;

    if ((n == 0) || (t_ms < pts[0].t_ms) || (t_ms > pts[n - 1].t_ms))
    {
        return -1;
    }
    while ((hi - lo) > 1)
    {
        size_t mid = lo + ((hi - lo) / 2);
        if (pts[mid].t_ms <= t_ms)
        {
            lo = mid;
        }
        else
        {
            hi = mid;
        }
    }
    if (pts[hi].t_ms <= pts[lo].t_ms)
    {
        *x = pts[lo].x_m;
        *y = pts[lo].y_m;
        return 0;
    }
    {
        double u = (t_ms - pts[lo].t_ms) / (pts[hi].t_ms - pts[lo].t_ms);
        *x = pts[lo].x_m + (u * (pts[hi].x_m - pts[lo].x_m));
        *y = pts[lo].y_m + (u * (pts[hi].y_m - pts[lo].y_m));
    }
    return 0;
}

static int cmp_double(const void *a, const void *b)
{
    double da = *(const double *)a;
    double db = *(const double *)b;

    if (da < db)
    {
        return -1;
    }
    if (da > db)
    {
        return 1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    wallFusionConfig_t cfg;
    wallReplayPoint_t *collected = NULL;
    wallReplayPoint_t *fusion = NULL;
    wheel_t *wheels = NULL;
    size_t n_c = 0;
    size_t n_f = 0;
    size_t n_w = 0;
    double sum_sq = 0.0;
    size_t n_err = 0;
    double *stop_dev = NULL;
    size_t n_stop = 0;
    size_t cap_stop = 0;
    size_t i = 0;

    if (argc < 2)
    {
        fprintf(stderr, "用法: score_fusion config/wall_fusion.conf\n");
        return 1;
    }
    if (wallFusionConfigLoad(argv[1], &cfg) != WALL_FUSION_OK)
    {
        fprintf(stderr, "读配置失败\n");
        return 1;
    }
    if (wallReplayRun(cfg.referenceTrajectory, cfg.leverImuToBodyM, &collected, &n_c, &fusion, &n_f) != 0)
    {
        fprintf(stderr, "回放失败\n");
        return 1;
    }
    if (!n_c || load_wheels(cfg.referenceTrajectory, &wheels, &n_w) != 0)
    {
        fprintf(stderr, "读轮速失败\n");
        return 1;
    }

    for (i = 0; i < n_f; i++)
    {
        double x;
        double y;
        double dx;
        double dy;

        if (interp(collected, n_c, fusion[i].t_ms, &x, &y) != 0)
        {
            continue;
        }
        dx = fusion[i].x_m - x;
        dy = fusion[i].y_m - y;
        sum_sq += (dx * dx) + (dy * dy);
        n_err++;
    }

    i = 0;
    while (i < n_w)
    {
        size_t j;
        int still = (fabsf(wheels[i].left_mps) < 0.02f) && (fabsf(wheels[i].right_mps) < 0.02f);
        double t0;
        double t1;
        double mx = 0.0;
        double my = 0.0;
        size_t n_tail = 0;
        double worst = 0.0;
        int have = 0;

        if (!still)
        {
            i++;
            continue;
        }
        j = i;
        while ((j < n_w) && (fabsf(wheels[j].left_mps) < 0.02f) && (fabsf(wheels[j].right_mps) < 0.02f))
        {
            j++;
        }
        t0 = wheels[i].t_s;
        t1 = wheels[j - 1].t_s;
        i = j;
        if ((t1 - t0) < 1.0)
        {
            continue;
        }
        for (size_t k = 0; k < n_f; k++)
        {
            double t = fusion[k].t_ms / 1000.0;
            if ((t > (t1 - 0.4)) && (t <= t1))
            {
                mx += fusion[k].x_m;
                my += fusion[k].y_m;
                n_tail++;
            }
        }
        if (n_tail == 0)
        {
            continue;
        }
        mx /= (double)n_tail;
        my /= (double)n_tail;
        for (size_t k = 0; k < n_f; k++)
        {
            double t = fusion[k].t_ms / 1000.0;
            double d;

            if ((t < (t0 + 0.6)) || (t > t1))
            {
                continue;
            }
            d = hypot(fusion[k].x_m - mx, fusion[k].y_m - my);
            if ((!have) || (d > worst))
            {
                worst = d;
                have = 1;
            }
        }
        if (!have)
        {
            continue;
        }
        if (n_stop == cap_stop)
        {
            size_t next = (cap_stop == 0) ? 16 : (cap_stop * 2);
            double *grown = realloc(stop_dev, next * sizeof(*grown));
            if (grown == NULL)
            {
                break;
            }
            stop_dev = grown;
            cap_stop = next;
        }
        stop_dev[n_stop++] = worst;
    }

    if ((n_err == 0) || (n_stop == 0))
    {
        fprintf(stderr, "没有可比的点\n");
        return 1;
    }
    qsort(stop_dev, n_stop, sizeof(stop_dev[0]), cmp_double);
    printf("SCORE rmse_m=%.4f stop_med_cm=%.3f stop_max_cm=%.3f end_m=%.4f n_stop=%zu\n",
           sqrt(sum_sq / (double)n_err), stop_dev[n_stop / 2] * 100.0, stop_dev[n_stop - 1] * 100.0,
           hypot(fusion[n_f - 1].x_m - collected[n_c - 1].x_m, fusion[n_f - 1].y_m - collected[n_c - 1].y_m),
           n_stop);

    free(stop_dev);
    free(wheels);
    free(collected);
    free(fusion);
    return 0;
}
