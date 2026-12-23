/**
 * @file wall_replay.c
 * @brief 按 device_xcar 的 IMU5134 帧和 imuFrdToRfu 还原快照，再交给现有墙面融合
 */
#include "wall_replay.h"

#include "wall_fusion.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REPLAY_TRACK_M  (0.36325f)
#define REPLAY_RADIUS_M (0.020f)
#define REPLAY_GEAR     (36.0f)
#define REPLAY_PLOT_MS  (20.0)
#define REPLAY_TILT_TAU_S (1.5) /* 蓝线：重力对陀螺积分角的互补修正时间常数 */

typedef struct
{
    double t_ms;       /* local_us，与轮速 mono_ms 同一套钟，用来对齐和画时间轴 */
    double update_us;  /* 帧计数重建的采样时刻，积分步长用它 */
    float acc[3];
    float gyro[3];
} imu_sample_t;

typedef struct
{
    double t_ms;
    float left_mps;
    float right_mps;
} wheel_sample_t;

typedef struct
{
    size_t next_imu;
    bool aligned;
    double yaw;
    wallReplayPoint_t last;
} wheel_reference_t;

struct wallReplay
{
    imu_sample_t *imu;
    wheel_sample_t *wheels;
    size_t n_imu, n_wheel;
    size_t next_imu, next_wheel;
    double t0, duration_ms, until_ms, last_plot;
    double gap_elapsed_s;  /* 当前断帧区间已经用轮速推进的采样时长 */
    size_t gap_count, gap_steps, gap_invalid;
    double gap_total_s;
    size_t recovery_count;
    double recovery_total_s;
    bool failed;
    wheel_reference_t reference;
    float lever[3];
    wallFusionState_t state;
    wallFusionBuffer_t history;

    /* 在线时复用当前批次的缓冲区；批量回放只推进一次，直接移交同一块内存。 */
    wallReplayPoint_t *collected, *fusion;
    size_t cap_c, cap_f;
    size_t total_fusion;
    wallReplayPoint_t last_fusion;
};

static int push_plot(wallReplayPoint_t **pts, size_t *n, size_t *cap, wallReplayPoint_t point)
{
    if (*n == *cap)
    {
        size_t next = (*cap == 0) ? 256 : (*cap * 2);
        wallReplayPoint_t *grown = realloc(*pts, next * sizeof(*grown));
        if (grown == NULL)
        {
            return -1;
        }
        *pts = grown;
        *cap = next;
    }
    (*pts)[(*n)++] = point;
    return 0;
}

static int join_file(const char *dir, const char *name, char *out, size_t out_len)
{
    size_t n = strlen(dir);

    while ((n > 1) && (dir[n - 1] == '/'))
    {
        n--;
    }
    if (n + 1 + strlen(name) + 1 > out_len)
    {
        return -1;
    }
    memcpy(out, dir, n);
    out[n] = '/';
    memcpy(out + n + 1, name, strlen(name) + 1);
    return 0;
}

static int header_index(char *header, const char *name)
{
    int index = 0;
    char *cursor = header;

    while (cursor != NULL)
    {
        char *comma = strchr(cursor, ',');
        size_t len = (comma == NULL) ? strlen(cursor) : (size_t)(comma - cursor);

        while ((len > 0) && ((cursor[len - 1] == '\n') || (cursor[len - 1] == '\r') || (cursor[len - 1] == ' ')))
        {
            len--;
        }
        if ((strlen(name) == len) && (strncmp(cursor, name, len) == 0))
        {
            return index;
        }
        if (comma == NULL)
        {
            break;
        }
        cursor = comma + 1;
        index++;
    }
    return -1;
}

static int csv_copy(const char *line, int index, char *out, size_t out_len)
{
    int col = 0;
    const char *cursor = line;

    while (cursor != NULL)
    {
        const char *comma = strchr(cursor, ',');
        size_t len = (comma == NULL) ? strlen(cursor) : (size_t)(comma - cursor);

        while ((len > 0) && ((cursor[len - 1] == '\n') || (cursor[len - 1] == '\r')))
        {
            len--;
        }
        if (col == index)
        {
            if (len + 1 > out_len)
            {
                return -1;
            }
            memcpy(out, cursor, len);
            out[len] = '\0';
            return 0;
        }
        if (comma == NULL)
        {
            break;
        }
        cursor = comma + 1;
        col++;
    }
    return -1;
}

static int hex_nibble(char c)
{
    if ((c >= '0') && (c <= '9'))
    {
        return c - '0';
    }
    if ((c >= 'a') && (c <= 'f'))
    {
        return c - 'a' + 10;
    }
    if ((c >= 'A') && (c <= 'F'))
    {
        return c - 'A' + 10;
    }
    return -1;
}

static float le_f32(const unsigned char *p)
{
    unsigned int u = (unsigned int)p[0] | ((unsigned int)p[1] << 8) | ((unsigned int)p[2] << 16) |
                     ((unsigned int)p[3] << 24);
    float value;

    memcpy(&value, &u, sizeof(value));
    return value;
}

static int decode_imu_hex(const char *hex, float accSnap[3], float gyroSnap[3])
{
    unsigned char raw[34];
    float acc[3];
    float gyroDeg[3];
    size_t n = strlen(hex);
    size_t i;

    while ((n > 0) && ((hex[n - 1] == '\n') || (hex[n - 1] == '\r')))
    {
        n--;
    }
    if (n != 68)
    {
        return -1;
    }
    for (i = 0; i < 34; i++)
    {
        int hi = hex_nibble(hex[2 * i]);
        int lo = hex_nibble(hex[2 * i + 1]);
        if ((hi < 0) || (lo < 0))
        {
            return -1;
        }
        raw[i] = (unsigned char)((hi << 4) | lo);
    }
    if ((raw[0] != 0xBDu) || (raw[1] != 0xDBu) || (raw[2] != 0x0Au))
    {
        return -1;
    }
    gyroDeg[0] = le_f32(raw + 3);
    gyroDeg[1] = le_f32(raw + 7);
    gyroDeg[2] = le_f32(raw + 11);
    acc[0] = le_f32(raw + 15);
    acc[1] = le_f32(raw + 19);
    acc[2] = le_f32(raw + 23);
    /* imuFrdToRfu：X 不变，Y ← −Z，Z ← Y。融合仍吃这份快照。 */
    accSnap[0] = acc[0];
    accSnap[1] = -acc[2];
    accSnap[2] = acc[1];
    gyroSnap[0] = gyroDeg[0] * 0.017453292519943295f;
    gyroSnap[1] = -gyroDeg[2] * 0.017453292519943295f;
    gyroSnap[2] = gyroDeg[1] * 0.017453292519943295f;
    return 0;
}

static int load_imu(const char *path, imu_sample_t **out, size_t *count)
{
    FILE *fp = fopen(path, "r");
    char line[512];
    imu_sample_t *pts = NULL;
    size_t n = 0;
    size_t cap = 0;
    int i_t = -1;
    int i_update = -1;
    int i_raw = -1;

    *out = NULL;
    *count = 0;
    if (fp == NULL)
    {
        fprintf(stderr, "打不开 IMU：%s\n", path);
        return -1;
    }
    if (fgets(line, (int)sizeof(line), fp) == NULL)
    {
        fclose(fp);
        fprintf(stderr, "imu_udp.csv 是空的\n");
        return -1;
    }
    i_t = header_index(line, "local_us");
    i_update = header_index(line, "update_us");
    i_raw = header_index(line, "imu_raw");
    if ((i_t < 0) || (i_update < 0) || (i_raw < 0))
    {
        fclose(fp);
        fprintf(stderr, "imu_udp.csv 缺少 local_us、update_us 或 imu_raw\n");
        return -1;
    }
    while (fgets(line, (int)sizeof(line), fp) != NULL)
    {
        char t_text[64];
        char update_text[64];
        char raw_text[96];
        char *end = NULL;
        imu_sample_t sample;
        double t_us;
        double update_us;

        if (csv_copy(line, i_t, t_text, sizeof(t_text)) != 0)
        {
            continue;
        }
        t_us = strtod(t_text, &end);
        if (end == t_text || !isfinite(t_us))
        {
            continue;
        }
        if (csv_copy(line, i_update, update_text, sizeof(update_text)) != 0)
        {
            continue;
        }
        update_us = strtod(update_text, &end);
        if (end == update_text || !isfinite(update_us))
        {
            continue;
        }
        if (csv_copy(line, i_raw, raw_text, sizeof(raw_text)) != 0)
        {
            continue;
        }
        if (decode_imu_hex(raw_text, sample.acc, sample.gyro) != 0)
        {
            continue;
        }
        sample.t_ms = t_us / 1000.0;
        sample.update_us = update_us;
        if ((n > 0) && ((sample.t_ms < pts[n - 1].t_ms) || (sample.update_us < pts[n - 1].update_us)))
        {
            continue;
        }
        if (n == cap)
        {
            size_t next = (cap == 0) ? 1024 : cap * 2;
            imu_sample_t *grown = realloc(pts, next * sizeof(*grown));
            if (grown == NULL)
            {
                free(pts);
                fclose(fp);
                return -1;
            }
            pts = grown;
            cap = next;
        }
        pts[n++] = sample;
    }
    fclose(fp);
    if (n == 0)
    {
        free(pts);
        fprintf(stderr, "imu_udp.csv 没有可用帧\n");
        return -1;
    }
    *out = pts;
    *count = n;
    return 0;
}

static int load_wheels(const char *path, wheel_sample_t **out, size_t *count)
{
    FILE *fp = fopen(path, "r");
    char line[4096];
    wheel_sample_t *pts = NULL;
    size_t n = 0;
    size_t cap = 0;
    int i_t;
    int i_l;
    int i_r;

    *out = NULL;
    *count = 0;
    if (fp == NULL)
    {
        fprintf(stderr, "打不开轮速：%s\n", path);
        return -1;
    }
    if (fgets(line, (int)sizeof(line), fp) == NULL)
    {
        fclose(fp);
        return -1;
    }
    i_t = header_index(line, "mono_ms");
    i_l = header_index(line, "left_mps");
    i_r = header_index(line, "right_mps");
    if ((i_t < 0) || (i_l < 0) || (i_r < 0))
    {
        fclose(fp);
        fprintf(stderr, "wall_odom.csv 缺少 mono_ms、left_mps 或 right_mps\n");
        return -1;
    }
    while (fgets(line, (int)sizeof(line), fp) != NULL)
    {
        char text[64];
        char *end = NULL;
        wheel_sample_t sample;

        if ((csv_copy(line, i_t, text, sizeof(text)) != 0) || ((sample.t_ms = strtod(text, &end), end == text)) ||
            !isfinite(sample.t_ms))
        {
            continue;
        }
        if ((csv_copy(line, i_l, text, sizeof(text)) != 0) ||
            ((sample.left_mps = strtof(text, &end), end == text)) || !isfinite(sample.left_mps))
        {
            continue;
        }
        if ((csv_copy(line, i_r, text, sizeof(text)) != 0) ||
            ((sample.right_mps = strtof(text, &end), end == text)) || !isfinite(sample.right_mps))
        {
            continue;
        }
        if ((n > 0) && (sample.t_ms < pts[n - 1].t_ms))
        {
            continue;
        }
        if (n == cap)
        {
            size_t next = (cap == 0) ? 256 : cap * 2;
            wheel_sample_t *grown = realloc(pts, next * sizeof(*grown));
            if (grown == NULL)
            {
                free(pts);
                fclose(fp);
                return -1;
            }
            pts = grown;
            cap = next;
        }
        pts[n++] = sample;
    }
    fclose(fp);
    if (n == 0)
    {
        free(pts);
        fprintf(stderr, "没有有效轮速，仅验证 IMU 静止状态，无法估计运动轨迹。\n");
        return 0;
    }
    *out = pts;
    *count = n;
    return 0;
}

static float mps_to_rpm(float mps)
{
    return mps * 60.0f / (2.0f * 3.14159265358979323846f * REPLAY_RADIUS_M);
}

/* 蓝线只用原始 IMU，不取红线的航向、零偏、判静或 NHC 状态。 */
static void updateReferenceTilt(wheel_reference_t *ref, const imu_sample_t *imu,
                                double dt_us, float accMax)
{
    const double turn = 2.0 * 3.14159265358979323846;
    float acc[3], gyro[3], gravityYaw = 0.0f;
    bool locked = false;
    wallFusionMapBody(imu->acc, acc);
    if (hypot(hypot(acc[0], acc[2]), acc[1]) <= accMax)
        wallFusionGravityFromAcc(acc[0], acc[2], &locked, &gravityYaw);
    if (!ref->aligned)
    {
        ref->aligned = locked;
        ref->yaw = gravityYaw;
        return;
    }

    /* 不把重帧或断帧后的瞬时角速率积分到整段缺口。 */
    if (dt_us <= 0 || dt_us > WALL_FUSION_DT_MAX_US) return;
    const double dt = dt_us * 1e-6;
    wallFusionMapBody(imu->gyro, gyro);
    if (isfinite(gyro[1])) ref->yaw += gyro[1] * dt;
    if (locked)
    {
        /* 跨越 ±π 时沿最短角差修正。 */
        const double error = remainder(gravityYaw - ref->yaw, turn);
        ref->yaw += dt / (REPLAY_TILT_TAU_S + dt) * error;
    }
    ref->yaw = remainder(ref->yaw, turn);
}

static wallReplayPoint_t stepReference(wallReplay_t *r, const wheel_sample_t *w)
{
    wheel_reference_t *ref = &r->reference;
    /* 独立游标包含同刻 IMU，但不改变红线先入轮速再处理 IMU 的顺序。 */
    while (ref->next_imu < r->n_imu && r->imu[ref->next_imu].t_ms <= w->t_ms)
    {
        const size_t i = ref->next_imu++;
        const double dt_us = i ? r->imu[i].update_us - r->imu[i - 1].update_us : 0.0;
        updateReferenceTilt(ref, &r->imu[i], dt_us, r->state.tiltAccMaxMps2);
    }

    wallReplayPoint_t p = ref->last;
    p.t_ms = w->t_ms - r->t0;
    if (ref->aligned)
    {
        const double v = 0.5 * ((double)w->left_mps + w->right_mps);
        p.vxb_mps = v;
        p.vzb_mps = 0.0;
        p.vx_mps = v * cos(ref->yaw);
        p.vz_mps = -v * sin(ref->yaw);
        /* 按相邻轮速的真实时间差对墙面速度做梯形积分，首点从原点起。 */
        if (isfinite(ref->last.vx_mps))
        {
            const double dt = (p.t_ms - ref->last.t_ms) * 0.001;
            p.x_m += 0.5 * (ref->last.vx_mps + p.vx_mps) * dt;
            p.z_m += 0.5 * (ref->last.vz_mps + p.vz_mps) * dt;
        }
    }
    else
        p.vx_mps = p.vz_mps = p.vxb_mps = p.vzb_mps = NAN;
    ref->last = p;
    return p;
}

static int push_body_center(wallReplayPoint_t **pts, size_t *n, size_t *cap, double t,
                            const wallFusionState_t *state, const float lever[3])
{
    const wallFusionOutput_t *imu = &state->out;
    float dx;
    float dz;

    /* 配置沿用标注右、前、顶，前两项分别是 Xb、Zb。 */
    wallFusionRotateXZ(imu->yawRad, lever[0], lever[1], &dx, &dz);
    /* 墙面系车体中心速度 = IMU 速度 + (0, ωY, 0) × (dx, 0, dz)。
     * 判静时名义速度和角速度均为零；冻结时不能沿用上拍的名义速度。 */
    const double vx = imu->valid ? state->nomVx + (double)imu->omegaRads * dz : NAN;
    const double vz = imu->valid ? state->nomVz - (double)imu->omegaRads * dx : NAN;
    /* 先补到车体中心，再按该拍融合航向逆旋转。+Zb 指向车头，不是 NHC 的 −Zb。 */
    const double c = cos(imu->yawRad), s = sin(imu->yawRad);
    return push_plot(pts, n, cap, (wallReplayPoint_t){
        .t_ms = t, .x_m = imu->xM + dx, .z_m = imu->zM + dz,
        .vx_mps = vx, .vz_mps = vz,
        .vxb_mps = c * vx - s * vz, .vzb_mps = s * vx + c * vz
    });
}

void wallReplayClose(wallReplay_t *r)
{
    if (r != NULL)
    {
        free(r->imu);
        free(r->wheels);
        free(r->history.samples);
        free(r->collected);
        free(r->fusion);
        free(r);
    }
}

static wallReplay_t *openReplay(const char *trajectoryDir, const float lever[3], const wallFusionConfig_t *cfg)
{
    char imu_path[1200];
    char wheel_path[1200];

    if (trajectoryDir == NULL || trajectoryDir[0] == '\0' || lever == NULL)
        return NULL;
    if (join_file(trajectoryDir, "imu_udp.csv", imu_path, sizeof(imu_path)) != 0 ||
        join_file(trajectoryDir, "wall_odom.csv", wheel_path, sizeof(wheel_path)) != 0)
    {
        fprintf(stderr, "采集目录路径过长\n");
        return NULL;
    }

    wallReplay_t *r = calloc(1, sizeof(*r));
    if (r == NULL)
        return NULL;
    if (load_imu(imu_path, &r->imu, &r->n_imu) != 0 ||
        load_wheels(wheel_path, &r->wheels, &r->n_wheel) != 0)
    {
        wallReplayClose(r);
        return NULL;
    }

    r->t0 = r->n_wheel ? r->wheels[0].t_ms : r->imu[0].t_ms;
    double end_ms = r->imu[r->n_imu - 1].t_ms;
    if (r->n_wheel)
        end_ms = fmax(end_ms, r->wheels[r->n_wheel - 1].t_ms);
    r->duration_ms = end_ms - r->t0;
    r->until_ms = -1.0;
    r->last_plot = -REPLAY_PLOT_MS;
    memcpy(r->lever, lever, sizeof(r->lever));
    wallFusionInit(&r->state);
    if (cfg != NULL)
    {
        r->state.nhc = cfg->nhc;
        /* 兼容只指定旧字段的调用方。 */
        if (cfg->wheelIgg3K0 != 0) r->state.wheelIgg3K0 = cfg->wheelIgg3K0;
        if (cfg->wheelIgg3K1 != 0) r->state.wheelIgg3K1 = cfg->wheelIgg3K1;
        if (cfg->tiltAccMaxMps2 > 0) r->state.tiltAccMaxMps2 = cfg->tiltAccMaxMps2;
        if (cfg->gapParams.stableS > 0) r->state.gapParams.stableS = cfg->gapParams.stableS;
        if (cfg->gapParams.accToleranceMps2 > 0)
            r->state.gapParams.accToleranceMps2 = cfg->gapParams.accToleranceMps2;
    }
    if (!isfinite(r->state.nhc.rollbackS) || r->state.nhc.rollbackS < 0 ||
        !(r->state.wheelIgg3K0 > 0 && r->state.wheelIgg3K0 < r->state.wheelIgg3K1 &&
          isfinite(r->state.wheelIgg3K1)))
    {
        wallReplayClose(r);
        return NULL;
    }
    if (r->n_wheel && r->state.nhc.rollbackS > 0)
    {
        /* 根据采样时钟计算最密窗口的容量，避免按固定帧率截断或在步进中分配。 */
        size_t first = 0;
        for (size_t i = 0; i < r->n_imu; ++i)
        {
            while (first < i && (r->imu[i].update_us - r->imu[first].update_us) * 1e-6 > r->state.nhc.rollbackS)
                ++first;
            if (i - first + 1 > r->history.capacity)
                r->history.capacity = i - first + 1;
        }
        r->history.samples = calloc(r->history.capacity, sizeof(*r->history.samples));
        if (!r->history.samples)
        {
            wallReplayClose(r);
            return NULL;
        }
    }
    if (r->n_wheel)
    {
        printf("蓝线：逐帧互补滤波（时间常数 %g s），双轮均速投影积分\n", REPLAY_TILT_TAU_S);
        printf("轮速 IGG3：降权起点 %g，近似剔除门限 %g\n", r->state.wheelIgg3K0, r->state.wheelIgg3K1);
    }
    printf("融合倾角修正：%g Hz，原始三轴加速度模长上限 %g m/s²\n",
           WALL_FUSION_GRAVITY_HZ, r->state.tiltAccMaxMps2);
    printf("侧向 NHC：剔除 u > %g，恢复 u < %g 持续 %g s，观测标准差 %g m/s，方差下限 %g (m/s)²\n",
           r->state.nhc.rejectU, r->state.nhc.recoveryU, r->state.nhc.recoveryS,
           r->state.nhc.stdMps, r->state.nhc.varMin);
    printf("侧滑回退：窗口 %g s，输入缓存容量 %zu 帧\n", r->state.nhc.rollbackS, r->history.capacity);
    printf("断帧恢复：比力模长偏差 ≤ %g m/s² 持续 %g s\n",
           r->state.gapParams.accToleranceMps2, r->state.gapParams.stableS);
    return r;
}

wallReplay_t *wallReplayOpen(const wallFusionConfig_t *cfg)
{
    return cfg ? openReplay(cfg->referenceTrajectory, cfg->leverImuToBodyM, cfg) : NULL;
}

double wallReplayDurationMs(const wallReplay_t *r)
{
    return r->duration_ms;
}

bool wallReplayHasWheels(const wallReplay_t *r)
{
    return r->n_wheel != 0;
}

bool wallReplayHasReferenceSpeed(const wallReplay_t *r)
{
    return wallReplayHasWheels(r);
}

/* 只看相邻 IMU 的采样时标，不把 local_us 抖动当成掉帧。 */
static bool inImuGap(const wallReplay_t *r, size_t i)
{
    return r->state.aligned && i > 0 && i < r->n_imu &&
           r->imu[i].update_us - r->imu[i - 1].update_us > WALL_FUSION_DT_MAX_US;
}

static int stepFusion(wallReplay_t *r, size_t i, bool atWheel, size_t *nFusion)
{
    const imu_sample_t *imu = &r->imu[i];
    const double t_ms = atWheel ? r->wheels[r->next_wheel - 1].t_ms : imu->t_ms;
    const double t_rel = t_ms - r->t0;
    if (t_rel < 0.0)
        return 0;

    /* 记录时刻决定何时解算，IMU 自身的采样间隔决定积分步长。 */
    const double dt = (i && r->imu[i - 1].t_ms >= r->t0)
                          ? (imu->update_us - r->imu[i - 1].update_us) / 1000000.0
                          : 0.0;
    wallFusionInput_t in = {0};
    in.dtS = (float)dt;
    in.trackWidthM = REPLAY_TRACK_M;
    in.wheelRadiusM = REPLAY_RADIUS_M;
    in.gearRatio = REPLAY_GEAR;
    in.leftC610Sign = 1.0f;
    in.rightC610Sign = -1.0f;
    if (!atWheel)
    {
        in.imuValid = true;
        memcpy(in.accMps2, imu->acc, sizeof(imu->acc));
        memcpy(in.gyroRads, imu->gyro, sizeof(imu->gyro));
    }

    wallFusionState_t *state = &r->state;
    if (!r->n_wheel)
    {
        if (dt == 0.0) return 0;
        if (wallFusionStep(state, &in) != WALL_FUSION_OK || dt > WALL_FUSION_DT_MAX_S)
            return -1;
        if (state->zvFill < WALL_FUSION_ZV_WS) return 0;
        if (!state->stationary)
        {
            fprintf(stderr, "%.3f s 未通过 IMU 判静，缺少轮速，停止回放。\n", t_rel / 1000);
            return -1;
        }
        if (t_rel - r->last_plot < REPLAY_PLOT_MS) return 0;
        r->last_plot = t_rel;
        return push_plot(&r->fusion, nFusion, &r->cap_f, (wallReplayPoint_t){
            .t_ms = t_rel, .x_m = state->out.xM, .z_m = state->out.zM,
            .vx_mps = NAN, .vz_mps = NAN, .vxb_mps = NAN, .vzb_mps = NAN
        });
    }

    /* 同一时刻的所有轮速先于 IMU 入队。沿 +Xb 正滚时，(日志右−日志左)/L 与 ωY 同号。 */
    const wheel_sample_t *wheel = &r->wheels[r->next_wheel - 1];
    const bool recovering = state->imuRecovering;
    in.leftRpmValid = in.rightRpmValid = true;
    in.leftOutputRpm = mps_to_rpm(wheel->right_mps);
    in.rightOutputRpm = mps_to_rpm(wheel->left_mps);
    if (inImuGap(r, i))
    {
        /* 轮速按 mono_ms 分段，按比例分配 update_us 的总时长。
         * 每条轮速到达时立刻出点；恢复 IMU 仅补最后一段，不再跨缺口积分。 */
        const double start = r->imu[i - 1].t_ms;
        const double elapsed = atWheel ? dt * ((t_ms - start) / (imu->t_ms - start)) : dt;
        in.imuGap = true;
        /* 整个缺口连一条轮速也没有时，不用断帧前的旧速度外推。 */
        in.leftRpmValid = in.rightRpmValid = wheel->t_ms >= start;
        in.dtS = (float)(elapsed - r->gap_elapsed_s);
        r->gap_elapsed_s = atWheel ? elapsed : 0.0;
        if (!atWheel)
        {
            ++r->gap_count;
            r->gap_total_s += dt;
        }
        if (in.dtS <= 0.0f) return 0;
    }
    else if (recovering && t_ms - wheel->t_ms > WALL_FUSION_DT_MAX_US / 1000.0)
    {
        /* 等待 IMU 判稳时不能用已经过期的双轮速度连续外推。 */
        in.leftRpmValid = in.rightRpmValid = false;
    }
    if (!state->aligned)
    {
        const int rc = wallFusionAlign(state, in.accMps2, r->lever);
        if (rc == WALL_FUSION_UNAVAILABLE) return 0;
        if (rc != WALL_FUSION_OK)
        {
            fprintf(stderr, "初始对准失败\n");
            return -1;
        }
        printf("对准 航向 %.3f rad，车体中心在原点，IMU 墙面 X %.4f m Z %.4f m\n",
               state->out.yawRad, state->out.xM, state->out.zM);
    }
    else if (wallFusionStepBuffered(state, &in, &r->history) != WALL_FUSION_OK)
    {
        fprintf(stderr, "融合步进失败\n");
        return -1;
    }

    if (in.imuGap)
    {
        if (state->out.valid) ++r->gap_steps;
        else ++r->gap_invalid;
    }
    else
    {
        if (recovering)
        {
            r->recovery_total_s += dt;
            if (!state->imuRecovering) ++r->recovery_count;
        }
        if (t_rel - r->last_plot < REPLAY_PLOT_MS && !(recovering && !state->imuRecovering)) return 0;
    }
    r->last_plot = t_rel;
    return push_body_center(&r->fusion, nFusion, &r->cap_f, t_rel, state, r->lever);
}

static void printSummary(const wallReplay_t *r)
{
    if (!r->n_wheel)
    {
        printf("仅 IMU 判静通过，%zu 个静止点，未进行墙面定位。\n", r->total_fusion);
        return;
    }
    const wallFusionState_t *state = &r->state;
    printf("IMU 断帧：%zu 段，合计 %.3f s，轮速投影 %zu 步，无法补算 %zu 步\n",
           r->gap_count, r->gap_total_s, r->gap_steps, r->gap_invalid);
    printf("断帧后等待判稳 %.3f s，恢复 %zu 次，结束时%s\n",
           r->recovery_total_s, r->recovery_count, state->imuRecovering ? "仍等待" : "已正常");
    /* 每次超限进入暂停，必然对应一次恢复或回放结束时尚未恢复的这一次。 */
    const unsigned slipRejects = state->nhcRecovered + (unsigned)state->nhcSuspended;
    printf("倾角修正：三轴加速度模长超限跳过 %u 次\n", (unsigned)state->tiltAccRejected);
    printf("轮速 IGG3：有效降权 %u 拍（左右轮同拍只计一次）\n", (unsigned)state->wheelIgg3Downweighted);
    printf("侧向 NHC：正常 %u 次，超限剔除 %u 次，其他拒绝 %u 次\n",
           (unsigned)state->nhcAccepted, slipRejects, (unsigned)state->nhcRejected - slipRejects);
    printf("侧向 NHC：暂停 %u 拍，恢复 %u 次，结束时%s\n",
           (unsigned)state->nhcHeld, (unsigned)state->nhcRecovered,
           state->nhcSuspended ? "仍暂停" : "已启用");
    printf("侧滑回退：重算 %u 次，撤销 %u 次 NHC 更新\n",
           (unsigned)state->nhcRollbacks, (unsigned)state->nhcUndone);
    printf("零偏保护拒绝 %u 次（涉及加计 %u 次、陀螺 %u 次，可重叠）\n",
           (unsigned)state->biasRejected, (unsigned)state->biasAccelRejected, (unsigned)state->biasGyroRejected);
    printf("融合 %zu 点，末位置 X %.3f m，Z %.3f m，标度 L %.3f R %.3f，加计零偏 %.3f %.3f，Y 轴陀螺零偏 %.4f rad/s\n",
           r->total_fusion, r->last_fusion.x_m, r->last_fusion.z_m,
           state->scaleLeft, state->scaleRight, state->baRight, state->baForward, state->bgIn);
}

int wallReplayAdvance(wallReplay_t *r, double untilMs, wallReplayBatch_t *out)
{
    if (out == NULL) return -1;
    *out = (wallReplayBatch_t){0};
    if (r == NULL || r->failed || !isfinite(untilMs) || untilMs < 0 || untilMs < r->until_ms)
        return -1;
    if (r->until_ms >= r->duration_ms) return 0;

    size_t nc = 0, nf = 0;
    while (r->next_wheel < r->n_wheel || r->next_imu < r->n_imu)
    {
        const double tw = r->next_wheel < r->n_wheel ? r->wheels[r->next_wheel].t_ms : INFINITY;
        const double ti = r->next_imu < r->n_imu ? r->imu[r->next_imu].t_ms : INFINITY;
        if (fmin(tw, ti) - r->t0 > untilMs)
            break;
        if (tw <= ti)
        {
            const wheel_sample_t *w = &r->wheels[r->next_wheel++];
            if (push_plot(&r->collected, &nc, &r->cap_c, stepReference(r, w)) != 0)
                goto fail;
            /* 只使用已到达的轮速和断帧前的加速度。与恢复帧同刻的轮速由该帧处理。 */
            if (tw < ti && inImuGap(r, r->next_imu) &&
                stepFusion(r, r->next_imu, true, &nf) != 0)
                goto fail;
        }
        else if (stepFusion(r, r->next_imu++, false, &nf) != 0)
            goto fail;
    }

    r->until_ms = untilMs;
    r->total_fusion += nf;
    if (nf) r->last_fusion = r->fusion[nf - 1];
    if (untilMs >= r->duration_ms)
    {
        if (r->total_fusion == 0)
        {
            fprintf(stderr, "融合没有产出轨迹\n");
            goto fail;
        }
        printSummary(r);
    }
    out->collected = nc ? r->collected : NULL;
    out->fusion = nf ? r->fusion : NULL;
    out->nCollected = nc;
    out->nFusion = nf;
    return 0;

fail:
    r->failed = true;
    return -1;
}

static int finishReplay(wallReplay_t *r, wallReplayPoint_t **collected, size_t *nCollected,
                        wallReplayPoint_t **fusion, size_t *nFusion)
{
    wallReplayBatch_t batch;
    const int rc = r ? wallReplayAdvance(r, r->duration_ms, &batch) : -1;
    *collected = *fusion = NULL;
    *nCollected = *nFusion = 0;
    if (rc == 0)
    {
        *collected = r->collected;
        *fusion = r->fusion;
        *nCollected = batch.nCollected;
        *nFusion = batch.nFusion;
        r->collected = r->fusion = NULL;
    }
    wallReplayClose(r);
    return rc;
}

int wallReplayRunConfig(const wallFusionConfig_t *cfg, wallReplayPoint_t **collected, size_t *nCollected,
                        wallReplayPoint_t **fusion, size_t *nFusion)
{
    return finishReplay(wallReplayOpen(cfg), collected, nCollected, fusion, nFusion);
}

int wallReplayRun(const char *trajectoryDir, const float leverImuToBodyM[3],
                  wallReplayPoint_t **collected, size_t *nCollected,
                  wallReplayPoint_t **fusion, size_t *nFusion)
{
    return finishReplay(openReplay(trajectoryDir, leverImuToBodyM, NULL), collected, nCollected, fusion, nFusion);
}
