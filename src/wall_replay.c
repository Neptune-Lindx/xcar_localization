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
    float wall_x_m;
    float wall_y_m;
} wheel_sample_t;

static int push_plot(wallReplayPoint_t **pts, size_t *n, size_t *cap, double t, double x, double y)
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
    (*pts)[*n].t_ms = t;
    (*pts)[*n].x_m = x;
    (*pts)[*n].y_m = y;
    (*n)++;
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
        if (end == t_text)
        {
            continue;
        }
        if (csv_copy(line, i_update, update_text, sizeof(update_text)) != 0)
        {
            continue;
        }
        update_us = strtod(update_text, &end);
        if (end == update_text)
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
    int i_x;
    int i_y;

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
    i_x = header_index(line, "wall_x_m");
    i_y = header_index(line, "wall_y_m");
    if ((i_t < 0) || (i_l < 0) || (i_r < 0) || (i_x < 0) || (i_y < 0))
    {
        fclose(fp);
        fprintf(stderr, "wall_odom.csv 缺少 mono_ms、left_mps、right_mps 或位姿\n");
        return -1;
    }
    while (fgets(line, (int)sizeof(line), fp) != NULL)
    {
        char text[64];
        char *end = NULL;
        wheel_sample_t sample;

        if ((csv_copy(line, i_t, text, sizeof(text)) != 0) || ((sample.t_ms = strtod(text, &end), end == text)))
        {
            continue;
        }
        if ((csv_copy(line, i_l, text, sizeof(text)) != 0) ||
            ((sample.left_mps = strtof(text, &end), end == text)))
        {
            continue;
        }
        if ((csv_copy(line, i_r, text, sizeof(text)) != 0) ||
            ((sample.right_mps = strtof(text, &end), end == text)))
        {
            continue;
        }
        if ((csv_copy(line, i_x, text, sizeof(text)) != 0) ||
            ((sample.wall_x_m = strtof(text, &end), end == text)))
        {
            continue;
        }
        if ((csv_copy(line, i_y, text, sizeof(text)) != 0) ||
            ((sample.wall_y_m = strtof(text, &end), end == text)))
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

static void body_center_plot(float xImu, float yImu, float yawRad, const float lever[3],
                             double *yRight, double *zUp)
{
    float c = cosf(yawRad);
    float sn = sinf(yawRad);
    float xBody = xImu + (lever[1] * c) - (lever[0] * sn);
    float yBody = yImu + (lever[1] * sn) + (lever[0] * c);

    /* 车底杆臂穿出墙面。水平是固件 wall_x，垂直是固件 wall_y。 */
    (void)lever[2];
    *yRight = (double)xBody;
    *zUp = -(double)yBody;
}

int wallReplayRun(const char *trajectoryDir, const float leverImuToBodyM[3],
                  wallReplayPoint_t **collected, size_t *nCollected,
                  wallReplayPoint_t **fusion, size_t *nFusion)
{
    char imu_path[1200];
    char wheel_path[1200];
    imu_sample_t *imu = NULL;
    wheel_sample_t *wheels = NULL;
    size_t n_imu = 0;
    size_t n_wheel = 0;
    size_t cap_c = 0;
    size_t cap_f = 0;
    size_t wheel_i = 0;
    wallFusionState_t state;
    double t0;
    double prev_update_us = 0.0;
    double last_plot = -1.0e9;
    float left = 0.0f;
    float right = 0.0f;
    int have_prev = 0;
    int aligned = 0;
    int rc = -1;

    *collected = NULL;
    *fusion = NULL;
    *nCollected = 0;
    *nFusion = 0;
    if ((trajectoryDir == NULL) || (trajectoryDir[0] == '\0') || (leverImuToBodyM == NULL))
    {
        return -1;
    }
    if ((join_file(trajectoryDir, "imu_udp.csv", imu_path, sizeof(imu_path)) != 0) ||
        (join_file(trajectoryDir, "wall_odom.csv", wheel_path, sizeof(wheel_path)) != 0))
    {
        fprintf(stderr, "采集目录路径过长\n");
        return -1;
    }
    if ((load_imu(imu_path, &imu, &n_imu) != 0) || (load_wheels(wheel_path, &wheels, &n_wheel) != 0))
    {
        free(imu);
        free(wheels);
        return -1;
    }

    t0 = n_wheel ? wheels[0].t_ms : imu[0].t_ms;
    for (size_t i = 0; i < n_wheel; i++)
    {
        if (push_plot(collected, nCollected, &cap_c, wheels[i].t_ms - t0, wheels[i].wall_x_m,
                      wheels[i].wall_y_m) != 0)
        {
            goto done;
        }
    }
    if (*nCollected > 0)
    {
        double x0 = (*collected)[0].x_m;
        double y0 = (*collected)[0].y_m;

        for (size_t i = 0; i < *nCollected; i++)
        {
            (*collected)[i].x_m -= x0;
            (*collected)[i].y_m -= y0;
        }
    }

    wallFusionInit(&state);
    if (n_wheel)
    {
        left = wheels[0].left_mps;
        right = wheels[0].right_mps;
    }
    for (size_t i = 0; i < n_imu; i++)
    {
        wallFusionInput_t in;
        double t_rel;
        double dt;

        if (imu[i].t_ms < t0)
        {
            continue;
        }
        while ((wheel_i + 1 < n_wheel) && (wheels[wheel_i + 1].t_ms <= imu[i].t_ms))
        {
            wheel_i++;
            left = wheels[wheel_i].left_mps;
            right = wheels[wheel_i].right_mps;
        }
        t_rel = imu[i].t_ms - t0;
        if (!have_prev)
        {
            dt = 0.0;
            have_prev = 1;
        }
        else
        {
            dt = (imu[i].update_us - prev_update_us) / 1000000.0;
        }
        prev_update_us = imu[i].update_us;

        memset(&in, 0, sizeof(in));
        in.dtS = (float)dt;
        in.trackWidthM = REPLAY_TRACK_M;
        in.wheelRadiusM = REPLAY_RADIUS_M;
        in.gearRatio = REPLAY_GEAR;
        in.leftC610Sign = 1.0f;
        in.rightC610Sign = -1.0f;
        in.leftRpmValid = true;
        in.rightRpmValid = true;
        in.leftOutputRpm = mps_to_rpm(left);
        in.rightOutputRpm = mps_to_rpm(right);
        in.imuValid = true;
        in.accMps2[0] = imu[i].acc[0];
        in.accMps2[1] = imu[i].acc[1];
        in.accMps2[2] = imu[i].acc[2];
        in.gyroRads[0] = imu[i].gyro[0];
        in.gyroRads[1] = imu[i].gyro[1];
        in.gyroRads[2] = imu[i].gyro[2];
        if (!n_wheel)
        {
            in.leftRpmValid = in.rightRpmValid = false;
            if (dt == 0.0) continue;
            if (wallFusionStep(&state, &in) != WALL_FUSION_OK || dt > WALL_FUSION_DT_MAX_S)
                goto done;
            if (state.zvFill < WALL_FUSION_ZV_WS) continue;
            if (!state.stationary)
            {
                fprintf(stderr, "%.3f s 未通过 IMU 判静，缺少轮速，停止回放。\n", t_rel / 1000);
                goto done;
            }
            if (t_rel - last_plot >= REPLAY_PLOT_MS)
            {
                if (push_plot(fusion, nFusion, &cap_f, t_rel, state.out.xM, state.out.yM) != 0)
                    goto done;
                last_plot = t_rel;
            }
            continue;
        }
        if (!aligned)
        {
            int align_rc = wallFusionAlign(&state, in.accMps2, leverImuToBodyM);

            if (align_rc == WALL_FUSION_UNAVAILABLE)
            {
                continue;
            }
            if (align_rc != WALL_FUSION_OK)
            {
                fprintf(stderr, "初始对准失败\n");
                goto done;
            }
            aligned = 1;
            {
                double y_right;
                double z_up;

                body_center_plot(state.out.xM, state.out.yM, state.out.yawRad, leverImuToBodyM,
                                 &y_right, &z_up);
                if (push_plot(fusion, nFusion, &cap_f, t_rel, y_right, z_up) != 0)
                {
                    goto done;
                }
                last_plot = t_rel;
            }
            printf("对准 航向 %.3f rad，车体中心在原点，IMU 墙面 x %.4f m y %.4f m\n",
                   state.out.yawRad, state.out.xM, state.out.yM);
            continue;
        }
        if (wallFusionStep(&state, &in) != WALL_FUSION_OK)
        {
            fprintf(stderr, "融合步进失败\n");
            goto done;
        }
        if ((t_rel - last_plot) >= REPLAY_PLOT_MS || (*nFusion == 0))
        {
            double y_right;
            double z_up;

            /* 内部 +x 是固件 wall_x，内部 −y 是固件 wall_y。红线是车体中心。 */
            body_center_plot(state.out.xM, state.out.yM, state.out.yawRad, leverImuToBodyM, &y_right,
                             &z_up);
            if (push_plot(fusion, nFusion, &cap_f, t_rel, y_right, z_up) != 0)
            {
                goto done;
            }
            last_plot = t_rel;
        }
    }
    if (*nFusion == 0)
    {
        fprintf(stderr, "融合没有产出轨迹\n");
        goto done;
    }
    if (!n_wheel)
    {
        printf("仅 IMU 判静通过，%zu 个静止点，未进行墙面定位。\n", *nFusion);
        rc = 0;
        goto done;
    }
    printf("融合 %zu 点，末位置 y %.3f m，z %.3f m，标度 L %.3f R %.3f，加计零偏 %.3f %.3f，陀螺零偏 %.4f rad/s\n",
           *nFusion, (*fusion)[*nFusion - 1].x_m, (*fusion)[*nFusion - 1].y_m,
           state.scaleLeft, state.scaleRight, state.baRight, state.baForward, state.bgUp);
    rc = 0;
done:
    if (rc != 0)
    {
        free(*collected);
        free(*fusion);
        *collected = NULL;
        *fusion = NULL;
        *nCollected = 0;
        *nFusion = 0;
    }
    free(imu);
    free(wheels);
    return rc;
}
