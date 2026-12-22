/* 对同一份配置比较逐批推进与整段回放，无需浏览器或等待真实时长。 */
#include "wall_replay.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef GAP_FIXTURE_DIR
#define GAP_FIXTURE_DIR "test/imu_gap"
#endif
#ifndef REFERENCE_FIXTURE_DIR
#define REFERENCE_FIXTURE_DIR "test/wheel_reference"
#endif

/* 同一参考点换坐标系不能改变速率，也不能把缺测变为零速。 */
static bool checkVelocityFrames(const wallReplayPoint_t *points, size_t count, bool reference)
{
    for (size_t i = 0; i < count; ++i)
    {
        const wallReplayPoint_t *p = &points[i];
        if (!isfinite(p->vx_mps) || !isfinite(p->vz_mps))
        {
            if (isnan(p->vxb_mps) && isnan(p->vzb_mps)) continue;
        }
        else
        {
            const double speed = hypot(p->vx_mps, p->vz_mps);
            if (fabs(hypot(p->vxb_mps, p->vzb_mps) - speed) <= 1e-10 * (1.0 + speed) &&
                (!reference || p->vzb_mps == 0.0))
                continue;
        }
        fprintf(stderr, "%s %.3f ms 载体系与墙面系速度不符\n", reference ? "轮速积分" : "融合", p->t_ms);
        return false;
    }
    return true;
}

/* 仅提供左右轮速，不提供日志位姿。20 ms 首次对准到 −π，两个采样间隔均为 50 ms。
 * 原始 Gz = −100°/s；60 ms 三轴模长超限，仅积分陀螺。140 ms 应跨 ±π 走短弧。 */
static bool checkWheelReference(void)
{
    wallFusionConfig_t cfg = {.referenceTrajectory = REFERENCE_FIXTURE_DIR, .nhc = wallFusionNhcDefaults()};
    wallReplay_t *r = wallReplayOpen(&cfg);
    wallReplayBatch_t b;
    const double pi = acos(-1.0);
    const double a = -pi + pi / 36;
    const double c = -pi + pi / 18 - (atan2(6, 8) + pi / 18) / 31;
    const struct { double t, v, yaw; } expected[] = {
        {20, 1, -pi}, {50, 1, -pi}, {60, .5, a}, {100, -.5, a},
        {140, 1, c}, {140, .5, c}, {200, 0, c}
    };
    bool ok = r && wallReplayHasReferenceSpeed(r) && !wallReplayAdvance(r, 19, &b) &&
              b.nCollected == 1 && isnan(b.collected[0].vx_mps) && isnan(b.collected[0].vz_mps) &&
              !wallReplayAdvance(r, 200, &b) && b.nCollected == sizeof(expected) / sizeof(expected[0]);
    double x = 0, z = 0, prevVx = 0, prevVz = 0;
    for (size_t i = 0; ok && i < b.nCollected; ++i)
    {
        const wallReplayPoint_t *p = &b.collected[i];
        const double dt = i ? (expected[i].t - expected[i - 1].t) * .001 : 0;
        const double vx = expected[i].v * cos(expected[i].yaw);
        const double vz = -expected[i].v * sin(expected[i].yaw);
        x += .5 * dt * (vx + prevVx);
        z += .5 * dt * (vz + prevVz);
        ok = p->t_ms == expected[i].t && p->vxb_mps == expected[i].v && p->vzb_mps == 0 &&
             fabs(p->vx_mps - vx) < 1e-6 && fabs(p->vz_mps - vz) < 1e-6 &&
             fabs(p->x_m - x) < 1e-7 && fabs(p->z_m - z) < 1e-7;
        prevVx = vx;
        prevVz = vz;
    }
    wallReplayClose(r);
    if (!ok) fprintf(stderr, "互补倾角或轮速投影积分不符\n");
    return ok;
}

/* 特意让 local_us、update_us 的间隔不同；固件记录的位姿和合成速度始终为零。
 * 第一段 200 ms 的显示时间只走 100 ms 采样时间，不得触发。
 * 接下来两段原始 (X,Y) 分别为 (6,8)、(-8,6)，对应 (0.8,0.6)、(0.6,-0.8)。 */
static bool checkImuGap(void)
{
    wallFusionConfig_t cfg = {.referenceTrajectory = GAP_FIXTURE_DIR, .nhc = wallFusionNhcDefaults()};
    cfg.gapParams.stableS = 0.04f;
    wallReplay_t *r = wallReplayOpen(&cfg);
    wallReplayBatch_t b;
    bool ok = r && !wallReplayAdvance(r, 199, &b) && b.nFusion == 1 && b.fusion[0].t_ms == 0 &&
              b.nCollected == 3 && fabs(b.collected[2].x_m - .021) < 1e-7 &&
              !wallReplayAdvance(r, 200, &b) && b.nFusion == 1 && b.fusion[0].t_ms == 200;
    double x = ok ? b.fusion[0].x_m : 0, z = ok ? b.fusion[0].z_m : 0;
    /* 380 ms 轮速与 IMU 同时到达；460 ms 补尾段。 */
    const struct { double t, dt, v, ex, ez; } steps[] = {
        {230, .035, .2, .8, .6}, {260, .035, -.4, .8, .6},
        {320, .070, 0, .8, .6}, {380, .070, .3, .8, .6},
        {420, .0500005, .25, .6, -.8}, {460, .0500005, .25, .6, -.8}
    };
    for (size_t i = 0; ok && i < sizeof(steps) / sizeof(steps[0]); ++i)
    {
        const double vx = steps[i].v * steps[i].ex, vz = steps[i].v * steps[i].ez;
        x += steps[i].dt * vx;
        z += steps[i].dt * vz;
        ok = !wallReplayAdvance(r, steps[i].t - 0.1, &b) && !b.nFusion &&
             !wallReplayAdvance(r, steps[i].t, &b) && b.nFusion == 1 &&
             b.fusion[0].t_ms == steps[i].t &&
             fabs(b.fusion[0].vx_mps - vx) < 1e-6 && fabs(b.fusion[0].vz_mps - vz) < 1e-6 &&
             fabs(b.fusion[0].x_m - x) < 1e-6 && fabs(b.fusion[0].z_m - z) < 1e-6;
        /* 蓝线只融合过 200 ms 这拍倾角，380 ms 的陀螺不能跨断帧积分。 */
        if (ok && steps[i].t <= 420)
            ok = b.nCollected == 1 &&
                 fabs(b.collected[0].vz_mps - steps[i].v * sin(atan2(6, 8) / 16)) < 1e-6;
    }
    /* 正常 IMU 接续，再同时缺失两种输入：不能用旧轮速补足整段。 */
    ok = ok && !wallReplayAdvance(r, 480, &b) && b.nFusion == 1 && isfinite(b.fusion[0].vx_mps);
    if (ok)
    {
        x = b.fusion[0].x_m;
        z = b.fusion[0].z_m;
        ok = !wallReplayAdvance(r, 680, &b) && b.nFusion == 1 &&
             b.fusion[0].x_m == x && b.fusion[0].z_m == z &&
             isnan(b.fusion[0].vx_mps) && isnan(b.fusion[0].vz_mps) &&
             isnan(b.fusion[0].vxb_mps) && isnan(b.fusion[0].vzb_mps);
    }
    /* 700 ms 轮速仍过期；720 ms 新轮速到达，18 m/s² 冲击不能进入预测。
     * 740 起连续合格，780 按刚到达的倒车轮速交接，800 恢复加计积分。 */
    ok = ok && !wallReplayAdvance(r, 700, &b) && b.nFusion == 1 &&
         b.fusion[0].x_m == x && b.fusion[0].z_m == z && isnan(b.fusion[0].vz_mps);
    for (int t = 720; ok && t <= 760; t += 20)
    {
        x += 0.006;
        ok = !wallReplayAdvance(r, t, &b) && b.nFusion == 1 &&
             fabs(b.fusion[0].x_m - x) < 1e-6 && fabs(b.fusion[0].z_m - z) < 1e-6 &&
             fabs(b.fusion[0].vx_mps - 0.3) < 1e-6 && fabs(b.fusion[0].vz_mps) < 1e-6;
    }
    ok = ok && !wallReplayAdvance(r, 780, &b) && b.nFusion == 1 &&
         fabs(b.fusion[0].vxb_mps + 0.2) < 1e-6 && fabs(b.fusion[0].vzb_mps) < 1e-6 &&
         !wallReplayAdvance(r, 800, &b) && b.nFusion == 1 && b.fusion[0].vzb_mps > 0.015;
    wallReplayClose(r);
    if (!ok) fprintf(stderr, "IMU 采样时间判定或断帧投影不符\n");
    return ok;
}

static bool checkBatch(const wallReplayPoint_t *all, size_t total, size_t *offset,
                       const wallReplayPoint_t *batch, size_t count, double until)
{
    size_t first = *offset;
    while (*offset < total && all[*offset].t_ms <= until)
        ++*offset;
    return count == *offset - first &&
           (!count || (batch && memcmp(all + first, batch, count * sizeof(*batch)) == 0));
}

static bool checkReplay(wallReplay_t *r, const wallReplayPoint_t *collected, size_t nc,
                        const wallReplayPoint_t *fusion, size_t nf)
{
    const double end = wallReplayDurationMs(r);
    const double steps[] = {7.5, 25.0, 73.0, 12.5};
    size_t c = 0, f = 0, i = 0;
    double t = 0;
    wallReplayBatch_t batch;
    if (wallReplayAdvance(r, NAN, &batch) == 0 || wallReplayAdvance(r, -1, &batch) == 0)
        return false;
    for (;;)
    {
        /* 截止时刻应包含同时间戳的所有点；重复请求不得重发。 */
        if (wallReplayAdvance(r, t, &batch) != 0 ||
            !checkBatch(collected, nc, &c, batch.collected, batch.nCollected, t) ||
            !checkBatch(fusion, nf, &f, batch.fusion, batch.nFusion, t) ||
            wallReplayAdvance(r, t, &batch) != 0 || batch.nCollected || batch.nFusion)
        {
            fprintf(stderr, "增量回放在 %.3f ms 处不一致\n", t);
            return false;
        }
        if (t >= end)
            return c == nc && f == nf && (end == 0 || wallReplayAdvance(r, 0, &batch) != 0);
        t = fmin(end, t + steps[i++ % (sizeof(steps) / sizeof(steps[0]))]);
    }
}

int main(int argc, char **argv)
{
    if (!checkWheelReference() || !checkImuGap()) return 1;
    if (argc == 2 && strcmp(argv[1], "--gap") == 0)
    {
        puts("ok");
        return 0;
    }
    wallFusionConfig_t cfg;
    wallReplayPoint_t *collected, *fusion;
    size_t nc, nf;
    if (wallFusionConfigLoad(argc > 1 ? argv[1] : "config/wall_fusion.conf", &cfg) != WALL_FUSION_OK ||
        wallReplayRunConfig(&cfg, &collected, &nc, &fusion, &nf) != 0)
        return 1;
    wallReplay_t *r = wallReplayOpen(&cfg);
    bool ok = r && checkVelocityFrames(collected, nc, true) &&
              checkVelocityFrames(fusion, nf, false) && checkReplay(r, collected, nc, fusion, nf);
    wallReplayClose(r);
    free(collected);
    free(fusion);
    if (ok) puts("ok");
    return ok ? 0 : 1;
}
