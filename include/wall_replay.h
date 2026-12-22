/**
 * @file wall_replay.h
 * @brief 用采集的 IMU 与左右轮速回放墙面融合，输出墙面 XZ 轨迹
 *
 * 墙外正视墙面：+X 向右、+Y 向墙内、+Z 向上，Y 恒为零。
 */
#ifndef WALL_REPLAY_H
#define WALL_REPLAY_H

#include <stdbool.h>
#include <stddef.h>
#include "wall_fusion_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    double t_ms;
    double x_m; /* 墙面水平，向右为正 */
    double z_m; /* 墙面垂直，向上为正 */
    double vx_mps; /* 向右为正，速度不可用时为 NAN */
    double vz_mps; /* 向上为正，速度不可用时为 NAN */
    double vxb_mps; /* 同一参考点的载体系速度，沿车轮正滚方向为正 */
    double vzb_mps; /* 沿标注车头为正，与 NHC 的侧向正方向相反 */
} wallReplayPoint_t;

typedef struct wallReplay wallReplay_t;

typedef struct
{
    const wallReplayPoint_t *collected; /* 蓝线：独立互补姿态 + 轮速投影积分 */
    const wallReplayPoint_t *fusion;
    size_t nCollected;
    size_t nFusion;
} wallReplayBatch_t;

/// 仅读取采集记录和初始化状态；对准、融合和出点均由 wallReplayAdvance 驱动。
wallReplay_t *wallReplayOpen(const wallFusionConfig_t *cfg);
void wallReplayClose(wallReplay_t *r);
double wallReplayDurationMs(const wallReplay_t *r);
bool wallReplayHasWheels(const wallReplay_t *r);
bool wallReplayHasReferenceSpeed(const wallReplay_t *r);

/**
 * @brief 按相对记录时间推进至 untilMs（含），返回新增点。首次从 0 开始，截止时刻不得倒退。
 * 数据由回放实例持有，有效至下一次推进或关闭；空批次不是错误。成功返回 0，失败返回 -1。
 */
int wallReplayAdvance(wallReplay_t *r, double untilMs, wallReplayBatch_t *out);

/**
 * @brief 使用配置中的目录、杆臂和 NHC 参数，回放 imu_udp.csv 与 wall_odom.csv。
 *
 * collected 是蓝线，从原点按轮速时间戳积分。姿态由向内轴陀螺和加计重力角互补得到，
 * 双轮均速 v 投影为 (v cosθ, −v sinθ)，载体系为 (v, 0)，是无侧滑参考，非真值。
 * 初次锁定重力前位置保持在原点，速度为 NAN。不使用日志中的位姿和合成速度。
 * fusion 是红线，位置和速度均从 IMU 原点补到车体中心。leverImuToBodyM 是右、前、顶，米。
 * 红线出点之前先做初始对准：航向来自加速度计，车体中心从原点起，IMU 初值由这根杆臂反算。
 * 无有效轮速时仅检查 IMU 全程判静；通过则 collected 为空，fusion 为静止参考点，非定位结果。
 * 调用方负责 free。
 */
int wallReplayRunConfig(const wallFusionConfig_t *cfg, wallReplayPoint_t **collected, size_t *nCollected,
                        wallReplayPoint_t **fusion, size_t *nFusion);

/// 兼容只传目录与杆臂的调用，使用 NHC 默认值。
int wallReplayRun(const char *trajectoryDir, const float leverImuToBodyM[3],
                  wallReplayPoint_t **collected, size_t *nCollected,
                  wallReplayPoint_t **fusion, size_t *nFusion);

#ifdef __cplusplus
}
#endif

#endif /* WALL_REPLAY_H */
