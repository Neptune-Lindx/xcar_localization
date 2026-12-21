/**
 * @file wall_replay.h
 * @brief 用采集的 IMU 与左右轮速回放墙面融合，并变到墙外/右/上
 *
 * 融合内部是墙面切平面 x、y、θ。对外画图与固件相同：水平 wall_x，垂直 wall_y。
 */
#ifndef WALL_REPLAY_H
#define WALL_REPLAY_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    double t_ms;
    double x_m; /* 画面水平：固件 wall_x_m */
    double y_m; /* 画面垂直：固件 wall_y_m */
} wallReplayPoint_t;

/**
 * @brief 读目录里的 imu_udp.csv 与 wall_odom.csv，积分融合轨迹。
 *
 * collected 是采集位姿，水平 wall_x_m、垂直 wall_y_m。整条减去第一点，起点为 0。
 * fusion 是红线，位置已从 IMU 原点补到车体中心。leverImuToBodyM 是右、前、顶，米。
 * 出点之前先做初始对准：航向来自加速度计，车体中心从原点起，IMU 初值由这根杆臂反算。
 * 无有效轮速时仅检查 IMU 全程判静；通过则 collected 为空，fusion 为静止参考点，非定位结果。
 * 调用方负责 free。
 */
int wallReplayRun(const char *trajectoryDir, const float leverImuToBodyM[3],
                  wallReplayPoint_t **collected, size_t *nCollected,
                  wallReplayPoint_t **fusion, size_t *nFusion);

#ifdef __cplusplus
}
#endif

#endif /* WALL_REPLAY_H */
