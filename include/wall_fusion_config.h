/**
 * @file wall_fusion_config.h
 * @brief 读取墙面融合配置：杆臂、倾角、侧向 NHC、断帧恢复和参考轨迹路径
 */
#ifndef WALL_FUSION_CONFIG_H
#define WALL_FUSION_CONFIG_H

#include "wall_fusion.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_FUSION_CONFIG_PATH_MAX (1024)

/**
 * @brief 杆臂是车辆轴右、前、顶，米。轮臂从 IMU 指向轮心，车体臂从 IMU 指向车体中心。
 */
typedef struct
{
    float leverImuToFrontM[3];
    float leverImuToRearM[3];
    float leverImuToBodyM[3];
    char referenceTrajectory[WALL_FUSION_CONFIG_PATH_MAX];
    wallFusionNhc_t nhc;
    wallFusionGapParams_t gapParams;
    float tiltAccMaxMps2;
    double wheelIgg3K0, wheelIgg3K1;
} wallFusionConfig_t;

/**
 * @brief 杆臂、轨迹路径必填。轮速 IGG3、倾角、NHC 和断帧恢复参数可逐项省略。
 *        轮速门限须满足 0 < k0 < k1。其余可选参数须为有限正数，仅 nhc_rollback_s
 *        可为 0（关闭回退）。拒绝重复或未知键。
 */
int wallFusionConfigLoad(const char *path, wallFusionConfig_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* WALL_FUSION_CONFIG_H */
