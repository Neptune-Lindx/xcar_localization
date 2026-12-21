/**
 * @file wall_fusion_config.h
 * @brief 读取墙面融合配置：IMU 到前后轮和车体中心的杆臂，以及参考轨迹路径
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
} wallFusionConfig_t;

/**
 * @brief 从文本配置读入。缺键、重复键或杆臂不是一个有限数时返回 WALL_FUSION_EINVAL。
 */
int wallFusionConfigLoad(const char *path, wallFusionConfig_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* WALL_FUSION_CONFIG_H */
