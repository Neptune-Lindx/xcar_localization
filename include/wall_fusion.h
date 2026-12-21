/**
 * @file wall_fusion.h
 * @brief 墙面切平面上的 IMU 与左右差速轮融合（纯计算，无 IO）
 *
 * 名义状态在墙切平面上积分。误差状态 10 维，来自定位 v2 的 20 维。
 * 左右轮速和侧向非完整约束是观测，重力航向是观测。
 * 静止时仅做零速更新，轮速用 IGG3。流程见 man/wall-2d-fusion.md。
 */
#ifndef WALL_FUSION_H
#define WALL_FUSION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_FUSION_OK            (0)
#define WALL_FUSION_EINVAL        (-4)
#define WALL_FUSION_UNAVAILABLE   (-11)

/// 标准重力，m/s²
#define WALL_FUSION_G_MPS2        (9.80665f)
/// C610 转子每圈计数
#define WALL_FUSION_ROTOR_COUNTS  (8192)
/// 比力低通时间常数，s。只用于重力航向观测
#define WALL_FUSION_ACC_LP_TAU_S  (0.3f)
/// 误差状态维数：δθ、δv_x、δv_y、δx、δy、δb_a右、δb_a前、δb_g顶、δs_L、δs_R
#define WALL_FUSION_NX            (10)
/// 协方差初值的标准差。航向约 5°，速度 0.5 m/s，位置 1 m
#define WALL_FUSION_P0_YAW_RAD    (0.08726646f)
#define WALL_FUSION_P0_V_MPS      (0.5f)
#define WALL_FUSION_P0_P_M        (1.0f)
#define WALL_FUSION_P0_BA_MPS2    (0.2f)
#define WALL_FUSION_P0_BG_RADPS   (0.05f)
#define WALL_FUSION_P0_SCALE      (0.05f)
/// 过程噪声。IMU5134 的起步值，不是定位 v2 里 FOG 的数。test-skill 用 -D 覆盖。
#ifndef WALL_FUSION_GYRO_ARW
#define WALL_FUSION_GYRO_ARW      (2.0e-4f)
#endif
#ifndef WALL_FUSION_ACC_NOISE_MPS2
#define WALL_FUSION_ACC_NOISE_MPS2 (0.05f)
#endif
#ifndef WALL_FUSION_BA_RW
#define WALL_FUSION_BA_RW         (1.0e-3f)
#endif
#ifndef WALL_FUSION_BG_RW
#define WALL_FUSION_BG_RW         (1.0e-4f)
#endif
#ifndef WALL_FUSION_SCALE_PSD
#define WALL_FUSION_SCALE_PSD     (1.0e-8f)
#endif
#ifndef WALL_FUSION_WHEEL_YAW_NOISE_RADPS
#define WALL_FUSION_WHEEL_YAW_NOISE_RADPS (0.05f)
#endif
/// 观测标准差
#ifndef WALL_FUSION_R_WHEEL_MPS
#define WALL_FUSION_R_WHEEL_MPS   (0.05f)
#endif
/// 左右轮速观测的采样率，Hz。名义预测不降到这个频率
#ifndef WALL_FUSION_WHEEL_HZ
#define WALL_FUSION_WHEEL_HZ      (10.0f)
#endif
/// 侧向非完整性约束的采样率，Hz
#ifndef WALL_FUSION_NHC_HZ
#define WALL_FUSION_NHC_HZ        (10.0f)
#endif
/// 轮速 IGG3。与定位 v2 的 wheel_igg3_k0、wheel_igg3_k1 相同，λ 乘在该轮的 R 上
#define WALL_FUSION_IGG3_K0       (5.0)
#define WALL_FUSION_IGG3_K1       (15.0)
/// 静止检测窗口、里程计窗口和 GLRT 阈值，对应 ins-zv_ws、ins-zv_odt、ins-zv_siga、ins-zv_sigg、ins-zv_gamma1
#define WALL_FUSION_ZV_WS         (5)
#define WALL_FUSION_ZV_ODT_S      (0.1f)
#define WALL_FUSION_ZV_SIG_A      (0.05)
#define WALL_FUSION_ZV_SIG_G      (0.00174532925199433)
/// 未锁定墙面重力时，持续超限才退出已确认的静止状态。
#define WALL_FUSION_ZV_RELEASE_S  (0.12f)
#define WALL_FUSION_ZV_GAMMA      (50.0)
/// 重力锁定时的静止保持门槛，航向轴 0.7°/s、三轴合量 4.2°/s。
#define WALL_FUSION_HOLD_YAW_RADPS  (0.012217305f)
#define WALL_FUSION_HOLD_GYRO_RADPS (0.073303829f)
#define WALL_FUSION_HOLD_ACC_MPS2   (0.16f)
/// IMU 判静时的平面速度上限。双轮连续零位移不受此限。
#ifndef WALL_FUSION_ZVU_MAX_MPS
#define WALL_FUSION_ZVU_MAX_MPS   (0.05f)
#endif
#ifndef WALL_FUSION_R_ZVU_MPS
#define WALL_FUSION_R_ZVU_MPS     (0.05f)
#endif
/// 标度拉回 0 的标准差。墙面速度几乎只由轮速写成，标度和速度不能分开
#ifndef WALL_FUSION_R_SCALE
#define WALL_FUSION_R_SCALE       (0.02f)
#endif
#ifndef WALL_FUSION_R_NHC_MPS
#define WALL_FUSION_R_NHC_MPS     (0.02f)
#endif
#ifndef WALL_FUSION_R_YAW_RAD
#define WALL_FUSION_R_YAW_RAD     (0.02f)
#endif
/// 单拍输出轴转角上限，rad；超过则本拍不积分
#define WALL_FUSION_ANGLE_JUMP_RAD (2.0f)
/// 步长上限，s
#define WALL_FUSION_DT_MAX_S      (0.10f)
/// 复位时输出轴转速绝对值上限
#define WALL_FUSION_STOPPED_RPM   (2.0f)
/// 墙内比力模长相对 g 的锁定窗
#define WALL_FUSION_ACC_MIN_G     (0.7f)
#define WALL_FUSION_ACC_MAX_G     (1.3f)

/// 快照是 imuFrdToRfu：X 车右、Y 车底、Z 车头。与 device_xcar 现行 wall_odom 相同。
/// 右 = +[0]，前 = +[2]，航向轴 = −[1]（车底）。dθ = −ω_航向轴 Δt = +ω_车底 Δt。
#define WALL_FUSION_IDX_RIGHT     (0)
#define WALL_FUSION_IDX_FORWARD   (2)
#define WALL_FUSION_IDX_UP        (1)
#define WALL_FUSION_SIGN_RIGHT    (1)
#define WALL_FUSION_SIGN_FORWARD  (1)
#define WALL_FUSION_SIGN_UP       (-1)

/**
 * @brief 一拍输入。快照轴是 AHRS 体轴，不是模块原始轴。
 */
typedef struct
{
    float dtS;
    float trackWidthM;
    float wheelRadiusM;
    float gearRatio;
    float leftC610Sign;
    float rightC610Sign;
    bool leftAngleValid;
    bool rightAngleValid;
    int32_t leftRotorCounts;
    int32_t rightRotorCounts;
    bool leftRpmValid;
    bool rightRpmValid;
    float leftOutputRpm;
    float rightOutputRpm;
    bool imuValid;
    float accMps2[3];
    float gyroRads[3];
} wallFusionInput_t;

/**
 * @brief 对外位姿。x、y 为米，yaw 为弧度。
 */
typedef struct
{
    float xM;
    float yM;
    float yawRad;
    float vMps;
    float vRightMps;
    float omegaRads;
    float dthetaResidRads;
    bool originSet;
    bool gravityLock;
    bool valid;
    uint32_t originId;
    uint32_t seq;
} wallFusionOutput_t;

/**
 * @brief 拍间记忆。名义速度在墙面坐标。误差协方差在闭环后属于清零后的误差。
 */
typedef struct
{
    wallFusionOutput_t out;
    bool haveAngle;
    int32_t lastLeftCounts;
    int32_t lastRightCounts;
    float accLpRight;
    float accLpForward;
    bool haveAccLp;
    float nomVx;
    float nomVy;
    float baRight;
    float baForward;
    float bgUp;
    float scaleLeft;
    float scaleRight;
    float sinceWheelS;
    float sinceNhcS;
    float zvAcc[WALL_FUSION_ZV_WS][3];
    float zvGyro[WALL_FUSION_ZV_WS][3];
    int zvFill;
    int zvPos;
    float odoDtS;
    float imuMotionS;
    bool stationary;  // 本拍锁定位姿，仅做零速更新
    bool aligned;
    double p[WALL_FUSION_NX][WALL_FUSION_NX];
} wallFusionState_t;

/**
 * @brief 清零状态。x、y、θ 都从 0 起，原点序号为 0。对准前不要把这个位姿当车体中心。
 */
int wallFusionInit(wallFusionState_t *s);

/**
 * @brief 初始对准。航向取 θ=atan2(−a_右, a_前)。朝上为 0，从墙外看顺时针为正。
 *
 * 车体中心放在墙切平面原点。IMU 位置由 leverImuToBodyM（右、前、顶，米，从 IMU 指向车体中心）反算。
 * 顶轴杆臂不进切平面。重力未锁定时返回 UNAVAILABLE，不改状态。对准成功后再次调用保持原结果。
 */
int wallFusionAlign(wallFusionState_t *s, const float accMps2[3], const float leverImuToBodyM[3]);

/**
 * @brief 快照映到车辆右、前、航向轴。out[0]=右，out[1]=前，out[2]=−车底。
 */
int wallFusionMapBody(const float in3[3], float outRfu[3]);

/**
 * @brief 由墙内两轴比力求重力锁和 θ。θ=atan2(−a_右, a_前)，朝上为 0。
 */
int wallFusionGravityFromAcc(float accRight, float accForward, bool *lock, float *yawRad);

/**
 * @brief 转子计数差换成车辆域轮缘弧长，米。σ 只能是 ±1。
 */
int wallFusionDsFromRotorDelta(int32_t dCounts, float gearRatio, float c610Sign,
                               float radiusM, float *dsM);

/**
 * @brief 车体前向路程投到墙面。侧向路程按 0 代入，只描述投影，滤波里的侧向约束是观测。
 *
 * 车头 yawRad 时，前向是 (cos, sin)，右侧是 (−sin, cos)。倒车时 dsForward 为负。
 */
int wallFusionLateralNhc(float dsForward, float yawRad, float *dxM, float *dyM);

/**
 * @brief 推进一拍。Δt ≤ 0 时只锁存两侧计数，不改名义状态。
 */
int wallFusionStep(wallFusionState_t *s, const wallFusionInput_t *in);

/**
 * @brief 把 x、y 清零，θ 保持。失败时 reason 可为 NULL。
 */
int wallFusionResetOrigin(wallFusionState_t *s, const wallFusionInput_t *in,
                          const char **reason);

#ifdef __cplusplus
}
#endif

#endif /* WALL_FUSION_H */
