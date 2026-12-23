/**
 * @file wall_fusion.h
 * @brief 墙面切平面上的 IMU 与左右差速轮融合（纯计算，无 IO）
 *
 * 名义状态在墙切平面上积分。误差状态 10 维，来自定位 v2 的 20 维。
 * 左右轮速和侧向非完整约束是观测，重力航向是观测。
 * 静止时仅做零速更新，轮速用 IGG3，侧向约束超限直接剔除。流程见 man/wall-2d-fusion.md。
 */
#ifndef WALL_FUSION_H
#define WALL_FUSION_H

#include <stdbool.h>
#include <stddef.h>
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
/// 误差状态维数：δθ、δv_x、δv_z、δx、δz、δb_a右、δb_a前、δb_g内、δs_L、δs_R
#define WALL_FUSION_NX            (10)
/// 协方差初值的标准差。航向约 5°，速度 0.5 m/s，位置 1 m
#define WALL_FUSION_P0_YAW_RAD    (0.08726646f)
#define WALL_FUSION_P0_V_MPS      (0.5f)
#define WALL_FUSION_P0_P_M        (1.0f)
#define WALL_FUSION_P0_BA_MPS2    (0.2f)
/// 10 Hz 倾角修正下，过大的陀螺零偏初始标准差会使起步轮速更新连续触发零偏保护。
#define WALL_FUSION_P0_BG_RADPS   (0.005f)
#define WALL_FUSION_P0_SCALE      (0.05f)
/// IMU 零偏保护：候选偏置的绝对上限，以及各标量观测允许的单次修正范围。
/// 加计 Xb、Zb 分轴检查，陀螺只估计绕 +Yb 的零偏。
#ifndef WALL_FUSION_BA_MAX_MPS2
#define WALL_FUSION_BA_MAX_MPS2       (0.25f)
#endif
#ifndef WALL_FUSION_BG_MAX_RADPS
#define WALL_FUSION_BG_MAX_RADPS      (0.055f)
#endif
#ifndef WALL_FUSION_BIAS_GATE_SIGMA
#define WALL_FUSION_BIAS_GATE_SIGMA   (5.0)
#endif
#ifndef WALL_FUSION_BA_STEP_MIN_MPS2
#define WALL_FUSION_BA_STEP_MIN_MPS2  (0.005)
#endif
#ifndef WALL_FUSION_BA_STEP_MAX_MPS2
#define WALL_FUSION_BA_STEP_MAX_MPS2  (0.08)
#endif
#ifndef WALL_FUSION_BG_STEP_MIN_RADPS
#define WALL_FUSION_BG_STEP_MIN_RADPS (0.0002)
#endif
#ifndef WALL_FUSION_BG_STEP_MAX_RADPS
#define WALL_FUSION_BG_STEP_MAX_RADPS (0.006)
#endif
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
/// 加速度计倾角的卡尔曼修正频率，Hz。使用到期拍的原始比力，重力锁定逐拍判断。
#ifndef WALL_FUSION_GRAVITY_HZ
#define WALL_FUSION_GRAVITY_HZ    (10.0f)
#endif
/// 倾角观测允许的原始三轴比力模长上限，m/s²（含重力）。
#define WALL_FUSION_TILT_ACC_MAX_MPS2 (12.0f)
/// 轮速 IGG3 的兼容默认值；可通过实例的 wheelIgg3K0、wheelIgg3K1 覆盖。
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
#define WALL_FUSION_R_NHC_MPS     (0.0196f)
#endif
/// NHC 侧速方差下限，单位 (m/s)²。只用于检验，不修改 P 或名义观测噪声。
#ifndef WALL_FUSION_NHC_VAR_MIN
#define WALL_FUSION_NHC_VAR_MIN   (0.022 * 0.022)
#endif
/// 先验侧速标准化残差绝对值 u 超过门限时，触发拍即剔除 NHC 并暂停。
#ifndef WALL_FUSION_NHC_REJECT_U
#define WALL_FUSION_NHC_REJECT_U  (5.0)
#endif
/// 退出侧滑单独判定，使用标准化残差绝对值 u（不是 u²）。
#ifndef WALL_FUSION_NHC_RECOVERY_U
#define WALL_FUSION_NHC_RECOVERY_U (4.25)
#endif
/// 连续合格的最短时长（秒），达标后仍需等到 NHC 到期拍。
#ifndef WALL_FUSION_NHC_RECOVERY_S
#define WALL_FUSION_NHC_RECOVERY_S (0.53)
#endif
/// 侧滑首次超限时回退重算的时间，秒。0 关闭回退。
#ifndef WALL_FUSION_NHC_ROLLBACK_S
#define WALL_FUSION_NHC_ROLLBACK_S (0.3)
#endif
#ifndef WALL_FUSION_R_YAW_RAD
#define WALL_FUSION_R_YAW_RAD     (0.02f)
#endif
/// 单拍输出轴转角上限，rad；超过则本拍不积分
#define WALL_FUSION_ANGLE_JUMP_RAD (2.0f)
/// 超过此采样间隔不再做 IMU 预测，改用轮速和加速度倾角推算。
#define WALL_FUSION_DT_MAX_US     (100000)
#define WALL_FUSION_DT_MAX_S      (WALL_FUSION_DT_MAX_US / 1000000.0f)
/// 断帧后连续无冲击的采样时长和墙内比力模长容差，独立于 NHC。
#define WALL_FUSION_IMU_RECOVERY_S         (0.20f)
#define WALL_FUSION_IMU_RECOVERY_ACC_MPS2  (2.0f)
/// 复位时输出轴转速绝对值上限
#define WALL_FUSION_STOPPED_RPM   (2.0f)
/// 墙内比力模长相对 g 的锁定窗
#define WALL_FUSION_ACC_MIN_G     (0.7f)
#define WALL_FUSION_ACC_MAX_G     (1.3f)

/// 快照 / 车体系 (Xb,Yb,Zb) = (车右、车底朝墙内、标注车头)。
/// 实测轮子正滚沿 +Xb，角速度绕 +Yb 从墙外看顺时针为正。
#define WALL_FUSION_IDX_RIGHT     (0)
#define WALL_FUSION_IDX_IN        (1)
#define WALL_FUSION_IDX_FORWARD   (2)
#define WALL_FUSION_SIGN_RIGHT    (1)
#define WALL_FUSION_SIGN_IN       (1)
#define WALL_FUSION_SIGN_FORWARD  (1)

/**
 * @brief 一拍输入。使用 AHRS 快照。左、右按面向正滚方向定义，左轮更快时顺时针转。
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
    bool imuGap;  ///< 已确认的长断帧内按轮速分段，子步即使短于 100 ms 也只做轮速投影。
} wallFusionInput_t;

/**
 * @brief IMU 墙面位置（米）。+X 向右、+Y 朝墙内、+Z 向上。二维模型中 Y 恒为 0。
 */
typedef struct
{
    float xM;
    float yM;
    float zM;
    float yawRad;      ///< Zb 相对墙面 +Z 绕 +Y 的角度，顺时针为正，单位 rad
    float vMps;        ///< 轮子正滚方向 +Xb 速度
    float vRightMps;   ///< 相对正滚方向的右侧速度，沿 −Zb
    float omegaRads;   ///< 绕墙面 +Y，顺时针为正，单位 rad/s
    float dthetaResidRads;
    bool originSet;
    bool gravityLock;
    bool valid;
    uint32_t originId;
    uint32_t seq;
} wallFusionOutput_t;

/// 侧向非完整约束参数。每个融合实例独立保存，不依赖文件或全局可变状态。
typedef struct
{
    double rejectU;    ///< 超过此标准化残差时剔除
    double recoveryU;  ///< 连续低于此标准化残差才恢复
    double recoveryS;  ///< 连续合格时长，s
    double varMin;     ///< 检验方差下限，(m/s)²
    float stdMps;      ///< 零侧速观测标准差，m/s
    double rollbackS;  ///< 检测到侧滑后撤销窗口内的 NHC，s
} wallFusionNhc_t;

typedef struct
{
    float stableS;
    float accToleranceMps2;
} wallFusionGapParams_t;

/**
 * @brief 拍间记忆。名义速度在 XZ 墙面，法向速度恒为零。误差协方差在闭环后属于清零后的误差。
 */
typedef struct
{
    wallFusionOutput_t out;
    bool haveAngle;
    int32_t lastLeftCounts;
    int32_t lastRightCounts;
    float gravityRight;    ///< 断帧前最近一次满足重力模长窗的原始墙内比力，不取滤波航向
    float gravityForward;
    float nomVx;
    float nomVz;
    float baRight;
    float baForward;
    float bgIn;
    float scaleLeft;
    float scaleRight;
    float sinceWheelS;
    float sinceNhcS;
    float sinceGravityS;
    double wheelIgg3K0, wheelIgg3K1;  ///< 左右轮分别检验，共用无量纲门限 0 < k0 < k1
    uint32_t wheelIgg3Downweighted;  ///< 成功软降权的轮速更新拍数，两轮同拍只计一次
    float tiltAccMaxMps2;
    uint32_t tiltAccRejected;  ///< 到期时因原始三轴模长超限跳过的倾角修正次数
    bool nhcSuspended;
    bool nhcWindowStarted;
    double nhcStableS;  ///< 从首次合格残差起算的连续有效时间
    /// 每个 NHC 周期只记录一个结果。静止和冻结期间不计数。
    uint32_t nhcAccepted;
    uint32_t nhcDownweighted;  ///< 兼容原接口，硬剔除模式下始终为 0。
    uint32_t nhcRejected;
    uint32_t nhcHeld;
    uint32_t nhcRecovered;
    uint32_t nhcRollbacks;  ///< 触发时实际执行的回退次数
    uint32_t nhcUndone;     ///< 累计撤销的已接受 NHC 次数
    /// 零偏保护拒绝的标量更新总数。两类传感器同时超限时，总数只加一次。
    uint32_t biasRejected;
    uint32_t biasAccelRejected;
    uint32_t biasGyroRejected;
    float zvAcc[WALL_FUSION_ZV_WS][3];
    float zvGyro[WALL_FUSION_ZV_WS][3];
    int zvFill;
    int zvPos;
    float odoDtS;
    float imuMotionS;
    bool stationary;  // 本拍锁定位姿，仅做零速更新
    bool aligned;
    double p[WALL_FUSION_NX][WALL_FUSION_NX];
    wallFusionNhc_t nhc;
    wallFusionGapParams_t gapParams;
    bool imuRecovering;   ///< 断帧后仍靠轮速推算，直到连续无冲击
    float gapTiltRad;     ///< 锁存断帧前的加速度倾角，恢复期不跟随冲击
    bool gapStableStarted;
    double gapStableS;
    double gapAccRightSum, gapAccForwardSum; ///< 仅检验断帧恢复窗口的方向稳定性，不用于倾角观测
} wallFusionState_t;

/**
 * @brief 固定时滞的锚点和环形输入队列。anchor 是队首输入之前的完整滤波状态。
 * 每个实例独占 samples，调用方提供可覆盖回退窗口的存储，其余成员初始化为零。
 */
typedef struct
{
    wallFusionInput_t *samples;
    size_t capacity;
    size_t head;
    size_t count;
    double spanS;
    wallFusionState_t anchor;
} wallFusionBuffer_t;

/// 旧配置缺少的 NHC 参数与直接调用 wallFusionInit 时使用相同的默认值。
wallFusionNhc_t wallFusionNhcDefaults(void);

/**
 * @brief 清零状态。x、z、θ 都从 0 起，原点序号为 0。对准前不要把这个位姿当车体中心。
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
 * @brief 快照映到车体 Xb、Yb、Zb（右、墙内、标注车头）。
 */
int wallFusionMapBody(const float in3[3], float outBody[3]);

/**
 * @brief 由墙内两轴比力求重力锁和 θ。θ=atan2(−a_右, a_前)，朝上为 0。
 */
int wallFusionGravityFromAcc(float accRight, float accForward, bool *lock, float *yawRad);

/**
 * @brief 转子计数差换成车辆域轮缘弧长，米。σ 只能是 ±1。
 */
int wallFusionDsFromRotorDelta(int32_t dCounts, float gearRatio, float c610Sign,
                               float radiusM, float *dsM);

/// 绕 +Y 旋转：将车体 Xb、Zb 分量投到墙面 X、Z。法向不参与。
void wallFusionRotateXZ(float yawRad, float bodyX, float bodyZ, float *wallX, float *wallZ);

/// 正滚路程沿 +Xb 投到墙面 (cosθ, −sinθ)，倒车为负。滤波中的侧向约束仍是观测。
int wallFusionLateralNhc(float dsForward, float yawRad, float *dxM, float *dzM);

/**
 * @brief 不带历史的单步接口。Δt ≤ 0 时只锁存两侧计数，不改名义状态。
 * Δt > 100 ms 或 imuGap 时用双轮均速和最近有效加速度倾角投影；
 * IMU 连续稳定满窗后重置速度和对应协方差，下一步才恢复惯性预测。
 */
int wallFusionStep(wallFusionState_t *s, const wallFusionInput_t *in);

/// 带侧滑回退的单步接口。窗口非零时须提供缓冲区，空间不足返回 WALL_FUSION_UNAVAILABLE。
int wallFusionStepBuffered(wallFusionState_t *s, const wallFusionInput_t *in, wallFusionBuffer_t *buffer);

/**
 * @brief 把 X、Z 和墙面速度清零，θ 保持。失败时 reason 可为 NULL。
 */
int wallFusionResetOrigin(wallFusionState_t *s, const wallFusionInput_t *in,
                          const char **reason);

#ifdef __cplusplus
}
#endif

#endif /* WALL_FUSION_H */
