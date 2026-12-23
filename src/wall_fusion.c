/**
 * @file wall_fusion.c
 * @brief 墙面二维 IMU 与左右轮速的 10 维误差状态滤波
 */
#include "wall_fusion.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI (3.14159265358979323846)
#endif

#define WALL_FUSION_TWO_PI (2.0 * M_PI)

enum
{
    IX_YAW = 0,
    IX_VX = 1,
    IX_VZ = 2,
    IX_X = 3,
    IX_Z = 4,
    IX_BAR = 5,
    IX_BAF = 6,
    IX_BG = 7,
    IX_SL = 8,
    IX_SR = 9
};

static float wrapPi(float a)
{
    float x = a;

    while (x > (float)M_PI)
    {
        x -= (float)WALL_FUSION_TWO_PI;
    }
    while (x <= -(float)M_PI)
    {
        x += (float)WALL_FUSION_TWO_PI;
    }
    return x;
}

static bool finite3(const float v[3])
{
    return isfinite((double)v[0]) && isfinite((double)v[1]) && isfinite((double)v[2]);
}

static bool geometryOk(float trackWidthM, float wheelRadiusM)
{
    if (!isfinite((double)trackWidthM) || !isfinite((double)wheelRadiusM))
    {
        return false;
    }
    return (trackWidthM > 0.0f) && (wheelRadiusM > 0.0f);
}

static bool rpmPairOk(const wallFusionInput_t *in)
{
    return in->leftRpmValid && in->rightRpmValid &&
           isfinite((double)in->leftOutputRpm) && isfinite((double)in->rightOutputRpm);
}

static void resetObservationTimers(wallFusionState_t *s)
{
    s->sinceWheelS = s->sinceNhcS = s->sinceGravityS = 0.0f;
}

/* 保留不等步长跨过周期边界的余量。到期即消耗本周期，不因观测被拒而重试。 */
static bool consumePeriod(float *elapsedS, float hz)
{
    const float periodS = 1.0f / hz;
    if (*elapsedS + 1.0e-4f < periodS)
        return false;
    *elapsedS = fmaxf(*elapsedS - periodS, 0.0f);
    return true;
}

static void clearNhcWindow(wallFusionState_t *s)
{
    s->nhcWindowStarted = false;
    s->nhcStableS = 0.0;
}

static void clearGapWindow(wallFusionState_t *s)
{
    s->gapStableStarted = false;
    s->gapStableS = 0.0;
    s->gapAccRightSum = s->gapAccForwardSum = 0.0;
}

static void freezeOutput(wallFusionState_t *s)
{
    clearNhcWindow(s);
    clearGapWindow(s);
    s->out.valid = false;
    s->out.vMps = 0.0f;
    s->out.vRightMps = 0.0f;
    s->out.omegaRads = 0.0f;
    s->out.dthetaResidRads = 0.0f;
}

static void setP0(wallFusionState_t *s)
{
    memset(s->p, 0, sizeof(s->p));
    s->p[IX_YAW][IX_YAW] = (double)WALL_FUSION_P0_YAW_RAD * (double)WALL_FUSION_P0_YAW_RAD;
    s->p[IX_VX][IX_VX] = (double)WALL_FUSION_P0_V_MPS * (double)WALL_FUSION_P0_V_MPS;
    s->p[IX_VZ][IX_VZ] = (double)WALL_FUSION_P0_V_MPS * (double)WALL_FUSION_P0_V_MPS;
    s->p[IX_X][IX_X] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_Z][IX_Z] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_BAR][IX_BAR] = (double)WALL_FUSION_P0_BA_MPS2 * (double)WALL_FUSION_P0_BA_MPS2;
    s->p[IX_BAF][IX_BAF] = (double)WALL_FUSION_P0_BA_MPS2 * (double)WALL_FUSION_P0_BA_MPS2;
    s->p[IX_BG][IX_BG] = (double)WALL_FUSION_P0_BG_RADPS * (double)WALL_FUSION_P0_BG_RADPS;
    s->p[IX_SL][IX_SL] = (double)WALL_FUSION_P0_SCALE * (double)WALL_FUSION_P0_SCALE;
    s->p[IX_SR][IX_SR] = (double)WALL_FUSION_P0_SCALE * (double)WALL_FUSION_P0_SCALE;
}

wallFusionNhc_t wallFusionNhcDefaults(void)
{
    return (wallFusionNhc_t){
        .rejectU = WALL_FUSION_NHC_REJECT_U,
        .recoveryU = WALL_FUSION_NHC_RECOVERY_U,
        .recoveryS = WALL_FUSION_NHC_RECOVERY_S,
        .varMin = WALL_FUSION_NHC_VAR_MIN,
        .stdMps = WALL_FUSION_R_NHC_MPS,
        .rollbackS = WALL_FUSION_NHC_ROLLBACK_S,
    };
}

int wallFusionInit(wallFusionState_t *s)
{
    if (s == NULL)
    {
        return WALL_FUSION_EINVAL;
    }
    memset(s, 0, sizeof(*s));
    s->nhc = wallFusionNhcDefaults();
    s->wheelIgg3K0 = WALL_FUSION_IGG3_K0;
    s->wheelIgg3K1 = WALL_FUSION_IGG3_K1;
    s->tiltAccMaxMps2 = WALL_FUSION_TILT_ACC_MAX_MPS2;
    s->gapParams.stableS = WALL_FUSION_IMU_RECOVERY_S;
    s->gapParams.accToleranceMps2 = WALL_FUSION_IMU_RECOVERY_ACC_MPS2;
    setP0(s);
    return WALL_FUSION_OK;
}

int wallFusionAlign(wallFusionState_t *s, const float accMps2[3], const float leverImuToBodyM[3])
{
    float body[3];
    bool lock = false;
    float yaw = 0.0f;

    if ((s == NULL) || (accMps2 == NULL) || (leverImuToBodyM == NULL))
    {
        return WALL_FUSION_EINVAL;
    }
    if (s->aligned)
    {
        return WALL_FUSION_OK;
    }
    for (int i = 0; i < 3; i++)
    {
        if (!isfinite((double)leverImuToBodyM[i]))
        {
            return WALL_FUSION_EINVAL;
        }
    }
    if (wallFusionMapBody(accMps2, body) != WALL_FUSION_OK)
    {
        return WALL_FUSION_EINVAL;
    }
    if (wallFusionGravityFromAcc(body[0], body[2], &lock, &yaw) != WALL_FUSION_OK)
    {
        return WALL_FUSION_EINVAL;
    }
    if (!lock)
    {
        return WALL_FUSION_UNAVAILABLE;
    }

    /* 车体中心放在原点，IMU 位置是旋转后杆臂的反向量。 */
    wallFusionRotateXZ(yaw, -leverImuToBodyM[0], -leverImuToBodyM[1], &s->out.xM, &s->out.zM);
    s->out.yM = 0.0f;
    s->out.yawRad = yaw;
    s->gravityRight = body[0];
    s->gravityForward = body[2];
    s->imuRecovering = false;
    resetObservationTimers(s);
    clearGapWindow(s);
    clearNhcWindow(s);
    s->nomVx = 0.0f;
    s->nomVz = 0.0f;
    s->out.vMps = 0.0f;
    s->out.vRightMps = 0.0f;
    s->out.gravityLock = true;
    s->out.originSet = true;
    s->out.valid = true;
    s->p[IX_YAW][IX_YAW] = (double)WALL_FUSION_R_YAW_RAD * (double)WALL_FUSION_R_YAW_RAD;
    s->aligned = true;
    return WALL_FUSION_OK;
}

int wallFusionMapBody(const float in3[3], float outBody[3])
{
    if ((in3 == NULL) || (outBody == NULL))
    {
        return WALL_FUSION_EINVAL;
    }

    outBody[0] = (float)WALL_FUSION_SIGN_RIGHT * in3[WALL_FUSION_IDX_RIGHT];
    outBody[1] = (float)WALL_FUSION_SIGN_IN * in3[WALL_FUSION_IDX_IN];
    outBody[2] = (float)WALL_FUSION_SIGN_FORWARD * in3[WALL_FUSION_IDX_FORWARD];
    return WALL_FUSION_OK;
}

static bool gravityUsable(float norm)
{
    return norm >= WALL_FUSION_ACC_MIN_G * WALL_FUSION_G_MPS2 &&
           norm <= WALL_FUSION_ACC_MAX_G * WALL_FUSION_G_MPS2;
}

int wallFusionGravityFromAcc(float accRight, float accForward, bool *lock, float *yawRad)
{
    if ((lock == NULL) || (yawRad == NULL))
    {
        return WALL_FUSION_EINVAL;
    }

    *lock = false;
    *yawRad = 0.0f;
    if (!isfinite((double)accRight) || !isfinite((double)accForward))
    {
        return WALL_FUSION_OK;
    }

    const float norm = sqrtf(accRight * accRight + accForward * accForward);
    if (!gravityUsable(norm))
    {
        return WALL_FUSION_OK;
    }

    /* 朝上为 0，顺时针朝右为 +π/2。与 wall_odom 的 atan2(−a_x, a_z) 相同。 */
    *yawRad = atan2f(-accRight / norm, accForward / norm);
    *lock = true;
    return WALL_FUSION_OK;
}

int wallFusionDsFromRotorDelta(int32_t dCounts, float gearRatio, float c610Sign,
                               float radiusM, float *dsM)
{
    double dRad;

    if (dsM == NULL)
    {
        return WALL_FUSION_EINVAL;
    }
    if (!isfinite((double)gearRatio) || !isfinite((double)c610Sign) ||
        !isfinite((double)radiusM) || (gearRatio <= 0.0f) || (radiusM <= 0.0f) ||
        ((c610Sign != 1.0f) && (c610Sign != -1.0f)))
    {
        return WALL_FUSION_EINVAL;
    }

    dRad = ((double)dCounts * (double)c610Sign / (double)WALL_FUSION_ROTOR_COUNTS) *
           WALL_FUSION_TWO_PI / (double)gearRatio;
    *dsM = (float)(dRad * (double)radiusM);
    return WALL_FUSION_OK;
}

static void rotateXZ(float c, float sn, float bodyX, float bodyZ, float *wallX, float *wallZ)
{
    *wallX = c * bodyX + sn * bodyZ;
    *wallZ = c * bodyZ - sn * bodyX;
}

void wallFusionRotateXZ(float yawRad, float bodyX, float bodyZ, float *wallX, float *wallZ)
{
    rotateXZ(cosf(yawRad), sinf(yawRad), bodyX, bodyZ, wallX, wallZ);
}

int wallFusionLateralNhc(float dsForward, float yawRad, float *dxM, float *dzM)
{
    if ((dxM == NULL) || (dzM == NULL) || !isfinite((double)dsForward) ||
        !isfinite((double)yawRad))
    {
        return WALL_FUSION_EINVAL;
    }

    wallFusionRotateXZ(yawRad, dsForward, 0.0f, dxM, dzM);
    return WALL_FUSION_OK;
}

static void symmetrizeP(double p[WALL_FUSION_NX][WALL_FUSION_NX])
{
    int i;
    int j;

    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = i + 1; j < WALL_FUSION_NX; j++)
        {
            double m = 0.5 * (p[i][j] + p[j][i]);
            p[i][j] = m;
            p[j][i] = m;
        }
    }
}

static void propagateP(double p[WALL_FUSION_NX][WALL_FUSION_NX], const double f[WALL_FUSION_NX][WALL_FUSION_NX],
                       const double qd[WALL_FUSION_NX], double dt)
{
    double phi[WALL_FUSION_NX][WALL_FUSION_NX];
    double mp[WALL_FUSION_NX][WALL_FUSION_NX];
    double pn[WALL_FUSION_NX][WALL_FUSION_NX];
    int i;
    int j;
    int k;

    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            phi[i][j] = f[i][j] * dt;
        }
        phi[i][i] += 1.0;
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            double sum = 0.0;
            for (k = 0; k < WALL_FUSION_NX; k++)
            {
                sum += phi[i][k] * p[k][j];
            }
            mp[i][j] = sum;
        }
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            double sum = 0.0;
            for (k = 0; k < WALL_FUSION_NX; k++)
            {
                sum += mp[i][k] * phi[j][k];
            }
            pn[i][j] = sum;
        }
        pn[i][i] += qd[i];
    }
    memcpy(p, pn, sizeof(pn));
    symmetrizeP(p);
}

static void inject(wallFusionState_t *s, const double dx[WALL_FUSION_NX])
{
    s->out.yawRad = wrapPi(s->out.yawRad + (float)dx[IX_YAW]);
    s->nomVx += (float)dx[IX_VX];
    s->nomVz += (float)dx[IX_VZ];
    s->out.xM += (float)dx[IX_X];
    s->out.zM += (float)dx[IX_Z];
    s->baRight += (float)dx[IX_BAR];
    s->baForward += (float)dx[IX_BAF];
    s->bgIn += (float)dx[IX_BG];
    s->scaleLeft += (float)dx[IX_SL];
    s->scaleRight += (float)dx[IX_SR];
    if (s->scaleLeft > 0.3f)
    {
        s->scaleLeft = 0.3f;
    }
    if (s->scaleLeft < -0.3f)
    {
        s->scaleLeft = -0.3f;
    }
    if (s->scaleRight > 0.3f)
    {
        s->scaleRight = 0.3f;
    }
    if (s->scaleRight < -0.3f)
    {
        s->scaleRight = -0.3f;
    }
}

static bool biasCorrectionOk(float prior, double delta, double gain, double sigmaInnov,
                             double maxBias, double minStep, double maxStep)
{
    /* Δb = Kb·ν，修正量的标准差是 |Kb|·√S。门限只依赖修正前的信息。 */
    const double adaptive = WALL_FUSION_BIAS_GATE_SIGMA * fabs(gain) * sigmaInnov;
    const double stepLimit = fmin(maxStep, fmax(minStep, adaptive));
    if (!isfinite(delta) || !isfinite(adaptive) || fabs(delta) > stepLimit)
    {
        return false;
    }
    /* 与 inject 的 float 累加精度保持一致。 */
    const float candidate = prior + (float)delta;
    return isfinite(candidate) && fabsf(candidate) <= maxBias;
}

/* 侧滑时只限制轮速及标度观测的修正量，保留惯导已经推算出的侧移和侧速。 */
static void limitSlipWheelGain(double k[WALL_FUSION_NX], float yawRad)
{
    /* 速度和位置在墙面 XZ 系，分别投影到当前车轮滚向 +Xb。 */
    const double ex = cos(yawRad);
    const double ez = -sin(yawRad);
    const double kv = ex * k[IX_VX] + ez * k[IX_VZ];
    const double kp = ex * k[IX_X] + ez * k[IX_Z];
    k[IX_VX] = ex * kv;
    k[IX_VZ] = ez * kv;
    k[IX_X] = ex * kp;
    k[IX_Z] = ez * kp;
    k[IX_YAW] = 0.0;  /* 不让轮速转动车体投影轴。 */
    k[IX_BAF] = 0.0;  /* 加计零偏已在载体系，Zb 就是侧向轴。 */
}

static bool kalmanScalar(wallFusionState_t *s, const double h[WALL_FUSION_NX], double innov, double r,
                         bool slipWheelUpdate)
{
    double ph[WALL_FUSION_NX];
    double k[WALL_FUSION_NX];
    double dx[WALL_FUSION_NX];
    double ikh[WALL_FUSION_NX][WALL_FUSION_NX];
    double mp[WALL_FUSION_NX][WALL_FUSION_NX];
    double pn[WALL_FUSION_NX][WALL_FUSION_NX];
    double sVar = r;
    int i;
    int j;
    int n;

    if (!isfinite(innov) || !isfinite(r) || (r <= 0.0))
    {
        return false;
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        double sum = 0.0;
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            sum += s->p[i][j] * h[j];
        }
        ph[i] = sum;
        sVar += h[i] * sum;
    }
    if (!isfinite(sVar) || (sVar < 1.0e-12))
    {
        return false;
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        /* 静止时锁定位姿，Joseph 更新使用相同的受限增益。 */
        k[i] = (s->stationary && (i == IX_X || i == IX_Z || i == IX_YAW)) ? 0.0 : ph[i] / sVar;
    }
    /* 先限制 K，使零偏保护、状态注入和 Joseph 协方差更新使用同一增益。 */
    if (slipWheelUpdate)
        limitSlipWheelGain(k, s->out.yawRad);
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        dx[i] = k[i] * innov;
    }
    /* 在写入 P 和名义状态之前统一判断，拒绝时保留本条观测前的完整先验。 */
    const double sigmaInnov = sqrt(sVar);
    const bool accelOk =
        biasCorrectionOk(s->baRight, dx[IX_BAR], k[IX_BAR], sigmaInnov, WALL_FUSION_BA_MAX_MPS2,
                         WALL_FUSION_BA_STEP_MIN_MPS2, WALL_FUSION_BA_STEP_MAX_MPS2) &&
        biasCorrectionOk(s->baForward, dx[IX_BAF], k[IX_BAF], sigmaInnov, WALL_FUSION_BA_MAX_MPS2,
                         WALL_FUSION_BA_STEP_MIN_MPS2, WALL_FUSION_BA_STEP_MAX_MPS2);
    const bool gyroOk =
        biasCorrectionOk(s->bgIn, dx[IX_BG], k[IX_BG], sigmaInnov, WALL_FUSION_BG_MAX_RADPS,
                         WALL_FUSION_BG_STEP_MIN_RADPS, WALL_FUSION_BG_STEP_MAX_RADPS);
    if (!accelOk || !gyroOk)
    {
        ++s->biasRejected;
        s->biasAccelRejected += !accelOk;
        s->biasGyroRejected += !gyroOk;
        return false;
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            ikh[i][j] = ((i == j) ? 1.0 : 0.0) - (k[i] * h[j]);
        }
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            double sum = 0.0;
            for (n = 0; n < WALL_FUSION_NX; n++)
            {
                sum += ikh[i][n] * s->p[n][j];
            }
            mp[i][j] = sum;
        }
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            double sum = 0.0;
            for (n = 0; n < WALL_FUSION_NX; n++)
            {
                sum += mp[i][n] * ikh[j][n];
            }
            pn[i][j] = sum + (k[i] * r * k[j]);
        }
    }
    memcpy(s->p, pn, sizeof(pn));
    symmetrizeP(s->p);
    inject(s, dx);
    return true;
}

static double hph(const wallFusionState_t *s, const double h[WALL_FUSION_NX])
{
    double quad = 0.0;
    int i;
    int j;

    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        double sum = 0.0;
        for (j = 0; j < WALL_FUSION_NX; j++)
        {
            sum += s->p[i][j] * h[j];
        }
        quad += h[i] * sum;
    }
    return quad;
}

/* 两轮共用更新前的 P，按各自的标准化新息计算方差。大残差近似剔除不算软降权。 */
static double robustWheelR(const wallFusionState_t *s, const double h[WALL_FUSION_NX],
                           double innov, double r, bool *downweighted)
{
    const double qii = hph(s, h) + r;
    *downweighted = false;
    if (!(qii > 1.0e-12))
        return r;
    const double u = fabs(innov) / sqrt(qii);
    const double k0 = s->wheelIgg3K0, k1 = s->wheelIgg3K1;
    if (u <= k0)
        return r;
    if (k1 - u < 1.0e-6)
        return r * 1.0e6;
    const double slope = (k1 - k0) / (k1 - u);
    *downweighted = true;
    return r * ((u / k0) * slope * slope);
}

static double norm3(const float v[3])
{
    return sqrt(((double)v[0] * (double)v[0]) + ((double)v[1] * (double)v[1]) +
                ((double)v[2] * (double)v[2]));
}

static void pushZv(wallFusionState_t *s, const float acc[3], const float gyro[3])
{
    int k;

    for (k = 0; k < 3; k++)
    {
        s->zvAcc[s->zvPos][k] = acc[k];
        s->zvGyro[s->zvPos][k] = gyro[k];
    }
    s->zvPos++;
    if (s->zvPos >= WALL_FUSION_ZV_WS)
    {
        s->zvPos = 0;
    }
    if (s->zvFill < WALL_FUSION_ZV_WS)
    {
        s->zvFill++;
    }
}

/// Skog GLRT。窗口内加计贴着重力方向、陀螺能量小，则 T 低于 gamma。
static int detstaticGlrt(const wallFusionState_t *s)
{
    double ym[3] = {0.0, 0.0, 0.0};
    double nym;
    double tStat = 0.0;
    double scale;
    int i;
    int k;

    if (s->zvFill < WALL_FUSION_ZV_WS)
    {
        return 0;
    }
    for (i = 0; i < WALL_FUSION_ZV_WS; i++)
    {
        for (k = 0; k < 3; k++)
        {
            ym[k] += (double)s->zvAcc[i][k];
        }
    }
    for (k = 0; k < 3; k++)
    {
        ym[k] /= (double)WALL_FUSION_ZV_WS;
    }
    nym = sqrt((ym[0] * ym[0]) + (ym[1] * ym[1]) + (ym[2] * ym[2]));
    if (nym < 1.0e-6)
    {
        return 0;
    }
    scale = (double)WALL_FUSION_G_MPS2 / nym;
    for (i = 0; i < WALL_FUSION_ZV_WS; i++)
    {
        double tmp[3];
        double gyroN = norm3(s->zvGyro[i]);
        double accN;
        for (k = 0; k < 3; k++)
        {
            tmp[k] = (double)s->zvAcc[i][k] - (scale * ym[k]);
        }
        accN = sqrt((tmp[0] * tmp[0]) + (tmp[1] * tmp[1]) + (tmp[2] * tmp[2]));
        tStat += (gyroN * gyroN) / (WALL_FUSION_ZV_SIG_G * WALL_FUSION_ZV_SIG_G);
        tStat += (accN * accN) / (WALL_FUSION_ZV_SIG_A * WALL_FUSION_ZV_SIG_A);
    }
    tStat /= (double)WALL_FUSION_ZV_WS;
    return tStat < WALL_FUSION_ZV_GAMMA;
}

static bool detectStop(wallFusionState_t *s, bool imuOk, const float acc[3],
                       const float gyro[3], float dt, bool wheelsStill)
{
    if (imuOk)
    {
        pushZv(s, acc, gyro);
    }
    else
    {
        s->zvFill = 0;
    }
    /* 连续零位移才累计时间，任一轮动就立即撤销轮端判静。 */
    s->odoDtS = wheelsStill ? fminf(s->odoDtS + dt, WALL_FUSION_ZV_ODT_S) : 0.0f;
    bool quiet = detstaticGlrt(s);
    s->imuMotionS = quiet ? 0.0f : fminf(s->imuMotionS + dt, WALL_FUSION_ZV_RELEASE_S);
    /* 只延迟退出，不放宽进入条件。正常墙面行驶仍即时响应。 */
    bool hold = s->stationary && !s->out.gravityLock &&
                s->zvFill == WALL_FUSION_ZV_WS && s->imuMotionS < WALL_FUSION_ZV_RELEASE_S;
    /* 车轮空转可能激发横轴和前轴振动，仍要求航向轴平静且比力模长接近 g。
     * 仅维持已确认的静止，或保护刚对准后的首个 GLRT 窗口。 */
    bool starting = s->aligned && s->out.seq < WALL_FUSION_ZV_WS;
    bool vibration = imuOk && s->out.gravityLock && (s->stationary || starting) &&
                     fabsf(gyro[1]) < WALL_FUSION_HOLD_YAW_RADPS &&
                     norm3(gyro) < WALL_FUSION_HOLD_GYRO_RADPS &&
                     fabs(norm3(acc) - WALL_FUSION_G_MPS2) < WALL_FUSION_HOLD_ACC_MPS2;
    return s->odoDtS + 1.0e-6f >= WALL_FUSION_ZV_ODT_S ||
           (imuOk && (quiet || hold || vibration) && hypotf(s->nomVx, s->nomVz) < WALL_FUSION_ZVU_MAX_MPS);
}

static void wallToBody(float yaw, float vx, float vz, float *vForward, float *vRight)
{
    float c = cosf(yaw);
    float sn = sinf(yaw);

    /* 正滚沿 +Xb，面向正滚方向时右侧为 −Zb。 */
    *vForward = vx * c - vz * sn;
    *vRight = -vx * sn - vz * c;
}

/* 每次都用本拍的先验。检测与恢复共用残差定义，不共用判决门限。 */
static double nhcChi2(const wallFusionState_t *s, double h[WALL_FUSION_NX], double *innov)
{
    const double minVar = s->nhc.varMin;
    h[IX_VX] = -sinf(s->out.yawRad);
    h[IX_VZ] = -cosf(s->out.yawRad);
    *innov = -(h[IX_VX] * s->nomVx + h[IX_VZ] * s->nomVz);
    const double var = hph(s, h);
    if (!isfinite(*innov) || !isfinite(var) || var < 0.0 || !isfinite(minVar) || minVar <= 0.0)
    {
        return NAN;
    }
    return (*innov) * (*innov) / fmax(var, minVar);
}

static void updateNhc(wallFusionState_t *s)
{
    const double limit = s->nhc.rejectU;
    const double r = (double)s->nhc.stdMps * s->nhc.stdMps;
    double h[WALL_FUSION_NX] = {0};
    double innov;
    const double chi2 = nhcChi2(s, h, &innov);
    if (!isfinite(chi2) || !isfinite(limit) || limit <= 0.0)
    {
        ++s->nhcRejected;
        return;
    }

    /* 超限当拍不注入零侧速，保留轮速更新后的状态和 P。 */
    if (chi2 > limit * limit)
    {
        s->nhcSuspended = true;
        clearNhcWindow(s);
        ++s->nhcRejected;
        return;
    }

    /* 门限内的零偏保护拒绝不触发侧滑暂停。 */
    if (!kalmanScalar(s, h, innov, r, false))
    {
        ++s->nhcRejected;
    }
    else
    {
        ++s->nhcAccepted;
    }
}

/* 暂停期逐个 IMU 步检查，避免漏掉两个 NHC 时刻之间的超限。
 * 首个合格样本只标记起点，不能把前一个未知区间算作合格。 */
static bool nhcRecoveryReady(wallFusionState_t *s, float dtS, bool imuOk)
{
    const double limit = s->nhc.recoveryU;
    double h[WALL_FUSION_NX] = {0};
    double innov;
    const double chi2 = nhcChi2(s, h, &innov);
    if (!imuOk || !isfinite(chi2) || !isfinite(limit) || limit <= 0 || chi2 >= limit * limit)
    {
        clearNhcWindow(s);
        return false;
    }
    if (s->nhcWindowStarted)
    {
        s->nhcStableS += dtS;
    }
    s->nhcWindowStarted = true;
    return s->nhcStableS + 1.0e-7 >= s->nhc.recoveryS;
}

/* 以最终航向做一次车体轴重置。e 是滚向 +Xb 在墙面 XZ 内的单位向量。
 * 保留 eᵀv、eᵀPvv e 和滚向与其他状态的互协方差，正交分量恢复初值。 */
static void recoverNhc(wallFusionState_t *s)
{
    const double ex = cos(s->out.yawRad);
    const double ez = -sin(s->out.yawRad);
    const double roll = ex * s->nomVx + ez * s->nomVz;
    const double pRoll = ex * ex * s->p[IX_VX][IX_VX] + ez * ez * s->p[IX_VZ][IX_VZ] +
                         2.0 * ex * ez * s->p[IX_VX][IX_VZ];
    const double pSide = (double)WALL_FUSION_P0_V_MPS * WALL_FUSION_P0_V_MPS;

    s->nomVx = (float)(ex * roll);
    s->nomVz = (float)(ez * roll);
    s->baForward = 0.0f;  /* 侧向是 −Zb，配置中标注的前轴就是 Zb。 */
    for (int i = 0; i < WALL_FUSION_NX; ++i)
    {
        s->p[IX_BAF][i] = 0.0;
        s->p[i][IX_BAF] = 0.0;
        if (i != IX_VX && i != IX_VZ && i != IX_BAF)
        {
            const double cross = ex * s->p[IX_VX][i] + ez * s->p[IX_VZ][i];
            s->p[IX_VX][i] = s->p[i][IX_VX] = ex * cross;
            s->p[IX_VZ][i] = s->p[i][IX_VZ] = ez * cross;
        }
    }
    s->p[IX_BAF][IX_BAF] = (double)WALL_FUSION_P0_BA_MPS2 * WALL_FUSION_P0_BA_MPS2;
    s->p[IX_VX][IX_VX] = ex * ex * pRoll + ez * ez * pSide;
    s->p[IX_VZ][IX_VZ] = ez * ez * pRoll + ex * ex * pSide;
    s->p[IX_VX][IX_VZ] = s->p[IX_VZ][IX_VX] = ex * ez * (pRoll - pSide);
    s->nhcSuspended = false;
    clearNhcWindow(s);
    ++s->nhcRecovered;
}

static void latchGapTilt(wallFusionState_t *s)
{
    bool lock;
    wallFusionGravityFromAcc(s->gravityRight, s->gravityForward, &lock, &s->gapTiltRad);
    if (!lock) s->gapTiltRad = NAN;
}

/* 首个合格样本只标记起点，不能把此前缺失或受冲击的时间计入稳定窗。
 * 窗口均值只用于判稳，不送入倾角观测或速度预测。 */
static bool gapRecoveryReady(wallFusionState_t *s, const float acc[3], bool imuOk, float dt)
{
    const float norm = hypotf(acc[0], acc[2]);
    if (!imuOk || !gravityUsable(norm) || fabsf(norm - WALL_FUSION_G_MPS2) > s->gapParams.accToleranceMps2)
    {
        clearGapWindow(s);
        return false;
    }
    if (!s->gapStableStarted)
    {
        s->gapStableStarted = true;
        return false;
    }
    s->gapStableS += dt;
    s->gapAccRightSum += (double)acc[0] * dt;
    s->gapAccForwardSum += (double)acc[2] * dt;
    if (s->gapStableS + 1e-7 < s->gapParams.stableS)
        return false;

    const float right = (float)(s->gapAccRightSum / s->gapStableS);
    const float forward = (float)(s->gapAccForwardSum / s->gapStableS);
    clearGapWindow(s);
    return gravityUsable(hypotf(right, forward));
}

/* 缺口及恢复期均不做惯性预测。缺口前的倾角只用于投影，不改变滤波航向。 */
static void projectWheelGap(wallFusionState_t *s, float dt, float dsL, float dsR,
                            const float acc[3], bool imuOk)
{
    clearNhcWindow(s);
    resetObservationTimers(s);
    s->zvFill = 0;
    s->imuMotionS = 0.0f;
    s->out.gravityLock = isfinite(s->gapTiltRad);
    const float speed = (0.5f * dsL + 0.5f * dsR) / dt;
    if (!s->out.gravityLock || !isfinite(speed))
    {
        s->odoDtS = 0.0f;
        s->stationary = false;
        freezeOutput(s);
        return;
    }

    /* 满窗这一拍仍只走一次轮程。沿滤波航向重建有符号滚速，使交接
     * 时侧速严格归零，不把两种倾角的差异当作侧滑带入下一拍。 */
    const bool handoff = gapRecoveryReady(s, acc, imuOk, dt);
    if (handoff) s->imuRecovering = false;
    const float tilt = handoff ? s->out.yawRad : s->gapTiltRad;
    wallFusionRotateXZ(tilt, speed, 0.0f, &s->nomVx, &s->nomVz);
    s->out.xM += dt * s->nomVx;
    s->out.zM += dt * s->nomVz;
    s->odoDtS = dsL == 0.0f && dsR == 0.0f ? fminf(s->odoDtS + dt, WALL_FUSION_ZV_ODT_S) : 0.0f;
    s->stationary = s->odoDtS + 1.0e-6f >= WALL_FUSION_ZV_ODT_S;
    s->out.omegaRads = s->out.dthetaResidRads = 0.0f;
    wallToBody(s->out.yawRad, s->nomVx, s->nomVz, &s->out.vMps, &s->out.vRightMps);
    if (handoff) s->out.vRightMps = 0.0f;
    s->out.valid = true;

    /* 两轴速度由轮速重置，不沿用断帧前的速度互协方差。以单轮速度
     * 方差保守建模，位置增量和末速共用同一份噪声，保留其余状态。 */
    const double var = (double)WALL_FUSION_R_WHEEL_MPS * WALL_FUSION_R_WHEEL_MPS;
    for (int k = 0; k < 2; ++k)
    {
        const int v = IX_VX + k, p = IX_X + k;
        for (int j = 0; j < WALL_FUSION_NX; ++j)
            s->p[v][j] = s->p[j][v] = 0.0;
        s->p[v][v] = var;
        s->p[p][v] = s->p[v][p] = var * dt;
        s->p[p][p] += var * dt * dt;
    }
}

static int stepOnce(wallFusionState_t *s, const wallFusionInput_t *in, bool replaying)
{
    float bodyAcc[3] = {0.0f, 0.0f, 0.0f};
    float bodyGyro[3] = {0.0f, 0.0f, 0.0f};
    float dsL = 0.0f;
    float dsR = 0.0f;
    float dthetaEnc;
    float dtheta;
    float yawGrav = 0.0f;
    float yawMid;
    float omegaY = 0.0f;
    float c;
    float sn;
    float fWallX = 0.0f;
    float fWallZ = 0.0f;
    float ax = 0.0f;
    float az = 0.0f;
    float vxNew;
    float vzNew;
    float vMeasL;
    float vMeasR;
    float vForward;
    float vRight;
    float vGeomL;
    float vGeomR;
    double fMat[WALL_FUSION_NX][WALL_FUSION_NX];
    double qd[WALL_FUSION_NX];
    double h[WALL_FUSION_NX];
    bool gravLock = false;
    bool imuOk;
    bool frozen;
    bool usedAngle = false;
    bool firstLatch = false;
    bool recovering = false;
    int ret;

    if ((s == NULL) || (in == NULL))
    {
        return WALL_FUSION_EINVAL;
    }

    s->out.seq++;

    if (isfinite((double)in->dtS) && (in->dtS <= 0.0f))
    {
        clearNhcWindow(s);
        clearGapWindow(s);
        if (in->leftAngleValid && in->rightAngleValid)
        {
            s->lastLeftCounts = in->leftRotorCounts;
            s->lastRightCounts = in->rightRotorCounts;
            s->haveAngle = true;
        }
        return WALL_FUSION_OK;
    }

    const bool gap = in->imuGap || in->dtS > WALL_FUSION_DT_MAX_S;
    if (gap)
    {
        /* 即使本次没有轮速，也不能在下一拍跳过冲击检查。 */
        s->imuRecovering = true;
        clearGapWindow(s);
        latchGapTilt(s);
    }
    imuOk = in->imuValid && finite3(in->accMps2) && finite3(in->gyroRads);
    if (imuOk)
    {
        if (wallFusionMapBody(in->accMps2, bodyAcc) != WALL_FUSION_OK)
        {
            return WALL_FUSION_EINVAL;
        }
        if (wallFusionMapBody(in->gyroRads, bodyGyro) != WALL_FUSION_OK)
        {
            return WALL_FUSION_EINVAL;
        }
        /* 重力锁与倾角只取本拍原始比力。缓存只供下一次断帧投影使用。 */
        if (wallFusionGravityFromAcc(bodyAcc[0], bodyAcc[2], &gravLock, &yawGrav) != WALL_FUSION_OK)
        {
            return WALL_FUSION_EINVAL;
        }
        if (gravLock)
        {
            s->gravityRight = bodyAcc[0];
            s->gravityForward = bodyAcc[2];
        }
    }

    s->out.gravityLock = !s->imuRecovering && gravLock;
    frozen = !geometryOk(in->trackWidthM, in->wheelRadiusM) || !isfinite(in->dtS);

    /* 未对准时可验证静止，但没有轮速就不能推算运动。 */
    if (!gap && !frozen && imuOk && !s->aligned && !in->leftAngleValid && !in->rightAngleValid &&
        !in->leftRpmValid && !in->rightRpmValid)
    {
        s->haveAngle = false;
        s->stationary = detectStop(s, true, bodyAcc, bodyGyro, in->dtS, false);
        freezeOutput(s);
        return WALL_FUSION_OK;
    }

    if ((!frozen) && in->leftAngleValid && in->rightAngleValid)
    {
        if (s->haveAngle)
        {
            ret = wallFusionDsFromRotorDelta(in->leftRotorCounts - s->lastLeftCounts,
                                             in->gearRatio, in->leftC610Sign,
                                             in->wheelRadiusM, &dsL);
            if (ret != WALL_FUSION_OK)
            {
                frozen = true;
            }
            ret = wallFusionDsFromRotorDelta(in->rightRotorCounts - s->lastRightCounts,
                                             in->gearRatio, in->rightC610Sign,
                                             in->wheelRadiusM, &dsR);
            if (ret != WALL_FUSION_OK)
            {
                frozen = true;
            }
            if (!frozen)
            {
                usedAngle = true;
            }
        }
        else
        {
            firstLatch = true;
        }
        s->lastLeftCounts = in->leftRotorCounts;
        s->lastRightCounts = in->rightRotorCounts;
        s->haveAngle = true;
    }
    if (!frozen && !usedAngle)
    {
        /* 首次锁存没有计数差。普通拍沿用零位移，断帧则用 RPM 补算。 */
        s->haveAngle = firstLatch;
        usedAngle = rpmPairOk(in);
        if (usedAngle && (!firstLatch || s->imuRecovering))
        {
            dsL = (in->leftOutputRpm * (float)WALL_FUSION_TWO_PI / 60.0f) *
                  in->wheelRadiusM * in->dtS;
            dsR = (in->rightOutputRpm * (float)WALL_FUSION_TWO_PI / 60.0f) *
                  in->wheelRadiusM * in->dtS;
        }
    }

    /* 2 rad 是正常单拍的限值，不能拿它截断整个缺口的累计轮程。 */
    const float jump = WALL_FUSION_ANGLE_JUMP_RAD * in->wheelRadiusM;
    if (frozen || !usedAngle || (!gap && (fabsf(dsL) > jump || fabsf(dsR) > jump)))
    {
        s->odoDtS = 0.0f;
        s->zvFill = 0;
        s->stationary = false;
        freezeOutput(s);
        return WALL_FUSION_OK;
    }

    if (s->imuRecovering)
    {
        if (!gap && !isfinite(s->gapTiltRad)) latchGapTilt(s);
        projectWheelGap(s, in->dtS, dsL, dsR, bodyAcc, imuOk);
        return WALL_FUSION_OK;
    }

    dthetaEnc = (dsL - dsR) / in->trackWidthM;
    vMeasL = dsL / in->dtS;
    vMeasR = dsR / in->dtS;
    if (imuOk)
    {
        omegaY = bodyGyro[1] - s->bgIn;
        dtheta = omegaY * in->dtS;
        s->out.dthetaResidRads = wrapPi(dtheta - dthetaEnc);
    }
    else
    {
        dtheta = dthetaEnc;
        omegaY = dtheta / in->dtS;
        s->out.dthetaResidRads = 0.0f;
    }

    yawMid = wrapPi(s->out.yawRad + (0.5f * dtheta));
    c = cosf(yawMid);
    sn = sinf(yawMid);
    if (imuOk)
    {
        /* 重力沿 −Z，墙面法向 Y 不积分。 */
        rotateXZ(c, sn, bodyAcc[0] - s->baRight, bodyAcc[2] - s->baForward, &fWallX, &fWallZ);
        ax = fWallX;
        az = fWallZ - WALL_FUSION_G_MPS2;
    }
    vxNew = s->nomVx + (ax * in->dtS);
    vzNew = s->nomVz + (az * in->dtS);
    s->stationary = detectStop(s, imuOk, bodyAcc, bodyGyro, in->dtS,
                               !firstLatch && dsL == 0.0f && dsR == 0.0f);
    if (s->stationary)
    {
        /* 静止硬零速不是独立的恢复证据。 */
        clearNhcWindow(s);
    }
    if (!gravLock && !s->aligned && imuOk && norm3(bodyAcc) > WALL_FUSION_ACC_MIN_G * WALL_FUSION_G_MPS2 &&
        s->zvFill < WALL_FUSION_ZV_WS &&
        hypotf(s->nomVx, s->nomVz) < WALL_FUSION_ZVU_MAX_MPS)
    {
        freezeOutput(s);
        return WALL_FUSION_OK;
    }
    /* 墙面重力模型不适用于倾斜台架，不能把重力残差学成零偏。 */
    if (s->stationary && !gravLock && !s->aligned)
    {
        s->nomVx = s->nomVz = 0.0f;
        resetObservationTimers(s);
        goto publish;
    }
    if (!s->stationary)
    {
        s->out.yawRad = wrapPi(s->out.yawRad + dtheta);
        s->out.xM += 0.5f * (s->nomVx + vxNew) * in->dtS;
        s->out.zM += 0.5f * (s->nomVz + vzNew) * in->dtS;
    }
    s->nomVx = vxNew;
    s->nomVz = vzNew;

    memset(fMat, 0, sizeof(fMat));
    memset(qd, 0, sizeof(qd));
    if (imuOk)
    {
        /* dθ/dt = ωY − bgIn；对 θ 求导时使用扣重力前的比力。 */
        fMat[IX_YAW][IX_BG] = s->stationary ? 0.0 : -1.0;
        fMat[IX_VX][IX_YAW] = (double)fWallZ;
        fMat[IX_VZ][IX_YAW] = -(double)fWallX;
        fMat[IX_VX][IX_BAR] = -(double)c;
        fMat[IX_VX][IX_BAF] = -(double)sn;
        fMat[IX_VZ][IX_BAR] = (double)sn;
        fMat[IX_VZ][IX_BAF] = -(double)c;
        qd[IX_YAW] = (double)WALL_FUSION_GYRO_ARW * (double)WALL_FUSION_GYRO_ARW * (double)in->dtS;
    }
    else
    {
        qd[IX_YAW] = (double)WALL_FUSION_WHEEL_YAW_NOISE_RADPS * (double)WALL_FUSION_WHEEL_YAW_NOISE_RADPS *
                     (double)in->dtS;
    }
    if (!s->stationary)
    {
        fMat[IX_X][IX_VX] = 1.0;
        fMat[IX_Z][IX_VZ] = 1.0;
    }
    qd[IX_VX] = (double)WALL_FUSION_ACC_NOISE_MPS2 * (double)WALL_FUSION_ACC_NOISE_MPS2 * (double)in->dtS;
    qd[IX_VZ] = qd[IX_VX];
    qd[IX_BAR] = (double)WALL_FUSION_BA_RW * (double)WALL_FUSION_BA_RW * (double)in->dtS;
    qd[IX_BAF] = qd[IX_BAR];
    qd[IX_BG] = (double)WALL_FUSION_BG_RW * (double)WALL_FUSION_BG_RW * (double)in->dtS;
    qd[IX_SL] = (double)WALL_FUSION_SCALE_PSD * (double)in->dtS;
    qd[IX_SR] = qd[IX_SL];
    propagateP(s->p, fMat, qd, (double)in->dtS);

    if (s->stationary)
    {
        const double r = (double)WALL_FUSION_R_ZVU_MPS * WALL_FUSION_R_ZVU_MPS;
        resetObservationTimers(s);
        memset(h, 0, sizeof(h));
        h[IX_VX] = 1.0;
        kalmanScalar(s, h, -s->nomVx, r, false);
        h[IX_VX] = 0.0;
        h[IX_VZ] = 1.0;
        kalmanScalar(s, h, -s->nomVz, r, false);
        /* 静止锁定独立于零偏校正，即使观测被拒也不让预测速度带动车体。 */
        s->nomVx = s->nomVz = 0.0f;
        goto publish;
    }

    s->sinceWheelS += in->dtS;
    if (imuOk && s->zvFill < WALL_FUSION_ZV_WS)
    {
        /* 等待首次 GLRT，避免低采样率下空转先写入速度。 */
        s->sinceWheelS = fminf(s->sinceWheelS, 1.0f / WALL_FUSION_WHEEL_HZ);
    }
    else if (consumePeriod(&s->sinceWheelS, WALL_FUSION_WHEEL_HZ))
    {
        /* 回退锚点尚未标记暂停；重算时也要限制左右轮和两条标度约束。 */
        const bool slipWheelUpdate = replaying || s->nhcSuspended;
        double rWheel = (double)WALL_FUSION_R_WHEEL_MPS * (double)WALL_FUSION_R_WHEEL_MPS;
        double hL[WALL_FUSION_NX];
        double hR[WALL_FUSION_NX];
        double innovL;
        double innovR;
        double rL;
        double rR;

        c = cosf(s->out.yawRad);
        sn = sinf(s->out.yawRad);
        wallToBody(s->out.yawRad, s->nomVx, s->nomVz, &vForward, &vRight);
        vGeomL = vForward + (omegaY * 0.5f * in->trackWidthM);
        memset(hL, 0, sizeof(hL));
        hL[IX_VX] = (double)(1.0f + s->scaleLeft) * (double)c;
        hL[IX_VZ] = -(double)(1.0f + s->scaleLeft) * (double)sn;
        hL[IX_SL] = (double)vGeomL;
        innovL = (double)vMeasL - ((double)(1.0f + s->scaleLeft) * (double)vGeomL);

        vGeomR = vForward - (omegaY * 0.5f * in->trackWidthM);
        memset(hR, 0, sizeof(hR));
        hR[IX_VX] = (double)(1.0f + s->scaleRight) * (double)c;
        hR[IX_VZ] = -(double)(1.0f + s->scaleRight) * (double)sn;
        hR[IX_SR] = (double)vGeomR;
        innovR = (double)vMeasR - ((double)(1.0f + s->scaleRight) * (double)vGeomR);
        /* 两个轮子的标准化残差都用这一拍更新前的 P，互不放大对方的 R。 */
        bool downL, downR;
        rL = robustWheelR(s, hL, innovL, rWheel, &downL);
        rR = robustWheelR(s, hR, innovR, rWheel, &downR);
        const bool usedL = kalmanScalar(s, hL, innovL, rL, slipWheelUpdate);

        wallToBody(s->out.yawRad, s->nomVx, s->nomVz, &vForward, &vRight);
        c = cosf(s->out.yawRad);
        sn = sinf(s->out.yawRad);
        vGeomR = vForward - (omegaY * 0.5f * in->trackWidthM);
        memset(h, 0, sizeof(h));
        h[IX_VX] = (double)(1.0f + s->scaleRight) * (double)c;
        h[IX_VZ] = -(double)(1.0f + s->scaleRight) * (double)sn;
        h[IX_SR] = (double)vGeomR;
        const bool usedR = kalmanScalar(s, h, (double)vMeasR - ((double)(1.0f + s->scaleRight) * (double)vGeomR),
                                        rR, slipWheelUpdate);
        if ((downL && usedL) || (downR && usedR))
            ++s->wheelIgg3Downweighted;

        /* 前向速度几乎只由轮速写成，标度会把路程吃掉。把标度拉回 0。 */
        memset(h, 0, sizeof(h));
        h[IX_SL] = 1.0;
        kalmanScalar(s, h, -(double)s->scaleLeft,
                     (double)WALL_FUSION_R_SCALE * (double)WALL_FUSION_R_SCALE, slipWheelUpdate);
        memset(h, 0, sizeof(h));
        h[IX_SR] = 1.0;
        kalmanScalar(s, h, -(double)s->scaleRight,
                     (double)WALL_FUSION_R_SCALE * (double)WALL_FUSION_R_SCALE, slipWheelUpdate);
    }

    const bool ready = !replaying && s->nhcSuspended && nhcRecoveryReady(s, in->dtS, imuOk);
    s->sinceNhcS += in->dtS;
    if (consumePeriod(&s->sinceNhcS, WALL_FUSION_NHC_HZ))
    {
        if (!replaying && !s->nhcSuspended)
        {
            updateNhc(s);
        }
        else if (ready)
        {
            recovering = true;
        }
        else if (!replaying)
        {
            ++s->nhcHeld;
        }
    }

    /* NHC 暂停或回退重算时，倾角修正仍按自己的采样时间调度。 */
    s->sinceGravityS += in->dtS;
    if (consumePeriod(&s->sinceGravityS, WALL_FUSION_GRAVITY_HZ) && imuOk)
    {
        const bool tiltAccOk = norm3(bodyAcc) <= s->tiltAccMaxMps2;
        if (!tiltAccOk)
            ++s->tiltAccRejected;
        else if (gravLock)
        {
            memset(h, 0, sizeof(h));
            h[IX_YAW] = 1.0;
            kalmanScalar(s, h, (double)wrapPi(yawGrav - s->out.yawRad),
                         (double)WALL_FUSION_R_YAW_RAD * (double)WALL_FUSION_R_YAW_RAD, false);
        }
    }

    if (recovering)
    {
        /* 恢复首拍用硬重置替代零侧速观测，避免重力更新或重复融合改写初值。 */
        recoverNhc(s);
    }
publish:
    wallToBody(s->out.yawRad, s->nomVx, s->nomVz, &vForward, &vRight);
    s->out.vMps = vForward;
    s->out.vRightMps = recovering ? 0.0f : vRight;
    s->out.omegaRads = s->stationary ? 0.0f : omegaY;
    s->out.valid = true;
    return WALL_FUSION_OK;
}

int wallFusionStep(wallFusionState_t *s, const wallFusionInput_t *in)
{
    return stepOnce(s, in, false);
}

static void clearBuffer(wallFusionBuffer_t *b)
{
    b->head = b->count = 0;
    b->spanS = 0.0;
}

static bool sameNhcParams(const wallFusionNhc_t *a, const wallFusionNhc_t *b)
{
    return a->rejectU == b->rejectU && a->recoveryU == b->recoveryU && a->recoveryS == b->recoveryS &&
           a->varMin == b->varMin && a->stdMps == b->stdMps && a->rollbackS == b->rollbackS;
}

int wallFusionStepBuffered(wallFusionState_t *s, const wallFusionInput_t *in, wallFusionBuffer_t *b)
{
    if (!s || !in || !isfinite(s->nhc.rollbackS) || s->nhc.rollbackS < 0.0)
        return WALL_FUSION_EINVAL;
    const double window = s->nhc.rollbackS;
    if (window == 0.0)
    {
        if (b) clearBuffer(b);
        return wallFusionStep(s, in);
    }
    if (!b || !b->samples || !b->capacity)
        return WALL_FUSION_EINVAL;

    /* 不跨越复位、重新对准、输入中断或上一次侧滑的恢复拍。 */
    if (in->imuGap || s->imuRecovering || s->nhcSuspended || !in->imuValid ||
        !finite3(in->accMps2) || !finite3(in->gyroRads) ||
        !isfinite(in->dtS) || in->dtS <= 0.0f || in->dtS > WALL_FUSION_DT_MAX_S)
    {
        clearBuffer(b);
        return wallFusionStep(s, in);
    }
    if (b->count && (!sameNhcParams(&s->nhc, &b->anchor.nhc) ||
                     s->wheelIgg3K0 != b->anchor.wheelIgg3K0 || s->wheelIgg3K1 != b->anchor.wheelIgg3K1 ||
                     s->tiltAccMaxMps2 != b->anchor.tiltAccMaxMps2 ||
                     s->out.originId != b->anchor.out.originId || s->aligned != b->anchor.aligned ||
                     s->out.seq != b->anchor.out.seq + (uint32_t)b->count))
        clearBuffer(b);

    /* 只存一份完整 P。过期的输入按原规则推进锚点，锚点始终落在
     * T-window 或其前一采样时刻。容差仅用于抵消 float 步长的舍入误差。 */
    while (b->count && b->spanS + in->dtS - b->samples[b->head].dtS >= window * (1.0 - 1e-7))
    {
        const wallFusionInput_t *oldest = &b->samples[b->head];
        int rc = wallFusionStep(&b->anchor, oldest);
        if (rc != WALL_FUSION_OK)
            return rc;
        b->spanS -= oldest->dtS;
        b->head = (b->head + 1) % b->capacity;
        --b->count;
    }
    if (b->count == b->capacity)
        return WALL_FUSION_UNAVAILABLE;
    if (!b->count)
    {
        b->anchor = *s;
        b->spanS = 0.0;
    }
    b->samples[(b->head + b->count) % b->capacity] = *in;
    ++b->count;
    b->spanS += in->dtS;

    int rc = wallFusionStep(s, in);
    if (rc != WALL_FUSION_OK || !s->out.valid || s->stationary)
    {
        clearBuffer(b);
        return rc;
    }
    if (!s->nhcSuspended)
        return WALL_FUSION_OK;

    /* 从锚点完整状态（含加计零偏和 P）开始，包含触发拍，按原时序重跑轮速、
     * IMU 和重力更新；不重复做侧滑判决，也不提前积累恢复时间。 */
    const uint32_t undone = s->nhcAccepted - b->anchor.nhcAccepted;
    for (size_t i = 0; i < b->count; ++i)
    {
        rc = stepOnce(&b->anchor, &b->samples[(b->head + i) % b->capacity], true);
        if (rc != WALL_FUSION_OK)
        {
            clearBuffer(b);
            return rc;
        }
    }
    *s = b->anchor;
    s->nhcSuspended = true;
    clearNhcWindow(s);
    ++s->nhcRejected;
    ++s->nhcRollbacks;
    s->nhcUndone += undone;
    clearBuffer(b);
    return WALL_FUSION_OK;
}

int wallFusionResetOrigin(wallFusionState_t *s, const wallFusionInput_t *in,
                          const char **reason)
{
    float rpmAbs;

    if ((s == NULL) || (in == NULL))
    {
        return WALL_FUSION_EINVAL;
    }
    if (reason != NULL)
    {
        *reason = NULL;
    }
    if (!s->out.gravityLock)
    {
        if (reason != NULL)
        {
            *reason = "GRAVITY_UNLOCKED";
        }
        return WALL_FUSION_UNAVAILABLE;
    }
    if ((!in->leftAngleValid && !in->leftRpmValid) ||
        (!in->rightAngleValid && !in->rightRpmValid))
    {
        if (reason != NULL)
        {
            *reason = "FB_STALE";
        }
        return WALL_FUSION_UNAVAILABLE;
    }
    if (!isfinite((double)in->leftOutputRpm) || !isfinite((double)in->rightOutputRpm))
    {
        if (reason != NULL)
        {
            *reason = "NOT_STOPPED";
        }
        return WALL_FUSION_UNAVAILABLE;
    }
    rpmAbs = fabsf(in->leftOutputRpm);
    if (fabsf(in->rightOutputRpm) > rpmAbs)
    {
        rpmAbs = fabsf(in->rightOutputRpm);
    }
    if (rpmAbs > WALL_FUSION_STOPPED_RPM)
    {
        if (reason != NULL)
        {
            *reason = "NOT_STOPPED";
        }
        return WALL_FUSION_UNAVAILABLE;
    }

    clearNhcWindow(s);
    clearGapWindow(s);
    s->out.xM = 0.0f;
    s->out.yM = 0.0f;
    s->out.zM = 0.0f;
    s->nomVx = 0.0f;
    s->nomVz = 0.0f;
    s->out.vMps = 0.0f;
    s->out.vRightMps = 0.0f;
    memset(s->p[IX_X], 0, sizeof(s->p[IX_X]));
    memset(s->p[IX_Z], 0, sizeof(s->p[IX_Z]));
    for (int i = 0; i < WALL_FUSION_NX; i++)
    {
        s->p[i][IX_X] = 0.0;
        s->p[i][IX_Z] = 0.0;
    }
    s->p[IX_X][IX_X] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_Z][IX_Z] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->out.originSet = true;
    if (s->out.originId == 0u)
    {
        s->out.originId = 1u;
    }
    else
    {
        s->out.originId++;
    }
    return WALL_FUSION_OK;
}
