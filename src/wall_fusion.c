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
    IX_VY = 2,
    IX_X = 3,
    IX_Y = 4,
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

static void freezeOutput(wallFusionState_t *s)
{
    s->out.valid = false;
    s->out.vMps = 0.0f;
    s->out.vRightMps = 0.0f;
    s->out.omegaRads = 0.0f;
    s->out.dthetaResidRads = 0.0f;
}

static void lowpassInPlane(wallFusionState_t *s, float accRight, float accForward, float dtS,
                           float *outRight, float *outForward)
{
    float a;

    if ((!s->haveAccLp) || (dtS <= 0.0f))
    {
        s->accLpRight = accRight;
        s->accLpForward = accForward;
        s->haveAccLp = true;
        *outRight = accRight;
        *outForward = accForward;
        return;
    }

    a = dtS / (WALL_FUSION_ACC_LP_TAU_S + dtS);
    if (a > 1.0f)
    {
        a = 1.0f;
    }
    s->accLpRight += a * (accRight - s->accLpRight);
    s->accLpForward += a * (accForward - s->accLpForward);
    *outRight = s->accLpRight;
    *outForward = s->accLpForward;
}

static void setP0(wallFusionState_t *s)
{
    memset(s->p, 0, sizeof(s->p));
    s->p[IX_YAW][IX_YAW] = (double)WALL_FUSION_P0_YAW_RAD * (double)WALL_FUSION_P0_YAW_RAD;
    s->p[IX_VX][IX_VX] = (double)WALL_FUSION_P0_V_MPS * (double)WALL_FUSION_P0_V_MPS;
    s->p[IX_VY][IX_VY] = (double)WALL_FUSION_P0_V_MPS * (double)WALL_FUSION_P0_V_MPS;
    s->p[IX_X][IX_X] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_Y][IX_Y] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_BAR][IX_BAR] = (double)WALL_FUSION_P0_BA_MPS2 * (double)WALL_FUSION_P0_BA_MPS2;
    s->p[IX_BAF][IX_BAF] = (double)WALL_FUSION_P0_BA_MPS2 * (double)WALL_FUSION_P0_BA_MPS2;
    s->p[IX_BG][IX_BG] = (double)WALL_FUSION_P0_BG_RADPS * (double)WALL_FUSION_P0_BG_RADPS;
    s->p[IX_SL][IX_SL] = (double)WALL_FUSION_P0_SCALE * (double)WALL_FUSION_P0_SCALE;
    s->p[IX_SR][IX_SR] = (double)WALL_FUSION_P0_SCALE * (double)WALL_FUSION_P0_SCALE;
}

int wallFusionInit(wallFusionState_t *s)
{
    if (s == NULL)
    {
        return WALL_FUSION_EINVAL;
    }
    memset(s, 0, sizeof(*s));
    setP0(s);
    return WALL_FUSION_OK;
}

int wallFusionAlign(wallFusionState_t *s, const float accMps2[3], const float leverImuToBodyM[3])
{
    float body[3];
    bool lock = false;
    float yaw = 0.0f;
    float c;
    float sn;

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
    if (wallFusionGravityFromAcc(body[0], body[1], &lock, &yaw) != WALL_FUSION_OK)
    {
        return WALL_FUSION_EINVAL;
    }
    if (!lock)
    {
        return WALL_FUSION_UNAVAILABLE;
    }

    c = cosf(yaw);
    sn = sinf(yaw);
    /* 车体中心在原点。IMU 是杆臂的反号：x = -(ℓ前 cosθ − ℓ右 sinθ)。顶轴不进切平面。 */
    s->out.xM = (-leverImuToBodyM[1] * c) + (leverImuToBodyM[0] * sn);
    s->out.yM = (-leverImuToBodyM[1] * sn) - (leverImuToBodyM[0] * c);
    s->out.yawRad = yaw;
    s->nomVx = 0.0f;
    s->nomVy = 0.0f;
    s->out.vMps = 0.0f;
    s->out.vRightMps = 0.0f;
    s->out.gravityLock = true;
    s->out.originSet = true;
    s->out.valid = true;
    s->p[IX_YAW][IX_YAW] = (double)WALL_FUSION_R_YAW_RAD * (double)WALL_FUSION_R_YAW_RAD;
    s->aligned = true;
    return WALL_FUSION_OK;
}

int wallFusionMapBody(const float in3[3], float outRfu[3])
{
    if ((in3 == NULL) || (outRfu == NULL))
    {
        return WALL_FUSION_EINVAL;
    }

    outRfu[0] = (float)WALL_FUSION_SIGN_RIGHT * in3[WALL_FUSION_IDX_RIGHT];
    outRfu[1] = (float)WALL_FUSION_SIGN_FORWARD * in3[WALL_FUSION_IDX_FORWARD];
    outRfu[2] = (float)WALL_FUSION_SIGN_UP * in3[WALL_FUSION_IDX_UP];
    return WALL_FUSION_OK;
}

int wallFusionGravityFromAcc(float accRight, float accForward, bool *lock, float *yawRad)
{
    float nxy;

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

    nxy = sqrtf((accRight * accRight) + (accForward * accForward));
    if ((nxy < (WALL_FUSION_ACC_MIN_G * WALL_FUSION_G_MPS2)) ||
        (nxy > (WALL_FUSION_ACC_MAX_G * WALL_FUSION_G_MPS2)))
    {
        return WALL_FUSION_OK;
    }

    /* 朝上为 0，顺时针朝右为 +π/2。与 wall_odom 的 atan2(−a_x, a_z) 相同。 */
    *yawRad = atan2f(-accRight / nxy, accForward / nxy);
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

int wallFusionLateralNhc(float dsForward, float yawRad, float *dxM, float *dyM)
{
    float c;
    float sn;
    const float dsRight = 0.0f;

    if ((dxM == NULL) || (dyM == NULL) || !isfinite((double)dsForward) ||
        !isfinite((double)yawRad))
    {
        return WALL_FUSION_EINVAL;
    }

    c = cosf(yawRad);
    sn = sinf(yawRad);
    *dxM = (dsForward * c) - (dsRight * sn);
    *dyM = (dsForward * sn) + (dsRight * c);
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
    s->nomVy += (float)dx[IX_VY];
    s->out.xM += (float)dx[IX_X];
    s->out.yM += (float)dx[IX_Y];
    s->baRight += (float)dx[IX_BAR];
    s->baForward += (float)dx[IX_BAF];
    s->bgUp += (float)dx[IX_BG];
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

static void kalmanScalar(wallFusionState_t *s, const double h[WALL_FUSION_NX], double innov, double r)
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
        return;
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
        return;
    }
    for (i = 0; i < WALL_FUSION_NX; i++)
    {
        /* 静止时锁定位姿，Joseph 更新使用相同的受限增益。 */
        k[i] = (s->stationary && (i == IX_X || i == IX_Y || i == IX_YAW)) ? 0.0 : ph[i] / sVar;
        dx[i] = k[i] * innov;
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

/// 杨元喜 IGG3。与 hull_ekf.cpp 的 igg3_lambda 相同，|vt|≥k1 时返回 1e6。
static double igg3Lambda(double vt)
{
    double span;
    double slope;

    vt = fabs(vt);
    if (vt <= WALL_FUSION_IGG3_K0)
    {
        return 1.0;
    }
    if ((WALL_FUSION_IGG3_K1 <= WALL_FUSION_IGG3_K0) || (vt >= WALL_FUSION_IGG3_K1))
    {
        return 1.0e6;
    }
    span = WALL_FUSION_IGG3_K1 - vt;
    if (span < 1.0e-6)
    {
        return 1.0e6;
    }
    slope = (WALL_FUSION_IGG3_K1 - WALL_FUSION_IGG3_K0) / span;
    return (vt / WALL_FUSION_IGG3_K0) * slope * slope;
}

static double robustWheelR(const wallFusionState_t *s, const double h[WALL_FUSION_NX], double innov, double r)
{
    double qii = hph(s, h) + r;
    double vt;

    if (qii > 1.0e-12)
    {
        vt = fabs(innov) / sqrt(qii);
        r *= igg3Lambda(vt);
    }
    return r;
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
                     fabsf(gyro[2]) < WALL_FUSION_HOLD_YAW_RADPS &&
                     norm3(gyro) < WALL_FUSION_HOLD_GYRO_RADPS &&
                     fabs(norm3(acc) - WALL_FUSION_G_MPS2) < WALL_FUSION_HOLD_ACC_MPS2;
    return s->odoDtS + 1.0e-6f >= WALL_FUSION_ZV_ODT_S ||
           (imuOk && (quiet || hold || vibration) && hypotf(s->nomVx, s->nomVy) < WALL_FUSION_ZVU_MAX_MPS);
}

static void wallToBody(float yaw, float vx, float vy, float *vForward, float *vRight)
{
    float c = cosf(yaw);
    float sn = sinf(yaw);

    *vForward = (vx * c) + (vy * sn);
    *vRight = (-vx * sn) + (vy * c);
}

int wallFusionStep(wallFusionState_t *s, const wallFusionInput_t *in)
{
    float bodyAcc[3] = {0.0f, 0.0f, 0.0f};
    float bodyGyro[3] = {0.0f, 0.0f, 0.0f};
    float accRight;
    float accForward;
    float dsL = 0.0f;
    float dsR = 0.0f;
    float dthetaEnc;
    float dtheta;
    float yawGrav = 0.0f;
    float yawMid;
    float wUp = 0.0f;
    float c;
    float sn;
    float fRight = 0.0f;
    float fForward = 0.0f;
    float fWallX;
    float fWallY;
    float ax = 0.0f;
    float ay = 0.0f;
    float vxNew;
    float vyNew;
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
    int ret;

    if ((s == NULL) || (in == NULL))
    {
        return WALL_FUSION_EINVAL;
    }

    s->out.seq++;

    if (isfinite((double)in->dtS) && (in->dtS <= 0.0f))
    {
        if (in->leftAngleValid && in->rightAngleValid)
        {
            s->lastLeftCounts = in->leftRotorCounts;
            s->lastRightCounts = in->rightRotorCounts;
            s->haveAngle = true;
        }
        return WALL_FUSION_OK;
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
        lowpassInPlane(s, bodyAcc[0], bodyAcc[1], in->dtS, &accRight, &accForward);
        if (wallFusionGravityFromAcc(accRight, accForward, &gravLock, &yawGrav) != WALL_FUSION_OK)
        {
            return WALL_FUSION_EINVAL;
        }
    }
    else
    {
        s->haveAccLp = false;
    }

    s->out.gravityLock = gravLock;
    frozen = (!geometryOk(in->trackWidthM, in->wheelRadiusM)) ||
             (!isfinite((double)in->dtS)) || (in->dtS > WALL_FUSION_DT_MAX_S);

    /* 未对准时可验证静止，但没有轮速就不能推算运动。 */
    if (!frozen && imuOk && !s->aligned && !in->leftAngleValid && !in->rightAngleValid &&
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
            if ((!frozen) &&
                ((fabsf(dsL) > (WALL_FUSION_ANGLE_JUMP_RAD * in->wheelRadiusM)) ||
                 (fabsf(dsR) > (WALL_FUSION_ANGLE_JUMP_RAD * in->wheelRadiusM))))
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
    else if (!frozen)
    {
        s->haveAngle = false;
        if (rpmPairOk(in))
        {
            dsL = (in->leftOutputRpm * (float)WALL_FUSION_TWO_PI / 60.0f) *
                  in->wheelRadiusM * in->dtS;
            dsR = (in->rightOutputRpm * (float)WALL_FUSION_TWO_PI / 60.0f) *
                  in->wheelRadiusM * in->dtS;
            if ((fabsf(dsL) > (WALL_FUSION_ANGLE_JUMP_RAD * in->wheelRadiusM)) ||
                (fabsf(dsR) > (WALL_FUSION_ANGLE_JUMP_RAD * in->wheelRadiusM)))
            {
                frozen = true;
            }
            else
            {
                usedAngle = true;
            }
        }
        else
        {
            frozen = true;
        }
    }

    if (firstLatch)
    {
        dsL = 0.0f;
        dsR = 0.0f;
        if (rpmPairOk(in))
        {
            usedAngle = true;
        }
        else
        {
            frozen = true;
        }
    }

    if (frozen || !usedAngle)
    {
        s->odoDtS = 0.0f;
        s->zvFill = 0;
        s->stationary = false;
        freezeOutput(s);
        return WALL_FUSION_OK;
    }

    dthetaEnc = (dsL - dsR) / in->trackWidthM;
    vMeasL = dsL / in->dtS;
    vMeasR = dsR / in->dtS;
    if (imuOk)
    {
        wUp = bodyGyro[2] - s->bgUp;
        dtheta = -wUp * in->dtS;
        s->out.dthetaResidRads = wrapPi(dtheta - dthetaEnc);
    }
    else
    {
        dtheta = dthetaEnc;
        wUp = (in->dtS > 0.0f) ? (-dtheta / in->dtS) : 0.0f;
        s->out.dthetaResidRads = 0.0f;
    }

    yawMid = wrapPi(s->out.yawRad + (0.5f * dtheta));
    c = cosf(yawMid);
    sn = sinf(yawMid);
    if (imuOk)
    {
        fRight = bodyAcc[0] - s->baRight;
        fForward = bodyAcc[1] - s->baForward;
        /* +x 是 θ=0 的车头方向（朝上）。静止比力沿 +x，重力加速度是 (−g, 0)。 */
        ax = (fForward * c) - (fRight * sn) - WALL_FUSION_G_MPS2;
        ay = (fForward * sn) + (fRight * c);
    }
    vxNew = s->nomVx + (ax * in->dtS);
    vyNew = s->nomVy + (ay * in->dtS);
    s->stationary = detectStop(s, imuOk, bodyAcc, bodyGyro, in->dtS,
                               !firstLatch && dsL == 0.0f && dsR == 0.0f);
    if (!gravLock && !s->aligned && imuOk && norm3(bodyAcc) > WALL_FUSION_ACC_MIN_G * WALL_FUSION_G_MPS2 &&
        s->zvFill < WALL_FUSION_ZV_WS &&
        hypotf(s->nomVx, s->nomVy) < WALL_FUSION_ZVU_MAX_MPS)
    {
        freezeOutput(s);
        return WALL_FUSION_OK;
    }
    /* 墙面重力模型不适用于倾斜台架，不能把重力残差学成零偏。 */
    if (s->stationary && !gravLock && !s->aligned)
    {
        s->nomVx = s->nomVy = 0.0f;
        s->sinceWheelS = s->sinceNhcS = 0.0f;
        goto publish;
    }
    if (!s->stationary)
    {
        s->out.yawRad = wrapPi(s->out.yawRad + dtheta);
        s->out.xM += 0.5f * (s->nomVx + vxNew) * in->dtS;
        s->out.yM += 0.5f * (s->nomVy + vyNew) * in->dtS;
    }
    s->nomVx = vxNew;
    s->nomVy = vyNew;

    memset(fMat, 0, sizeof(fMat));
    memset(qd, 0, sizeof(qd));
    if (imuOk)
    {
        fWallX = (fForward * c) - (fRight * sn);
        fWallY = (fForward * sn) + (fRight * c);
        /* 航向轴存的是 −ω_车底，Δθ=−ω_航向轴 Δt。δθ 对这份零偏的导数为正。 */
        fMat[IX_YAW][IX_BG] = s->stationary ? 0.0 : 1.0;
        fMat[IX_VX][IX_YAW] = -(double)fWallY;
        fMat[IX_VY][IX_YAW] = (double)fWallX;
        fMat[IX_VX][IX_BAR] = (double)sn;
        fMat[IX_VX][IX_BAF] = -(double)c;
        fMat[IX_VY][IX_BAR] = -(double)c;
        fMat[IX_VY][IX_BAF] = -(double)sn;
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
        fMat[IX_Y][IX_VY] = 1.0;
    }
    qd[IX_VX] = (double)WALL_FUSION_ACC_NOISE_MPS2 * (double)WALL_FUSION_ACC_NOISE_MPS2 * (double)in->dtS;
    qd[IX_VY] = qd[IX_VX];
    qd[IX_BAR] = (double)WALL_FUSION_BA_RW * (double)WALL_FUSION_BA_RW * (double)in->dtS;
    qd[IX_BAF] = qd[IX_BAR];
    qd[IX_BG] = (double)WALL_FUSION_BG_RW * (double)WALL_FUSION_BG_RW * (double)in->dtS;
    qd[IX_SL] = (double)WALL_FUSION_SCALE_PSD * (double)in->dtS;
    qd[IX_SR] = qd[IX_SL];
    propagateP(s->p, fMat, qd, (double)in->dtS);

    if (s->stationary)
    {
        const double r = (double)WALL_FUSION_R_ZVU_MPS * WALL_FUSION_R_ZVU_MPS;
        s->sinceWheelS = 0.0f;
        s->sinceNhcS = 0.0f;
        memset(h, 0, sizeof(h));
        h[IX_VX] = 1.0;
        kalmanScalar(s, h, -s->nomVx, r);
        h[IX_VX] = 0.0;
        h[IX_VY] = 1.0;
        kalmanScalar(s, h, -s->nomVy, r);
        s->nomVx = s->nomVy = 0.0f;
        goto publish;
    }

    s->sinceWheelS += in->dtS;
    if (imuOk && s->zvFill < WALL_FUSION_ZV_WS)
    {
        /* 等待首次 GLRT，避免低采样率下空转先写入速度。 */
        s->sinceWheelS = fminf(s->sinceWheelS, 1.0f / WALL_FUSION_WHEEL_HZ);
    }
    else if (s->sinceWheelS + 1.0e-4f >= (1.0f / WALL_FUSION_WHEEL_HZ))
    {
        double rWheel = (double)WALL_FUSION_R_WHEEL_MPS * (double)WALL_FUSION_R_WHEEL_MPS;
        double hL[WALL_FUSION_NX];
        double hR[WALL_FUSION_NX];
        double innovL;
        double innovR;
        double rL;
        double rR;

        c = cosf(s->out.yawRad);
        sn = sinf(s->out.yawRad);
        wallToBody(s->out.yawRad, s->nomVx, s->nomVy, &vForward, &vRight);
        vGeomL = vForward - (wUp * 0.5f * in->trackWidthM);
        memset(hL, 0, sizeof(hL));
        hL[IX_VX] = (double)(1.0f + s->scaleLeft) * (double)c;
        hL[IX_VY] = (double)(1.0f + s->scaleLeft) * (double)sn;
        hL[IX_SL] = (double)vGeomL;
        innovL = (double)vMeasL - ((double)(1.0f + s->scaleLeft) * (double)vGeomL);

        vGeomR = vForward + (wUp * 0.5f * in->trackWidthM);
        memset(hR, 0, sizeof(hR));
        hR[IX_VX] = (double)(1.0f + s->scaleRight) * (double)c;
        hR[IX_VY] = (double)(1.0f + s->scaleRight) * (double)sn;
        hR[IX_SR] = (double)vGeomR;
        innovR = (double)vMeasR - ((double)(1.0f + s->scaleRight) * (double)vGeomR);
        /* 两个轮子的标准化残差都用这一拍更新前的 P，互不放大对方的 R。 */
        rL = robustWheelR(s, hL, innovL, rWheel);
        rR = robustWheelR(s, hR, innovR, rWheel);
        kalmanScalar(s, hL, innovL, rL);

        wallToBody(s->out.yawRad, s->nomVx, s->nomVy, &vForward, &vRight);
        c = cosf(s->out.yawRad);
        sn = sinf(s->out.yawRad);
        vGeomR = vForward + (wUp * 0.5f * in->trackWidthM);
        memset(h, 0, sizeof(h));
        h[IX_VX] = (double)(1.0f + s->scaleRight) * (double)c;
        h[IX_VY] = (double)(1.0f + s->scaleRight) * (double)sn;
        h[IX_SR] = (double)vGeomR;
        kalmanScalar(s, h, (double)vMeasR - ((double)(1.0f + s->scaleRight) * (double)vGeomR), rR);

        /* 前向速度几乎只由轮速写成，标度会把路程吃掉。把标度拉回 0。 */
        memset(h, 0, sizeof(h));
        h[IX_SL] = 1.0;
        kalmanScalar(s, h, -(double)s->scaleLeft,
                     (double)WALL_FUSION_R_SCALE * (double)WALL_FUSION_R_SCALE);
        memset(h, 0, sizeof(h));
        h[IX_SR] = 1.0;
        kalmanScalar(s, h, -(double)s->scaleRight,
                     (double)WALL_FUSION_R_SCALE * (double)WALL_FUSION_R_SCALE);

        s->sinceWheelS -= (1.0f / WALL_FUSION_WHEEL_HZ);
        if (s->sinceWheelS < 0.0f)
        {
            s->sinceWheelS = 0.0f;
        }
    }

    s->sinceNhcS += in->dtS;
    if (s->sinceNhcS + 1.0e-4f >= (1.0f / WALL_FUSION_NHC_HZ))
    {
        wallToBody(s->out.yawRad, s->nomVx, s->nomVy, &vForward, &vRight);
        c = cosf(s->out.yawRad);
        sn = sinf(s->out.yawRad);
        memset(h, 0, sizeof(h));
        h[IX_VX] = -(double)sn;
        h[IX_VY] = (double)c;
        kalmanScalar(s, h, -(double)vRight, (double)WALL_FUSION_R_NHC_MPS * (double)WALL_FUSION_R_NHC_MPS);
        s->sinceNhcS -= (1.0f / WALL_FUSION_NHC_HZ);
        if (s->sinceNhcS < 0.0f)
        {
            s->sinceNhcS = 0.0f;
        }
    }

    if (gravLock)
    {
        memset(h, 0, sizeof(h));
        h[IX_YAW] = 1.0;
        kalmanScalar(s, h, (double)wrapPi(yawGrav - s->out.yawRad),
                     (double)WALL_FUSION_R_YAW_RAD * (double)WALL_FUSION_R_YAW_RAD);
    }

publish:
    wallToBody(s->out.yawRad, s->nomVx, s->nomVy, &vForward, &vRight);
    s->out.vMps = vForward;
    s->out.vRightMps = vRight;
    s->out.omegaRads = s->stationary ? 0.0f : wUp;
    s->out.valid = true;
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

    s->out.xM = 0.0f;
    s->out.yM = 0.0f;
    s->nomVx = 0.0f;
    s->nomVy = 0.0f;
    memset(s->p[IX_X], 0, sizeof(s->p[IX_X]));
    memset(s->p[IX_Y], 0, sizeof(s->p[IX_Y]));
    for (int i = 0; i < WALL_FUSION_NX; i++)
    {
        s->p[i][IX_X] = 0.0;
        s->p[i][IX_Y] = 0.0;
    }
    s->p[IX_X][IX_X] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
    s->p[IX_Y][IX_Y] = (double)WALL_FUSION_P0_P_M * (double)WALL_FUSION_P0_P_M;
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
