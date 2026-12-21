/**
 * @file test_wall_fusion.c
 * @brief 墙面二维融合的宿主单测，含截图 30° 一拍
 */
#include "wall_fusion.h"
#include "wall_fusion_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI (3.14159265358979323846)
#endif

static int gFail;

static void expectTrue(const char *name, int cond)
{
    if (!cond)
    {
        fprintf(stderr, "FAIL %s\n", name);
        gFail++;
    }
}

static int nearEq(float got, float want, float tol)
{
    return fabsf(got - want) <= tol;
}

static void fillBase(wallFusionInput_t *in)
{
    memset(in, 0, sizeof(*in));
    in->dtS = 0.02f;
    in->trackWidthM = 0.36325f;
    in->wheelRadiusM = 0.020f;
    in->gearRatio = 36.0f;
    in->leftC610Sign = 1.0f;
    in->rightC610Sign = -1.0f;
    in->leftAngleValid = true;
    in->rightAngleValid = true;
    in->leftRpmValid = true;
    in->rightRpmValid = true;
}

static void accForYaw(float yawRad, float snap[3])
{
    float accRight;
    float accForward;

    /* θ=atan2(−a_右, a_前)。朝上比力在前轴，顺时针转到朝右时比力转到 −右。 */
    accRight = -WALL_FUSION_G_MPS2 * sinf(yawRad);
    accForward = WALL_FUSION_G_MPS2 * cosf(yawRad);
    snap[0] = 0.0f;
    snap[1] = 0.0f;
    snap[2] = 0.0f;
    snap[WALL_FUSION_IDX_RIGHT] = accRight / (float)WALL_FUSION_SIGN_RIGHT;
    snap[WALL_FUSION_IDX_FORWARD] = accForward / (float)WALL_FUSION_SIGN_FORWARD;
}

static void testMapAndGravity(void)
{
    float snap[3];
    float body[3];
    bool lock = false;
    float yaw = 1.0f;

    accForYaw(0.0f, snap);
    snap[WALL_FUSION_IDX_UP] = -50.0f;
    expectTrue("map", wallFusionMapBody(snap, body) == WALL_FUSION_OK);
    expectTrue("up ignored by gravity",
               wallFusionGravityFromAcc(body[0], body[1], &lock, &yaw) == WALL_FUSION_OK);
    expectTrue("level lock", lock);
    expectTrue("level yaw", nearEq(yaw, 0.0f, 1.0e-5f));

    accForYaw((float)M_PI / 2.0f, snap);
    wallFusionMapBody(snap, body);
    wallFusionGravityFromAcc(body[0], body[1], &lock, &yaw);
    expectTrue("nose right", lock && nearEq(yaw, (float)M_PI / 2.0f, 1.0e-5f));

    wallFusionGravityFromAcc(0.0f, 0.0f, &lock, &yaw);
    expectTrue("zero acc unlocks", !lock);
}

static int pSymmetric(const wallFusionState_t *s)
{
    for (int i = 0; i < WALL_FUSION_NX; i++)
    {
        for (int j = 0; j < WALL_FUSION_NX; j++)
        {
            if (fabs(s->p[i][j] - s->p[j][i]) > 1.0e-8)
            {
                return 0;
            }
        }
    }
    return 1;
}

static void testProjectionAndDs(void)
{
    const int32_t dN = 4694;
    float dsL = 0.0f;
    float dsR = 0.0f;
    float ds;

    expectTrue("ds left",
               wallFusionDsFromRotorDelta(dN, 36.0f, 1.0f, 0.020f, &dsL) == WALL_FUSION_OK);
    expectTrue("ds right",
               wallFusionDsFromRotorDelta(-dN, 36.0f, -1.0f, 0.020f, &dsR) == WALL_FUSION_OK);
    expectTrue("sides match", nearEq(dsL, dsR, 1.0e-7f));
    ds = 0.5f * (dsL + dsR);
    expectTrue("about 2 mm", fabsf(ds - 0.002f) < 2.0e-6f);
}

static void testWheelPullsForwardSpeed(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float rpm = 0.2f * 60.0f / (2.0f * (float)M_PI * 0.020f);
    int i;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    /* 匀速直线时比力仍像重力。给一个超过 GLRT 的顶轴角速度，避免被判成停车。 */
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.05f / (float)WALL_FUSION_SIGN_UP;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    in.leftOutputRpm = rpm;
    in.rightOutputRpm = rpm;
    for (i = 0; i < 50; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("wheel speed approached", s.out.valid && (s.out.vMps > 0.1f) && (s.out.vMps < 0.3f));
    expectTrue("moved along x", s.out.xM > 0.05f);
    expectTrue("right speed small", fabsf(s.out.vRightMps) < 0.05f);
    expectTrue("p symmetric after wheels", pSymmetric(&s));
}

static void testNhcPullsRight(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;

    wallFusionInit(&s);
    s.nomVy = 0.3f;
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.05f / (float)WALL_FUSION_SIGN_UP;
    for (int i = 0; i < 8; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("nhc reduced right speed", s.out.valid && (fabsf(s.out.vRightMps) < 0.05f));
    expectTrue("p symmetric after nhc", pSymmetric(&s));
}

static void testLateralNhc(void)
{
    const float yaw = 30.0f * (float)M_PI / 180.0f;
    const float ds = 0.002f;
    float dx = 1.0f;
    float dy = 1.0f;
    float c;
    float sn;
    float along;
    float side;

    expectTrue("nhc call", wallFusionLateralNhc(ds, yaw, &dx, &dy) == WALL_FUSION_OK);
    c = cosf(yaw);
    sn = sinf(yaw);
    along = (dx * c) + (dy * sn);
    side = (dx * (-sn)) + (dy * c);
    expectTrue("forward kept", nearEq(along, ds, 1.0e-7f));
    expectTrue("right removed", nearEq(side, 0.0f, 1.0e-7f));
    expectTrue("nhc rejects nan", wallFusionLateralNhc(NAN, yaw, &dx, &dy) == WALL_FUSION_EINVAL);
}

static void testGravityPullsYaw(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float yawG = 0.5f;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    accForYaw(0.0f, in.accMps2);
    wallFusionStep(&s, &in);
    expectTrue("matched gravity holds yaw", fabsf(s.out.yawRad) < 1.0e-4f);

    accForYaw(yawG, in.accMps2);
    wallFusionStep(&s, &in);
    expectTrue("yaw pulled toward gravity", (s.out.yawRad > 0.005f) && (s.out.yawRad < yawG));
    expectTrue("p symmetric after gravity", pSymmetric(&s));
}

static void testGyroSignAndWheelFallback(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    float yawAfterGyro;
    float dsL;
    float dsR;
    float dtheta;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.5f / (float)WALL_FUSION_SIGN_UP;
    wallFusionStep(&s, &in);
    wallFusionStep(&s, &in);
    yawAfterGyro = s.out.yawRad;
    expectTrue("left turn decreases theta", yawAfterGyro < -0.005f);

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = false;
    wallFusionStep(&s, &in);
    in.leftRotorCounts = 8000;
    in.rightRotorCounts = 0;
    wallFusionDsFromRotorDelta(8000, 36.0f, 1.0f, 0.020f, &dsL);
    wallFusionDsFromRotorDelta(0, 36.0f, -1.0f, 0.020f, &dsR);
    dtheta = (dsL - dsR) / in.trackWidthM;
    wallFusionStep(&s, &in);
    expectTrue("wheel yaw fallback", nearEq(s.out.yawRad, dtheta, 1.0e-5f));
    expectTrue("resid cleared", s.out.dthetaResidRads == 0.0f);
}

static void testReverseFreezeReset(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const char *reason = NULL;
    float yaw;
    float xBefore;

    wallFusionInit(&s);
    s.out.yawRad = 0.4f;
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.4f, in.accMps2);
    wallFusionStep(&s, &in);
    /* 倒车起步必须有运动证据，否则与静止空转完全相同。 */
    in.accMps2[WALL_FUSION_IDX_FORWARD] -= 0.8f / WALL_FUSION_SIGN_FORWARD;
    in.leftOutputRpm = -30.0f;
    in.rightOutputRpm = -30.0f;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    for (int i = 0; i < 8 && !(s.out.valid && (s.out.xM < 0.0f)); i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("reverse x", s.out.valid && (s.out.xM < 0.0f));

    xBefore = s.out.xM;
    yaw = s.out.yawRad;
    in.leftRpmValid = false;
    in.rightRpmValid = false;
    wallFusionStep(&s, &in);
    expectTrue("stale freezes", (!s.out.valid) && nearEq(s.out.xM, xBefore, 1.0e-7f));

    in.leftRpmValid = true;
    in.rightRpmValid = true;
    in.leftOutputRpm = 0.0f;
    in.rightOutputRpm = 0.0f;
    expectTrue("reset", wallFusionResetOrigin(&s, &in, &reason) == WALL_FUSION_OK);
    expectTrue("origin xy", (s.out.xM == 0.0f) && (s.out.yM == 0.0f));
    expectTrue("origin keeps yaw", nearEq(s.out.yawRad, yaw, 1.0e-6f));
    expectTrue("origin id", s.out.originId == 1u);

    in.leftOutputRpm = 10.0f;
    expectTrue("moving rejects reset",
               wallFusionResetOrigin(&s, &in, &reason) == WALL_FUSION_UNAVAILABLE);
}

static void testDtLatchAndJump(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;

    wallFusionInit(&s);
    s.out.xM = 1.0f;
    s.out.yawRad = 0.3f;
    fillBase(&in);
    in.dtS = 0.0f;
    in.leftAngleValid = true;
    in.rightAngleValid = true;
    in.leftRotorCounts = 100;
    in.rightRotorCounts = -100;
    wallFusionStep(&s, &in);
    expectTrue("dt0 holds pose", nearEq(s.out.xM, 1.0f, 0.0f) && nearEq(s.out.yawRad, 0.3f, 0.0f));
    expectTrue("dt0 latched", s.haveAngle && (s.lastLeftCounts == 100));

    in.dtS = 0.02f;
    in.leftRotorCounts = 100 + 200000;
    in.rightRotorCounts = -100 - 200000;
    wallFusionStep(&s, &in);
    expectTrue("jump holds x", (!s.out.valid) && nearEq(s.out.xM, 1.0f, 0.0f));
    expectTrue("jump stores counts", s.lastLeftCounts == 100 + 200000);

    for (int n = 0; n < 8; n++)
    {
        in.leftRotorCounts = s.lastLeftCounts + 100;
        in.rightRotorCounts = s.lastRightCounts - 100;
        wallFusionStep(&s, &in);
    }
    expectTrue("next count integrates", s.out.valid && (s.out.xM > 1.0f));
}

static void testStaticZvu(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float gyroUp = 0.004f;
    int i;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    in.gyroRads[WALL_FUSION_IDX_UP] = gyroUp / (float)WALL_FUSION_SIGN_UP;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    in.leftOutputRpm = 0.0f;
    in.rightOutputRpm = 0.0f;
    for (i = 0; i < 250; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("static speed near zero", s.out.valid && (fabsf(s.out.vMps) < 0.02f) &&
                                              (fabsf(s.out.vRightMps) < 0.02f));
    expectTrue("zero speed only", s.stationary && s.out.omegaRads == 0.0f);
    expectTrue("p symmetric after zupt", pSymmetric(&s));
}

static void testSpinningWheels(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 150.0f;
    accForYaw(0.0f, in.accMps2);
    wallFusionInit(&s);
    in.dtS = 0.04f;
    for (int i = 0; i < 250; ++i)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("spin holds position", s.stationary && s.out.xM == 0 && s.out.yM == 0);
    expectTrue("spin no speed", s.out.vMps == 0 && s.out.vRightMps == 0);
    s.nomVy = 0.99f * WALL_FUSION_ZVU_MAX_MPS;
    s.sinceWheelS = 0.09f;
    wallFusionStep(&s, &in);
    expectTrue("stop before wheel update", s.stationary && s.nomVy == 0 && s.out.yM == 0);
    s.nomVy = WALL_FUSION_ZVU_MAX_MPS;
    wallFusionStep(&s, &in);
    expectTrue("strict planar speed limit", !s.stationary);
    s.nomVy = 0;
    s.nomVx = 0.3f;
    wallFusionStep(&s, &in);
    expectTrue("steady cruise", !s.stationary && s.out.vMps > 0.2f);

    in.gyroRads[WALL_FUSION_IDX_UP] = 0.3f;
    in.leftOutputRpm = in.rightOutputRpm = 0;
    in.dtS = 0.05f;
    wallFusionStep(&s, &in);
    expectTrue("wait for wheel window", !s.stationary);
    s.nomVx = 0.3f;
    float x = s.out.xM;
    wallFusionStep(&s, &in);
    expectTrue("wheel stop overrides speed and gyro", s.stationary && s.out.xM == x && s.nomVx == 0);
    in.leftOutputRpm = in.rightOutputRpm = 150;
    for (int i = 0; i < 6; ++i)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("restart after stop", !s.stationary && s.out.vMps > 0.1f && pSymmetric(&s));
}

static void testWallSpinVibration(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float lever[3] = {0.03f, -0.07f, 0};
    fillBase(&in);
    wallFusionInit(&s);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    accForYaw(0, in.accMps2);
    wallFusionAlign(&s, in.accMps2, lever);
    const float x = s.out.xM;
    const float y = s.out.yM;
    for (int i = 0; i < 100; ++i)
    {
        if (i >= 10)
        {
            in.leftOutputRpm = in.rightOutputRpm = 150;
            in.gyroRads[WALL_FUSION_IDX_RIGHT] = (i % 2 ? 0.034f : -0.034f);
        }
        wallFusionStep(&s, &in);
        expectTrue("wall spin holds pose", s.stationary && s.out.valid &&
                   s.out.xM == x && s.out.yM == y && s.out.vMps == 0);
    }
    /* 17:03 空转记录中的振动峰值，合成一拍检查三个保持门槛。 */
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.0694f;
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.0112f;
    in.accMps2[WALL_FUSION_IDX_FORWARD] += 0.153f;
    wallFusionStep(&s, &in);
    expectTrue("spin peak holds pose", s.stationary && s.out.xM == x && s.out.yM == y);
    wallFusionState_t shake = s;
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.08f;
    wallFusionStep(&shake, &in);
    expectTrue("excess gyro releases hold", !shake.stationary);
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.034f;
    accForYaw(0, in.accMps2);
    wallFusionState_t turn = s;
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.02f;
    wallFusionStep(&turn, &in);
    expectTrue("yaw releases vibration hold", !turn.stationary);
    in.gyroRads[WALL_FUSION_IDX_UP] = 0;
    in.accMps2[WALL_FUSION_IDX_FORWARD] += 0.3f;
    wallFusionStep(&s, &in);
    expectTrue("acceleration releases vibration hold", !s.stationary);
}

static void testTiltedSpin(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    fillBase(&in);
    wallFusionInit(&s);
    in.dtS = 0.01f;
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 150.0f;
    in.accMps2[1] = 9.21f;
    in.accMps2[2] = -3.28f;
    for (int i = 0; i < 100; ++i)
        wallFusionStep(&s, &in);
    expectTrue("tilted spin stationary", s.stationary && !s.out.gravityLock && s.out.valid);
    in.gyroRads[0] = 0.1f;
    for (int i = 0; i < 11; ++i)
        wallFusionStep(&s, &in);
    expectTrue("110 ms burst held", s.stationary && s.out.xM == 0 && s.out.yM == 0);
    expectTrue("no gravity leakage", s.baForward == 0 && s.baRight == 0);
    for (int i = 0; i < 2; ++i)
        wallFusionStep(&s, &in);
    expectTrue("sustained motion releases", !s.stationary);
    in.leftRpmValid = in.rightRpmValid = false;
    wallFusionStep(&s, &in);
    expectTrue("missing wheels cannot confirm motion as static", !s.stationary && !s.out.valid);
}

static void testWheelIgg3RejectsSpike(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float rpm = 0.2f * 60.0f / (2.0f * (float)M_PI * 0.020f);
    const float spike = 1.5f * 60.0f / (2.0f * (float)M_PI * 0.020f);
    int i;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    in.gyroRads[WALL_FUSION_IDX_UP] = 0.05f / (float)WALL_FUSION_SIGN_UP;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    in.leftOutputRpm = rpm;
    in.rightOutputRpm = rpm;
    for (i = 0; i < 50; i++)
    {
        wallFusionStep(&s, &in);
    }
    in.leftOutputRpm = spike;
    in.rightOutputRpm = spike;
    for (i = 0; i < 6; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("igg3 keeps speed", s.out.valid && (s.out.vMps < 0.6f));
}

static void testAlignBodyOrigin(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float lever[3] = {-0.03674f, -0.073685f, -0.03820f};
    const float yaw = (float)M_PI / 2.0f;
    float snap[3];
    float c;
    float sn;
    float xBody;
    float yBody;
    float heldX;
    float heldYaw;

    wallFusionInit(&s);
    memset(snap, 0, sizeof(snap));
    expectTrue("align rejects null", wallFusionAlign(NULL, snap, lever) == WALL_FUSION_EINVAL);
    expectTrue("align waits for gravity", wallFusionAlign(&s, snap, lever) == WALL_FUSION_UNAVAILABLE);
    expectTrue("unlock leaves origin", nearEq(s.out.xM, 0.0f, 0.0f) && nearEq(s.out.yawRad, 0.0f, 0.0f));

    accForYaw(yaw, snap);
    expectTrue("align", wallFusionAlign(&s, snap, lever) == WALL_FUSION_OK);
    expectTrue("aligned yaw", nearEq(s.out.yawRad, yaw, 1.0e-5f));
    c = cosf(s.out.yawRad);
    sn = sinf(s.out.yawRad);
    xBody = s.out.xM + (lever[1] * c) - (lever[0] * sn);
    yBody = s.out.yM + (lever[1] * sn) + (lever[0] * c);
    expectTrue("body starts at origin", nearEq(xBody, 0.0f, 1.0e-5f) && nearEq(yBody, 0.0f, 1.0e-5f));
    expectTrue("imu offset by lever", (fabsf(s.out.xM) + fabsf(s.out.yM)) > 0.05f);
    expectTrue("yaw variance is gravity",
               fabs(s.p[0][0] - (double)WALL_FUSION_R_YAW_RAD * (double)WALL_FUSION_R_YAW_RAD) < 1.0e-12);

    heldX = s.out.xM;
    heldYaw = s.out.yawRad;
    accForYaw(0.0f, snap);
    expectTrue("second align keeps pose", wallFusionAlign(&s, snap, lever) == WALL_FUSION_OK);
    expectTrue("pose held", nearEq(s.out.xM, heldX, 0.0f) && nearEq(s.out.yawRad, heldYaw, 0.0f));

    fillBase(&in);
    in.imuValid = true;
    accForYaw(yaw, in.accMps2);
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    wallFusionStep(&s, &in);
    c = cosf(s.out.yawRad);
    sn = sinf(s.out.yawRad);
    xBody = s.out.xM + (lever[1] * c) - (lever[0] * sn);
    yBody = s.out.yM + (lever[1] * sn) + (lever[0] * c);
    expectTrue("one step stays near body origin", fabsf(xBody) < 0.01f && fabsf(yBody) < 0.01f);
}

static void testConfigLoad(void)
{
    wallFusionConfig_t cfg;
    const char *path =
        "/home/neptune-lindx/Data/neptune_xcar/20261214_1200-大闭环定位仿真采集/";

    expectTrue("load config", wallFusionConfigLoad("config/wall_fusion.conf", &cfg) == WALL_FUSION_OK);
    expectTrue("front lever",
               nearEq(cfg.leverImuToFrontM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToFrontM[1], 0.10819f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToFrontM[2], -0.03820f, 1.0e-6f));
    expectTrue("rear lever",
               nearEq(cfg.leverImuToRearM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToRearM[1], -0.25556f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToRearM[2], -0.03820f, 1.0e-6f));
    expectTrue("body lever",
               nearEq(cfg.leverImuToBodyM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToBodyM[1], -0.073685f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToBodyM[2], -0.03820f, 1.0e-6f));
    expectTrue("reference path", strcmp(cfg.referenceTrajectory, path) == 0);
    expectTrue("missing file", wallFusionConfigLoad("config/no_such.conf", &cfg) == WALL_FUSION_EINVAL);
}

int main(void)
{
    testMapAndGravity();
    testProjectionAndDs();
    testLateralNhc();
    testWheelPullsForwardSpeed();
    testNhcPullsRight();
    testGravityPullsYaw();
    testGyroSignAndWheelFallback();
    testReverseFreezeReset();
    testDtLatchAndJump();
    testStaticZvu();
    testSpinningWheels();
    testWallSpinVibration();
    testTiltedSpin();
    testWheelIgg3RejectsSpike();
    testAlignBodyOrigin();
    testConfigLoad();
    if (gFail != 0)
    {
        fprintf(stderr, "%d failed\n", gFail);
        return 1;
    }
    printf("ok\n");
    return 0;
}
