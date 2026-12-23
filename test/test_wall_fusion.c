/**
 * @file test_wall_fusion.c
 * @brief 墙面 XZ 融合单测。X 向右、Y 入墙、Z 向上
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

    /* θ 是 Zb 相对墙面竖直方向的顺时针夹角，正滚方向是 Xb。 */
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
    snap[WALL_FUSION_IDX_IN] = -50.0f;
    expectTrue("map", wallFusionMapBody(snap, body) == WALL_FUSION_OK);
    expectTrue("snapshot right/in/forward", body[0] == 0.0f && body[1] == -50.0f &&
                                                body[2] == WALL_FUSION_G_MPS2);
    expectTrue("normal ignored by gravity",
               wallFusionGravityFromAcc(body[0], body[2], &lock, &yaw) == WALL_FUSION_OK);
    expectTrue("level lock", lock);
    expectTrue("level yaw", nearEq(yaw, 0.0f, 1.0e-5f));

    accForYaw((float)M_PI / 2.0f, snap);
    wallFusionMapBody(snap, body);
    wallFusionGravityFromAcc(body[0], body[2], &lock, &yaw);
    expectTrue("right axis sign", nearEq(body[0], -WALL_FUSION_G_MPS2, 1.0e-5f));
    expectTrue("Zb points right", lock && nearEq(yaw, (float)M_PI / 2.0f, 1.0e-5f));

    wallFusionGravityFromAcc(0.0f, 0.0f, &lock, &yaw);
    expectTrue("zero acc unlocks", !lock);
}

static int pSymmetric(const wallFusionState_t *s)
{
    for (int i = 0; i < WALL_FUSION_NX; i++)
    {
        for (int j = 0; j < WALL_FUSION_NX; j++)
        {
            if (!isfinite(s->p[i][j]) || (i == j && s->p[i][i] < 0.0) ||
                fabs(s->p[i][j] - s->p[j][i]) > 1.0e-8)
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
    /* 匀速直线时比力仍像重力。给一个超过 GLRT 的入墙轴角速度，避免被判成停车。 */
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.05f / (float)WALL_FUSION_SIGN_IN;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    in.leftOutputRpm = rpm;
    in.rightOutputRpm = rpm;
    for (i = 0; i < 50; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("wheel speed approached", s.out.valid && (s.out.vMps > 0.1f) && (s.out.vMps < 0.3f));
    expectTrue("rolled along positive x", s.out.xM > 0.05f && s.out.yM == 0.0f);
    expectTrue("right speed small", fabsf(s.out.vRightMps) < 0.05f);
    expectTrue("p symmetric after wheels", pSymmetric(&s));
}

static void testStartupWheelBiasGate(void)
{
    const float lever[3] = {0};
    for (int sign = -1; sign <= 1; sign += 2)
    {
        wallFusionState_t s;
        wallFusionInput_t in;
        fillBase(&in);
        in.dtS = 0.01f;
        in.imuValid = true;
        in.leftAngleValid = in.rightAngleValid = false;
        accForYaw(0.0f, in.accMps2);
        wallFusionInit(&s);
        wallFusionAlign(&s, in.accMps2, lever);
        for (int i = 0; i < 150; ++i)
        {
            wallFusionStep(&s, &in);
        }
        expectTrue("stationary before startup", s.stationary);

        /* 模拟大闭环起步：IMU 先有加速脉冲，轮速从微动到明显上升晚约 0.4 s。
         * 横轴振动用于退出判静，不引入绕墙面法向的角速度。 */
        in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.1f;
        for (int i = 0; i < 100; ++i)
        {
            const float speed = i < 40 ? 0.001f : fminf(0.30f, 0.10f + 0.20f * (i - 40) / 30.0f);
            in.accMps2[WALL_FUSION_IDX_RIGHT] = i < 20 ? sign * 0.5f : 0.0f;
            in.leftOutputRpm = in.rightOutputRpm = sign * speed * 60.0f / (2.0f * (float)M_PI * in.wheelRadiusM);
            wallFusionStep(&s, &in);
        }
        expectTrue("startup follows signed wheel speed", s.out.valid && !s.stationary &&
                   sign * s.out.xM > 0.10f && nearEq(s.out.vMps, sign * 0.30f, 0.05f));
        expectTrue("startup avoids gyro bias veto", s.biasGyroRejected == 0 && pSymmetric(&s));
    }
}

static void testNhcPullsRight(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float side = (float)fmin(0.3, 0.5 * WALL_FUSION_NHC_REJECT_U * WALL_FUSION_P0_V_MPS);

    wallFusionInit(&s);
    s.nomVz = -side;
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    /* 双轮非零，避免轮端判静提前清零速度而掩盖 NHC 错误。 */
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.05f / (float)WALL_FUSION_SIGN_IN;
    wallFusionStep(&s, &in);
    expectTrue("down is right of rolling direction", s.out.vRightMps > 0.95f * side);
    for (int i = 1; i < 8; i++)
    {
        wallFusionStep(&s, &in);
    }
    expectTrue("nhc reduced right speed", s.out.valid && !s.stationary && s.nhcAccepted == 1 &&
               fabsf(s.out.vRightMps) < 0.15f * side);
    expectTrue("p symmetric after nhc", pSymmetric(&s));
}

static int sameEstimate(const wallFusionState_t *a, const wallFusionState_t *b)
{
    return a->nomVx == b->nomVx && a->nomVz == b->nomVz &&
           a->out.xM == b->out.xM && a->out.zM == b->out.zM && a->out.yawRad == b->out.yawRad &&
           a->baRight == b->baRight && a->baForward == b->baForward && a->bgIn == b->bgIn &&
           a->scaleLeft == b->scaleLeft && a->scaleRight == b->scaleRight &&
           memcmp(a->p, b->p, sizeof(a->p)) == 0;
}

/* 不提供 IMU，左右轮同速且本拍不到轮速更新时刻。对照组仅推迟这一拍 NHC。 */
static void nhcPair(wallFusionState_t *prior, wallFusionState_t *post, float yaw, float right,
                    double variance, double cross)
{
    wallFusionInput_t in;
    const double q = (double)WALL_FUSION_ACC_NOISE_MPS2 * WALL_FUSION_ACC_NOISE_MPS2;
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    /* 让预测后的速度方差恰为 variance，含小于门控方差下限的测试。 */
    if (q * in.dtS > variance * 0.1)
        in.dtS = (float)(variance * 0.1 / q);
    wallFusionInit(prior);
    prior->out.yawRad = yaw;
    prior->nomVx = -right * sinf(yaw);
    prior->nomVz = -right * cosf(yaw);
    prior->p[1][1] = prior->p[2][2] = variance - q * in.dtS;
    prior->p[1][2] = prior->p[2][1] = cross;
    *post = *prior;
    post->sinceNhcS = 1.0f / WALL_FUSION_NHC_HZ - in.dtS;
    wallFusionStep(prior, &in);
    wallFusionStep(post, &in);
    expectTrue("nhc control did not update", prior->out.valid && prior->nhcAccepted == 0 &&
               prior->nhcDownweighted == 0 && prior->nhcRejected == 0);
    expectTrue("nhc exactly one decision", post->out.valid && !post->stationary &&
               post->nhcDownweighted == 0 && post->nhcAccepted + post->nhcRejected == 1);
    if (post->nhcRejected)
    {
        expectTrue("nhc rejects without injecting or testing bias", post->nhcSuspended &&
                   !post->nhcWindowStarted && post->nhcStableS == 0 && post->biasRejected == 0 &&
                   sameEstimate(prior, post));
    }
    expectTrue("nhc finite symmetric covariance", isfinite(post->out.vRightMps) && pSymmetric(post));
}

static void testNhcGate(void)
{
    wallFusionState_t prior;
    wallFusionState_t post;
    const double r = (double)WALL_FUSION_R_NHC_MPS * WALL_FUSION_R_NHC_MPS;
    const double floorVar = WALL_FUSION_NHC_VAR_MIN;
    const double variance = fmax(2.0 * floorVar, r);
    const double sigma = sqrt(variance);
    const double limit = WALL_FUSION_NHC_REJECT_U;

    nhcPair(&prior, &post, 0, (float)(sigma * limit * 0.5), variance, 0);
    expectTrue("nhc nominal gain", post.nhcAccepted == 1 && !post.nhcSuspended &&
               nearEq(post.out.vRightMps, (float)(prior.out.vRightMps * r / (variance + r)), 1.0e-6f));

    /* σ=1/8 时默认门限可精确表示。等于门限仍原权融合，超出一个 float 即整拍剔除。 */
    const double cutoff = limit * sqrt(fmax(0.015625, floorVar));
    const float edge = (float)cutoff;
    const float speeds[] = {nextafterf(edge, 0), edge, nextafterf(edge, INFINITY)};
    for (int sign = -1; sign <= 1; sign += 2)
    {
        for (int i = 0; i < 3; ++i)
        {
            nhcPair(&prior, &post, 0, sign * speeds[i], 0.015625, 0);
            if (speeds[i] > cutoff)
                expectTrue("nhc rejects immediately above cutoff", post.nhcRejected == 1);
            else
                expectTrue("nhc nominal through cutoff", post.nhcAccepted == 1 && !post.nhcSuspended &&
                           nearEq(post.out.vRightMps, (float)(prior.out.vRightMps * r / (0.015625 + r)), 1.0e-6f));
        }
    }
    /* 残差在门限乘 sqrt(P) 和 sqrt(P+R) 之间，门控分母若误加 R 则漏拒。 */
    nhcPair(&prior, &post, 0, (float)(limit * sqrt(variance + 0.5 * r)), variance, 0);
    expectTrue("nhc uses prior variance only", post.nhcRejected == 1);

    /* 方差下限只用于判别，正常增益仍按真实先验计算。 */
    const double tiny = floorVar * 0.01;
    const float small = (float)(sqrt(floorVar) * limit * 0.5);
    nhcPair(&prior, &post, 0, small, tiny, 0);
    expectTrue("nhc floor prevents false rejection", post.nhcAccepted == 1 &&
               nearEq(post.out.vRightMps, (float)(small * r / (tiny + r)), 1.0e-6f));
    nhcPair(&prior, &post, 0, (float)(sqrt(floorVar) * limit * 1.01), tiny, 0);
    expectTrue("nhc floor still rejects large slip", post.nhcRejected == 1);

    /* θ=45° 时 HPHᵀ = variance + Pxz。两组只有互协方差符号不同。 */
    const float yaw = (float)M_PI / 4.0f;
    const float slip = (float)(sigma * limit * 1.1);
    nhcPair(&prior, &post, yaw, slip, variance, 0.75 * variance);
    expectTrue("positive cross raises gate", post.nhcRejected == 0 &&
               fabsf(post.out.vRightMps) < fabsf(prior.out.vRightMps));
    nhcPair(&prior, &post, yaw, slip, variance, -0.75 * variance);
    expectTrue("negative cross lowers gate", post.nhcRejected == 1 && post.nomVx == prior.nomVx &&
               post.nomVz == prior.nomVz);
}

static void testNhcInstanceParams(void)
{
    wallFusionInput_t in;
    wallFusionState_t tight;
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    const float due = 1.0f / WALL_FUSION_NHC_HZ - in.dtS;
    const double q = (double)WALL_FUSION_ACC_NOISE_MPS2 * WALL_FUSION_ACC_NOISE_MPS2 * in.dtS;
    wallFusionInit(&tight);
    tight.sinceNhcS = due;
    tight.nomVz = -0.125f;
    tight.p[2][2] = 0.015625 - q;
    /* 同一先验：方差触底使 u=0.5，接受时真实 P 与 R 相等。 */
    tight.nhc.varMin = 0.0625;
    tight.nhc.stdMps = 0.125f;
    tight.nhc.rejectU = 0.4;
    wallFusionState_t loose = tight;
    loose.nhc.rejectU = 0.6;
    wallFusionStep(&tight, &in);
    wallFusionStep(&loose, &in);
    expectTrue("instance rejection", tight.nhcSuspended && tight.nhcRejected == 1);
    expectTrue("instance variance floor and noise", loose.nhcAccepted == 1 &&
               nearEq(loose.out.vRightMps, 0.0625f, 1.0e-6f));

    /* 同一暂停状态，恢复窗口恰好到期，只有较宽的恢复门限允许恢复。 */
    in.imuValid = true;
    accForYaw(0, in.accMps2);
    tight.sinceNhcS = due;
    tight.nhcWindowStarted = true;
    tight.nhcStableS = 0.18;
    tight.nhc.recoveryS = 0.2;
    tight.nhc.recoveryU = 0.4;
    loose = tight;
    loose.nhc.recoveryU = 0.6;
    wallFusionStep(&tight, &in);
    wallFusionStep(&loose, &in);
    expectTrue("instance recovery threshold", tight.nhcSuspended && !tight.nhcWindowStarted);
    expectTrue("instance recovery window", !loose.nhcSuspended && loose.nhcRecovered == 1);
}

/* 运动时每 0.1 s 四拍，步长不等。0.5 s 的最后一拍注入侧向冲击。
 * 对照组在窗口左端之后直接暂停 NHC，仍逐拍使用原始 IMU、轮速和重力。 */
static void testNhcRollback(void)
{
    const float steps[] = {0.01f, 0.02f, 0.04f, 0.03f};
    const struct { double window; uint32_t keep; } cases[] = {
        {0.3, 2},   /* 保留恰好在左端的 0.2 s 更新，撤销 0.3、0.4 s */
        {0.305, 1}, /* 左端落在两拍之间，0.2 s 更新也要撤销 */
        {0.15, 3}, {0.6, 0}, {0, 4}
    };
    for (size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); ++k)
    {
        wallFusionState_t s;
        wallFusionInput_t in, samples[20];
        /* 较短窗口用小环形队列，确保触发前已发生回绕。 */
        wallFusionBuffer_t b = {.samples = samples, .capacity = cases[k].window > 0.31 ? 20 : 13};
        wallFusionInit(&s);
        s.nhc.rollbackS = cases[k].window;
        s.nhc.rejectU = 0.1;
        s.nhc.varMin = 1.0;
        s.nhc.recoveryU = 1.0;
        s.nhc.recoveryS = 0.1;
        fillBase(&in);
        in.imuValid = true;
        in.leftAngleValid = in.rightAngleValid = false;
        accForYaw(0.2f, in.accMps2);
        in.gyroRads[WALL_FUSION_IDX_IN] = 0.05f;
        const float lever[3] = {0};
        wallFusionAlign(&s, in.accMps2, lever);
        s.nomVx = 0.2f * cosf(s.out.yawRad);
        s.nomVz = -0.2f * sinf(s.out.yawRad);
        wallFusionState_t ref = s;
        ref.nhc.recoveryS = 10.0;
        double elapsed = 0.0;
        for (unsigned i = 0; i < 20; ++i)
        {
            in.dtS = steps[i % 4];
            in.leftOutputRpm = 80.0f + (i % 5);
            in.rightOutputRpm = 79.0f + (i % 7);
            accForYaw(0.2f, in.accMps2);
            in.accMps2[WALL_FUSION_IDX_IN] = i == 15 ? 15.0f : 0.0f;
            in.accMps2[WALL_FUSION_IDX_FORWARD] += i == 19 ? -6.0f : 0.12f;
            /* 首拍轮速可能晚于 NHC（等待判静窗口），按实际时间而非 NHC 次数划分回退段。 */
            elapsed += in.dtS;
            if (elapsed > 0.5 - cases[k].window + 1e-7) ref.nhcSuspended = true;
            wallFusionStep(&ref, &in);
            expectTrue("buffered step", wallFusionStepBuffered(&s, &in, &b) == WALL_FUSION_OK);
            if (i == 18)
                expectTrue("no early rollback", s.nhcAccepted == 4 && !s.nhcSuspended && s.nhcRollbacks == 0);
        }
        expectTrue("rollback matches independent propagation", sameEstimate(&s, &ref) &&
                   s.sinceWheelS == ref.sinceWheelS && s.sinceNhcS == ref.sinceNhcS &&
                   s.sinceGravityS == ref.sinceGravityS &&
                   s.out.seq == 20 && s.out.vRightMps == ref.out.vRightMps && s.out.vMps == ref.out.vMps);
        expectTrue("rollback accounts for each observation once", s.nhcAccepted == cases[k].keep &&
                   s.tiltAccRejected == 1 && ref.tiltAccRejected == 1 &&
                   s.nhcUndone == 4 - cases[k].keep && s.nhcRejected == 1 && s.nhcHeld == 0 &&
                   s.nhcRollbacks == (cases[k].window > 0) && b.count == 0);
        expectTrue("no recovery evidence from replay", s.nhcSuspended && !s.nhcWindowStarted && s.nhcStableS == 0);

        accForYaw(0.2f, in.accMps2);
        in.dtS = 0.02f;
        for (int i = 0; i < 10; ++i)
            wallFusionStepBuffered(&s, &in, &b);
        expectTrue("recovery starts a new history", !s.nhcSuspended && s.nhcRecovered == 1 &&
                   s.nhcHeld == 1 && b.count == 0 && s.nhcRollbacks == (cases[k].window > 0));
    }
}

/* 即使滑前连续两次平稳更新，回退也应从锚点的完整状态重算，
 * 与从同一时刻直接暂停 NHC 的独立参考逐项一致。 */
static void testNhcRollbackAnchorBias(void)
{
    const struct { double window; unsigned first; bool interrupt, tilt; } cases[] = {
        {0.40, 0, false, false}, {0.40, 0, false, true},
        {0.20, 10, false, false}, /* 第二次 NHC 恰好在锚点 */
        {0.18, 11, false, false}, /* 第二次 NHC 已移出窗口 */
        {0.40, 5, true, false}    /* 首个周期结束后中断历史 */
    };
    for (size_t k = 0; k < sizeof(cases) / sizeof(cases[0]); ++k)
    {
        wallFusionInput_t in, samples[20];
        wallFusionBuffer_t b = {.samples = samples, .capacity = 20};
        wallFusionState_t s;
        wallFusionInit(&s);
        s.nhc.rollbackS = cases[k].window;
        s.nhc.rejectU = 0.1;
        s.nhc.varMin = 1.0;
        s.nhc.stdMps = 0.01f;
        s.nhc.recoveryS = 10.0;
        if (!cases[k].tilt) s.tiltAccMaxMps2 = 1.0f;
        fillBase(&in);
        in.imuValid = true;
        in.leftAngleValid = in.rightAngleValid = false;
        in.leftOutputRpm = in.rightOutputRpm = 0.2f * 60.0f / (2.0f * (float)M_PI * in.wheelRadiusM);
        const float lever[3] = {0};
        accForYaw(0, in.accMps2);
        wallFusionAlign(&s, in.accMps2, lever);
        s.nomVx = 0.2f;
        s.baRight = 0.01f;
        s.baForward = -0.04f;
        s.out.seq = UINT32_MAX - 11u; /* 窗口内跨过序号回绕点 */
        wallFusionState_t ref = s;
        float bx = 0, bz = 0;
        for (unsigned i = 0; i < 20; ++i)
        {
            if (cases[k].interrupt && i == 5)
            {
                in.dtS = 0;
                wallFusionStepBuffered(&s, &in, &b);
                wallFusionStep(&ref, &in);
                in.dtS = 0.02f;
            }
            in.accMps2[0] = cases[k].tilt && i == 14 ? 0.27f : 0.02f;
            in.accMps2[2] = WALL_FUSION_G_MPS2 - 0.035f;
            if (i == 14) in.accMps2[2] -= 1.0f;
            if (i == 19) in.accMps2[2] -= 7.0f;
            if (i >= cases[k].first) ref.nhcSuspended = true;
            wallFusionStep(&ref, &in);
            expectTrue("anchor bias buffered step", wallFusionStepBuffered(&s, &in, &b) == WALL_FUSION_OK);
            if (i == 9)
            {
                bx = s.baRight;
                bz = s.baForward;
                expectTrue("two stable NHC updates change both biases", s.nhcAccepted == 2 &&
                           fabsf(bx - 0.01f) > 1e-4f && fabsf(bz + 0.04f) > 1e-3f);
            }
            if (i == 14)
                expectTrue("third NHC changes lateral bias before rollback", s.nhcAccepted == 3 && fabsf(s.baForward - bz) > 0.01f);
        }
        expectTrue("bias rollback triggered", s.nhcRollbacks == 1 && s.nhcSuspended && b.count == 0);
        expectTrue("replay starts with anchor biases and covariance", sameEstimate(&s, &ref) && pSymmetric(&s));
        if (!cases[k].first && !cases[k].tilt)
        {
            /* 本例航向为零，轮速不改侧向零偏。按锚点的 −0.04 m/s² 独立核算侧移。 */
            const double az = -0.035 - (-0.04);
            expectTrue("anchor bias drives replay from first sample", s.baForward == -0.04f &&
                       fabs(s.nomVz - (0.4 * az - 0.16)) < 1e-6 &&
                       fabs(s.out.zM - (0.08 * az - 0.02 * 0.11 - 0.14 * 0.01)) < 1e-6);
        }
    }
}

static void testNhcRollbackBoundaries(void)
{
    wallFusionInput_t in, samples[4];
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.05f;
    accForYaw(0, in.accMps2);
    for (int k = 0; k < 6; ++k)
    {
        wallFusionState_t s;
        wallFusionBuffer_t b = {.samples = samples, .capacity = 4};
        wallFusionInit(&s);
        s.nhc.rollbackS = 0.3;
        s.nomVx = 0.2f;
        wallFusionStepBuffered(&s, &in, &b);
        expectTrue("history initially populated", b.count == 1);
        wallFusionInput_t gap = in;
        switch (k)
        {
        case 0: gap.dtS = 0; break;
        case 1: gap.dtS = WALL_FUSION_DT_MAX_S + 0.01f; break;
        case 2: gap.imuValid = false; break;
        case 3: gap.leftRpmValid = false; break;
        case 4:
            gap.leftOutputRpm = gap.rightOutputRpm = 0;
            s.odoDtS = WALL_FUSION_ZV_ODT_S;
            break;
        case 5:
            gap.leftOutputRpm = gap.rightOutputRpm = 0;
            expectTrue("buffered origin reset", wallFusionResetOrigin(&s, &gap, NULL) == WALL_FUSION_OK);
            break;
        }
        if (k != 5) wallFusionStepBuffered(&s, &gap, &b);
        if (k == 1)
        {
            for (int i = 0; i < 10; ++i)
            {
                wallFusionStepBuffered(&s, &in, &b);
                expectTrue("wheel bridge never enters rollback history", b.count == 0);
            }
            expectTrue("stable bridge ends before history restarts", !s.imuRecovering);
        }
        wallFusionStepBuffered(&s, &in, &b);
        expectTrue("history cannot cross discontinuity", b.count == 1 && b.anchor.out.originId == s.out.originId);
    }

    wallFusionState_t s;
    wallFusionBuffer_t tiny = {.samples = samples, .capacity = 1};
    wallFusionInit(&s);
    s.nhc.rollbackS = 0.3;
    expectTrue("rollback requires storage", wallFusionStepBuffered(&s, &in, NULL) == WALL_FUSION_EINVAL);
    wallFusionStepBuffered(&s, &in, &tiny);
    wallFusionState_t before = s;
    expectTrue("buffer full must not advance filter",
               wallFusionStepBuffered(&s, &in, &tiny) == WALL_FUSION_UNAVAILABLE &&
               sameEstimate(&s, &before) && s.out.seq == before.out.seq);
    s.nhc.rollbackS = 0.2;
    expectTrue("changing window starts new history", wallFusionStepBuffered(&s, &in, &tiny) == WALL_FUSION_OK &&
               tiny.count == 1 && tiny.anchor.nhc.rollbackS == 0.2);
    s.tiltAccMaxMps2 = 11.0f;
    expectTrue("changing tilt limit starts new history", wallFusionStepBuffered(&s, &in, &tiny) == WALL_FUSION_OK &&
               tiny.count == 1 && tiny.anchor.tiltAccMaxMps2 == s.tiltAccMaxMps2);
    s.wheelIgg3K0 = 2.0;
    expectTrue("changing wheel K0 starts new history", wallFusionStepBuffered(&s, &in, &tiny) == WALL_FUSION_OK &&
               tiny.count == 1 && tiny.anchor.wheelIgg3K0 == s.wheelIgg3K0);
    s.wheelIgg3K1 = 8.0;
    expectTrue("changing wheel K1 starts new history", wallFusionStepBuffered(&s, &in, &tiny) == WALL_FUSION_OK &&
               tiny.count == 1 && tiny.anchor.wheelIgg3K1 == s.wheelIgg3K1);
    s.nhc.rollbackS = 0;
    expectTrue("disabled rollback needs no storage", wallFusionStepBuffered(&s, &in, NULL) == WALL_FUSION_OK);
}

static void testNhcCadence(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float period = 1.0f / WALL_FUSION_NHC_HZ;
    fillBase(&in);
    in.dtS = period / 5.0f;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    wallFusionInit(&s);
    s.nomVz = (float)(WALL_FUSION_NHC_REJECT_U * sqrt(1.0 + WALL_FUSION_NHC_VAR_MIN));
    s.sinceNhcS = period - in.dtS;
    wallFusionStep(&s, &in);
    expectTrue("rejection consumes period", s.nhcRejected == 1 && fabsf(s.sinceNhcS) < 1.0e-6f);
    s.nomVz = 0.0f;
    for (int i = 0; i < 4; ++i)
        wallFusionStep(&s, &in);
    expectTrue("no immediate retry", s.nhcSuspended && s.nhcAccepted == 0 &&
               s.nhcDownweighted == 0 && s.nhcRejected == 1);
    wallFusionStep(&s, &in);
    expectTrue("missing IMU holds even at zero residual", s.nhcSuspended && !s.nhcWindowStarted &&
               s.nhcHeld == 1 && s.nhcAccepted == 0 && s.nhcRejected == 1);

    in.leftOutputRpm = in.rightOutputRpm = 0.0f;
    s.odoDtS = WALL_FUSION_ZV_ODT_S;
    s.sinceNhcS = period - in.dtS;
    wallFusionStep(&s, &in);
    expectTrue("stationary skips nhc", s.stationary && s.sinceNhcS == 0 && s.nhcSuspended &&
               s.nhcHeld == 1 && s.nhcAccepted == 0);
    in.imuValid = true;
    accForYaw(0, in.accMps2);
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    s.nomVx = in.leftOutputRpm * (2.0f * (float)M_PI / 60.0f) * in.wheelRadiusM;
    /* 首拍只标记起点。选取采样相位，让窗口终点落在两个 NHC 周期之间，
     * 与两侧到期时刻至少相隔 1/4 周期，即使窗口不是周期的整数倍。 */
    const double window = WALL_FUSION_NHC_RECOVERY_S;
    const float first = period * (fmod(window, period) < 0.5 * period ? 0.25f : 0.75f);
    const uint32_t cycles = (uint32_t)floor((first + window) / period);
    const uint32_t held = s.nhcHeld + cycles;
    for (uint32_t i = 0; i < cycles; ++i)
    {
        in.dtS = first;
        wallFusionStep(&s, &in);
        if (i == 0)
            expectTrue("first quiet sample starts clock", s.nhcWindowStarted && s.nhcStableS == 0.0);
        in.dtS = period - first;
        wallFusionStep(&s, &in);
    }
    const double elapsed = cycles * (double)period - first;
    expectTrue("actual sample time before recovery", s.nhcSuspended && s.nhcWindowStarted &&
               fabs(s.nhcStableS - elapsed) < 1.0e-6 && s.nhcHeld == held && s.nhcRecovered == 0);
    in.dtS = (float)(window - elapsed);
    wallFusionStep(&s, &in);
    expectTrue("stable but nhc not due", s.nhcSuspended && fabs(s.nhcStableS - window) < 1.0e-6 &&
               s.nhcRecovered == 0 && s.nhcHeld == held);
    in.dtS = period - in.dtS;
    wallFusionStep(&s, &in);
    expectTrue("recovery replaces one nhc", !s.nhcSuspended && !s.nhcWindowStarted && s.nhcStableS == 0 &&
               s.nhcRecovered == 1 && s.nhcHeld == held && s.nhcAccepted == 0);
    in.dtS = period / 5.0f;
    for (int i = 0; i < 5; ++i)
        wallFusionStep(&s, &in);
    expectTrue("nhc resumes once after recovery", !s.stationary && s.nhcAccepted == 1 &&
               s.nhcDownweighted == 0 && s.nhcRejected == 1 && s.nhcRecovered == 1 && pSymmetric(&s));
}

static void testNhcRecoveryThreshold(void)
{
    wallFusionInput_t in;
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    accForYaw(0, in.accMps2);
    /* θ=0，侧速标准差取 1/8，使默认恢复边界可用 float 精确表达。 */
    const double q = (double)WALL_FUSION_ACC_NOISE_MPS2 * WALL_FUSION_ACC_NOISE_MPS2 * in.dtS;
    const double limit = WALL_FUSION_NHC_RECOVERY_U * sqrt(fmax(0.015625, WALL_FUSION_NHC_VAR_MIN));
    const float edge = (float)limit;
    const float speeds[] = {nextafterf(edge, 0), edge, nextafterf(edge, INFINITY)};
    for (int i = 0; i < 3; ++i)
    {
        wallFusionState_t s;
        wallFusionInit(&s);
        s.nhcSuspended = true;
        s.nomVx = 0.2f;
        s.nomVz = (i == 0) ? -speeds[i] : speeds[i];
        s.p[2][2] = 0.015625 - q;
        s.p[6][6] = 0;
        wallFusionState_t control = s;
        s.sinceNhcS = 1.0f / WALL_FUSION_NHC_HZ - in.dtS;
        wallFusionStep(&s, &in);
        wallFusionStep(&control, &in);
        expectTrue("strict independent recovery threshold", s.nhcWindowStarted == (speeds[i] < limit));
        expectTrue("held skips measurement", s.nhcHeld == 1 && s.nhcSuspended &&
                   s.nhcRejected == 0 && s.nhcAccepted == 0 && s.nhcDownweighted == 0 &&
                   s.nomVz == control.nomVz && memcmp(s.p, control.p, sizeof(s.p)) == 0);
    }
}

static void testNhcRecoveryInterruptions(void)
{
    wallFusionInput_t in;
    wallFusionState_t base;
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    accForYaw(0, in.accMps2);
    wallFusionInit(&base);
    base.nhcSuspended = true;
    base.nomVx = 0.2f;
    wallFusionStep(&base, &in);
    wallFusionStep(&base, &in);
    expectTrue("recovery active between nhc cycles", base.nhcWindowStarted &&
               fabs(base.nhcStableS - in.dtS) < 1.0e-7 && base.nhcHeld == 0);

    /* 这些中断全部发生在下一次 NHC 周期之前。 */
    for (int k = 0; k < 7; ++k)
    {
        wallFusionState_t s = base;
        wallFusionInput_t gap = in;
        switch (k)
        {
        case 0: gap.imuValid = false; break;
        case 1: gap.dtS = 0; break;
        case 2: gap.dtS = -0.01f; break;
        case 3: gap.dtS = WALL_FUSION_DT_MAX_S + 0.01f; break;
        case 4: gap.leftRpmValid = false; break;
        case 5:
            gap.leftOutputRpm = gap.rightOutputRpm = 0;
            s.odoDtS = WALL_FUSION_ZV_ODT_S;
            break;
        case 6:
            s.nomVz = (float)(2.0 * WALL_FUSION_NHC_RECOVERY_U);
            break;
        }
        wallFusionStep(&s, &gap);
        expectTrue("interruption cancels window only", s.nhcSuspended && !s.nhcWindowStarted &&
                   s.nhcStableS == 0 && s.nhcHeld == 0 && s.nhcRecovered == 0);
        s.nomVx = 0.2f;
        s.nomVz = 0;
        if (k == 3)
        {
            for (int i = 0; i < 10; ++i)
                wallFusionStep(&s, &in);
            expectTrue("wheel bridge cannot qualify NHC recovery", !s.imuRecovering &&
                       s.nhcSuspended && !s.nhcWindowStarted && !s.nhcStableS && !s.nhcRecovered);
        }
        wallFusionStep(&s, &in);
        expectTrue("restart from first quiet sample", s.nhcSuspended && s.nhcWindowStarted &&
                   s.nhcStableS == 0 && s.nhcRecovered == 0);
    }
}

/* 将协方差的速度、位置行列转到滚动、侧向基，检验与其余状态的交叉项。 */
static void bodyCovariance(const wallFusionState_t *s, double p[][WALL_FUSION_NX])
{
    const double c = cos(s->out.yawRad);
    const double sn = sin(s->out.yawRad);
    memcpy(p, s->p, sizeof(s->p));
    for (int k = 1; k <= 3; k += 2)
    {
        for (int i = 0; i < WALL_FUSION_NX; ++i)
        {
            const double x = p[k][i], z = p[k + 1][i];
            p[k][i] = c * x - sn * z;
            p[k + 1][i] = -sn * x - c * z;
        }
        for (int i = 0; i < WALL_FUSION_NX; ++i)
        {
            const double x = p[i][k], z = p[i][k + 1];
            p[i][k] = c * x - sn * z;
            p[i][k + 1] = -sn * x - c * z;
        }
    }
}

/* 让滚向和侧向相关，轮速与标度都有新息。只到轮速周期，不触发倾角或 NHC 更新。 */
static void testWheelGainDuringSlip(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        wallFusionInput_t in;
        wallFusionState_t pred;
        fillBase(&in);
        in.leftAngleValid = in.rightAngleValid = false;
        in.leftOutputRpm = in.rightOutputRpm = sign * 140.0f;
        wallFusionInit(&pred);
        pred.out.yawRad = sign * 0.6f;
        wallFusionRotateXZ(pred.out.yawRad, sign * 0.15f, 0.08f, &pred.nomVx, &pred.nomVz);
        pred.out.xM = 0.7f;
        pred.out.zM = -1.1f;
        pred.baForward = -0.04f;
        pred.p[1][1] = 0.006;
        pred.p[2][2] = 0.030;
        pred.p[1][0] = pred.p[0][1] = 0.002;
        pred.p[1][3] = pred.p[3][1] = 0.004;
        pred.p[1][5] = pred.p[5][1] = 0.001;
        pred.p[1][6] = pred.p[6][1] = 0.001;
        pred.p[2][8] = pred.p[8][2] = 0.001;
        pred.p[2][9] = pred.p[9][2] = -0.001;
        pred.p[6][8] = pred.p[8][6] = 0.0002;
        pred.scaleLeft = 0.02f;
        pred.scaleRight = -0.01f;
        wallFusionState_t normal = pred;
        normal.sinceWheelS = 1.0f / WALL_FUSION_WHEEL_HZ - in.dtS;
        wallFusionState_t slip = normal;
        slip.nhcSuspended = true;
        /* 去掉航向互相关，得到不会因左轮更新而转轴的常规滚向对照。 */
        wallFusionState_t fixed = normal;
        fixed.p[1][0] = fixed.p[0][1] = 0;
        /* 若先用未受限的增益检查零偏，Zb 的越界候选会误拒整条轮速观测。 */
        wallFusionState_t limit = slip;
        limit.baForward = sign * WALL_FUSION_BA_MAX_MPS2;
        wallFusionStep(&pred, &in);
        wallFusionStep(&normal, &in);
        wallFusionStep(&fixed, &in);
        wallFusionStep(&slip, &in);
        wallFusionStep(&limit, &in);

        const double c = cos(pred.out.yawRad), sn = sin(pred.out.yawRad);
        const double dx = slip.out.xM - pred.out.xM, dz = slip.out.zM - pred.out.zM;
        expectTrue("ordinary wheel gain couples speeds", fabsf(normal.out.vRightMps - pred.out.vRightMps) > 0.01f);
        expectTrue("ordinary wheel gain couples yaw, side position and bias",
                   fabsf(normal.out.yawRad - pred.out.yawRad) > 1e-3f &&
                   fabs(sn * (normal.out.xM - pred.out.xM) + c * (normal.out.zM - pred.out.zM)) > 1e-3 &&
                   sign * (normal.baForward - pred.baForward) > 1e-4f);
        expectTrue("slip wheels preserve yaw and lateral bias", slip.out.yawRad == pred.out.yawRad &&
                   slip.baForward == pred.baForward && slip.biasRejected == 0);
        expectTrue("protected bias cannot veto rolling correction", !limit.biasRejected &&
                   limit.baForward == sign * WALL_FUSION_BA_MAX_MPS2 && limit.out.vMps == slip.out.vMps);
        expectTrue("slip wheels correct position only along roll",
                   fabs(sn * dx + c * dz) < 1e-6 && fabs(c * dx - sn * dz) > 1e-3);
        expectTrue("slip wheels preserve nonzero lateral speed", slip.nhcSuspended &&
                   nearEq(slip.out.vRightMps, -0.08f, 1e-6f));
        expectTrue("slip wheels still correct rolling speed, bias and scale",
                   sign * (slip.out.vMps - pred.out.vMps) > 0.05f &&
                   nearEq(slip.out.vMps, fixed.out.vMps, 1e-6f) &&
                   fabsf(slip.baRight - pred.baRight) > 1e-4f &&
                   fabsf(slip.scaleLeft) < fabsf(pred.scaleLeft) && fabsf(slip.scaleRight) < fabsf(pred.scaleRight));

        double before[WALL_FUSION_NX][WALL_FUSION_NX], after[WALL_FUSION_NX][WALL_FUSION_NX];
        bodyCovariance(&pred, before);
        bodyCovariance(&slip, after);
        /* 航向、侧速、侧向位置和 Zb 零偏的增益全为零，对应 4×4 子块必须保持预测值。 */
        bool preserved = true;
        for (int i = 0; i <= 6; i += 2)
            for (int j = 0; j <= 6; j += 2)
                preserved = preserved && fabs(after[i][j] - before[i][j]) < 1e-10;
        expectTrue("slip Joseph update preserves protected block", preserved);
        expectTrue("slip Joseph update corrects roll and cross covariance",
                   after[1][1] < before[1][1] && after[3][3] < before[3][3] &&
                   fabs(after[1][2]) < fabs(before[1][2]) && pSymmetric(&slip));
    }
}

static void testNhcRecoveryState(void)
{
    wallFusionInput_t in;
    wallFusionState_t s;
    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    s.nhcSuspended = s.nhcWindowStarted = true;
    /* 本拍正好达到恢复时长，且 NHC 到期。 */
    s.nhcStableS = WALL_FUSION_NHC_RECOVERY_S - (double)in.dtS;
    s.out.yawRad = 0.6f;
    s.out.xM = 1.0f;
    s.out.zM = -0.7f;
    s.baRight = 0.01f;
    s.baForward = -0.02f;
    s.bgIn = 0.002f;
    s.nomVx = 0.25f;
    s.nomVz = -0.18f;
    s.p[1][1] = 0.04;
    s.p[2][2] = 0.12;
    s.p[1][2] = s.p[2][1] = -0.01;
    s.p[1][3] = s.p[3][1] = 0.006;
    s.p[6][6] = 0.01;
    s.p[6][4] = s.p[4][6] = -0.003;
    /* 恢复拍轮速仍受限，重力可改航向。对照组仅推迟 NHC，提供重置前最终状态。 */
    s.zvFill = WALL_FUSION_ZV_WS;
    s.sinceWheelS = 1.0f / WALL_FUSION_WHEEL_HZ - in.dtS;
    accForYaw(0.62f, in.accMps2);
    s.sinceGravityS = 1.0f / WALL_FUSION_GRAVITY_HZ - in.dtS;
    wallFusionState_t control = s;
    s.sinceNhcS = 1.0f / WALL_FUSION_NHC_HZ - in.dtS;
    wallFusionState_t early = s;
    early.nhcStableS -= 0.0001;
    wallFusionStep(&control, &in);
    wallFusionStep(&early, &in);
    wallFusionStep(&s, &in);
    expectTrue("no recovery 0.1 ms early", early.nhcSuspended && early.nhcHeld == 1 &&
               early.nhcRecovered == 0 && early.baForward == control.baForward);
    expectTrue("recovery fixture excited", control.nhcSuspended && control.sinceWheelS < 1e-6f &&
               fabsf(control.out.vRightMps) > 0.001f &&
               fabsf(control.out.yawRad - 0.6f) > 0.005f && control.baForward != 0);
    expectTrue("reset only side speed and Zb bias", s.nhcRecovered == 1 && !s.nhcSuspended &&
               s.baForward == 0 && fabsf(s.out.vRightMps) < 1.0e-6f &&
               fabsf(s.nomVx * sinf(s.out.yawRad) + s.nomVz * cosf(s.out.yawRad)) < 1.0e-6f &&
               nearEq(s.out.vMps, control.out.vMps, 1.0e-6f));
    expectTrue("recovery preserves pose and remaining estimates", s.out.xM == control.out.xM &&
               s.out.zM == control.out.zM && s.out.yawRad == control.out.yawRad &&
               s.baRight == control.baRight && s.bgIn == control.bgIn &&
               s.scaleLeft == control.scaleLeft && s.scaleRight == control.scaleRight);

    double before[WALL_FUSION_NX][WALL_FUSION_NX], after[WALL_FUSION_NX][WALL_FUSION_NX];
    bodyCovariance(&control, before);
    bodyCovariance(&s, after);
    const double v0 = (double)WALL_FUSION_P0_V_MPS * WALL_FUSION_P0_V_MPS;
    const double b0 = (double)WALL_FUSION_P0_BA_MPS2 * WALL_FUSION_P0_BA_MPS2;
    for (int i = 0; i < WALL_FUSION_NX; ++i)
    {
        for (int j = 0; j < WALL_FUSION_NX; ++j)
        {
            double want = before[i][j];
            if (i == 2 || j == 2) want = i == j ? v0 : 0.0;
            if (i == 6 || j == 6) want = i == j ? b0 : 0.0;
            expectTrue("only lateral and Zb rows reset", fabs(after[i][j] - want) < 1.0e-7);
        }
    }
    expectTrue("finite symmetric recovery covariance", pSymmetric(&s));
}

/* θ=0 时 NHC 只观测 −Vz。由目标修正量反算互协方差，
 * Δb = −P[b,Vz]·Vz / (P[Vz,Vz] + Qz + R)。保持初始协方差正定。 */
static void testBiasGate(void)
{
    wallFusionInput_t in;
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 80.0f;
    const double qz = (double)WALL_FUSION_ACC_NOISE_MPS2 * WALL_FUSION_ACC_NOISE_MPS2 * in.dtS;
    const double r = (double)WALL_FUSION_R_NHC_MPS * WALL_FUSION_R_NHC_MPS;
    const float due = 1.0f / WALL_FUSION_NHC_HZ - in.dtS;

    for (int i = 0; i < 3; ++i)
    {
        const int b = 5 + i; /* baRight、baForward、bgIn */
        const double limit = i == 2 ? WALL_FUSION_BG_MAX_RADPS : WALL_FUSION_BA_MAX_MPS2;
        for (int sign = -1; sign <= 1; sign += 2)
        {
            for (int jump = 0; jump <= 1; ++jump)
            {
                wallFusionState_t s;
                wallFusionInit(&s);
                float *bias[] = {&s.baRight, &s.baForward, &s.bgIn};
                /* 小步穿过绝对门限，或大步从 −0.9 倍跳到 +0.9 倍而不穿过绝对门限。 */
                const double small = sign * limit * 1.0e-5;
                const double delta = jump ? sign * limit * 1.8 : small;
                const float initial = (float)(sign * limit * (jump ? -0.9 : 1.0 - 5.0e-6));
                *bias[i] = initial;
                const double var = s.p[2][2] + qz;
                /* 两个方向都在侧速门限内，确保只检验零偏保护。 */
                const double u = 0.5 * WALL_FUSION_NHC_REJECT_U;
                s.nomVz = (float)(-sign * u * sqrt(fmax(var, WALL_FUSION_NHC_VAR_MIN)));
                const double cross = -delta * (var + r) / s.nomVz;
                s.p[2][b] = s.p[b][2] = cross;
                s.p[b][b] += cross * cross / s.p[2][2];

                /* 放大相同残差至检测门限的 1.1 倍。硬剔除应先于候选零偏检查。 */
                wallFusionState_t slip = s;
                slip.nomVz *= 2.2f;
                wallFusionState_t skipped = slip;
                slip.sinceNhcS = due;
                wallFusionStep(&skipped, &in);
                wallFusionStep(&slip, &in);
                expectTrue("slip skips bias correction", slip.nhcSuspended && slip.nhcRejected == 1 &&
                           slip.nhcDownweighted == 0 && slip.biasRejected == 0 && sameEstimate(&slip, &skipped));

                wallFusionState_t control = s;
                s.sinceNhcS = due;
                wallFusionStep(&control, &in);
                wallFusionStep(&s, &in);
                expectTrue("bias veto counts once", s.out.valid && s.biasRejected == 1 &&
                           s.biasAccelRejected == (uint32_t)(i < 2) && s.biasGyroRejected == (uint32_t)(i == 2) &&
                           s.nhcRejected == 1 && s.nhcAccepted == 0 && s.nhcDownweighted == 0);
                expectTrue("bias veto preserves state and covariance", sameEstimate(&s, &control));
                expectTrue("bias veto alone does not suspend nhc", !s.nhcSuspended);

                /* 同一互协方差，将下一次侧速残差降低至全权区并朝零修正。 */
                const double recovery = jump ? small : -0.05 * small;
                s.nomVz = (float)(-recovery * (var + qz + r) / cross);
                s.sinceNhcS = due;
                wallFusionStep(&s, &in);
                expectTrue("small correction after bias veto", s.biasRejected == 1 &&
                           s.nhcRejected == 1 && s.nhcAccepted == 1 && s.nhcDownweighted == 0 &&
                           fabsf(*bias[i]) < fabsf(initial) &&
                           nearEq(*bias[i], initial + (float)recovery, (float)(limit * 1.0e-6)) && pSymmetric(&s));
            }
        }
    }
}

static void testStationaryBiasGate(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    wallFusionInit(&s);
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    s.aligned = true;
    s.out.xM = 1.25f;
    s.out.zM = -0.75f;
    s.out.yawRad = 0.4f;
    s.nomVx = 0.2f;
    s.nomVz = -0.25f;
    s.odoDtS = WALL_FUSION_ZV_ODT_S;

    /* 零速 X 正常，零速 Z 同时导致加计和陀螺零偏越界，仍只拒绝一个标量。 */
    const double vzVar = s.p[2][2];
    for (int b = 5; b <= 7; ++b)
    {
        const double cross = 5.0 * (b == 7 ? WALL_FUSION_BG_MAX_RADPS : WALL_FUSION_BA_MAX_MPS2);
        s.p[b][2] = s.p[2][b] = cross;
        s.p[b][b] += 3.0 * cross * cross / vzVar;
    }
    wallFusionStep(&s, &in);
    expectTrue("one scalar veto across sensors", s.biasRejected == 1 &&
               s.biasAccelRejected == 1 && s.biasGyroRejected == 1);
    expectTrue("zero speed veto keeps prior X update", s.p[1][1] < vzVar && s.p[2][2] >= vzVar &&
               s.baRight == 0 && s.baForward == 0 && s.bgIn == 0 && pSymmetric(&s));
    expectTrue("stationary lock survives bias veto", s.out.valid && s.stationary &&
               s.out.xM == 1.25f && s.out.zM == -0.75f && s.out.yawRad == 0.4f &&
               s.nomVx == 0 && s.nomVz == 0 && s.out.vMps == 0 && s.out.vRightMps == 0 &&
               s.nhcAccepted == 0 && s.nhcDownweighted == 0 && s.nhcRejected == 0);

    /* 相同的候选修正量夹在增量上下限之间。改变互协方差和创新，
     * 让 |K|·sqrt(S) 的自适应判据分别放行和拒绝。 */
    const double step = sqrt(WALL_FUSION_BA_STEP_MIN_MPS2 * WALL_FUSION_BA_STEP_MAX_MPS2);
    const double sigma = sqrt(vzVar + (double)WALL_FUSION_ACC_NOISE_MPS2 * WALL_FUSION_ACC_NOISE_MPS2 * in.dtS +
                              (double)WALL_FUSION_R_ZVU_MPS * WALL_FUSION_R_ZVU_MPS);
    for (int reject = 0; reject <= 1; ++reject)
    {
        wallFusionInit(&s);
        s.aligned = true;
        s.odoDtS = WALL_FUSION_ZV_ODT_S;
        const double u = WALL_FUSION_BIAS_GATE_SIGMA * (reject ? 1.25 : 0.75);
        s.nomVz = (float)(-u * sigma);
        s.p[5][2] = s.p[2][5] = step * sigma / u;
        s.p[5][5] += s.p[5][2] * s.p[5][2] / vzVar;
        wallFusionStep(&s, &in);
        expectTrue("adaptive bias threshold", s.biasRejected == (uint32_t)reject &&
                   nearEq(s.baRight, reject ? 0.0f : (float)step, 1.0e-6f) && s.stationary && pSymmetric(&s));
    }
}

static void testLateralNhc(void)
{
    const float yaw = 30.0f * (float)M_PI / 180.0f;
    const float ds = 0.002f;
    float dx = 1.0f;
    float dz = 1.0f;
    float c;
    float sn;
    float along;
    float side;

    expectTrue("nhc call", wallFusionLateralNhc(ds, yaw, &dx, &dz) == WALL_FUSION_OK);
    c = cosf(yaw);
    sn = sinf(yaw);
    along = (dx * c) - (dz * sn);
    side = -(dx * sn) - (dz * c);
    expectTrue("forward kept", nearEq(along, ds, 1.0e-7f));
    expectTrue("right removed", nearEq(side, 0.0f, 1.0e-7f));
    expectTrue("30 deg right and down", nearEq(dx, 0.00173205f, 1.0e-7f) && nearEq(dz, -0.001f, 1.0e-7f));
    expectTrue("positive yaw rolls down", wallFusionLateralNhc(ds, (float)M_PI / 2, &dx, &dz) == WALL_FUSION_OK &&
                                              fabsf(dx) < 1.0e-7f && nearEq(dz, -ds, 1.0e-7f));
    expectTrue("negative yaw rolls up", wallFusionLateralNhc(ds, -(float)M_PI / 2, &dx, &dz) == WALL_FUSION_OK &&
                                            fabsf(dx) < 1.0e-7f && nearEq(dz, ds, 1.0e-7f));
    expectTrue("reverse left", wallFusionLateralNhc(-ds, 0, &dx, &dz) == WALL_FUSION_OK &&
                                   dx == -ds && dz == 0);
    expectTrue("nhc rejects nan", wallFusionLateralNhc(NAN, yaw, &dx, &dz) == WALL_FUSION_EINVAL);
}

static void testAngledGravityAndCovariance(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float yaw = (float)M_PI / 6.0f;
    const float speed = 0.3f;

    wallFusionInit(&s);
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    in.imuValid = true;
    accForYaw(yaw, in.accMps2);
    /* 让车保持运动，且在首个轮速和 NHC 更新前单独检查预测。 */
    s.out.yawRad = yaw;
    s.nomVx = speed * cosf(yaw);
    s.nomVz = -speed * sinf(yaw);
    in.accMps2[WALL_FUSION_IDX_IN] = 5.0f;
    wallFusionStep(&s, &in);
    expectTrue("gravity removed at 30 deg", s.out.gravityLock && !s.stationary &&
               nearEq(s.nomVx, speed * cosf(yaw), 1.0e-6f) && nearEq(s.nomVz, -speed * sinf(yaw), 1.0e-6f));
    expectTrue("normal not integrated", s.out.yM == 0.0f && nearEq(s.out.vMps, speed, 1.0e-6f) &&
               fabsf(s.out.vRightMps) < 1.0e-6f);
    /* 误差状态顺序 θ、Vx、Vz、X、Z、baX、baZ、bgY、sL、sR。 */
    expectTrue("yaw and inward gyro bias anticorrelated", s.p[0][7] < 0);
    expectTrue("tilt leaks gravity to x", s.p[1][0] > 0 && fabs(s.p[2][0]) < 1.0e-8);
    expectTrue("rotated acceleration bias signs", s.p[1][5] < 0 && s.p[1][6] < 0 &&
                                                    s.p[2][5] > 0 && s.p[2][6] < 0);
    expectTrue("p symmetric after inclined motion", pSymmetric(&s));

    /* 车身倾斜 30°，墙面向下加速度 1 m/s²。比力方向不变，模长减小。 */
    wallFusionInit(&s);
    s.out.yawRad = yaw;
    in.accMps2[0] = -(WALL_FUSION_G_MPS2 - 1.0f) * sinf(yaw);
    in.accMps2[2] = (WALL_FUSION_G_MPS2 - 1.0f) * cosf(yaw);
    wallFusionStep(&s, &in);
    expectTrue("downward acceleration only changes Z",
               s.out.valid && fabsf(s.nomVx) < 1.0e-6f && nearEq(s.nomVz, -in.dtS, 1.0e-6f) &&
               fabsf(s.out.xM) < 1.0e-6f && nearEq(s.out.zM, -0.5f * in.dtS * in.dtS, 1.0e-6f));
}

static void testVerticalTravel(void)
{
    /* +90° 时 Xb 指向墙下。以已知匀速走 2.5 s，正滚掉高 75 cm，反滚升高 75 cm。 */
    for (int sign = -1; sign <= 1; sign += 2)
    {
        wallFusionState_t s;
        wallFusionInput_t in;
        const float speed = sign * 0.3f;
        wallFusionInit(&s);
        fillBase(&in);
        in.imuValid = true;
        in.leftAngleValid = in.rightAngleValid = false;
        in.leftOutputRpm = in.rightOutputRpm = speed * 60.0f / (2.0f * (float)M_PI * in.wheelRadiusM);
        s.out.yawRad = (float)M_PI / 2.0f;
        s.nomVz = -speed;
        accForYaw(s.out.yawRad, in.accMps2);
        for (int i = 0; i < 125; i++)
        {
            wallFusionStep(&s, &in);
        }
        expectTrue("vertical speed follows wheel sign", s.out.valid && !s.stationary &&
                   nearEq(s.out.vMps, speed, 1.0e-5f) && fabsf(s.out.vRightMps) < 1.0e-5f);
        expectTrue("vertical travel 75 cm", nearEq(s.out.zM, -sign * 0.75f, 1.0e-5f) &&
                   fabsf(s.out.xM) < 1.0e-5f && s.out.yM == 0);
        expectTrue("p symmetric after vertical travel", pSymmetric(&s));
    }
}

static void testGravityCadence(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float yawG = 0.1f;

    wallFusionInit(&s);
    fillBase(&in);
    in.dtS = 0.01f;
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 100.0f;
    s.nomVx = 0.2f;
    s.nhcSuspended = true;
    s.nhc.recoveryS = 10.0;
    accForYaw(0.0f, in.accMps2);
    wallFusionStep(&s, &in);
    expectTrue("matched gravity holds yaw", fabsf(s.out.yawRad) < 1.0e-4f);

    /* 前九拍是水平，只有第十拍倾角改变。 */
    for (int i = 2; i <= 9; ++i)
    {
        wallFusionStep(&s, &in);
        expectTrue("prediction before gravity due", s.out.gravityLock &&
                   s.out.yawRad == 0.0f && s.out.xM > 0.0f);
    }
    /* 到期拍墙内比力失锁时，不能沿用前九拍的重力方向或锁定状态。 */
    wallFusionState_t unlocked = s, skipped = s;
    skipped.sinceGravityS = 0.0f;
    in.accMps2[2] = 0.5f * WALL_FUSION_G_MPS2;
    wallFusionStep(&unlocked, &in);
    wallFusionStep(&skipped, &in);
    expectTrue("instantaneous gravity loss skips update", !unlocked.out.gravityLock &&
               sameEstimate(&unlocked, &skipped) && unlocked.sinceGravityS < 1e-6f);

    /* 对照组仅推迟倾角观测，排除同时到期的轮速观测对航向的影响。 */
    accForYaw(yawG, in.accMps2);
    wallFusionState_t control = s;
    control.sinceGravityS = 0.0f;
    wallFusionStep(&control, &in);
    wallFusionStep(&s, &in);
    const double r = (double)WALL_FUSION_R_YAW_RAD * WALL_FUSION_R_YAW_RAD;
    const double k = control.p[0][0] / (control.p[0][0] + r);
    const float expected = control.out.yawRad + (float)(k * (yawG - control.out.yawRad));
    expectTrue("gravity pulls yaw at 100 ms during nhc hold", s.nhcSuspended &&
               s.out.yawRad > control.out.yawRad + 0.005f && nearEq(s.out.yawRad, expected, 1e-6f) &&
               fabsf(s.sinceGravityS) < 1e-6f);
    expectTrue("p symmetric after gravity", pSymmetric(&s));

    /* 失锁的到期拍也要消耗周期，保留跨过边界的余量，不能在下一拍补做。 */
    in.dtS = 0.055f;
    wallFusionStep(&s, &in);
    in.imuValid = false;
    wallFusionStep(&s, &in);
    expectTrue("missed gravity consumes period", !s.out.gravityLock &&
               nearEq(s.sinceGravityS, 0.01f, 1e-6f));
    in.imuValid = true;
    in.dtS = 0.01f;
    const float predicted = s.out.yawRad - s.bgIn * in.dtS;
    wallFusionStep(&s, &in);
    expectTrue("no gravity retry on relock", s.out.gravityLock &&
               nearEq(s.out.yawRad, predicted, 1e-6f) && nearEq(s.sinceGravityS, 0.02f, 1e-6f));
}

static void testTiltAccLimit(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    wallFusionInit(&s);
    expectTrue("default tilt limit", s.tiltAccMaxMps2 == WALL_FUSION_TILT_ACC_MAX_MPS2);
    fillBase(&in);
    in.dtS = 0.01f;
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 100.0f;
    s.nomVx = 0.3f;
    accForYaw(0.05f, in.accMps2);
    wallFusionStep(&s, &in);

    /* (-2,6,9) 的三轴模长恰为 11，墙内模长 sqrt(85) 仍锁定。 */
    in.accMps2[0] = -2.0f;
    in.accMps2[1] = 6.0f;
    in.accMps2[2] = 9.0f;
    s.tiltAccMaxMps2 = nextafterf(11.0f, 0.0f);
    wallFusionStep(&s, &in);
    expectTrue("between updates spike affects prediction only", s.out.gravityLock &&
               s.out.yawRad == 0.0f && s.tiltAccRejected == 0 && s.nomVx < 0.29f);

    s.sinceGravityS = 1.0f / WALL_FUSION_GRAVITY_HZ - in.dtS;
    wallFusionState_t equal = s, control = s;
    equal.tiltAccMaxMps2 = 11.0f;
    control.sinceGravityS = 0.0f;
    wallFusionStep(&control, &in);
    wallFusionStep(&s, &in);
    wallFusionStep(&equal, &in);
    expectTrue("over limit skips even with locked tilt", s.out.gravityLock && s.tiltAccRejected == 1 &&
               sameEstimate(&s, &control) && s.sinceGravityS < 1e-6f);
    expectTrue("tilt limit inclusive", equal.tiltAccRejected == 0 &&
               equal.out.yawRad > s.out.yawRad && equal.p[0][0] < s.p[0][0]);

    accForYaw(0.05f, in.accMps2);
    wallFusionStep(&s, &in);
    expectTrue("no immediate retry after spike", s.out.yawRad == 0.0f && s.tiltAccRejected == 1 &&
               nearEq(s.sinceGravityS, in.dtS, 1e-6f));
    for (int i = 0; i < 8; ++i) wallFusionStep(&s, &in);
    control = s;
    control.sinceGravityS = 0.0f;
    wallFusionStep(&control, &in);
    wallFusionStep(&s, &in);
    expectTrue("clean sample resumes next period", s.tiltAccRejected == 1 &&
               s.p[0][0] < control.p[0][0] && pSymmetric(&s));
}

static void testGyroSignAndWheelFallback(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    float dsL;
    float dsR;
    float dtheta;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.5f / (float)WALL_FUSION_SIGN_IN;
    wallFusionStep(&s, &in);
    wallFusionStep(&s, &in);
    expectTrue("positive Y turns right", nearEq(s.out.yawRad, 0.02f, 1.0e-6f) &&
                                          nearEq(s.out.omegaRads, 0.5f, 1.0e-6f));
    wallFusionInit(&s);
    s.bgIn = 0.1f;
    in.gyroRads[WALL_FUSION_IDX_IN] = -0.4f;
    wallFusionStep(&s, &in);
    expectTrue("bias corrected left turn", nearEq(s.out.yawRad, -0.01f, 1.0e-6f) &&
                                          nearEq(s.out.omegaRads, -0.5f, 1.0e-6f));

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
    expectTrue("left wheel faster turns right", dtheta > 0 && nearEq(s.out.omegaRads, dtheta / in.dtS, 1.0e-5f));
    expectTrue("resid cleared", s.out.dthetaResidRads == 0.0f);
}

static void testReverseFreezeReset(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const char *reason = NULL;
    float yaw;
    float xBefore;
    float zBefore;

    wallFusionInit(&s);
    s.out.yawRad = 0.4f;
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.4f, in.accMps2);
    wallFusionStep(&s, &in);
    /* 倒车起步必须有运动证据，否则与静止空转完全相同。 */
    in.accMps2[WALL_FUSION_IDX_RIGHT] -= 0.8f / WALL_FUSION_SIGN_RIGHT;
    in.leftOutputRpm = -30.0f;
    in.rightOutputRpm = -30.0f;
    in.leftAngleValid = false;
    in.rightAngleValid = false;
    wallFusionStep(&s, &in);
    expectTrue("reverse left and up", s.out.valid && s.out.xM < 0 && s.out.zM > 0 && s.out.vMps < 0);

    xBefore = s.out.xM;
    zBefore = s.out.zM;
    yaw = s.out.yawRad;
    in.leftRpmValid = false;
    in.rightRpmValid = false;
    wallFusionStep(&s, &in);
    expectTrue("stale freezes", (!s.out.valid) && nearEq(s.out.xM, xBefore, 1.0e-7f) &&
                                    nearEq(s.out.zM, zBefore, 1.0e-7f));

    in.leftRpmValid = true;
    in.rightRpmValid = true;
    in.leftOutputRpm = 0.0f;
    in.rightOutputRpm = 0.0f;
    s.nhcSuspended = s.nhcWindowStarted = true;
    s.nhcStableS = 0.9 * WALL_FUSION_NHC_RECOVERY_S;
    expectTrue("reset", wallFusionResetOrigin(&s, &in, &reason) == WALL_FUSION_OK);
    expectTrue("origin reset breaks recovery evidence", s.nhcSuspended &&
               !s.nhcWindowStarted && s.nhcStableS == 0.0);
    expectTrue("origin xyz", s.out.xM == 0.0f && s.out.yM == 0.0f && s.out.zM == 0.0f);
    expectTrue("origin keeps yaw", nearEq(s.out.yawRad, yaw, 1.0e-6f));
    expectTrue("origin id", s.out.originId == 1u);

    in.leftOutputRpm = 10.0f;
    expectTrue("moving rejects reset",
               wallFusionResetOrigin(&s, &in, &reason) == WALL_FUSION_UNAVAILABLE);
}

static void testImuGapProjection(void)
{
    wallFusionState_t s;
    wallFusionInput_t in, samples[4];
    wallFusionBuffer_t b = {.samples = samples, .capacity = 4};
    const float lever[3] = {-0.04f, -0.07f, 0.0f};
    wallFusionInit(&s);
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = 0.3f * 60.0f / (2.0f * (float)M_PI * in.wheelRadiusM);
    in.imuValid = true;
    accForYaw(0, in.accMps2);
    wallFusionAlign(&s, in.accMps2, lever);
    s.nomVx = 0.15f;
    s.nomVz = 0.08f;
    s.nhc.rollbackS = 0.5;
    accForYaw((float)M_PI / 6, in.accMps2);
    wallFusionStepBuffered(&s, &in, &b);
    /* 断帧前末拍的冲击不满足重力窗，必须保留上一有效原始倾角。 */
    in.accMps2[2] = 20.0f;
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("gap has earlier history", b.count == 2);
    s.nhcSuspended = s.nhcWindowStarted = true;
    s.nhcStableS = 0.25;
    const wallFusionState_t before = s;
    /* 210 ms 的轮程超过正常单拍 2 rad 限制；恢复拍的相反倾角及大角速率不能倒灌。 */
    in.dtS = 0.21f;
    accForYaw(-(float)M_PI / 6, in.accMps2);
    in.gyroRads[1] = 2.0f;
    expectTrue("gap step", wallFusionStepBuffered(&s, &in, &b) == WALL_FUSION_OK && s.out.valid);
    const float vx = 0.3f * sqrtf(0.75f), vz = -0.15f;
    expectTrue("gap projects measured speed, not prior velocity",
               nearEq(s.nomVx, vx, 1e-6f) && nearEq(s.nomVz, vz, 1e-6f) &&
               nearEq(s.out.xM, before.out.xM + vx * in.dtS, 1e-6f) &&
               nearEq(s.out.zM, before.out.zM + vz * in.dtS, 1e-6f));
    expectTrue("gap holds attitude and calibration",
               s.out.yawRad == before.out.yawRad && s.out.omegaRads == 0 &&
               s.bgIn == before.bgIn && s.baRight == before.baRight && s.baForward == before.baForward &&
               s.scaleRight == before.scaleRight && s.scaleLeft == before.scaleLeft);
    expectTrue("gap cancels history and recovery evidence", !b.count && !s.zvFill &&
               s.nhcSuspended && !s.nhcWindowStarted && !s.nhcStableS && !s.nhcHeld &&
               !s.sinceNhcS && !s.sinceWheelS && !s.sinceGravityS && s.out.seq == before.out.seq + 1);
    expectTrue("gap covariance", pSymmetric(&s) && s.p[1][5] == 0 && s.p[2][6] == 0 &&
               s.p[3][3] > before.p[3][3] && s.p[4][4] > before.p[4][4]);

    in.imuGap = true;
    in.imuValid = false;
    in.dtS = 0.05f;
    in.leftOutputRpm = in.rightOutputRpm = 0;
    const float x = s.out.xM, z = s.out.zM;
    wallFusionStepBuffered(&s, &in, &b);
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("zero wheel gap remains stopped", s.stationary && s.out.valid &&
               s.out.xM == x && s.out.zM == z && !s.nomVx && !s.nomVz && !b.count);
    wallFusionInit(&s);
    wallFusionStep(&s, &in);
    expectTrue("gap without usable gravity stays invalid", !s.out.valid);
}

static void testImuGapRecovery(void)
{
    wallFusionState_t s;
    wallFusionInput_t in, samples[4];
    wallFusionBuffer_t b = {.samples = samples, .capacity = 4};
    const float lever[3] = {0};
    const float speed = -0.30f, yaw = 0.4f;
    fillBase(&in);
    in.imuValid = true;
    in.leftAngleValid = in.rightAngleValid = false;
    in.leftOutputRpm = in.rightOutputRpm = speed * 60.0f / (2 * (float)M_PI * in.wheelRadiusM);
    wallFusionInit(&s);
    accForYaw(yaw, in.accMps2);
    wallFusionAlign(&s, in.accMps2, lever);
    const float alignedYaw = s.out.yawRad;
    s.gapParams.stableS = 0.10f;
    s.gapParams.accToleranceMps2 = 1.0f;
    s.baForward = -0.018f;
    s.bgIn = 0.002f;
    in.dtS = 0.21f;
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("gap establishes only the first good sample", s.imuRecovering &&
               s.gapStableStarted && s.gapStableS == 0 && !b.count);
    in.dtS = 0.06f;
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("partial clean interval", s.imuRecovering && fabs(s.gapStableS - 0.06) < 1e-7);
    /* 法向冲击不影响墙内判稳，交接时不融合恢复窗口的倾角。 */
    wallFusionState_t shock = s;
    wallFusionInput_t hit = in;
    hit.dtS = 0.02f;
    hit.accMps2[1] = 15.0f;
    wallFusionStep(&shock, &hit);
    hit.accMps2[1] = 0.0f;
    wallFusionStep(&shock, &hit);
    expectTrue("normal shock does not delay handoff", !shock.imuRecovering &&
               shock.out.yawRad == alignedYaw && !shock.sinceGravityS && !shock.tiltAccRejected);
    accForYaw(yaw + 0.1f, hit.accMps2);
    wallFusionStep(&shock, &hit);
    expectTrue("new gravity after handoff", shock.out.gravityLock && shock.sinceGravityS == hit.dtS &&
               shock.gravityRight == hit.accMps2[0] && shock.gravityForward == hit.accMps2[2]);
    /* 短暂合格后再出现冲击；第一种仍在原 0.7g～1.3g 重力锁定窗内。 */
    for (int k = 0; k < 7; ++k)
    {
        wallFusionState_t probe = s;
        wallFusionInput_t bad = in;
        switch (k)
        {
        case 0: bad.accMps2[2] += 1.8f; break;
        case 1: bad.accMps2[2] -= 5.0f; break;
        case 2: bad.imuValid = false; break;
        case 3: bad.gyroRads[1] = NAN; break;
        case 4: bad.dtS = 0.0f; break;
        case 5: bad.leftRpmValid = false; break;
        case 6: bad.imuGap = true; break;
        }
        wallFusionStep(&probe, &bad);
        expectTrue("interruption restarts IMU stability timer", probe.imuRecovering &&
                   !probe.gapStableS && !probe.gapAccRightSum && !probe.gapAccForwardSum);
        if (k == 5)
            expectTrue("recovery without wheels freezes", !probe.out.valid &&
                       probe.out.xM == s.out.xM && probe.out.zM == s.out.zM);
        wallFusionStep(&probe, &in);
        expectTrue("one subsequent sample cannot finish recovery", probe.imuRecovering);
    }

    /* 反向大冲击不能进入惯导、倾角观测或回退缓存。 */
    in.dtS = 0.01f;
    in.accMps2[2] = 18.0f;
    in.gyroRads[1] = 1.0f;
    for (int i = 0; i < 30; ++i)
        wallFusionStepBuffered(&s, &in, &b);
    expectTrue("persistent shock stays on wheels", s.imuRecovering && !s.gapStableStarted &&
               !b.count && !s.nhcRollbacks && !s.sinceGravityS && s.out.yawRad == alignedYaw &&
               nearEq(s.out.xM, 0.57f * speed * cosf(yaw), 1e-6f) &&
               nearEq(s.out.zM, -0.57f * speed * sinf(yaw), 1e-6f));
    accForYaw(yaw, in.accMps2);
    in.gyroRads[1] = s.bgIn;
    in.dtS = 0.02f;
    wallFusionStepBuffered(&s, &in, &b);
    in.dtS = 0.07f;
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("do not count ambiguous first interval", s.imuRecovering &&
               fabs(s.gapStableS - 0.07) < 1e-7 && !b.count);
    in.dtS = 0.03f;
    in.leftOutputRpm *= 0.5f;
    in.rightOutputRpm *= 0.5f;
    s.p[1][5] = s.p[5][1] = s.p[2][6] = s.p[6][2] = 1e-4;
    wallFusionStepBuffered(&s, &in, &b);
    const double q = (double)WALL_FUSION_R_WHEEL_MPS * WALL_FUSION_R_WHEEL_MPS;
    expectTrue("handoff uses latest signed roll exactly once", !s.imuRecovering &&
               !b.count && !s.gapStableStarted && s.out.valid && s.out.vRightMps == 0 &&
               nearEq(s.out.vMps, speed / 2, 1e-6f) && s.out.omegaRads == 0 &&
               nearEq(s.out.xM, 0.675f * speed * cosf(yaw), 1e-6f) &&
               nearEq(s.out.zM, -0.675f * speed * sinf(yaw), 1e-6f));
    expectTrue("handoff velocity covariance and bias", pSymmetric(&s) &&
               s.p[1][1] == q && s.p[2][2] == q && !s.p[1][5] && !s.p[2][6] && !s.p[1][2] &&
               s.p[1][3] == q * in.dtS && s.p[2][4] == q * in.dtS &&
               s.baForward == -0.018f && s.bgIn == 0.002f && !s.sinceNhcS && !s.sinceWheelS && !s.sinceGravityS);
    in.dtS = 0.01f;
    in.accMps2[2] += 1.0f;
    wallFusionStepBuffered(&s, &in, &b);
    expectTrue("next step resumes inertial propagation", b.count == 1 && s.out.vRightMps < -0.009f);
}

static void testDtLatchAndJump(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;

    wallFusionInit(&s);
    s.out.xM = 1.0f;
    s.out.zM = 2.0f;
    s.out.yawRad = 0.3f;
    fillBase(&in);
    in.dtS = 0.0f;
    in.leftAngleValid = true;
    in.rightAngleValid = true;
    in.leftRotorCounts = 100;
    in.rightRotorCounts = -100;
    wallFusionStep(&s, &in);
    expectTrue("dt0 holds pose", s.out.xM == 1.0f && s.out.zM == 2.0f && nearEq(s.out.yawRad, 0.3f, 0.0f));
    expectTrue("dt0 latched", s.haveAngle && (s.lastLeftCounts == 100));

    in.dtS = 0.02f;
    in.leftRotorCounts = 100 + 200000;
    in.rightRotorCounts = -100 - 200000;
    wallFusionStep(&s, &in);
    expectTrue("jump holds xz", !s.out.valid && s.out.xM == 1.0f && s.out.zM == 2.0f);
    expectTrue("jump stores counts", s.lastLeftCounts == 100 + 200000);

    for (int n = 0; n < 8; n++)
    {
        in.leftRotorCounts = s.lastLeftCounts + 100;
        in.rightRotorCounts = s.lastRightCounts - 100;
        wallFusionStep(&s, &in);
    }
    expectTrue("next count integrates", s.out.valid && s.out.xM > 1.0f && s.out.zM < 2.0f);
}

static void testStaticZvu(void)
{
    wallFusionState_t s;
    wallFusionInput_t in;
    const float gyroIn = 0.004f;
    int i;

    wallFusionInit(&s);
    fillBase(&in);
    in.imuValid = true;
    accForYaw(0.0f, in.accMps2);
    in.gyroRads[WALL_FUSION_IDX_IN] = gyroIn / (float)WALL_FUSION_SIGN_IN;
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
    expectTrue("spin holds position", s.stationary && s.out.xM == 0 && s.out.yM == 0 && s.out.zM == 0);
    expectTrue("spin no speed", s.out.vMps == 0 && s.out.vRightMps == 0);
    s.nomVz = 0.99f * WALL_FUSION_ZVU_MAX_MPS;
    s.sinceWheelS = 0.09f;
    wallFusionStep(&s, &in);
    expectTrue("stop before wheel update", s.stationary && s.nomVz == 0 && s.out.zM == 0);
    s.nomVz = WALL_FUSION_ZVU_MAX_MPS;
    wallFusionStep(&s, &in);
    expectTrue("strict planar speed limit", !s.stationary);
    s.nomVz = 0;
    s.nomVx = 0.3f;
    wallFusionStep(&s, &in);
    expectTrue("steady cruise", !s.stationary && s.out.vMps > 0.2f);

    in.gyroRads[WALL_FUSION_IDX_IN] = 0.3f;
    in.leftOutputRpm = in.rightOutputRpm = 0;
    in.dtS = 0.05f;
    wallFusionStep(&s, &in);
    expectTrue("wait for wheel window", !s.stationary);
    s.nomVx = 0.3f;
    float x = s.out.xM;
    wallFusionStep(&s, &in);
    expectTrue("wheel stop overrides speed and gyro", s.stationary && s.out.xM == x &&
               s.nomVx == 0 && !s.sinceGravityS);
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
    const float z = s.out.zM;
    for (int i = 0; i < 100; ++i)
    {
        if (i >= 10)
        {
            in.leftOutputRpm = in.rightOutputRpm = 150;
            in.gyroRads[WALL_FUSION_IDX_RIGHT] = (i % 2 ? 0.034f : -0.034f);
        }
        wallFusionStep(&s, &in);
        expectTrue("wall spin holds pose", s.stationary && s.out.valid &&
                   s.out.xM == x && s.out.zM == z && s.out.yM == 0 && s.out.vMps == 0);
    }
    /* 17:03 空转记录中的振动峰值，合成一拍检查三个保持门槛。 */
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.0694f;
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.0112f;
    in.accMps2[WALL_FUSION_IDX_FORWARD] += 0.153f;
    wallFusionStep(&s, &in);
    expectTrue("spin peak holds pose", s.stationary && s.out.xM == x && s.out.zM == z && s.out.yM == 0);
    wallFusionState_t shake = s;
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.08f;
    wallFusionStep(&shake, &in);
    expectTrue("excess gyro releases hold", !shake.stationary);
    in.gyroRads[WALL_FUSION_IDX_RIGHT] = 0.034f;
    accForYaw(0, in.accMps2);
    wallFusionState_t turn = s;
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.02f;
    wallFusionStep(&turn, &in);
    expectTrue("yaw releases vibration hold", !turn.stationary);
    in.gyroRads[WALL_FUSION_IDX_IN] = 0;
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
    expectTrue("110 ms burst held", s.stationary && s.out.xM == 0 && s.out.yM == 0 && s.out.zM == 0);
    expectTrue("no gravity leakage", s.baForward == 0 && s.baRight == 0);
    for (int i = 0; i < 2; ++i)
        wallFusionStep(&s, &in);
    expectTrue("sustained motion releases", !s.stationary);
    in.leftRpmValid = in.rightRpmValid = false;
    wallFusionStep(&s, &in);
    expectTrue("missing wheels cannot confirm motion as static", !s.stationary && !s.out.valid);
}

/* 只让轮速到期。两轮同速，先验滚速为零，0.20 m/s 对应两轮的标准化残差约 3.9。 */
static void testWheelIgg3Thresholds(void)
{
    wallFusionInput_t in;
    fillBase(&in);
    in.leftAngleValid = in.rightAngleValid = false;
    wallFusionState_t base;
    wallFusionInit(&base);
    expectTrue("wheel IGG3 defaults", base.wheelIgg3K0 == WALL_FUSION_IGG3_K0 &&
               base.wheelIgg3K1 == WALL_FUSION_IGG3_K1);
    const float rpmPerMps = 60.0f / (2.0f * (float)M_PI * in.wheelRadiusM);
    base.p[1][1] = 0.0001;
    base.sinceWheelS = 1.0f / WALL_FUSION_WHEEL_HZ - in.dtS;
    for (int sign = -1; sign <= 1; sign += 2)
    {
        wallFusionState_t full = base, soft = base, spike = base;
        soft.wheelIgg3K0 = spike.wheelIgg3K0 = 2.0;
        soft.wheelIgg3K1 = 8.0;
        spike.wheelIgg3K1 = 3.0;
        wallFusionState_t veto = soft;
        veto.baRight = sign * WALL_FUSION_BA_MAX_MPS2;
        veto.p[5][1] = veto.p[1][5] = 0.001;
        in.leftOutputRpm = in.rightOutputRpm = sign * 0.20f * rpmPerMps;
        wallFusionStep(&full, &in);
        wallFusionStep(&soft, &in);
        wallFusionStep(&spike, &in);
        wallFusionStep(&veto, &in);
        expectTrue("wheel IGG3 reduces but preserves signed correction",
                   sign * soft.nomVx > 1e-4f && sign * (full.nomVx - soft.nomVx) > 1e-4f &&
                   fabsf(spike.nomVx) < 1e-6f && !soft.biasRejected && !spike.biasRejected);
        expectTrue("wheel IGG3 reduces information", full.p[1][1] < soft.p[1][1] &&
                   soft.p[1][1] < spike.p[1][1] && pSymmetric(&soft));
        expectTrue("wheel IGG3 counts two soft wheels as one epoch", soft.wheelIgg3Downweighted == 1 &&
                   !full.wheelIgg3Downweighted && !spike.wheelIgg3Downweighted);
        expectTrue("wheel IGG3 excludes rejected updates", veto.biasRejected == 2 &&
                   !veto.wheelIgg3Downweighted && veto.nomVx == 0.0f);

        full = soft = base;
        soft.wheelIgg3K0 = 2.0;
        soft.wheelIgg3K1 = 8.0;
        in.leftOutputRpm = in.rightOutputRpm = sign * 0.04f * rpmPerMps;
        wallFusionStep(&full, &in);
        wallFusionStep(&soft, &in);
        expectTrue("small wheel residual unchanged", sameEstimate(&full, &soft) && !soft.wheelIgg3Downweighted);
    }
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
    in.gyroRads[WALL_FUSION_IDX_IN] = 0.05f / (float)WALL_FUSION_SIGN_IN;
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
    float zBody;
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
    xBody = s.out.xM + (lever[0] * c) + (lever[1] * sn);
    zBody = s.out.zM - (lever[0] * sn) + (lever[1] * c);
    expectTrue("body starts at origin", nearEq(xBody, 0.0f, 1.0e-5f) && nearEq(zBody, 0.0f, 1.0e-5f));
    expectTrue("right-facing lever signs", nearEq(s.out.xM, -lever[1], 1.0e-6f) &&
                                           nearEq(s.out.zM, lever[0], 1.0e-6f) && s.out.yM == 0);
    expectTrue("imu offset by lever", (fabsf(s.out.xM) + fabsf(s.out.zM)) > 0.05f);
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
    xBody = s.out.xM + (lever[0] * c) + (lever[1] * sn);
    zBody = s.out.zM - (lever[0] * sn) + (lever[1] * c);
    expectTrue("one step stays near body origin", fabsf(xBody) < 0.01f && fabsf(zBody) < 0.01f);
}

static void testConfigLoad(void)
{
    wallFusionConfig_t cfg;

    expectTrue("load config", wallFusionConfigLoad("config/wall_fusion.conf", &cfg) == WALL_FUSION_OK);
    expectTrue("front lever",
               nearEq(cfg.leverImuToFrontM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToFrontM[1], cfg.leverImuToBodyM[1] + 0.055f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToFrontM[2], -0.03820f, 1.0e-6f));
    expectTrue("rear lever",
               nearEq(cfg.leverImuToRearM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToRearM[1], cfg.leverImuToBodyM[1] - 0.055f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToRearM[2], -0.03820f, 1.0e-6f));
    expectTrue("body lever",
               nearEq(cfg.leverImuToBodyM[0], -0.03674f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToBodyM[1], -0.073685f, 1.0e-6f) &&
                   nearEq(cfg.leverImuToBodyM[2], -0.03820f, 1.0e-6f));
    expectTrue("reference path", cfg.referenceTrajectory[0] != '\0');
    expectTrue("configured nhc values", cfg.nhc.rejectU > 0 && cfg.nhc.recoveryU > 0 &&
               cfg.nhc.recoveryS > 0 && cfg.nhc.varMin > 0 && cfg.nhc.stdMps > 0 &&
               isfinite(cfg.nhc.rollbackS) && cfg.nhc.rollbackS >= 0);
    expectTrue("configured IMU recovery", cfg.gapParams.stableS > 0 && cfg.gapParams.accToleranceMps2 > 0);
    expectTrue("configured tilt limit", isfinite(cfg.tiltAccMaxMps2) && cfg.tiltAccMaxMps2 > 0);
    expectTrue("configured wheel IGG3 thresholds", cfg.wheelIgg3K0 > 0 &&
               cfg.wheelIgg3K0 < cfg.wheelIgg3K1 && isfinite(cfg.wheelIgg3K1));
    expectTrue("legacy config nhc defaults", wallFusionConfigLoad("config/spin.conf", &cfg) == WALL_FUSION_OK &&
               cfg.nhc.rejectU == WALL_FUSION_NHC_REJECT_U && cfg.nhc.recoveryU == WALL_FUSION_NHC_RECOVERY_U &&
               cfg.nhc.recoveryS == WALL_FUSION_NHC_RECOVERY_S && cfg.nhc.varMin == WALL_FUSION_NHC_VAR_MIN &&
               cfg.nhc.stdMps == WALL_FUSION_R_NHC_MPS && cfg.nhc.rollbackS == WALL_FUSION_NHC_ROLLBACK_S);
    expectTrue("legacy IMU recovery defaults", cfg.gapParams.stableS == WALL_FUSION_IMU_RECOVERY_S &&
               cfg.gapParams.accToleranceMps2 == WALL_FUSION_IMU_RECOVERY_ACC_MPS2);
    expectTrue("legacy tilt limit", cfg.tiltAccMaxMps2 == WALL_FUSION_TILT_ACC_MAX_MPS2);
    expectTrue("legacy wheel IGG3 defaults", cfg.wheelIgg3K0 == WALL_FUSION_IGG3_K0 &&
               cfg.wheelIgg3K1 == WALL_FUSION_IGG3_K1);
    expectTrue("missing file", wallFusionConfigLoad("config/no_such.conf", &cfg) == WALL_FUSION_EINVAL);
}

int main(void)
{
    testMapAndGravity();
    testProjectionAndDs();
    testLateralNhc();
    testWheelPullsForwardSpeed();
    testStartupWheelBiasGate();
    testNhcPullsRight();
    testNhcGate();
    testNhcInstanceParams();
    testNhcRollback();
    testNhcRollbackAnchorBias();
    testNhcRollbackBoundaries();
    testNhcCadence();
    testNhcRecoveryThreshold();
    testNhcRecoveryInterruptions();
    testWheelGainDuringSlip();
    testNhcRecoveryState();
    testBiasGate();
    testStationaryBiasGate();
    testAngledGravityAndCovariance();
    testVerticalTravel();
    testGravityCadence();
    testTiltAccLimit();
    testGyroSignAndWheelFallback();
    testReverseFreezeReset();
    testImuGapProjection();
    testImuGapRecovery();
    testDtLatchAndJump();
    testStaticZvu();
    testSpinningWheels();
    testWallSpinVibration();
    testTiltedSpin();
    testWheelIgg3Thresholds();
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
