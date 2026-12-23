/**
 * @file wall_fusion_config.c
 * @brief 墙面融合配置读取。融合计算本身仍不读文件。
 */
#include "wall_fusion_config.h"

#include <ctype.h>
#include <errno.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void trimInPlace(char *s)
{
    char *end;
    char *start = s;

    while ((*start != '\0') && isspace((unsigned char)*start))
    {
        start++;
    }
    if (start != s)
    {
        memmove(s, start, strlen(start) + 1u);
    }
    end = s + strlen(s);
    while ((end > s) && isspace((unsigned char)end[-1]))
    {
        end--;
    }
    *end = '\0';
}

static int parseFloat(const char *text, float *out)
{
    char *end = NULL;
    float value;

    value = strtof(text, &end);
    if ((end == text) || !isfinite((double)value))
    {
        return WALL_FUSION_EINVAL;
    }
    while ((*end != '\0') && isspace((unsigned char)*end))
    {
        end++;
    }
    if (*end != '\0')
    {
        return WALL_FUSION_EINVAL;
    }
    *out = value;
    return WALL_FUSION_OK;
}

static int storeLever(float dst[3], int seen[3], int axis, const char *text)
{
    if ((axis < 0) || (axis > 2) || seen[axis])
    {
        return WALL_FUSION_EINVAL;
    }
    if (parseFloat(text, &dst[axis]) != WALL_FUSION_OK)
    {
        return WALL_FUSION_EINVAL;
    }
    seen[axis] = 1;
    return WALL_FUSION_OK;
}

static int storeDouble(double *dst, const char *text, bool allowZero)
{
    char *end;
    errno = 0;
    const double value = strtod(text, &end);
    if (end == text || *end != '\0' || errno == ERANGE || !isfinite(value))
        return WALL_FUSION_EINVAL;
    if (allowZero ? (*dst >= 0 || value < 0) : (*dst != 0 || value <= 0))
        return WALL_FUSION_EINVAL;
    *dst = value;
    return WALL_FUSION_OK;
}

static int storeNhc(wallFusionNhc_t *nhc, const char *key, const char *text)
{
    /* 只有回退时长允许显式填 0，未填写时用 -1 占位。 */
    if (strcmp(key, "nhc_std_mps") == 0)
    {
        if (nhc->stdMps != 0 || parseFloat(text, &nhc->stdMps) != WALL_FUSION_OK || nhc->stdMps <= 0)
            return WALL_FUSION_EINVAL;
        return WALL_FUSION_OK;
    }

    double *dst;
    if (strcmp(key, "nhc_reject_u") == 0)
        dst = &nhc->rejectU;
    else if (strcmp(key, "nhc_recovery_u") == 0)
        dst = &nhc->recoveryU;
    else if (strcmp(key, "nhc_recovery_s") == 0)
        dst = &nhc->recoveryS;
    else if (strcmp(key, "nhc_rollback_s") == 0)
        dst = &nhc->rollbackS;
    else if (strcmp(key, "nhc_var_min") == 0)
        dst = &nhc->varMin;
    else
        return WALL_FUSION_EINVAL;

    if (storeDouble(dst, text, dst == &nhc->rollbackS) != WALL_FUSION_OK)
        return WALL_FUSION_EINVAL;
    if ((dst == &nhc->rejectU || dst == &nhc->recoveryU) && *dst > sqrt(DBL_MAX))
        return WALL_FUSION_EINVAL;
    return WALL_FUSION_OK;
}

static int storePath(wallFusionConfig_t *cfg, const char *text)
{
    size_t n;

    if (text[0] == '\0')
    {
        return WALL_FUSION_EINVAL;
    }
    n = strlen(text);
    if (n >= WALL_FUSION_CONFIG_PATH_MAX)
    {
        return WALL_FUSION_EINVAL;
    }
    memcpy(cfg->referenceTrajectory, text, n + 1u);
    return WALL_FUSION_OK;
}

int wallFusionConfigLoad(const char *path, wallFusionConfig_t *cfg)
{
    FILE *fp;
    char line[WALL_FUSION_CONFIG_PATH_MAX + 128];
    int sawFront[3] = {0, 0, 0};
    int sawRear[3] = {0, 0, 0};
    int sawBody[3] = {0, 0, 0};
    int sawPath = 0;

    if ((path == NULL) || (cfg == NULL))
    {
        return WALL_FUSION_EINVAL;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->nhc.rollbackS = -1.0;
    fp = fopen(path, "r");
    if (fp == NULL)
    {
        return WALL_FUSION_EINVAL;
    }

    while (fgets(line, (int)sizeof(line), fp) != NULL)
    {
        char *eq;
        char *key;
        char *value;

        trimInPlace(line);
        if ((line[0] == '\0') || (line[0] == '#'))
        {
            continue;
        }
        eq = strchr(line, '=');
        if (eq == NULL)
        {
            fclose(fp);
            return WALL_FUSION_EINVAL;
        }
        *eq = '\0';
        key = line;
        value = eq + 1;
        trimInPlace(key);
        trimInPlace(value);
        if (strcmp(key, "lever_imu_to_front_wheel_m_right") == 0)
        {
            if (storeLever(cfg->leverImuToFrontM, sawFront, 0, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_front_wheel_m_front") == 0)
        {
            if (storeLever(cfg->leverImuToFrontM, sawFront, 1, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_front_wheel_m_up") == 0)
        {
            if (storeLever(cfg->leverImuToFrontM, sawFront, 2, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_rear_wheel_m_right") == 0)
        {
            if (storeLever(cfg->leverImuToRearM, sawRear, 0, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_rear_wheel_m_front") == 0)
        {
            if (storeLever(cfg->leverImuToRearM, sawRear, 1, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_rear_wheel_m_up") == 0)
        {
            if (storeLever(cfg->leverImuToRearM, sawRear, 2, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_car_body_m_right") == 0)
        {
            if (storeLever(cfg->leverImuToBodyM, sawBody, 0, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_car_body_m_front") == 0)
        {
            if (storeLever(cfg->leverImuToBodyM, sawBody, 1, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "lever_imu_to_car_body_m_up") == 0)
        {
            if (storeLever(cfg->leverImuToBodyM, sawBody, 2, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "tilt_acc_max_mps2") == 0 || strcmp(key, "imu_recovery_s") == 0 ||
                 strcmp(key, "imu_recovery_acc_mps2") == 0)
        {
            float *dst = &cfg->tiltAccMaxMps2;
            if (strcmp(key, "imu_recovery_s") == 0)
                dst = &cfg->gapParams.stableS;
            else if (strcmp(key, "imu_recovery_acc_mps2") == 0)
                dst = &cfg->gapParams.accToleranceMps2;
            if (*dst != 0 || parseFloat(value, dst) != WALL_FUSION_OK || *dst <= 0)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "wheel_igg3_k0") == 0 || strcmp(key, "wheel_igg3_k1") == 0)
        {
            double *dst = strcmp(key, "wheel_igg3_k0") == 0 ? &cfg->wheelIgg3K0 : &cfg->wheelIgg3K1;
            if (storeDouble(dst, value, false) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strncmp(key, "nhc_", 4) == 0)
        {
            if (storeNhc(&cfg->nhc, key, value) != WALL_FUSION_OK)
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
        }
        else if (strcmp(key, "reference_trajectory") == 0)
        {
            if (sawPath || (storePath(cfg, value) != WALL_FUSION_OK))
            {
                fclose(fp);
                return WALL_FUSION_EINVAL;
            }
            sawPath = 1;
        }
        else
        {
            fclose(fp);
            return WALL_FUSION_EINVAL;
        }
    }
    fclose(fp);
    if (!sawFront[0] || !sawFront[1] || !sawFront[2] || !sawRear[0] || !sawRear[1] || !sawRear[2] ||
        !sawBody[0] || !sawBody[1] || !sawBody[2] || !sawPath)
    {
        return WALL_FUSION_EINVAL;
    }
    const wallFusionNhc_t defaults = wallFusionNhcDefaults();
    if (!cfg->nhc.rejectU) cfg->nhc.rejectU = defaults.rejectU;
    if (!cfg->nhc.recoveryU) cfg->nhc.recoveryU = defaults.recoveryU;
    if (!cfg->nhc.recoveryS) cfg->nhc.recoveryS = defaults.recoveryS;
    if (cfg->nhc.rollbackS < 0) cfg->nhc.rollbackS = defaults.rollbackS;
    if (!cfg->nhc.varMin) cfg->nhc.varMin = defaults.varMin;
    if (!cfg->nhc.stdMps) cfg->nhc.stdMps = defaults.stdMps;
    if (!cfg->wheelIgg3K0) cfg->wheelIgg3K0 = WALL_FUSION_IGG3_K0;
    if (!cfg->wheelIgg3K1) cfg->wheelIgg3K1 = WALL_FUSION_IGG3_K1;
    if (cfg->wheelIgg3K0 >= cfg->wheelIgg3K1) return WALL_FUSION_EINVAL;
    if (!cfg->tiltAccMaxMps2) cfg->tiltAccMaxMps2 = WALL_FUSION_TILT_ACC_MAX_MPS2;
    if (!cfg->gapParams.stableS) cfg->gapParams.stableS = WALL_FUSION_IMU_RECOVERY_S;
    if (!cfg->gapParams.accToleranceMps2) cfg->gapParams.accToleranceMps2 = WALL_FUSION_IMU_RECOVERY_ACC_MPS2;
    return WALL_FUSION_OK;
}
