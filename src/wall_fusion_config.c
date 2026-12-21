/**
 * @file wall_fusion_config.c
 * @brief 墙面融合配置读取。融合计算本身仍不读文件。
 */
#include "wall_fusion_config.h"

#include <ctype.h>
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
    return WALL_FUSION_OK;
}
