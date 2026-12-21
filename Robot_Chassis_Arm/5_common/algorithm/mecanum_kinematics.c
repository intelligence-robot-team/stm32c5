/**
 ******************************************************************************
 * @file    mecanum_kinematics.c
 * @brief   通用四轮麦轮运动学实现：逆解、正解、轮缘线速度→RPM。
 ******************************************************************************
 */

#include "mecanum_kinematics.h"
#include <math.h>

#define MECANUM_PI 3.14159265358979323846f

error_code_t MecanumKinematics_CheckGeometry(const MecanumGeometry_t *geometry)
{
    if (geometry == NULL)
    {
        return ERR_PARAM;
    }
    if (!(geometry->wheel_diameter_mm > 0.0f))
    {
        return ERR_PARAM;
    }
    if (!(geometry->half_wheelbase_mm >= 0.0f) || !(geometry->half_track_mm >= 0.0f))
    {
        return ERR_PARAM;
    }
    if (!((geometry->half_wheelbase_mm + geometry->half_track_mm) > 0.0f))
    {
        return ERR_PARAM;
    }
    return ERR_NONE;
}

error_code_t MecanumKinematics_Inverse(const MecanumGeometry_t *geometry,
                                       const MecanumVelocity_t *velocity,
                                       float wheel_linear_mm_s[MECANUM_WHEEL_NUM])
{
    float k;
    float rot;

    if ((velocity == NULL) || (wheel_linear_mm_s == NULL))
    {
        return ERR_PARAM;
    }
    if (MecanumKinematics_CheckGeometry(geometry) != ERR_NONE)
    {
        return ERR_PARAM;
    }

    k   = geometry->half_wheelbase_mm + geometry->half_track_mm;
    rot = k * velocity->wz_rad_s;

    wheel_linear_mm_s[MECANUM_WHEEL_FL] = velocity->vx_mm_s - velocity->vy_mm_s - rot;
    wheel_linear_mm_s[MECANUM_WHEEL_RL] = velocity->vx_mm_s + velocity->vy_mm_s - rot;
    wheel_linear_mm_s[MECANUM_WHEEL_FR] = velocity->vx_mm_s + velocity->vy_mm_s + rot;
    wheel_linear_mm_s[MECANUM_WHEEL_RR] = velocity->vx_mm_s - velocity->vy_mm_s + rot;
    return ERR_NONE;
}

error_code_t MecanumKinematics_Forward(const MecanumGeometry_t *geometry,
                                       const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                       MecanumVelocity_t *velocity)
{
    float k;

    if ((wheel_linear_mm_s == NULL) || (velocity == NULL))
    {
        return ERR_PARAM;
    }
    if (MecanumKinematics_CheckGeometry(geometry) != ERR_NONE)
    {
        return ERR_PARAM;
    }

    k = geometry->half_wheelbase_mm + geometry->half_track_mm;

    velocity->vx_mm_s = (wheel_linear_mm_s[MECANUM_WHEEL_FL] +
                         wheel_linear_mm_s[MECANUM_WHEEL_RL] +
                         wheel_linear_mm_s[MECANUM_WHEEL_FR] +
                         wheel_linear_mm_s[MECANUM_WHEEL_RR]) * 0.25f;

    velocity->vy_mm_s = (-wheel_linear_mm_s[MECANUM_WHEEL_FL] +
                         wheel_linear_mm_s[MECANUM_WHEEL_RL] +
                         wheel_linear_mm_s[MECANUM_WHEEL_FR] -
                         wheel_linear_mm_s[MECANUM_WHEEL_RR]) * 0.25f;

    velocity->wz_rad_s = ((wheel_linear_mm_s[MECANUM_WHEEL_FR] +
                           wheel_linear_mm_s[MECANUM_WHEEL_RR]) -
                          (wheel_linear_mm_s[MECANUM_WHEEL_FL] +
                           wheel_linear_mm_s[MECANUM_WHEEL_RL])) /
                         (4.0f * k);
    return ERR_NONE;
}

error_code_t MecanumKinematics_LinearToRpm(const MecanumGeometry_t *geometry,
                                           const float wheel_linear_mm_s[MECANUM_WHEEL_NUM],
                                           float wheel_rpm[MECANUM_WHEEL_NUM])
{
    float factor;
    uint8_t i;

    if ((wheel_linear_mm_s == NULL) || (wheel_rpm == NULL))
    {
        return ERR_PARAM;
    }
    if (MecanumKinematics_CheckGeometry(geometry) != ERR_NONE)
    {
        return ERR_PARAM;
    }

    factor = 60.0f / (MECANUM_PI * geometry->wheel_diameter_mm);
    for (i = 0U; i < MECANUM_WHEEL_NUM; i++)
    {
        wheel_rpm[i] = wheel_linear_mm_s[i] * factor;
    }
    return ERR_NONE;
}
