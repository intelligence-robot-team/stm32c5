/**
 ******************************************************************************
 * @file    kalman.c
 * @brief   通用一维角度 + 陀螺零偏卡尔曼滤波实现。
 ******************************************************************************
 */

#include "kalman.h"
#include <math.h>
#include <stddef.h>

error_code_t Kalman_Init(Kalman *kf, float q_angle, float q_bias, float r_measure)
{
    if (kf == NULL)
    {
        return ERR_PARAM;
    }
    if (!isfinite(q_angle) || !isfinite(q_bias) || !isfinite(r_measure) ||
        (q_angle < 0.0f) || (q_bias < 0.0f) || !(r_measure > 0.0f))
    {
        return ERR_PARAM;
    }

    kf->q_angle = q_angle;
    kf->q_bias  = q_bias;
    kf->r_measure = r_measure;
    kf->angle = 0.0f;
    kf->bias  = 0.0f;
    kf->rate  = 0.0f;
    kf->p[0][0] = 0.0f;
    kf->p[0][1] = 0.0f;
    kf->p[1][0] = 0.0f;
    kf->p[1][1] = 0.0f;
    kf->k[0] = 0.0f;
    kf->k[1] = 0.0f;
    kf->initialized = true;
    return ERR_NONE;
}

float Kalman_Update(Kalman *kf, float acc_angle, float gyro_rate, float dt_s)
{
    float s;
    float y;
    float p00_temp;
    float p01_temp;

    if (kf == NULL)
    {
        return 0.0f;
    }
    if (!kf->initialized)
    {
        return kf->angle;
    }
    if (!(dt_s > 0.0f) || !isfinite(dt_s) ||
        !isfinite(acc_angle) || !isfinite(gyro_rate))
    {
        return kf->angle;
    }

    /* 1. 先验状态预测：angle += (gyro - bias) * dt */
    kf->rate   = gyro_rate - kf->bias;
    kf->angle += dt_s * kf->rate;

    /* 2. 先验误差协方差预测 */
    kf->p[0][0] += dt_s * (dt_s * kf->p[1][1] - kf->p[0][1] - kf->p[1][0] +
                           kf->q_angle);
    kf->p[0][1] -= dt_s * kf->p[1][1];
    kf->p[1][0] -= dt_s * kf->p[1][1];
    kf->p[1][1] += kf->q_bias * dt_s;

    /* 3. 卡尔曼增益 */
    s         = kf->p[0][0] + kf->r_measure;
    kf->k[0]  = kf->p[0][0] / s;
    kf->k[1]  = kf->p[1][0] / s;

    /* 4. 后验状态更新：用 acc_angle 校正 angle 和 bias */
    y          = acc_angle - kf->angle;
    kf->angle += kf->k[0] * y;
    kf->bias  += kf->k[1] * y;

    /* 5. 后验误差协方差更新 */
    p00_temp = kf->p[0][0];
    p01_temp = kf->p[0][1];
    kf->p[0][0] -= kf->k[0] * p00_temp;
    kf->p[0][1] -= kf->k[0] * p01_temp;
    kf->p[1][0] -= kf->k[1] * p00_temp;
    kf->p[1][1] -= kf->k[1] * p01_temp;

    return kf->angle;
}
