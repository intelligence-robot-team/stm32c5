/**
 ******************************************************************************
 * @file    lowpass.c
 * @brief   通用一阶/二阶低通滤波器实现。
 ******************************************************************************
 */

#include "lowpass.h"
#include <math.h>
#include <stddef.h>

#define LOWPASS_PI 3.14159265358979323846f

static bool lowpass_args_valid(float cutoff_hz, float dt_s)
{
    float nyquist;

    if (!isfinite(cutoff_hz) || !isfinite(dt_s) || !(dt_s > 0.0f) ||
        !(cutoff_hz > 0.0f))
    {
        return false;
    }
    nyquist = 0.5f / dt_s;
    return cutoff_hz < nyquist;
}

error_code_t LowPass1_Init(LowPass1 *lp, float cutoff_hz, float dt_s)
{
    float rc;

    if ((lp == NULL) || !lowpass_args_valid(cutoff_hz, dt_s))
    {
        return ERR_PARAM;
    }

    rc         = 1.0f / (2.0f * LOWPASS_PI * cutoff_hz);
    lp->alpha  = dt_s / (rc + dt_s);
    lp->output = 0.0f;
    lp->initialized = false;
    return ERR_NONE;
}

void LowPass1_Reset(LowPass1 *lp, float value)
{
    if (lp == NULL)
    {
        return;
    }
    if (!isfinite(value))
    {
        return;
    }
    lp->output      = value;
    lp->initialized = true;
}

float LowPass1_Update(LowPass1 *lp, float input)
{
    if (lp == NULL)
    {
        return 0.0f;
    }
    if (!isfinite(input))
    {
        return lp->output;
    }
    if (!lp->initialized)
    {
        lp->output      = input;
        lp->initialized = true;
        return lp->output;
    }
    lp->output += lp->alpha * (input - lp->output);
    return lp->output;
}

error_code_t LowPass2_Init(LowPass2 *lp, float cutoff_hz, float dt_s)
{
    const float q = 0.70710678118654752440f; /* Butterworth Q = 1/sqrt(2) */
    float k;
    float norm;

    if ((lp == NULL) || !lowpass_args_valid(cutoff_hz, dt_s))
    {
        return ERR_PARAM;
    }

    /* bilinear: K = tan(pi * fc * dt)，H(z) 的 a0 归一化为 1 */
    k    = tanf(LOWPASS_PI * cutoff_hz * dt_s);
    norm = 1.0f / (1.0f + k / q + k * k);

    lp->b0 = k * k * norm;
    lp->b1 = 2.0f * lp->b0;
    lp->b2 = lp->b0;
    lp->a1 = 2.0f * (k * k - 1.0f) * norm;
    lp->a2 = (1.0f - k / q + k * k) * norm;

    lp->x1 = 0.0f;
    lp->x2 = 0.0f;
    lp->y1 = 0.0f;
    lp->y2 = 0.0f;
    lp->initialized = false;
    return ERR_NONE;
}

void LowPass2_Reset(LowPass2 *lp, float value)
{
    if (lp == NULL)
    {
        return;
    }
    if (!isfinite(value))
    {
        return;
    }
    lp->x1 = value;
    lp->x2 = value;
    lp->y1 = value;
    lp->y2 = value;
    lp->initialized = true;
}

float LowPass2_Update(LowPass2 *lp, float input)
{
    float y;

    if (lp == NULL)
    {
        return 0.0f;
    }
    if (!isfinite(input))
    {
        return lp->y1;
    }
    if (!lp->initialized)
    {
        LowPass2_Reset(lp, input);
        return input;
    }
    y = lp->b0 * input + lp->b1 * lp->x1 + lp->b2 * lp->x2
        - lp->a1 * lp->y1 - lp->a2 * lp->y2;

    lp->x2 = lp->x1;
    lp->x1 = input;
    lp->y2 = lp->y1;
    lp->y1 = y;
    return y;
}
