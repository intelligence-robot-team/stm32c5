/**
 ******************************************************************************
 * @file    math_utils.h
 * @brief   通用标量数学工具（header-only，与项目业务、HAL、RTOS 无关）。
 *
 * 只放不依赖浮点数学库的纯数学小工具。
 ******************************************************************************
 */

#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 把 value 限幅到闭区间 [min_value, max_value]。
 * 调用者保证 min_value <= max_value；区间内原样返回，NaN 也原样返回。
 */
static inline float Math_Clamp(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }
    return value;
}

/**
 * 把角度（deg）折到 [-180, 180]。
 * 输入应当是有限值；边界 +180 与 -180 均保留，NaN 原样返回。
 */
static inline float Math_WrapDeg180(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

#ifdef __cplusplus
}
#endif

#endif /* MATH_UTILS_H */
