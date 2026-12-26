/*!
 * @file    math_utils.h
 * @brief   通用标量数学工具（header-only，与项目业务、HAL、RTOS 无关）。
 *
 * 只放不依赖浮点数学库的纯数学小工具。
 */

#ifndef MATH_UTILS_H
#define MATH_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @brief 把 value 限幅到闭区间 [min_value, max_value]。
 *
 * 调用者保证 min_value <= max_value；区间内原样返回，NaN 也原样返回。
 * @param value 待限幅的数值。
 * @param min_value 区间下限。
 * @param max_value 区间上限。
 * @return 限幅后的数值。
 */
static inline float Math_Clamp(float value, float min_value, float max_value) {
	/* 1：超过上限时取上限 */
	if (value > max_value) {
		return max_value;
	}

	/* 2：低于下限时取下限 */
	if (value < min_value) {
		return min_value;
	}
	return value;
}

/*!
 * @brief 把角度（deg）折到 [-180, 180]。
 *
 * 输入应当是有限值；边界 +180 与 -180 均保留，NaN 原样返回。
 * @param deg 输入角度，单位 deg。
 * @return 折算到 [-180, 180] 的角度，单位 deg。
 */
static inline float Math_Wrap_Deg180(float deg) {
	/* 1：大于 +180 的部分每次减去一整圈 */
	while (deg > 180.0f) {
		deg -= 360.0f;
	}

	/* 2：小于 -180 的部分每次加回一整圈 */
	while (deg < -180.0f) {
		deg += 360.0f;
	}
	return deg;
}

#ifdef __cplusplus
}
#endif

#endif /* MATH_UTILS_H */
