/*!
 * @file    lowpass.c
 * @brief   通用一阶/二阶低通滤波器实现：一阶 RC 滤波，二阶双线性变换 Butterworth。
 */

#include "lowpass.h"
#include <math.h>
#include <stddef.h>

/*================================================= 宏定义 =================================================*/
#define LOWPASS_PI (3.14159265358979323846f)            /*!< 圆周率 */
#define LOWPASS_NYQUIST_FACTOR (0.5f)                   /*!< 奈奎斯特频率 = 0.5 / dt_s */
#define LOWPASS_BUTTERWORTH_Q (0.70710678118654752440f) /*!< 二阶 Butterworth Q = 1/sqrt(2) */
#define LOWPASS_TWO (2.0f)                              /*!< 滤波公式中的常数 2 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 检查截止频率与采样周期：均为有限正数，且截止频率低于奈奎斯特频率。
 */
static bool lowpass_args_valid(float cutoff_hz, float dt_s) {
	float nyquist;

	/* 1：两者必须是有限的正数 */
	if (!isfinite(cutoff_hz) || !isfinite(dt_s) || !(dt_s > 0.0f) || !(cutoff_hz > 0.0f)) {
		return false;
	}

	/* 2：截止频率必须低于采样率的一半 */
	nyquist = LOWPASS_NYQUIST_FACTOR / dt_s;
	return cutoff_hz < nyquist;
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验参数后计算一阶 RC 平滑系数 alpha，并复位输出。
 */
error_code_m LowPass1_Init(LowPass1_t *lp, float cutoff_hz, float dt_s) {
	float rc;

	/* 1：检查输入指针与参数 */
	if ((lp == NULL) || !lowpass_args_valid(cutoff_hz, dt_s)) {
		return ERR_PARAM;
	}

	/* 2：RC = 1 / (2π·fc)，alpha = dt / (RC + dt) */
	rc = 1.0f / (LOWPASS_TWO * LOWPASS_PI * cutoff_hz);
	lp->alpha = dt_s / (rc + dt_s);

	/* 3：输出清零并标记为未初始化，首次 Update 直接采用输入 */
	lp->output = 0.0f;
	lp->initialized = false;
	return ERR_NONE;
}

/*!
 * @brief 用给定值预置一阶低通输出。
 */
void LowPass1_Reset(LowPass1_t *lp, float value) {
	/* 1：检查输入指针与数值有效性 */
	if (lp == NULL) {
		return;
	}
	if (!isfinite(value)) {
		return;
	}

	/* 2：写入输出并标记为已初始化 */
	lp->output = value;
	lp->initialized = true;
}

/*!
 * @brief 一阶低通更新：首次采用输入，之后 y += alpha * (x - y)。
 */
float LowPass1_Update(LowPass1_t *lp, float input) {
	/* 1：检查输入指针 */
	if (lp == NULL) {
		return 0.0f;
	}

	/* 2：非有限输入直接返回当前输出 */
	if (!isfinite(input)) {
		return lp->output;
	}

	/* 3：首次 Update 直接用输入建立初值，避免零初值冲击 */
	if (!lp->initialized) {
		lp->output = input;
		lp->initialized = true;
		return lp->output;
	}

	/* 4：一阶低通递推 */
	lp->output += lp->alpha * (input - lp->output);
	return lp->output;
}

/*!
 * @brief 校验参数后用双线性变换计算二阶 Butterworth 系数，并复位状态。
 */
error_code_m LowPass2_Init(LowPass2_t *lp, float cutoff_hz, float dt_s) {
	const float q = LOWPASS_BUTTERWORTH_Q;
	float k;
	float norm;

	/* 1：检查输入指针与参数 */
	if ((lp == NULL) || !lowpass_args_valid(cutoff_hz, dt_s)) {
		return ERR_PARAM;
	}

	/* 2：双线性变换：K = tan(π·fc·dt)，H(z) 的 a0 归一化为 1 */
	k = tanf(LOWPASS_PI * cutoff_hz * dt_s);
	norm = 1.0f / (1.0f + k / q + k * k);

	/* 3：分子系数 b0、b1 = 2·b0、b2 = b0 */
	lp->b0 = k * k * norm;
	lp->b1 = LOWPASS_TWO * lp->b0;
	lp->b2 = lp->b0;

	/* 4：分母反馈系数 a1、a2 */
	lp->a1 = LOWPASS_TWO * (k * k - 1.0f) * norm;
	lp->a2 = (1.0f - k / q + k * k) * norm;

	/* 5：历史状态清零并标记为未初始化 */
	lp->x1 = 0.0f;
	lp->x2 = 0.0f;
	lp->y1 = 0.0f;
	lp->y2 = 0.0f;
	lp->initialized = false;
	return ERR_NONE;
}

/*!
 * @brief 用给定值预置二阶低通的全部历史状态（直流稳态）。
 */
void LowPass2_Reset(LowPass2_t *lp, float value) {
	/* 1：检查输入指针与数值有效性 */
	if (lp == NULL) {
		return;
	}
	if (!isfinite(value)) {
		return;
	}

	/* 2：输入输出历史全部置为 value，并标记为已初始化 */
	lp->x1 = value;
	lp->x2 = value;
	lp->y1 = value;
	lp->y2 = value;
	lp->initialized = true;
}

/*!
 * @brief 二阶低通更新：Direct Form I 递推并后移历史状态。
 */
float LowPass2_Update(LowPass2_t *lp, float input) {
	float y;

	/* 1：检查输入指针 */
	if (lp == NULL) {
		return 0.0f;
	}

	/* 2：非有限输入直接返回当前输出 */
	if (!isfinite(input)) {
		return lp->y1;
	}

	/* 3：首次 Update 直接用输入建立历史状态，避免零初值冲击 */
	if (!lp->initialized) {
		LowPass2_Reset(lp, input);
		return input;
	}

	/* 4：Direct Form I：y = b0·x + b1·x1 + b2·x2 - a1·y1 - a2·y2 */
	y = lp->b0 * input + lp->b1 * lp->x1 + lp->b2 * lp->x2 - lp->a1 * lp->y1 - lp->a2 * lp->y2;

	/* 5：输入输出历史后移一拍 */
	lp->x2 = lp->x1;
	lp->x1 = input;
	lp->y2 = lp->y1;
	lp->y1 = y;
	return y;
}
