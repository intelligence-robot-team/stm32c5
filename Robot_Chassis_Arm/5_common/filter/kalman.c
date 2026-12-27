/*!
 * @file    kalman.c
 * @brief   通用一维角度 + 陀螺零偏卡尔曼滤波实现：先验预测、增益计算、后验校正。
 */

#include "kalman.h"
#include <math.h>
#include <stddef.h>

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验噪声参数后复位角度、零偏、协方差与增益。
 */
error_code_m Kalman_Init(Kalman_t *kf, float q_angle, float q_bias, float r_measure) {
	/* 1：检查输入指针 */
	if (kf == NULL) {
		return ERR_PARAM;
	}

	/* 2：噪声参数必须有限，q 非负，r 为正 */
	if (!isfinite(q_angle) || !isfinite(q_bias) || !isfinite(r_measure) || (q_angle < 0.0f) ||
	    (q_bias < 0.0f) || !(r_measure > 0.0f)) {
		return ERR_PARAM;
	}

	/* 3：保存噪声参数，清零状态、协方差与增益 */
	kf->q_angle = q_angle;
	kf->q_bias = q_bias;
	kf->r_measure = r_measure;
	kf->angle = 0.0f;
	kf->bias = 0.0f;
	kf->rate = 0.0f;
	kf->p[0][0] = 0.0f;
	kf->p[0][1] = 0.0f;
	kf->p[1][0] = 0.0f;
	kf->p[1][1] = 0.0f;
	kf->k[0] = 0.0f;
	kf->k[1] = 0.0f;
	kf->initialized = true;
	return ERR_NONE;
}

/*!
 * @brief 执行一次“预测 → 增益 → 校正”，返回融合角度。
 */
float Kalman_Update(Kalman_t *kf, float acc_angle, float gyro_rate, float dt_s) {
	float s;
	float y;
	float p00_temp;
	float p01_temp;

	/* 1：检查输入指针 */
	if (kf == NULL) {
		return 0.0f;
	}

	/* 2：尚未初始化时不做滤波，返回当前角度 */
	if (!kf->initialized) {
		return kf->angle;
	}

	/* 3：输入必须有限且采样周期为正，否则忽略本次调用 */
	if (!(dt_s > 0.0f) || !isfinite(dt_s) || !isfinite(acc_angle) || !isfinite(gyro_rate)) {
		return kf->angle;
	}

	/* 4：先验状态预测：angle += (gyro - bias) * dt */
	kf->rate = gyro_rate - kf->bias;
	kf->angle += dt_s * kf->rate;

	/* 5：先验误差协方差预测 */
	kf->p[0][0] += dt_s * (dt_s * kf->p[1][1] - kf->p[0][1] - kf->p[1][0] + kf->q_angle);
	kf->p[0][1] -= dt_s * kf->p[1][1];
	kf->p[1][0] -= dt_s * kf->p[1][1];
	kf->p[1][1] += kf->q_bias * dt_s;

	/* 6：卡尔曼增益 */
	s = kf->p[0][0] + kf->r_measure;
	kf->k[0] = kf->p[0][0] / s;
	kf->k[1] = kf->p[1][0] / s;

	/* 7：后验状态更新：用 acc_angle 校正 angle 和 bias */
	y = acc_angle - kf->angle;
	kf->angle += kf->k[0] * y;
	kf->bias += kf->k[1] * y;

	/* 8：后验误差协方差更新 */
	p00_temp = kf->p[0][0];
	p01_temp = kf->p[0][1];
	kf->p[0][0] -= kf->k[0] * p00_temp;
	kf->p[0][1] -= kf->k[0] * p01_temp;
	kf->p[1][0] -= kf->k[1] * p00_temp;
	kf->p[1][1] -= kf->k[1] * p01_temp;

	return kf->angle;
}
