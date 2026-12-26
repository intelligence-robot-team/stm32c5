/*!
 * @file    kalman.h
 * @brief   通用一维角度 + 陀螺零偏卡尔曼滤波（与具体硬件、单位无关）。
 *
 * 状态为 [angle, gyro_bias]：
 *   - 预测：用去偏后的 gyro_rate 积分角度；
 *   - 观测：acc_angle（例如加速度计解算出的角度）。
 * acc_angle 与 gyro_rate 必须在同一角度单位下（deg 或 rad 均可），
 * gyro_rate 的时间单位与 dt_s 一致（通常 deg/s、s）。
 */

#ifndef KALMAN_H
#define KALMAN_H

#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @brief 一维角度 + 陀螺零偏卡尔曼滤波器实例。
 */
typedef struct {
	float angle;      /*!< 当前融合角度（与 acc/gyro 同一角度单位） */
	float bias;       /*!< 陀螺仪零偏估计（与 gyro 相同的单位） */
	float rate;       /*!< 去偏后的角速度 */
	float p[2][2];    /*!< 估计误差协方差矩阵 */
	float q_angle;    /*!< 角度过程噪声方差 */
	float q_bias;     /*!< 陀螺仪零偏过程噪声方差 */
	float r_measure;  /*!< 角度测量噪声方差 */
	float k[2];       /*!< 卡尔曼增益 */
	bool initialized; /*!< 是否已成功 Kalman_Init 过 */
} Kalman_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 校验噪声参数（q >= 0，r > 0），设置噪声并复位角度/协方差状态。
 * @param kf 卡尔曼滤波器实例。
 * @param q_angle 角度过程噪声方差，必须非负且有限。
 * @param q_bias 零偏过程噪声方差，必须非负且有限。
 * @param r_measure 角度测量噪声方差，必须为正且有限。
 * @return 成功返回 ERR_NONE；kf 为空或噪声参数非法返回 ERR_PARAM。
 */
error_code_m Kalman_Init(Kalman_t *kf, float q_angle, float q_bias, float r_measure);

/*!
 * @brief 执行一次预测 + 校正，返回融合后的角度。
 *
 * acc_angle/gyro_rate 非有限值或 dt_s <= 0 时忽略本次调用、返回当前 angle，不改状态。
 * @param kf 卡尔曼滤波器实例。
 * @param acc_angle 观测角度（如加速度计解算角度）。
 * @param gyro_rate 陀螺角速度，单位与 acc_angle 一致。
 * @param dt_s 采样周期，单位 s。
 * @return 融合角度；kf 为空返回 0，未初始化或输入无效返回当前 angle。
 */
float Kalman_Update(Kalman_t *kf, float acc_angle, float gyro_rate, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* KALMAN_H */
