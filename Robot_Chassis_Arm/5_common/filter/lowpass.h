/*!
 * @file    lowpass.h
 * @brief   通用一阶/二阶低通滤波器（与硬件无关，浮点）。
 *
 * 一阶：y[n] = y[n-1] + alpha * (x[n] - y[n-1])，
 *       alpha = dt / (RC + dt)，RC = 1 / (2*pi*cutoff_hz)。
 * 二阶：双线性变换的 Butterworth 二阶低通（Q = 1/sqrt(2)），Direct Form I。
 * 截止频率 cutoff_hz、采样周期 dt_s（秒）在 Init 时固定；Init 校验
 * 0 < cutoff_hz < 1/(2*dt_s)。首次 Update 直接用输入初始化状态，避免零初值冲击。
 */

#ifndef LOWPASS_H
#define LOWPASS_H

#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 一阶低通滤波器实例。
 */
typedef struct {
	float alpha;      /*!< 一阶平滑系数 (0,1) */
	float output;     /*!< y[n-1] */
	bool initialized; /*!< 是否已有输出，首次 Update 直接采用输入 */
} LowPass1_t;

/*!
 * @brief 二阶 Butterworth 低通滤波器实例（Direct Form I）。
 */
typedef struct {
	float b0, b1, b2; /*!< 分子系数（a0 已归一化为 1） */
	float a1, a2;     /*!< 分母反馈系数 */
	float x1, x2;     /*!< x[n-1], x[n-2] */
	float y1, y2;     /*!< y[n-1], y[n-2] */
	bool initialized; /*!< 是否已有输出，首次 Update 直接采用输入 */
} LowPass2_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 一阶低通初始化：根据截止频率与采样周期计算平滑系数 alpha。
 * @param lp 一阶低通滤波器实例。
 * @param cutoff_hz 截止频率，单位 Hz，须满足 0 < cutoff_hz < 1/(2·dt_s)。
 * @param dt_s 采样周期，单位 s，须为正且有限。
 * @return 成功返回 ERR_NONE；lp 为空或参数非法返回 ERR_PARAM。
 */
error_code_m LowPass1_Init(LowPass1_t *lp, float cutoff_hz, float dt_s);

/*!
 * @brief 用 value 预置一阶低通输出，并标记为已初始化。
 * @param lp 一阶低通滤波器实例。
 * @param value 预置输出值，非有限值时忽略。
 * @return None
 */
void LowPass1_Reset(LowPass1_t *lp, float value);

/*!
 * @brief 输入一个采样，返回一阶低通滤波输出。
 * @param lp 一阶低通滤波器实例。
 * @param input 本次输入采样。
 * @return 滤波输出；lp 为空返回 0；输入非有限返回当前输出；首次 Update 直接返回输入。
 */
float LowPass1_Update(LowPass1_t *lp, float input);

/*!
 * @brief 二阶 Butterworth 低通初始化：Q = 1/sqrt(2)，双线性变换求系数。
 * @param lp 二阶低通滤波器实例。
 * @param cutoff_hz 截止频率，单位 Hz，须满足 0 < cutoff_hz < 1/(2·dt_s)。
 * @param dt_s 采样周期，单位 s，须为正且有限。
 * @return 成功返回 ERR_NONE；lp 为空或参数非法返回 ERR_PARAM。
 */
error_code_m LowPass2_Init(LowPass2_t *lp, float cutoff_hz, float dt_s);

/*!
 * @brief 用 value 预置二阶低通的 x1/x2/y1/y2（直流稳态），并标记为已初始化。
 * @param lp 二阶低通滤波器实例。
 * @param value 预置状态值，非有限值时忽略。
 * @return None
 */
void LowPass2_Reset(LowPass2_t *lp, float value);

/*!
 * @brief 输入一个采样，返回二阶低通滤波输出（Direct Form I）。
 * @param lp 二阶低通滤波器实例。
 * @param input 本次输入采样。
 * @return 滤波输出；lp 为空返回 0；输入非有限返回当前输出；首次 Update 直接返回输入。
 */
float LowPass2_Update(LowPass2_t *lp, float input);

#ifdef __cplusplus
}
#endif

#endif /* LOWPASS_H */
