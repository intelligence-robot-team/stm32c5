/*!
 * @file    pid.h
 * @brief   通用 PID 控制器（位置式 + 增量式），与项目无关。
 *
 * 输入 error 与输出使用同一套工程单位（由调用者决定，如 mm→mm/s、deg→deg/s）。
 */

#ifndef PID_H
#define PID_H

#include <stddef.h>
#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*!
 * @brief PID 控制器实例：增益、输出限幅以及位置式/增量式共用的历史状态。
 */
typedef struct {
	float kp;          /*!< 比例系数 */
	float ki;          /*!< 积分系数 */
	float kd;          /*!< 微分系数 */
	float out_min;     /*!< 输出下限 */
	float out_max;     /*!< 输出上限 */
	float integral;    /*!< 积分累计（error * dt），位置式使用 */
	float prev_error;  /*!< 上次误差，用于微分 */
	bool has_prev;     /*!< 是否已有上次误差（首拍微分输出 0，避免冲击） */
	float prev2_error; /*!< 增量式：再前一拍误差 */
	float output;      /*!< 增量式：累计输出；位置式不使用 */
} PidController_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 设置增益与输出限幅，并复位积分/微分状态。
 * @param pid 控制器实例。
 * @param kp 比例系数。
 * @param ki 积分系数。
 * @param kd 微分系数。
 * @param out_min 输出下限。
 * @param out_max 输出上限。
 * @return 成功返回 ERR_NONE；pid 为空或 out_min >= out_max 返回 ERR_PARAM。
 */
error_code_m Pid_Init(PidController_t *pid, float kp, float ki, float kd, float out_min,
                      float out_max);

/*!
 * @brief 清零积分和微分历史，保留增益和限幅（切换目标时调用）。
 * @param pid 控制器实例。
 * @return None
 */
void Pid_Reset(PidController_t *pid);

/*!
 * @brief 位置式 PID：按当前误差和采样周期计算一次输出。
 *
 * 输出限制在 [out_min, out_max]，输出饱和时冻结积分（简单抗饱和）；首拍微分项为 0。
 * @param pid 控制器实例。
 * @param error 当前误差。
 * @param dt_s 采样周期，单位 s。
 * @return 本拍输出；pid 为空或 dt_s <= 0 时返回 0。
 */
float Pid_Update_Position(PidController_t *pid, float error, float dt_s);

/*!
 * @brief 增量式 PID：Δu = Kp*Δe + Ki*e*dt + Kd*Δ²e/dt，输出累加并限幅。
 *
 * 输出已到限幅且误差往同方向推时，本次不累加 Ki*e*dt。首拍按 Kp*e + Ki*e*dt 启动、
 * 微分项为 0；之后才使用前两拍误差做差分。与 Pid_Update_Position 共用历史字段，
 * 同一控制器实例只能固定使用其中一种更新方式，不要交替调用。
 * @param pid 控制器实例。
 * @param error 当前误差。
 * @param dt_s 采样周期，单位 s。
 * @return 累加并限幅后的输出；pid 为空或 dt_s <= 0 时返回 0。
 */
float Pid_Update_Incremental(PidController_t *pid, float error, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
