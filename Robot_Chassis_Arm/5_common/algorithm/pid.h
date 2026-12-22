/**
 ******************************************************************************
 * @file    pid.h
 * @brief   通用 PID 控制器（位置式，带简单抗饱和），与项目无关。
 *
 * 输入 error 与输出使用同一套工程单位（由调用者决定，如 mm→mm/s、deg→deg/s）。
 ******************************************************************************
 */

#ifndef PID_H
#define PID_H

#include <stddef.h>
#include <stdbool.h>
#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp;          /* 比例系数 */
    float ki;          /* 积分系数 */
    float kd;          /* 微分系数 */
    float out_min;     /* 输出下限 */
    float out_max;     /* 输出上限 */
    float integral;    /* 积分累计（error * dt） */
    float prev_error;  /* 上次误差，用于微分 */
    bool  has_prev;    /* 是否已有上次误差（首拍微分输出 0，避免冲击） */
} PidController_t;

/* 用途：设置增益与输出限幅并复位积分/微分状态。 */
error_code_t Pid_Init(PidController_t *pid, float kp, float ki, float kd,
                      float out_min, float out_max);

/* 用途：清零积分和微分历史（切换目标时调用），保留增益和限幅。 */
void Pid_Reset(PidController_t *pid);

/* 用途：按当前误差和周期 dt_s 计算一次输出；输出限制在 [out_min, out_max]，
 * 输出饱和时冻结积分（简单抗饱和）。pid 为空或 dt_s<=0 时返回 0。 */
float Pid_Update(PidController_t *pid, float error, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
