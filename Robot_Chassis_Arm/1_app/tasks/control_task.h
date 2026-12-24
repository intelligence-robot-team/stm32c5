/**
 ******************************************************************************
 * @file    control_task.h
 * @brief   唯一周期控制任务：5 ms 读里程计 → 选模式算速度 → 统一输出 → 请求下一帧。
 ******************************************************************************
 */

#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "error_code.h"

/* 创建 control_task（5 ms 固定周期，最高应用任务优先级）。 */
error_code_t ControlTask_Init(void);

#endif /* CONTROL_TASK_H */
