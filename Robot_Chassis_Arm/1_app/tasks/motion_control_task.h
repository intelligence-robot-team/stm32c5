/**
 ******************************************************************************
 * @file    motion_control_task.h
 * @brief   运动闭环任务：5 ms 周期，接收 MotionCmd_t 并驱动 Motion 服务。
 ******************************************************************************
 */

#ifndef MOTION_CONTROL_TASK_H
#define MOTION_CONTROL_TASK_H

#include "error_code.h"

/* 创建 motion_control_task（5 ms 周期，次高优先级）。 */
error_code_t MotionControlTask_Init(void);

#endif /* MOTION_CONTROL_TASK_H */
