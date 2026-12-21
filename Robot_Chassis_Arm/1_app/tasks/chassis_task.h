/**
 ******************************************************************************
 * @file    chassis_task.h
 * @brief   底盘执行任务：5 ms 周期，里程计更新 + 执行 ChassisCmd_t + 发布遥测快照。
 ******************************************************************************
 */

#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "error_code.h"

/* 创建 chassis_task（5 ms 固定周期，最高优先级）。 */
error_code_t ChassisTask_Init(void);

#endif /* CHASSIS_TASK_H */
