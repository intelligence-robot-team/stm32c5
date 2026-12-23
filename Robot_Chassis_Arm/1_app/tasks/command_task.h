/**
 ******************************************************************************
 * @file    command_task.h
 * @brief   命令任务：5 ms 周期，从环形缓冲区取遥控命令并分发给运动/底盘任务。
 ******************************************************************************
 */

#ifndef COMMAND_TASK_H
#define COMMAND_TASK_H

#include "error_code.h"

/* 创建 command_task（5 ms 周期，普通优先级）。 */
error_code_t CommandTask_Init(void);

#endif /* COMMAND_TASK_H */
