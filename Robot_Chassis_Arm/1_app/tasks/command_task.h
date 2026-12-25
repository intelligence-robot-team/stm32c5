/**
 ******************************************************************************
 * @file    command_task.h
 * @brief   命令任务：BSP RX 中断通知后立即取遥控命令并分发；超时按 300 ms 计数心跳判。
 ******************************************************************************
 */

#ifndef COMMAND_TASK_H
#define COMMAND_TASK_H

#include "error_code.h"

/* 创建 command_task（事件驱动，普通优先级）。 */
error_code_t CommandTask_Init(void);

/* 通讯 RX 中断/回调里调用：唤醒 command_task 去读 Can 槽位，不在中断里解析/分发。 */
void CommandTask_NotifyFromIsr(void);

#endif /* COMMAND_TASK_H */
