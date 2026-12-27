/*!
 * @file    command_task.h
 * @brief   命令任务：BSP RX 中断通知后立即取遥控命令并分发；超时按 300 ms 计数心跳判。
 */

#ifndef COMMAND_TASK_H
#define COMMAND_TASK_H

#include "error_code.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 创建 command_task（事件驱动，普通优先级）。
 *        任务直接使用 BSP 填入 device_handles 的 g_host_link，通过 HostLink_Read/HostLink_Write
 *        收发帧，不再重复传入链路参数，也不接触 Can 句柄与槽位号。
 * @return ERR_NONE 创建成功；g_host_link 未绑定返回 ERR_PARAM；Topic 初始化或任务创建失败返回 ERR_FAIL。
 */
error_code_m CommandTask_Init(void);

/*!
 * @brief 通讯 RX 中断/回调里调用：唤醒 command_task 去读上位机链路，不在中断里解析/分发。
 * @return None
 */
void CommandTask_NotifyFromIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMAND_TASK_H */
