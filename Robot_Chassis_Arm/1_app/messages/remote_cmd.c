/**
 ******************************************************************************
 * @file    remote_cmd.c
 * @brief   遥控指令环形缓冲区读取接口的弱符号占位实现。
 *
 * 真正的实现由通讯层/环形缓冲区侧提供同名强符号。未接入时这里始终返回 false，
 * command_task 会因此保持断连并下发停止指令。
 ******************************************************************************
 */

#include "remote_cmd.h"

#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#endif
bool RemoteCmdSource_Pop(RemoteCmdDto_t *out_cmd)
{
    (void)out_cmd;
    return false;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#endif
void RemoteFeedback_Send(const Chassis_Feedback_t *feedback)
{
    (void)feedback;
}
