/*!
 * @file    remote_cmd.c
 * @brief   遥控指令环形缓冲区读取接口的弱符号占位实现。
 *
 * 真正的实现由通讯层/环形缓冲区侧提供同名强符号。未接入时这里始终返回 false，
 * command_task 会因此保持断连并下发停止指令。
 */

#include "remote_cmd.h"

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 弱符号占位：没有任何实现接入时，始终报告“没有新消息”。
 */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#endif
bool RemoteCmdSource_Pop(RemoteCmdDto_t *out_cmd)
{
	/* 1：忽略输出指针，不写入任何内容 */
	(void)out_cmd;
	return false;
}

/*!
 * @brief 弱符号占位：没有任何实现接入时，不回传任何数据。
 */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#endif
void RemoteFeedback_Send(const Chassis_Feedback_t *feedback)
{
	/* 1：忽略快照指针，不做任何发送 */
	(void)feedback;
}
