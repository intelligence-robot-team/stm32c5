/*!
 * @file    topics.h
 * @brief   项目级 Topic 初始化与统一控制命令的发布/接收接口。
 *
 * Topic / Subscriber 存储由 topics.c 私有管理，其他模块不直接访问。
 */

#ifndef TOPICS_H
#define TOPICS_H

#include "pubsub.h"
#include "motion_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化全部 Topic 与 Subscriber；须在创建任务前调用。
 *        仿真复位时可在确认没有任务使用这些 Topic 后重新调用。
 * @return PUBSUB_OK 表示成功；否则返回 PubSub 模块的错误状态。
 */
PubSubStatus_m Topics_Init(void);

/*!
 * @brief 发布一条统一控制命令（仅 command_task 调用）。
 * @param cmd 待发布的命令。
 * @param lock_wait 等待 Topic 发布锁的 tick 数；广播本身零等待。
 * @param res 发布结果明细（总订阅数/成功数/失败数）；传 NULL 表示不关心。
 * @return PUBSUB_OK 表示成功；否则返回 PubSub_Publish 的错误状态。
 */
PubSubStatus_m Topics_Publish_Motion_Cmd(const MotionCmd_t *cmd, TickType_t lock_wait,
                                         PubSubResult_t *res);

/*!
 * @brief 接收一条统一控制命令（仅 control_task 调用）。
 * @param out_cmd 输出接收到的命令。
 * @param wait 等待 tick 数；wait=0 时无消息立即返回 PUBSUB_TIMEOUT。
 * @return PUBSUB_OK 表示成功；否则返回 PubSub_Receive 的错误状态。
 */
PubSubStatus_m Topics_Receive_Motion_Cmd(MotionCmd_t *out_cmd, TickType_t wait);

#ifdef __cplusplus
}
#endif

#endif /* TOPICS_H */
