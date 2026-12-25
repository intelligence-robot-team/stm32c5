/**
 ******************************************************************************
 * @file    topics.h
 * @brief   项目级 Topic 初始化与统一控制命令的发布/接收接口。
 *
 * Topic / Subscriber 存储由 topics.c 私有管理，其他模块不直接访问。
 ******************************************************************************
 */

#ifndef TOPICS_H
#define TOPICS_H

#include "pubsub.h"
#include "motion_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化全部 Topic 与 Subscriber；须在创建任务前调用。
 * 仿真复位时可在确认没有任务使用这些 Topic 后重新调用。 */
PubSubStatus_t Topics_Init(void);

/* 发布一条统一控制命令（仅 command_task 调用）。 */
PubSubStatus_t Topics_PublishMotionCmd(const MotionCmd_t *cmd, TickType_t lock_wait,
                                       PubSubResult_t *res);

/* 接收一条统一控制命令（仅 control_task 调用）；wait=0 时无消息返回 PUBSUB_TIMEOUT。 */
PubSubStatus_t Topics_ReceiveMotionCmd(MotionCmd_t *out_cmd, TickType_t wait);

#ifdef __cplusplus
}
#endif

#endif /* TOPICS_H */
