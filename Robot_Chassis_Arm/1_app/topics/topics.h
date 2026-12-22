/**
 ******************************************************************************
 * @file    topics.h
 * @brief   项目级 Topic / Subscriber 声明与初始化（启动阶段注册，运行期不增删）。
 ******************************************************************************
 */

#ifndef TOPICS_H
#define TOPICS_H

#include "pubsub.h"
#include "chassis_cmd.h"
#include "motion_cmd.h"
#include "remote_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

extern PubSubTopic_t      g_topic_chassis_cmd; /* ChassisCmd_t：底盘执行命令 */
extern PubSubSubscriber_t g_sub_chassis_cmd;   /* chassis_task，LATEST ×1 */

extern PubSubTopic_t      g_topic_motion_cmd;  /* MotionCmd_t：运动目标命令 */
extern PubSubSubscriber_t g_sub_motion_cmd;    /* motion_control_task，LATEST ×1 */

extern PubSubTopic_t      g_topic_remote_cmd;  /* RemoteCmdDto_t：上位机逻辑命令（预留，原 command_task 已移除） */
extern PubSubSubscriber_t g_sub_remote_cmd;    /* 预留，FIFO ×APP_REMOTE_RX_QUEUE_LEN，当前无消费者 */

/* 初始化全部 Topic 与 Subscriber；须在创建任务前调用。 */
PubSubStatus_t Topics_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* TOPICS_H */
