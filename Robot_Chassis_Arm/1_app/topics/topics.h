/*!
 * @file    topics.h
 * @brief   项目级 Topic 声明与定义（只放 Topic 对象，不含 .c）。
 *
 * Topic 只保存消息大小、订阅者列表与发布锁。Topic 的初始化由发布它的任务
 * 在 Init 中完成；Subscriber 由使用它的任务自行 include 本头文件后创建对象，
 * 并调用 PubSub_Subscribe() 注册。调用方直接对对象地址调用通用
 * PubSub_Publish() / PubSub_Receive()。
 */

#ifndef TOPICS_H
#define TOPICS_H

#include "pubsub.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 宏定义 =================================================*/
/* 多个编译单元都会 include 本头文件：用 weak / selectany 保证链接器只保留一份
 * 对象实例，调用方无需额外写 extern 声明。 */
#if defined(_MSC_VER)
#define TOPICS_VAR __declspec(selectany)
#else
#define TOPICS_VAR __attribute__((weak))
#endif

/*================================================= 内部静态变量 =================================================*/
TOPICS_VAR PubSubTopic_t g_motion_topic = {
    0}; /*!< MotionCmd_t：统一控制命令，command_task → control_task（LATEST ×1）。 */
TOPICS_VAR PubSubTopic_t g_feedback_topic = {
    0}; /*!< MecanumPose_t：位姿反馈，control_task → command_task（LATEST ×1）。 */

#ifdef __cplusplus
}
#endif

#endif /* TOPICS_H */
