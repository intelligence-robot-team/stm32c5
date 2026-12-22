/**
 ******************************************************************************
 * @file    topics.c
 * @brief   项目级 Topic / Subscriber 静态存储与初始化。
 ******************************************************************************
 */

#include "topics.h"
#include "app_config.h"

PubSubTopic_t      g_topic_chassis_cmd;
PubSubTopic_t      g_topic_motion_cmd;
PubSubTopic_t      g_topic_remote_cmd;

PubSubSubscriber_t g_sub_chassis_cmd;
PubSubSubscriber_t g_sub_motion_cmd;
PubSubSubscriber_t g_sub_remote_cmd;

/* FreeRTOS 静态队列存储区要求按 portBYTE_ALIGNMENT 对齐 */
static _Alignas(8) uint8_t s_chassis_cmd_buf[sizeof(ChassisCmd_t)];
static _Alignas(8) uint8_t s_motion_cmd_buf[sizeof(MotionCmd_t)];
static _Alignas(8) uint8_t s_remote_cmd_buf[APP_REMOTE_RX_QUEUE_LEN * sizeof(RemoteCmdDto_t)];

PubSubStatus_t Topics_Init(void)
{
    PubSubStatus_t ret;

    ret = PubSub_TopicInit(&g_topic_chassis_cmd, sizeof(ChassisCmd_t));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }
    ret = PubSub_Subscribe(&g_topic_chassis_cmd, &g_sub_chassis_cmd,
                           1U, PUBSUB_LATEST, s_chassis_cmd_buf, sizeof(s_chassis_cmd_buf));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }

    ret = PubSub_TopicInit(&g_topic_motion_cmd, sizeof(MotionCmd_t));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }
    ret = PubSub_Subscribe(&g_topic_motion_cmd, &g_sub_motion_cmd,
                           1U, PUBSUB_LATEST, s_motion_cmd_buf, sizeof(s_motion_cmd_buf));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }

    ret = PubSub_TopicInit(&g_topic_remote_cmd, sizeof(RemoteCmdDto_t));
    if (ret != PUBSUB_OK)
    {
        return ret;
    }
    return PubSub_Subscribe(&g_topic_remote_cmd, &g_sub_remote_cmd,
                            APP_REMOTE_RX_QUEUE_LEN, PUBSUB_FIFO,
                            s_remote_cmd_buf, sizeof(s_remote_cmd_buf));
}
