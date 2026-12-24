/**
 ******************************************************************************
 * @file    topics.c
 * @brief   项目级 Topic / Subscriber 静态存储与初始化。
 ******************************************************************************
 */

#include "topics.h"
#include "app_config.h"
#include "remote_cmd.h"

/* Topic / Subscriber 只在本文件可见，其他模块通过本文件导出的函数访问。 */
static Topic_t      g_topic_motion_cmd;  /* MotionCmd_t：统一控制命令 */
static Subscriber_t g_sub_motion_cmd;    /* control_task，LATEST ×1 */

static Topic_t      g_topic_remote_cmd;  /* RemoteCmdDto_t：预留；command_task 当前从环形缓冲区读取 */
static Subscriber_t g_sub_remote_cmd;    /* 预留，FIFO ×APP_REMOTE_RX_QUEUE_LEN，当前无消费者 */

/* FreeRTOS 静态队列存储区要求按 portBYTE_ALIGNMENT 对齐 */
static _Alignas(8) uint8_t s_motion_cmd_buf[sizeof(MotionCmd_t)];
static _Alignas(8) uint8_t s_remote_cmd_buf[APP_REMOTE_RX_QUEUE_LEN * sizeof(RemoteCmdDto_t)];

PubSubStatus_t Topics_Init(void)
{
    PubSubStatus_t ret;

    /* 仿真复位会重建任务并重新调用本函数：先清掉“已订阅”标志，让 Subscribe 重建静态队列。 */
    g_sub_motion_cmd.queue = NULL;
    g_sub_remote_cmd.queue = NULL;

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

PubSubStatus_t Topics_PublishMotionCmd(const MotionCmd_t *cmd, TickType_t lock_wait,
                                       PubSubResult_t *res)
{
    return PubSub_Publish(&g_topic_motion_cmd, cmd, lock_wait, res);
}

PubSubStatus_t Topics_ReceiveMotionCmd(MotionCmd_t *out_cmd, TickType_t wait)
{
    return PubSub_Receive(&g_sub_motion_cmd, out_cmd, wait);
}
