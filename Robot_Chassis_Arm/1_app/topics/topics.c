/*!
 * @file    topics.c
 * @brief   项目级 Topic / Subscriber 静态存储与初始化。
 */

#include "topics.h"
#include "app_config.h"
#include "remote_cmd.h"

/*================================================= 宏定义 =================================================*/
#define TOPICS_MOTION_CMD_QUEUE_LEN (1U) /*!< 统一控制命令的订阅队列深度（LATEST ×1）。 */
#define TOPICS_QUEUE_BUF_ALIGN (8U) /*!< FreeRTOS 静态队列存储区的对齐字节数。 */

/*================================================= 内部静态变量 =================================================*/
/* Topic / Subscriber 只在本文件可见，其他模块通过本文件导出的函数访问。 */
static PubSubTopic_t s_topic_motion_cmd;    /*!< 统一控制命令 Topic。 */
static PubSubSubscriber_t s_sub_motion_cmd; /*!< control_task 的订阅：LATEST ×1。 */

static PubSubTopic_t s_topic_remote_cmd; /*!< 遥控指令 Topic（预留，当前无生产者）。 */
static PubSubSubscriber_t s_sub_remote_cmd; /*!< 遥控指令订阅（预留，FIFO 队列）。 */

/* FreeRTOS 静态队列存储区要求按 portBYTE_ALIGNMENT 对齐 */
static _Alignas(TOPICS_QUEUE_BUF_ALIGN) uint8_t s_motion_cmd_buf[sizeof(MotionCmd_t)];
static _Alignas(TOPICS_QUEUE_BUF_ALIGN) uint8_t
    s_remote_cmd_buf[APP_REMOTE_RX_QUEUE_LEN * sizeof(RemoteCmdDto_t)];

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 清掉订阅标志后依次初始化两个 Topic，并为各自订阅者创建静态队列。
 */
PubSubStatus_m Topics_Init(void) {
	PubSubStatus_m ret;

	/* 1：仿真复位会重建任务并重新调用本函数：先清掉“已订阅”标志，让 Subscribe 重建静态队列 */
	s_sub_motion_cmd.queue = NULL;
	s_sub_remote_cmd.queue = NULL;

	/* 2：初始化统一控制命令 Topic，并以 LATEST ×1 订阅 */
	ret = PubSub_Topic_Init(&s_topic_motion_cmd, sizeof(MotionCmd_t));
	if (ret != PUBSUB_OK) {
		return ret;
	}
	ret = PubSub_Subscribe(&s_topic_motion_cmd, &s_sub_motion_cmd, TOPICS_MOTION_CMD_QUEUE_LEN,
	                       PUBSUB_LATEST, s_motion_cmd_buf, sizeof(s_motion_cmd_buf));
	if (ret != PUBSUB_OK) {
		return ret;
	}

	/* 3：初始化遥控指令 Topic，并以 FIFO ×APP_REMOTE_RX_QUEUE_LEN 订阅 */
	ret = PubSub_Topic_Init(&s_topic_remote_cmd, sizeof(RemoteCmdDto_t));
	if (ret != PUBSUB_OK) {
		return ret;
	}
	return PubSub_Subscribe(&s_topic_remote_cmd, &s_sub_remote_cmd, APP_REMOTE_RX_QUEUE_LEN,
	                        PUBSUB_FIFO, s_remote_cmd_buf, sizeof(s_remote_cmd_buf));
}

/*!
 * @brief 把统一控制命令发布到对应 Topic。
 */
PubSubStatus_m Topics_Publish_Motion_Cmd(const MotionCmd_t *cmd, TickType_t lock_wait,
                                         PubSubResult_t *res) {
	/* 1：直接转发给 PubSub_Publish，返回状态原样返回 */
	return PubSub_Publish(&s_topic_motion_cmd, cmd, lock_wait, res);
}

/*!
 * @brief 从统一控制命令的订阅队列中接收一条命令。
 */
PubSubStatus_m Topics_Receive_Motion_Cmd(MotionCmd_t *out_cmd, TickType_t wait) {
	/* 1：直接转发给 PubSub_Receive，返回状态原样返回 */
	return PubSub_Receive(&s_sub_motion_cmd, out_cmd, wait);
}
