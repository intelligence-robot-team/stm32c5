/*!
 * @file    pubsub.h
 * @brief   通用 FreeRTOS 发布订阅模块：Topic / Subscriber / 按值广播。
 *
 * 只依赖 C 标准库、FreeRTOS 与自身头文件，不感知任何业务消息类型。
 * 第一版使用静态内存与按值复制：队列、队列数据区、Topic 发布锁都由调用方提供静态存储，
 * 运行期间不动态增删 Subscriber；所有 API 只允许在任务上下文调用。
 */

#ifndef PUBSUB_H
#define PUBSUB_H

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "pubsub_config.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 订阅者队列满时的投递策略。
 */
typedef enum {
	PUBSUB_FIFO = 0, /*!< 队列满时投递失败（零等待），不覆盖旧消息 */
	PUBSUB_LATEST    /*!< 队列长度固定为 1，新消息覆盖尚未读取的旧消息 */
} PubSubPolicy_m;

/*!
 * @brief 发布订阅接口的返回状态。
 */
typedef enum {
	PUBSUB_OK = 0,     /*!< 成功 */
	PUBSUB_TIMEOUT,    /*!< 接收等待超时 */
	PUBSUB_PARTIAL,    /*!< 部分订阅者投递成功 */
	PUBSUB_ALL_FAIL,   /*!< 有订阅者，但全部投递失败 */
	PUBSUB_NO_SUBS,    /*!< 当前没有订阅者 */
	PUBSUB_ERR_ARG,    /*!< 参数非法 */
	PUBSUB_ERR_UNINIT, /*!< Topic 未初始化或 Subscriber 未订阅 */
	PUBSUB_ERR_DUP,    /*!< Subscriber 重复订阅 */
	PUBSUB_ERR_FULL,   /*!< Topic 的订阅表已满 */
	PUBSUB_ERR_BUF,    /*!< 调用方提供的队列缓冲区容量不足 */
	PUBSUB_ERR_LOCK,   /*!< 等待发布锁超时 */
	PUBSUB_ERR_CREATE  /*!< 创建队列或互斥量失败 */
} PubSubStatus_m;

/*!
 * @brief 一次广播的投递统计结果。
 */
typedef struct {
	UBaseType_t total; /*!< 订阅者总数 */
	UBaseType_t ok;    /*!< 投递成功数 */
	UBaseType_t fail;  /*!< 投递失败数 */
} PubSubResult_t;

/*!
 * @brief 订阅者对象：持有独立的静态队列与投递策略。
 */
typedef struct {
	QueueHandle_t queue;      /*!< 订阅后非 NULL，也用作“已订阅”标志 */
	StaticQueue_t queue_ctrl; /*!< 静态队列控制块 */
	PubSubPolicy_m policy;    /*!< 投递策略：FIFO 或 LATEST */
} PubSubSubscriber_t;

/*!
 * @brief 主题对象：保存消息长度、订阅者表与发布锁。
 */
typedef struct {
	size_t msg_size;                                  /*!< 单条消息字节数 */
	PubSubSubscriber_t *subs[PUBSUB_MAX_SUBSCRIBERS]; /*!< 订阅者指针表 */
	UBaseType_t sub_count;                            /*!< 已登记的订阅者数量 */
	SemaphoreHandle_t lock;                           /*!< 发布锁，NULL 表示未初始化 */
	StaticSemaphore_t lock_ctrl;                      /*!< 静态互斥量控制块 */
} PubSubTopic_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 Topic：清空订阅表并创建发布锁。
 * @param topic 主题对象。
 * @param msg_size 单条消息的字节数，不能为 0。
 * @return PUBSUB_OK 成功；PUBSUB_ERR_ARG 参数非法；PUBSUB_ERR_CREATE 创建发布锁失败。
 *         须在创建任务前调用，每个 Topic 只初始化一次。
 */
PubSubStatus_m PubSub_Topic_Init(PubSubTopic_t *topic, size_t msg_size);

/*!
 * @brief 注册 Subscriber：校验参数与存储区容量后，用 buf 创建独立静态队列并挂到 Topic。
 * @param topic 已初始化的主题对象。
 * @param sub 订阅者对象，queue 为 NULL 表示尚未订阅。
 * @param queue_len 队列可容纳的消息条数，LATEST 策略必须为 1。
 * @param policy 投递策略，FIFO 或 LATEST。
 * @param buf 队列数据区，由调用方提供，生命周期须覆盖整个使用期且满足 FreeRTOS 对齐要求。
 * @param buf_size buf 的字节数，至少为 queue_len × msg_size。
 * @return PUBSUB_OK 成功；PUBSUB_ERR_ARG 参数非法；PUBSUB_ERR_UNINIT Topic 未初始化；
 *         PUBSUB_ERR_DUP 重复订阅；PUBSUB_ERR_FULL 订阅表已满；
 *         PUBSUB_ERR_BUF buf 容量不足；PUBSUB_ERR_CREATE 创建队列失败。
 */
PubSubStatus_m PubSub_Subscribe(PubSubTopic_t *topic, PubSubSubscriber_t *sub,
                                UBaseType_t queue_len, PubSubPolicy_m policy, uint8_t *buf,
                                size_t buf_size);

/*!
 * @brief 广播一条消息：按值复制进各 Subscriber 队列，零等待投递。
 * @param topic 已初始化的主题对象。
 * @param msg 待广播的消息，按 msg_size 字节复制。
 * @param lock_wait 等待其他发布者释放发布锁的最长时间，不等待慢订阅者腾出队列。
 * @param res 投递统计结果输出，可为 NULL。
 * @return PUBSUB_OK 全部成功；PUBSUB_PARTIAL 部分成功；PUBSUB_ALL_FAIL 全部失败；
 *         PUBSUB_NO_SUBS 没有订阅者；PUBSUB_ERR_ARG 参数非法；
 *         PUBSUB_ERR_UNINIT Topic 未初始化；PUBSUB_ERR_LOCK 等待发布锁超时。
 */
PubSubStatus_m PubSub_Publish(PubSubTopic_t *topic, const void *msg, TickType_t lock_wait,
                              PubSubResult_t *res);

/*!
 * @brief 注销 Topic：释放发布锁并清空全部订阅关系（Subscriber 的 queue 置 NULL）。
 *        仅用于初始化失败回滚或仿真复位；调用前须确认没有任务正在使用该 Topic。
 * @param topic 主题对象；为空返回 PUBSUB_ERR_ARG。
 * @return PUBSUB_OK 成功；PUBSUB_ERR_ARG 参数非法。
 */
PubSubStatus_m PubSub_Topic_Deinit(PubSubTopic_t *topic);

/*!
 * @brief 从指定 Subscriber 的队列接收一条消息。
 * @param sub 订阅者对象。
 * @param out_msg 消息输出缓冲区，至少 msg_size 字节。
 * @param wait 等待消息的最长时间，0 表示立即返回。
 * @return PUBSUB_OK 成功；PUBSUB_TIMEOUT 等待超时或队列为空；
 *         PUBSUB_ERR_ARG 参数非法；PUBSUB_ERR_UNINIT Subscriber 未订阅。
 */
PubSubStatus_m PubSub_Receive(PubSubSubscriber_t *sub, void *out_msg, TickType_t wait);

#ifdef __cplusplus
}
#endif

#endif /* PUBSUB_H */
