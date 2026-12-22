/**
 ******************************************************************************
 * @file    pubsub.h
 * @brief   通用 FreeRTOS 发布订阅模块：Topic / Subscriber / 按值广播。
 *
 * 只依赖 C 标准库、FreeRTOS 与自身头文件，不感知任何业务消息类型。
 * 第一版使用静态内存与按值复制：Queue、Queue 数据区、Topic 发布锁都由调用方
 * 提供静态存储，运行期间不动态增删 Subscriber；所有 API 只允许任务上下文调用。
 ******************************************************************************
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

typedef enum
{
    PUBSUB_FIFO = 0, /* 队列满时投递失败（零等待），不覆盖旧消息 */
    PUBSUB_LATEST    /* 队列长度固定为 1，新消息覆盖尚未读取的旧消息 */
} PubSubPolicy_t;

typedef enum
{
    PUBSUB_OK = 0,
    PUBSUB_TIMEOUT,   /* PubSub_Receive 等待超时 */
    PUBSUB_PARTIAL,   /* 部分订阅者投递成功 */
    PUBSUB_ALL_FAIL,  /* 有订阅者，但全部投递失败 */
    PUBSUB_NO_SUBS,   /* 当前没有订阅者 */
    PUBSUB_ERR_ARG,
    PUBSUB_ERR_UNINIT,
    PUBSUB_ERR_DUP,
    PUBSUB_ERR_FULL,
    PUBSUB_ERR_BUF,
    PUBSUB_ERR_LOCK,
    PUBSUB_ERR_CREATE
} PubSubStatus_t;

typedef struct
{
    UBaseType_t total; /* 订阅者总数 */
    UBaseType_t ok;    /* 投递成功数 */
    UBaseType_t fail;  /* 投递失败数 */
} PubSubResult_t;

typedef struct PubSubTopic PubSubTopic_t;
typedef struct PubSubSubscriber PubSubSubscriber_t;

struct PubSubSubscriber
{
    QueueHandle_t       queue;      /* 订阅后非 NULL，也用作“已订阅”标志 */
    StaticQueue_t       queue_ctrl; /* 静态 Queue 控制块 */
    PubSubPolicy_t      policy;     /* FIFO 或 LATEST */
};

struct PubSubTopic
{
    size_t              msg_size;   /* 单条消息字节数 */
    PubSubSubscriber_t *subs[PUBSUB_MAX_SUBSCRIBERS];
    UBaseType_t         sub_count;
    SemaphoreHandle_t   lock;       /* 发布锁，NULL 表示未初始化 */
    StaticSemaphore_t   lock_ctrl;
};

/* 初始化 Topic：清空订阅表并创建发布锁；须在创建任务前调用，每个 Topic 只初始化一次。 */
PubSubStatus_t PubSub_TopicInit(PubSubTopic_t *topic, size_t msg_size);

/* 注册 Subscriber：校验参数与存储区容量后用 buf 创建独立静态 Queue，并挂到 Topic。
 * buf 容量至少为 queue_len × msg_size 字节（且满足 FreeRTOS 队列存储区对齐要求），
 * 生命周期须覆盖 Subscriber 整个使用期；sub->queue != NULL 表示已订阅，拒绝重复注册。 */
PubSubStatus_t PubSub_Subscribe(PubSubTopic_t *topic, PubSubSubscriber_t *sub,
                                UBaseType_t queue_len, PubSubPolicy_t policy, uint8_t *buf,
                                size_t buf_size);

/* 广播一条消息（按值复制进各 Subscriber 队列，零等待投递）：
 * lock_wait 只限制等待其他 Publisher 的发布锁，不等待慢订阅者腾出队列。 */
PubSubStatus_t PubSub_Publish(PubSubTopic_t *topic, const void *msg, TickType_t lock_wait,
                              PubSubResult_t *res);

/* 从指定 Subscriber 接收一条消息；wait=0 立即返回，队列为空且等待超时返回 PUBSUB_TIMEOUT。 */
PubSubStatus_t PubSub_Receive(PubSubSubscriber_t *sub, void *out_msg, TickType_t wait);

#ifdef __cplusplus
}
#endif

#endif /* PUBSUB_H */
