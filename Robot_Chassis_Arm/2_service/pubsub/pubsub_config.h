/*!
 * @file    pubsub_config.h
 * @brief   PubSub 服务编译期配置：每个 Topic 的订阅者表容量。
 *
 * 可在编译选项中预先定义 PUBSUB_MAX_SUBSCRIBERS 覆盖默认容量。
 */

#ifndef PUBSUB_CONFIG_H
#define PUBSUB_CONFIG_H

/* 每个 Topic 最多挂接的 Subscriber 数量（固定指针表容量，便于预估 RAM） */
#ifndef PUBSUB_MAX_SUBSCRIBERS
#define PUBSUB_MAX_SUBSCRIBERS (8U)
#endif

#endif /* PUBSUB_CONFIG_H */
