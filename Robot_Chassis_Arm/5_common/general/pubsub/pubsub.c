/*!
 * @file    pubsub.c
 * @brief   通用 FreeRTOS 发布订阅模块实现：静态队列 + Topic 发布锁的按值广播。
 */

#include "pubsub.h"

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 校验参数后清空订阅表，并用静态控制块创建 Topic 发布锁。
 */
PubSubStatus_m PubSub_Topic_Init(PubSubTopic_t *topic, size_t msg_size) {
	UBaseType_t i;

	/* 1：检查输入参数 */
	if ((topic == NULL) || (msg_size == 0U)) {
		return PUBSUB_ERR_ARG;
	}

	/* 2：记录消息长度并把订阅表清空 */
	topic->msg_size = msg_size;
	topic->sub_count = 0U;
	for (i = 0U; i < PUBSUB_MAX_SUBSCRIBERS; i++) {
		topic->subs[i] = NULL;
	}

	/* 3：用静态控制块创建发布锁，失败则返回创建错误 */
	topic->lock = xSemaphoreCreateMutexStatic(&topic->lock_ctrl);
	if (topic->lock == NULL) {
		return PUBSUB_ERR_CREATE;
	}
	return PUBSUB_OK;
}

/*!
 * @brief 释放发布锁并清空全部订阅关系；仅用于初始化回滚或仿真复位。
 */
PubSubStatus_m PubSub_Topic_Deinit(PubSubTopic_t *topic) {
	UBaseType_t i;

	/* 1：检查输入参数 */
	if (topic == NULL) {
		return PUBSUB_ERR_ARG;
	}

	/* 2：逐个删除订阅者队列并复位其策略 */
	for (i = 0U; i < topic->sub_count; i++) {
		PubSubSubscriber_t *sub = topic->subs[i];

		if (sub != NULL) {
			if (sub->queue != NULL) {
				vQueueDelete(sub->queue);
				sub->queue = NULL;
			}
			sub->policy = PUBSUB_FIFO;
		}
		topic->subs[i] = NULL;
	}

	/* 3：删除发布锁并清空 Topic 元信息 */
	if (topic->lock != NULL) {
		vSemaphoreDelete(topic->lock);
		topic->lock = NULL;
	}
	topic->sub_count = 0U;
	topic->msg_size = 0U;
	return PUBSUB_OK;
}

/*!
 * @brief 校验参数、策略、重复订阅、订阅表容量与缓冲区大小后，创建静态队列并登记到 Topic。
 */
PubSubStatus_m PubSub_Subscribe(PubSubTopic_t *topic, PubSubSubscriber_t *sub,
                                UBaseType_t queue_len, PubSubPolicy_m policy, uint8_t *buf,
                                size_t buf_size) {
	QueueHandle_t queue;
	size_t need;

	/* 1：检查输入指针 */
	if ((topic == NULL) || (sub == NULL) || (buf == NULL)) {
		return PUBSUB_ERR_ARG;
	}

	/* 2：Topic 未初始化（没有发布锁）时拒绝订阅 */
	if (topic->lock == NULL) {
		return PUBSUB_ERR_UNINIT;
	}

	/* 3：校验投递策略与队列长度：LATEST 策略要求队列长度固定为 1 */
	if ((policy != PUBSUB_FIFO) && (policy != PUBSUB_LATEST)) {
		return PUBSUB_ERR_ARG;
	}
	if (queue_len == 0U) {
		return PUBSUB_ERR_ARG;
	}
	if ((policy == PUBSUB_LATEST) && (queue_len != 1U)) {
		return PUBSUB_ERR_ARG;
	}

	/* 4：拒绝重复订阅，并检查订阅表是否已满 */
	if (sub->queue != NULL) {
		return PUBSUB_ERR_DUP;
	}
	if (topic->sub_count >= PUBSUB_MAX_SUBSCRIBERS) {
		return PUBSUB_ERR_FULL;
	}

	/* 5：计算队列数据区所需字节数，先防溢出再检查调用方缓冲区容量 */
	if (queue_len > (SIZE_MAX / topic->msg_size)) {
		return PUBSUB_ERR_BUF;
	}
	need = (size_t)queue_len * topic->msg_size;
	if (buf_size < need) {
		return PUBSUB_ERR_BUF;
	}

	/* 6：用调用方提供的缓冲区创建静态队列，失败则返回创建错误 */
	queue = xQueueCreateStatic(queue_len, (UBaseType_t)topic->msg_size, buf, &sub->queue_ctrl);
	if (queue == NULL) {
		return PUBSUB_ERR_CREATE;
	}

	/* 7：保存策略与队列句柄，并把订阅者登记到订阅表 */
	sub->policy = policy;
	sub->queue = queue;
	topic->subs[topic->sub_count] = sub;
	topic->sub_count++;
	return PUBSUB_OK;
}

/*!
 * @brief 取得发布锁后遍历订阅表，按各自策略零等待投递并统计结果，最后释放锁并汇总状态。
 */
PubSubStatus_m PubSub_Publish(PubSubTopic_t *topic, const void *msg, TickType_t lock_wait,
                              PubSubResult_t *res) {
	PubSubResult_t local = {0U, 0U, 0U};
	UBaseType_t i;

	/* 1：检查输入参数，失败时把全零结果回填给调用方 */
	if ((topic == NULL) || (msg == NULL)) {
		if (res != NULL) {
			*res = local;
		}
		return PUBSUB_ERR_ARG;
	}

	/* 2：Topic 未初始化（没有发布锁）时拒绝发布 */
	if (topic->lock == NULL) {
		if (res != NULL) {
			*res = local;
		}
		return PUBSUB_ERR_UNINIT;
	}

	/* 3：在 lock_wait 时间内取得发布锁，超时则返回锁错误 */
	if (xSemaphoreTake(topic->lock, lock_wait) != pdTRUE) {
		if (res != NULL) {
			*res = local;
		}
		return PUBSUB_ERR_LOCK;
	}

	/* 4：遍历订阅表：LATEST 策略覆盖写入，FIFO 策略零等待入队，分别累计成功/失败数 */
	local.total = topic->sub_count;
	for (i = 0U; i < topic->sub_count; i++) {
		PubSubSubscriber_t *sub = topic->subs[i];
		BaseType_t sent;

		if (sub->policy == PUBSUB_LATEST) {
			sent = xQueueOverwrite(sub->queue, msg);
		} else {
			sent = xQueueSend(sub->queue, msg, 0U);
		}

		if (sent == pdPASS) {
			local.ok++;
		} else {
			local.fail++;
		}
	}

	/* 5：释放发布锁 */
	(void)xSemaphoreGive(topic->lock);

	/* 6：回填统计结果，并按订阅者总数、失败数、成功数汇总返回状态 */
	if (res != NULL) {
		*res = local;
	}
	if (local.total == 0U) {
		return PUBSUB_NO_SUBS;
	}
	if (local.fail == 0U) {
		return PUBSUB_OK;
	}
	if (local.ok > 0U) {
		return PUBSUB_PARTIAL;
	}
	return PUBSUB_ALL_FAIL;
}

/*!
 * @brief 校验订阅者已订阅后，从其队列中取出一条消息。
 */
PubSubStatus_m PubSub_Receive(PubSubSubscriber_t *sub, void *out_msg, TickType_t wait) {
	/* 1：检查输入参数 */
	if ((sub == NULL) || (out_msg == NULL)) {
		return PUBSUB_ERR_ARG;
	}

	/* 2：订阅者未订阅（没有队列）时拒绝接收 */
	if (sub->queue == NULL) {
		return PUBSUB_ERR_UNINIT;
	}

	/* 3：在 wait 时间内等待一条消息，超时或队列为空则返回超时 */
	if (xQueueReceive(sub->queue, out_msg, wait) != pdTRUE) {
		return PUBSUB_TIMEOUT;
	}
	return PUBSUB_OK;
}
