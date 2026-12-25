/**
 ******************************************************************************
 * @file    pubsub.c
 * @brief   通用 FreeRTOS 发布订阅模块实现：静态 Queue + Topic 发布锁。
 ******************************************************************************
 */

#include "pubsub.h"

PubSubStatus_t PubSub_TopicInit(Topic_t *topic, size_t msg_size)
{
    UBaseType_t i;

    if ((topic == NULL) || (msg_size == 0U))
    {
        return PUBSUB_ERR_ARG;
    }

    topic->msg_size  = msg_size;
    topic->sub_count = 0U;
    for (i = 0U; i < PUBSUB_MAX_SUBSCRIBERS; i++)
    {
        topic->subs[i] = NULL;
    }

    topic->lock = xSemaphoreCreateMutexStatic(&topic->lock_ctrl);
    if (topic->lock == NULL)
    {
        return PUBSUB_ERR_CREATE;
    }
    return PUBSUB_OK;
}

PubSubStatus_t PubSub_TopicDeinit(Topic_t *topic)
{
    UBaseType_t i;

    if (topic == NULL)
    {
        return PUBSUB_ERR_ARG;
    }

    for (i = 0U; i < topic->sub_count; i++)
    {
        Subscriber_t *sub = topic->subs[i];

        if (sub != NULL)
        {
            if (sub->queue != NULL)
            {
                vQueueDelete(sub->queue);
                sub->queue = NULL;
            }
            sub->policy = PUBSUB_FIFO;
        }
        topic->subs[i] = NULL;
    }

    if (topic->lock != NULL)
    {
        vSemaphoreDelete(topic->lock);
        topic->lock = NULL;
    }
    topic->sub_count = 0U;
    topic->msg_size = 0U;
    return PUBSUB_OK;
}

PubSubStatus_t PubSub_Subscribe(Topic_t *topic, Subscriber_t *sub,
                                UBaseType_t queue_len, PubSubPolicy_t policy, uint8_t *buf,
                                size_t buf_size)
{
    QueueHandle_t queue;
    size_t        need;

    if ((topic == NULL) || (sub == NULL) || (buf == NULL))
    {
        return PUBSUB_ERR_ARG;
    }
    if (topic->lock == NULL)
    {
        return PUBSUB_ERR_UNINIT;
    }
    if ((policy != PUBSUB_FIFO) && (policy != PUBSUB_LATEST))
    {
        return PUBSUB_ERR_ARG;
    }
    if (queue_len == 0U)
    {
        return PUBSUB_ERR_ARG;
    }
    if ((policy == PUBSUB_LATEST) && (queue_len != 1U))
    {
        return PUBSUB_ERR_ARG;
    }
    if (sub->queue != NULL)
    {
        return PUBSUB_ERR_DUP;
    }
    if (topic->sub_count >= PUBSUB_MAX_SUBSCRIBERS)
    {
        return PUBSUB_ERR_FULL;
    }
    if (queue_len > (SIZE_MAX / topic->msg_size))
    {
        return PUBSUB_ERR_BUF;
    }

    need = (size_t)queue_len * topic->msg_size;
    if (buf_size < need)
    {
        return PUBSUB_ERR_BUF;
    }

    queue = xQueueCreateStatic(queue_len, (UBaseType_t)topic->msg_size, buf, &sub->queue_ctrl);
    if (queue == NULL)
    {
        return PUBSUB_ERR_CREATE;
    }

    sub->policy            = policy;
    sub->queue             = queue;
    topic->subs[topic->sub_count] = sub;
    topic->sub_count++;
    return PUBSUB_OK;
}

PubSubStatus_t PubSub_Publish(Topic_t *topic, const void *msg, TickType_t lock_wait)
{
    UBaseType_t i;
    UBaseType_t total;
    UBaseType_t ok   = 0U;
    UBaseType_t fail = 0U;

    if ((topic == NULL) || (msg == NULL))
    {
        return PUBSUB_ERR_ARG;
    }
    if (topic->lock == NULL)
    {
        return PUBSUB_ERR_UNINIT;
    }

    if (xSemaphoreTake(topic->lock, lock_wait) != pdTRUE)
    {
        return PUBSUB_ERR_LOCK;
    }

    total = topic->sub_count;
    for (i = 0U; i < total; i++)
    {
        Subscriber_t *sub = topic->subs[i];
        BaseType_t          sent;

        if (sub->policy == PUBSUB_LATEST)
        {
            sent = xQueueOverwrite(sub->queue, msg);
        }
        else
        {
            sent = xQueueSend(sub->queue, msg, 0U);
        }

        if (sent == pdPASS)
        {
            ok++;
        }
        else
        {
            fail++;
        }
    }

    (void)xSemaphoreGive(topic->lock);

    if (total == 0U)
    {
        return PUBSUB_NO_SUBS;
    }
    if (fail == 0U)
    {
        return PUBSUB_OK;
    }
    if (ok > 0U)
    {
        return PUBSUB_PARTIAL;
    }
    return PUBSUB_ALL_FAIL;
}

PubSubStatus_t PubSub_Receive(Subscriber_t *sub, void *out_msg, TickType_t wait)
{
    if ((sub == NULL) || (out_msg == NULL))
    {
        return PUBSUB_ERR_ARG;
    }
    if (sub->queue == NULL)
    {
        return PUBSUB_ERR_UNINIT;
    }
    if (xQueueReceive(sub->queue, out_msg, wait) != pdTRUE)
    {
        return PUBSUB_TIMEOUT;
    }
    return PUBSUB_OK;
}
