/**
 ******************************************************************************
 * @file    ring_buffer.c
 * @brief   通用环形缓冲区实现。
 ******************************************************************************
 */

#include "ring_buffer.h"
#include <stddef.h>
#include <string.h>

void RingBuffer_Init(RingBuffer *self, void *storage, uint16_t elem_size,
                     uint16_t capacity)
{
    if (self == NULL)
    {
        return;
    }

    self->storage   = (uint8_t *)storage;
    self->elem_size = elem_size;
    self->capacity  = capacity;
    self->head      = 0U;
    self->tail      = 0U;
    self->count     = 0U;
    self->dropped   = 0U;

    if ((storage == NULL) || (elem_size == 0U) || (capacity == 0U))
    {
        self->storage = NULL;
    }
}

bool RingBuffer_Push(RingBuffer *self, const void *elem)
{
    if ((self == NULL) || (elem == NULL) || (self->storage == NULL))
    {
        return false;
    }

    if (self->count >= self->capacity)
    {
        self->dropped++;
        return false;
    }

    memcpy(&self->storage[(size_t)self->head * self->elem_size], elem, self->elem_size);
    self->head = (uint16_t)((self->head + 1U) % self->capacity);
    self->count++;
    return true;
}

bool RingBuffer_Pop(RingBuffer *self, void *out)
{
    if ((self == NULL) || (out == NULL) || (self->storage == NULL))
    {
        return false;
    }
    if (self->count == 0U)
    {
        return false;
    }

    memcpy(out, &self->storage[(size_t)self->tail * self->elem_size], self->elem_size);
    self->tail = (uint16_t)((self->tail + 1U) % self->capacity);
    self->count--;
    return true;
}

uint16_t RingBuffer_Count(const RingBuffer *self)
{
    return (self == NULL) ? 0U : self->count;
}

void ByteRingBuffer_Init(ByteRingBuffer *self, void *storage, uint32_t capacity)
{
    if (self == NULL)
    {
        return;
    }

    self->storage       = (uint8_t *)storage;
    self->capacity      = capacity;
    self->mask          = capacity - 1U;
    self->head          = 0U;
    self->tail          = 0U;
    self->dropped_bytes = 0U;

    if ((storage == NULL) || (capacity == 0U) ||
        ((capacity & (capacity - 1U)) != 0U))
    {
        self->storage  = NULL;
        self->capacity = 0U;
        self->mask     = 0U;
    }
}

uint32_t ByteRingBuffer_Push(ByteRingBuffer *self, const uint8_t *data, uint32_t len)
{
    uint32_t head;
    uint32_t tail;
    uint32_t free_space;
    uint32_t idx;
    uint32_t first;

    if ((self == NULL) || (self->storage == NULL) || (data == NULL) || (len == 0U))
    {
        return 0U;
    }

    head       = self->head; /* 写计数快照（只有本侧/生产者会修改 head） */
    tail       = self->tail; /* 读计数快照（由消费者更新） */
    free_space = self->capacity - (head - tail); /* 无符号差处理计数回绕 */

    if (len > free_space)
    {
        self->dropped_bytes += (len - free_space);
        len = free_space;
    }
    if (len == 0U)
    {
        return 0U;
    }

    /* head 是单调字节计数，& mask 得到环形数组下标 */
    idx   = head & self->mask;
    first = self->capacity - idx; /* 从 idx 到 storage 末尾的连续可写字节数 */
    if (first > len)
    {
        first = len;
    }
    memcpy(&self->storage[idx], data, first);
    if (len > first)
    {
        /* 跨过末尾：第二段从 storage[0] 继续 */
        memcpy(self->storage, data + first, len - first);
    }

    self->head = head + len;
    return len;
}

uint32_t ByteRingBuffer_Pop(ByteRingBuffer *self, uint8_t *out, uint32_t max_len)
{
    uint32_t tail;
    uint32_t available;
    uint32_t len;
    uint32_t idx;
    uint32_t first;

    if ((self == NULL) || (self->storage == NULL) || (out == NULL) || (max_len == 0U))
    {
        return 0U;
    }

    tail      = self->tail;
    available = self->head - tail;
    len       = (max_len < available) ? max_len : available;
    if (len == 0U)
    {
        return 0U;
    }

    idx   = tail & self->mask;
    first = self->capacity - idx;
    if (first > len)
    {
        first = len;
    }
    memcpy(out, &self->storage[idx], first);
    if (len > first)
    {
        memcpy(out + first, self->storage, len - first);
    }

    self->tail = tail + len;
    return len;
}

uint32_t ByteRingBuffer_Count(const ByteRingBuffer *self)
{
    return (self == NULL) ? 0U : (self->head - self->tail);
}

uint32_t ByteRingBuffer_Free(const ByteRingBuffer *self)
{
    if ((self == NULL) || (self->storage == NULL))
    {
        return 0U;
    }
    return self->capacity - (self->head - self->tail);
}
