/**
 ******************************************************************************
 * @file    ring_buffer.h
 * @brief   通用环形缓冲区：
 *            - RingBuffer：定长元素（结构体/数组），一次 Push/Pop 一个完整元素；
 *            - ByteRingBuffer：连续字节流，一次可 Push/Pop 任意字节数，跨末尾分两段拷贝。
 *
 * 只做纯缓冲逻辑，不依赖 HAL / error_code / RTOS。ISR 与任务并发访问同一实例
 * 时，由调用方在自己的临界区里调用 Push/Pop；元素存储由调用方提供。
 ******************************************************************************
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t          *storage;   /* 调用方提供：capacity * elem_size 字节 */
    uint16_t          elem_size; /* 每个元素的字节数 */
    uint16_t          capacity;  /* 最多存多少个元素 */
    volatile uint16_t head;      /* 下一个写入位置 */
    volatile uint16_t tail;      /* 下一个读出位置 */
    volatile uint16_t count;     /* 当前元素个数 */
    volatile uint32_t dropped;   /* 因已满而丢弃的新元素计数 */
} RingBuffer;

/* 绑定存储并把队列清空；参数非法时 storage 置 NULL，后续 Push/Pop 返回 false。 */
void RingBuffer_Init(RingBuffer *self, void *storage, uint16_t elem_size,
                     uint16_t capacity);

/* 入队一个元素。满时不覆盖旧元素，返回 false 并递增 dropped。 */
bool RingBuffer_Push(RingBuffer *self, const void *elem);

/* 出队一个元素到 out。空时返回 false；按入队顺序。 */
bool RingBuffer_Pop(RingBuffer *self, void *out);

/* 当前元素个数（并发读取时只是某一时刻的近似值，调用方自行加锁）。 */
uint16_t RingBuffer_Count(const RingBuffer *self);

/*
 * 连续字节流环形缓冲区：
 *   - storage 由调用方提供，capacity 必须是 2 的幂（字节数）；
 *   - head/tail 是单调递增的 32 位字节计数（不是数组下标），用 head & mask
 *     映射到环形下标，无符号差 (head - tail) 自动处理计数回绕；
 *   - 空间不足时只写入放得下的字节数，丢弃的新字节数累加到 dropped_bytes；
 *   - 写入/读出一个字节切片若跨过 storage 末尾，则分两段 memcpy；
 *   - 不加锁、不插 __DMB：单生产者/单消费者并发时由调用方在临界区里调用。
 */
typedef struct
{
    uint8_t          *storage;       /* 调用方提供：capacity 字节 */
    uint32_t          capacity;      /* 2 的幂 */
    uint32_t          mask;          /* capacity - 1 */
    volatile uint32_t head;          /* 已写入总字节计数（只用生产者改） */
    volatile uint32_t tail;          /* 已读出总字节计数（只用消费者改） */
    volatile uint32_t dropped_bytes; /* 空间不足丢弃的字节总数 */
} ByteRingBuffer;

/* 绑定存储并清空；capacity 不是 2 的幂或为 0 时 storage 置 NULL。 */
void ByteRingBuffer_Init(ByteRingBuffer *self, void *storage, uint32_t capacity);

/* 连续字节流入队，返回实际写入的字节数（可能小于 len，0 表示没写进去）。 */
uint32_t ByteRingBuffer_Push(ByteRingBuffer *self, const uint8_t *data, uint32_t len);

/* 连续字节流出队，最多读 max_len 字节，返回实际读出的字节数。 */
uint32_t ByteRingBuffer_Pop(ByteRingBuffer *self, uint8_t *out, uint32_t max_len);

/* 当前未读字节数。 */
uint32_t ByteRingBuffer_Count(const ByteRingBuffer *self);

/* 当前剩余可写字节数。 */
uint32_t ByteRingBuffer_Free(const ByteRingBuffer *self);

#ifdef __cplusplus
}
#endif

#endif /* RING_BUFFER_H */
