/*!
 * @file    ring_buffer.h
 * @brief   通用环形缓冲区：定长元素队列与连续字节流两种缓冲。
 *
 * RingBuffer_t：定长元素（结构体/数组），一次 Push/Pop 一个完整元素；
 * ByteRingBuffer_t：连续字节流，一次可 Push/Pop 任意字节数，跨末尾分两段拷贝。
 *
 * 只做纯缓冲逻辑，不依赖 HAL / error_code / RTOS。ISR 与任务并发访问同一实例时，
 * 由调用方在自己的临界区里调用 Push/Pop；元素存储由调用方提供。
 */

#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 定长元素环形队列，一次 Push/Pop 一个完整元素。
 */
typedef struct {
	uint8_t *storage; /*!< 调用方提供的元素存储区，大小为 capacity * elem_size 字节 */
	uint16_t elem_size;        /*!< 每个元素的字节数 */
	uint16_t capacity;         /*!< 最多存放的元素个数 */
	volatile uint16_t head;    /*!< 下一个写入位置（数组下标） */
	volatile uint16_t tail;    /*!< 下一个读出位置（数组下标） */
	volatile uint16_t count;   /*!< 当前元素个数 */
	volatile uint32_t dropped; /*!< 因队列已满而丢弃的新元素计数 */
} RingBuffer_t;

/*!
 * @brief 连续字节流环形缓冲区。
 *
 * storage 由调用方提供，capacity 必须是 2 的幂（字节数）；
 * head/tail 是单调递增的 32 位字节计数（不是数组下标），用 head & mask 映射到环形下标，
 * 无符号差 (head - tail) 自动处理计数回绕；
 * 空间不足时只写入放得下的字节数，丢弃的新字节数累加到 dropped_bytes；
 * 写入/读出的字节切片若跨过 storage 末尾，则分两段 memcpy；
 * 不加锁、不插内存屏障：单生产者/单消费者并发时由调用方在临界区里调用。
 */
typedef struct {
	uint8_t *storage;       /*!< 调用方提供的字节存储区，大小为 capacity 字节 */
	uint32_t capacity;      /*!< 存储区字节数，必须是 2 的幂 */
	uint32_t mask;          /*!< 环形下标掩码，等于 capacity - 1 */
	volatile uint32_t head; /*!< 已写入的总字节计数，仅生产者修改 */
	volatile uint32_t tail; /*!< 已读出的总字节计数，仅消费者修改 */
	volatile uint32_t dropped_bytes; /*!< 空间不足时丢弃的字节总数 */
} ByteRingBuffer_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 绑定调用方提供的存储区并把元素队列清空。
 * @param self 环形队列对象。
 * @param storage 元素存储区，大小为 capacity * elem_size 字节，由调用方提供。
 * @param elem_size 单个元素的字节数。
 * @param capacity 队列容量（元素个数）。
 * @return None。参数非法（self 为空除外）时把 storage 置空，后续 Push/Pop 返回 false。
 */
void RingBuffer_Init(RingBuffer_t *self, void *storage, uint16_t elem_size, uint16_t capacity);

/*!
 * @brief 入队一个元素。
 * @param self 环形队列对象。
 * @param elem 待写入的元素，按 elem_size 字节拷贝。
 * @return 成功返回 true；队列已满时不覆盖旧元素，递增 dropped 并返回 false。
 */
bool RingBuffer_Push(RingBuffer_t *self, const void *elem);

/*!
 * @brief 出队一个元素。
 * @param self 环形队列对象。
 * @param out 输出缓冲区，至少 elem_size 字节。
 * @return 成功返回 true；队列为空或参数非法返回 false。按入队顺序出队。
 */
bool RingBuffer_Pop(RingBuffer_t *self, void *out);

/*!
 * @brief 查询当前元素个数。
 * @param self 环形队列对象。
 * @return 当前元素个数；self 为空返回 0。并发读取时只是某一时刻的近似值，调用方自行加锁。
 */
uint16_t RingBuffer_Count(const RingBuffer_t *self);

/*!
 * @brief 绑定调用方提供的字节存储区并把字节流缓冲区清空。
 * @param self 字节流缓冲区对象。
 * @param storage 字节存储区，大小为 capacity 字节，由调用方提供。
 * @param capacity 存储区字节数，必须是 2 的幂。
 * @return None。capacity 不是 2 的幂或为 0 时把 storage 置空，后续 Push/Pop 返回 0。
 */
void ByteRingBuffer_Init(ByteRingBuffer_t *self, void *storage, uint32_t capacity);

/*!
 * @brief 连续字节流入队。
 * @param self 字节流缓冲区对象。
 * @param data 待写入的字节数据。
 * @param len 期望写入的字节数。
 * @return 实际写入的字节数，可能小于 len；返回 0 表示没有写入任何字节。
 */
uint32_t ByteRingBuffer_Push(ByteRingBuffer_t *self, const uint8_t *data, uint32_t len);

/*!
 * @brief 连续字节流出队。
 * @param self 字节流缓冲区对象。
 * @param out 输出缓冲区，至少可容纳 max_len 字节。
 * @param max_len 最多读出的字节数。
 * @return 实际读出的字节数，返回 0 表示没有可读数据或参数非法。
 */
uint32_t ByteRingBuffer_Pop(ByteRingBuffer_t *self, uint8_t *out, uint32_t max_len);

/*!
 * @brief 查询当前未读字节数。
 * @param self 字节流缓冲区对象。
 * @return 当前未读字节数；self 为空返回 0。
 */
uint32_t ByteRingBuffer_Count(const ByteRingBuffer_t *self);

/*!
 * @brief 查询当前剩余可写字节数。
 * @param self 字节流缓冲区对象。
 * @return 当前剩余可写字节数；self 为空或存储区无效返回 0。
 */
uint32_t ByteRingBuffer_Free(const ByteRingBuffer_t *self);

#ifdef __cplusplus
}
#endif

#endif /* RING_BUFFER_H */
