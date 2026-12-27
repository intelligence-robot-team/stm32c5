/*!
 * @file    double_buffer.h
 * @brief   通用双缓冲：中断侧写 write_idx 槽，读取侧交换下标读稳定槽。
 *
 * 只做纯缓冲逻辑，不依赖 HAL / error_code / RTOS。ISR 与任务并发访问同一实例时，
 * 由调用方在调用 Push/Read 外加临界区；元素存储由调用方提供。
 * 双缓冲只保留“最新一帧未读”的语义，不是队列；多帧排队请用环形缓冲区 RingBuffer_t。
 *
 * 用法与 Imu 模块的双缓冲一致：有新帧时交换 read_idx/write_idx 并清 new_frame_pending；
 * Read 由调用方在临界区里调用。
 */

#ifndef DOUBLE_BUFFER_H
#define DOUBLE_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 通用双缓冲对象，读写两侧各用一个槽，交换下标实现“最新一帧”语义。
 */
typedef struct {
	uint8_t *storage;   /*!< 调用方提供的元素存储区，大小为 2 * elem_size 字节 */
	uint16_t elem_size; /*!< 每个元素的字节数 */
	volatile uint8_t read_idx;       /*!< 读取侧在 Read 时交换并读取的槽下标 */
	volatile uint8_t write_idx;      /*!< 写入侧只写这个下标指向的槽 */
	volatile bool new_frame_pending; /*!< 有新帧未读：整元素写完才置位 */
} DoubleBuffer_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 绑定调用方提供的存储区并复位双缓冲。
 * @param self 双缓冲对象。
 * @param storage 元素存储区，大小为 2 * elem_size 字节，由调用方提供。
 * @param elem_size 单个元素的字节数。
 * @return None。参数非法时把 storage 置空，后续 Push/Read 不做任何事。
 */
void DoubleBuffer_Init(DoubleBuffer_t *self, void *storage, uint16_t elem_size);

/*!
 * @brief 把一个元素写入 write_idx 槽并标记有新帧。
 * @param self 双缓冲对象。
 * @param elem 待写入的元素，按 elem_size 字节拷贝。
 * @return None。不改变 write_idx。
 */
void DoubleBuffer_Push(DoubleBuffer_t *self, const void *elem);

/*!
 * @brief 有未读元素时交换读写下标，并把新 read_idx 槽的元素拷贝到 out。
 * @param self 双缓冲对象。
 * @param out 输出缓冲区，至少 elem_size 字节。
 * @return 有新元素并拷贝成功返回 true；没有新元素或参数非法返回 false。
 */
bool DoubleBuffer_Read(DoubleBuffer_t *self, void *out);

#ifdef __cplusplus
}
#endif

#endif /* DOUBLE_BUFFER_H */
