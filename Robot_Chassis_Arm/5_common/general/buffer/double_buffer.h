/**
 ******************************************************************************
 * @file    double_buffer.h
 * @brief   通用双缓冲：中断侧写 write_idx 槽，读取侧交换下标读稳定槽。
 *
 * 只做纯缓冲逻辑，不依赖 HAL / error_code / RTOS。ISR 与任务并发访问同一实例
 * 时，由调用方在调用 Push/Read 外加临界区；元素存储由调用方提供。
 * 双缓冲只保留“最新一帧未读”的语义，不是队列；多帧排队请用 RingBuffer。
 *
 * 用法与 IMU 双缓冲一致：有新帧时交换 read_idx/write_idx 并清
 * new_frame_pending；Read 由调用方在临界区里调用。
 ******************************************************************************
 */

#ifndef DOUBLE_BUFFER_H
#define DOUBLE_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint8_t          *storage;   /* 调用方提供：2 * elem_size 字节 */
    uint16_t          elem_size; /* 每个元素的字节数 */
    volatile uint8_t  read_idx;  /* 读取侧在 Read 时交换/读取 */
    volatile uint8_t  write_idx; /* 写入侧只写这个下标指向的槽 */
    volatile bool     new_frame_pending; /* 有新帧未读：整元素写完才置位 */
} DoubleBuffer;

/* 绑定存储并复位：read_idx=0, write_idx=1, new_frame_pending=false。 */
void DoubleBuffer_Init(DoubleBuffer *self, void *storage, uint16_t elem_size);

/* 把 elem 拷到 write_idx 槽并置 new_frame_pending；不改变 write_idx。 */
void DoubleBuffer_Push(DoubleBuffer *self, const void *elem);

/*
 * 有未读元素时交换 read_idx/write_idx、清 new_frame_pending，并把新 read_idx
 * 槽的元素拷到 out，返回 true；没有新元素返回 false。调用方负责在临界区里调用
 * （与 Push 互斥）。
 */
bool DoubleBuffer_Read(DoubleBuffer *self, void *out);

#ifdef __cplusplus
}
#endif

#endif /* DOUBLE_BUFFER_H */
