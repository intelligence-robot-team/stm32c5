/**
 ******************************************************************************
 * @file    imu_atk.h
 * @brief   正点原子 ATK IMU 子类：原始帧双缓冲、读时解析、角度换算与置偏。
 ******************************************************************************
 */

#ifndef IMU_ATK_H
#define IMU_ATK_H

#include "imu.h"
#include "double_buffer.h"
#include "stm32_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_ATK_DMA_BUF_SIZE     64U
#define IMU_ATK_ANGLE_FRAME_LEN  11U /* 55 55 | TYPE | LEN | 6 字节数据 | SUM */

typedef struct Imu_ATK Imu_ATK;

struct Imu_ATK
{
    IMU base;

    /* 通用双缓冲：接收中断 Push 整帧原始姿态角帧，读取任务 Read 交换下标并拷出 */
    DoubleBuffer rx_buf;
    uint8_t      rx_storage[2][IMU_ATK_ANGLE_FRAME_LEN];

    /* 最近一次解析成功的原始角度备份（未叠加 offset）；读比写快时沿用 */
    ImuAngle_t raw_deg;
    bool       raw_valid;

    /* 串口与 DMA 接收状态（UART/DMA 由 CubeMX 生成并配置，BSP 注入句柄） */
    hal_uart_handle_t *uart;
    uint8_t            dma_buf[IMU_ATK_DMA_BUF_SIZE];
};

/* 子类 Init：调用 Imu_Init(&self->base)，使用传入的 UART 句柄启动 ToIdle DMA 接收。 */
error_code_t Imu_ATK_Init(Imu_ATK *self, hal_uart_handle_t *uart);

/* 中断侧入口：只拆帧、做格式/校验和判断，把完整姿态角原始帧 Push 进通用双缓冲；
 * 残缺或格式不正常的帧不写入缓冲区、不置位标志位。
 * 不做角度解析（解析在 Imu_GetAngle/Imu_SetAngle 读取时进行）。 */
void Imu_ATK_OnRx(Imu_ATK *self, const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* IMU_ATK_H */
