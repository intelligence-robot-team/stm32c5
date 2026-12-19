/**
 ******************************************************************************
 * @file    imu_atk.h
 * @brief   正点原子 ATK IMU 子类：原始帧双缓冲、读时解析、角度换算与置偏。
 ******************************************************************************
 */

#ifndef IMU_ATK_H
#define IMU_ATK_H

#include "imu.h"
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

    /* 双缓冲槽就是 11 字节原始姿态角帧本身：write_idx 只由接收回调写，
     * read_idx 只由读取任务交换/读；是否为新帧只看 new_frame_pending。 */
    uint8_t          rx_frame[2][IMU_ATK_ANGLE_FRAME_LEN];
    volatile uint8_t read_idx;
    volatile uint8_t write_idx;
    volatile bool    new_frame_pending; /* 给读写速度不同的情况判断用 */

    /* 最近一次解析成功的原始角度备份（未叠加 offset）；读比写快时沿用 */
    ImuAngle_t raw_deg;
    bool       raw_valid;

    /* 串口与 DMA 接收状态（UART/DMA 由 CubeMX 生成并配置，BSP 注入句柄） */
    hal_uart_handle_t *uart;
    uint8_t            dma_buf[IMU_ATK_DMA_BUF_SIZE];
};

/* 子类 Init：调用 Imu_Init(&self->base)，使用传入的 UART 句柄启动 ToIdle DMA 接收。 */
error_code_t Imu_ATK_Init(Imu_ATK *self, hal_uart_handle_t *uart);

/* 中断侧入口：只拆帧、做格式/校验和判断，把完整姿态角原始帧按下标写入双缓冲并
 * 置位 new_frame_pending；残缺或格式不正常的帧不写入缓冲区、不置位标志位。
 * 不做角度解析（解析在 Imu_GetAngle/Imu_SetAngle 读取时进行）。 */
void Imu_ATK_OnRx(Imu_ATK *self, const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* IMU_ATK_H */
