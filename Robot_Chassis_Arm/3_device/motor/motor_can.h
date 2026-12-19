/**
 ******************************************************************************
 * @file    motor_can.h
 * @brief   CAN 电机中间基类：保存总线与公共发送辅助。
 ******************************************************************************
 */

#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include "motor.h"
#include "stm32_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_CAN_FRAME_MAX 8U

typedef struct Motor_CAN Motor_CAN;

struct Motor_CAN
{
    Motor               base; /* 继承基类 */
    hal_fdcan_handle_t *bus;  /* 中间类属性：所在 CAN 总线 */
};

/* 链式初始化：调用 Motor_Init，保存总线句柄并启动总线。 */
error_code_t Motor_CAN_Init(Motor_CAN *self, hal_fdcan_handle_t *bus);

/* 两个 ZDT 子类共用的发送辅助：扩展帧 ID = (node_id << 8) | 包序号(0)，经典 CAN 帧。 */
error_code_t Motor_CAN_SendFrame(Motor_CAN *self, uint8_t node_id, const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CAN_H */
