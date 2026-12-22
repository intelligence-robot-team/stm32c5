/**
 ******************************************************************************
 * @file    motor_can.h
 * @brief   CAN 电机中间基类：保存共享 Can 接口、订阅槽位与节点号。
 ******************************************************************************
 */

#ifndef MOTOR_CAN_H
#define MOTOR_CAN_H

#include "motor.h"
#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Motor_CAN Motor_CAN;

#define MOTOR_CAN_POS_FRAME_LEN 7U /* ZDT 位置应答数据域长度（Emm/X 相同） */

struct Motor_CAN
{
    Motor    base;      /* 继承 Motor 基类 */
    Can     *can;       /* BSP 注入的共享 Can（不拥有，电机总线如 g_can2） */
    uint8_t  rx_slot;   /* 在 Can 槽位表里的订阅槽位号 */
    uint8_t  node_id;   /* 驱动器节点地址 */
};


error_code_t Motor_CAN_Init(Motor_CAN *self, Can *can, uint8_t node_id);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CAN_H */
