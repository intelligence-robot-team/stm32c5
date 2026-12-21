/**
 ******************************************************************************
 * @file    motor_stepper_zdt_x.h
 * @brief   张大头 X42 步进电机 X 固件协议子类（CAN 经典帧格式，扩展帧 ID）。
 ******************************************************************************
 */

#ifndef MOTOR_STEPPER_ZDT_X_H
#define MOTOR_STEPPER_ZDT_X_H

#include "motor_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ZDT_X_POS_FRAME_LEN 7U /* 36 | SIGN | POS[4] | 6B */

typedef struct
{
    uint16_t acc_rpm_per_s; /* ACC 单位 RPM/s；0 = 使用驱动器内部值 */
} Motor_StepperZDT_XConfig_t;

typedef struct Motor_StepperZDT_X Motor_StepperZDT_X;

struct Motor_StepperZDT_X
{
    Motor_CAN                  base;    /* 继承中间类 */
    Motor_StepperZDT_XConfig_t config;
};

/* 链式 Init：Motor_CAN_Init（Motor_Init + Can_Subscribe），保存配置并绑定 Motor Ops。 */
error_code_t Motor_StepperZDT_X_Init(Motor_StepperZDT_X *self,
                                     Can *can,
                                     uint8_t node_id,
                                     const Motor_StepperZDT_XConfig_t *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_ZDT_X_H */
