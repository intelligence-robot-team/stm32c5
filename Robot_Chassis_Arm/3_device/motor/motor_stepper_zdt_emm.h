/**
 ******************************************************************************
 * @file    motor_stepper_zdt_emm.h
 * @brief   张大头 X42 步进电机 Emm_V5.0 固件协议子类（CAN 经典帧格式，扩展帧 ID）。
 ******************************************************************************
 */

#ifndef MOTOR_STEPPER_ZDT_EMM_H
#define MOTOR_STEPPER_ZDT_EMM_H

#include "motor_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ZDT_EMM_POS_FRAME_LEN 7U /* 36 | SIGN | POS[4] | 6B */

typedef struct
{
    bool    s_vel_is_enable; /* S_Vel_IS：false=1 RPM/count，true=0.1 RPM/count，须与驱动器菜单一致 */
    uint8_t acc_gear;        /* ACC 档位 0x00~0xFF；0=不用曲线直接启停 */
} Motor_StepperZDT_EmmConfig_t;

typedef struct Motor_StepperZDT_Emm Motor_StepperZDT_Emm;

struct Motor_StepperZDT_Emm
{
    Motor_CAN                    base;    /* 继承中间类 */
    Motor_StepperZDT_EmmConfig_t config;
};

/* 链式 Init：Motor_CAN_Init（Motor_Init + Can_Subscribe），保存配置并绑定 Motor Ops。 */
error_code_t Motor_StepperZDT_Emm_Init(Motor_StepperZDT_Emm *self,
                                       Can *can,
                                       uint8_t node_id,
                                       const Motor_StepperZDT_EmmConfig_t *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_ZDT_EMM_H */
