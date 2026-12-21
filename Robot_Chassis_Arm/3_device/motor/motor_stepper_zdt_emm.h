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
    uint8_t                      node_id; /* 驱动器节点地址 */
    Motor_StepperZDT_EmmConfig_t config;

    /* 原始应答帧缓存（单槽）：中断侧校验通过后覆盖写入并置位，读取侧拷出解析后清标志 */
    uint8_t       rx_frame[ZDT_EMM_POS_FRAME_LEN];
    volatile bool rx_frame_new;
};

/* 链式 Init：Motor_Init -> Motor_CAN_Init，保存节点地址/配置并绑定基类 Ops。 */
error_code_t Motor_StepperZDT_Emm_Init(Motor_StepperZDT_Emm *self,
                                       hal_fdcan_handle_t *bus,
                                       uint8_t node_id,
                                       const Motor_StepperZDT_EmmConfig_t *config);

/* 中断侧入口：判断节点地址/帧长/功能码/校验字节，格式正常才把原始 0x36 应答帧
 * 写入子类缓存并置位新帧标志；残缺或非法帧不写入、不置位。不做数值解析。
 * 返回 ERR_NONE 表示已收下该帧；ERR_DATA 表示非目标帧/格式不合法；ERR_PARAM 表示空指针。 */
error_code_t Motor_StepperZDT_Emm_OnRxFrame(Motor_StepperZDT_Emm *self,
                                            uint32_t can_id, const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_ZDT_EMM_H */
