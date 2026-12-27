/*!
 * @file    motor_stepper_zdt_emm.h
 * @brief   张大头 X42 步进电机 Emm_V5.0 固件协议子类（CAN 经典帧，扩展帧 ID）。
 *
 * 本文件声明 Emm 子类的配置类型、对象类型与初始化接口。对外使用统一的 Motor_t
 * 速度（RPM）与位置（rev）语义，协议字段和换算全部封装在子类实现中。
 */

#ifndef MOTOR_STEPPER_ZDT_EMM_H
#define MOTOR_STEPPER_ZDT_EMM_H

#include "motor_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief Emm 固件协议的可配置参数；S_Vel_IS 须与驱动器菜单保持一致。
 */
typedef struct {
	bool s_vel_is_enable; /*!< S_Vel_IS：false=1 RPM/count，true=0.1 RPM/count。 */
	uint8_t acc_gear;     /*!< ACC 档位 0x00~0xFF；0 表示不使用曲线直接启停。 */
} Motor_StepperZDT_EmmConfig_t;

typedef struct Motor_StepperZDT_Emm Motor_StepperZDT_Emm_t;

/*!
 * @brief Emm_V5.0 协议电机对象，继承 Motor_CAN_t 并保存 Emm 配置。
 */
struct Motor_StepperZDT_Emm {
	Motor_CAN_t base; /*!< 继承的 CAN 电机中间基类，必须是首个成员。 */
	Motor_StepperZDT_EmmConfig_t config; /*!< 当前 Emm 协议配置。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 Emm 协议电机对象。
 * @param self Emm 协议电机对象。
 * @param can BSP 已初始化的共享 Can 对象。
 * @param node_id 驱动器节点地址，不能为 0。
 * @param config Emm 协议配置，调用期间只读取内容。
 * @return ERR_NONE 成功；参数非法返回 ERR_PARAM；其余错误码由 Motor_CAN_Init 返回。
 */
error_code_m Motor_StepperZDT_Emm_Init(Motor_StepperZDT_Emm_t *self, Can_t *can, uint8_t node_id,
                                       const Motor_StepperZDT_EmmConfig_t *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_ZDT_EMM_H */
