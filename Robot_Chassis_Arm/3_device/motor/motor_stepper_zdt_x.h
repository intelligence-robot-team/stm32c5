/*!
 * @file    motor_stepper_zdt_x.h
 * @brief   张大头 X42 步进电机 X 固件协议子类（CAN 经典帧，扩展帧 ID）。
 *
 * 本文件声明 X 子类的配置类型、对象类型与初始化接口。对外使用统一的 Motor_t
 * 速度（RPM）与位置（rev）语义，协议字段和换算全部封装在子类实现中。
 */

#ifndef MOTOR_STEPPER_ZDT_X_H
#define MOTOR_STEPPER_ZDT_X_H

#include "motor_can.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief X 固件的可配置参数。
 */
typedef struct {
	uint16_t acc_rpm_per_s; /*!< ACC 单位 RPM/s；0 表示使用驱动器内部值。 */
} Motor_StepperZDT_XConfig_t;

typedef struct Motor_StepperZDT_X Motor_StepperZDT_X_t;

/*!
 * @brief X 协议电机对象，继承 Motor_CAN_t 并保存 X 固件配置。
 */
struct Motor_StepperZDT_X {
	Motor_CAN_t base; /*!< 继承的 CAN 电机中间基类，必须是首个成员。 */
	Motor_StepperZDT_XConfig_t config; /*!< 当前 X 固件配置。 */
};

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化 X 固件协议电机对象。
 * @param self X 协议电机对象。
 * @param can BSP 已初始化的共享 Can 对象。
 * @param node_id 驱动器节点地址，不能为 0。
 * @param config X 固件配置，调用期间只读取内容。
 * @return ERR_NONE 成功；参数非法返回 ERR_PARAM；其余错误码由 Motor_CAN_Init 返回。
 */
error_code_m Motor_StepperZDT_X_Init(Motor_StepperZDT_X_t *self, Can_t *can, uint8_t node_id,
                                     const Motor_StepperZDT_XConfig_t *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_STEPPER_ZDT_X_H */
