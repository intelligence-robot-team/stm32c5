/**
 ******************************************************************************
 * @file    chassis_control.h
 * @brief   底盘控制模块：车体速度 → 四轮麦轮逆解 → 写四个电机的目标转速。
 *
 * 只做控制下发，不保存里程计状态；依赖 device 抽象接口 motor.h。
 ******************************************************************************
 */

#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "error_code.h"
#include "mecanum_types.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 用途：绑定四个电机抽象接口（顺序 L0/L1/R0/R1），复位控制模块状态。
 * 必须在 ChassisControl_SetBodyVelocity() 之前调用。 */
error_code_t ChassisControl_Init(Motor *const motors[MECANUM_WHEEL_NUM]);

/* 用途：输入车体速度（vx mm/s 前、vy mm/s 左、wz rad/s 逆时针），内部完成
 * 麦轮逆解 + 轮径换算 + 逐轮方向符号，按 CHASSIS_MAX_MOTOR_RPM 限幅后逐个调用
 * Motor_SetSpeed() 下发目标 RPM。
 * 四个电机都会尝试下发，返回第一个失败的错误码；全部成功返回 ERR_NONE。 */
error_code_t ChassisControl_SetBodyVelocity(const MecanumVelocity_t *velocity);

/* 用途：四轮直控：直接把四个电机轴目标转速（RPM，序 L0/L1/R0/R1）按
 * CHASSIS_MAX_MOTOR_RPM 限幅后写入已绑定电机，跳过逆解与逐轮方向符号。
 * 四个电机都会尝试下发，返回第一个失败的错误码；全部成功返回 ERR_NONE。 */
error_code_t ChassisControl_SetWheelSpeed(const float motor_rpm[MECANUM_WHEEL_NUM]);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CONTROL_H */
