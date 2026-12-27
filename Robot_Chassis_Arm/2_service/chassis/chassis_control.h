/*!
 * @file    chassis_control.h
 * @brief   底盘控制模块：车体速度 → 四轮麦轮逆解 → 写四个电机的目标转速。
 *
 * 只做控制下发，不保存里程计状态；依赖 device 抽象接口 motor.h。
 * 轮序固定为 L0/L1/R0/R1（左前/左后/右前/右后），几何与方向符号取自 chassis_config.h。
 */

#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "error_code.h"
#include "mecanum_types.h"
#include "motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 绑定四个电机抽象接口（顺序 L0/L1/R0/R1），复位控制模块状态。
 *        必须在 ChassisControl_Set_Body_Velocity() 之前调用。
 * @param motors 四个电机抽象接口数组，顺序 L0 左前 / L1 左后 / R0 右前 / R1 右后，元素不得为空。
 * @return ERR_NONE 成功；motors 为空或任一元素为空、底盘几何参数或方向符号非法返回 ERR_PARAM。
 */
error_code_m ChassisControl_Init(Motor_t *const motors[MECANUM_WHEEL_NUM]);

/*!
 * @brief 输入车体速度（vx mm/s 前、vy mm/s 左、wz rad/s 逆时针），内部完成麦轮逆解 +
 *        轮径换算 + 逐轮方向符号，按 CHASSIS_MAX_MOTOR_RPM 限幅后逐个调用 Motor_Set_Speed()
 *        下发目标 RPM。
 * @param velocity 车体速度，+x 前、+y 左、wz 逆时针为正。
 * @return 四个电机都会尝试下发，返回第一个失败的错误码；全部成功返回 ERR_NONE；
 *         velocity 为空返回 ERR_PARAM；尚未 Init 返回 ERR_STATE；逆解失败返回其错误码。
 */
error_code_m ChassisControl_Set_Body_Velocity(const MecanumVelocity_t *velocity);

/*!
 * @brief 四轮直控：直接把四个电机轴目标转速（RPM，序 L0/L1/R0/R1）按 CHASSIS_MAX_MOTOR_RPM
 *        限幅后写入已绑定电机，跳过逆解与逐轮方向符号。
 * @param motor_rpm 四个电机轴目标转速数组，单位 RPM，顺序 L0/L1/R0/R1。
 * @return 四个电机都会尝试下发，返回第一个失败的错误码；全部成功返回 ERR_NONE；
 *         motor_rpm 为空返回 ERR_PARAM；尚未 Init 返回 ERR_STATE。
 */
error_code_m ChassisControl_Set_Wheel_Speed(const float motor_rpm[MECANUM_WHEEL_NUM]);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CONTROL_H */
