/**
 ******************************************************************************
 * @file    chassis_odometry.h
 * @brief   底盘里程计模块：四个电机累计位置 + IMU 航向 → 车体在世界坐标系的位姿。
 *
 * 依赖 device 抽象接口 motor.h / imu.h；世界坐标系可由 ChassisOdometry_SetWorldPose() 指定：
 *   - 指定的是“当前车体位姿在世界坐标系中的 (x mm, y mm, yaw deg)”；
 *   - 下一次成功的 GetPose 刷新会把该位姿对应到当前 IMU 航向和电机位置基线；
 *   - 之后位置由四轮位移增量按 IMU 航向旋转到世界系累加，航向直接取 IMU 的 z 轴角度。
 ******************************************************************************
 */

#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include <stdbool.h>
#include "error_code.h"
#include "mecanum_types.h"
#include "motor.h"
#include "imu.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 用途：绑定四个电机（顺序 L0/L1/R0/R1）与 IMU 抽象接口，初始化世界位姿为 (0, 0, 0°)。
 * 之后第一次成功的 Update 只建立基线。 */
error_code_t ChassisOdometry_Init(Motor *const motors[MECANUM_WHEEL_NUM], IMU *imu);

/* 用途：指定当前车体在世界坐标系中的位姿（x/y mm，yaw deg；yaw 会归一到 [-180,180]）。
 * 调用后下一次成功的 GetPose 重新建立 IMU 航向偏移与电机位置基线，其间不累计位移。 */
error_code_t ChassisOdometry_SetWorldPose(const MecanumPose_t *pose);

/* 用途：向四个电机发起下一周期位置查询，不等待应答、不更新位姿；
 * 同时允许下一拍首次 ChassisOdometry_GetPose() 刷新位姿。 */
error_code_t ChassisOdometry_RequestNext(void);

/* 用途：获取最新车体位姿并输出到 pose（x/y mm，yaw deg ∈ [-180,180]）。
 * 每次 RequestNext() 之后的一个采样周期里，首次 GetPose() 会通过 Motor_ReadEncoderDelta()
 * 消费四轮已到达的 rev 增量、读 IMU 当前航向，把轮位移增量按 IMU 航向旋转到世界系并
 * 更新位姿，再复制给调用者；同周期后续 GetPose() 只返回这一份结果（不会重复积分）。
 * 本函数不发送 0x36 查询；需要下一次采样时由调用者拍末调 RequestNext()。
 * 首次成功（或 SetWorldPose 后首次成功）只对齐 IMU 航向基线、不计位移；
 * 任一电机读增量失败（如 ERR_NO_DATA）或 IMU 无数据时返回该错误码且不更新位姿，
 * 但 out 参数仍填入最近一次有效位姿。 */
error_code_t ChassisOdometry_GetPose(MecanumPose_t *pose);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_ODOMETRY_H */
