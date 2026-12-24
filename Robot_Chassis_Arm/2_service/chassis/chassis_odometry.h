/**
 ******************************************************************************
 * @file    chassis_odometry.h
 * @brief   底盘里程计模块：四个电机累计位置 + IMU 航向 → 车体在世界坐标系的位姿。
 *
 * 依赖 device 抽象接口 motor.h / imu.h；世界坐标系可由 ChassisOdometry_SetWorldPose() 指定：
 *   - 指定的是“当前车体位姿在世界坐标系中的 (x mm, y mm, yaw deg)”；
 *   - 下一次成功的 Update 会把该位姿对应到当前 IMU 航向和电机位置基线；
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
 * 调用后下一次成功的 Update 重新建立 IMU 航向偏移与电机位置基线，其间不累计位移。 */
error_code_t ChassisOdometry_SetWorldPose(const MecanumPose_t *pose);

/* 用途：消费已经到达的测量值。通过 Motor_ReadDelta() 取四个电机本周期相对上次的 rev 增量，
 * 读 IMU 当前航向，按 IMU 航向把车体系轮位移增量旋转到世界系并更新位姿。
 * 不发位置查询。首次成功（或 SetWorldPose 后首次成功）只对齐 IMU 航向基线、不计位移；
 * 任一电机读增量失败（如 ERR_NO_DATA）或 IMU 无数据时返回该错误码，不更新位姿与基线。 */
error_code_t ChassisOdometry_UpdateReadings(void);

/* 用途：向四个电机发起下一周期位置查询，不等待应答、不更新位姿。 */
error_code_t ChassisOdometry_RequestNext(void);

/* 用途：旧的组合接口，等价于先 UpdateReadings() 再 RequestNext()。
 * control_task 会分开调用，以便把请求放在本拍末尾；独立调用者可使用本函数。 */
error_code_t ChassisOdometry_Update(void);

/* 用途：获取当前车体在世界坐标系中的位姿（x/y mm，yaw deg ∈ [-180,180]）。 */
error_code_t ChassisOdometry_GetPose(MecanumPose_t *pose);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_ODOMETRY_H */
