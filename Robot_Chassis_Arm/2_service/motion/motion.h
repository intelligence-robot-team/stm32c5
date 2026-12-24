/**
 ******************************************************************************
 * @file    motion.h
 * @brief   运动控制服务：调用底盘控制与里程计，提供三种运动模式。
 *
 * 依赖 2_service/chassis 的对外接口：
 *   - ChassisOdometry_GetPose() 取世界系位姿（RequestNext 后首次调用会读取并积分）
 *   - ChassisControl_SetBodyVelocity() 下发车体速度
 *
 * 模式：
 *   1. MOVE_TO_POSE   ：世界系 X/Y 直线 + 航向各自按梯形速度剖面生成参考轨迹（前馈），
 *                       叠加“参考位姿 − 里程计位姿”的小增益反馈修正，到位（容差内）自动停；
 *   2. HEADING_SPEED  ：给定目标角度 + 车体前向/左向速度（vx、vy），yaw 闭环保持角度；
 *   3. WORLD_VELOCITY ：给定世界系 vx/vy 与 wz，按当前航向旋转到车体系下发（边走边转）。
 * 控制系统周期调用 Motion_UpdateVelocity(dt_s, &velocity)（例如 5 ms 任务传 0.005f），
 * 再由调用者通过 ChassisControl_SetBodyVelocity() 统一输出。
 * Motion_Update() 是旧的直接输出接口，只保留给仿真/独立调用者。
 ******************************************************************************
 */

#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include "error_code.h"
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    MOTION_MODE_IDLE = 0,          /* 空闲/已到位/已停止 */
    MOTION_MODE_MOVE_TO_POSE = 1,  /* 世界系位姿闭环 */
    MOTION_MODE_HEADING_SPEED = 2, /* 目标角度 + 车体 vx/vy 速度 */
    MOTION_MODE_WORLD_VELOCITY = 3 /* 世界系速度直通 */
} MotionMode_t;

/* 用途：初始化运动控制服务（复位模式、目标、PID 状态）。需在底盘控制/里程计 Init 之后调用。 */
error_code_t Motion_Init(void);

/* 用途：模式 1。设置世界系目标位姿（x/y mm，yaw deg）；从当前里程计位姿规划直线 +
 * 航向梯形参考轨迹（受 motion_config.h 的速度/加速度限幅），以参考位姿减里程计位姿做
 * 小增益反馈修正；参考轨迹结束且进入容差后下发零速度并置 IDLE。 */
error_code_t Motion_MoveToPose(const MecanumPose_t *target_pose);

/* 用途：模式 2。给定车体前向速度 vx_mm_s、左向速度 vy_mm_s 与目标角度 heading_deg：
 * 车体 vx/vy 按合速度矢量限幅（模长 <= MOTION_MAX_LINEAR_MM_S），yaw PID 把航向转到/保持在 heading_deg；
 * 平移与航向保持同时生效（vy 可正可负，斜向自动保持合速度不超过上限）。 */
error_code_t Motion_SetHeadingSpeed(float vx_mm_s, float vy_mm_s, float heading_deg);

/* 用途：模式 3。给定世界系速度（vx_mm_s / vy_mm_s / wz_rad_s）；
 * 每次 Update 按当前世界航向旋转成车体系速度下发，航向变化时自动保持世界系方向。 */
error_code_t Motion_SetWorldVelocity(const MecanumVelocity_t *world_velocity);

/* 用途：只复位运动状态（切 IDLE、复位 PID/轨迹），不写电机。
 * control_task 收到 STOP / 切入直通模式时调用；零速由 control_task 统一输出。 */
void Motion_Reset(void);

/* 用途：旧直接输出接口：切 IDLE、复位 PID/轨迹，并立即下发零车体速度。
 * control_task 不使用该接口；保留给仿真/独立调用者。 */
void Motion_Stop(void);

/* 用途：旧直接输出接口。取当前世界系位姿，按当前模式计算并直接下发车体速度；
 * dt_s 为周期秒数（如 0.005f）。APP 控制路径请使用 Motion_UpdateVelocity()。
 * 返回里程计/底盘控制接口的错误码；MOVE_TO_POSE 到位后本次会下发零速度并返回 ERR_NONE。 */
error_code_t Motion_Update(float dt_s);

/* 用途：按当前模式计算并只输出本周期车体系速度，不直接写电机。
 * 供 control_task 通过 ChassisControl_SetBodyVelocity() 统一输出（单写者）。
 * out_velocity 仅在返回 ERR_NONE 时有效；MOVE_TO_POSE 到位时输出零速度且模式回 IDLE。 */
error_code_t Motion_UpdateVelocity(float dt_s, MecanumVelocity_t *out_velocity);

/* 用途：当前模式是否已结束（IDLE：未启动、已到位或已 Stop）。 */
bool Motion_IsDone(void);

/* 用途：查询当前运动模式（供应用层遥测/仿真观测；不改变状态）。 */
MotionMode_t Motion_GetMode(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_H */
