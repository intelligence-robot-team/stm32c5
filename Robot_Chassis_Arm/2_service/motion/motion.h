/*!
 * @file    motion.h
 * @brief   运动控制服务：调用底盘控制与里程计，提供三种运动模式。
 *
 * 依赖 2_service/chassis 的对外接口：
 *   - ChassisOdometry_Get_Pose() 取世界系位姿（Request_Next 后首次调用会读取并积分）
 *   - ChassisControl_Set_Body_Velocity() 下发车体速度
 *
 * 模式：
 *   1. MOVE_TO_POSE   ：世界系 X/Y 直线 + 航向各自按梯形速度剖面生成参考轨迹（前馈），
 *                       叠加“参考位姿 − 里程计位姿”的小增益反馈修正，到位（容差内）自动停；
 *   2. HEADING_SPEED  ：给定目标角度 + 车体前向/左向速度（vx、vy），yaw 闭环保持角度；
 *   3. WORLD_VELOCITY ：给定世界系 vx/vy 与 wz，按当前航向旋转到车体系下发（边走边转）。
 * 控制系统周期调用 Motion_Update_Velocity(dt_s, &velocity)（例如 5 ms 任务传 0.005f），
 * 再由调用者通过 ChassisControl_Set_Body_Velocity() 统一输出。
 * Motion_Update() 是旧的直接输出接口，只保留给仿真/独立调用者。
 */

#ifndef MOTION_H
#define MOTION_H

#include <stdbool.h>
#include "error_code.h"
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 运动控制模式。
 */
typedef enum {
	MOTION_MODE_IDLE = 0,          /*!< 空闲/已到位/已停止。 */
	MOTION_MODE_MOVE_TO_POSE = 1,  /*!< 世界系位姿闭环。 */
	MOTION_MODE_HEADING_SPEED = 2, /*!< 目标角度 + 车体 vx/vy 速度。 */
	MOTION_MODE_WORLD_VELOCITY = 3 /*!< 世界系速度直通。 */
} MotionMode_m;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化运动控制服务（复位模式、目标、PID 状态）。需在底盘控制/里程计 Init 之后调用。
 * @return ERR_NONE 成功；任一 PID 初始化失败返回其错误码。
 */
error_code_m Motion_Init(void);

/*!
 * @brief 模式 1。设置世界系目标位姿（x/y mm，yaw deg）；从当前里程计位姿规划直线 +
 *        航向梯形参考轨迹（受 motion_config.h 的速度/加速度限幅），以参考位姿减里程计位姿做
 *        小增益反馈修正；参考轨迹结束且进入容差后下发零速度并置 IDLE。
 * @param target_pose 世界系目标位姿，yaw 会归一到 [-180,180]。
 * @return ERR_NONE 成功；target_pose 为空返回 ERR_PARAM；尚未 Init 返回 ERR_STATE；
 *         读取当前里程计位姿失败返回其错误码。
 */
error_code_m Motion_Move_To_Pose(const MecanumPose_t *target_pose);

/*!
 * @brief 模式 2。给定车体前向速度 vx_mm_s、左向速度 vy_mm_s 与目标角度 heading_deg：
 *        车体 vx/vy 按合速度矢量限幅（模长 <= MOTION_MAX_LINEAR_MM_S），yaw PID 把航向
 *        转到/保持在 heading_deg；平移与航向保持同时生效（vy 可正可负，斜向自动保持合速度
 *        不超过上限）。
 * @param vx_mm_s 车体前向速度，单位 mm/s。
 * @param vy_mm_s 车体左向速度，单位 mm/s。
 * @param heading_deg 目标航向，单位 deg。
 * @return ERR_NONE 成功；任一参数为 NaN 返回 ERR_PARAM；尚未 Init 返回 ERR_STATE。
 */
error_code_m Motion_Set_Heading_Speed(float vx_mm_s, float vy_mm_s, float heading_deg);

/*!
 * @brief 模式 3。给定世界系速度（vx_mm_s / vy_mm_s / wz_rad_s）；
 *        每次 Update 按当前世界航向旋转成车体系速度下发，航向变化时自动保持世界系方向。
 * @param world_velocity 世界系目标速度。
 * @return ERR_NONE 成功；world_velocity 为空返回 ERR_PARAM；尚未 Init 返回 ERR_STATE。
 */
error_code_m Motion_Set_World_Velocity(const MecanumVelocity_t *world_velocity);

/*!
 * @brief 只复位运动状态（切 IDLE、复位 PID/轨迹），不写电机。
 *        control_task 收到 STOP / 切入直通模式时调用；零速由 control_task 统一输出。
 * @return None
 */
void Motion_Reset(void);

/*!
 * @brief 旧直接输出接口：切 IDLE、复位 PID/轨迹，并立即下发零车体速度。
 *        control_task 不使用该接口；保留给仿真/独立调用者。
 * @return None
 */
void Motion_Stop(void);

/*!
 * @brief 旧直接输出接口。取当前世界系位姿，按当前模式计算并直接下发车体速度；
 *        dt_s 为周期秒数（如 0.005f）。APP 控制路径请使用 Motion_Update_Velocity()。
 * @param dt_s 控制周期，单位 s，必须大于 0。
 * @return 里程计/底盘控制接口的错误码；参数非法返回 ERR_PARAM；尚未 Init 返回 ERR_STATE；
 *         MOVE_TO_POSE 到位后本次会下发零速度并返回 ERR_NONE。
 */
error_code_m Motion_Update(float dt_s);

/*!
 * @brief 按当前模式计算并只输出本周期车体系速度，不直接写电机。
 *        供 control_task 通过 ChassisControl_Set_Body_Velocity() 统一输出（单写者）。
 * @param dt_s 控制周期，单位 s，必须大于 0。
 * @param out_velocity 输出本周期车体系速度；仅在返回 ERR_NONE 时有效，
 *                    MOVE_TO_POSE 到位时输出零速度且模式回 IDLE。
 * @return ERR_NONE 成功；out_velocity 为空返回 ERR_PARAM；尚未 Init 返回 ERR_STATE；
 *         读取里程计位姿失败返回其错误码；模式非法返回 ERR_STATE。
 */
error_code_m Motion_Update_Velocity(float dt_s, MecanumVelocity_t *out_velocity);

/*!
 * @brief 查询当前模式是否已结束（IDLE：未启动、已到位或已 Stop）。
 * @return true 当前为 IDLE；false 正在执行某一运动模式。
 */
bool Motion_Is_Done(void);

/*!
 * @brief 查询当前运动模式（供应用层遥测/仿真观测；不改变状态）。
 * @return 当前模式，取值见 MotionMode_m。
 */
MotionMode_m Motion_Get_Mode(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_H */
