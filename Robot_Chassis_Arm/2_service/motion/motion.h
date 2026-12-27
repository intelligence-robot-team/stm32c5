/*!
 * @file    motion.h
 * @brief   运动控制服务：按模式生成车体系速度（不读里程计、不写电机）。
 *
 * 对外只提供两组业务接口：
 *   - Motion_Set_Mode()：设置运动模式与目标（IDLE / MOVE_TO_POSE / HEADING_SPEED / WORLD_VELOCITY）；
 *   - Motion_Calc()：按当前模式与调用者传入的本拍位姿，算出本拍车体系速度。
 *
 * 三种运动模式：
 *   1. MOVE_TO_POSE   ：世界系 X/Y 直线 + 航向各自按梯形速度剖面生成参考轨迹（前馈），
 *                       叠加“参考位姿 − 里程计位姿”的小增益反馈修正，到位（容差内）自动停；
 *   2. HEADING_SPEED  ：给定目标角度 + 车体前向/左向速度（vx、vy），yaw 闭环保持角度；
 *   3. WORLD_VELOCITY ：给定世界系 vx/vy 与 wz，按当前航向旋转到车体系下发（边走边转）。
 *
 * 调用方式（周期任务）：
 *   Motion_Set_Mode(&setpoint);                 // 仅在收到新命令时调用一次
 *   Motion_Calc(&pose, dt_s, &velocity, NULL);  // 每拍计算，直接得到车体系速度
 *   ChassisControl_Set_Body_Velocity(&velocity);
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

/*!
 * @brief 车体平移 + 航向保持模式的参数。
 */
typedef struct {
	float vx_mm_s;     /*!< 车体前向速度，单位 mm/s。 */
	float vy_mm_s;     /*!< 车体左向速度，单位 mm/s。 */
	float heading_deg; /*!< 目标航向，单位 deg。 */
} MotionHeadingSpeed_t;

/*!
 * @brief 模式设置入参：mode 决定联合体 u 中哪个成员有效。
 */
typedef struct {
	MotionMode_m mode; /*!< 目标运动模式。 */
	union {
		MecanumPose_t pose;               /*!< MOVE_TO_POSE：世界系目标位姿。 */
		MotionHeadingSpeed_t heading;     /*!< HEADING_SPEED：车体平移速度 + 目标航向。 */
		MecanumVelocity_t world_velocity; /*!< WORLD_VELOCITY：世界系速度。 */
	} u;                                  /*!< 按 mode 选择的参数。 */
} MotionSetpoint_t;

/*================================================= 对外函数声明 =================================================*/
/*!
 * @brief 初始化运动控制服务（复位模式、目标、PID 与轨迹状态）。
 *        需在底盘控制/里程计 Init 之后调用。
 * @return ERR_NONE 成功；任一 PID 初始化失败返回其错误码。
 */
error_code_m Motion_Init(void);

/*!
 * @brief 设置运动模式与目标（不读位姿、不做轨迹规划）。
 *        - IDLE：复位 PID/轨迹，清空目标；
 *        - MOVE_TO_POSE：保存世界系目标位姿，轨迹规划推迟到下一次 Motion_Calc()
 *          （用其传入的本拍位姿作为起点）；
 *        - HEADING_SPEED：车体 vx/vy 按合速度矢量限幅，yaw PID 把航向转到/保持在
 *          heading_deg；
 *        - WORLD_VELOCITY：保存世界系 vx/vy/wz 目标。
 *        非 IDLE 的切换会先复位上一模式的状态；参数非法返回错误且不改动当前状态。
 * @param setpoint 模式与目标；为空返回 ERR_PARAM。
 * @return ERR_NONE 成功；setpoint 为空或模式非法返回 ERR_PARAM；尚未 Init 返回 ERR_STATE。
 */
error_code_m Motion_Set_Mode(const MotionSetpoint_t *setpoint);

/*!
 * @brief 按当前模式计算本拍车体系速度写入 velocity（不读里程计、不写电机）。
 *        pose 由调用者传入（本拍已读取的位姿）；dt_s 为周期秒数（如 0.005f）。
 *        IDLE 时输出零速度并返回 ERR_NONE；MOVE_TO_POSE 到位时自动转为 IDLE 并输出零速度。
 * @param pose 本拍位姿；为空返回 ERR_PARAM。
 * @param dt_s 控制周期，单位 s，必须大于 0。
 * @param velocity 输出本拍车体系速度；为空返回 ERR_PARAM。
 * @param mode 可传 NULL；非 NULL 时返回计算后的当前模式（供遥测/仿真观察）。
 * @return ERR_NONE 成功；任一指针为空或 dt_s 非法返回 ERR_PARAM；尚未 Init 返回 ERR_STATE。
 */
error_code_m Motion_Calc(const MecanumPose_t *pose, float dt_s, MecanumVelocity_t *velocity,
                         MotionMode_m *mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_H */
