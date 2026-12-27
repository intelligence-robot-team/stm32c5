/*!
 * @file    motion_cmd.h
 * @brief   统一控制命令消息：command_task 发布，control_task 消费（LATEST）。
 *
 * 本类型由 APP 内部使用，归属 1_app/messages/；COMMON 只输出自己的 HostProtocol_Command_t。
 * 生产者：command_task（把 HostProtocol_Command_t 转换为本结构体后发布）。
 * 消费者：control_task（唯一负责最终电机速度输出的任务）。
 *
 * command_task 只在指令内容变化时发布；同一指令的周期心跳只刷新链路心跳，
 * 不重复发布，因此 control_task 收到一条就执行一次，不需要命令编号或去重状态。
 * 运动任务自身不做超时判断；断连时由 command_task 发布 STOP。
 */

#ifndef MOTION_CMD_H
#define MOTION_CMD_H

#include "motion.h"
#include "mecanum_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 统一控制命令的类型。
 */
typedef enum {
	MOTION_CMD_STOP = 0,           /*!< control_task 复位运动状态并统一输出零速。 */
	MOTION_CMD_MOVE_TO_POSE = 1,   /*!< 世界系位姿闭环。 */
	MOTION_CMD_HEADING_SPEED = 2,  /*!< 车体平移 + 航向保持。 */
	MOTION_CMD_WORLD_VELOCITY = 3, /*!< 世界系速度。 */
	MOTION_CMD_BODY_VELOCITY = 4   /*!< 车体系速度直通（不经过运动闭环）。 */
} MotionCmdType_m;

/*!
 * @brief 统一控制命令：所有模式共用一条消息，参数按 type 从联合体中解释。
 */
typedef struct {
	MotionCmdType_m type; /*!< 命令类型。 */
	union {
		MecanumPose_t pose;               /*!< MOVE_TO_POSE 的目标位姿。 */
		MotionHeadingSpeed_t heading;     /*!< HEADING_SPEED 的平移速度与目标航向。 */
		MecanumVelocity_t world_velocity; /*!< WORLD_VELOCITY 的世界系速度。 */
		MecanumVelocity_t body_velocity;  /*!< BODY_VELOCITY 的车体系速度。 */
	} u;                                  /*!< 按 type 选择的命令参数。 */
} MotionCmd_t;

#ifdef __cplusplus
}
#endif

#endif /* MOTION_CMD_H */
