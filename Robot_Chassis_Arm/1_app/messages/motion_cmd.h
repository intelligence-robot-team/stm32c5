/*!
 * @file    motion_cmd.h
 * @brief   统一控制命令消息：command_task 发布，control_task 消费（LATEST）。
 *
 * 生产者：command_task（从遥控环形缓冲区读取 RemoteCmdDto_t 后转换）。
 * 消费者：control_task（唯一负责最终电机速度输出的任务）。
 *
 * 状态型命令只在“新命令”时触发一次 Motion_Set* 调用，不重置轨迹/PID。
 * command_task 在指令内容变化、STOP 或断连恢复时把 cmd_id 加一；同一指令的
 * 周期心跳只改变远程 seq，不改变这里保持的 cmd_id。
 * control_task 把“cmd_id、type、参数都相同”视为同一次执行意图的重复下发。
 * 运动任务自身不做超时判断；断连时由 command_task 发布 STOP。
 */

#ifndef MOTION_CMD_H
#define MOTION_CMD_H

#include <stdint.h>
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
 * @brief 车体平移 + 航向保持模式的命令参数。
 */
typedef struct {
	float vx_mm_s;     /*!< 车体前向速度，单位 mm/s。 */
	float vy_mm_s;     /*!< 车体左向速度，单位 mm/s。 */
	float heading_deg; /*!< 目标航向，单位 deg。 */
} MotionHeadingSpeed_t;

/*!
 * @brief 统一控制命令：所有模式共用一条消息，参数按 type 从联合体中解释。
 */
typedef struct {
	MotionCmdType_m type; /*!< 命令类型。 */
	uint32_t cmd_id; /*!< 新命令编号：每次新的执行意图 +1；同一次意图的重复下发保持不变。 */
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
