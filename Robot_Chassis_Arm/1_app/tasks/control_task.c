/*!
 * @file    control_task.c
 * @brief   唯一周期控制任务：读里程计、处理统一命令、算速度、唯一出口发速度。
 *
 * 固定 5 ms 一拍，顺序固定：
 *   1. ChassisOdometry_Get_Pose(&pose)：消费已经到达的电机位置应答 + IMU 数据，更新并返回位姿；
 *   2. 从 PubSub 取最新 MotionCmd_t，按 cmd_id 去重，更新控制模式/目标；
 *   3. 按模式计算一份 MecanumVelocity_t：
 *        STOP / IDLE        → 0
 *        MOVE_TO_POSE       → Motion_Update_Velocity() 轨迹 + 反馈
 *        HEADING_SPEED      → Motion_Update_Velocity() 航向 PID + 给定平移
 *        WORLD_VELOCITY     → Motion_Update_Velocity() 世界系速度旋转
 *        BODY_VELOCITY      → 直接使用命令中的车体系速度
 *   4. 所有模式最后都调用同一个接口 ChassisControl_Set_Body_Velocity()；
 *   5. 请求下一次里程计（Motor_Request_Position ×4），不等待应答；
 *   6. 发布 Chassis_Feedback_t 双缓冲快照，供 command_task 回传上位机。
 *
 * 只有 control_task 一个周期控制任务、只有 ChassisControl_Set_Body_Velocity() 一个电机
 * 输出真值入口。周期内先读上周期已到达的数据、本拍末再发下一次查询，因此采样时刻
 * 固定，不会因等待 CAN 回复而抖动。
 */

#include "control_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "motion_cmd.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "chassis_feedback.h"
#include "motion.h"
#include "topics.h"
#include "pubsub.h"
#include <stdbool.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define CONTROL_MS_PER_S (1000.0f) /*!< 毫秒到秒的换算系数，用于计算控制周期 dt。 */

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 控制任务的运行期状态：已接受的命令、当前执行模式与直通目标速度。
 */
typedef struct {
	MotionCmd_t latched_cmd;         /*!< 最近一次已接受的控制命令。 */
	bool latched_valid;              /*!< latched_cmd 是否有效。 */
	MotionCmdType_m active_type;     /*!< 当前真正执行的模式（到位后切 STOP）。 */
	MecanumVelocity_t body_velocity; /*!< BODY_VELOCITY 的目标。 */
} ControlTaskState_t;

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 判断两条统一控制命令是否为同一次执行意图的重复下发。
 *        同 cmd_id + 同 type + 同参数 = 同一次执行意图，不重置轨迹/PID。
 */
static bool control_cmd_same_intent(const MotionCmd_t *a, const MotionCmd_t *b) {
	/* 1：编号或类型不同即不同意图 */
	if ((a->cmd_id != b->cmd_id) || (a->type != b->type)) {
		return false;
	}

	/* 2：按类型逐字段比较参数 */
	switch (a->type) {
	case MOTION_CMD_STOP:
		return true;

	case MOTION_CMD_MOVE_TO_POSE:
		return (a->u.pose.x_mm == b->u.pose.x_mm) && (a->u.pose.y_mm == b->u.pose.y_mm) &&
		       (a->u.pose.yaw_deg == b->u.pose.yaw_deg);

	case MOTION_CMD_HEADING_SPEED:
		return (a->u.heading.vx_mm_s == b->u.heading.vx_mm_s) &&
		       (a->u.heading.vy_mm_s == b->u.heading.vy_mm_s) &&
		       (a->u.heading.heading_deg == b->u.heading.heading_deg);

	case MOTION_CMD_WORLD_VELOCITY:
		return (a->u.world_velocity.vx_mm_s == b->u.world_velocity.vx_mm_s) &&
		       (a->u.world_velocity.vy_mm_s == b->u.world_velocity.vy_mm_s) &&
		       (a->u.world_velocity.wz_rad_s == b->u.world_velocity.wz_rad_s);

	case MOTION_CMD_BODY_VELOCITY:
		return (a->u.body_velocity.vx_mm_s == b->u.body_velocity.vx_mm_s) &&
		       (a->u.body_velocity.vy_mm_s == b->u.body_velocity.vy_mm_s) &&
		       (a->u.body_velocity.wz_rad_s == b->u.body_velocity.wz_rad_s);

	default:
		return false;
	}
}

/*!
 * @brief 把统一命令变成 Motion 服务的目标/模式；不计算 PID、不碰电机。
 */
static error_code_m control_apply_command(ControlTaskState_t *state, const MotionCmd_t *cmd) {
	error_code_m err = ERR_NONE;

	/* 1：先复位运动服务并清空直通目标 */
	Motion_Reset();
	state->body_velocity = (MecanumVelocity_t){0.0f, 0.0f, 0.0f};

	/* 2：按命令类型设置 Motion 服务目标；STOP/BODY_VELOCITY 不经 Motion 服务，直接返回 */
	switch (cmd->type) {
	case MOTION_CMD_STOP:
		state->active_type = MOTION_CMD_STOP;
		return ERR_NONE;

	case MOTION_CMD_MOVE_TO_POSE:
		err = Motion_Move_To_Pose(&cmd->u.pose);
		break;

	case MOTION_CMD_HEADING_SPEED:
		err = Motion_Set_Heading_Speed(cmd->u.heading.vx_mm_s, cmd->u.heading.vy_mm_s,
		                               cmd->u.heading.heading_deg);
		break;

	case MOTION_CMD_WORLD_VELOCITY:
		err = Motion_Set_World_Velocity(&cmd->u.world_velocity);
		break;

	case MOTION_CMD_BODY_VELOCITY:
		state->body_velocity = cmd->u.body_velocity;
		state->active_type = MOTION_CMD_BODY_VELOCITY;
		return ERR_NONE;

	default:
		err = ERR_PARAM;
		break;
	}

	/* 3：设置成功则切换执行模式；失败则复位运动服务并回落到 STOP */
	if (err == ERR_NONE) {
		state->active_type = cmd->type;
	} else {
		Motion_Reset();
		state->active_type = MOTION_CMD_STOP;
	}
	return err;
}

/*!
 * @brief 返回两个错误码中第一个非 ERR_NONE 的那个。
 */
static error_code_m control_first_error(error_code_m a, error_code_m b) {
	/* 1：优先保留先发生的错误 */
	return (a != ERR_NONE) ? a : b;
}

/*!
 * @brief 控制任务主循环：读里程计 → 取命令 → 算速度 → 统一输出 → 请求下一帧 → 发布快照。
 */
static void control_task_entry(void *arg) {
	ControlTaskState_t state;
	TickType_t last_wake = xTaskGetTickCount();
	const float dt_s = (float)APP_CONTROL_PERIOD_MS / CONTROL_MS_PER_S;

	/* 1：清零状态，默认 STOP 模式，并复位运动服务 */
	(void)arg;
	memset(&state, 0, sizeof(state));
	state.active_type = MOTION_CMD_STOP;
	Motion_Reset();

	for (;;) {
		error_code_m odom_err;
		error_code_m apply_err = ERR_NONE;
		error_code_m motion_err = ERR_NONE;
		error_code_m control_err;
		error_code_m output_err;
		error_code_m request_err;
		MotionCmd_t incoming;
		MecanumVelocity_t velocity;
		MecanumPose_t pose;
		Chassis_Feedback_t feedback;

		/* 2：周期初：GetPose 内部只消费上一拍已到达的数据并积分，不等待、不发新请求 */
		memset(&pose, 0, sizeof(pose));
		odom_err = ChassisOdometry_Get_Pose(&pose);

		/* 3：取最新命令，按 cmd_id 去重；设置失败时不 latch，下一次心跳可重试 */
		if (Topics_Receive_Motion_Cmd(&incoming, 0U) == PUBSUB_OK) {
			if (!state.latched_valid || !control_cmd_same_intent(&incoming, &state.latched_cmd)) {
				apply_err = control_apply_command(&state, &incoming);
				if (apply_err == ERR_NONE) {
					state.latched_cmd = incoming;
					state.latched_valid = true;
				}
			}
		}

		/* 4：按当前模式算一份车体速度 */
		velocity.vx_mm_s = 0.0f;
		velocity.vy_mm_s = 0.0f;
		velocity.wz_rad_s = 0.0f;

		switch (state.active_type) {
		case MOTION_CMD_STOP:
			break;

		case MOTION_CMD_BODY_VELOCITY:
			velocity = state.body_velocity;
			break;

		case MOTION_CMD_MOVE_TO_POSE:
		case MOTION_CMD_HEADING_SPEED:
		case MOTION_CMD_WORLD_VELOCITY:
			if (odom_err != ERR_NONE) {
				/* 里程计读取返回错误（例如启动/IMU 尚无有效数据）时不推进轨迹/PID；本拍输出零 */
				motion_err = odom_err;
				break;
			}
			motion_err = Motion_Update_Velocity(dt_s, &velocity);
			if (motion_err != ERR_NONE) {
				Motion_Reset();
				state.active_type = MOTION_CMD_STOP;
				velocity = (MecanumVelocity_t){0.0f, 0.0f, 0.0f};
			} else if (Motion_Is_Done()) {
				state.active_type = MOTION_CMD_STOP;
			}
			break;

		default:
			motion_err = ERR_STATE;
			Motion_Reset();
			state.active_type = MOTION_CMD_STOP;
			break;
		}

		/* 5：唯一电机出口：STOP/直通/各种闭环模式都走这一个接口 */
		output_err = ChassisControl_Set_Body_Velocity(&velocity);
		control_err = control_first_error(apply_err, motion_err);
		control_err = control_first_error(control_err, output_err);

		/* 6：本拍末：发起下一周期位置查询，不等待应答 */
		request_err = ChassisOdometry_Request_Next();

		/* 7：发布遥测快照，让 command_task 读取并回传给上位机/Nav2 */
		memset(&feedback, 0, sizeof(feedback));
		feedback.stamp_ms = Time_Now_Ms();
		feedback.velocity = velocity;
		feedback.cmd_mode = state.active_type;
		feedback.cmd_active = (state.active_type != MOTION_CMD_STOP);
		feedback.pose = pose;
		feedback.odom_err = odom_err;
		feedback.request_err = request_err;
		feedback.control_err = control_err;
		ChassisFeedback_Publish(&feedback);

		/* 8：按固定周期阻塞到下一拍 */
		vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 创建控制任务（句柄不对外保存）。
 */
error_code_m ControlTask_Init(void) {
	BaseType_t ok;

	/* 1：以最高应用任务优先级创建控制任务 */
	ok = xTaskCreate(control_task_entry, "control", APP_CONTROL_STACK_WORDS, NULL,
	                 APP_CONTROL_PRIORITY, NULL);

	/* 2：按创建结果返回错误码 */
	return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
