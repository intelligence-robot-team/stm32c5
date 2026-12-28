/*!
 * @file    control_task.c
 * @brief   唯一周期控制任务：读里程计、处理统一命令、算速度、唯一出口发速度。
 *
 * 固定 5 ms 一拍，顺序固定：
 *   1. ChassisOdometry_Get_Pose(&pose)：消费已经到达的电机位置应答 + IMU，更新并返回位姿；
 *   2. 从 PubSub 取 MotionCmd_t（command_task 只在指令变化时发布）：
 *        STOP / MOVE_TO_POSE / HEADING_SPEED / WORLD_VELOCITY → Motion_Set_Mode()
 *        BODY_VELOCITY → 本任务记录车体系速度直通（同时复位 Motion）
 *   3. 算出本拍车体系速度：
 *        BODY_VELOCITY → 命令速度
 *        其余          → Motion_Calc(&pose, dt_s, &velocity, NULL) 按当前模式算速度
 *   4. 所有模式最后都调用同一个接口 ChassisControl_Set_Body_Velocity()；
 *   5. 请求下一次里程计（Motor_Request_Position ×4），不等待应答；
 *   6. 通过 PubSub 发布 MecanumPose_t 位姿，由 command_task 转发上位机。
 *
 * 只有 control_task 一个周期控制任务、只有 ChassisControl_Set_Body_Velocity() 一个电机
 * 输出真值入口。周期内先读上周期已到达的数据、本拍末再发下一次查询，因此采样时刻
 * 固定，不会因等待 CAN 回复而抖动。
 */

#include "control_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "motion_cmd.h"
#include "chassis_control.h"
#include "chassis_odometry.h"
#include "motion.h"
#include "topics.h"
#include "pubsub.h"
#include <stdbool.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
#define CONTROL_MS_PER_S (1000.0f) /*!< 毫秒到秒的换算系数，用于计算控制周期 dt。 */

/*================================================= 类型定义 =================================================*/

/*================================================= 内部静态变量 =================================================*/
static const MecanumVelocity_t s_zero_velocity = {0.0f, 0.0f, 0.0f}; /*!< 零速度常量。 */
static error_code_m s_last_output_err = ERR_NONE; /*!< 最近一拍速度下发结果，供观测/仿真遥测。 */

/* control_task 自己的命令订阅者与队列存储。FreeRTOS 静态队列存储区要求按
 * portBYTE_ALIGNMENT 对齐。 */
static PubSubSubscriber_t s_motion_sub;                       /*!< 命令订阅者。 */
static _Alignas(8) uint8_t s_motion_buf[sizeof(MotionCmd_t)]; /*!< 订阅者队列存储区。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 判断一条车体速度是否为零（用于区分 BODY 直通是否有有效目标）。
 */
static bool control_velocity_is_zero(const MecanumVelocity_t *velocity) {
	/* 1：三个分量都为零即视为零速度 */
	return (velocity->vx_mm_s == 0.0f) && (velocity->vy_mm_s == 0.0f) &&
	       (velocity->wz_rad_s == 0.0f);
}

/*!
 * @brief 把统一命令转换成 Motion 服务的目标；BODY 直通由调用者另行处理。
 */
static error_code_m control_apply_command(const MotionCmd_t *cmd,
                                          MecanumVelocity_t *body_velocity) {
	MotionSetpoint_t setpoint = {0};
	error_code_m err = ERR_NONE;

	/* 1：新命令先清空直通目标 */
	*body_velocity = s_zero_velocity;

	/* 2：按命令类型填入 setpoint；BODY 直通不经过 Motion 服务 */
	switch (cmd->type) {
	case MOTION_CMD_STOP:
		setpoint.mode = MOTION_MODE_IDLE;
		break;

	case MOTION_CMD_MOVE_TO_POSE:
		setpoint.mode = MOTION_MODE_MOVE_TO_POSE;
		setpoint.u.pose = cmd->u.pose;
		break;

	case MOTION_CMD_HEADING_SPEED:
		setpoint.mode = MOTION_MODE_HEADING_SPEED;
		setpoint.u.heading = cmd->u.heading;
		break;

	case MOTION_CMD_WORLD_VELOCITY:
		setpoint.mode = MOTION_MODE_WORLD_VELOCITY;
		setpoint.u.world_velocity = cmd->u.world_velocity;
		break;

	case MOTION_CMD_BODY_VELOCITY: {
		const MotionSetpoint_t idle = {.mode = MOTION_MODE_IDLE};

		err = Motion_Set_Mode(&idle);
		if (err == ERR_NONE) {
			*body_velocity = cmd->u.body_velocity;
		}
		return err;
	}

	default:
		return ERR_PARAM;
	}

	/* 3：非直通模式统一下发给 Motion 服务 */
	return Motion_Set_Mode(&setpoint);
}

/*!
 * @brief 控制任务主循环：读里程计 → 取命令 → 算速度 → 统一输出 → 请求下一帧 → 发布位姿。
 */
static void control_task_entry(void *arg) {
	TickType_t last_wake = xTaskGetTickCount();
	const float dt_s = (float)APP_CONTROL_PERIOD_MS / CONTROL_MS_PER_S;
	const MotionSetpoint_t idle = {.mode = MOTION_MODE_IDLE};
	const MecanumPose_t origin_pose = {0.0f, 0.0f, 0.0f};
	bool origin_pending = true;
	MecanumVelocity_t body_velocity = s_zero_velocity;

	(void)arg;

	/* 1：注册命令订阅者；失败则删除本任务 */
	if (PubSub_Subscribe(Topics_Get(TOPIC_ID_MOTION_CMD), &s_motion_sub, 1U, PUBSUB_LATEST,
	                     s_motion_buf, sizeof(s_motion_buf)) != PUBSUB_OK) {
		vTaskDelete(NULL);
		return;
	}
	(void)Motion_Set_Mode(&idle);
	s_last_output_err = ERR_NONE;

	for (;;) {
		MecanumPose_t pose;
		MecanumVelocity_t velocity = s_zero_velocity;
		MotionCmd_t cmd;
		error_code_m odom_err;

		/* 2：周期初只消费上一拍已到达的数据并积分，不等待、不发新请求 */
		memset(&pose, 0, sizeof(pose));
		odom_err = ChassisOdometry_Get_Pose(&pose);
		if ((odom_err == ERR_NONE) && origin_pending) {
			/* 上电第一组有效姿态把当前车头方向建立为世界 0°；此后命令航向/世界速度以初始车头为基准。 */
			error_code_m origin_err = ChassisOdometry_Set_World_Pose(&origin_pose);
			if (origin_err == ERR_NONE) {
				pose = origin_pose;
				origin_pending = false;
			} else {
				odom_err = origin_err;
			}
		}

		/* 3：取新命令（同一指令的心跳已由 command_task 过滤，不重复发布） */
		if (PubSub_Receive(&s_motion_sub, &cmd, 0U) == PUBSUB_OK) {
			error_code_m err = control_apply_command(&cmd, &body_velocity);

			/* 设置失败时回落到 IDLE 并清空直通目标，保证安全侧 */
			if (err != ERR_NONE) {
				(void)Motion_Set_Mode(&idle);
				body_velocity = s_zero_velocity;
			}
		}

		/* 4：算出本拍车体系速度：直通优先，其余走 Motion 闭环 */
		if (!control_velocity_is_zero(&body_velocity)) {
			velocity = body_velocity;
		} else if (odom_err == ERR_NONE) {
			if (Motion_Calc(&pose, dt_s, &velocity, NULL) != ERR_NONE) {
				velocity = s_zero_velocity;
				(void)Motion_Set_Mode(&idle);
			}
		}

		/* 5：唯一电机出口 */
		{
			error_code_m output_err = ChassisControl_Set_Body_Velocity(&velocity);

			if (output_err != ERR_NONE) {
				/* 发送失败时先回 IDLE 并立即尝试发零速，不能让故障速度继续保留为运动目标。 */
				error_code_m stop_err;

				(void)Motion_Set_Mode(&idle);
				body_velocity = s_zero_velocity;
				stop_err = ChassisControl_Set_Body_Velocity(&s_zero_velocity);
				s_last_output_err = (stop_err != ERR_NONE) ? stop_err : output_err;
			} else {
				s_last_output_err = ERR_NONE;
			}
		}

		/* 6：本拍末发起下一周期位置查询，不等待应答 */
		(void)ChassisOdometry_Request_Next();

		/* 7：发布位姿给 command_task */
		PubSub_Publish(Topics_Get(TOPIC_ID_FEEDBACK), &pose,
		               pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));

		/* 8：按固定周期阻塞到下一拍 */
		vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_CONTROL_PERIOD_MS));
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 初始化反馈 Topic 并创建控制任务（句柄不对外保存）。
 */
error_code_m ControlTask_Init(void) {
	BaseType_t ok;

	/* 1：反馈 Topic 由生产者 control_task 初始化；仿真复位先 deinit 清理旧锁与订阅表 */
	PubSub_Topic_Deinit(Topics_Get(TOPIC_ID_FEEDBACK));
	if (PubSub_Topic_Init(Topics_Get(TOPIC_ID_FEEDBACK), sizeof(MecanumPose_t)) != PUBSUB_OK) {
		return ERR_FAIL;
	}

	/* 2：以最高应用任务优先级创建控制任务 */
	ok = xTaskCreate(control_task_entry, "control", APP_CONTROL_STACK_WORDS, NULL,
	                 APP_CONTROL_PRIORITY, NULL);

	/* 3：按创建结果返回错误码 */
	return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}

/*!
 * @brief 返回最近一拍速度下发错误码，供上层或仿真观测。
 */
error_code_m ControlTask_Get_Last_Output_Error(void) {
	return s_last_output_err;
}
