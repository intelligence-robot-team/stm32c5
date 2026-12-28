/*!
 * @file    command_task.c
 * @brief   命令任务：事件驱动，收命令、做计数心跳、转换控制命令并回传位姿。
 *
 * 只做通信与控制意图翻译，不写电机：
 *   - FDCAN1 RX 中断把 CanFrame_t 写入 Can 槽位后调 CommandTask_NotifyFromIsr()；
 *     本任务从 ulTaskNotifyTake() 立即醒来，经 g_host_link 的读接口取完原始帧，
 *     交给 COMMON 的上位机协议解析函数得到 HostProtocol_Command_t，再转换为 MotionCmd_t；
 *   - 只有帧内 seq 变化才刷新心跳；超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没变化就
 *     发布一条 MotionCmd_t(STOP)；
 *   - 解析出的 MotionCmd_t 与上一条已发布命令不同时才发布：
 *       mode 0 / 非法 → MOTION_CMD_STOP
 *       mode 1/2/3   → 对应运动闭环模式
 *       mode 4       → MOTION_CMD_BODY_VELOCITY（车体系速度直通）
 *     同一指令的周期心跳不重复发布，control_task 收到一条就执行一次；
 *   - 每个 APP_TELEMETRY_PERIOD_MS 从 PubSub 取最新 MecanumPose_t 位姿，
 *     交给 COMMON 的上位机协议组帧函数生成反馈帧，再 HostLink_Write 给上位机。
 *
 * 线程关系：command_task 是统一控制命令 Topic 的唯一生产者、位姿反馈 Topic 的唯一
 * 消费者；control_task 是命令唯一消费者、位姿唯一生产者，也是唯一电机输出者。
 */

#include "command_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "motion_cmd.h"
#include "topics.h"
#include "pubsub.h"
#include "host_link.h"
#include "host_protocol.h"
#include "device_handles.h"
#include <stdbool.h>
#include <string.h>

/*================================================= 内部静态变量 =================================================*/
static TaskHandle_t s_command_task_handle = NULL; /*!< 命令任务句柄，用于中断侧唤醒。 */

/* command_task 自己的位姿反馈订阅者与队列存储（任务入口注册进 g_feedback_topic）。 */
static PubSubSubscriber_t s_feedback_sub;                         /*!< 位姿反馈订阅者。 */
static _Alignas(8) uint8_t s_feedback_buf[sizeof(MecanumPose_t)]; /*!< 订阅者队列存储区。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 把 COMMON 解析出的协议命令转换为 APP 统一控制命令消息。
 */
static void command_convert_remote(const HostProtocol_Command_t *remote, MotionCmd_t *cmd) {
	memset(cmd, 0, sizeof(*cmd));

	/* 1：按协议命令类型填充 APP 消息 */
	switch (remote->type) {
	case HOST_PROTOCOL_COMMAND_MOVE_TO_POSE:
		cmd->type = MOTION_CMD_MOVE_TO_POSE;
		cmd->u.pose = remote->u.pose;
		break;

	case HOST_PROTOCOL_COMMAND_HEADING_SPEED:
		cmd->type = MOTION_CMD_HEADING_SPEED;
		cmd->u.heading = remote->u.heading;
		break;

	case HOST_PROTOCOL_COMMAND_WORLD_VELOCITY:
		cmd->type = MOTION_CMD_WORLD_VELOCITY;
		cmd->u.world_velocity = remote->u.world_velocity;
		break;

	case HOST_PROTOCOL_COMMAND_BODY_VELOCITY:
		cmd->type = MOTION_CMD_BODY_VELOCITY;
		cmd->u.body_velocity = remote->u.body_velocity;
		break;

	case HOST_PROTOCOL_COMMAND_STOP:
	default:
		cmd->type = MOTION_CMD_STOP;
		break;
	}
}

/*!
 * @brief 把 control_task 传出的位姿按暂定上行帧格式写回上位机。
 */
static void command_send_feedback(const MecanumPose_t *pose) {
	CanFrame_t frame;

	/* 1：把位姿装配成协议帧 */
	if (HostProtocol_Build_Feedback(pose, &frame) != ERR_NONE) {
		return;
	}

	/* 2：通过 g_host_link 的写接口回传 */
	HostLink_Write(g_host_link, &frame);
}

/*!
 * @brief 命令任务主循环：取帧解析、判心跳超时、周期回传位姿，再阻塞等待通知。
 */
static void command_task_entry(void *arg) {
	uint32_t last_tx_ms = Time_Now_Ms();
	uint32_t last_rx_ms = 0U;
	uint8_t last_seq = 0U;
	bool have_seq = false;
	bool connected = false;
	MotionCmd_t last_cmd = {.type = MOTION_CMD_STOP};

	(void)arg;

	/* 1：注册位姿反馈订阅者；失败则删除本任务 */
	if (PubSub_Subscribe(Topics_Get(TOPIC_ID_FEEDBACK), &s_feedback_sub, 1U, PUBSUB_LATEST,
	                     s_feedback_buf, sizeof(s_feedback_buf)) != PUBSUB_OK) {
		vTaskDelete(NULL);
		return;
	}

	/* 2：上电先发一次 STOP，control_task 从默认 STOP 状态开始，收到后仍输出零速 */
	PubSub_Publish(Topics_Get(TOPIC_ID_MOTION_CMD), &last_cmd,
	               pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));

	for (;;) {
		uint32_t now_ms = Time_Now_Ms();
		CanFrame_t frame;

		/* 3：取空链路里的所有帧；seq 未变的重复帧不刷新心跳、不重复转发 */
		while (HostLink_Read(g_host_link, &frame) == ERR_NONE) {
			HostProtocol_Command_t remote_cmd;
			MotionCmd_t cmd;
			uint8_t seq;

			if (HostProtocol_Parse_Command(&frame, &remote_cmd, &seq) != ERR_NONE) {
				continue;
			}
			command_convert_remote(&remote_cmd, &cmd);
			if (have_seq && (seq == last_seq)) {
				continue;
			}

			have_seq = true;
			connected = true;
			last_seq = seq;
			last_rx_ms = now_ms;

			/* 4：只有指令内容变化才发布，避免心跳重复触发轨迹/PID 重置 */
			if (memcmp(&cmd, &last_cmd, sizeof(cmd)) != 0) {
				PubSub_Publish(Topics_Get(TOPIC_ID_MOTION_CMD), &cmd,
				               pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));
				last_cmd = cmd;
			}
		}

		/* 5：连接状态下超过心跳超时未收到新消息，判定断连并发布 STOP */
		now_ms = Time_Now_Ms();
		if (connected && ((uint32_t)(now_ms - last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS)) {
			connected = false;
			last_cmd = (MotionCmd_t){.type = MOTION_CMD_STOP};
			PubSub_Publish(Topics_Get(TOPIC_ID_MOTION_CMD), &last_cmd,
			               pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS));
		}

		/* 6：到达遥测周期时，有有效位姿就回传一次 */
		if ((uint32_t)(now_ms - last_tx_ms) >= APP_TELEMETRY_PERIOD_MS) {
			MecanumPose_t pose;

			if (PubSub_Receive(&s_feedback_sub, &pose, 0U) == PUBSUB_OK) {
				command_send_feedback(&pose);
			}
			last_tx_ms = now_ms;
		}

		/* 7：按遥测周期阻塞等待 RX 通知 */
		ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_TELEMETRY_PERIOD_MS));
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 供 BSP 的 FDCAN1 RX 中断调用：只发任务通知，不解析、不分发。
 */
void CommandTask_NotifyFromIsr(void) {
	/* 1：任务句柄就绪后才发送通知 */
	if (s_command_task_handle != NULL) {
		vTaskNotifyGiveFromISR(s_command_task_handle, NULL);
	}
}

/*!
 * @brief 校验 g_host_link、初始化命令 Topic 并创建命令任务。
 */
error_code_m CommandTask_Init(void) {
	BaseType_t ok;

	/* 1：检查 BSP 已填入的上位机链路句柄 */
	if (g_host_link == NULL) {
		return ERR_PARAM;
	}

	/* 2：命令 Topic 由生产者 command_task 在 Init 中初始化；仿真复位先 deinit 清理旧锁与
	 *    订阅表（Subscriber 的 queue），任务入口再重新 Subscribe */
	PubSub_Topic_Deinit(Topics_Get(TOPIC_ID_MOTION_CMD));
	if (PubSub_Topic_Init(Topics_Get(TOPIC_ID_MOTION_CMD), sizeof(MotionCmd_t)) != PUBSUB_OK) {
		return ERR_FAIL;
	}

	/* 3：创建任务并登记 RX 通知回调 */
	ok = xTaskCreate(command_task_entry, "command", APP_COMMAND_STACK_WORDS, NULL,
	                 APP_COMMAND_PRIORITY, &s_command_task_handle);
	if (ok != pdPASS) {
		return ERR_FAIL;
	}
	g_host_rx_notify = CommandTask_NotifyFromIsr;
	return ERR_NONE;
}
