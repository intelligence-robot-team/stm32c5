/*!
 * @file    command_task.c
 * @brief   命令任务：事件驱动，收命令、做计数心跳、转换控制命令并回传位姿。
 *
 * 只做通信与控制意图翻译，不写电机：
 *   - FDCAN1 RX 中断把 CanFrame_t 写入 Can 槽位后调 CommandTask_NotifyFromIsr()；
 *     本任务从 ulTaskNotifyTake() 立即醒来，直接 while (HostLink_Read(...)) 取完原始帧，
 *     按上位机协议直接解析并填充 MotionCmd_t；
 *   - 只有帧内 seq 变化才刷新心跳；超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没变化就
 *     发布一条 MotionCmd_t(STOP)；
 *   - 解析出的 MotionCmd_t 与上一条已发布命令不同时才发布：
 *       mode 0 / 非法 → MOTION_CMD_STOP
 *       mode 1/2/3   → 对应运动闭环模式
 *       mode 4       → MOTION_CMD_BODY_VELOCITY（车体系速度直通）
 *     同一指令的周期心跳不重复发布，control_task 收到一条就执行一次；
 *   - 每个 APP_TELEMETRY_PERIOD_MS 从 PubSub 取最新 MecanumPose_t 位姿，
 *     按暂定上行帧格式直接 HostLink_Write 给上位机。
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
#include "device_handles.h"
#include <stdbool.h>
#include <string.h>

/*================================================= 宏定义 =================================================*/
/* 上行反馈帧（暂定，Q-4 物理协议确定后可调整）：标准帧 ID 0x101，8 字节小端：
 *   [0..1] x_mm (int16)   [2..3] y_mm (int16)
 *   [4..5] yaw (0.01°, int16)   [6..7] 保留 0 */
#define COMMAND_FEEDBACK_CAN_ID (0x101U)          /*!< 上行反馈帧的 CAN ID。 */
#define COMMAND_FEEDBACK_YAW_LSB_PER_DEG (100.0f) /*!< 上行帧 yaw 的比例系数，0.01°/LSB。 */

/* 上位机下行帧（暂定，Q-1 / Q-4 物理协议确定后可调整）：8 字节小端
 *   [0] mode  [1] seq  [2..3] A  [4..5] B  [6..7] C
 * 直接解析成统一 MotionCmd_t；seq 单独返回，只用于通信心跳计数。
 * 非法 mode 按安全侧映射为 STOP。整个结构体先清零，便于按内容比较。 */
#define COMMAND_REMOTE_YAW_DEG_PER_LSB (0.1f)    /*!< mode 1/2 的 C：0.1°/LSB。 */
#define COMMAND_REMOTE_WZ_RAD_S_PER_LSB (0.001f) /*!< mode 3/4 的 C：0.001 rad/s/LSB。 */

#define COMMAND_REMOTE_FRAME_LEN (8U)   /*!< 下行帧最小长度，单位 byte。 */
#define COMMAND_FEEDBACK_FRAME_LEN (8U) /*!< 上行帧长度，单位 byte。 */
#define COMMAND_I16_MAX (32767.0f)      /*!< int16 上限，用于量化钳位。 */
#define COMMAND_I16_MIN (-32768.0f)     /*!< int16 下限，用于量化钳位。 */

/*================================================= 类型定义 =================================================*/

/*================================================= 内部静态变量 =================================================*/
static TaskHandle_t s_command_task_handle = NULL; /*!< 命令任务句柄，用于中断侧唤醒。 */
static HostLink_t *s_host_link = NULL;            /*!< BSP 注入的上位机链路。 */

/* command_task 自己的位姿反馈订阅者与队列存储（任务入口注册进 g_feedback_topic）。 */
static PubSubSubscriber_t s_feedback_sub;                         /*!< 位姿反馈订阅者。 */
static _Alignas(8) uint8_t s_feedback_buf[sizeof(MecanumPose_t)]; /*!< 订阅者队列存储区。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 把上位机下行帧解析成统一控制命令，并单独返回心跳计数 seq。
 */
static bool command_parse_remote_frame(const CanFrame_t *frame, MotionCmd_t *cmd, uint8_t *seq) {
	uint8_t mode;
	int16_t a;
	int16_t b;
	int16_t c;

	/* 1：判空并检查帧长 */
	if ((frame == NULL) || (cmd == NULL) || (seq == NULL) ||
	    (frame->len < COMMAND_REMOTE_FRAME_LEN)) {
		return false;
	}

	/* 2：按小端拆出 mode、seq 与三个 int16 参数 */
	mode = frame->data[0];
	*seq = frame->data[1];
	a = (int16_t)((uint16_t)frame->data[2] | ((uint16_t)frame->data[3] << 8));
	b = (int16_t)((uint16_t)frame->data[4] | ((uint16_t)frame->data[5] << 8));
	c = (int16_t)((uint16_t)frame->data[6] | ((uint16_t)frame->data[7] << 8));

	/* 3：先整体清零，再按 mode 填充；非法 mode 按安全侧映射为 STOP */
	memset(cmd, 0, sizeof(*cmd));
	switch (mode) {
	case 1U:
		cmd->type = MOTION_CMD_MOVE_TO_POSE;
		cmd->u.pose.x_mm = (float)a;
		cmd->u.pose.y_mm = (float)b;
		cmd->u.pose.yaw_deg = (float)c * COMMAND_REMOTE_YAW_DEG_PER_LSB;
		break;

	case 2U:
		cmd->type = MOTION_CMD_HEADING_SPEED;
		cmd->u.heading.vx_mm_s = (float)a;
		cmd->u.heading.vy_mm_s = (float)b;
		cmd->u.heading.heading_deg = (float)c * COMMAND_REMOTE_YAW_DEG_PER_LSB;
		break;

	case 3U:
		cmd->type = MOTION_CMD_WORLD_VELOCITY;
		cmd->u.world_velocity.vx_mm_s = (float)a;
		cmd->u.world_velocity.vy_mm_s = (float)b;
		cmd->u.world_velocity.wz_rad_s = (float)c * COMMAND_REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case 4U:
		cmd->type = MOTION_CMD_BODY_VELOCITY;
		cmd->u.body_velocity.vx_mm_s = (float)a;
		cmd->u.body_velocity.vy_mm_s = (float)b;
		cmd->u.body_velocity.wz_rad_s = (float)c * COMMAND_REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case 0U:
	default:
		cmd->type = MOTION_CMD_STOP;
		break;
	}
	return true;
}

/*!
 * @brief 把浮点值四舍五入并钳位到 int16 范围。
 */
static int16_t command_quantize_i16(float value) {
	/* 1：先钳位到 int16 可表示范围 */
	if (value > COMMAND_I16_MAX) {
		value = COMMAND_I16_MAX;
	} else if (value < COMMAND_I16_MIN) {
		value = COMMAND_I16_MIN;
	}

	/* 2：按四舍五入取整 */
	return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

/*!
 * @brief 把 control_task 传出的位姿按暂定上行帧格式写回上位机。
 */
static void command_send_feedback(HostLink_t *link, const MecanumPose_t *pose) {
	CanFrame_t frame;
	int16_t x_mm;
	int16_t y_mm;
	int16_t yaw;

	/* 1：判空 */
	if ((link == NULL) || (pose == NULL)) {
		return;
	}

	/* 2：用量化后的 int16 表示 x/y/yaw */
	x_mm = command_quantize_i16(pose->x_mm);
	y_mm = command_quantize_i16(pose->y_mm);
	yaw = command_quantize_i16(pose->yaw_deg * COMMAND_FEEDBACK_YAW_LSB_PER_DEG);

	/* 3：按小端装配 8 字节帧 */
	frame.id = COMMAND_FEEDBACK_CAN_ID;
	frame.extended = 0U;
	frame.len = COMMAND_FEEDBACK_FRAME_LEN;
	memset(frame.data, 0, sizeof(frame.data));
	frame.data[0] = (uint8_t)((uint16_t)x_mm & 0xFFU);
	frame.data[1] = (uint8_t)(((uint16_t)x_mm >> 8) & 0xFFU);
	frame.data[2] = (uint8_t)((uint16_t)y_mm & 0xFFU);
	frame.data[3] = (uint8_t)(((uint16_t)y_mm >> 8) & 0xFFU);
	frame.data[4] = (uint8_t)((uint16_t)yaw & 0xFFU);
	frame.data[5] = (uint8_t)(((uint16_t)yaw >> 8) & 0xFFU);
	HostLink_Write(link, &frame);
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
	if (PubSub_Subscribe(&g_feedback_topic, &s_feedback_sub, 1U, PUBSUB_LATEST, s_feedback_buf,
	                     sizeof(s_feedback_buf)) != PUBSUB_OK) {
		vTaskDelete(NULL);
		return;
	}

	/* 2：上电先发一次 STOP，control_task 从默认 STOP 状态开始，收到后仍输出零速 */
	PubSub_Publish(&g_motion_topic, &last_cmd, pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);

	for (;;) {
		uint32_t now_ms = Time_Now_Ms();
		CanFrame_t frame;

		/* 3：取空链路里的所有帧；seq 未变的重复帧不刷新心跳、不重复转发 */
		while (HostLink_Read(s_host_link, &frame) == ERR_NONE) {
			MotionCmd_t cmd;
			uint8_t seq;

			if (!command_parse_remote_frame(&frame, &cmd, &seq)) {
				continue;
			}
			if (have_seq && (seq == last_seq)) {
				continue;
			}

			have_seq = true;
			connected = true;
			last_seq = seq;
			last_rx_ms = now_ms;

			/* 4：只有指令内容变化才发布，避免心跳重复触发轨迹/PID 重置 */
			if (memcmp(&cmd, &last_cmd, sizeof(cmd)) != 0) {
				PubSub_Publish(&g_motion_topic, &cmd, pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS),
				               NULL);
				last_cmd = cmd;
			}
		}

		/* 5：连接状态下超过心跳超时未收到新消息，判定断连并发布 STOP */
		now_ms = Time_Now_Ms();
		if (connected && ((uint32_t)(now_ms - last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS)) {
			connected = false;
			last_cmd = (MotionCmd_t){.type = MOTION_CMD_STOP};
			PubSub_Publish(&g_motion_topic, &last_cmd, pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS),
			               NULL);
		}

		/* 6：到达遥测周期时，有有效位姿就回传一次 */
		if ((uint32_t)(now_ms - last_tx_ms) >= APP_TELEMETRY_PERIOD_MS) {
			MecanumPose_t pose;

			if (PubSub_Receive(&s_feedback_sub, &pose, 0U) == PUBSUB_OK) {
				command_send_feedback(s_host_link, &pose);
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
 * @brief 校验链路、初始化命令 Topic 并创建命令任务。
 */
error_code_m CommandTask_Init(HostLink_t *host) {
	BaseType_t ok;

	/* 1：检查链路句柄 */
	if (host == NULL) {
		return ERR_PARAM;
	}
	s_host_link = host;

	/* 2：命令 Topic 由生产者 command_task 在 Init 中初始化；仿真复位先 deinit 清理旧锁与
	 *    订阅表（Subscriber 的 queue），任务入口再重新 Subscribe */
	PubSub_Topic_Deinit(&g_motion_topic);
	if (PubSub_Topic_Init(&g_motion_topic, sizeof(MotionCmd_t)) != PUBSUB_OK) {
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
