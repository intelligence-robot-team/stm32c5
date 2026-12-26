/*!
 * @file    command_task.c
 * @brief   命令任务：事件驱动，收命令、做计数心跳、转换控制命令并回传遥测。
 *
 * 只做通信与控制意图翻译，不写电机：
 *   - BSP 的 FDCAN1 RX 中断把 CanFrame_t 写入 CAN 槽位后调 CommandTask_Notify_From_Isr()；
 *     本任务从 ulTaskNotifyTake() 立即醒来，并用 while(RemoteCmdSource_Pop()) 取完消息；
 *   - 只有 DTO.seq 变化才刷新心跳；超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没变化就
 *     发布一条 STOP 类型的统一控制命令（只发布这一条，不再直接发底盘命令）；
 *   - 每条新消息都转换成统一的 MotionCmd_t 并通过 Topics_Publish_Motion_Cmd() 发布：
 *       mode 0 / 非法 → MOTION_CMD_STOP
 *       mode 1/2/3   → 对应运动闭环模式
 *       mode 4       → MOTION_CMD_BODY_VELOCITY（车体系速度直通）
 *     seq 变化但指令语义相同会复用原 cmd_id；control_task 用 cmd_id 识别重复下发，
 *     避免每次心跳都重置轨迹/PID；
 *   - 每个 APP_TELEMETRY_PERIOD_MS 读一次 ChassisFeedback_Get_Latest() 并调
 *     RemoteFeedback_Send()；实际组帧/发送由通讯层实现。
 *
 * 线程关系：command_task 是统一控制命令 Topic 的唯一生产者、遥测快照的唯一消费者；
 * control_task 是唯一消费者和唯一电机输出者。
 */

#include "command_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "remote_cmd.h"
#include "motion_cmd.h"
#include "chassis_feedback.h"
#include "topics.h"
#include "pubsub.h"
#include <stdbool.h>
#include <string.h>

/*================================================= 类型定义 =================================================*/
/*!
 * @brief 命令任务的运行期状态：意图编号、上次指令缓存与心跳连接信息。
 */
typedef struct {
	uint32_t cmd_id; /*!< 当前执行意图编号；换语义/重连/超时停车时 +1。 */
	RemoteCmdDto_t last_cmd; /*!< 最近一条语义已转换的遥控指令。 */
	bool last_cmd_valid;     /*!< last_cmd 是否有效。 */
	uint8_t last_seq;        /*!< 最近一条已处理消息的心跳计数。 */
	bool have_seq;           /*!< 是否已收到过任何一条消息。 */
	uint32_t last_rx_ms; /*!< 最近一次收到新消息的本地 Time_Now_Ms 时刻，不是消息字段。 */
	bool connected; /*!< 心跳是否处于连接状态。 */
} CommandTaskState_t;

/*================================================= 内部静态变量 =================================================*/
static TaskHandle_t s_command_task_handle = NULL; /*!< 命令任务句柄，用于中断侧唤醒。 */

/*================================================= 静态内部函数 =================================================*/
/*!
 * @brief 带超时地发布一条统一控制命令，不关心发布结果明细。
 */
static void command_publish_motion(const MotionCmd_t *cmd) {
	/* 1：只在有限时间内等待发布锁，广播本身零等待；失败由下一次心跳重试 */
	(void)Topics_Publish_Motion_Cmd(cmd, pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);
}

/*!
 * @brief 比较两条上位机指令的语义内容；seq 是心跳计数，不参与比较。
 */
static bool command_same_payload(const RemoteCmdDto_t *a, const RemoteCmdDto_t *b) {
	/* 1：模式不同即语义不同 */
	if (a->mode != b->mode) {
		return false;
	}

	/* 2：STOP 的 a/b/c 忽略，同模式即视为相同 */
	if (a->mode == (uint8_t)REMOTE_MODE_STOP) {
		return true;
	}

	/* 3：其余模式逐字段比较 a/b/c */
	return (a->a == b->a) && (a->b == b->b) && (a->c == b->c);
}

/*!
 * @brief 把上位机遥控指令映射为统一的控制命令；非法 mode 按安全侧映射为 STOP。
 */
static void command_make_motion(const RemoteCmdDto_t *remote, uint32_t cmd_id, MotionCmd_t *cmd) {
	/* 1：清零命令并填入意图编号 */
	memset(cmd, 0, sizeof(*cmd));
	cmd->cmd_id = cmd_id;

	/* 2：按遥控模式映射类型与参数 */
	switch (remote->mode) {
	case REMOTE_MODE_MOVE_TO_POSE:
		cmd->type = MOTION_CMD_MOVE_TO_POSE;
		cmd->u.pose.x_mm = (float)remote->a;
		cmd->u.pose.y_mm = (float)remote->b;
		cmd->u.pose.yaw_deg = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
		break;

	case REMOTE_MODE_HEADING_SPEED:
		cmd->type = MOTION_CMD_HEADING_SPEED;
		cmd->u.heading.vx_mm_s = (float)remote->a;
		cmd->u.heading.vy_mm_s = (float)remote->b;
		cmd->u.heading.heading_deg = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
		break;

	case REMOTE_MODE_WORLD_VELOCITY:
		cmd->type = MOTION_CMD_WORLD_VELOCITY;
		cmd->u.world_velocity.vx_mm_s = (float)remote->a;
		cmd->u.world_velocity.vy_mm_s = (float)remote->b;
		cmd->u.world_velocity.wz_rad_s = (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case REMOTE_MODE_BODY_VELOCITY:
		cmd->type = MOTION_CMD_BODY_VELOCITY;
		cmd->u.body_velocity.vx_mm_s = (float)remote->a;
		cmd->u.body_velocity.vy_mm_s = (float)remote->b;
		cmd->u.body_velocity.wz_rad_s = (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
		break;

	case REMOTE_MODE_STOP:
	default:
		cmd->type = MOTION_CMD_STOP;
		break;
	}
}

/*!
 * @brief 断连/启动时的安全停机：只发统一 STOP 命令，由 control_task 通过同一输出接口写零速。
 */
static void command_publish_stop(CommandTaskState_t *state) {
	MotionCmd_t cmd;

	/* 1：换一次执行意图 */
	state->cmd_id++;

	/* 2：组一条 STOP 命令并发布 */
	memset(&cmd, 0, sizeof(cmd));
	cmd.type = MOTION_CMD_STOP;
	cmd.cmd_id = state->cmd_id;
	command_publish_motion(&cmd);

	/* 3：上次的指令缓存失效，下一条消息按新意图处理 */
	state->last_cmd_valid = false;
}

/*!
 * @brief 处理一条新收到的遥控指令：判断语义是否变化、生成并发布统一控制命令。
 */
static void command_handle_remote(CommandTaskState_t *state, const RemoteCmdDto_t *remote) {
	MotionCmd_t cmd;
	bool changed;

	/* 1：没有缓存或语义不同时，换一次执行意图 */
	changed = !state->last_cmd_valid || !command_same_payload(remote, &state->last_cmd);
	if (changed) {
		state->cmd_id++;
	}

	/* 2：同一意图的每个心跳仍发布同一个 cmd_id 的命令：
	 * control_task 会按 cmd_id 去重；若上一次设置因瞬时状态失败而没被接受，
	 * 下一次心跳还能重试。 */
	command_make_motion(remote, state->cmd_id, &cmd);
	command_publish_motion(&cmd);

	/* 3：记录本条指令，作为后续语义比较的基准 */
	state->last_cmd = *remote;
	state->last_cmd_valid = true;
}

/*!
 * @brief 计算本轮最长阻塞时间：取“距下一次遥测回传”与“距心跳超时”的较小值。
 */
static uint32_t command_wait_ms(const CommandTaskState_t *state, uint32_t now_ms,
                                uint32_t next_tx_ms) {
	uint32_t wait_ms = 1U;
	int32_t tx_left = (int32_t)(next_tx_ms - now_ms);

	/* 1：以距下一次遥测回传的剩余时间为基准 */
	if (tx_left > 0) {
		wait_ms = (uint32_t)tx_left;
	}

	/* 2：已连接时再与心跳剩余时间取较小值，保证超时后能及时停车 */
	if (state->connected) {
		uint32_t elapsed = now_ms - state->last_rx_ms;
		uint32_t hb_left = (APP_COMMAND_HEARTBEAT_TIMEOUT_MS >= elapsed)
		                       ? (APP_COMMAND_HEARTBEAT_TIMEOUT_MS - elapsed + 1U)
		                       : 1U;
		if (hb_left < wait_ms) {
			wait_ms = hb_left;
		}
	}

	/* 3：兜底至少等待 1 ms */
	return (wait_ms == 0U) ? 1U : wait_ms;
}

/*!
 * @brief 命令任务主循环：取空遥控消息、判心跳超时、周期回传遥测，再阻塞等待通知。
 */
static void command_task_entry(void *arg) {
	CommandTaskState_t state;
	RemoteCmdDto_t incoming;
	uint32_t next_tx_ms;

	/* 1：清零状态，并以当前时刻作为遥测回传的起点 */
	(void)arg;
	memset(&state, 0, sizeof(state));
	next_tx_ms = Time_Now_Ms();

	/* 2：上电先发一次 STOP，control_task 从默认 STOP 状态开始，收到后仍输出零速 */
	command_publish_stop(&state);

	for (;;) {
		uint32_t now_ms = Time_Now_Ms();
		uint32_t wait_ms;

		/* 3：取空环形缓冲区；seq 未变的重复消息不刷新心跳、不重复转发 */
		while (RemoteCmdSource_Pop(&incoming)) {
			if (state.have_seq && (incoming.seq == state.last_seq)) {
				continue; /* 计数没变：不是新消息 */
			}

			state.have_seq = true;
			state.last_seq = incoming.seq;
			state.last_rx_ms = now_ms;
			if (!state.connected) {
				state.connected = true;
				state.last_cmd_valid = false; /* 重连后的第一条按新意图处理 */
			}
			command_handle_remote(&state, &incoming);
		}

		/* 4：连接状态下超过心跳超时未收到新消息，判定断连并发布 STOP */
		now_ms = Time_Now_Ms();
		if (state.connected &&
		    ((uint32_t)(now_ms - state.last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS)) {
			state.connected = false;
			command_publish_stop(&state);
		}

		/* 5：到达遥测周期时，有有效快照就回传一次；落后太多则把下一拍拉回当前时刻 */
		if ((int32_t)(now_ms - next_tx_ms) >= 0) {
			Chassis_Feedback_t feedback;

			if (ChassisFeedback_Get_Latest(&feedback)) {
				RemoteFeedback_Send(&feedback);
			}
			next_tx_ms += APP_TELEMETRY_PERIOD_MS;
			if ((int32_t)(now_ms - next_tx_ms) >= 0) {
				next_tx_ms = now_ms + APP_TELEMETRY_PERIOD_MS;
			}
		}

		/* 6：按最小剩余时间阻塞等待 RX 通知或超时 */
		wait_ms = command_wait_ms(&state, now_ms, next_tx_ms);
		(void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
	}
}

/*================================================= 对外接口实现 =================================================*/
/*!
 * @brief 供 BSP 的 FDCAN1 RX 中断调用：只发任务通知，不解析、不分发。
 *        （PC 仿真里由 bsp_callbacks.c 的 Bsp_OnHostCanRxFrame 在 Can_Push_Rx_Frame 之后调用。）
 */
void CommandTask_Notify_From_Isr(void) {
	/* 1：任务句柄就绪后才发送通知 */
	if (s_command_task_handle != NULL) {
		vTaskNotifyGiveFromISR(s_command_task_handle, NULL);
	}
}

/*!
 * @brief 创建命令任务，并把句柄保存给中断侧唤醒使用。
 */
error_code_m CommandTask_Init(void) {
	BaseType_t ok;

	/* 1：以普通优先级创建命令任务 */
	ok = xTaskCreate(command_task_entry, "command", APP_COMMAND_STACK_WORDS, NULL,
	                 APP_COMMAND_PRIORITY, &s_command_task_handle);

	/* 2：按创建结果返回错误码 */
	return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
