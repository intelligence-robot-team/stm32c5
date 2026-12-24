/**
 ******************************************************************************
 * @file    command_task.c
 * @brief   命令任务：事件驱动，收命令、做计数心跳、转换控制命令并回传遥测。
 *
 * 只做通信与控制意图翻译，不写电机：
 *   - BSP 的 FDCAN1 RX 中断把 CanFrame 写入 Can 槽位后调 CommandTask_NotifyFromIsr()；
 *     本任务从 ulTaskNotifyTake() 立即醒来，并用 while(RemoteCmdSource_Pop()) 取完消息；
 *   - 只有 DTO.seq 变化才刷新心跳；超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没变化就
 *     发布一条 MotionCmd_t(STOP)（只发布这一条，不再直接发底盘命令）；
 *   - 每条新消息都转换成统一的 MotionCmd_t 并发布到 g_topic_motion_cmd：
 *       mode 0 / 非法 → MOTION_CMD_STOP
 *       mode 1/2/3   → 对应运动闭环模式
 *       mode 4       → MOTION_CMD_BODY_VELOCITY（车体系速度直通）
 *     seq 变化但指令语义相同会复用原 cmd_id；control_task 用 cmd_id 识别重复下发，
 *     避免每次心跳都重置轨迹/PID；
 *   - 每个 APP_TELEMETRY_PERIOD_MS 读一次 ChassisFeedback_GetLatest() 并调
 *     RemoteFeedback_Send()；实际组帧/发送由通讯层实现。
 *
 * 线程关系：command_task 是 g_topic_motion_cmd 的唯一生产者、遥测快照的唯一消费者；
 * control_task 是唯一消费者和唯一电机输出者。
 ******************************************************************************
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

static TaskHandle_t s_command_task_handle = NULL;

/* 供 BSP 的 FDCAN1 RX 中断调用：只发任务通知，不解析、不分发。
 * （PC 仿真里由 bsp_callbacks.c 的 Bsp_OnHostCanRxFrame 在 Can_PushRxFrame 之后调用。） */
void CommandTask_NotifyFromIsr(void)
{
    if (s_command_task_handle != NULL)
    {
        vTaskNotifyGiveFromISR(s_command_task_handle, NULL);
    }
}

typedef struct
{
    uint32_t       cmd_id;       /* 当前执行意图编号；换语义/重连/超时停车时 +1 */
    RemoteCmdDto_t last_cmd;     /* 最近一条语义已转换的遥控指令 */
    bool           last_cmd_valid;

    uint8_t        last_seq;
    bool           have_seq;
    uint32_t       last_rx_ms;   /* 本地 Time_NowMs 时刻，不是消息字段 */
    bool           connected;
} CommandTaskState_t;

static void command_publish_motion(const MotionCmd_t *cmd)
{
    (void)PubSub_Publish(&g_topic_motion_cmd, cmd,
                         pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);
}

/* 比较两条上位机指令的语义内容；seq 是心跳计数，不参与比较。 */
static bool command_same_payload(const RemoteCmdDto_t *a, const RemoteCmdDto_t *b)
{
    if (a->mode != b->mode)
    {
        return false;
    }
    if (a->mode == (uint8_t)REMOTE_MODE_STOP)
    {
        return true; /* STOP 的 a/b/c 忽略 */
    }
    return (a->a == b->a) && (a->b == b->b) && (a->c == b->c);
}

/* 把 RemoteCmdDto_t 映射为统一的 MotionCmd_t。非法 mode 按安全侧映射为 STOP。 */
static void command_make_motion(const RemoteCmdDto_t *remote, uint32_t cmd_id,
                                MotionCmd_t *cmd)
{
    memset(cmd, 0, sizeof(*cmd));
    cmd->cmd_id = cmd_id;

    switch (remote->mode)
    {
    case REMOTE_MODE_MOVE_TO_POSE:
        cmd->type           = MOTION_CMD_MOVE_TO_POSE;
        cmd->u.pose.x_mm    = (float)remote->a;
        cmd->u.pose.y_mm    = (float)remote->b;
        cmd->u.pose.yaw_deg = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
        break;

    case REMOTE_MODE_HEADING_SPEED:
        cmd->type                  = MOTION_CMD_HEADING_SPEED;
        cmd->u.heading.vx_mm_s     = (float)remote->a;
        cmd->u.heading.vy_mm_s     = (float)remote->b;
        cmd->u.heading.heading_deg = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
        break;

    case REMOTE_MODE_WORLD_VELOCITY:
        cmd->type                     = MOTION_CMD_WORLD_VELOCITY;
        cmd->u.world_velocity.vx_mm_s = (float)remote->a;
        cmd->u.world_velocity.vy_mm_s = (float)remote->b;
        cmd->u.world_velocity.wz_rad_s =
            (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
        break;

    case REMOTE_MODE_BODY_VELOCITY:
        cmd->type                    = MOTION_CMD_BODY_VELOCITY;
        cmd->u.body_velocity.vx_mm_s = (float)remote->a;
        cmd->u.body_velocity.vy_mm_s = (float)remote->b;
        cmd->u.body_velocity.wz_rad_s =
            (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
        break;

    case REMOTE_MODE_STOP:
    default:
        cmd->type = MOTION_CMD_STOP;
        break;
    }
}

/* 断连/启动时的安全停机：只发统一 STOP 命令，由 control_task 通过同一输出接口写零速。 */
static void command_publish_stop(CommandTaskState_t *state)
{
    MotionCmd_t cmd;

    state->cmd_id++;
    memset(&cmd, 0, sizeof(cmd));
    cmd.type   = MOTION_CMD_STOP;
    cmd.cmd_id = state->cmd_id;
    command_publish_motion(&cmd);
    state->last_cmd_valid = false;
}

static void command_handle_remote(CommandTaskState_t *state, const RemoteCmdDto_t *remote)
{
    MotionCmd_t cmd;
    bool        changed;

    changed = !state->last_cmd_valid ||
              !command_same_payload(remote, &state->last_cmd);
    if (changed)
    {
        state->cmd_id++;
    }

    /* 同一意图的每个心跳仍发布同一个 cmd_id 的命令：
     * control_task 会按 cmd_id 去重；若上一次设置因瞬时状态失败而没被接受，
     * 下一次心跳还能重试。 */
    command_make_motion(remote, state->cmd_id, &cmd);
    command_publish_motion(&cmd);

    state->last_cmd       = *remote;
    state->last_cmd_valid = true;
}

static uint32_t command_wait_ms(const CommandTaskState_t *state,
                                uint32_t now_ms, uint32_t next_tx_ms)
{
    uint32_t wait_ms = 1U;
    int32_t  tx_left = (int32_t)(next_tx_ms - now_ms);

    if (tx_left > 0)
    {
        wait_ms = (uint32_t)tx_left;
    }

    if (state->connected)
    {
        uint32_t elapsed   = now_ms - state->last_rx_ms;
        uint32_t hb_left   = (APP_COMMAND_HEARTBEAT_TIMEOUT_MS >= elapsed)
                           ? (APP_COMMAND_HEARTBEAT_TIMEOUT_MS - elapsed + 1U)
                           : 1U;
        if (hb_left < wait_ms)
        {
            wait_ms = hb_left;
        }
    }
    return (wait_ms == 0U) ? 1U : wait_ms;
}

static void command_task_entry(void *arg)
{
    CommandTaskState_t state;
    RemoteCmdDto_t     incoming;
    uint32_t           next_tx_ms;

    (void)arg;
    memset(&state, 0, sizeof(state));
    next_tx_ms = Time_NowMs();

    /* 上电先发一次 STOP，control_task 从默认 STOP 状态开始，收到后仍输出零速。 */
    command_publish_stop(&state);

    for (;;)
    {
        uint32_t now_ms = Time_NowMs();
        uint32_t wait_ms;

        while (RemoteCmdSource_Pop(&incoming))
        {
            if (state.have_seq && (incoming.seq == state.last_seq))
            {
                continue; /* 计数没变：不是新消息，不刷新心跳、不重复转发 */
            }

            state.have_seq   = true;
            state.last_seq   = incoming.seq;
            state.last_rx_ms = now_ms;
            if (!state.connected)
            {
                state.connected      = true;
                state.last_cmd_valid = false; /* 重连后的第一条按新意图处理 */
            }
            command_handle_remote(&state, &incoming);
        }

        now_ms = Time_NowMs();
        if (state.connected &&
            ((uint32_t)(now_ms - state.last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS))
        {
            state.connected = false;
            command_publish_stop(&state);
        }

        if ((int32_t)(now_ms - next_tx_ms) >= 0)
        {
            Chassis_Feedback_t feedback;

            if (ChassisFeedback_GetLatest(&feedback))
            {
                RemoteFeedback_Send(&feedback);
            }
            next_tx_ms += APP_TELEMETRY_PERIOD_MS;
            if ((int32_t)(now_ms - next_tx_ms) >= 0)
            {
                next_tx_ms = now_ms + APP_TELEMETRY_PERIOD_MS;
            }
        }

        wait_ms = command_wait_ms(&state, now_ms, next_tx_ms);
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
    }
}

error_code_t CommandTask_Init(void)
{
    BaseType_t ok;

    ok = xTaskCreate(command_task_entry, "command", APP_COMMAND_STACK_WORDS, NULL,
                     APP_COMMAND_PRIORITY, &s_command_task_handle);
    return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
