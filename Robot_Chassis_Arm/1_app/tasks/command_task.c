/**
 ******************************************************************************
 * @file    command_task.c
 * @brief   命令任务：从遥控环形缓冲区读取 DTO，转换并发布到运动/底盘 Topic。
 *
 * 心跳只用 DTO.seq 计数，不用消息时间戳：
 *   - 树莓派每发一条消息都把 seq 加一；
 *   - command_task 只有看到 seq 变化才刷新本地 last_rx_ms；
 *   - 本地时间超过 APP_COMMAND_HEARTBEAT_TIMEOUT_MS 没有变化 → 判定断连；
 *   - 断连时同时发布 MotionCmd_t(STOP) 和零速 ChassisCmd_t，且只依赖后续的新 seq 消息恢复。
 *
 * 模式分发：
 *   mode 0      → MotionCmd STOP + 零速 ChassisCmd；
 *   mode 1/2/3  → MotionCmd（位姿闭环 / 航向速度 / 世界系速度）；
 *   mode 4      → ChassisCmd BODY（车体系速度直通）；
 *   其他 mode   → 按安全侧处理，发布两路停止。
 *
 * 转换用的 cmd_id 只在“新指令”或重新使能时递增；seq 每帧递增不能直接作为 cmd_id，
 * 否则同一状态型运动指令的每次重复下发都会重置轨迹/PID。
 ******************************************************************************
 */

#include "command_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "time_service.h"
#include "remote_cmd.h"
#include "motion_cmd.h"
#include "chassis_cmd.h"
#include "topics.h"
#include "pubsub.h"
#include <stdbool.h>
#include <string.h>

typedef struct
{
    uint32_t       motion_cmd_id; /* 最近一次发给 motion_control_task 的 cmd_id */
    RemoteCmdDto_t last_cmd;      /* 最近一次已分发的上位机指令（不看 seq） */
    bool           last_cmd_valid;

    bool           pending_body;      /* motion → BODY 切换时，等一拍再发直通速度 */
    bool           pending_body_ready; /* 至少经过一个任务周期，可以发布 pending */
    ChassisCmd_t   pending_body_cmd;

    uint8_t        last_seq;
    bool           have_seq;
    uint32_t       last_rx_ms; /* 本地 Time_NowMs 时刻，不是消息字段 */
    bool           connected;
} CommandTaskState_t;

static void command_publish_motion(const MotionCmd_t *cmd)
{
    (void)PubSub_Publish(&g_topic_motion_cmd, cmd,
                         pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);
}

static void command_publish_chassis(const ChassisCmd_t *cmd)
{
    (void)PubSub_Publish(&g_topic_chassis_cmd, cmd,
                         pdMS_TO_TICKS(APP_PUBLISH_LOCK_WAIT_MS), NULL);
}

static void command_publish_zero_chassis(void)
{
    ChassisCmd_t cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.mode = CHASSIS_MODE_BODY;
    command_publish_chassis(&cmd);
}

static void command_publish_motion_stop(uint32_t cmd_id)
{
    MotionCmd_t cmd;

    memset(&cmd, 0, sizeof(cmd));
    cmd.type   = MOTION_CMD_STOP;
    cmd.cmd_id = cmd_id;
    command_publish_motion(&cmd);
}

/* 两路直停：MotionCmd STOP 负责复位闭环，零速 ChassisCmd 同时覆盖底盘直通/旧缓存。 */
static void command_send_stop(CommandTaskState_t *state)
{
    state->motion_cmd_id++;
    command_publish_motion_stop(state->motion_cmd_id);
    command_publish_zero_chassis();

    state->pending_body       = false;
    state->pending_body_ready = false;
    state->last_cmd_valid     = false;
}

static bool command_is_motion_mode(uint8_t mode)
{
    return (mode >= (uint8_t)REMOTE_MODE_MOVE_TO_POSE) &&
           (mode <= (uint8_t)REMOTE_MODE_WORLD_VELOCITY);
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

static void command_make_motion(const RemoteCmdDto_t *remote, uint32_t cmd_id,
                                MotionCmd_t *cmd)
{
    memset(cmd, 0, sizeof(*cmd));
    cmd->cmd_id = cmd_id;

    switch (remote->mode)
    {
    case REMOTE_MODE_MOVE_TO_POSE:
        cmd->type               = MOTION_CMD_MOVE_TO_POSE;
        cmd->u.pose.x_mm        = (float)remote->a;
        cmd->u.pose.y_mm        = (float)remote->b;
        cmd->u.pose.yaw_deg     = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
        break;

    case REMOTE_MODE_HEADING_SPEED:
        cmd->type                    = MOTION_CMD_HEADING_SPEED;
        cmd->u.heading.vx_mm_s       = (float)remote->a;
        cmd->u.heading.vy_mm_s       = (float)remote->b;
        cmd->u.heading.heading_deg   = (float)remote->c * REMOTE_YAW_DEG_PER_LSB;
        break;

    case REMOTE_MODE_WORLD_VELOCITY:
        cmd->type                     = MOTION_CMD_WORLD_VELOCITY;
        cmd->u.world_velocity.vx_mm_s = (float)remote->a;
        cmd->u.world_velocity.vy_mm_s = (float)remote->b;
        cmd->u.world_velocity.wz_rad_s =
            (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
        break;

    default:
        break;
    }
}

static void command_make_body(const RemoteCmdDto_t *remote, ChassisCmd_t *cmd)
{
    memset(cmd, 0, sizeof(*cmd));
    cmd->mode              = CHASSIS_MODE_BODY;
    cmd->u.body.vx_mm_s    = (int32_t)remote->a;
    cmd->u.body.vy_mm_s    = (int32_t)remote->b;
    cmd->u.body.wz_rad_s   = (float)remote->c * REMOTE_WZ_RAD_S_PER_LSB;
}

/* 按一条新的（或重发的）遥控消息完成路由。seq 变化但语义相同会保留 motion_cmd_id，
 * 让 motion_control_task 把它识别为同一意图，避免每次重发都重置状态。 */
static void command_route(CommandTaskState_t *state, const RemoteCmdDto_t *remote)
{
    bool    changed   = !state->last_cmd_valid ||
                        !command_same_payload(remote, &state->last_cmd);
    uint8_t prev_mode = state->last_cmd_valid ? state->last_cmd.mode : 0xFFU;

    if (command_is_motion_mode(remote->mode))
    {
        MotionCmd_t cmd;

        state->pending_body       = false;
        state->pending_body_ready = false;

        if (changed)
        {
            state->motion_cmd_id++;
            if (state->last_cmd_valid && (prev_mode == REMOTE_MODE_BODY_VELOCITY))
            {
                /* 离开直通模式：先清零底盘，再让运动任务接管输出。 */
                command_publish_zero_chassis();
            }
        }

        command_make_motion(remote, state->motion_cmd_id, &cmd);
        command_publish_motion(&cmd);
        state->last_cmd       = *remote;
        state->last_cmd_valid = true;
    }
    else if (remote->mode == (uint8_t)REMOTE_MODE_BODY_VELOCITY)
    {
        ChassisCmd_t cmd;

        command_make_body(remote, &cmd);

        if (state->pending_body)
        {
            /* 切换等待期间又有 BODY 消息：只更新待发值，等下一拍再发。 */
            state->pending_body_cmd = cmd;
        }
        else if (changed && state->last_cmd_valid &&
                 command_is_motion_mode(prev_mode))
        {
            /* motion 任务收到 STOP 后还会发布一次零速；先停 motion，延后一拍再发
             * 直通速度，避免这条新速度被 motion 的零速覆盖。 */
            state->motion_cmd_id++;
            command_publish_motion_stop(state->motion_cmd_id);
            state->pending_body_cmd   = cmd;
            state->pending_body       = true;
            state->pending_body_ready = false;
        }
        else
        {
            command_publish_chassis(&cmd);
        }

        state->last_cmd       = *remote;
        state->last_cmd_valid = true;
    }
    else if (remote->mode == (uint8_t)REMOTE_MODE_STOP)
    {
        if (changed)
        {
            state->motion_cmd_id++;
        }
        command_publish_motion_stop(state->motion_cmd_id);
        command_publish_zero_chassis();
        state->pending_body       = false;
        state->pending_body_ready = false;
        state->last_cmd           = *remote;
        state->last_cmd_valid     = true;
    }
    else
    {
        /* 非法 mode：不把未知指令往下传，按安全侧两路停机。 */
        command_send_stop(state);
    }
}

static void command_task_entry(void *arg)
{
    TickType_t          last_wake = xTaskGetTickCount();
    CommandTaskState_t  state;
    RemoteCmdDto_t      incoming;

    (void)arg;
    memset(&state, 0, sizeof(state));

    /* 上电先用同一份停止路径建立安全初态；此后只由计数心跳超时或 STOP 触发。 */
    command_send_stop(&state);

    for (;;)
    {
        uint32_t now_ms = Time_NowMs();

        /* 上一拍因 motion→BODY 切换而挂起的直通命令，本拍才允许发出。 */
        if (state.pending_body)
        {
            state.pending_body_ready = true;
        }

        while (RemoteCmdSource_Pop(&incoming))
        {
            if (state.have_seq && (incoming.seq == state.last_seq))
            {
                continue; /* 计数没变：不是一条新消息，不刷新心跳、不重复转发 */
            }

            state.have_seq    = true;
            state.last_seq    = incoming.seq;
            state.last_rx_ms  = now_ms;
            if (!state.connected)
            {
                state.connected       = true;
                state.last_cmd_valid  = false; /* 重连后的第一条按新意图处理 */
            }

            command_route(&state, &incoming);
        }

        if (state.connected &&
            ((uint32_t)(now_ms - state.last_rx_ms) > APP_COMMAND_HEARTBEAT_TIMEOUT_MS))
        {
            state.connected = false;
            command_send_stop(&state);
        }
        else if (state.connected && state.pending_body && state.pending_body_ready)
        {
            command_publish_chassis(&state.pending_body_cmd);
            state.pending_body       = false;
            state.pending_body_ready = false;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_COMMAND_LOOP_MS));
    }
}

error_code_t CommandTask_Init(void)
{
    BaseType_t ok;

    ok = xTaskCreate(command_task_entry, "command", APP_COMMAND_STACK_WORDS, NULL,
                     APP_COMMAND_PRIORITY, NULL);
    return (ok == pdPASS) ? ERR_NONE : ERR_FAIL;
}
